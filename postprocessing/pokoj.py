"""Skan z v4_wifi (CSV/PLY) -> zgrubny model pokoju 3D: wymiary, plan z gory, meble jako bryly, model OBJ/PLY.

Uzycie:
  python pokoj.py skan.csv                 # wynik w folderze skan_pokoj\
  python pokoj.py skan.ply --pokaz         # + okno 3D (obrot mysza)
  python pokoj.py skan.csv --kalibruj      # policz kalibracje serwa z tego skanu, zapisz kalibracja.json
  python pokoj.py skan.csv --siatka        # + siatka mebli z trojkatow (ball pivoting, wymaga open3d)
  python pokoj.py --demo                   # syntetyczny pelny skan pokoju (test bez skanera)
  python pokoj.py                          # okno wyboru pliku

Kroki: kalibracja katow (kalibracja.json) -> punkty niepewne precz -> usuwanie odstajacych (SOR) ->
podloga / sufit (poziome plaszczyzny), wypoziomowanie -> glowny kierunek scian -> 4 sciany ->
punkty za scianami = lustra / okna -> prostokat pokoju + wysokosc -> meble: skupiska punktow,
prostopadlosciany z wymiarami i woksele 5 cm.
Zalozenie: pokoj prostokatny (sciany pod katem prostym). Skan czesciowy: brakujace sciany/sufit
sa szacowane z zasiegu punktow i oznaczone w raporcie.

Wymaga: numpy, scipy, matplotlib. Opcjonalnie open3d (okno 3D, siatka mebli).
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.spatial import ConvexHull, cKDTree

THR = 0.05          # odleglosc punktu od plaszczyzny, zeby do niej nalezal [m]
GHOST_MARGIN = 0.12  # punkty dalej niz tyle za sciana = lustro / okno / blad [m]
LAT, FWD = 0.0477, 0.0115   # geometria glowicy jak w firmware v4_wifi (Luna z boku osi, soczewka przed osia)
CALIB_FILE = Path(__file__).with_name("kalibracja.json")
NO_CALIB = {"tilt_offset_deg": 0.0, "tilt_scale": 1.0, "pan_lag_deg": 0.0}
COLORS = {"podloga": (0.55, 0.40, 0.25), "sufit": (0.85, 0.85, 0.90), "sciana": (0.45, 0.60, 0.80),
          "meble": (0.95, 0.60, 0.15), "odbicie": (0.90, 0.15, 0.15)}
LABELS = {"sciana": "sciana", "meble": "meble", "odbicie": "za sciana (lustro/okno)"}
WALL_NAMES = {"-x": "lewa", "+x": "prawa", "-y": "dolna", "+y": "gorna"}
PALETTE = [(0.95, 0.60, 0.15), (0.20, 0.65, 0.30), (0.60, 0.35, 0.75), (0.85, 0.25, 0.45), (0.15, 0.55, 0.75),
           (0.75, 0.65, 0.10), (0.45, 0.30, 0.20), (0.10, 0.70, 0.65)]


# ------------------------------------------------------------------ wczytanie
def load(path: Path):
    """Zwraca slownik: xyz, sure, amp oraz surowe katy pan/tilt [st.], dist [m] i kierunek ruchu pan (-1/0/+1).
    CSV z v4_wifi ma katy w kolumnach; dla PLY katy sa odtwarzane z x, y, z (ten sam wzor co w firmware)."""
    if path.suffix.lower() == ".ply":
        with open(path, "rb") as f:
            props, n = [], 0
            while True:
                line = f.readline().decode("ascii", "replace").strip()
                if line.startswith("format") and "ascii" not in line:
                    sys.exit("PLY binarny - zapisz jako ASCII (CloudCompare: Save -> PLY ASCII) albo uzyj CSV")
                if line.startswith("element vertex"):
                    n = int(line.split()[-1])
                elif line.startswith("property") and n and not line.startswith("property list"):
                    props.append(line.split()[-1])
                elif line == "end_header":
                    break
            data = np.loadtxt(f, max_rows=n, ndmin=2)
        cols = {p: data[:, i] for i, p in enumerate(props)}
    else:
        d = np.genfromtxt(path, delimiter=",", names=True)
        cols = {k.lower(): np.atleast_1d(d[k]) for k in d.dtype.names}
    if not all(k in cols for k in "xyz"):
        sys.exit("Plik nie ma kolumn x, y, z")
    xyz = np.column_stack([cols["x"], cols["y"], cols["z"]]).astype(float)
    if all(k in cols for k in ("pan_deg", "tilt_deg", "dist_cm")):
        pan, tilt, dist = cols["pan_deg"].astype(float), cols["tilt_deg"].astype(float), cols["dist_cm"] / 100.0
    else:
        H = np.sqrt(np.maximum(xyz[:, 0] ** 2 + xyz[:, 1] ** 2 - LAT ** 2, 1e-12))
        pan = np.degrees(np.arctan2(xyz[:, 1], xyz[:, 0]) - np.arctan2(LAT, H))
        pan = (pan + 180) % 360 - 180
        tilt = np.degrees(np.arctan2(xyz[:, 2], H))
        dist = np.hypot(H, xyz[:, 2]) - FWD
    # kierunek ruchu pan wg kolejnosci punktow w pliku (wiersze tam i z powrotem)
    g = np.gradient(pan) if len(pan) > 1 else np.zeros(len(pan))
    dirn = np.sign(g) * ((np.abs(g) > 0.2) & (np.abs(g) < 20))
    sure = cols["pewny"] > 0.5 if "pewny" in cols else np.ones(len(xyz), bool)
    amp = cols.get("amp", np.full(len(xyz), np.nan))
    ok = np.isfinite(xyz).all(axis=1) & np.isfinite(pan) & np.isfinite(tilt)
    return {k: v[ok] for k, v in dict(xyz=xyz, sure=sure, amp=amp, pan=pan, tilt=tilt, dist=dist, dirn=dirn).items()}


def to_xyz(scan, cal, sel=slice(None)):
    """Punkty z surowych katow z poprawka: tilt_prawdziwy = tilt * skala + offset, pan_prawdziwy = pan + lag * kierunek."""
    t = np.radians(scan["tilt"][sel] * cal["tilt_scale"] + cal["tilt_offset_deg"])
    p = np.radians(scan["pan"][sel] + cal["pan_lag_deg"] * scan["dirn"][sel])
    r = FWD + scan["dist"][sel]
    return np.stack([-np.sin(p) * LAT + np.cos(t) * np.cos(p) * r,
                     np.cos(p) * LAT + np.cos(t) * np.sin(p) * r,
                     np.sin(t) * r], 1)


# ------------------------------------------------------------------ geometria
def sor(P, k=8, sigma=2.0):
    """Statistical outlier removal: odrzuca punkty z duza srednia odlegloscia do k sasiadow."""
    if len(P) <= k:
        return np.ones(len(P), bool)
    d, _ = cKDTree(P).query(P, k + 1)
    m = d[:, 1:].mean(axis=1)
    return m <= m.mean() + sigma * m.std()


def fit_plane(P):
    c = P.mean(axis=0)
    n = np.linalg.svd(P - c, full_matrices=False)[2][-1]
    return n, -n @ c


def ransac_plane(P, normal_ok, thr=THR, iters=400, rng=None):
    rng = rng or np.random.default_rng(0)
    best_n, best_d, best_cnt = None, 0, 0
    if len(P) < 3:
        return None
    for _ in range(iters):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        ln = np.linalg.norm(n)
        if ln < 1e-9:
            continue
        n /= ln
        if not normal_ok(n):
            continue
        d = -n @ a
        cnt = np.count_nonzero(np.abs(P @ n + d) < thr)
        if cnt > best_cnt:
            best_n, best_d, best_cnt = n, d, cnt
    if best_n is None:
        return None
    inl = np.abs(P @ best_n + best_d) < thr
    n, d = fit_plane(P[inl])
    if n[2] < 0:
        n, d = -n, -d
    return n, d, np.abs(P @ n + d) < thr


def z_peaks(z, min_cnt):
    """Wysokosci, na ktorych jest duzo punktow (poziome powierzchnie): maksima histogramu co 2 cm."""
    e = np.arange(z.min() - 0.02, z.max() + 0.04, 0.02)
    h = np.convolve(np.histogram(z, e)[0], [1, 2, 1], "same") / 4
    return [((e[i] + e[i + 1]) / 2, h[i]) for i in range(1, len(h) - 1)
            if h[i] >= h[i - 1] and h[i] >= h[i + 1] and h[i] >= min_cnt]


def horizontal_plane(P, zc, strict=True):
    """Plaszczyzna (prawie) pozioma przy wysokosci zc: RANSAC na punktach +-12 cm od zc."""
    sub = P[np.abs(P[:, 2] - zc) < 0.12]
    if len(sub) < 20:
        return None
    r = ransac_plane(sub, lambda n: abs(n[2]) > 0.99, thr=0.025)
    if r is None:
        return None
    n, d, inl = r
    xy = sub[inl, :2]
    if len(xy) < 20:
        return None
    # prawdziwa powierzchnia wypelnia swoj obrys; pas ucietych scian (pierscien) - nie
    cells = len(np.unique(np.floor(xy / 0.2).astype(int), axis=0))
    try:
        fill = cells / (ConvexHull(xy).volume / 0.04)
    except Exception:
        fill = 0.0
    if strict and (cells < 25 or fill < 0.4):
        return None
    if not strict and cells < 8:
        return None
    return n, float(np.median(sub[inl, 2])), int(inl.sum())


def floor_ceiling(P, min_cnt):
    """(podloga, sufit, podloga_slaba). Podloga slaba = tylko luki z najnizszego wiersza (skaner wysoko,
    podloge widac dopiero daleko) - bierzemy ja, jesli lezy na samym dole chmury."""
    pk = z_peaks(P[:, 2], min_cnt)
    fl = ce = None
    weak = False
    for z, _ in sorted(p for p in pk if p[0] < -0.3):
        fl = horizontal_plane(P, z)
        if fl and fl[2] >= min_cnt:
            break
        fl = None
    if fl is None:
        zlow = float(np.percentile(P[:, 2], 1))
        for z, _ in sorted(p for p in z_peaks(P[:, 2], max(20, min_cnt // 5)) if p[0] < -0.3):
            if z > zlow + 0.1:
                break
            fl = horizontal_plane(P, z, strict=False)
            if fl:
                weak = True
                break
    for z, _ in sorted((p for p in pk if p[0] > 0.3), reverse=True):
        ce = horizontal_plane(P, z)
        if ce and ce[2] >= min_cnt and not (fl and ce[1] - fl[1] < 1.8):
            break
        ce = None
    return fl, ce, weak


def rot_to_z(n):
    """Macierz obrotu, ktora przenosi wektor n na +Z."""
    n = n / np.linalg.norm(n)
    v, c = np.cross(n, [0, 0, 1]), n[2]
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx / (1 + c)


def main_direction(Q):
    """Glowny kierunek scian w rzucie z gory [rad, 0..90 st.]: kat obrotu, przy ktorym histogramy x i y
    (co 3 cm) maja najostrzejsze szczyty - sciany ustawiaja sie wtedy w waskie paski."""
    if len(Q) < 30:
        return 0.0

    def sharpness(v):
        h = np.bincount(((v - v.min()) // 0.03).astype(int)).astype(float)
        return (h ** 2).sum()

    def score(a):
        c, s = np.cos(a), np.sin(a)
        return sharpness(Q @ [c, s]) + sharpness(Q @ [-s, c])

    angs = np.radians(np.arange(0, 90, 0.5))
    a0 = angs[np.argmax([score(a) for a in angs])]
    fine = a0 + np.radians(np.arange(-0.5, 0.51, 0.1))
    return float(np.mod(fine[np.argmax([score(a) for a in fine])], np.pi / 2))


def find_wall(R, axis, side, zlo, zhi):
    """Sciana po stronie side (-1/+1) osi axis (0=x, 1=y) w ukladzie wyrownanym do scian.
    Kandydaci = maksima histogramu wspolrzednej; wygrywa ten o najwiekszym pokryciu powierzchni
    (siatka 10 cm wzdluz sciany x wysokosc). Odbicia w lustrze i fronty mebli pokrywaja mniej."""
    band = (R[:, 2] > zlo) & (R[:, 2] < zhi)
    c = R[band, axis]
    o = R[band, 1 - axis]
    z = R[band, 2]
    sel = c * side > 0.3
    if sel.sum() < 30:
        return None
    c, o, z = c[sel], o[sel], z[sel]
    h, e = np.histogram(c, bins=np.arange(c.min() - 0.03, c.max() + 0.06, 0.03))
    best = None
    for i in np.argsort(h)[::-1][:12]:
        if h[i] < 15:
            break
        pos = (e[i] + e[i + 1]) / 2
        m = np.abs(c - pos) < THR
        cov = len(set(zip(np.floor(o[m] / 0.1).astype(int), np.floor(z[m] / 0.1).astype(int)))) * 0.01
        pos = float(np.median(c[m]))
        if best is None or cov > best[1] * 1.15 or (cov > best[1] * 0.85 and abs(pos) > abs(best[0])):
            best = (pos, cov)
    return best


def openings(R, ghost, box):
    """Miejsca w scianach, przez ktore wiazka przeszla (punkty za sciana): lustra, okna, szyby.
    Dla kazdego punktu za sciana liczy, gdzie promien przecial sciane, i laczy takie miejsca w plamy."""
    x0, x1, y0, y1, zf, zc = box
    G = R[ghost]
    out = []
    if len(G) < 10:
        return out
    d = G / np.linalg.norm(G, axis=1, keepdims=True)
    with np.errstate(divide="ignore", invalid="ignore"):
        tx = np.where(d[:, 0] > 0, x1 / d[:, 0], x0 / d[:, 0])
        ty = np.where(d[:, 1] > 0, y1 / d[:, 1], y0 / d[:, 1])
    tx[~np.isfinite(tx) | (tx <= 0)] = np.inf
    ty[~np.isfinite(ty) | (ty <= 0)] = np.inf
    t = np.minimum(tx, ty)
    hit = d * t[:, None]
    for key, m in (("-x", (tx <= ty) & (d[:, 0] < 0)), ("+x", (tx <= ty) & (d[:, 0] > 0)),
                   ("-y", (ty < tx) & (d[:, 1] < 0)), ("+y", (ty < tx) & (d[:, 1] > 0))):
        along = hit[m, 1] if key[1] == "x" else hit[m, 0]
        z = hit[m, 2]
        lo, hi = (y0, y1) if key[1] == "x" else (x0, x1)
        ins = (z > zf) & (z < zc) & (along > lo) & (along < hi)
        along, z = along[ins], z[ins]
        if len(along) < 12:
            continue
        ia, iz = np.floor((along - lo) / 0.1).astype(int), np.floor((z - zf) / 0.1).astype(int)
        occ = np.zeros((ia.max() + 1, iz.max() + 1), bool)
        occ[ia, iz] = True
        lab, n = ndimage.label(ndimage.binary_dilation(occ), structure=np.ones((3, 3)))
        pl = lab[ia, iz]
        for k in range(1, n + 1):
            s = pl == k
            if s.sum() < 12:
                continue
            a0, a1 = np.percentile(along[s], [2, 98])
            q0, q1 = np.percentile(z[s], [2, 98])
            if a1 - a0 < 0.15 or q1 - q0 < 0.15:
                continue
            out.append(dict(sciana=key, a0=float(a0), a1=float(a1), z0=float(q0 - zf), z1=float(q1 - zf), punkty=int(s.sum())))
    return out


# ------------------------------------------------------------------ analiza
def analyze(P0, sure, keep_unsure=False, log=print):
    rep = {"punkty_wczytane": len(P0)}
    P = P0 if keep_unsure else P0[sure]
    rep["niepewne_usuniete"] = 0 if keep_unsure else int((~sure).sum())
    m = sor(P)
    rep["odstajace_usuniete"] = int((~m).sum())
    P = P[m]
    if len(P) < 200:
        sys.exit(f"Za malo punktow ({len(P)}) do analizy")
    min_cnt = max(30, int(0.01 * len(P)))

    # podloga = najnizsza pozioma powierzchnia ponizej skanera, sufit = najwyzsza powyzej;
    # poziomowanie wg normalnej podlogi (albo sufitu), dwa przebiegi
    Rl = np.eye(3)
    for _ in range(2):
        fl, ce, weak = floor_ceiling(P @ Rl.T, min_cnt)
        ref = (fl if not weak else None) or ce or fl
        if ref is None:
            break
        Rl = rot_to_z(ref[0]) @ Rl
    L = P @ Rl.T
    fl, ce, weak = floor_ceiling(L, min_cnt)
    tilt = np.degrees(np.arccos(min(1.0, Rl[2, 2])))
    rep["przechyl_skanera_st"] = float(tilt) if (fl or ce) else None
    z0 = fl[1] if fl else None
    z1 = ce[1] if ce else None
    rep["podloga_wykryta"], rep["sufit_wykryty"], rep["podloga_slaba"] = z0 is not None, z1 is not None, bool(weak)
    zf = z0 if z0 is not None else float(np.percentile(L[:, 2], 1))
    zc = z1 if z1 is not None else float(np.percentile(L[:, 2], 99.5))

    # kierunek scian i obrot tak, by sciany byly rownolegle do osi
    zlo, zhi = zf + 0.15, zc - 0.15
    band = (L[:, 2] > zlo) & (L[:, 2] < zhi)
    th = main_direction(L[band, :2])
    Rz = np.array([[np.cos(-th), -np.sin(-th), 0], [np.sin(-th), np.cos(-th), 0], [0, 0, 1]])
    R = L @ Rz.T

    walls = {}
    for axis, name in ((0, "x"), (1, "y")):
        for side in (-1, 1):
            w = find_wall(R, axis, side, zlo, zhi)
            key = ("-" if side < 0 else "+") + name
            if w is None or w[1] < 0.3:
                lim = float(np.percentile(R[:, axis] * side, 99.5)) * side
                walls[key] = (lim, False)
            else:
                walls[key] = (w[0], True)
    x0, x1, y0, y1 = walls["-x"][0], walls["+x"][0], walls["-y"][0], walls["+y"][0]

    # klasyfikacja punktow
    g = GHOST_MARGIN if (z0 is not None or z1 is not None) else 0.3   # bez podlogi i sufitu sciany sa mniej pewne
    ghost = (R[:, 0] < x0 - g) | (R[:, 0] > x1 + g) | (R[:, 1] < y0 - g) | (R[:, 1] > y1 + g) | (R[:, 2] < zf - g)
    if z1 is not None:
        ghost |= R[:, 2] > z1 + g
    cls = np.full(len(R), "meble", dtype=object)
    near_wall = (np.abs(R[:, 0] - x0) < THR) | (np.abs(R[:, 0] - x1) < THR) | (np.abs(R[:, 1] - y0) < THR) | (np.abs(R[:, 1] - y1) < THR)
    cls[near_wall] = "sciana"
    if z0 is not None:
        cls[np.abs(R[:, 2] - z0) < 0.06] = "podloga"
    if z1 is not None:
        cls[np.abs(R[:, 2] - z1) < 0.06] = "sufit"
    cls[ghost] = "odbicie"
    rep["odbicia_za_scianami"] = int(ghost.sum())
    box = (x0, x1, y0, y1, zf, zc)
    rep["przeswity"] = openings(R, ghost, box)

    W, Lg = x1 - x0, y1 - y0
    rep.update(dict(
        szerokosc=min(W, Lg), dlugosc=max(W, Lg), powierzchnia=W * Lg,
        wysokosc=(z1 - z0) if (z0 is not None and z1 is not None) else None,
        wysokosc_min=zc - zf, skaner_nad_podloga=-z0 if z0 is not None else None,
        kat_scian_st=float(np.degrees(th)), sciany={k: v[1] for k, v in walls.items()},
        punkty_po_czyszczeniu=int((~ghost).sum())))
    # macierz: uklad wyrownany (R) -> uklad pliku (P): P = R @ (Rz @ Rl)
    M = Rz @ Rl
    return dict(P=P, R=R, cls=cls, box=box, M=M, rep=rep)


# ------------------------------------------------------------------ kalibracja
def _plane_fit_trim(Q):
    """Plaszczyzna dopasowana do 90 % najblizszych punktow (meble przy scianie nie psuja wyniku)."""
    n, d = fit_plane(Q)
    r = np.abs(Q @ n + d)
    Q = Q[r <= np.quantile(r, 0.9)]
    n, d = fit_plane(Q)
    return n, float(np.sqrt(np.mean((Q @ n + d) ** 2)))


def _segments(R, res, w):
    x0, x1, y0, y1, zf, zc = res["box"]
    rep = res["rep"]
    seg = {"sufit": np.abs(R[:, 2] - zc) < w + 0.02}
    if rep["podloga_wykryta"]:
        seg["podloga"] = np.abs(R[:, 2] - zf) < w
    band = (R[:, 2] > zf + 0.1) & (R[:, 2] < zc - 0.15)
    for key, ax, v in (("-x", 0, x0), ("+x", 0, x1), ("-y", 1, y0), ("+y", 1, y1)):
        if rep["sciany"][key]:
            seg[key] = band & (np.abs(R[:, ax] - v) < w)
    return {k: np.where(m)[0] for k, m in seg.items() if m.sum() >= 100}


def _cal_cost(scan, sel, seg, cal):
    Q = to_xyz(scan, cal, sel)
    hz, wl = [], []
    for k, idx in seg.items():
        n, rms = _plane_fit_trim(Q[idx])
        (hz if k in ("sufit", "podloga") else wl).append((n, rms))
    nc = hz[0][0]
    rms = np.mean([r for _, r in hz]) + (np.mean([r for _, r in wl]) if wl else 0)
    ang = np.mean([abs(n @ nc) for n, _ in wl]) if wl else 0          # sciana ma byc prostopadla do sufitu
    if len(hz) > 1:
        ang += np.linalg.norm(np.cross(hz[0][0], hz[1][0]))         # podloga rownolegla do sufitu
    return float(rms + ang), float(rms), float(np.degrees(np.arcsin(min(1.0, ang))))


def calibrate(scan, log=print):
    """Szuka offsetu i skali tilt oraz opoznienia pan tak, by sufit/podloga byly plaskie, a sciany plaskie
    i prostopadle do sufitu. Wymaga skanu z sufitem i co najmniej 3 scianami."""
    from scipy.optimize import minimize
    sel = np.where(scan["sure"])[0]
    cal = dict(NO_CALIB)
    before = None
    for w in (0.10, 0.06):
        P = to_xyz(scan, cal, sel)
        res = analyze(P, np.ones(len(P), bool), log=lambda *a: None)
        if not res["rep"]["sufit_wykryty"] or sum(res["rep"]["sciany"].values()) < 3:
            log("Kalibracja: potrzebny skan z widocznym sufitem i co najmniej 3 scianami - pomijam")
            return None
        seg = _segments(P @ res["M"].T, res, w)
        if "sufit" not in seg or len(seg) < 4:
            log("Kalibracja: za malo punktow na suficie / scianach - pomijam")
            return None

        def f(v):
            c, s, lag = v
            pen = 10 * (max(0, abs(c) - 10) + max(0, abs(s - 1) - 0.15) * 50 + max(0, abs(lag) - 3))
            return _cal_cost(scan, sel, seg, dict(tilt_offset_deg=c, tilt_scale=s, pan_lag_deg=lag))[0] + pen

        if before is None:
            before = _cal_cost(scan, sel, seg, NO_CALIB)
        grid = [(c, s) for c in np.arange(-8, 8.1, 2) for s in (0.9, 0.95, 1.0, 1.05, 1.1)]
        c0, s0 = min(grid, key=lambda cs: f((cs[0], cs[1], 0.0)))
        r = minimize(f, [c0, s0, 0.0], method="Nelder-Mead",
                     options=dict(xatol=0.01, fatol=1e-6, initial_simplex=[[c0, s0, 0], [c0 + 1, s0, 0], [c0, s0 + 0.03, 0], [c0, s0, 0.5]]))
        cal = dict(tilt_offset_deg=round(float(r.x[0]), 2), tilt_scale=round(float(r.x[1]), 4), pan_lag_deg=round(float(r.x[2]), 2))
    after = _cal_cost(scan, sel, seg, cal)
    cal["jakosc"] = dict(rozrzut_plaszczyzn_cm_przed=round(before[1] * 100, 2), rozrzut_plaszczyzn_cm_po=round(after[1] * 100, 2),
                         odchylka_katow_st_przed=round(before[2], 2), odchylka_katow_st_po=round(after[2], 2))
    return cal


def cal_text(cal):
    if not cal or cal == NO_CALIB:
        return "Kalibracja katow: brak (surowe katy z firmware)"
    s = (f"Kalibracja katow: tilt = {cal['tilt_scale']:.3f} x tilt {cal['tilt_offset_deg']:+.2f} st., "
         f"opoznienie pan {cal['pan_lag_deg']:+.2f} st. (wg kierunku obrotu)")
    if cal.get("zrodlo"):
        s += f"  [z {cal['zrodlo']}]"
    return s


# ------------------------------------------------------------------ meble
def furniture(res, grid=0.08, min_pts=40):
    """Skupiska punktow 'meble' (polaczone w siatce 8 cm), dla kazdego prostopadloscian o najmniejszej
    podstawie (obrot co 3 st.) i wymiary. Wspolrzedne w ukladzie wyrownanym do scian (R)."""
    R, cls = res["R"], res["cls"]
    zf = res["box"][4]
    idx_all = np.where(cls == "meble")[0]
    if len(idx_all) < min_pts:
        return []
    Q = R[idx_all]
    lo = Q.min(0)
    ii = np.floor((Q - lo) / grid).astype(int)
    occ = np.zeros(ii.max(0) + 1, bool)
    occ[tuple(ii.T)] = True
    lab, n = ndimage.label(occ, structure=np.ones((3, 3, 3)))
    pl = lab[tuple(ii.T)]

    def area(q):
        l, h = np.percentile(q[:, :2], [2, 98], axis=0)
        return float(np.prod(h - l + 0.05))

    def split(ix, depth=0):
        """Ksztalt L / biurko + szafka: ciecie rownolegle do scian, jesli dwa prostokaty sa duzo mniejsze niz jeden."""
        q = Q[ix]
        A = area(q)
        if depth >= 3 or len(ix) < 2 * min_pts or A < 0.3:
            return [ix]
        best = None
        for ax in (0, 1):
            for c in np.arange(q[:, ax].min() + 0.1, q[:, ax].max() - 0.1, 0.05):
                m = q[:, ax] < c
                if m.sum() < min_pts or (~m).sum() < min_pts:
                    continue
                s = area(q[m]) + area(q[~m])
                if best is None or s < best[0]:
                    best = (s, m)
        if best and best[0] < 0.6 * A:
            return split(ix[best[1]], depth + 1) + split(ix[~best[1]], depth + 1)
        return [ix]

    parts = []
    for k in range(1, n + 1):
        ix = np.where(pl == k)[0]
        if len(ix) >= min_pts:
            parts += split(ix)
    out = []
    for ix in parts:
        pts = Q[ix]
        best = None
        for a in np.radians(np.arange(0, 90, 3)):
            c, si = np.cos(a), np.sin(a)
            u = pts[:, :2] @ np.array([[c, -si], [si, c]])
            l, h = np.percentile(u, [2, 98], axis=0)
            ar = np.prod(h - l + 0.05) * (1.0 if a == 0 else 1.25)   # skos tylko gdy wyraznie lepszy
            if best is None or ar < best[0]:
                best = (ar, a, l, h)
        _, a, l, h = best
        zl, zh = np.percentile(pts[:, 2], [1, 99])
        size = np.r_[h - l, zh - zl]
        if size.max() < 0.2:
            continue
        c, si = np.cos(a), np.sin(a)
        Rot = np.array([[c, -si], [si, c]])
        corners = np.array([[l[0], l[1]], [h[0], l[1]], [h[0], h[1]], [l[0], h[1]]]) @ Rot.T
        out.append(dict(idx=idx_all[ix], corners=corners, z0=float(zl), z1=float(zh),
                        dl=float(max(size[:2])), sz=float(min(size[:2])), wys=float(size[2]),
                        gora=float(zh - zf), punkty=len(ix)))
    out.sort(key=lambda f: -f["dl"] * f["sz"] * f["wys"])
    for i, f in enumerate(out):
        f["nr"] = i + 1
        f["kolor"] = PALETTE[i % len(PALETTE)]
    return out


def save_furniture(res, furn, out: Path, vox=0.05):
    """meble_boksy.obj (prostopadlosciany z wymiarami) i meble_woksele.ply (kostki 5 cm w miejscach punktow)."""
    M = res["M"]
    with open(out / "meble_boksy.obj", "w") as f:
        f.write("# meble jako prostopadlosciany - uklad jak w pliku skanu, metry\n")
        base = 1
        for fu in furn:
            v = np.r_[np.c_[fu["corners"], np.full(4, fu["z0"])], np.c_[fu["corners"], np.full(4, fu["z1"])]] @ M
            f.write(f"o mebel_{fu['nr']}_{fu['dl']:.2f}x{fu['sz']:.2f}x{fu['wys']:.2f}m\n")
            for p in v:
                f.write(f"v {p[0]:.4f} {p[1]:.4f} {p[2]:.4f}\n")
            for q in ([0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]):
                f.write("f " + " ".join(str(base + i) for i in q) + "\n")
            base += 8
    verts, cols, quads = [], [], []
    cube = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], float)
    faces = {(-1, 0, 0): [0, 4, 7, 3], (1, 0, 0): [1, 2, 6, 5], (0, -1, 0): [0, 1, 5, 4],
             (0, 1, 0): [3, 7, 6, 2], (0, 0, -1): [0, 3, 2, 1], (0, 0, 1): [4, 5, 6, 7]}
    for fu in furn:
        keys = {tuple(k) for k in np.floor(res["R"][fu["idx"]] / vox).astype(int)}
        for kk in keys:
            for dvec, fc in faces.items():
                if (kk[0] + dvec[0], kk[1] + dvec[1], kk[2] + dvec[2]) in keys:
                    continue
                b = len(verts)
                verts += list((np.array(kk) + cube[fc]) * vox)
                cols += [fu["kolor"]] * 4
                quads.append((b, b + 1, b + 2, b + 3))
    if not verts:
        return
    V = np.array(verts) @ M
    with open(out / "meble_woksele.ply", "w") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {len(V)}\nproperty float x\nproperty float y\nproperty float z\n"
                f"property uchar red\nproperty uchar green\nproperty uchar blue\nelement face {2 * len(quads)}\n"
                "property list uchar int vertex_indices\nend_header\n")
        for p, c in zip(V, cols):
            f.write(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f} {int(c[0]*255)} {int(c[1]*255)} {int(c[2]*255)}\n")
        for a, b, c, d in quads:
            f.write(f"3 {a} {b} {c}\n3 {a} {c} {d}\n")


def furniture_mesh(res, furn, out: Path, log=print):
    """Siatka z trojkatow metoda ball pivoting (male promienie - trzyma ksztalt, nie wygladza jak Poisson)."""
    try:
        import open3d as o3d
    except ImportError:
        log("  siatka mebli: brak open3d (pip install open3d) - pomijam")
        return None
    meshes = o3d.geometry.TriangleMesh()
    for fu in furn:
        pts = res["P"][fu["idx"]]
        if len(pts) < 30:
            continue
        pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
        pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.12, max_nn=20))
        pcd.orient_normals_towards_camera_location(np.zeros(3))
        m = o3d.geometry.TriangleMesh.create_from_point_cloud_ball_pivoting(pcd, o3d.utility.DoubleVector([0.04, 0.07, 0.11]))
        m.paint_uniform_color(fu["kolor"])
        meshes += m
    meshes.compute_vertex_normals()
    o3d.io.write_triangle_mesh(str(out / "meble_siatka.ply"), meshes)
    log(f"  siatka mebli: {len(meshes.triangles)} trojkatow -> meble_siatka.ply")
    return meshes


# ------------------------------------------------------------------ eksport
def box_faces(box, with_ceiling):
    x0, x1, y0, y1, z0, z1 = box
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])
    faces = [("podloga", [0, 3, 2, 1]), ("sciana_1", [0, 1, 5, 4]), ("sciana_2", [1, 2, 6, 5]),
             ("sciana_3", [2, 3, 7, 6]), ("sciana_4", [3, 0, 4, 7])]
    if with_ceiling:
        faces.append(("sufit", [4, 5, 6, 7]))
    return v, faces


def save_model(res, out: Path):
    with_ceiling = res["rep"]["sufit_wykryty"]
    v, faces = box_faces(res["box"], True)
    vf = v @ res["M"]
    with open(out / "pokoj_model.obj", "w") as f:
        f.write("# model pokoju (prostokat) - uklad jak w pliku skanu, metry\n")
        for p in vf:
            f.write(f"v {p[0]:.4f} {p[1]:.4f} {p[2]:.4f}\n")
        for name, fc in faces:
            if name == "sufit" and not with_ceiling:
                continue
            f.write(f"g {name}\nf {' '.join(str(i + 1) for i in fc)}\n")
    verts, tris, cols = [], [], []
    for name, fc in faces:
        if name == "sufit" and not with_ceiling:
            continue
        c = COLORS["podloga" if name == "podloga" else "sufit" if name == "sufit" else "sciana"]
        b = len(verts)
        verts += [vf[i] for i in fc]
        cols += [c] * 4
        tris += [(b, b + 1, b + 2), (b, b + 2, b + 3)]
    with open(out / "pokoj_model.ply", "w") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {len(verts)}\nproperty float x\nproperty float y\nproperty float z\n"
                f"property uchar red\nproperty uchar green\nproperty uchar blue\nelement face {len(tris)}\n"
                "property list uchar int vertex_indices\nend_header\n")
        for p, c in zip(verts, cols):
            f.write(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f} {int(c[0]*255)} {int(c[1]*255)} {int(c[2]*255)}\n")
        for t in tris:
            f.write(f"3 {t[0]} {t[1]} {t[2]}\n")


def save_cloud(res, out: Path):
    P, cls = res["P"], res["cls"]
    for fname, mask in (("chmura_klasy.ply", cls != "odbicie"), ("odrzucone_odbicia.ply", cls == "odbicie")):
        with open(out / fname, "w") as f:
            f.write(f"ply\nformat ascii 1.0\nelement vertex {mask.sum()}\nproperty float x\nproperty float y\nproperty float z\n"
                    "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
            for p, c in zip(P[mask], cls[mask]):
                r, g, b = (int(255 * k) for k in COLORS[c])
                f.write(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f} {r} {g} {b}\n")


# ------------------------------------------------------------------ rysunki
def fmt(v, unit="m"):
    return "?" if v is None else f"{v:.2f} {unit}"


def opening_segment(o, box):
    x0, x1, y0, y1 = box[:4]
    k = o["sciana"]
    if k[1] == "x":
        x = x0 if k[0] == "-" else x1
        return [x, x], [o["a0"], o["a1"]]
    y = y0 if k[0] == "-" else y1
    return [o["a0"], o["a1"]], [y, y]


def plot_plan(ax, res, furn, title=True):
    R, cls, rep = res["R"], res["cls"], res["rep"]
    x0, x1, y0, y1, zf, zc = res["box"]
    for c in ("sciana", "meble", "odbicie"):
        m = cls == c
        ax.scatter(R[m, 0], R[m, 1], s=2, color=COLORS[c] if c != "meble" else (0.75, 0.75, 0.75),
                   label=f"{LABELS[c]} ({m.sum()})")
    ok = rep["sciany"]
    for (xa, ya, xb, yb, k) in ((x0, y0, x0, y1, "-x"), (x1, y0, x1, y1, "+x"), (x0, y0, x1, y0, "-y"), (x0, y1, x1, y1, "+y")):
        ax.plot([xa, xb], [ya, yb], "-" if ok[k] else "--", color="k", lw=2.5 if ok[k] else 1.5)
    for o in rep["przeswity"]:
        xs, ys = opening_segment(o, res["box"])
        ax.plot(xs, ys, color="deepskyblue", lw=6, solid_capstyle="butt", alpha=0.85)
    for fu in furn:
        c = np.vstack([fu["corners"], fu["corners"][:1]])
        ax.fill(c[:, 0], c[:, 1], color=fu["kolor"], alpha=0.25)
        ax.plot(c[:, 0], c[:, 1], color=fu["kolor"], lw=1.5)
        cx, cy = fu["corners"].mean(0)
        ax.text(cx, cy, f"{fu['nr']}", ha="center", va="center", fontsize=10, weight="bold", color="k")
    ax.plot(0, 0, "k^", ms=10, label="skaner")
    ax.plot([], [], color="deepskyblue", lw=6, label="przeswit: okno / lustro")
    ax.annotate("", (x1, y0 - 0.25), (x0, y0 - 0.25), arrowprops=dict(arrowstyle="<->"))
    ax.text((x0 + x1) / 2, y0 - 0.3, f"{x1 - x0:.2f} m", ha="center", va="top", fontsize=13, weight="bold")
    ax.annotate("", (x1 + 0.25, y1), (x1 + 0.25, y0), arrowprops=dict(arrowstyle="<->"))
    ax.text(x1 + 0.3, (y0 + y1) / 2, f"{y1 - y0:.2f} m", ha="left", va="center", rotation=90, fontsize=13, weight="bold")
    ax.set_aspect("equal")
    ax.set_xlim(min(x0, np.percentile(R[:, 0], 0.5)) - 0.6, max(x1, np.percentile(R[:, 0], 99.5)) + 0.8)
    ax.set_ylim(min(y0, np.percentile(R[:, 1], 0.5)) - 0.7, max(y1, np.percentile(R[:, 1], 99.5)) + 0.5)
    ax.grid(alpha=0.3)
    lg = ax.legend(loc="upper left", fontsize=8, markerscale=4)
    for hd in lg.legend_handles:
        if hasattr(hd, "set_markersize"):
            hd.set_markersize(8)
    if title:
        ax.set_title(f"Plan z gory: {rep['dlugosc']:.2f} x {rep['szerokosc']:.2f} m = {rep['powierzchnia']:.1f} m2, "
                     f"wysokosc {fmt(rep['wysokosc'])}\n(linia przerywana = sciany nie widac; numery = meble z raportu)")


def plot_3d(ax3, res, furn):
    R, cls = res["R"], res["cls"]
    x0, x1, y0, y1, zf, zc = res["box"]
    keep = (cls != "odbicie") & (cls != "meble")
    step = max(1, keep.sum() // 8000)
    idx = np.where(keep)[0][::step]
    ax3.scatter(R[idx, 0], R[idx, 1], R[idx, 2], s=1, c=[COLORS[c] for c in cls[idx]], alpha=0.5)
    for fu in furn:
        p = R[fu["idx"]]
        ax3.scatter(p[:, 0], p[:, 1], p[:, 2], s=2, color=fu["kolor"])
        c = fu["corners"]
        for z in (fu["z0"], fu["z1"]):
            q = np.vstack([c, c[:1]])
            ax3.plot(q[:, 0], q[:, 1], z, color=fu["kolor"], lw=1.5)
        for k in range(4):
            ax3.plot([c[k, 0]] * 2, [c[k, 1]] * 2, [fu["z0"], fu["z1"]], color=fu["kolor"], lw=1.5)
        ax3.text(c[:, 0].mean(), c[:, 1].mean(), fu["z1"] + 0.05, str(fu["nr"]), fontsize=9, weight="bold")
    v, faces = box_faces(res["box"], True)
    for _, fc in faces:
        q = v[fc + [fc[0]]]
        ax3.plot(q[:, 0], q[:, 1], q[:, 2], color="k", lw=1)
    rng = max(x1 - x0, y1 - y0, zc - zf) / 2
    cx, cy, cz = (x0 + x1) / 2, (y0 + y1) / 2, (zf + zc) / 2
    ax3.set_xlim(cx - rng, cx + rng); ax3.set_ylim(cy - rng, cy + rng); ax3.set_zlim(cz - rng, cz + rng)
    ax3.view_init(28, -60)


def draw(res, furn, out: Path, title: str, show=False):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(16, 8))
    ax = fig.add_subplot(1, 2, 1)
    plot_plan(ax, res, furn)
    ax3 = fig.add_subplot(1, 2, 2, projection="3d")
    plot_3d(ax3, res, furn)
    ax3.set_title("Model 3D (brazowy podloga, niebieski sciany, kolorowe bryly = meble)")
    fig.suptitle(title, fontsize=11)
    plt.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(out / "podglad.png", dpi=90)
    ext = ax.get_window_extent().transformed(fig.dpi_scale_trans.inverted()).expanded(1.12, 1.12)
    fig.savefig(out / "plan.png", dpi=110, bbox_inches=ext)
    if not show:
        plt.close(fig)
    return fig


def viewer(res, furn, mesh=None):
    try:
        import open3d as o3d
    except ImportError:
        import matplotlib.pyplot as plt
        print("Okno 3D: matplotlib (do lepszego podgladu: pip install open3d)")
        plt.show()
        return
    cls = res["cls"]
    keep = cls != "odbicie"
    col = np.array([COLORS[c] for c in cls])
    for fu in furn:
        col[fu["idx"]] = fu["kolor"]
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(res["R"][keep]))
    pcd.colors = o3d.utility.Vector3dVector(col[keep])
    v, faces = box_faces(res["box"], True)
    lines = [[fc[i], fc[(i + 1) % 4]] for _, fc in faces for i in range(4)]
    ls = o3d.geometry.LineSet(o3d.utility.Vector3dVector(v), o3d.utility.Vector2iVector(lines))
    ls.paint_uniform_color((0, 0, 0))
    geo = [pcd, ls, o3d.geometry.TriangleMesh.create_coordinate_frame(0.3)]
    for fu in furn:
        c = fu["corners"]
        bv = np.r_[np.c_[c, np.full(4, fu["z0"])], np.c_[c, np.full(4, fu["z1"])]]
        bl = [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]]
        b = o3d.geometry.LineSet(o3d.utility.Vector3dVector(bv), o3d.utility.Vector2iVector(bl))
        b.paint_uniform_color(fu["kolor"])
        geo.append(b)
    if mesh is not None:
        m = o3d.geometry.TriangleMesh(mesh)
        m.rotate(res["M"], center=(0, 0, 0))
        geo.append(m)
    o3d.visualization.draw_geometries(geo, window_name="Pokoj - mysz: obrot, kolko: zoom, Q: zamknij")


# ------------------------------------------------------------------ syntetyczny skan
def demo_scan(path: Path, tilt_offset=0.0, tilt_scale=1.0, pan_lag=0.0):
    """Pokoj 4,2 x 3,4 x 2,6 m obrocony o 17 st., skaner 0,8 m nad podloga, przechylony 1 st.,
    szafa, biurko z monitorem, kanapa, lustro na scianie, okno z firanka, szum, krawedzie. Format jak z v4_wifi.
    tilt_offset / tilt_scale / pan_lag: blad serwa (prawdziwy kat inny niz zapisany) - do testu kalibracji."""
    rng = np.random.default_rng(1)
    Wx, Wy, H = 4.2, 3.4, 2.6
    S = np.array([0.6, -0.5, 0.8])
    a, e = np.radians(17), np.radians(1.0)
    Rm = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]) @ \
        np.array([[1, 0, 0], [0, np.cos(e), -np.sin(e)], [0, np.sin(e), np.cos(e)]])
    boxes = [((Wx / 2 - 0.6, -Wy / 2 + 0.2, 0), (Wx / 2, -Wy / 2 + 1.2, 2.0), 1.0),        # szafa
             ((-Wx / 2, -0.5, 0.72), (-Wx / 2 + 0.7, 0.9, 0.75), 1.0),                       # blat biurka
             ((-Wx / 2 + 0.1, 0.0, 0.75), (-Wx / 2 + 0.15, 0.55, 1.1), 0.15),                # monitor (ciemny)
             ((-1.0, Wy / 2 - 0.9, 0), (0.8, Wy / 2, 0.45), 1.0),                            # kanapa
             ((-1.0, Wy / 2 - 0.2, 0.45), (0.8, Wy / 2, 0.85), 1.0)]                         # oparcie
    mirror = (Wx / 2, (-0.4, 0.6), (0.9, 1.8))
    window = ((-1.2, 0.0), (1.0, 2.2))          # okno z firanka na scianie y = -Wy/2
    pans, tilts = np.arange(-180, 180.01, 1.0), np.arange(-30, 60.01, 2.0)
    pan = np.concatenate([pans if i % 2 == 0 else pans[::-1] for i in range(len(tilts))])
    dirn = np.concatenate([np.full(len(pans), 1.0 if i % 2 == 0 else -1.0) for i in range(len(tilts))])
    tilt = np.repeat(tilts, len(pans))
    pr = np.radians(pan + pan_lag * dirn)
    tr = np.radians(tilt * tilt_scale + tilt_offset)
    u = np.stack([np.cos(tr) * np.cos(pr), np.cos(tr) * np.sin(pr), np.sin(tr)], 1)
    side = np.stack([-np.sin(pr), np.cos(pr), np.zeros_like(pr)], 1)
    o = (side * LAT + u * FWD) @ Rm.T + S
    d = u @ Rm.T

    def trace(o, d, skip_mirror=False):
        lo, hi = np.array([-Wx / 2, -Wy / 2, 0]), np.array([Wx / 2, Wy / 2, H])
        with np.errstate(divide="ignore", invalid="ignore"):
            tw = np.where(d > 0, (hi - o) / d, (lo - o) / d)
        tw[~np.isfinite(tw)] = np.inf
        t = tw.min(1)
        refl = np.ones(len(o))
        for blo, bhi, r in boxes:
            with np.errstate(divide="ignore", invalid="ignore"):
                t1, t2 = (np.array(blo) - o) / d, (np.array(bhi) - o) / d
            tmin = np.nanmax(np.minimum(t1, t2), 1)
            tmax = np.nanmin(np.maximum(t1, t2), 1)
            hit = (tmax >= tmin) & (tmin > 1e-4) & (tmin < t)
            t[hit] = tmin[hit]
            refl[hit] = r
        p = o + d * t[:, None]
        mir = np.zeros(len(o), bool)
        if not skip_mirror:
            mir = (np.abs(p[:, 0] - mirror[0]) < 1e-4) & (p[:, 1] > mirror[1][0]) & (p[:, 1] < mirror[1][1]) & \
                  (p[:, 2] > mirror[2][0]) & (p[:, 2] < mirror[2][1])
        win = (np.abs(p[:, 1] + Wy / 2) < 1e-4) & (p[:, 0] > window[0][0]) & (p[:, 0] < window[0][1]) & \
              (p[:, 2] > window[1][0]) & (p[:, 2] < window[1][1])
        return t, refl, mir, win, p

    t, refl, mir, win, p = trace(o, d)
    if mir.any():
        d2 = d[mir].copy()
        d2[:, 0] *= -1
        t2, r2, _, _, _ = trace(p[mir] + d2 * 1e-3, d2, skip_mirror=True)
        t[mir] += t2
        refl[mir] = 3.0 * r2
    through = win & (rng.random(len(t)) < 0.6)                 # przez firanke na zewnatrz (drzewo, dom)
    t[through] += rng.uniform(1.0, 6.0, through.sum())
    refl[through] = 4.0
    dist = t + rng.normal(0, 0.008 + 0.004 * t)
    fly = rng.random(len(t)) < 0.02
    dist[fly] *= rng.uniform(1.05, 1.6, fly.sum())
    amp = 2500 * refl / np.maximum(t, 0.3) ** 1.3 * rng.uniform(0.8, 1.2, len(t))
    sure = (amp >= 500) & ~(fly & (rng.random(len(t)) < 0.7))
    keep = (dist <= 8) & (dist >= 0.2) & (amp >= 100) & (rng.random(len(t)) > 0.02)
    # zapis jak firmware: wspolrzedne z katow ZAPISANYCH (nie prawdziwych)
    pz, tz = np.radians(pan), np.radians(tilt)
    uz = np.stack([np.cos(tz) * np.cos(pz), np.cos(tz) * np.sin(pz), np.sin(tz)], 1)
    sz = np.stack([-np.sin(pz), np.cos(pz), np.zeros_like(pz)], 1)
    xyz = sz * LAT + uz * (FWD + dist)[:, None]
    with open(path, "w") as f:
        f.write("x,y,z,pan_deg,tilt_deg,dist_cm,amp,pewny\n")
        for i in np.where(keep)[0]:
            f.write(f"{xyz[i,0]:.4f},{xyz[i,1]:.4f},{xyz[i,2]:.4f},{pan[i]:.3f},{tilt[i]:.1f},{dist[i]*100:.1f},{amp[i]:.0f},{int(sure[i])}\n")
    print(f"Syntetyczny skan: {keep.sum()} punktow (pokoj {Wx} x {Wy} x {H} m, lustro, okno, szafa, biurko, kanapa) -> {path}")


# ------------------------------------------------------------------ main
def report_text(rep, src, furn, cal):
    s = rep["sciany"]
    if rep["wysokosc"] is not None:
        hline = f"Wysokosc:     {rep['wysokosc']:.2f} m" + ("  (podloga widoczna tylko jako luki daleko od skanera, +-5 cm)" if rep["podloga_slaba"] else "")
    else:
        miss = " i ".join(n for n, ok in (("podlogi", rep["podloga_wykryta"]), ("sufitu", rep["sufit_wykryty"])) if not ok)
        hline = f"Wysokosc:     ?  (nie widac {miss}; widoczne co najmniej {rep['wysokosc_min']:.2f} m)"
    lines = [f"POKOJ ze skanu: {src}", "",
             f"Dlugosc:      {rep['dlugosc']:.2f} m",
             f"Szerokosc:    {rep['szerokosc']:.2f} m",
             f"Powierzchnia: {rep['powierzchnia']:.2f} m2",
             hline,
             f"Kubatura:     {rep['powierzchnia'] * rep['wysokosc']:.1f} m3" if rep["wysokosc"] else "Kubatura:     ?",
             f"Skaner nad podloga: {fmt(rep['skaner_nad_podloga'])}" + ("" if rep["podloga_wykryta"] else "  (podlogi nie widac)"),
             f"Przechyl skanera: {rep['przechyl_skanera_st']:.1f} st. (poprawiony)" if rep["przechyl_skanera_st"] is not None else "Przechyl skanera: ? (bez podlogi i sufitu nie poziomuje)",
             f"Sciany wykryte: {sum(s.values())}/4 " + " ".join(f"{WALL_NAMES[k]}:{'tak' if v else 'NIE (z zasiegu punktow)'}" for k, v in s.items()),
             cal_text(cal), ""]
    if rep["przeswity"]:
        lines.append("Przeswity w scianach (okno z firanka, lustro, szyba - punkty za nimi usuniete):")
        for o in rep["przeswity"]:
            lines.append(f"  sciana {WALL_NAMES[o['sciana']]} (na planie): szer. {o['a1'] - o['a0']:.2f} m, "
                         f"od {o['z0']:.2f} do {o['z1']:.2f} m nad podloga, {o['punkty']} pkt")
        lines.append("")
    if furn:
        lines.append("Meble (numery jak na planie; wymiary prostopadloscianu obejmujacego punkty):")
        for fu in furn:
            lines.append(f"  {fu['nr']:2d}: {fu['dl']:.2f} x {fu['sz']:.2f} m, wys. {fu['wys']:.2f} m, "
                         f"gora {fu['gora']:.2f} m nad podloga, {fu['punkty']} pkt")
        lines.append("  (widac tylko strone zwrocona do skanera - tyl i dol mebla moga byc wieksze)")
        lines.append("")
    lines += [f"Punkty: wczytane {rep['punkty_wczytane']}, niepewne usuniete {rep['niepewne_usuniete']}, "
              f"odstajace {rep['odstajace_usuniete']}, za scianami (lustra/okna) {rep['odbicia_za_scianami']}, "
              f"zostalo {rep['punkty_po_czyszczeniu']}",
              "Zalozenie: pokoj prostokatny. Wymiary to odleglosci miedzy plaszczyznami scian (+-2-3 cm przy dobrym skanie)."]
    if sum(s.values()) < 4 or not rep["sufit_wykryty"] or not rep["podloga_wykryta"]:
        lines.append("UWAGA: skan niepelny - wymiary oznaczone jako niewykryte sa tylko dolnym oszacowaniem.")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("plik", nargs="?", help="skan .csv albo .ply z v4_wifi")
    ap.add_argument("--out", help="folder wynikow (domyslnie <plik>_pokoj)")
    ap.add_argument("--pokaz", action="store_true", help="okno 3D na koniec")
    ap.add_argument("--siatka", action="store_true", help="siatka mebli z trojkatow (open3d, ball pivoting)")
    ap.add_argument("--wszystkie", action="store_true", help="nie usuwaj punktow niepewnych")
    ap.add_argument("--kalibruj", action="store_true", help="policz kalibracje katow z tego skanu i zapisz do kalibracja.json")
    ap.add_argument("--bez-kalibracji", action="store_true", help="nie stosuj kalibracja.json")
    ap.add_argument("--demo", action="store_true", help="wygeneruj syntetyczny pelny skan i przetworz go")
    a = ap.parse_args()
    if a.demo:
        src = Path(a.plik or "demo_pokoj.csv")
        demo_scan(src)
    elif a.plik:
        src = Path(a.plik)
    else:
        import tkinter as tk
        from tkinter import filedialog
        tk.Tk().withdraw()
        f = filedialog.askopenfilename(title="Wybierz skan", filetypes=[("Skan", "*.csv *.ply"), ("Wszystkie", "*.*")])
        if not f:
            return
        src = Path(f)
        a.pokaz = True
    out = Path(a.out) if a.out else src.with_name(src.stem + "_pokoj")
    out.mkdir(parents=True, exist_ok=True)
    print(f"Wczytuje {src} ...")
    scan = load(src)

    cal = dict(NO_CALIB)
    if a.kalibruj:
        print("Licze kalibracje katow ...")
        c = calibrate(scan)
        if c:
            c["zrodlo"] = src.name
            c["data"] = time.strftime("%Y-%m-%d %H:%M")
            CALIB_FILE.write_text(json.dumps(c, indent=2), encoding="utf-8")
            q = c["jakosc"]
            print(f"  zapisano {CALIB_FILE.name}: {cal_text(c)}")
            print(f"  rozrzut plaszczyzn {q['rozrzut_plaszczyzn_cm_przed']} -> {q['rozrzut_plaszczyzn_cm_po']} cm, "
                  f"odchylka katow scian {q['odchylka_katow_st_przed']} -> {q['odchylka_katow_st_po']} st.")
            cal = c
    if cal == NO_CALIB and CALIB_FILE.exists() and not a.bez_kalibracji and not a.demo:
        cal = json.loads(CALIB_FILE.read_text(encoding="utf-8"))
    P = scan["xyz"] if cal == NO_CALIB else to_xyz(scan, cal)

    res = analyze(P, scan["sure"], a.wszystkie)
    furn = furniture(res)
    txt = report_text(res["rep"], src.name, furn, cal)
    print("\n" + txt + "\n")
    (out / "raport.txt").write_text(txt, encoding="utf-8")
    save_model(res, out)
    save_cloud(res, out)
    save_furniture(res, furn, out)
    old = out / "meble_siatka.ply"
    if old.exists() and not a.siatka:
        old.unlink()
    mesh = furniture_mesh(res, furn, out) if a.siatka else None
    draw(res, furn, out, f"{src.name}: {res['rep']['dlugosc']:.2f} x {res['rep']['szerokosc']:.2f} m, wysokosc {fmt(res['rep']['wysokosc'])}", show=a.pokaz)
    print(f"Wyniki w {out.resolve()}:")
    for f in sorted(out.iterdir()):
        print("  ", f.name)
    if a.pokaz:
        if sys.platform == "win32":
            import os
            os.startfile(out.resolve())
        viewer(res, furn, mesh)


if __name__ == "__main__":
    main()
