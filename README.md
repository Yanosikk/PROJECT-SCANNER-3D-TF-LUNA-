# TF-Luna 3D scanner

Reference tree: WiFi firmware (ESP32-C6), scan post-processing, printed meshes, one example scan, and the KiCad board.

```
firmware/                 PlatformIO (platformio.ini, src/main.cpp, src/strona.h)
postprocessing/           room.py, run.bat, calibration.json
models/                   enclosure-base, enclosure-lid, opto-tower, flag, luna-servo-adapter
models/printed/           head parts the enclosure was designed around
example/                  scan.csv, scan.ply
hardware/kicad/           scanner.kicad_pro, scanner.kicad_sch, scanner.kicad_pcb
```

---

## Polski

### Wgranie

1. **12 V wyłączone.** USB służy tylko do wgrywania.
2. Otwórz folder `firmware` w PlatformIO (płytka `esp32-c6-devkitc-1`) i zrób Upload.
3. Odłącz USB. Do pracy wystarczy **12 V**.

Sieć własna skanera: **SKANER** / **skaner123**. Strona: **http://192.168.4.1** (telefon może napisać „brak internetu” — zostań połączony). Zielona kropka = połączono.

Opcjonalnie sieć domowa: przed wgraniem wpisz `STA_SSID` i `STA_PASS` na górze `src/main.cpp`. Jak domowa nie odpowie w 15 s, skaner i tak stawia własną sieć. W domu: `http://skaner.local`.

Jeśli „Pan +90” (patrząc z góry) kręci głowicę **zgodnie** z zegarem, ustaw w `main.cpp` `DIR_POSITIVE = false` i wgraj jeszcze raz. Inaczej chmura wyjdzie lustrzana.

### Strona i skan

„Bazuj”, potem skan. Krótki test: pan −180…180 krok 3, tilt −20…40 krok 4. Pobierz CSV (albo PLY). Przykład jest w `example/scan.csv`.

### Obróbka skanu

Przeciągnij plik `.csv` (albo `.ply`) na `postprocessing/run.bat`. Za pierwszym razem doinstaluje numpy, scipy, matplotlib i open3d.

Z konsoli, w folderze `postprocessing`:

```
python room.py scan.csv --pokaz
python room.py --demo
```

Wynik ląduje w folderze `<nazwa_skanu>_pokoj` obok pliku skanu: `raport.txt`, `plan.png`, `podglad.png`, model pokoju (OBJ/PLY) i pokolorowana chmura. Zakłada pokój prostokątny. Skan częściowy działa, ale brakujące ściany są tylko „co najmniej”.

Kalibracja z przykładowego skanu jest w `calibration.json`. Skrypt stosuje ją sam (firmware jej nie wgrywa):

`tilt_deg_true = 0.937 * tilt + 4.8`, opóźnienie pan ok. **−0,95°** (w pliku dokładniej: skala 0,9369, offset +4,83°).

### Schemat / sprzęt

Płytka: **ESP32-C6-DevKitC-1**. Źródła KiCad: `hardware/kicad/` (`scanner.kicad_pro`, `scanner.kicad_sch`, `scanner.kicad_pcb`). Symbole i footprinty są wbudowane w schemat i PCB. Projekt nie ma lokalnych bibliotek `.kicad_sym` / `.pretty` — nick `footprints:` nie leży obok projektu.

Piny GPIO:

| Funkcja | GPIO |
|---|---|
| ENABLE (A4988, LOW = włączony) | 3 |
| STEP | 8 |
| DIR | 1 |
| SERWO (SG90) | 0 |
| LUNA RX (tu wchodzi TX Luny) | 7 |
| LUNA TX (tu idzie RX Luny) | 6 |
| transoptor (HIGH = zasłonięty) | 21 |

Dwa błędy PCB, obie poprawki są konieczne:

1. **VMOT sterownika A4988 było na sieci +5 V.** 12 V trzeba **dolutować do VMOT**, a **ścieżkę z VMOT do +5 V przeciąć**. Bez cięcia 12 V wchodzi na całą szynę 5 V.
2. **Wyjście komparatora transoptora `EXTI_OUT` (pad 2 rezystora R4 albo pin 1 układu U4) nie było doprowadzone do żadnego GPIO.** Zworka do **GPIO21** ESP32-C6 (pin opisany „21” na listwie DevKitu).

Przy wgrywaniu 12 V ma być wyłączone. Po wgraniu USB można odpiąć — skaner pracuje z samego 12 V.

Geometria głowicy wpisana we firmware i w `room.py`: Luna **47,7 mm** w bok od osi pan, soczewka **11,5 mm** przed osią tilt.

### Modele 3D

Drukowane (PLA, 0,2 mm, 3 obwody, 20–30% wypełnienia), folder `models`:

| Plik | Jak na stół |
|---|---|
| `enclosure-base.stl` | dnem na stole, bez podpór |
| `enclosure-lid.stl` | **góra na stole** (kołnierzem do góry) |
| `opto-tower.stl` | stopą (czopem) na stole |
| `flag.stl` | płaska tarcza na stole, łuk do góry |
| `luna-servo-adapter.stl` | leżąc na tylnej ściance płyty Luny |

Adapter pasuje do wydrukowanej głowicy: dwa otwory trafiają w ślepe Ø2,9 z tyłu koszyka Luny, soczewka 11,5 mm przed osią, środek Luny 47,7 mm od osi pan — te same liczby co `LATERAL_M` / `LENS_FWD_M` w firmware.

`models/printed/` to siatki, wokół których liczona była obudowa. Zostają bez ponownego druku:

| Plik | Co to jest |
|---|---|
| `servo-block.stl` | blok serwa (dawniej `na_serwo Copy.stl`) |
| `luna-holder.stl` | koszyk Luny (`na_lune.stl`) |
| `nema-cup.stl` | kubek silnika (`na_nema.stl`) |
| `wire-guard.stl` | osłona przewodów (`zabezpieczeniw.stl`) |

---

## English

Reference tree for the TF-Luna pan/tilt scanner. Layout is in the tree at the top.

### Flashing

1. **12 V off.** USB is only for flashing.
2. Open `firmware` in PlatformIO (board `esp32-c6-devkitc-1`) and Upload.
3. Unplug USB. Runtime needs **12 V only**.

The scanner’s own network: **SKANER** / **skaner123**. Page: **http://192.168.4.1** (a phone may say “no internet” — stay connected). A green dot means the page is linked.

Optional home WiFi: set `STA_SSID` and `STA_PASS` at the top of `src/main.cpp` before upload. If the home network does not answer within 15 s, the scanner still starts its own AP. On the home LAN: `http://skaner.local`.

If “Pan +90” (looking from above) turns the head **clockwise**, set `DIR_POSITIVE = false` in `main.cpp` and upload again. Otherwise the cloud is mirrored.

### Page and scan

Home the head, then scan. Short test: pan −180…180 step 3, tilt −20…40 step 4. Download the CSV (or PLY). An example is `example/scan.csv`.

### Post-processing

Drag a `.csv` (or `.ply`) onto `postprocessing/run.bat`. The first run installs numpy, scipy, matplotlib, and open3d.

From a console, in `postprocessing`:

```
python room.py scan.csv --pokaz
python room.py --demo
```

Output is a folder `<scan_name>_pokoj` next to the scan file: `raport.txt`, `plan.png`, `podglad.png`, a room mesh (OBJ/PLY), and a colored cloud. It assumes a rectangular room. A partial scan still runs; missing walls are reported as “at least”.

Calibration from the example scan is in `calibration.json`. The script applies it; the firmware does not:

`tilt_deg_true = 0.937 * tilt + 4.8`, pan lag about **−0.95°** (the file has the fit: scale 0.9369, offset +4.83°).

### Schematic / hardware

Board: **ESP32-C6-DevKitC-1**. KiCad sources: `hardware/kicad/` (`scanner.kicad_pro`, `scanner.kicad_sch`, `scanner.kicad_pcb`). Symbols and footprints are embedded in the schematic and the PCB. There is no project-local `.kicad_sym` or `.pretty` library — the `footprints:` nickname is not stored beside the project.

GPIO:

| Function | GPIO |
|---|---|
| ENABLE (A4988, LOW = on) | 3 |
| STEP | 8 |
| DIR | 1 |
| SERVO (SG90) | 0 |
| LUNA RX (Luna TX comes in here) | 7 |
| LUNA TX (goes to Luna RX) | 6 |
| opto (HIGH = blocked) | 21 |

Two PCB mistakes. Both fixes are required:

1. **A4988 VMOT was tied to the +5 V net.** Bridge **12 V to VMOT** and **cut the trace from VMOT to +5 V**. If the trace stays, 12 V lands on the whole 5 V rail.
2. **The opto comparator output `EXTI_OUT` (R4 pad 2, or U4 pin 1) was not routed to any GPIO.** Solder a jumper to ESP32-C6 **GPIO21** (header pin labeled “21”).

Keep 12 V off while flashing. After upload, USB can come off — the scanner runs from 12 V alone.

Head geometry baked into the firmware and `room.py`: Luna **47.7 mm** to the side of the pan axis, lens **11.5 mm** in front of the tilt axis.

### 3D models

Printed parts (PLA, 0.2 mm, 3 perimeters, 20–30% infill), folder `models`:

| File | On the bed |
|---|---|
| `enclosure-base.stl` | bottom down, no supports |
| `enclosure-lid.stl` | **top face on the bed** (flange up) |
| `opto-tower.stl` | foot (spigot) down |
| `flag.stl` | flat disc down, arc up |
| `luna-servo-adapter.stl` | lying on the back wall of the Luna plate |

The adapter matches the printed head: its two holes land in the blind Ø2.9 holes on the back of the Luna holder, the lens is 11.5 mm in front of the tilt axis, and the Luna center is 47.7 mm off the pan axis — the same numbers as `LATERAL_M` / `LENS_FWD_M` in the firmware.

`models/printed/` holds the meshes the enclosure was designed around. Leave them as already printed:

| File | Part |
|---|---|
| `servo-block.stl` | servo block (was `na_serwo Copy.stl`) |
| `luna-holder.stl` | Luna cage (`na_lune.stl`) |
| `nema-cup.stl` | motor cup (`na_nema.stl`) |
| `wire-guard.stl` | wire guard (`zabezpieczeniw.stl`) |
