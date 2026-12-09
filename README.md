# OPENLAB — skaner LiDAR

Finalny zestaw: firmware WiFi (ESP32-C6), obróbka skanu, modele które poszły do druku, przykładowy skan.

```
GIT\
  firmware\            PlatformIO (platformio.ini, src\main.cpp, src\strona.h)
  postprocessing\      pokoj.py, uruchom.bat, kalibracja.json
  modele\              obudowa, wieża, flaga, adapter
  modele\stlnowy\      głowica, do której obudowa była dopasowana (bez zmian)
  przyklad\            skan_20261209_2004.csv / .ply
```

---

## Polski

### Wgranie

1. **12 V wyłączone.** USB służy tylko do wgrywania.
2. Otwórz folder `firmware` w PlatformIO (płytka `esp32-c6-devkitc-1`) i zrób Upload.
3. Odłącz USB. Do pracy wystarczy **12 V**.

Sieć własna skanera: **SKANER** / **skaner123**. Strona: **http://192.168.4.1** (telefon może napisać „brak internetu” — zostań połączony). Zielona kropka = połączono.

Opcjonalnie sieć domowa: przed wgraniem wpisz `STA_SSID` i `STA_PASS` na górze `src\main.cpp`. Jak domowa nie odpowie w 15 s, skaner i tak stawia własną sieć. W domu: `http://skaner.local`.

Jeśli „Pan +90” (patrząc z góry) kręci głowicę **zgodnie** z zegarem, ustaw w `main.cpp` `DIR_POSITIVE = false` i wgraj jeszcze raz. Inaczej chmura wyjdzie lustrzana.

### Strona i skan

„Bazuj”, potem skan. Krótki test: pan −180…180 krok 3, tilt −20…40 krok 4. Pobierz CSV (albo PLY).

### Obróbka skanu

Przeciągnij plik `.csv` (albo `.ply`) na `postprocessing\uruchom.bat`. Za pierwszym razem doinstaluje numpy, scipy, matplotlib i open3d.

Z konsoli, w folderze `postprocessing`:

```
python pokoj.py skan.csv --pokaz
python pokoj.py --demo
```

Wynik ląduje w folderze `<nazwa_skanu>_pokoj` obok pliku skanu: `raport.txt`, `plan.png`, `podglad.png`, model pokoju (OBJ/PLY) i pokolorowana chmura. Zakłada pokój prostokątny. Skan częściowy działa, ale brakujące ściany są tylko „co najmniej”.

Kalibracja z przykładowego skanu jest już w `kalibracja.json` i skrypt stosuje ją sam (firmware jej nie wgrywa):

`tilt_deg_true = 0.937 * tilt + 4.8`, opóźnienie pan ok. **−0,95°** (w pliku dokładniej: skala 0,9369, offset +4,83°).

### Schemat / sprzęt

Płytka: **ESP32-C6-DevKitC-1**. Piny GPIO:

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

Geometria głowicy wpisana we firmware i w `pokoj.py`: Luna **47,7 mm** w bok od osi pan, soczewka **11,5 mm** przed osią tilt.

### Modele 3D

Drukowane (PLA, 0,2 mm, 3 obwody, 20–30% wypełnienia), folder `modele`:

| Plik | Jak na stół |
|---|---|
| `obudowa_dol.stl` | dnem na stole, bez podpór |
| `obudowa_pokrywa.stl` | **góra na stole** (kołnierzem do góry) |
| `wieza_tcst.stl` | stopą (czopem) na stole |
| `flaga_v3.stl` | płaska tarcza na stole, łuk do góry |
| `adapter_luna_sg90.stl` | leżąc na tylnej ściance płyty Luny |

Adapter jest tą częścią, która siedzi na wydrukowanej głowicy: dwa otwory trafiają w ślepe Ø2,9 z tyłu `na_lune.stl`, soczewka 11,5 mm przed osią, środek Luny 47,7 mm od osi pan — te same liczby co `LATERAL_M` / `LENS_FWD_M` w firmware.

`modele\stlnowy\` to siatki, wokół których liczona była obudowa. Zostają bez zmian, nie drukuje się ich od nowa: `na_serwo Copy.stl` (blok serwa), `na_lune.stl` (koszyk Luny), `na_nema.stl` (kubek silnika), `zabezpieczeniw.stl`.

---

## English

Final set: WiFi firmware (ESP32-C6), scan post-processing, the meshes that were printed, and one example scan. Layout is in the tree at the top.

### Flashing

1. **12 V off.** USB is only for flashing.
2. Open `firmware` in PlatformIO (board `esp32-c6-devkitc-1`) and Upload.
3. Unplug USB. Runtime needs **12 V only**.

The scanner’s own network: **SKANER** / **skaner123**. Page: **http://192.168.4.1** (a phone may say “no internet” — stay connected). A green dot means the page is linked.

Optional home WiFi: set `STA_SSID` and `STA_PASS` at the top of `src\main.cpp` before upload. If the home network does not answer within 15 s, the scanner still starts its own AP. On the home LAN: `http://skaner.local`.

If “Pan +90” (looking from above) turns the head **clockwise**, set `DIR_POSITIVE = false` in `main.cpp` and upload again. Otherwise the cloud is mirrored.

### Page and scan

Home the head, then scan. Short test: pan −180…180 step 3, tilt −20…40 step 4. Download the CSV (or PLY).

### Post-processing

Drag a `.csv` (or `.ply`) onto `postprocessing\uruchom.bat`. The first run installs numpy, scipy, matplotlib, and open3d.

From a console, in `postprocessing`:

```
python pokoj.py skan.csv --pokaz
python pokoj.py --demo
```

Output is a folder `<scan_name>_pokoj` next to the scan file: `raport.txt`, `plan.png`, `podglad.png`, a room mesh (OBJ/PLY), and a colored cloud. It assumes a rectangular room. A partial scan still runs; missing walls are reported as “at least”.

Calibration from the example scan is already in `kalibracja.json`. The script applies it; the firmware does not:

`tilt_deg_true = 0.937 * tilt + 4.8`, pan lag about **−0.95°** (the file has the fit: scale 0.9369, offset +4.83°).

### Schematic / hardware

Board: **ESP32-C6-DevKitC-1**. GPIO:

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

Head geometry baked into the firmware and `pokoj.py`: Luna **47.7 mm** to the side of the pan axis, lens **11.5 mm** in front of the tilt axis.

### 3D models

Printed parts (PLA, 0.2 mm, 3 perimeters, 20–30% infill), folder `modele`:

| File | On the bed |
|---|---|
| `obudowa_dol.stl` | bottom down, no supports |
| `obudowa_pokrywa.stl` | **top face on the bed** (flange up) |
| `wieza_tcst.stl` | foot (spigot) down |
| `flaga_v3.stl` | flat disc down, arc up |
| `adapter_luna_sg90.stl` | lying on the back wall of the Luna plate |

The adapter is the part that matches the printed head: its two holes land in the blind Ø2.9 holes on the back of `na_lune.stl`, the lens is 11.5 mm in front of the tilt axis, and the Luna center is 47.7 mm off the pan axis — the same numbers as `LATERAL_M` / `LENS_FWD_M` in the firmware.

`modele\stlnowy\` holds the meshes the enclosure was designed around. They stay as printed; do not reprint them: `na_serwo Copy.stl` (servo block), `na_lune.stl` (Luna cage), `na_nema.stl` (motor cup), `zabezpieczeniw.stl`.
