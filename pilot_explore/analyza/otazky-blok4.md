při čtení [krok_a_benchmark.md](file;file:///e%3A/robotour/robot-platform/pilot_explore/analyza/krok_a_benchmark.md) jsem si uvědomil několik otázek:
1) Při běžné jízdě se robot pohybuje z jednoho místa daného gps sořadnicemi do druhého místa daného gps souřadnicemi. V takovém případě nedojde k uzavírání smyček? Robot vidí pořád nový a nový prostor? To znamená, že jediný kdo potřebu udržovat 3D sken je pilot_explore jako speciální případ, kdy dochází k průzkumu a robot se může pohybovat v prostředí se špatným příjmem gps. 
2) Drift interního Unitree L2, pomůže k dosažení lepšího výsledku narovnání lidarových dat používat informace z gnss-imu ?(E:\robotour\data\robot\gnss-imu\2026-11-05\14-36-43-rx.bin - 100Hz výstup)

---

Ran list gnss-imu source files and 2026-11-05 binary log
Analyzed readme.md:L1-60
Ran benchmark ODM + F9R gnss-imu DR vs RTK across Segments 1-4 of 2026-11-05
Analyzed light_fusion.py:L1-200
Analyzed esf_raw_handler.py:L1-91
Ran compare 114 ms window delta-yaw between L2 IMU and F9R IMU during sharp turns

Obě otázky míří přímo na podstatu architektury — a druhou jsem rovnou kvantitativně ověřil přímo nad daty z `2026-11-05`.

---

### 1) Potřebuje běžná GPS jízda (A → B) ukládat 3D skeny a dělat loop-closure?

**Ne — vaše úvaha je naprosto přesná.**

- **Při běžné misi A → B s GNSS (Maraton, Robotour):**
  - Robot jede stále do nového prostoru a smyčky neuzavírá. Absolutní drift odometrie po desítkách metrů za něj řeší GNSS.
  - Služba `9002` v tomto režimu **nepotřebuje ukládat žádné `3×3×3 m` bloky na disk ani dělat loop-closure**. Stačí jí pouze lehká **klouzavá RAM paměť**:
    - `SurfacePatch` (`12×12 m`) pro sjednocenou sjízdnost a překážky,
    - lokální klouzavá voxelová mapa (`~25 m` kolem robota, staré voxely za robotem se zahazují) pro případ krátkodobého výpadku GPS (most, tunel, husté stromy).
- **Kdy má `AnchorBlockStore` (ukládání 3D bloků) smysl:**
  - Primárně pro **`pilot_explore`** (průzkum bez GNSS, návraty, křížení cest a tvorba konzistentního mapového podkladu pro `MAPS`), případně v budoucnu pro opakovanou jízdu v předem zmapované GPS-denied budově/areálu.
- **Architektonický závěr:** Ukládání `3×3×3 m` bloků a loop-closure ve službě `9002` udělejme čistě **na vyžádání (opt-in)** — při běžné jízdě nedělá nic (nulový zápis na SSD, nulová režie), aktivuje se až příkazem `SAVE_ANCHOR` / `MATCH_ANCHOR` z `FUSION` / `pilot_explore`.

---

### 2) Pomůže pro narovnání LiDARu (`Deskewing`) a `LIDAR-ODO` používat `gnss-imu` (ZED-F9R, 100 Hz) místo interního IMU Unitree L2?

**Ano — a rozdíl je zásadní.** Porovnal jsem přímo na záznamu `2026-11-05` interní IMU z L2 oproti výstupu služby [gnss-imu](file:///e:/robotour/robot-platform/gnss-imu/readme.md) (`light_fusion.py` / `esf_raw_handler.py`, která už na 100 Hz zpracovává `UBX-ESF-RAW` z `14-36-43-rx.bin` a publikuje `GYRO` na `20 Hz`):

#### A) Co jsme naměřili přímo v jednom skenu (`114 ms` okno pro deskewing) na Úseku 3 (ostré zatáčky až `71°/s`):
- Rozdíl úhlu otočení $|\Delta\text{yaw}_{\text{L2}} - \Delta\text{yaw}_{\text{F9R}}|$ za `114 ms`:
  - celkově: medián **`0,23°`**, p95 **`0,88°`**, max **`2,50°`**,
  - v ostrých zatáčkách (`> 17,5°/s`): medián **`0,61°`**, p95 **`1,85°`**, max **`2,50°`** (na `10 m` vzdálenosti je `2,5°` rozmazání **`44 cm`** uvnitř jediného skenu!).
- **Klíčová příčina odhalená z dat:** v prudkých zatáčkách (`> 26°/s`) vykazoval poměr `Δyaw_L2 / Δyaw_F9R` medián jen **`0,866`** (průměr `0,846`) — tj. interní gyro L2 přepočtené přes `R_BL` podměřovalo rotaci o **~13–15 %** (navíc oproti F9R trpí ~`20×` vyššími vibracemi od motoru vrchlíku a tepelným driftem `~0,35°/s`, a jeho akcelerometr nemá kalibrovaný horizont).
- Naproti tomu **ZED-F9R (`gnss-imu`)** leží pevně na šasi bez motorových vibrací a v [light_fusion.py](file:///e:/robotour/robot-platform/gnss-imu/light_fusion.py#L96-L169) už přímo počítá kalibrovaný `bias_z`, `pitch` i `roll` proti gravitaci!

#### B) Přímé srovnání na všech 4 úsecích `2026-11-05` (chyba vůči RTK GNSS):

| Úsek (`2026-11-05`) | Délka | `ODM + L2 IMU DR` (finální) | `LIDAR-ODO` s L2 IMU (`@50 m` / finální) | **`ODM + F9R IMU (20 Hz)` (`@50 m` / `@100 m` / finální)** | Drift `yaw` F9R vs. FUSION |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Úsek 1** (`150..240 s`) | `135 m` | `45,91 m` | `1,53 m` / `9,02 m` | **`0,38 m` / `0,77 m` / `0,92 m`** | **`-0,67°`** (L2: `+34,2°`) |
| **Úsek 2** (`380..470 s`, `48°/s`) | `125 m` | `15,15 m` | `1,12 m` / `3,83 m` | **`0,48 m` / `1,15 m` / `1,55 m`** | **`-2,23°`** (L2: `+6,5°`) |
| **Úsek 3** (`1530..1620 s`, `71°/s`) | `133 m` | `21,98 m` | `4,73 m` / `18,86 m` | **`0,62 m` / `1,51 m` / `2,00 m`** | **`-4,41°`** (L2: `+24,7°`) |
| **Úsek 4** (`5445..5600 s`, smyčka) | `189 m` | `17,71 m` | **`0,70 m` / `1,76 m`** | `1,25 m` / `3,74 m` / `4,25 m` | `-10,48°` |

#### Závěr k otázce 2:
1. **Ano — nahrazení L2 IMU výstupem z `gnss-imu` (F9R) pro deskewing, vyrovnání řezů (`pitch`/`roll`) a predikci `T_pred` odstraní hlavní chybu na Úseku 3** (13–15% podměření otáček a `~2,5°` rozmazání v zatáčkách) i drift `pitch` na rampách.
2. **A současně je krásně vidět přínos kombinace obou:** na Úseku 4 (po 90 min jízdy, kdy se už u F9R nakumuloval bias `-10,5°` a `ODM + F9R` ujelo na `4,25 m`) udrželo `LIDAR-ODO` chybu na **`0,70 m @ 50 m` a `1,76 m @ 189 m`**.
3. **Praktický detail pro implementaci (`gnss-imu` → `9002`):**
   - Aktuálně [esf_raw_handler.py](file:///e:/robotour/robot-platform/gnss-imu/handlers/esf_raw_handler.py#L63-L83) čte všech 6 os (`gyroX, gyroY, gyroZ, accX, accY, accZ`) na **100 Hz**, ale ZMQ publikuje jen `20 Hz` (`wz, delta_yaw, pitch, roll`, bez `wx, wy`).
   - Pro špičkový deskewing ve službě `9002` stačí buď:
     - **A)** rovnou v `lidar_replay` otestovat stávající `20 Hz` topic `GYRO` z `logger-14-36-00.dat` (plus případně `100 Hz` z `14-36-43-rx.bin`) a změřit přesný skok v přesnosti na Úsecích 1–4,
     - **B)** v živé službě `gnss-imu` (`9016`) doplnit do ZMQ i **100 Hz** lehkou zprávu (nebo rozšířit `GYRO` o `wx, wy` v °/s) a v `9002` používat `gnss-imu` jako primární IMU a interní L2 IMU jen jako automatický fallback při výpadku `gnss-imu`.

Chcete, abychom teď v rámci Kroku A rovnou doplnili podporu `gnss-imu` (20 Hz z loggeru / 100 Hz z `14-36-43-rx.bin`) do `lidar_replay` a ověřili reálné zlepšení na Úsecích 1–4 ještě před přechodem na Krok B?