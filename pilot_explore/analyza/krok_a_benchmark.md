# Krok A — Implementace C++17 jádra `lidar/core/` a benchmark nad reálnými záznamy

Tento dokument shrnuje kompletní realizaci a výsledky **Kroku A** podle plánu pro [pilot_explore](file:///e:/robotour/robot-platform/pilot_explore). Všechny experimenty proběhly čistě nad novým C++17 jádrem a offline záznamy bez zásahu do stávající ostré služby [robot_lidar_tcp.cpp](file:///e:/robotour/robot-platform/lidar/robot_lidar_tcp.cpp).

---

## 1. Implementované komponenty

| Oblast | Cesta / Soubory | Účel |
| :--- | :--- | :--- |
| **Archiv původního `lidar/`** | [`_obsolete/lidar-v1/`](file:///e:/robotour/robot-platform/_obsolete/lidar-v1/ARCHIVED.md) | Úplná záloha původních zdrojů (`9002` + `9222` + `9223`) před přepisem. |
| **Synchronizace `ODM`** | [`drive/handlers/odm_handler.py`](file:///e:/robotour/robot-platform/drive/handlers/odm_handler.py), [`drive/tests/test_odm_handler.py`](file:///e:/robotour/robot-platform/drive/tests/test_odm_handler.py) | Do ZMQ topicu `ODM` doplněno pole `"host_mono_ns": time.monotonic_ns()` v ns Jetson `CLOCK_MONOTONIC` pro synchronní replay s `L2RAW01`. |
| **3D matematika & řešič** | [`lidar/core/math3d.hpp`](file:///e:/robotour/robot-platform/lidar/core/math3d.hpp) | `SE3d`, `expSO3`/`logSO3`, `expSE3`/`logSE3`, RPY, Gaussův řešič `6×6` a Jacobiho vlastní čísla `3×3` / `6×6` bez externích závislostí. |
| **Kalibrace & CoR samomaska** | [`lidar/core/calibration.hpp`](file:///e:/robotour/robot-platform/lidar/core/calibration.hpp) | Načtení `CALIBRATION_V1`/`V2`, posun LiDARu **`+0,37 m`** na střed osy kol (CoR rámec `B`) a ořezová maska podvozku `x ∈ [-0,33; +0,60] m`, `y ∈ [-0,35; +0,35] m`, `z ∈ [-0,20; +1,40] m` (body nad `1,40 m` zůstávají pro `LIDAR-ODO`). |
| **Čtečka `L2RAW01` a `ODM`** | [`lidar/core/l2_raw_reader.hpp`](file:///e:/robotour/robot-platform/lidar/core/l2_raw_reader.hpp), [`lidar/core/odm_log_reader.hpp`](file:///e:/robotour/robot-platform/lidar/core/odm_log_reader.hpp) | Proudové binární dekódování paketů (`Point = 1044 B`, `IMU = 80 B`) se zachováním všech `300` slotů řezu; parsování `ODM` (`mm/s`, faktor `1,05`, 80 ms ZUPT) a RTK/FUSION ground-truth. |
| **IMU tracker & Deskewing** | [`lidar/core/imu_deskewer.hpp`](file:///e:/robotour/robot-platform/lidar/core/imu_deskewer.hpp) | `L2ImuTracker` (`R_BL · (gyro_L - bias_L)` s ZUPT adaptací biasu výhradně v klidu + 20s komplementární filtr náklonu pro vyrovnání řezů); `MotionDeskewer` (`levelSlice` + spojitý `SE(3)` deskewing otáčky s pákovým ramenem `37 cm`). |
| **Sjednocená sjízdnost** | [`lidar/core/surface_analyzer.hpp`](file:///e:/robotour/robot-platform/lidar/core/surface_analyzer.hpp) | Intra-slice derivace (`step = 4,0 cm`, `slope = 18°`, `roughness = 7,0 cm`, `clearance = 1,40 m`), průběžné sledování výšky země podél řezu na rampách, filtr 1bodových stébel trávy, ego-motion warping `12×12 m @ 10 cm` s hit/miss mazáním dynamických překážek a extrakce 3D hranic. |
| **Voxelový `LIDAR-ODO` & Bloky** | [`lidar/core/lidar_odo_icp.hpp`](file:///e:/robotour/robot-platform/lidar/core/lidar_odo_icp.hpp), [`lidar/core/anchor_block_store.hpp`](file:///e:/robotour/robot-platform/lidar/core/anchor_block_store.hpp) | Voxelizovaný Point-to-Plane ICP (KISS-ICP styl, Geman-McClure, líná per-voxel cache rovin, ZUPT freeze, detekce degenerace z vlastních čísel Hessiánu) + `.blk` (`BLK01`) kotevní bloky a loop-closure matching. |
| **Testy & CLI Replay & Grafy** | [`lidar/tools/test_lidar_core.cpp`](file:///e:/robotour/robot-platform/lidar/tools/test_lidar_core.cpp), [`lidar/tools/lidar_replay.cpp`](file:///e:/robotour/robot-platform/lidar/tools/lidar_replay.cpp), [`lidar/tools/plot_replay.py`](file:///e:/robotour/robot-platform/lidar/tools/plot_replay.py) | Sestavitelné přes [`lidar/CMakeLists.txt`](file:///e:/robotour/robot-platform/lidar/CMakeLists.txt) i přímo `g++ -O3 -std=c++17 -Wall -Wextra` bez varování. |

---

## 2. Výsledky unit testů

| Test | Příkaz | Výsledek | Klíčová naměřená hodnota |
| :--- | :--- | :---: | :--- |
| **`OdmHandler` (`host_mono_ns`)** | `python -m unittest drive/tests/test_odm_handler.py` | **PASS** | `1 test OK` (`0.001 s`), zachována všechna původní pole + `host_mono_ns > 0`. |
| **`math3d` & `calibration`** | `.\lidar\build\test_lidar_core.exe` | **PASS** | Chyba inverze/log `SE(3)` `< 1e-6`, posun masky `+0,37 m`, strop `2,0 m` nezamaskován. |
| **Syntetická `50 m` chodba + rampa** | `.\lidar\build\test_lidar_core.exe` | **PASS** | Chyba polohy po `49,9 m` = **`0,021 m` (`2,1 cm`)**, chyba rotace = **`0,051°`**; degenerace na holé rovině správně detekována (`min_eig_trans = 0`). |
| **`SurfaceAnalyzer` (scénáře)** | `.\lidar\build\test_lidar_core.exe` | **PASS** | Odfiltrované 1bodové stéblo trávy, `15°` rampa průjezdná, `23°` svah hazard, strop `2,0 m` průjezdný, dynamická překážka vymazána hit/miss. |
| **`AnchorBlockStore` (save/load/match)** | `.\lidar\build\test_lidar_core.exe` | **PASS** | Při poruše `(0,35 m, -0,25 m, 0,10 m, 8°)` návratová chyba **`0,0097 m` (`9,7 mm`)** a **`0,038°`**. |

---

## 3. Zásadní empirické zjištění z historických `L2RAW01` dat (`2026-11-05` i `temp/`)

Během forenzní analýzy záznamu `E:\robotour\data\robot\lidar\2026-11-05\_raw\raw-14-36-02-992.dat` (`1,41 GB`, `5 625 s`, `1 204 159` Point paketů a `1 404 891` IMU paketů) jsme odhalili **tři důležité fyzikálně-systémové skutečnosti**:

1. **Synchronní blokování `PLYLogger::dump()` ve starém `lidar-v1`:**
   - V záznamech `2026-11-05` (i `temp/`) blokovalo synchronní ukládání 5 MB `.ply` v [point_buffer.hpp](file:///e:/robotour/robot-platform/lidar/point_buffer.hpp#L211-L213) čtecí vlákno `loopRead()` každých cca **`1,25 s` na `365–520 ms`** (~74 pauz za 90 s).
   - Pakety se neztratily (`seq` `0..1023`), ale přitekly v burstu po `~0,45 ms` se shluklým host časem. Bez rekonstrukce času snímání (*unburstingu*) přes *queue-empty kotvy* klesla korelace gyra L2 s `F9R` (`gnss-imu`) na `0,53–0,76`; po unburstingu v `lidar_replay` vzrostla na **`0,869–0,965`**.
2. **Tepelný drift biasu interního IMU Unitree L2:**
   - I po odečtení přesného klidového biasu ze startu záznamu (`[+0,00188, -0,00014, +0,00090] rad/s`) se integrovaný `yaw` z L2 gyra rozcházel vůči `FUSION` kurzu o **`0,32–0,37°/s`** (`~25–34° / 90 s`). Pro krátké okno `114 ms` pro deskewing jde o chybu `< 0,04°`, pro dlouhodobé držení kurzu v zatáčkách bez GNSS však samotné L2 gyro nestačí — proto musí dlouhodobou fúzi kurzu ve `FUSION` držet primárně **ZED-F9R IMU (`gnss-imu`)**, zatímco `LIDAR-ODO` dodává geometrické $\delta SE(3)$ s kovariancí a příznakem degenerace.
3. **Kalibrace `server/calibration.dat` platí i pro `2026-11-05`:**
   - Ověřeno na rovině země před robotem v `t = 152 s`: normála roviny v rámci `C` je `[0,0020, 0,0222, 0,9998]`, průměrná výška `z = -0,8 cm` (`std = 2,34 cm`). Předsazení L2 o `0,37 m` před CoR i transformace `T_BL` přesně sedí.

---

## 4. Benchmark na reálných záznamech (`temp/` + `2026-11-05`)

Výstupy a vygenerované grafy (`trajectory_and_drift.png`, `surface_patches.png`) jsou uloženy lokálně v podsložkách `temp/replay_*/` (mimo git tracking).

### 4.1 Statický test zablokovaného robota (`temp/raw-08-16-24-235.dat` + `temp/logger-08-15-21.dat`)
- **Původní stav ([analysis.md](file:///e:/robotour/robot-platform/temp/analysis.md)):** Stará `TRAVERSABILITY` hlásila `776/777` buněk `cost = 100` a zablokovala robota na `50–70 cm` (`NO_PATH`, rychlost `0`).
- **Nové jádro (`lidar/core/`):**
  - Před příchodem operátora (`t < 50 s`): `trav_cells = 790..5121` sjízdných buněk, přední koridor čistý (**min. vzdálenost `4,07 m` od CoR**, medián `20 m`), odfiltrováno `375` izolovaných 1bodových výstřelků trávy, `0` falešných zastavení.
  - Příchod operátora (`rel_s ≈ 62–64 s`): detekován v předním koridoru na **`0,65–0,98 m`** od CoR.
  - Odchod operátora (`rel_s = 65–77 s`): hit/miss vrstva dynamickou překážku vymazala zpět na **`3,56 → 4,35 m`**.
  - Pozice při ZUPT klidu (`f = 0..275`): posun **`< 6 cm`**, finální chyba vůči RTK **`0,09 m`** (vs. `0,53 m` u `ODM DR`), `pitch_MAE = 0,84°`, `solve_ms p95 = 5,06 ms`.

### 4.2 Jízdní úseky ze záznamu `2026-11-05` (`raw-14-36-02-992.dat` + `logger-14-36-00.dat`)

| Úsek (`offset` v raw) | Režim | Snímky / Délka | `solve_ms` (med / p95) | Degenerace (`trans` / `rot`) | Chyba `@50 m` | Chyba `@100 m` | Finální chyba vs. RTK | Finální chyba `ODM+L2 IMU DR` | Med. chyba kurzu | `pitch_MAE` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Úsek 1** (`150..240 s`, převážně přímá trasa) | `ODM + IMU` | `777` / `136,3 m` | `6,98 / 9,01 ms` | `345` / `0` | **`1,53 m`** | `4,34 m` | `9,02 m` | `45,91 m` | `3,19°` | `4,42°` |
| **Úsek 1** (`150..240 s`) | `--no-odm` | `777` / `136,4 m` | `7,42 / 9,40 ms` | `360` / `0` | `7,89 m` | `12,90 m` | `19,66 m` | `15,49 m` | `8,17°` | `4,42°` |
| **Úsek 2** (`380..470 s`, zatáčky až `48°/s`) | `ODM + IMU` | `776` / `126,8 m` | `9,63 / 12,68 ms` | `66` / `0` | **`1,12 m`** | **`2,43 m`** | **`3,83 m`** | `15,15 m` | **`1,21°`** | `1,89°` |
| **Úsek 2** (`380..470 s`) | `--no-odm` | `776` / `133,2 m` | `9,13 / 12,44 ms` | `69` / `0` | `8,50 m` | `8,66 m` | `9,16 m` | `18,96 m` | `2,74°` | `1,89°` |
| **Úsek 3** (`1530..1620 s`, ostré manévry `71°/s`) | `ODM + IMU` | `775` / `133,3 m` | `12,05 / 18,21 ms` | `5` / `0` | `4,73 m` | `11,96 m` | `18,86 m` | `21,98 m` | `8,97°` | `1,84°` |
| **Úsek 3** (`1530..1620 s`) | `--no-odm` | `775` / `133,3 m` | `11,99 / 15,07 ms` | `2` / `0` | `4,39 m` | `11,09 m` | `17,60 m` | `21,44 m` | `8,32°` | `1,84°` |
| **Úsek 4 — Smyčka** (`5445..5600 s`, návrat `5460 ↔ 5585 s`) | `ODM + IMU` | `1337` / `189,3 m` | **`6,26 / 8,73 ms`** | `836` / `0` | **`0,70 m`** | **`2,76 m`** | **`1,76 m`** | `17,71 m` | **`1,36°`** | `2,06°` |

### 4.3 `AnchorBlockStore` & uzavření smyčky
- **Úsek 1 (otevřenější cesta, 45 kotev):** porušený re-match sousední kotvy (`±0,25 m`, `6°`) prošel u **`21 / 44`** dvojic s `max_err = 0,43 m` (zbylé dvojice neměly v `±6 m` boxu dostatek svislých 3D struktur v podélném směru `X`).
- **Úsek 4 — reálné křížení/návrat (`189 m`, 62 kotev):** porušený re-match `15 / 61` (`max_err = 0,41 m`), a při skutečném návratu na navštívené místo (`Δt > 30 s`, vzdálenost `< 4,5 m`) detekoval **`9 / 42`** úspěšných loop-closure zásahů `matchAnchor` při celkové chybě čistě open-loop `LIDAR-ODO` jen **`1,76 m` na `189,3 m` (`< 1 %` dráhy)**.

---

## 5. Vyhodnocení vůči cílům a doporučení pro Krok B

1. **Rychlost výpočtu (`solve_ms`):** Díky per-voxel cache rovin běží `PointToPlaneIcp` v rozmezí **`6,3–9,6 ms` medián** (`< 13 ms` p95 v normálním terénu), tedy bezpečně v rámci `10 Hz` (`100 ms` budget) i po nasazení na Jetson Orin Nano.
2. **Význam `ODM` deskewingu:** Na Úsecích 1 a 2 snížil `ODM + L2 IMU` deskewing chybu `@50 m` ze `7,9–8,5 m` (`--no-odm`) na **`1,12–1,53 m`** (a `0,70 m` na Úseku 4). Na Úseku 3 s prudkými otáčkami `71°/s` v terénu s řidšími 3D strukturami nestačí bez externího `F9R` gyra samotná krátkodobá `L2 IMU` stabilizace kurzu.
3. **Klíčové požadavky pro Krok B (živá služba `9002` + napojení na `FUSION` a `pilot_explore`):**
   - **Odstranit `PLYLogger` ze čtecí smyčky `loopRead()`** — `PLY` dump způsoboval `365–520 ms` výpadky přicházejících UDP dat; pro archivaci stačí existující `L2RAW01` (`raw_logger.hpp`).
   - **Nepoužívat `LIDAR-ODO` samostatně jako dlouhodobý kompas v otevřeném terénu:** `FUSION (9009)` by měl kombinovat rychlost `ODM` (`v_axle / 1,05`), `ZED-F9R IMU` (`gnss-imu` pro stabilní kurz `yaw`) a `LIDAR-ODO` (`δSE(3)` + kovariance + `degen_trans`), případně při dlouhých přímých/otevřených úsecích preferovat `ODM` pro podélnou osu `X`, kdy `LIDAR-ODO` hlásí `degenerate_trans = true`.
   - **Pro `AnchorBlockStore` loop-closure:** v otevřeném venkovním terénu (kde jsou svislé fasády/stromy dále než `3 m`) spojovat pro registraci sousední `3×3` bloky (větší kontext okolí), zatímco v budovách/tunelech bezpečně stačí jediný blok.
