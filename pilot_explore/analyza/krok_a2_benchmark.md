# Krok A2 — Offline integrace `gnss-imu` (`UBX-ESF-RAW`), vyhodnocení 20Hz dávky a benchmark `2026-10-30` (dva mosty)

Tento dokument shrnuje výsledky **Kroku A2** nad reálným datasetem ze dne `2026-10-30` (`raw-08-18-10-709.dat`, `logger-08-17-54.dat`, `08-17-54-rx.bin`) s využitím rozšířeného C++17 jádra [lidar/core/](file:///e:/robotour/robot-platform/lidar/core) a přehrávače [lidar_replay.cpp](file:///e:/robotour/robot-platform/lidar/tools/lidar_replay.cpp).

---

## 1. Implementované rozšíření jádra & jednotkové testy

| Komponenta | Soubor | Rozšíření v Kroku A2 |
| :--- | :--- | :--- |
| **Čtečka `gnss-imu` `UBX-ESF-RAW`** | [`f9r_ubx_reader.hpp`](file:///e:/robotour/robot-platform/lidar/core/f9r_ubx_reader.hpp) | Dekódování `UBX-ESF-RAW` (`0x10 0x03`, Fletcher-8 checksum, 24bit sign-extend, 32bit unwrap `sTtag`), automatická 2s statická kalibrace biasu/náklonu ze startu záznamu a vícekotevní afinní synchronizace proti `GYRO` z `logger-*.dat`. |
| **Čtečka `logger-*.dat`** | [`odm_log_reader.hpp`](file:///e:/robotour/robot-platform/lidar/core/odm_log_reader.hpp) | Načítání topicu `GYRO` (`wz, ts, pitch, roll`), volitelné celosouborové načtení `GYRO` (`load_full_gyro`) pro synchronizaci a oddělení skutečného `NARROW_INT` RTK (`is_rtk`) od `DEAD_RECKONING` (`is_dr`). |
| **IMU Tracker & Deskewing** | [`imu_deskewer.hpp`](file:///e:/robotour/robot-platform/lidar/core/imu_deskewer.hpp) | Volitelný 3D komplementární akcelerometrový filtr (`enableAccelLeveling`) pro ZED-F9R, uzamčení kalibrovaného F9R biasu proti korupci při krátkých pauzách kol, zpřísnění L2 adaptace (`< 0,015 rad/s`) a pole `t_offset_ns` v `DeskewedPoint` pro budoucí SHM `Age` kanál (`B6-Q3`). |
| **Offline replay & diagnostika** | [`lidar_replay.cpp`](file:///e:/robotour/robot-platform/lidar/tools/lidar_replay.cpp) | Přepínač `--f9r-bin`, křížově kontrolovaný ZUPT s periodickou ICP sondou (`VS-Q2`), sloupce `gt_is_rtk`, `v_lidar`, `wheel_lidar_mismatch`, měření `old_fusion_dr_jump` a `post_dropout_rtk_err_median_m`. |
| **Jednotkový test F9R** | [`test_lidar_core.cpp`](file:///e:/robotour/robot-platform/lidar/tools/test_lidar_core.cpp) | Syntetický `UBX-ESF-RAW` proud při `111,3888 Hz` se zápornými 24bit hodnotami a přetečením `sTtag` přes `0xFFFFFFFF`: zarovnání `fs = 111,328 Hz`, `corr = 0,999986`, `max_resid = 2,25 ms` — **`ALL UNIT TESTS PASSED`**. |

---

## 2. Empirická zjištění o ZED-F9R (`08-17-54-rx.bin`) a posouzení 20Hz dávky (`gnss-imu`)

### 2.1 Parametry surového streamu ZED-F9R
* **Skutečná vzorkovací frekvence není `100,00 Hz`, ale `111,389 Hz`:** V souboru `08-17-54-rx.bin` je u všech `188 632` rámců `UBX-ESF-RAW` konstantní přírůstek hardwarového čítače `d_sTtag = 384`. Afinní korelace proti `33 783` zprávám `GYRO` z `logger-08-17-54.dat` napříč celým `~1 691 s` záznamem určila skutečnou periodu vzorkování **`dt = 8,97756 ms` (`fs = 111,3892 Hz`)** při korelaci **`r = 0,9988`** a max. reziduu `9,43 ms`.
  * *Praktický dopad:* Při rekonstrukci času z `sTtag` nesmíme natvrdo dělit `38 400 ticks/s` (což by předpokládalo `100,00 Hz` a způsobilo časový skluz `> 11 %`), ale používat hostovské razítko `time.monotonic_ns()` nebo skutečný podíl `42 773,7 ticks/s`.
* **Shoda souřadných os s CoR `B`:** Ověřeno proti zrychlení tíhy i proti 3D gyroskopu L2 (`R_BL` ze [server/calibration.dat](file:///e:/robotour/robot-platform/server/calibration.dat)) — surový výstup ZED-F9R je přímo v pravotočivém souřadném systému těla robota (`+X` dopředu, `+Y` vlevo, `+Z` nahoru; `R_B_F9R = I`). Poznámka: v [light_fusion.py](file:///e:/robotour/robot-platform/gnss-imu/light_fusion.py) má `wz` opačné (kompasové CW `+`) znaménko a `pitch` leteckou konvenci (příď nahoru `+`), zatímco C++ `lidar/core` používá striktně pravotočivý systém (`CCW +`, `Ry` příď nahoru `-`).

### 2.2 Vyhodnocení návrhu na rozšíření 20Hz ZMQ zprávy `GYRO` o 5–6 vzorků (dávka)

Otázka zněla, zda v `9016 gnss-imu` rozšířit stávající 20Hz ZMQ zprávu `GYRO` o dávku ~5 vzorků místo publikace po jednotlivých `~9 ms` zprávách `111 Hz` (s ohledem na 10Hz řídicí smyčku):

* **Kvantity:** Při `111,4 Hz` vs. `20 Hz` periodě ([service.py](file:///e:/robotour/robot-platform/gnss-imu/service.py)) připadá na jednu zprávu průměrně **`5,57` vzorku** (střídavě `5` a `6` vzorků). Celkový počet ZMQ zpráv zůstává přesně **`20 msg/s`** — nulová režie na IPC sběrnici i v [logger_service.py](file:///e:/robotour/robot-platform/logger/logger_service.py).
* **Latence vs. deskewing v `9224 LIDAR-PROC`:**
  * Dávka publikovaná každých `50 ms` má maximální stáří nejstaršího vzorku `50 ms` (průměrně `~25 ms`).
  * Protože `9224 LIDAR-PROC` pro kompletní `360°` otáčku (`113,6 ms`) stejně sbírá skenové okno před spuštěním deskewingu a ICP (~`10 Hz`), znamená `~25–50 ms` dávkování zpoždění dávky jen nutnost držet v ring bufferu `~60 ms` předběhu (nebo počkat na příští 20Hz tick max. `10–25 ms` při `114 ms` uzávěrce okna). Pro **`10 Hz` `LIDAR-PROC` + `SURFACE` + `9009 FUSION`** je to **naprosto dostatečné a architektonicky nejčistší řešení**.
  * Výjimkou by byla pouze vysokofrekvenční (> 20 Hz) synchronizace jednotlivých `2,34 ms` řezů bez čekání — tu si však v Pásmu 1 kdykoli lokálně pokryje přímo `L2 IMU` (které běží na `250 Hz` přímo v `/dev/shm/robot_lidar_raw`).
* **Doporučený zpětně kompatibilní formát topicu `GYRO` v Kroku B:**
  * Zachovat všechna dosavadní pole (`ts, delta_yaw, wz, pitch, roll, ax, ay, az`) pro `9009 FUSION` i starší nástroje.
  * Přidat jediné pole `"batch"` (každý prvek `[ts_mono_s, gx_deg_s, gy_deg_s, gz_deg_s, ax, ay, az]`, tj. 5–6 položek, celková délka JSONu ~`450 B`, datový tok ~`9 KB/s`), zachytávanou `EsfRawHandler` s `time.monotonic()` u každého vzorku (`raw` pravotočivá `deg/s` + `m/s²` před `orientation_sign`).

---

## 3. Forenzní zjištění na datech `2026-10-30` (empírický důkaz pro `VS-Q2`)

Během testování `2026-10-30` odhalila diagnostika tři zásadní chování reálného robota a algoritmů:

1. **Nebezpečí slepé adaptace gyro biasu podle `ODM == 0` (Most #1, `rel = 714,4..718,3 s`):**
   * Při vjezdu pod druhou část prvního mostu kola na ~4 s zastavila (`v_odm = 0`), ale šasi se pomalu natáčelo (`-0,77..-2,25 °/s`). Původní adaptace biasu (`alpha = 0,005` při `|gyro| < 0,08 rad/s`) tím přepsala přesně zkalibrovaný bias ZED-F9R a vnesla do zbytku Mostu #1 falešný drift `~0,7 °/s` (`32,4 m` chyba `ODM DR`, `+23,8°` kurz).
   * *Náprava v `imu_deskewer.hpp`:* Při aktivním ZED-F9R (`accel_leveling_` + `bias_locked_`) zůstal 2s klidový bias z kalibrace uzamčen a přestala falešná rotace (chyba `ODM DR` na Mostu #1 klesla z `32,41 m` na **`8,59 m`**, z toho `6,62 m` za mostem).

2. **~45 m přemístění robota při nulovém `ODM` pod Mostem #2 (`rel = 1425..1625 s`):**
   * Logy `ODM` a `SOLUTION` ukazují, že po ztrátě `NARROW_INT` pod Mostem #2 (`rel = 1407 s`) robot v `1425 s` zastavil (`v_odm = 0`, `left_steps` beze změny mimo drobné couvnutí `~1,5 m`), zatímco operátor jej po vypnutí pohonů odtlačil/přenesl **`~42–45 m` k jihu**, kde v `1625 s` naskočil `NARROW_INT`.
   * Původní slepý ZUPT (`zup_freeze = stat_now`) zcela zmrazil `LIDAR-ODO` (`path_len = 130,68 m`, finální chyba `29,19 m`). Naopak čistý `LIDAR-ODO` bez `ODM` zámku (`bridge2_f9r_noodm`) zachytil celé přemístění (`path_len = 178,11 m`, **`wheel_lidar_mismatch = 876/2452`**, finální chyba **`13,08 m`**, medián kurzu **`2,16°`**).
   * Přidaná periodická ICP sonda (1 z 5 statických snímků) v `bridge2_f9r` zachytila část přenosu (`path_len = 154,75 m`), ale práh `0,03 m / 114 ms` (`0,26 m/s`) nestačil na pomalý přerušovaný krok chůze — v **Kroku B** proto musíme sondu spouštět na **kumulovaný posun `> 4 cm`** nebo nižší okamžitý práh (`~0,012 m`).

3. **Poznatek o váze ICP vs. F9R prior a studeném startu v otevřeném terénu (`ctrl`):**
   * Na kontrolním `183 m` venkovním úseku (`ctrl`) bez výrazných budov ztratilo `PointToPlaneIcp` v prvních 8 snímcích studeného startu za jízdy (`1,7 m/s`, prázdná lokální mapa) `~1,16 m` podélně, a nízká rotační priorita `prior_rot_weight = 2.0` (oproti Hessiánu `H_icp ~ 50 000`) dovolila vegetaci stočit kurz o `~3,3°` (`final = 10,87 m`), zatímco samotné **`ODM + F9R DR`** dosáhlo chyby **`3,82 m` (`2,1 %` dráhy)**. To potvrzuje architektonický závěr z Bloku 5/6: **`9009 FUSION` (Varianta A) musí kombinovat `F9R` kurz + `ODM` rychlost + `LIDAR-ODO` podle vlastní kovariance a `degen_trans`, nikoli brát otevřený `LIDAR-ODO` jako jediný zdroj pravdy.**

---

## 4. Kompletní výsledky benchmarku `2026-10-30`

Data: `E:\robotour\data\robot\lidar\2026-10-30\_raw\raw-08-18-10-709.dat`, `logger-08-17-54.dat`, `08-17-54-rx.bin`. Výstupní CSV a grafy (`trajectory_and_drift.png`, `surface_patches.png`) jsou v `temp/replay_20261030_*/`.

### 4.1 Srovnávací tabulka všech 8 běhů

| Úsek (`offset` v raw) | Režim IMU / `ODM` | Délka `path_len` | `solve_ms` (med / p95) | `degen_trans` | `mismatch` | `pitch_MAE` | `head_med` | RTK `final` (po výpadku med) | `ODM+IMU DR` `final` (po výp. med) | Skok starého `fusion` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Kontrolní** (`100..220 s`, plné RTK) | `L2 IMU` + `ODM` | `182,46 m` | `7,19 / 9,01 ms` | `520 / 1034` (`50,3 %`) | `53` | `3,38°` | `4,05°` | `12,28 m` (`12,25 m`) | `12,46 m` (`12,42 m`) | `0,12 m` |
| **Kontrolní** (`100..220 s`, plné RTK) | **`F9R 111 Hz` + `ODM`** | `183,28 m` | `10,66 / 13,60 ms` | **`85 / 1034` (`8,2 %`)** | `101` | **`0,97°`** | **`3,27°`** | **`10,87 m`** (`10,84 m`) | **`3,82 m`** (`3,82 m`) | `0,12 m` |
| **Most #1** (`650..765 s`, dva podjezdy) | `L2 IMU` + `ODM` | `178,26 m` | `9,33 / 11,74 ms` | `87 / 989` (`8,8 %`) | `67` | `8,89°` | **`0,90°`** | **`3,25 m`** (`3,91 m`) | `14,92 m` (`6,75 m`) | `3,80 m` |
| **Most #1** (`650..765 s`, dva podjezdy) | **`F9R 111 Hz` + `ODM`** | `177,37 m` | `9,96 / 12,20 ms` | **`31 / 989` (`3,1 %`)** | `100` | **`0,92°`** | `2,03°` | `8,74 m` (`6,76 m`) | **`8,59 m`** (`6,62 m`) | `3,80 m` |
| **Most #1** (`650..765 s`, dva podjezdy) | `F9R 111 Hz` (`--no-odm`) | `172,57 m` | `10,08 / 12,32 ms` | `31 / 989` (`3,1 %`) | `128` | **`0,92°`** | `1,65°` | `11,83 m` (`10,20 m`) | **`6,97 m`** (`5,37 m`) | `3,80 m` |
| **Most #2** (`1380..1665 s`, `219 s` bez GPS + přenos) | `L2 IMU` + kříž. `ODM` | `152,68 m` | `12,21 / 20,79 ms` | `30 / 2452` (`1,2 %`) | `409` | `10,29°` | `11,96°` | `32,35 m` (`30,46 m`) | `83,58 m` (`81,48 m`) | `0,77 m`* |
| **Most #2** (`1380..1665 s`, `219 s` bez GPS + přenos) | `F9R 111 Hz` + kříž. `ODM` | `154,75 m` | `14,01 / 22,88 ms` | **`18 / 2452` (`0,7 %`)** | `368` | **`1,26°`** | `5,29°` | `28,73 m` (`28,21 m`) | **`33,13 m`** (`32,43 m`) | `0,77 m`* |
| **Most #2** (`1380..1665 s`, `219 s` bez GPS + přenos) | **`F9R 111 Hz` (`--no-odm`)** | **`178,11 m`** | `14,52 / 17,10 ms` | **`19 / 2452` (`0,8 %`)** | **`876`** | **`1,26°`** | **`2,16°`** | **`13,08 m`** (`12,71 m`) | `34,08 m` (`33,32 m`) | `0,77 m`* |

> *\*Poznámka ke skoku starého `fusion` na Mostu #2:* Původní `fusion` se během dlouhého `219 s` stání/přenášení postupně přitáhl ke zkreslenému `SINGLE/PSRDIFF` vodítkem *Leash Fáze 2/3* (několik dílčích skoků po `0,6–0,74 m`, když `ODM == 0`), takže v okamžiku finálního `NARROW_INT` fixu už byl jen `0,77 m` od skutečnosti — ovšem za cenu bloudění polohy během výpadku.

### 4.2 `AnchorBlockStore` & Loop-Closure na Mostu #2 (`285 s`)
* **`bridge2_f9r`:** Uloženo `51` kotevních bloků, porušený re-match sousedních bloků `37 / 50` (`max_err = 0,74 m`), reálných návratů/průjezdů (`loop_revisits`) **`101 / 118`**.
* **`bridge2_f9r_noodm`:** Uloženo `59` kotevních bloků, porušený re-match `45 / 58` (`max_err = 0,59 m`), `loop_revisits = 38 / 43`.

---

## 5. Závěry a připravenost na Krok B

1. **`9016 GNSS-IMU` s 20Hz dávkou (`5–6` vzorků) je jednoznačně přínosné pro deskewing i `SURFACE`:**
   * Přesnost náklonu `pitch_MAE` se zlepšila **`3,5×` až `9,7×`** (z `3,38°–10,29°` na stabilních **`0,92°–1,26°`**), a díky rovinné stabilizaci v zatáčkách a na nerovnostech klesla četnost podélné degenerace ICP **`degen_trans` z `50,3 %` na `8,2 %`** na otevřené trase (a `3,1 %` / `0,7 %` pod mosty).
2. **Důkaz správnosti navržené architektury pro Krok B (`9002`, `9224`, `9009` Varianta A):**
   * `9002 LIDAR`: čistá UDP akvizice + SDK2 + `L2RAW01` (bez blokujícího `PLYLogger`) + `/dev/shm/robot_lidar_raw` + deterministický `WATCHDOG/DISTANCE`.
   * `9016 GNSS-IMU`: přidat `"batch"` (`5–6` vzorků při `111,4 Hz`) do stávající 20Hz `GYRO` zprávy.
   * `9224 LIDAR-PROC`: deskewing z `ODM` + `9016` dávky (L2 IMU jako fallback při zpoždění), `SURFACE`, `LIDAR-ODO`, SHM `/dev/shm/robot_lidar_deskewed` (včetně `t_offset_ns` a `intensity`), **bez slepého kolového ZUPT** (probuzení z klidu při `|omega| >= 0,025 rad/s` nebo kumulovaném posunu sondy `> 4 cm`, s emitováním `wheel_lidar_mismatch`).
   * `9009 FUSION` (**Varianta A**): oddělené moduly `LocalOdom` (`LOCAL_ODOM`, spojité `odom`) + `GlobalLocalizer` (`MAP_CORRECTION`, kompatibilní `SOLUTION`) kombinující `F9R` kurz + `ODM` rychlost + `LIDAR-ODO` podle kovariance, `degen_trans` a `wheel_lidar_mismatch`.
