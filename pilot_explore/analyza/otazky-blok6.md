# Otevřené otázky – Blok 6: Principiální architektura zón, hranice služeb a multimodální integrace (LiDAR + Kamera + FUSION)

> **Kontext:** Navazuje na [otazky-blok5.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/otazky-blok5.md) a návrh fúze ve studii [fuze-lidar-camera.pdf](file:///e:/robotour/robot-platform/pilot_explore/analyza/fuze-lidar-camera.pdf). Cílem tohoto dokumentu je stanovit čistou, principy řízenou dekompozici platformy tak, aby bylo možné postupně nasadit **deskewing + LIDAR-ODO + SURFACE** a později bez přepisování existujících služeb připojit **V-ODO**, **6kanálový multimodální tenzor (YOLO-Pose)** i **3D SLAM mapování**.

---

## 1. Čtyři principiální pásma platformy

Místo dělení podle konkrétních projektů dává smysl rozdělit celý softwarový stack do čtyř přísně oddělených pásem, kde data tečou **pouze směrem shora dolů** (striktní DAG bez zpětných cyklů):

1. **Pásmo 1 — Senzorové brány (Sensor Gateways):**
   * *Pravidlo:* **1 hardware nebo externí zdroj = 1 izolovaná služba.** Nulové mezisenzorové závislosti (např. `LIDAR` nečte `ODM` ani `FUSION`, `FUSION` nečte surové UDP pakety LiDARu ani syrové bajty kamery).
   * *Úkol:* Příjem z hardware, časové razítkování (`host_mono_ns`), zápis do SHM / ZMQ a nahrávání surových dat pro offline replay (`L2RAW01` v [raw_logger.hpp](file:///e:/robotour/robot-platform/lidar/raw_logger.hpp)).
   * *Zástupci:* `9001 CAMERA-STEREO` ([camera_service.py](file:///e:/robotour/robot-platform/camera-stereo/camera_service.py)), `9002 LIDAR` ([robot_lidar_tcp.cpp](file:///e:/robotour/robot-platform/lidar/robot_lidar_tcp.cpp)), `9003 DRIVE` ([odm_handler.py](file:///e:/robotour/robot-platform/drive/handlers/odm_handler.py)), `9016 GNSS-IMU` ([gnss-imu/readme.md](file:///e:/robotour/robot-platform/gnss-imu/readme.md)), služby GNSS.
   * *Bezpečnostní výjimka („Mícha“):* Z Pásma 1 vychází z `9002 LIDAR` jednoduchý deterministický C++ bezpečnostní kanál `WATCHDOG/DISTANCE` přímo ze surového řezu (nezávislý na AI, SLAMu i odometrii), aby žádná porucha vyšších vrstev nemohla zablokovat nouzové zastavení.

2. **Pásmo 2 — Zóna integrace a transformace (Acyklický DAG):**
   * *Pravidlo:* Čistě datová konverze ze surových senzorů na fyzikální veličiny, geometrické řezy, inkrementální odometrii ($\delta SE(3)$) a jednu jedinou autoritu pro pózu robota (`9009 FUSION`, [fusion/readme.md](file:///e:/robotour/robot-platform/fusion/readme.md)).
   * *Zástupci:* `VISION` (čára z obrazu), `9224 LIDAR-PROC` (deskewing + `SURFACE` + `LIDAR-ODO`), budoucí `V-ODO` (vizuální odometrie z `vision_shm_combined`), `9009 FUSION` a výše nad pózou sedící `PERCEPTION-TENSOR` (6kanálový tenzor pro neuronovou síť) a opt-in `9225 SLAM-MAP`.

3. **Pásmo 3 — Piloti (Chování a lokální plánování):**
   * *Pravidlo:* Čtou sjednocený stav světa z Pásma 2 (`FUSION` póza, `SURFACE` mapa sjízdnosti, vektor cesty / výstup neuronové sítě) a vydávají příkazy rychlosti kol do `9003 DRIVE`.
   * *Zástupci:* `pilot_maraton`, `pilot_waypoints`, `pilot_robotour`, `pilot_explore`, budoucí `pilot_neural` (hybridní lokální plánovač ze studie [fuze-lidar-camera.pdf](file:///e:/robotour/robot-platform/pilot_explore/analyza/fuze-lidar-camera.pdf)).

4. **Pásmo 4 — Mise, mapy a dohled:**
   * *Pravidlo:* Dlouhodobý cíl, topologická navigace, záznam a telemetrie.
   * *Zástupci:* `mission_*`, `9040 MAPS` ([map_graph.py](file:///e:/robotour/robot-platform/maps/map_graph.py)), `9012 LOGGER` ([logger_service.py](file:///e:/robotour/robot-platform/logger/logger_service.py)), `OOW` / `HMI`.

---

## 2. Hranice služby `LIDAR`: čistý senzor (`9002`) vs. `LIDAR-PROC` (`9224`)

Zásadní architektonická otázka z [otazky-blok5.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/otazky-blok5.md) zní: má motion deskewing, výpočet `SURFACE` a `LIDAR-ODO` zůstat uvnitř `9002 LIDAR`, nebo se má oddělit?

### Proč oddělit `9002 LIDAR` (Pásmo 1) od `9224 LIDAR-PROC` (Pásmo 2)

Pokud ponecháme deskewing uvnitř `9002 LIDAR`, služba LiDARu přestane být nezávislým senzorem:
* Bude nucena odebírat `ODM` z `9003 DRIVE` a `100 Hz` IMU z `9016 GNSS-IMU` (při výpadku nebo restartu `DRIVE`/`GNSS-IMU` se nesmí zaseknout záznam `L2RAW01` ani nouzový `WATCHDOG`).
* Budoucí **multimodální služby** (např. synchronizace s kamerou v `PERCEPTION-TENSOR` nebo `SLAM-MAP`) potřebují přímo **narovnaná a ego-kompenzovaná 3D mračna**, ne jen souhrnnou `DISTANCE` zprávu. Bez SHM výstupu narovnaných dat by každý odběratel musel deskewing psát znovu.

Oddělením získáme čisté rozhraní:
* **`9002 LIDAR` (Pásmo 1):** Pouze příjem UDP ze senzoru + dekódování přes Unitree SDK2 + zápis `L2RAW01` + publikace surových řezů do SHM `/dev/shm/robot_lidar_raw` (300 slotů, vč. L2 vestavěného IMU) + jednoduchý deterministický bezpečnostní `WATCHDOG/DISTANCE` (nezávislý na externí odometrii).
* **`9224 LIDAR-PROC` (Pásmo 2):** Odebírá `/dev/shm/robot_lidar_raw` + `ODM` (`9003`) + `100 Hz` IMU (`9016`). Provádí **deskewing** v souřadném systému středu otáčení (`CoR B`), zapisuje čisté narovnané skeny a `SurfacePatch` do `/dev/shm/robot_lidar_deskewed` (32 slotů), udržuje kontinuální **`500 ms` ego-kompenzovaný rolling buffer** a počítá `SURFACE` (`12×12 m @ 10 cm`) + `LIDAR-ODO` ($\delta SE(3)$ pro `9009 FUSION`).
* *Sdílení kódu:* Obě služby mohou sdílet jednu společnou C++17 knihovnu `lidar/core/`, takže se nic neduplikuje.

### Důkaz acyklického DAG (žádná zpětná smyčka s `9009 FUSION`)

Častou chybou v robotice je smyčka `LIDAR-PROC -> FUSION -> LIDAR-PROC` (kde LiDAR potřebuje globální pózu z FUSION a FUSION potřebuje odometrii z LiDARu). Tomu se vyhneme přísným pravidlem:
1. **`9224 LIDAR-PROC` NIKDY nečte `9009 FUSION`.** Pro krátký časový úsek jednoho řezu ($\approx 114\text{ ms}$) a pro scan-to-scan zarovnání v `LIDAR-ODO` používá **výhradně přímou kinematiku z Pásma 1** (`ODM` z `9003` + `100 Hz` gyro/accel z `9016`, s fallbackem na L2 IMU). Na okně $114\text{ ms}$ je chyba integrace surové rychlosti a gyra pod $1\text{–}2\text{ mm}$ — není potřeba žádná globální póza ani RTK.
2. **`9224 LIDAR-PROC`** publikuje do `9009 FUSION` pouze relativní přírůstek pózy `LIDAR_ODO` ($\delta SE(3)$, kovariance, příznaky degenerace translace/rotace `degenerate_trans`, `degenerate_rot`).
3. **`9009 FUSION`** zůstává jedinou autoritou pro globální/lokální pózu $SE(3)$ a rychlosti: slučuje `GNSS` + `ODM` + `GNSS-IMU` + `LIDAR_ODO` (+ budoucí `V-ODO`).
4. **Teprve nad `9009 FUSION`** běží spotřebitelé globální/lokální pózy (`PERCEPTION-TENSOR`, `SLAM-MAP`, piloti). Graf závislostí je striktně acyklický.

---

## 3. Kam patří 3D mapa (`SLAM-MAP`) a oba scénáře zapojení kamer

### 3.1 Opt-in `9225 SLAM-MAP` (Úroveň 4 mimo hlavní kritickou smyčku)

Jak správně zaznělo v analýze [krok_a_benchmark.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/krok_a_benchmark.md), při běžné A→B jízdě s GPS robot neuzavírá smyčky a nepotřebuje držet 3D atlas prostředí v paměti. Proto **3D mapa / Loop-Closure nepatří ani do `9002 LIDAR`, ani do `9224 LIDAR-PROC`**, ale jako samostatná **opt-in služba `9225 SLAM-MAP`** v horní části Pásma 2:
* Čte pouze hotová narovnaná data z `/dev/shm/robot_lidar_deskewed` a autoritativní pózu z `9009 FUSION` (volitelně i deskriptory z kamery).
* Spravuje řídké `3×3×3 m` bloky (`AnchorBlockStore`), sešívá `SurfacePatch` do atlasu, detekuje uzavření smyčky (multimodálně: LiDAR geometrie + obraz kamery) a exportuje vektorovou mapu do `9040 MAPS`.
* Pro `pilot_maraton` / `pilot_robotour` je služba vypnutá (`0 %` CPU/RAM); zapíná se jen pro `pilot_explore` nebo průjezd/mapování v GPS-denied prostředí.

### 3.2 Scénář A: Vizuální odometrie (`V-ODO`)

Stávající `9001 CAMERA-STEREO` zapisuje snímky (`2464×1640×3 B`, ~`121 MB/s`) do pojmenované SHM `vision_shm_combined` s 16B hlavičkou (`q d`: `frame_seq`, `capture_time`) a posílá ZMQ notifikaci `COMBINED` na `ipc:///tmp/robot-camera`.
* **`V-ODO`** lze připojit jako novou službu v Pásmu 2 **bez jakékoli změny `9002`, `9224` nebo `9009`** (pro multi-frame tracking / optický tok stačí v `9001` případně rozšířit `vision_shm_combined` z jednoho bufferu na 4–8slotový kruhový SHM buffer s minimální latencí):
  * `V-ODO` čte obraz + `capture_time` z SHM, počítá relativní přírůstek pohybu mezi snímky a posílá `VISUAL_ODO` ($\delta SE(3)$ + kovariance) do `9009 FUSION` úplně stejně jako `LIDAR-ODO`.
  * *Výhoda:* V otevřeném prostoru (park, louka, rovný most), kde má LiDAR geometrickou degeneraci (`degenerate_trans`) kvůli chybějícím stěnám, má kamera bohatou texturu; naopak v tunelu nebo za šera drží pózu LiDAR + IMU.

### 3.3 Scénář B: Multimodální neuronový vnímací tenzor (`PERCEPTION-TENSOR`, dle [fuze-lidar-camera.pdf](file:///e:/robotour/robot-platform/pilot_explore/analyza/fuze-lidar-camera.pdf))

Studie [fuze-lidar-camera.pdf](file:///e:/robotour/robot-platform/pilot_explore/analyza/fuze-lidar-camera.pdf) navrhuje Koncept B: sjednocení reality do společného úhlového prostoru (**vrchlík v ose X**, `640×384` nebo `640×640`) pro rychlou inferenci (`YOLO-Pose` 10bodová regrese trajektorie na Jetson Orin Nano, `8–12 ms`) — výhledově s kamerou **Sony ISX031** (3 MP `1920×1536`, YUV422, 120 dB HDR, přímá MIPI latence `< 5–10 ms`) a ~200° Fisheye objektivem (bez 25ms GStreamer zpoždění).

Tato architektura do našeho dělení zapadá beze švů jako služba **`PERCEPTION-TENSOR`** v horní části Pásma 2:
1. Odebírá **obraz z `9001`** (`vision_shm_combined`, s časem expozice $T_{\text{cam}}$) — pro aktuální stereokameru nebo budoucí ISX031.
2. Odebírá **narovnaná data z `9224 LIDAR-PROC`** (`/dev/shm/robot_lidar_deskewed` — `300–500 ms` ego-kompenzované okno s časem bodu $t_{\text{point}}$ a `905 nm` odrazivostí `intensity`).
3. Odebírá **pózu z `9009 FUSION`** a **globální trasu z `9040 MAPS`**.
4. Transformuje body z okna posledních $500\text{ ms}$ k okamžiku expozice kamery $T_{\text{cam}}$ (zaručí eliminaci *ghostingu* / rozdvojení objektů při otáčení) a v CUDA / `cv2.remap` vytvoří 6kanálový tenzor:
   * Kanály 1–3: `RGB` nebo `YUV` z kamery.
   * Kanál 4: Inverzní hloubka $1/R$ (z-buffer projekce do úhlové mřížky $\theta, \phi$).
   * Kanál 5: Odrazivost `905 nm` (`intensity` — odlišení trávy od hlíny/louží/asfaltu).
   * Kanál 6: **Časové stáří bodu** ($\text{Age} = T_{\text{cam}} - t_{\text{point}}$ — „kometí ohony“ dynamických chodců/psů) a prior globální trasy (`Global Path Prior` z `MAPS`).
5. **Klíčový závěr:** Aby `PERCEPTION-TENSOR` mohl tento kanál $\text{Age}$ a transformaci k $T_{\text{cam}}$ vůbec spočítat bez opakování deskewingu, **musí `/dev/shm/robot_lidar_deskewed` obsahovat u každého bodu jak přesný čas `t_point_ns` (`uint32` offset v ns od začátku skenu), tak `intensity`!**

---

## 4. Cílová topologie služeb, portů a dvojice lock-free SHM kruhových bufferů

### 4.1 Datový tok a závislosti (Acyklický DAG)

```mermaid
flowchart TB
    subgraph Z1["Pásmo 1: Senzorové brány (1 HW = 1 izolovaná služba)"]
        CAM["9001 CAMERA-STEREO\nSHM: vision_shm_combined\nZMQ: COMBINED"]
        LID["9002 LIDAR (Acquisition + L2RAW01)\nSHM: /dev/shm/robot_lidar_raw (300 slotů)\nZMQ: WATCHDOG/DISTANCE (deterministická mícha)"]
        DRV["9003 DRIVE\nZMQ: ODM (host_mono_ns)"]
        IMU["9016 GNSS-IMU (ZED-F9R 100 Hz)\nZMQ: IMU_RAW_100HZ + GYRO"]
        GNSS["9004 / 9006 / 9015 GNSS\nZMQ: GNSS / RTK"]
    end

    subgraph Z2A["Pásmo 2a: Transformace a odometrie (NIKDY nečtou FUSION!)"]
        LPROC["9224 LIDAR-PROC\nDeskewing (CoR B) + 500ms Rolling Buffer\nSURFACE (12x12m @ 10cm) + LIDAR-ODO\nSHM: /dev/shm/robot_lidar_deskewed (32 slotů)"]
        VODO["V-ODO (budoucí)\nZMQ: VISUAL_ODO"]
        VIS["VISION\nZMQ: vektor čáry"]
    end

    subgraph Z2B["Pásmo 2b: Autoritativní stav a multimodální fúze"]
        FUS["9009 FUSION\nJediná autorita pózy SE(3), rychlosti, cov"]
        TENS["PERCEPTION-TENSOR (budoucí)\n6ch tenzor (RGB/YUV, 1/R, intensity, Age, Path)\n-> YOLO-Pose"]
        SLAM["9225 SLAM-MAP (opt-in)\n3x3x3m AnchorBlockStore + Atlas + Loop-Closure"]
    end

    subgraph Z3["Pásmo 3 & 4: Piloti, Mapy a Logování"]
        PIL["Piloti: explore / maraton / robotour / neural"]
        MAPS["9040 MAPS (vektorový graf cest)"]
        LOG["9012 LOGGER (offline replay)"]
    end

    LID -->|"SHM raw + ZMQ pointer"| LPROC
    DRV -->|"ZMQ ODM"| LPROC
    IMU -->|"ZMQ 100 Hz IMU"| LPROC
    CAM -->|"SHM combined"| VODO
    CAM -->|"SHM combined"| VIS

    LPROC -->|"ZMQ LIDAR_ODO (dSE3 + cov)"| FUS
    VODO -->|"ZMQ VISUAL_ODO (dSE3)"| FUS
    DRV -->|"ZMQ ODM"| FUS
    IMU -->|"ZMQ IMU"| FUS
    GNSS -->|"ZMQ GNSS/RTK"| FUS

    LPROC -->|"SHM deskewed (t_point_ns, intensity)"| TENS
    CAM -->|"SHM combined (T_cam)"| TENS
    FUS -->|"ZMQ SE(3) póza"| TENS
    MAPS -->|"ZMQ Global Path Prior"| TENS

    LPROC -->|"SHM deskewed + SurfacePatch"| SLAM
    CAM -.->|"volitelné deskriptory"| SLAM
    FUS -->|"ZMQ SE(3) póza"| SLAM
    SLAM -->|"export vektorů"| MAPS

    FUS --> PIL
    LPROC -->|"SURFACE 12x12m"| PIL
    TENS -->|"YOLO-Pose trajektorie"| PIL
    VIS --> PIL
    LID -->|"WATCHDOG/DISTANCE (nouzové zastavení)"| PIL
    PIL -->|"rychlost L/R"| DRV
    SLAM -.->|"relokalizace / mapový graf"| PIL
```

### 4.2 Specifikace dvojice SHM kruhových bufferů (Zero-Copy)

Sdílená paměť je rozdělena na **dva nezávislé kruhové buffery** se synchronizací **ZMQ ukazatelem na právě zapsaný slot** (1 zápisce, N čtenářů bez zámků pomocí `write_seq` seqlocku):

| Vlastnost | Buffer 1: `/dev/shm/robot_lidar_raw` | Buffer 2: `/dev/shm/robot_lidar_deskewed` |
| :--- | :--- | :--- |
| **Zapisovatel** | `9002 LIDAR` (Pásmo 1) | `9224 LIDAR-PROC` (Pásmo 2a) |
| **Čtenáři** | `9224 LIDAR-PROC` (+ volitelně diagnostika) | `9225 SLAM-MAP`, `PERCEPTION-TENSOR`, vizualizace |
| **Počet slotů** | **300 slotů** (~2 s historie paketů + vestavěného L2 IMU) | **32 slotů** (~3.5 s při 9–10 Hz skenech, ~6–8 MB RAM) |
| **Souřadnice & čas** | Surové sférické/kartézské body senzoru `L`, paketové časy `host_mono_ns`, surové L2 IMU vzorky | Narovnané body v **CoR `B`** k času `t_ref_ns`, přesný čas bodu **`t_offset_ns`** (`Age`), **`intensity` (905 nm)** + `SurfacePatch` |
| **Notifikace** | ZMQ `LIDAR_RAW_PTR` (`slot_idx`, `seq`, `t_pkt_ns`) | ZMQ `LIDAR_DESKEW_PTR` (`slot_idx`, `seq`, `t_ref_ns`, `status`) |

> **Poznámka k paměti a determinismu:** Oba SHM buffery jsou alokovány staticky při startu (žádné dynamické alokace na reálném čase). Při 32 slotech po ~200 KB zabere druhý buffer necelých `6.5 MB`, přičemž čtenáři mají k dispozici dostatečné `500 ms`–`3.5 s` okno pro ego-kompenzovanou fúzi s kamerou (`Age` kanál) i při případném krátkém výpadku GPU inference.

---

## 5. Pragmatická implementační osa (od aktuálního stavu ke kameře)

Abychom se vyhnuli předčasné složitosti („over-engineering“) před otestováním reálných dat, postupujeme po ověřitelných krocích:

1. **Krok A2 — Offline validace na datech `2026-10-30` (dva mosty) a `2026-11-05`:**
   * Na reálných souborech (`logger-08-17-54.dat`, `raw-08-18-10-709.dat`, `08-17-54-rx.bin`) porovnat v C++ nástroji `lidar_replay`:
     * Přesnost deskewingu pouze z L2 IMU vs. **`ODM` + `100 Hz` `gnss-imu` (`UBX-ESF-RAW`)**.
     * Drift `LIDAR-ODO` na průjezdu pod prvním mostem (porovnání polohy `triangle_OK` před mostem a za mostem) a chování při výpadku GNSS pod druhým mostem.
2. **Krok B — Zprovoznění živých služeb `9002 LIDAR` + `9224 LIDAR-PROC` + `100 Hz` výstup `9016`:**
   * Vytvořit lock-free SHM `robot_lidar_raw` a `robot_lidar_deskewed` (včetně polí `t_offset_ns` a `intensity` připravených rovnou pro budoucí `Age` a `905 nm` kanály).
   * Publikovat `LIDAR_ODO` a `SURFACE` do `9009 FUSION` a pilotů; nechat zapnutý deterministický bezpečnostní `WATCHDOG/DISTANCE` v `9002`.
3. **Krok C — Nasazení `pilot_explore` a opt-in `9225 SLAM-MAP`:**
   * `3×3×3 m` `AnchorBlockStore`, detekce smyček (loop-closure) a generování hranic/ploch pro `pilot_explore`.
4. **Krok D — Zapojení kamer a neuronového vnímání (`V-ODO`, `PERCEPTION-TENSOR`):**
   * Případné rozšíření `vision_shm_combined` na 4–8slotový kruhový SHM buffer pro spolehlivý přístup více odběratelů (`VISION`, `V-ODO`, `PERCEPTION-TENSOR`).
   * Při přechodu na **Sony ISX031 + 200° Fisheye** a `YOLO-Pose` není nutné měnit `9002`, `9224` ani `9009` — stačí nový reader v Pásmu 1 (`9001`) a nový spotřebitel v Pásmu 2 (`PERCEPTION-TENSOR`).

---

## 6. Otevřené otázky — Blok 6 (k potvrzení)

* **B6-Q1 (Oddělení `9002 LIDAR` a `9224 LIDAR-PROC`):** Souhlasíš s tímto čistým rozdělením na Pásmo 1 (`9002`: UDP akvizice + `L2RAW01` + `WATCHDOG/DISTANCE` + SHM `raw`) a Pásmo 2 (`9224`: deskewing + `SURFACE` + `LIDAR-ODO` + SHM `deskewed`), které sdílejí společnou C++17 knihovnu `lidar/core`?
  *(Alternativou je nechat v Kroku B `9224` dočasně jako interní vlákno uvnitř jednoho procesu `9002`, ale stále publikovat druhý SHM `/dev/shm/robot_lidar_deskewed` a přísně dodržovat zákaz čtení `FUSION`.)*
* **B6-Q2 (Pravidlo „žádný zpětný tok z `FUSION`“):** Je akceptovatelné, že `9224 LIDAR-PROC` (a později `V-ODO`) odebírají pro krátkodobý deskewing (`114 ms`) výhradně rychlost kol `ODM` (`9003`) a `100 Hz` IMU (`9016`), nikoli zpětnou vazbu z `9009 FUSION` — čímž zaručíme absolutní absenci zpětnovazebních cyklů v celém stacku?
* **B6-Q3 (Rozšíření SHM hlavičky pro `Age` a `905 nm` intenzitu už v prvním návrhu):** Souhlasíš, aby `/dev/shm/robot_lidar_deskewed` už od Kroku B neslo u každého bodu kromě `x, y, z` také `intensity` a `t_offset_ns` (čas bodu vůči hlavičce skenu), aby pozdější fúze s kamerou (projekce $500\text{ ms}$ okna k $T_{\text{cam}}$ a výpočet kanálu $\text{Age} = T_{\text{cam}} - t_{\text{point}}$) nevyžadovala žádnou změnu binárního formátu SHM?
* **B6-Q4 (Multi-slot SHM pro `9001 CAMERA-STEREO` v budoucnu):** Stávající `vision_shm_combined` v [camera_service.py](file:///e:/robotour/robot-platform/camera-stereo/camera_service.py) používá jeden přepisovaný frame. Pro `V-ODO` a časové srovnání s LiDARem v `PERCEPTION-TENSOR` se vyplatí přejít na 4–8slotový kruhový SHM buffer (stejný vzor jako LiDAR SHM). Máme si tuto úpravu zařadit až do **Kroku D** (souběžně s `V-ODO` / `ISX031`), a nyní se plně soustředit na **Krok A2** (`2026-10-30` benchmark) a **Krok B** (`LIDAR` + `LIDAR-PROC`)?
* **B6-Q5 (Další okamžitý krok):** Můžeme po odsouhlasení těchto principů rovnou přejít k **Kroku A2** — doplnit do `lidar_replay` podporu přímé fúze `ODM` + `100 Hz` `gnss-imu` z logu `2026-10-30` (`logger-08-17-54.dat`, `raw-08-18-10-709.dat`, `08-17-54-rx.bin`) a změřit deskewing i drift odometrie na obou mostech?
