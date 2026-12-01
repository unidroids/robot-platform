# Pilot Explore — Dělení služeb, sdílená paměť (SHM) a benchmark dvou mostů `2026-10-30` (Blok 5)

Tento dokument rozpracovává architektonické rozdělení 4 vrstev zpracování dat (od surového LiDARu po multimodální 3D mapování se zapojením kamer a `V-ODO`), detailně analyzuje předávání dat přes **POSIX Shared Memory (kruhový buffer + ZMQ notifikace)** podle vzoru existující služby [camera_service.py](file:///e:/robotour/robot-platform/camera-stereo/camera_service.py), shrnuje naměřený profil záznamu ze dvou mostů ze dne **`2026-10-30`** a klade otevřené otázky **Blok 5 (`B5-Q1` až `B5-Q6`)**.

---

## 1. Čtyři úrovně problému a proč monolitická služba `lidar` dlouhodobě nestačí

Z předchozích bloků ([otazky-blok3.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/otazky-blok3.md), [otazky-blok4.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/otazky-blok4.md)) i výsledků Kroku A ([krok_a_benchmark.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/krok_a_benchmark.md)) přirozeně vyplynuly **4 odlišné úrovně** problému:

| Úroveň | Co řeší | Vstupy | Časová kritičnost | Kdo ji potřebuje |
| :---: | :--- | :--- | :--- | :--- |
| **1** | **Čistá akvizice dat + SDK2 dekódování + raw logování (`L2RAW01`)** | UDP pakety Unitree L2 (`Point` + `Imu` + `Version`) | Tvrdě real-time (`~216 Hz` řezy, `~250 Hz` IMU, žádné blokující I/O!) | Všichni (každá jízda i offline replay) |
| **2** | **Motion Deskewing + vyrovnání náklonu (`T_BL`)** | Řezy z Úrovně 1 + rychlost `ODM` + rotace/náklon z **`gnss-imu` (`F9R`)** (fallback L2 IMU) | `10 Hz` / `~17,6 Hz` (`~114 ms` / `57 ms` okna, nízká latence) | Všichni (`SURFACE`, `LIDAR-ODO`, i budoucí fúze s kamerou!) |
| **3** | **Okamžitá navigace: `SURFACE` (sjízdnost + kolize) & `LIDAR-ODO` ($\delta SE(3)$)** | Narovnaná mračna bodů + vyrovnané řezy | `10 Hz` (`< 10 ms` solve budget) | `pilot_maraton`, `pilot_robotour`, `FUSION`, `pilot_explore` |
| **4** | **3D mapové podklady + multimodální loop-closure (`Atlas`, `3×3×3 m` bloky, `V-ODO`)** | Klíčové deskewed 3D skeny + **`camera` (`COMBINED` SHM)** + **`V-ODO`** + pózy `FUSION` | Asynchronní / na pozadí (`0,3–2 Hz` při posunu `~2,5–3 m`) | Pouze **`pilot_explore`** (a offline/průzkumný SLAM pro `MAPS`) |

### Proč vše neschovat do jediné služby `lidar`?
- Dokud je vstupem pouze LiDAR, láká to uzavřít Úrovně 1–4 do jediného C++ procesu `9002`.
- Jakmile ale do **Úrovně 4** (i do zpřesnění odometrie v **Úrovni 3**) vstoupí **stereo/BEV kamery** ([camera_service.py](file:///e:/robotour/robot-platform/camera-stereo/camera_service.py) už produkuje `121 MB/s` do SHM `vision_shm_combined`), vizuální odometrie (**`V-ODO`**) nebo vizuální loop-closure / detekce kužele:
  1. C++ služba `lidar` by musela tahat OpenCV/GStreamer/AI runtime a vázat se na formát kamer.
  2. Při pádu nebo restartu experimentálního `V-ODO` / mapovacího modulu by **spadl i ovladač LiDARu a bezpečnostní `DISTANCE`/`SURFACE` zastavení**!
  3. Bezpečnostně kritická cesta (`Úroveň 1 + 2 + SURFACE`) musí běžet neustále s nulovým blokováním (v Kroku A jsme viděli, jak synchronní zápis `.ply` zablokoval `loopRead()` na `365–520 ms`!).

---

## 2. Srovnání 3 architektur dělení služeb

### Varianta I: Rozšířený monolit `9002` (vše v jednom C++ procesu)
- **Výhoda:** Žádné IPC režie mezi Úrovněmi 1–3; jednoduché nasazení 1 binárky.
- **Nevýhoda:** Nemožnost čistě napojit kamerový `V-ODO` a Python/AI mapování; při oddělení kamery by stejně potřebovala externí přenos mračen nebo výstupů; pád Úrovně 4 sestřelí bezpečnostní stop robota.

### Varianta II: Čtyři striktně oddělené mikroslužby (1 = Driver/Raw, 2 = Deskewer, 3 = L-ODO/Surface, 4 = Map/Loop)
- **Výhoda:** Maximální čistota hranic.
- **Nevýhoda:** Oddělit Úroveň 1 (surové řezy `300` bodů @ `216 Hz`) a Úroveň 2 (Deskewer @ `10 Hz`) do dvou procesů přináší zbytečný IPC kontextový skok navíc před narovnáním, přestože deskewer nepotřebuje kamery ani globální mapu — potřebuje jen `T_BL`, `ODM` a `gnss-imu`!

### Varianta III (DOPORUČENÁ): Třívrstvá modulární architektura nad sdíleným kruhovým bufferem SHM
Rozdělí problém přesně podle **stability a hardwarových závislostí**:

1. **Vrstva A — `LIDAR-CORE` (`9002`, stabilní C++ démon = Úroveň 1 + 2 + okamžitý `SURFACE`/`DISTANCE`):**
   - Čte Unitree L2 UDP pakety, zapisuje surové `L2RAW01` (`< 1 %` CPU, žádný `.ply` dump!).
   - Odebírá pasivně `ODM` (`ipc:///tmp/robot-drive`) a **`gnss-imu` (`ipc:///tmp/robot-gnss-imu`)** (s automatickým fallbackem na interní IMU L2 při výpadku F9R).
   - Publikuje lehký JSON na `ipc:///tmp/robot-lidar` (`DISTANCE`, stav) pro `LOGGER` a bezpečnostní pilota.
   - Zapisuje **každý narovnaný 3D sken (`~10 Hz`) i `SurfacePatch (12×12 m)` do kruhového bufferu v POSIX Shared Memory (`/dev/shm/robot_lidar_scans`)** a posílá kratičký ZMQ trigger na `ipc:///tmp/robot-lidar-shm`.
   - **Proč `SURFACE` nechat už ve Vrstvě A (nebo číst z SHM)?** `SURFACE` využívá přímo surové vyrovnané 2,34 ms řezy (`LeveledSlice` — 300 slotů včetně mezer pro negativní díry), které mimo `9002` nikdo nepotřebuje v surové podobě; výstupní `SurfacePatch` pak v SHM čte jakýkoli pilot (`pilot_maraton`, `pilot_explore`).

2. **Vrstva B — Nezávislí producenti odometrie & percepce (konzumenti SHM):**
   - **`LIDAR-ODO` (C++ vlákno v `9002` s opt-in `AnchorBlockStore`, NEBO samostatný lehký proces `lidar-odo` nad SHM):**
     - Počítá `10 Hz` $\delta SE(3)$ Point-to-Plane ICP + kovarianci + příznak `degenerate_trans/rot` → publikuje `LIDAR_ODO` do **`FUSION (9009)`**.
     - Při běžné jízdě A → B (`Maraton`, `Robotour`) běží jen nad lehkým klouzavým oknem v RAM (nulový zápis bloků na disk).
   - **`V-ODO` (budoucí kamerová odometrie):** čte `vision_shm_combined` (bez jakékoli úpravy služby `9002`!) a publikuje `VISUAL_ODO` do **`FUSION (9009)`**.
   - **`FUSION` (`9009`):** spojuje `GNSS` (když je), `ODM`, `gnss-imu (F9R)`, `LIDAR_ODO` a (budoucí) `V-ODO` do jediné souvislé polohy robota (`LOCAL_WORLD + GeoAnchor`). Zde se automaticky kryjí výpadky pod mosty!

3. **Vrstva C — Multimodální mapování & `SLAM-MAP` / `pilot_explore` (Úroveň 4, zapíná se jen při průzkumu / tvorbě map):**
   - Odebírá synchronizované časové snímky ze tří zdrojů:
     1. `/dev/shm/robot_lidar_scans` (narovnané 3D skeny + `SurfacePatch` s přesným `capture_ts_ns`),
     2. `vision_shm_combined` (kamerové snímky s `capture_time`),
     3. `FUSION` (`SE(3)` odhad polohy a kotevní uzly).
   - Řídí ukládání `3×3×3 m` bloků a multimodální loop-closure (3D LiDAR + vizuální deskriptory / detekce kužele) a exportuje vektorovou mapu pro `MAPS` (`9040`).

```mermaid
flowchart LR
    L2["Unitree L2 UDP (Point + IMU)"] --> C9002["9002 LIDAR-CORE (Úroveň 1+2 + SURFACE)"]
    ODM["9003 DRIVE (ODM)"] --> C9002
    F9R["9016 GNSS-IMU (100 Hz F9R)"] --> C9002

    C9002 -->|"ZMQ JSON (DISTANCE)"| LOG["9012 LOGGER + Piloti"]
    C9002 -->|"SHM Ring + ZMQ seq/ts"| LODO["LIDAR-ODO (ICP + Pose Delta)"]
    C9R_CAM["9001 CAMERA-STEREO (vision_shm_combined)"] --> VODO["Budoucí V-ODO / Kužel"]

    LODO -->|"δSE(3) + cov + degen"| FUS["9009 FUSION (GNSS + ODM + F9R + L-ODO + V-ODO)"]
    VODO -->|"δSE(3) / features"| FUS
    ODM --> FUS
    F9R --> FUS

    C9002 -->|"SHM Ring (Deskewed + SurfacePatch)"| EXP["Úroveň 4: pilot_explore / SLAM-MAP (opt-in)"]
    C9R_CAM -->|"SHM Combined"| EXP
    FUS -->|"SE(3) Pose + Anchors"| EXP
```

### Srovnávací tabulka architektur

| Kritérium | Var. I: Vše v `9002` | Var. II: 4 procesy (i pro raw řezy) | **Var. III (Doporučená): `9002` (1+2+Surface) + SHM Ring + nezávislí konzumenti** |
| :--- | :---: | :---: | :---: |
| **Bezpečnostní `DISTANCE`/`SURFACE` při pádu SLAM/V-ODO** | Ohrožena | Izolovaná | **Plně izolovaná** (`9002` běží nezávisle na Úrovni 4) |
| **Rozšiřitelnost pro kamery / `V-ODO` / detekci kužele** | Špatná (monolit) | Dobrá | **Výborná** (každý nový modul čte stejný SHM kruhový buffer zero-copy) |
| **Časová synchronizace LiDAR ↔ Kamera (`10 Hz`)** | Nutné vlastní API | Snadná | **Přirozená** (oba mají 3s historii v SHM indexovanou podle `mono_ns`) |
| **Latence & CPU zátěž na Jetson Orin** | Minimální | Vyšší (2× IPC před deskewingem) | **Nízká** (deskewing uvnitř `9002`, zero-copy ven pro všechny konzumenty) |
| **Čistota `9012 LOGGER` (bez hex zahlcení)** | Nutné 2 ZMQ porty | Nutné 2 ZMQ porty | **Přirozeně čisté** (objemná data jdou jen přes SHM, po ZMQ letí ~`40 B` notifikace) |

---

## 3. Přenos přes POSIX Shared Memory (kruhový buffer + ZMQ notifikace)

V platformě už máte osvědčený vzor v [camera_service.py](file:///e:/robotour/robot-platform/camera-stereo/camera_service.py#L65-L75) a [inspect_shm.py](file:///e:/robotour/robot-platform/inspect_shm.py): sdílená paměť s atomickou hlavičkou a ZMQ notifikací. Pro LiDAR + multimodální fúzi je ale **kruhový buffer (`Ring Buffer`) výrazně lepší než 1-slotový buffer u kamery**.

### 3.1 Porovnání datových toků
- **Kamera (`vision_shm_combined`):** `2464 × 1640 × 3 B` = `12,12 MB/snímek` (`~121 MB/s` @ `10 Hz`) — proto drží jen 1 aktuální snímek.
- **LiDAR (narovnaný sken + `SurfacePatch`):**
  - 1 narovnaná otáčka (`~6 000` bodů × `16 B` `[x, y, z, intensity]`) = **`~96 KB`**,
  - 1 lokální `SurfacePatch` (`120 × 120` buněk po `4–6 B` = cls, `z_mean`, `roughness`) = **`~86 KB`**,
  - Celkem `~185 KB/snímek` (`~1,85 MB/s` @ `10 Hz` — **65× méně než kamera**!).
- **Závěr pro paměť:** Kruhový buffer pro **`32` snímků (`3,2 s` historie při `10 Hz`)** zabere v RAM jen **`~6–8 MB`**, což je na 8 GB Jetsonu zanedbatelné, ale přitom zcela mění schopnosti systému!

### 3.2 Proč kruhový buffer (`32` slotů) místo 1-slotového bufferu?
1. **Žádný lock při čtení a žádné „trhání“ snímku (`Zero-Copy Lock-Free Seqlock`):**
   - V 1-slotovém bufferu musí producent při zápisu zamknout jediný slot (`frame_seq = -1`), takže pomalejší konzument (`Python` vizualizace nebo `SLAM`) buď čeká, nebo mu snímek zmizí pod rukama.
   - V **32-slotovém kruhovém bufferu** producent zapisuje vždy do `slot_idx = write_seq % 32`, zvýší per-slot `seqlock` (`liché = zapisuje se` → zápis → `sudé = hotovo` s paměťovou bariérou `std::atomic_thread_fence`), zvýší globální `head_seq` a pošle ZMQ zprávu `b"SCAN" + "<epoch> <slot_idx> <head_seq> <t_ref_ns>"`.
   - Konzument si vyčte `slot_idx`, zkontroluje `seqlock` před i po čtení (pokud je sudý a stejný a `slot_seq == head_seq`, má 100% konzistentní kopii bez mutexů napříč C++ ↔ Pythonem!). Při `10 Hz` má na zpracování nebo kopii **více než `3,0 sekundy`**, než se slot přepíše!
2. **Časová synchronizace LiDAR ↔ Kamera ↔ `FUSION`:**
   - Kamera má GStreamer latenci, LiDAR má `114 ms` okno otáčky. Díky 3s historii v kruhovém bufferu si může `pilot_explore` / `SLAM-MAP` v budoucnu vyžádat **přesně ten LiDAR sken a tu pózu z `FUSION`, které časově nejlépe lícují s `capture_time` snímku z kamery** (např. interpolací nebo nejbližším `t_ref_ns`).
3. **Nezávislé tempo konzumentů (`1→N`):**
   - `LIDAR-ODO` čte každý snímek (`10 Hz`) v C++ přímo ze SHM (bez kopírování),
   - `pilot_explore` nebo webový náhled si z téhož kruhového bufferu bere `SurfacePatch` a body třeba jen na `2–5 Hz` nebo při přejetí prahu vzdálenosti, aniž by kohokoliv brzdily.

### 3.3 Technické pasti SHM a jak je od začátku čistě vyřešit
| Riziko / Past | Proč nastává | Řešení v návrhu |
| :--- | :--- | :--- |
| **Sirotčí SHM při restartu služby `9002`** | `shm_unlink()` smaže jméno z `/dev/shm`, ale běžící konzument drží namapovanou starou paměť a nevidí nové zápisy. | Hlavička SHM i ZMQ notifikace nesou **`session_epoch` (`uint64_t` timestamp startu)**; když konzument v ZMQ uvidí jiné `epoch`, automaticky přemapuje `/dev/shm/robot_lidar_scans`. |
| **Binární ABI mezi C++17 a Pythonem (`NumPy`)** | Odlišné zarovnání `struct` a endianita. | Pevné `#pragma pack(push, 1)` hlavičky se `static_assert` a pevným `magic + version` (např. `L2SHM01`); v Pythonu `np.frombuffer(shm.buf, dtype=...)` s nulovou kopií. |
| **Centrální `LOGGER (9012)`** | Kdyby šla surová mračna po `ipc:///tmp/robot-lidar`, `logger` zapíše desítky MB/min hexem. | Přes ZMQ letí jen lehká JSON / ASCII notifikace (`<epoch> <slot> <seq> <t_ref_ns>`); pro plnou offline reprodukci slouží nadále kompaktní **`L2RAW01` (`raw-*.dat`)** + `logger-*.dat` + `gnss-imu/*-rx.bin`. |
| **Deterministic Replay (offline testy)** | Replay nesmí záviset na živém `/dev/shm`. | Sdílená knihovna `lidar/core/` odděluje čisté výpočetní algoritmy (`Deskewer`, `SurfaceAnalyzer`, `PointToPlaneIcp`, `AnchorBlockStore`) od SHM/ZMQ transportu; `lidar_replay` čte soubory a volá naprosto stejný engine. |

---

## 4. Role `gnss-imu` (`ZED-F9R`, 100 Hz) v navržené architektuře

Jak ukázala data z `2026-11-05` ([otazky-blok4.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/otazky-blok4.md)):
- Interní gyro Unitree L2 podměřuje v prudkých zatáčkách rotaci o `~13–15 %` (chyba až `2,5°` uvnitř jediného `114 ms` skenu!) a jeho akcelerometr nemá kalibrovaný horizont.
- Služba [gnss-imu](file:///e:/robotour/robot-platform/gnss-imu/readme.md) (`9016`) už dnes v [esf_raw_handler.py](file:///e:/robotour/robot-platform/gnss-imu/handlers/esf_raw_handler.py) parsuje **100 Hz** všech 6 os (`gyroX, gyroY, gyroZ, accX, accY, accZ`), ale do ZMQ publikuje jen `20 Hz` souhrn (`wz, delta_yaw, pitch, roll`, bez okamžitého `wx, wy`).
- **Doporučení pro Krok B:** Rozšířit `gnss-imu` o lehkou **100 Hz** publikaci (příp. doplnit `wx, wy` v `°/s` a publikovat `IMU_RAW` nebo 100 Hz `GYRO`) tak, aby Úroveň 2 (Deskewer v `9002`) používala **ZED-F9R jako primární zdroj rotace i `(roll, pitch)`** pro vyrovnání řezů a L2 IMU držela jen jako automatický fallback při výpadku `gnss-imu`.

---

## 5. Benchmarkové datum `2026-10-30`: Jízda pod dvěma mosty

Prošli jsme kompletní spárované záznamy ze dne **`2026-10-30`** — tento den je ideální testovací případ pro ověření nové architektury (přechod GNSS → most/DR → GNSS i konečné selhání pod druhým mostem):

| Zdroj | Soubor / Adresář | Rozsah / Počet | Klíčové parametry |
| :--- | :--- | :--- | :--- |
| **Logger (ZMQ)** | `E:\robotour\data\robot\logger\2026-10-30\logger-08-17-54.dat` (`194,1 MB`) | `BASE_TIME = 227,275 s`, `1 691,2 s`, **`2 302,1 m`** (`ODM`) | `33 783` `gnss-imu GYRO`, `16 893` `ODM`, `16 793` `FUSION SOLUTION`, `16 075` `camera COMBINED`, `30 286` `DISTANCE`. |
| **LiDAR raw** | `E:\robotour\data\robot\lidar\2026-10-30\_raw\raw-08-18-10-709.dat` (`411,2 MB`) | `t0 = 243,800 s`, délka `1 666,2 s` | `350 224` Point paketů, `416 794` IMU paketů; po počáteční `28,7 s` pauze roztočení běží nepřetržitě (`1 235` pauz `> 100 ms` z `PLYLogger` opravitelných unbursterem). |
| **GNSS-IMU 100 Hz** | `E:\robotour\data\robot\gnss-imu\2026-10-30\08-17-54-rx.bin` (`12,8 MB`) | Celá jízda (`100 Hz` `UBX-ESF-RAW`) | Surové 6osé gyro/acc vzorky k otestování 100 Hz deskewingu proti 20 Hz z loggeru. |
| **Kamera** | `E:\robotour\data\robot\camera\2026-10-30\08-19-17\combined\` | `1 675` JPEG (`frame_000000`..`frame_001674`) | `1 Hz` logovaný proud ze spojené stereo kamery pro budoucí vizuální ověření / `V-ODO`. |

### Co přesně ukazují oba mosty v datech

1. **Most #1 (uprostřed trasy — validace průjezdu s GPS před a za mostem):**
   - Časové okno: `t_log ≈ 691,7..710,2 s` (`raw_rel ≈ 675,2..693,7 s`), průjezd **`~31 m`** rychlostí `~1,65 m/s` (`DEAD_RECKONING` / `TRIANGLE_DEGRADED`, špička `hAcc = 424,8 mm` v `t_log = 702,2 s`).
   - **Před a za mostem:** Čistý RTK fix (`hAcc = 17–26 mm`, `TRIANGLE_OK` / `EXCLUDED_MASTER`) — umožňuje **exaktně změřit přesnost návaznosti** našeho `LIDAR-ODO` + `ODM` + `F9R IMU` po průjezdu pod mostem proti známé GPS trajektorii před vjezdem a po výjezdu!
   - **Geometrie v LiDARu (`raw_rel 675..695 s`):** Naměřeno **`5,8 %` bodů nad `z > 1,8 m`** (konstrukce mostovky s mediánem výšky **`2,93 m`**) a **`4,6 %` bodů bočních stěn/opěr (`0,4..2,5 m`)** → přesně se zde ověří výhoda ne-ořezávání bodů nad `1,40 m` pro ICP!

2. **Most #2 (závěr jízdy — situace, kde stávající GPS navigace skončila):**
   - Časové okno: `t_log ≈ 1421,3..1648,4 s` (`raw_rel ≈ 1404,8..1631,4 s`, výpadek **`227 s`**), `NO_NARROW_INT` / `TRIANGLE_DEGRADED` / `DEAD_RECKONING`, `hAcc` narůstá z `224 mm` až na **`1 130,7 mm`** v `t_log = 1642,3 s`.
   - Robot pod mostem zastavil (`t_log ≈ 1440..1620 s`), protože bez přesné polohy nešlo pokračovat, a teprve po pozdějším vyjetí od `t_log = 1648 s` se fix vrátil (`hAcc = 23,1–38,3 mm`).
   - **Geometrie v LiDARu (`raw_rel 1408..1440 s`):** Ověřeno **`2,9 %` bodů mostovky (`med_z = 3,06 m`)** a **`3,5 %` bodů bočních opěr** — ideální reálný test, zda nový stack udrží robota v bezpečném koridoru a s přesnou lokální polohou až na druhou stranu mostu bez nutnosti RTK.

---

## 6. Otevřené otázky — Blok 5 (`B5-Q1` až `B5-Q6`)

### `B5-Q1`: Hranice mezi procesem `9002 LIDAR` a `LIDAR-ODO`
Preferujete:
- **Varianta A (Doporučená):** `9002 LIDAR-CORE` dělá Úroveň 1 (`L2RAW01`), Úroveň 2 (`Deskewing` s `ODM + gnss-imu`), `SURFACE` (`12×12 m` + `DISTANCE`) a v **druhém vlákně téhož procesu** běží i `LIDAR-ODO` ICP (`10 Hz` $\delta SE(3)$ pro `FUSION`); do kruhového bufferu SHM (`/dev/shm/robot_lidar_scans`, 32 slotů) zapisuje narovnané skeny + `SurfacePatch` pro externí konzumenty (`pilot_explore` / `SLAM-MAP`, budoucí vizualizaci),
- **Varianta B:** oddělit i `LIDAR-ODO` jako samostatný proces čtoucí z SHM kruhového bufferu (např. port `9017`, takže `9002` by dělala čistě Úroveň 1 + 2 + `SURFACE`)?

### `B5-Q2`: Umístění logiky narovnání (Deskewing — Úroveň 2)
Souhlasíte s tím, aby narovnání bodů za jízdy (Deskewing) zůstalo v `9002` a do SHM kruhového bufferu se ukládaly už **narovnané a kalibrované body v CoR rámci `B`** (plus metadata použité rychlosti/rotace v hlavičce slotu), aby každý budoucí konzument (jak `LIDAR-ODO`, tak fúze s kamerou `pilot_explore`) dostal rovnou geometricky čistý sken bez duplikace SDK2 a IMU integrace?

### `B5-Q3`: Primární IMU z `gnss-imu` (`9016`) + `100 Hz` výstup
Souhlasíte s rozšířením služby [gnss-imu](file:///e:/robotour/robot-platform/gnss-imu/readme.md) (`9016`) o lehký **100 Hz** ZMQ výstup (vč. `wx, wy, wz, pitch, roll` v rámu robota), aby ho `9002` mohla používat jako primární IMU pro deskewing i vyrovnání řezů a interní IMU z L2 držela už jen jako záložní fallback?

### `B5-Q4`: Kruhový buffer SHM — konkrétní parametry slotu
Navrhovaný kruhový buffer `/dev/shm/robot_lidar_scans`:
- **32 slotů** (`~3,2 s` historie při `10 Hz`, cca `6–8 MB` RAM celkem),
- každý slot obsahuje: hlavičku (`epoch, seq, t_start_ns, t_ref_ns, seqlock, valid_pts_count, min_corridor_m, flags`), pole narovnaných 3D bodů `[x, y, z, intensity]` (`float32`, max `9 000` bodů/slot) a mřížku `SurfacePatch` (`120 × 120` buněk s třídou, `z_mean`, `roughness_mm`),
- při zápisu se na `ipc:///tmp/robot-lidar-shm` pošle pouze notifikace `<epoch> <slot> <seq> <t_ref_ns>`.

Odpovídá tento rozsah slotu tomu, co bude potřebovat jak `pilot_explore`, tak budoucí spojení s kamerou?

### `B5-Q5`: Validace s `gnss-imu` a záznamem dvou mostů `2026-10-30` (Krok A2) ještě před přepisem živé `9002`
Navrhuji před ostrým Krokom B provést krátký ověřovací **Krok A2** čistě offline nad nástroji z Kroku A:
1. Přidat do `lidar/tools/lidar_replay.cpp` přímé čtení **`gnss-imu` (`20 Hz GYRO` z loggeru i `100 Hz UBX-ESF-RAW` z `*-rx.bin`)** jako volitelný primární IMU vstup (`--f9r-imu`).
2. Změřit reálné zlepšení na **Úsecích 1–4 z `2026-11-05`** (zejména na Úseku 3 s `71°/s` otáčkami).
3. Spustit benchmark nad **`2026-10-30` (`raw-08-18-10-709.dat` + `logger-08-17-54.dat` + `08-17-54-rx.bin`)** specificky přes **Most #1 (`t_log 650..740 s`, návaznost GPS → most → GPS)** a **Most #2 (`t_log 1380..1670 s`, výpadek `227 s`)** a porovnat čistý `LIDAR-ODO + F9R IMU + ODM` vs. původní `DEAD_RECKONING` ve `FUSION`.

Máme tímto krokem A2 projít dříve, než začneme psát živou SHM/ZMQ službu `9002`?

### `B5-Q6`: Budoucí propojení s kamerou (`COMBINED` SHM) — rozsah nyní vs. později
Při budoucím zapojení kamerové větvě (`V-ODO`, detekce kužele, vizuální loop-closure) bude stačit, aby v této etapě `camera-stereo` zůstala beze změny a nový modul v `pilot_explore` spojoval `vision_shm_combined` se snímky z `/dev/shm/robot_lidar_scans` podle `t_ref_ns` / `capture_time` — nebo chcete rovnou u kamery připravit i kruhový buffer (např. `4–8` slotů po `12 MB`, tj. `~50–100 MB` RAM) pro snazší časové párování bez `frame_seq = -1` kolizí?

---

## 7. Doporučený postup dalších kroků

1. **Rozhodnout Blok 5 (`B5-Q1` až `B5-Q6`).**
2. **Krok A2 (offline validace F9R IMU + oba mosty `2026-10-30`):** Ověřit v `lidar_replay`, jaké přesnosti dosáhne `LIDAR-ODO + ODM + F9R (100 Hz)` na ostrých zatáčkách (`2026-11-05` Úsek 3) a pod oběma mosty (`2026-10-30`).
3. **Krok B (živá infrastruktura):**
   - Implementovat SHM kruhový buffer (`/dev/shm/robot_lidar_scans`) v `lidar/core/` + C++/Python čtečku.
   - Přidat `100 Hz` ZMQ výstup do `gnss-imu` (`9016`).
   - Přepsat `robot_lidar_tcp.cpp` (`9002`) na nové čisté jádro bez blokujícího `PLYLogger::dump()`.
   - Napojit `FUSION (9009)` na nový `LIDAR_ODO` kanál (fúze pod mosty s kovariancí a detekcí degenerace).
4. **Krok C (`pilot_explore` & `mission_explore`):** Implementace Úrovně 4 (Atlas lokálních plátů + opt-in `AnchorBlockStore` + frontier plánování + generování OSM/`MAPS` mapy).
