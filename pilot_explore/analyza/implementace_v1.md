# Implementační plán v1: Služba `PILOT-EXPLORE` (Port 9106)

Tento dokument specifikuje modulární architekturu, komunikační protokoly, datové struktury, algoritmy verze v1 a fázovaný implementační i verifikační plán pro autonomní průzkumnou službu **`pilot_explore`**, její napojení na **`lidar/`** a orchestraci ze strany **`mission_explore`**.

---

## 1. Architektura služby a rozpad modulů

Služba `PILOT-EXPLORE` běží na TCP portu **`9106`** (127.0.0.1) a konstrukčně navazuje na ověřený vzor služeb [pilot_maraton](file:///e:/robotour/robot-platform/pilot_maraton/service.py) a [mission-robotour](file:///e:/robotour/robot-platform/mission-robotour/implementation_plan.md).

### 1.1 Struktura adresáře `pilot_explore/`
```text
e:\robotour\robot-platform\pilot_explore\
├── __init__.py
├── main.py                  # Asyncio TCP server (port 9106), OOW poller (9030), SIGINT/SIGTERM
├── service.py               # ExplorePilotService: životní cyklus, ZMQ vlákna, 10Hz řízení & 2Hz plánování
├── localizer.py             # GnssFreeLocalizer: ODM+GYRO+ZUPT prediktor, 2D CSM, Degeneracy Guard, Pose-Graph
├── grid_map.py              # TraversabilityGridMap: 10cm log-odds vrstvy, 20cm C-space, polygon hranic, export
├── frontier_planner.py      # FrontierExplorer: frontiery, viewpointy, Wavefront Dijkstra, A*, blacklisting
├── motion_controller.py     # ExploreMotionController: nav_state automat, Pure-Pursuit, antikolize, ESCAPE
├── drive_client.py          # TCP klient služby DRIVE (port 9003, převzato a sjednoceno s pilot_maraton)
├── data_logger.py           # Logování 10Hz CSV telemetrie, periodických snapshotů mapy a finálních exportů
├── test_pilot_explore.py    # Jednotkové testy, testy lokalizace a 2D simulátor úplného průzkumu
├── analyza_problemu.md      # Analýza problému bez-GNSS průzkumu
├── implementace_v1.md       # Tento implementační plán
└── readme.md                # Provozní a vývojářská dokumentace služby
```

### 1.2 Vlaknová architektura a tok dat

```mermaid
flowchart TB
    subgraph SENSORS["Vstupní senzory & ZMQ"]
        DRV_ZMQ["ipc:///tmp/robot-drive (ODM)"]
        IMU_ZMQ["ipc:///tmp/robot-gnss-imu (GYRO)"]
        COL_ZMQ["ipc:///tmp/robot-lidar-collisions (COLLISIONS)"]
        TRV_ZMQ["ipc:///tmp/robot-lidar-traversability (TRAVERSABILITY)"]
        OOW_ZMQ["ipc:///tmp/robot-oow (STATUS/CMD)"]
    end

    subgraph PILOT["PILOT-EXPLORE (port 9106)"]
        ZMQ_TH["ZMQ SUB vlákno<br/>(okamžitá aktualizace prediktoru lokalizace)"]
        MAP_TH["2Hz Mapovací & Plánovací smyčka<br/>(CSM + Mapa sjízdnosti + Frontiery + A*)"]
        CTRL_TH["10Hz Řídicí & Antikolizní smyčka<br/>(Pure-Pursuit + 70cm/TTC + DRIVE TCP)"]
        TCP_LOOP["Asyncio TCP Server (9106)<br/>+ OOW Poller (9030)"]
    end

    subgraph OUT["Výstupy & Publikace"]
        POSE_PUB["ZMQ PUB ipc:///tmp/robot-explore-pose (POSE, 20 Hz)"]
        STATE_PUB["ZMQ PUB ipc:///tmp/robot-pilot-explore (STATE, MAP_META)"]
        DRIVE_TCP["TCP 127.0.0.1:9003 (DRIVE)"]
        DISK["/data/robot/pilot_explore/YYYY-MM-DD/HH-MM-SS/<br/>explore_log.csv, map_final.npz, boundary_polygon.json"]
    end

    DRV_ZMQ --> ZMQ_TH
    IMU_ZMQ --> ZMQ_TH
    COL_ZMQ --> ZMQ_TH
    TRV_ZMQ --> ZMQ_TH
    OOW_ZMQ --> ZMQ_TH

    ZMQ_TH -->|"20 Hz POSE"| POSE_PUB
    ZMQ_TH -->|"Snapshot skenů"| MAP_TH
    ZMQ_TH -->|"Aktuální sektory"| CTRL_TH
    MAP_TH -->|"Sdílená trasa (Lock)"| CTRL_TH
    CTRL_TH --> DRIVE_TCP
    CTRL_TH --> STATE_PUB
    CTRL_TH --> DISK
    MAP_TH --> DISK
    TCP_LOOP <--> CTRL_TH
```

**Klíčové oddělení časových smyček:**
- **ZMQ vlákno** přijímá zprávy bez blokování. Při každé zprávě `GYRO` nebo `ODM` ihned aktualizuje prediktor polohy a s frekvencí $20\text{ Hz}$ publikuje lokální pózu na `ipc:///tmp/robot-explore-pose`.
- **10Hz řídicí smyčka** garantuje pevnou periodu $100\text{ ms}$ pro posílání rychlostí do `DRIVE`, tvrdý nárazník $70\text{ cm}$ a pravidlo $\frac{2}{5}\text{TTC}$. Nikdy nečeká na výpočet globální mapy či A*.
- **2Hz mapovací a plánovací smyčka** pracuje nad snímky v odděleném vlákně (`Lock` pouze při výměně referenční cesty a statistik), takže i delší optimalizace smyčky Pose-Graphu ($10\text{–}30\text{ ms}$) nijak neohrozí plynulost regulace motorů ani bezpečnostní brzdění.

---

## 2. Komunikační protokoly, porty a datové kontrakty

### 2.1 Příchozí TCP protokol (`127.0.0.1:9106`)
Řádkový protokol zakončený `\n` (stejně jako `pilot_maraton/main.py`):

| Příkaz | Formát / Argumenty | Odpověď | Popis chování |
| :--- | :--- | :--- | :--- |
| `PING` | `PING` | `PONG PILOT_EXPLORE` | Ověření dostupnosti a identity služby. |
| `START` | `START`<br>`START <radius_m>`<br>`START <json_payload>`<br>`START <speed> <pwm> <json>` | `OK` nebo `ERR: <důvod>` | Spustí průzkum. Bez parametrů použije výchozí limit `radius_m = 50.0`. Podporuje jak samotné číslo (`START 25`), tak konfigurační JSON. |
| `PAUSE` | `PAUSE` | `OK` | Okamžitě zpomalí na 0 a pozastaví misi (`PAUSED`). Mapa i lokalizace zůstávají v paměti. |
| `RESUME` | `RESUME` | `OK` | Pokračuje v přerušeném průzkumu ze stavu `PAUSED`. |
| `RETURN_HOME` | `RETURN_HOME` | `OK` | Ukončí hledání nových frontierů a okamžitě přepne robota do `RETURNING_HOME` (návrat na `(0, 0)` a uložení mapy). |
| `STOP` | `STOP` | `OK` | Zastaví řízení (`STOPPED`), bezpečně uloží rozpracovanou mapu a hranici na disk. |
| `STATUS` | `STATUS` | `<JSON>\n` | Vrátí aktuální telemetrii a stav průzkumu jako single-line JSON. |
| `EXIT` | `EXIT` | `BYE` | Uzavře spojení TCP klienta. |
| `SHUTDOWN` | `SHUTDOWN` | `SHUTTING DOWN` | Bezpečně zastaví řízení, uloží mapu a ukončí proces. |

#### Schéma JSON payloadu příkazu `START`:
```json
{
  "radius_m": 50.0,
  "max_speed_cms": 100.0,
  "max_pwm": 180,
  "return_to_start": true,
  "boundary_shape": "circle",
  "cell_size_m": 0.10,
  "viewpoint_clearance_m": 0.45,
  "scan_on_start": true
}
```
- `radius_m`: poloměr oblasti v metrech ($5.0 \le R_{\text{limit}} \le 200.0$, výchozí **`50.0`**).
- `max_speed_cms`: maximální cestovní rychlost při přesunu potvrzeným prostorem (výchozí `100.0 cm/s`, bezpečně pod absolutním limitem `200.0 cm/s` kvůli bez-GNSS odometrii).

### 2.2 Schéma výstupního JSONu (`STATUS` i ZMQ `STATE`)
Publikováno na `ipc:///tmp/robot-pilot-explore` pod topicem **`STATE`** (při změně `state`/`nav_state` okamžitě, jinak `1 Hz`) a vraceno na TCP `STATUS`:

```json
{
  "state": "RUNNING",
  "nav_state": "EXPLORING",
  "nav_info": "Průzkum frontieru F12 (d=6.4 m)",
  "source": "PILOT_EXPLORE",
  "info": "",
  "x_m": 12.45,
  "y_m": -4.18,
  "heading_deg": 114.2,
  "pitch_deg": -0.8,
  "roll_deg": 0.3,
  "distance_from_start_m": 13.13,
  "radius_limit_m": 50.0,
  "explored_area_m2": 642.5,
  "explored_ratio": 0.0818,
  "frontiers_count": 5,
  "boundary_complete": false,
  "loc_mode": "HYBRID_CSM",
  "loc_confidence": 0.91,
  "keyframes_count": 7,
  "loop_closures": 0,
  "speed": 74.0,
  "target_speed": 85.0,
  "obstacle_distance_cm": 310.5,
  "min_ttc_s": 999.0,
  "map_dir": "/data/robot/pilot_explore/2026-11-27/10-30-00"
}
```

### 2.3 Publikace lokální pózy pro LiDAR (`ipc:///tmp/robot-explore-pose`)
- **Topic:** `POSE` (`20 Hz`):
```json
{
  "timestamp": 1795771800.125,
  "x_m": 12.452,
  "y_m": -4.181,
  "heading": 114.23,
  "pitch": -0.81,
  "roll": 0.32
}
```
Tímto kanálem **nezasahujeme** do `ipc:///tmp/robot-fusion` a `fusion/` může zůstat při misi Explore úplně vypnutá.

### 2.4 Minimální související úpravy v `lidar/` a `logger/`
Pro plnohodnotnou kvalitu mapy sjízdnosti (bez dvojité inflace) a přesného Scan-Matchingu je v rámci Fáze 1 plánována lehká úprava C++ služeb v `lidar/`:
1. **[collision_service.hpp](file:///e:/robotour/robot-platform/lidar/collisions/collision_service.hpp) & [traversability_service.hpp](file:///e:/robotour/robot-platform/lidar/traversability/traversability_service.hpp):**
   - Otevřít druhý neblokující ZMQ `SUB` socket na `ipc:///tmp/robot-explore-pose` (`POSE`).
   - Pokud nepřišla zpráva z `ipc:///tmp/robot-fusion` za posledních `0.5 s`, použít čerstvá data z `ipc:///tmp/robot-explore-pose` (`< 0.5 s`).
2. **[traversability_evaluator.hpp](file:///e:/robotour/robot-platform/lidar/traversability/traversability_evaluator.hpp):**
   - Přidat metodu `updateMemoryAnchorMetric(double x_north_m, double y_east_m, ...)`, která posouvá interní `140×140` mřížku přímo podle `(x_m, y_m)` v metrech bez nutnosti WGS84.
   - Do JSON payloadu `TRAVERSABILITY` doplnit pole:
     - `"raw_grid_b64"`: neinflovaná klasifikace `80×80` před Distance Transformem (`0..50` = sjízdné dle drsnosti/sklonu, `250` = `UNSEEN`, `251` = `TERRAIN_HAZARD` tj. schod/svah/drsnost/díra, `252` = `OBSTACLE_3D`),
     - `"scan_1deg_cm"`: kompaktní pole `180` celých čísel (`-90°..+89°` CW po $1^\circ$) obsahující nejbližší vzdálenost ke svislé 3D struktuře ($Z_{\text{grav}} \in [25, 130]\text{ cm}$) do $20\text{ m}$ (`-1` pokud nic).
   - *Zpětná kompatibilita:* Pokud `pilot_explore` obdrží zprávu bez `raw_grid_b64` (starší binárka), aktivuje v `grid_map.py` automatický adaptér pomocí morfologické eroze `cost >= 100` poloměrem `3` buňky (`30 cm`) a pro CSM využije $5^\circ$ sektory z `COLLISIONS`.
3. **[logger_service.py](file:///e:/robotour/robot-platform/logger/logger_service.py):**
   - Přidat `"ipc:///tmp/robot-pilot-explore"` a `"ipc:///tmp/robot-explore-pose"` do pole `endpoints` pro kompletní záznam a zpětné přehrávání misí Explore.

### 2.5 Návaznost na orchestrátor `MISSION-EXPLORE` (Port `9034`)
Nová služba `mission_explore/` (struktura obdobná [mission_maraton](file:///e:/robotour/robot-platform/mission_maraton/service.py)) bude řídit uživatelský workflow přes `TERMINAL` (`9022`):
1. **Krok 0:** `PING` kontrola služeb `LOGGER`, `TERMINAL`, `DRIVE`, `GNSS-IMU`, `LIDAR`, `LIDAR-COLLISIONS`, `LIDAR-TRAVERSABILITY`, `OOW-BRIDGE`, `PILOT-EXPLORE`, `CAMERA-STEREO`. *(Bez `GNSS-GPS`, `GNSS-DUAL`, `RTK`, `FUSION`, `MAPS`, `QRSCANER`.)*
2. **Krok 1:** Spuštění `LOGGER`, `DRIVE`, `GNSS-IMU` (2s klidová kalibrace).
3. **Krok 2 (Dialog):** Obrazovka *"Explore - Nastavení průzkumu"* na terminálu s tlačítky limitu: `limit_15` (`"Okruh 15 m"`), `limit_30` (`"Okruh 30 m"`), `limit_50` (`"Okruh 50 m (výchozí)"`).
4. **Krok 3 (Start jízdy):** `LIDAR START`, `LIDAR-COLLISIONS START`, `LIDAR-TRAVERSABILITY START`, neblokující `CAMERA-STEREO START`, `DRIVE ON`, `PILOT-EXPLORE START {"radius_m": <zvolený_limit>}`. Zvuk `barking` + oranžové blikání.
5. **Krok 4 (Monitoring):** Odběr `STATE` z `ipc:///tmp/robot-pilot-explore`, výpis prozkoumané plochy ($\text{m}^2$ / $\%$), počtu zbývajících frontierů, módu lokalizace a vzdálenosti od startu; tlačítka `pause_mission`, `return_home`, `stop_mission`.
6. **Krok 5 (Ukončení):** Při `FINISHED` / `STOPPED` zastavení jízdních služeb, zvuk `meow` / `game-over`, potvrzení `acknowledge` a návrat na výběr další mise.

---

## 3. Detailní algoritmická specifikace jader v1

### 3.1 `GnssFreeLocalizer` (`localizer.py`)
Třída zapouzdřuje odometrii, IMU, sken matching a správu grafu póz:

1. **Prediktor (`update_odometry`, `update_imu`):**
   - Z `ODM` vypočte $v_{\text{ms}} = \frac{v_L + v_R}{2 \cdot 1.05 \cdot 1000}$ a vyhodnotí **ZUPT** (`d_left == 0 and d_right == 0` po $\ge 80\text{ ms}$ a $|v_{\text{ms}}| < 0.02\text{ m/s}$).
   - Z `GYRO`: při `not is_stationary` přičte `delta_yaw` k `heading_deg`, aktualizuje `pitch_deg`, `roll_deg`.
   - Pozici posouvá o $\Delta s = v_{\text{ms}} \cdot \Delta t$ ve směru průměrného kurzu kroku $\psi_{\text{mid}}$.

2. **Multi-Resolution Correlative Scan Matcher (`match_scan`):**
   - Vstup: `scan_1deg_cm` převedený do lokálních 2D bodů $P = \{(r_i \cos\theta_i, r_i \sin\theta_i)\}$ mimo masku šasi.
   - Aktivuje se po ujetí $\ge 0.15\text{ m}$ nebo otočení $\ge 5^\circ$ od posledního matchingu, pokud $|P| \ge 12$.
   - Lokální *strukturální submapa* o velikosti $24 \times 24\text{ m}$ (`res = 0.05 m`) uchovává body z posledních $12$ klíčových snímků + předpočítané vzdálenostní pole `dist_field = distance_transform_edt(~struct_occ)`.
   - **Krok A (Hrubá mřížka):** Vyhodnotí mřížku kandidátů $\Delta x, \Delta y \in \{-0.20, -0.10, 0, +0.10, +0.20\}\text{ m}$, $\Delta \psi \in \{-2.5^\circ, -1.5^\circ, -0.5^\circ, 0, +0.5^\circ, +1.5^\circ, +2.5^\circ\}$ pomocí minimalizace oříznuté L2 chyby $\sum_i \min(d(T_{\Delta} p_i)^2, d_{\text{clip}}^2)$, kde $d_{\text{clip}} = 0.30\text{ m}$.
   - **Krok B (Jemné dotažení):** V okolí nejlepšího kandidáta provede jemný grid $\pm 0.05\text{ m}$ (`2.5 cm`), $\pm 0.4^\circ$ (`0.2°`) a jedno Gauss-Newtonovo vyhlazení.
   - **Krok C (Degeneracy Guard):** Z gradientů pole vzdáleností v bodech $p_i$ sestaví $3 \times 3$ matici $H = \sum_i J_i^T J_i$. Provede vlastní rozklad `np.linalg.eigh(H)`:
     - Směry s $\lambda_m < \lambda_{\text{thresh}}$ jsou zamítnuty (korekce podél vlastního vektoru vynulována), takže otevřená louka nebo podélný skluz podél jediné rovné zdi nikdy nevygenerují skok.
     - Věrohodné složky se aplikují s tlumením ($\alpha = 0.6$, max. korekce $\le 0.18\text{ m}$ a $\le 2.0^\circ$ na jeden cyklus).

3. **Keyframe Pose-Graph & Loop Closure:**
   - Ukládá `Keyframe(id, pose=[x, y, psi], pts_local, raw_trav_snapshot)` každé $3.0\text{ m}$ nebo $30^\circ$.
   - Jakmile aktuální odhad pózy vstoupí do vzdálenosti $< 6.0\text{ m}$ od uzlu $K_j$ se vzdáleností v grafu $\ge 25.0\text{ m}$, provede širší CSM ($\pm 1.5\text{ m}, \pm 15^\circ$).
   - Při průměrném reziduu $< 0.12\text{ m}$ a podílu inlierů $\ge 65\,\%$ přidá hranu smyčky a spustí iterativní Gauss-Newtonův řešič nad řídkou maticí (`scipy.sparse.linalg.spsolve`). Při úspěšné konvergenci vyvolá `grid_map.rebuild_from_keyframes(keyframes)`.

### 3.2 `TraversabilityGridMap` (`grid_map.py`)
- **Rozměry:** `size_m = 2.0 * (radius_m + 12.0)`, `res = 0.10 m`. Pro `radius_m = 50.0`: `N = 1240 × 1240`.
- **Log-odds integrace (`integrate_frame`):**
  - Z `raw_grid_b64` (`80×80`, tělové souřadnice) vezme buňky ležící před čumákem v aktivním terénním dosahu ($\sqrt{x_b^2 + y_b^2} \le 5.8\text{ m}$), vektorově je transformuje do souřadnic globální mřížky pomocí aktuální pózy `(x_m, y_m, heading_deg)` a aktualizuje `log_odds_trav` a `log_odds_3d` (saturace `[-4.0, +4.0]`):
    - `0..50` (sjízdné): $\Delta l_{\text{trav}} = -0.45$, $\Delta l_{\text{3d}} = -0.25$ (postupně maže i staré dynamické duchy), aktualizace `roughness_cost`.
    - `251` (terénní vada): $\Delta l_{\text{trav}} = +0.90$.
    - `252` (3D překážka) + body z `COLLISIONS`: $\Delta l_{\text{3d}} = +1.10$ (až do $18\text{ m}$).
  - Dočasné uložení posledního snímku uvnitř aktivního Keyframe pro případnou přestavbu po Loop Closure.
- **Odvození `20 cm` C-space mapy (`build_planning_grid`):**
  - Downsampling $2 \times 2$ (`worst-case` pro překážky: pokud kterákoli ze 4 `10cm` buněk je `OBSTACLE_3D` nebo `TERRAIN_HAZARD`, celá `20cm` buňka je překážka).
  - Výpočet euklidovské vzdálenosti `dist_m = distance_transform_edt(~obs_20) * 0.20`:
    - `C_SPACE_BLOCKED`: `dist_m <= 0.38` nebo `r_cell > radius_m`.
    - `C_SPACE_UNKNOWN`: buňky ve stavu `UNKNOWN` (pro plánování průjezdné jen uvnitř cílového dojezdu? **Ne — robot do `UNKNOWN` nevjíždí, `UNKNOWN` je pro A* neprostupná překážka**).
    - `C_SPACE_FREE`: `dist_m > 0.38` a stav potvrzeně sjízdný, s nákladovou cenou podle blízkosti překážek (měkký polštář do `0.95 m`) a drsnosti povrchu (`0..40`).
- **Extrakce hranic (`extract_boundary_summary`):**
  - Hraniční buňka je každá potvrzená `FREE/ROUGH` buňka sousedící (4-okolí) s `TERRAIN_HAZARD`, `OBSTACLE_3D` nebo `OUTSIDE_LIMIT` (případně `UNKNOWN` klasifikovaným jako `OCCLUDED_BOUNDARY`).
  - Pomocí `cv2.findContours` (OpenCV je v prostředí dostupné v4.13.0) vyextrahuje zjednodušené uzavřené polygony (`cv2.approxPolyDP` s tolerancí `0.25 m`) vnějších i vnitřních hranic a každému segmentu přiřadí dominantní příčinu (`OBSTACLE_3D`, `TERRAIN_HAZARD`, `DISTANCE_LIMIT`).

### 3.3 `FrontierExplorer` (`frontier_planner.py`)
1. **Detekce frontierů:** Na `20 cm` mřížce je frontier každá potvrzená sjízdná buňka (`FREE/ROUGH` mimo zakázaný okraj `r <= radius_m - 0.3`), která má alespoň jednoho 4-souseda ve stavu `UNKNOWN` uvnitř kružnice `r <= radius_m` (který není na blacklistu).
2. **Shlukování a dělení:** Sousední frontiery se seskupí (`scipy.ndimage.label`, 8-okolí). Shluky menší než `4` buňky (`< 0.16 m²`) se odfiltrují jako izolovaný šum; shluky delší než `3.0 m` se rozdělí podél hlavní osy na dílčí segmenty o délce $\sim 2.5\text{ m}$.
3. **Generování pozorovacích bodů (Viewpoints):**
   - Pro těžiště segmentu $\mathbf{f}$ se určí směr $\mathbf{u}$ do těžiště přilehlých `UNKNOWN` buněk.
   - Zkouší se kandidátní pozice $\mathbf{v} = \mathbf{f} - d \cdot \mathbf{u}$ pro $d \in \{2.2, 1.7, 2.8, 1.3\}\text{ m}$ (s mírným úhlovým rozptylem $\pm 20^\circ$).
   - Vybere se první pozice ležící v `C_SPACE_FREE` uvnitř kružnice $r \le R_{\text{limit}} - 0.5\text{ m}$ s ověřením přímé viditelnosti (Bresenham bez 3D překážky mezi $\mathbf{v}$ a $\mathbf{f}$). Cílový kurz je $\psi_v = \text{atan2}(u_y, u_x)$.
4. **Wavefront Dijkstra & Utility funkce:**
   - Spustí jeden průchod Wavefront Dijkstry ze současné buňky robota přes všechny dosažitelné `C_SPACE_FREE` buňky (vrátí přesnou geodetickou cenu $d_{\text{path}}$ pro každý viewpoint).
   - Nedosažitelné viewpointy ($d_{\text{path}} = \infty$) jsou vyřazeny.
   - Výpočet utility skóre pro výběr dalšího cíle:
     $$J(V_k) = 1.0 \cdot d_{\text{path}}(V_k) + 2.5 \cdot \frac{|\Delta \psi_k|}{180^\circ} - 0.08 \cdot \text{gain}(F_k) - 3.0 \cdot B_{\text{boundary}}(F_k) - 4.0 \cdot B_{\text{micro}}(F_k) - 3.5 \cdot B_{\text{hyst}}(V_k)$$
5. **Plánování cesty a Blacklist:** Zpětným trasováním z Wavefront pole (nebo rychlým A* pro konkrétní cíl) vytvoří vyhlazenou trajektorii bodů `(x, y)` po `0.40 m`. Pokud robot dorazí na $V_k$, natočí se do $\psi_v$ a po `1.5 s` stále nedokáže frontiery odhalit (zakrytí terénem), buňky tohoto shluku označí na blacklist (TTL `120 s` nebo do nového Loop Closure).

### 3.4 `ExploreMotionController` (`motion_controller.py`)
Stavový automat **`nav_state`**:

| Stav `nav_state` | Podmínka vstupu | Chování regulátoru (10 Hz) | Podmínka přechodu ven |
| :--- | :--- | :--- | :--- |
| `IDLE` | Výchozí stav / po `STOP` | Motory `0, 0`. | `START` $\rightarrow$ `INIT_SCAN`. |
| `INIT_SCAN` | Bezprostředně po `START` | Otáčení na místě kolem CoR ($\omega = 35^\circ/\text{s}$, $v = 0$) o celých $360^\circ$. | Natočeno $\ge 360^\circ$ $\rightarrow$ `EXPLORING`. |
| `EXPLORING` | Existuje aktivní cíl $V^*$ | Pokud úhlová chyba k dalšímu bodu cesty $> 55^\circ$: otočka na místě. Jinak Pure-Pursuit ($L_d = 1.0\text{ m}$), rychlost až `100 cm/s` (při dojezdu k $V^*$ plynule `55 cm/s`). | Dosažen $V^*$ ($\le 0.35\text{ m}$) $\rightarrow$ `BOUNDARY_SCAN`.<br>Překážka $\le 75\text{ cm}$ $\rightarrow$ `AVOIDING` / `ESCAPE`.<br>Žádné frontiery $\rightarrow$ `RETURNING_HOME`. |
| `BOUNDARY_SCAN` | Dosažení pozorovacího bodu $V^*$ | Zastaví ($v=0$) a plynule se dotočí na $\psi^*$ ($\omega \le 35^\circ/\text{s}$), vyčká `1.2 s` na ustálení LiDAR mapy v daném směru. | Získán nový frontier $\rightarrow$ `EXPLORING`.<br>Po `1.5 s` beze změny $\rightarrow$ blacklist shluku $\rightarrow$ `EXPLORING` / `RETURNING_HOME`. |
| `AVOIDING` | Blízká nová překážka v trase (`70–130 cm`) | Zastaví nebo zpomalí, vynutí okamžitý replan v 2Hz plánovači. | Nová čistá cesta $\rightarrow$ `EXPLORING` / `RETURNING_HOME`.<br>Zablokováno $> 5\text{ s}$ $\rightarrow$ `ESCAPE`. |
| `ESCAPE` | Zablokovaný přední koridor ($< 70\text{ cm}$) po dobu $> 5\text{ s}$ | Krátké couvnutí ($\le 0.40\text{ m}$, $v = -20\text{ cm/s}$) **pouze pokud jsou buňky za šasi potvrzeně `FREE`**, pak otočka o $45^\circ$ do volnější strany. | Uvolněný přední koridor ($> 95\text{ cm}$) $\rightarrow$ `EXPLORING`.<br>Nelze couvat ani otočit $\rightarrow$ `RETURNING_HOME` / `STOPPED`. |
| `RETURNING_HOME` | Prázdná fronta frontierů nebo příkaz `RETURN_HOME` | Sleduje A* cestu zpět k `(0, 0)`, při dojezdu $\le 0.5\text{ m}$ se dotočí k $\psi_0 = 0^\circ$. | Dosažen `(0, 0)` $\rightarrow$ export mapy $\rightarrow$ `FINISHED`. |
| `FINISHED` | Cíl splněn a mapa uložena | Motory `0, 0`, služba přechází do stavu `FINISHED`. | — |

**Bezpečnostní pojistky v každém taktu 10 Hz (nepřekročitelné):**
- Kontrola čerstvosti vstupů: výpadek `COLLISIONS` $> 1.5\text{ s}$, `GYRO` $> 0.5\text{ s}$ nebo `ODM` $> 0.5\text{ s}$ $\implies$ nouzové zastavení (`v = 0`).
- Tvrdý přední nárazník `STOP_DISTANCE_CM = 70.0 cm` z `LIDAR-COLLISIONS` a brzdění $\frac{2}{5}\,\text{min\_ttc\_s}$ (převzato z [pilot_maraton/service.py](file:///e:/robotour/robot-platform/pilot_maraton/service.py#L504-L548)).
- Tvrdý geozámek (Geofence): Pokud $\sqrt{x^2 + y^2} \ge R_{\text{limit}} - 0.2\text{ m}$ a rychlost míří ven z kružnice, dopředná rychlost je omezena na `0` a je povoleno pouze otočení dovnitř kruhu.

### 3.5 Výstupní soubory mise (`/data/robot/pilot_explore/<yyyy-mm-dd>/<HH-MM-SS>/`)
Při dokončení nebo přerušení mise se automaticky uloží:
1. `explore_log.csv`: `10 Hz` záznam (`time,x_m,y_m,heading_deg,pitch_deg,roll_deg,v_odo_cms,wz_degs,loc_mode,loc_conf,explored_m2,frontiers,nav_state,target_left,target_right,obs_cm,ttc_s`).
2. `map_final.npz`: Komprimované NumPy pole (`cell_state`, `log_odds_trav`, `log_odds_3d`, `roughness_cost`, `meta_json`).
3. `boundary_polygon.json`: Vektorové polygony prozkoumané plochy a hranic s atributy důvodu (`OBSTACLE_3D`, `TERRAIN_HAZARD`, `DISTANCE_LIMIT`), pro zobrazení v UI nebo následné zpracování v `maps/`.
4. `map_preview.png`: Barevná vizualizace mapy (`šedá`=neznámé, `zelená`=hladké, `žlutá`=hrubší sjízdné, `oranžová`=terénní vada, `červená`=3D překážka, `modrá přerušovaná`=limit $R_{\text{limit}}$, `bílá`=trajektorie robota).
5. `explore_summary.json`: Souhrnné metriky mise (doba, ujetá dráha, prozkoumaná plocha $\text{m}^2$, podíl pokrytí, počet smyček SLAMu, uzavřenost hranice).

---

## 4. Fázovaný implementační plán

| Fáze | Cíl a rozsah prací | Dotčené soubory | Kritérium dokončení |
| :--- | :--- | :--- | :--- |
| **Fáze 1: Příprava rozhraní & kostry** | Doplnění sekundární pózy `robot-explore-pose`, `raw_grid_b64` a `scan_1deg_cm` do `lidar/`, přidání endpointů do `logger/`, základní kostra `pilot_explore/` (`main.py`, `drive_client.py`, `data_logger.py`, `service.py` s TCP příkazy). | `lidar/collisions/collision_service.hpp`, `lidar/traversability/*`, `logger/logger_service.py`, `pilot_explore/{main,service,drive_client,data_logger}.py` | C++ test projde, `robot_lidar_tcp` běží bez GNSS při 20Hz ZMQ `POSE`; `PING` na `9106` vrací `PONG PILOT_EXPLORE`. |
| **Fáze 2: Bez-GNSS lokalizace (`localizer.py`)** | Implementace `OdometryImuPredictor`, 2D CSM s `Degeneracy Guard`, Keyframe správa a řídká optimalizace Pose-Graphu. | `pilot_explore/localizer.py` | V syntetických testech se simulovaným driftem gyra $2^\circ/\text{min}$ a 5 % prokluzem smyčka klesne s chybou pod $0.25\text{ m}$; na otevřené louce bez skoků. |
| **Fáze 3: Globální mapa & Frontiery** | Implementace `TraversabilityGridMap` (`10 cm` log-odds + `20 cm` C-space + extrakce hranice) a `FrontierExplorer` (viewpointy + Wavefront Dijkstra + hystereze + blacklist). | `pilot_explore/grid_map.py`, `pilot_explore/frontier_planner.py` | Čas aktualizace + plánování na $1240\times 1240$ mřížce je $< 40\text{ ms}$; extrahovaný polygon přesně kopíruje překážky i kruh $R_{\text{limit}}$. |
| **Fáze 4: Řízení & 2D Simulátor** | Implementace `ExploreMotionController` (`INIT_SCAN`..`RETURNING_HOME`, antikolize, geofence), napojení do `service.py` a kompletní 2D simulace v testech. | `pilot_explore/motion_controller.py`, `pilot_explore/service.py`, `pilot_explore/test_pilot_explore.py` | Simulovaný robot samostatně prozkoumá zadané arény ($> 98\,\%$ dosažitelné plochy, návrat domů $< 0.5\text{ m}$). |
| **Fáze 5: `mission_explore` & Polní testy** | Vytvoření služby `mission_explore` (port `9034`), systemd skriptů `install/*`, oživení na reálném robotovi s progresivními limity `10 m` $\rightarrow$ `25 m` $\rightarrow$ `50 m`. | `mission_explore/*`, `install/pilot_explore_*.sh`, `install/mission_explore_*.sh`, `readme.md` | Úspěšné dokončení autonomního průzkumu `50 m` na reálném podvozku bez GNSS a uložení platných mapových výstupů. |

---

## 5. Verifikační plán (Automatizované testy v1)

Sada testů `python -m unittest pilot_explore/test_pilot_explore.py` musí před nasazením na robota pokrýt:

1. **Test protokolu TCP (`9106`) a stavového stroje služby:**
   - `PING`, `START` (bez argů $\implies R_{\text{limit}} = 50.0\text{ m}$), `START 25`, `START {"radius_m": 15}`, `PAUSE`/`RESUME`, `RETURN_HOME`, `STOP`, odmítnutí neplatného JSONu či záporného poloměru.
2. **Testy bez-GNSS lokalizátoru (`localizer.py`):**
   - ZUPT zamčení při nulové změně `left_steps`/`right_steps` (nulový drift při stání).
   - Korekce $5\,\%$ odchylky rychlosti (`1.05`).
   - 2D CSM zarovnání posunutého a pootočeného skenu ($+15\text{ cm}, +2^\circ$) na chybu $< 3\text{ cm}, < 0.3^\circ$.
   - Degeneracy Guard: prázdná louka i dlouhá rovná zeď nesmí způsobit podélný ústřel.
   - Loop Closure po $200\text{ m}$ čtvercové dráze se simulovaným driftem gyra: srovnání koncové chyby před a po optimalizaci Pose-Graphu.
3. **Testy mapy a klasifikace hranic (`grid_map.py`):**
   - Přechod `UNKNOWN` $\rightarrow$ `FREE` pouze při přímém zásahu země (`seen == True`), nikoliv přes vzdálené 3D body.
   - Ověření absence dvojité inflace (šířka dveří `1.1 m` zůstane průjezdná v `C_SPACE_FREE` pro robota se šířkou C-space `0.76 m`).
   - Extrakce polygonu hranice a správné rozlišení `OBSTACLE_3D`, `TERRAIN_HAZARD` a `LIMIT_BOUNDARY`.
4. **End-to-End 2D simulační testy (`FrontierExplorer` + `ExploreMotionController`):**
   - **Scénář A (Uzavřená místnost / dvůr se sloupy, $R_{\text{limit}} = 15\text{ m}$):** Robot provede `INIT_SCAN`, objede sloupy, prozkoumá $> 98\,\%$ dosažitelné plochy, uzavře hranici a vrátí se na `(0, 0)`.
   - **Scénář B (Otevřená louka s jedním plotem a kruhovým limitem $R_{\text{limit}} = 20\text{ m}$):** Robot nikde nepřekročí vzdálenost `20.0 m`, obkrouží dosažitelnou část hranice `20 m` i podél plotu a bezpečně se vrátí domů.
   - **Scénář C (Slepá ulička a úzký průchod $0.55\text{ m}$):** Robot u úzkého průchodu neuvízne, zmapuje ho z viewpointu a označí hranici bez kolize.
   - **Scénář D (Výpadek `COLLISIONS` nebo `GYRO` za jízdy):** Okamžité zastavení do $0.2\text{ s}$.
