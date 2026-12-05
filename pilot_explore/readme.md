# Služba `PILOT-EXPLORE` (TCP port `9106`)

Autonomní průzkumný pilot bez závislosti na GNSS, postavený nativně nad rozdělenou architekturou Kroku B:

- **Lokalizace (`pose_tracker.py`):**
  - Primární vstup: `ipc:///tmp/robot-fusion` (`LOCAL_ODOM`, `9009 FUSION`, běží i v interiéru jako `UNANCHORED`).
  - Záložní vstup: `ipc:///tmp/robot-lidar-proc` (`LIDAR_ODO`, `9224 LIDAR-PROC`).
  - Ukotvení lokálního pravotočivého rámce FLU (`+X` vpřed při startu, `+Y` vlevo, `yaw` CCW `+`) na startovní pózu `(0, 0, 0)`.
- **Vnímání (`shm_reader.py` + `grid_map.py`):**
  - Přímé bez-zámkové čtení POSIX SHM `/dev/shm/robot_lidar_deskewed` (`DeskewedLidarRingShm`) spouštěné notifikací `LIDAR_DESKEW_PTR` / `SURFACE`.
  - Neinflovaná `120×120 @ 10 cm` klasifikace `SurfacePatch` (`CellClass` `0..8`) se zapisuje do globální `10 cm` log-odds mřížky bez dvojité inflace a převádí na `20 cm` C-space pro plánovač.
  - Tvrdý přední nárazník `70 cm` (`DISTANCE` z `9002 LIDAR` + `SURFACE.min_corridor_clear_m` z `9224 LIDAR-PROC`).
- **Plánování a řízení (`frontier_planner.py` + `motion_controller.py`):**
  - Wavefront Dijkstra nad `20 cm` C-space, shlukování a dělení frontierů, výběr pozorovacích bodů s přímou viditelností a návrat domů `(0, 0)` po dokončení průzkumu.
  - Export výstupů mise (`explore_log.csv`, `map_final.npz`, `boundary_polygon.json`, `map_preview.png`, `explore_summary.json`) do `/data/robot/pilot_explore/<yyyy-mm-dd>/<HH-MM-SS>/`.

## TCP protokol (`127.0.0.1:9106`)

- `PING` → `PONG PILOT_EXPLORE`
- `START` / `START <radius_m>` / `START <json>` → `OK` (`radius_m` v intervalu `[5, 200] m`)
- `PAUSE` / `RESUME` / `RETURN_HOME` / `STOP` → `OK`
- `STATUS` → jednořádkový JSON (`state`, `nav_state`, `explored_area_m2`, `explored_ratio`, `frontiers_count`, `x_m`, `y_m`, `yaw_deg`, ...)

## Spuštění a testy

```bash
python3 pilot_explore/main.py --port 9106
python3 -m unittest pilot_explore/test_pilot_explore.py
```

Analyzed grid_map.py:L340-462

Význam barev v [map_preview.png](file:///e:/robotour/robot-platform/data/robot/pilot_explore/2026-12-05/03-47-29/map_preview.png) podle vykreslování v [grid_map.py](file:///e:/robotour/robot-platform/pilot_explore/grid_map.py#L420-L442) a klasifikace v [surface_analyzer.hpp](file:///e:/robotour/robot-platform/lidar/core/surface_analyzer.hpp#L15-L36) (1 pixel = 10 × 10 cm, nahoru je `+X`, doleva `+Y`):

| Barva | Stav v mapě | Význam |
| --- | --- | --- |
| **Zelená** | `FREE` | Potvrzená hladká sjízdná podlaha (drsnost `< 3,5 cm`). |
| **Žlutá** | `ROUGH` | **Hrubý, ale stále sjízdný povrch** (drsnost `3,5–7,0 cm`, např. tráva, štěrk, v pokoji zmačkaný igelit na podlaze nebo hrana u zdi/nábytku). Plánovač přes ni **smí jet**, jen ji oproti zelené mírně penalizuje. |
| **Oranžová** | `TERRAIN_HAZARD` | **Nesjízdná terénní překážka** (plánovač se jí vyhýbá stejně jako červené). Slučuje 3 třídy: ostrý schod `> 4 cm` nebo drsnost `> 7 cm` (`STEP_HAZARD`), sklon `> 18°` (`SLOPE_HAZARD`) a propad/sráz (`NEGATIVE_DROP`). Právě palanda přehozená igelitem a chyba v `NEGATIVE_DROP` před dnešní opravou vyrobily tu velkou oranžovou plochu. |
| **Červená** | `OBSTACLE_3D` | Potvrzená svislá 3D překážka nebo převis do výšky `1,40 m` nad zemí (`OBSTACLE` / `OVERHANG`) – stěny, pevný nábytek, sloupky palandy. |
| **Středně šedá** | `UNKNOWN` | Neznámá buňka, kam nedopadl žádný bod. **Šedé body/pruhy křížem přes postel** jsou právě optické stíny od prken/nohou palandy a záhybů igelitu (místa, kam laser neviděl). |
| **Tmavě šedá + modrá kružnice** | `OUTSIDE_LIMIT` | Oblast mimo zvolený poloměr průzkumu (`R = 10 m`). |
| **Bílá** | Trajektorie robota | Projeta trasa robota  |