# Krok B — Živá architektura služeb (`9002 LIDAR`, `9224 LIDAR-PROC`, `9016 GNSS-IMU`, `9009 FUSION` Varianta A)

Tento dokument shrnuje kompletní implementaci **Kroku B** podle návrhů z [otazky-blok6.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/otazky-blok6.md), [vztazne-soustavy-analyza.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/vztazne-soustavy-analyza.md) a [krok_a2_benchmark.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/krok_a2_benchmark.md).

---

## 1. Implementovaná topologie služeb (striktní acyklický DAG)

| Pásmo | Služba (Port) | Soubory | Role a rozhraní |
| :--- | :--- | :--- | :--- |
| **Pásmo 1** *(Senzor)* | **`9002 LIDAR`** | [`robot_lidar_tcp.cpp`](file:///e:/robotour/robot-platform/lidar/robot_lidar_tcp.cpp), [`lidar_controller.hpp`](file:///e:/robotour/robot-platform/lidar/lidar_controller.hpp), [`lidar_publisher.hpp`](file:///e:/robotour/robot-platform/lidar/lidar_publisher.hpp), [`point_buffer.hpp`](file:///e:/robotour/robot-platform/lidar/point_buffer.hpp) | Čistý UDP příjem přes Unitree SDK2, záznam `L2RAW01` (bez blokujícího `PLYLogger`), zápis surových paketů do POSIX SHM `/robot_lidar_raw`, ZMQ `ipc:///tmp/robot-lidar` (`DISTANCE` 20 Hz + `LIDAR_RAW_PTR`). Odstraněny staré služby `9222/9223`. |
| **Pásmo 1** *(Senzor)* | **`9016 GNSS-IMU`** | [`light_fusion.py`](file:///e:/robotour/robot-platform/gnss-imu/light_fusion.py), [`service.py`](file:///e:/robotour/robot-platform/gnss-imu/service.py) | Zachováno 20Hz ZMQ `ipc:///tmp/robot-gnss-imu` (`GYRO`); payload zpětně kompatibilně rozšířen o `"batch"` (5–6 pravotočivých `111,4 Hz` vzorků `[ts, gx, gy, gz, ax, ay, az]`), `"bias_deg_s"` a `"pitch_bias"`/`"roll_bias"`. |
| **Pásmo 2a** *(Transformace)* | **`9224 LIDAR-PROC`** | [`lidar_proc_service.cpp`](file:///e:/robotour/robot-platform/lidar/lidar_proc_service.cpp), [`lidar_proc_engine.hpp`](file:///e:/robotour/robot-platform/lidar/core/lidar_proc_engine.hpp), [`shm_ring.hpp`](file:///e:/robotour/robot-platform/lidar/core/shm_ring.hpp) | Samostatný C++17 démon. Odebírá `/robot_lidar_raw` + `ODM` + `9016` dávku (L2 IMU jako fallback), **nikdy nečte `9009 FUSION`**. Počítá deskewing v CoR `B`, `SurfacePatch` (`12×12 m @ 10 cm`), `LIDAR-ODO` a křížový ZUPT. Zapisuje `/robot_lidar_deskewed` a publikuje `ipc:///tmp/robot-lidar-proc` (`LIDAR_ODO`, `SURFACE`, `LIDAR_DESKEW_PTR`). |
| **Pásmo 2b** *(Troje hodinky)* | **`9009 FUSION`** *(Varianta A)* | [`local_odom.py`](file:///e:/robotour/robot-platform/fusion/core_modules/local_odom.py), [`global_localizer.py`](file:///e:/robotour/robot-platform/fusion/core_modules/global_localizer.py), [`core.py`](file:///e:/robotour/robot-platform/fusion/core.py), [`poller.py`](file:///e:/robotour/robot-platform/fusion/poller.py), [`publisher.py`](file:///e:/robotour/robot-platform/fusion/publisher.py) | V rámci jedné služby na `9009` striktně odděluje **Hodinky #1 (`LocalOdomTracker` -> topic `LOCAL_ODOM`, běží i bez GPS v budově)** a **Hodinky #2+#3 (`GlobalLocalizer` -> topic `MAP_CORRECTION` + `enu_anchor`/`UNANCHORED`)**. Zpětně kompatibilní `SOLUTION` skládá pro stávající piloty bez přepisu `odom`. |

---

## 2. Binární SHM kontrakty (`lidar/core/shm_ring.hpp`)

Oba kruhové buffery používají bez zámků (lock-free seqlock `seq_guard` + atomický `write_seq`) vzor **1 zapisovatel / N čtenářů**:

1. **`/robot_lidar_raw` (`RawLidarRingShm`, `1 024` slotů, ~`1,13 MB`):**
   * Každý slot (`RawLidarSlot`) nese `mono_ts_ns`, `record_type` (`1 = Point 1044 B`, `2 = Imu 80 B`) a surový `payload[1044]`.
   * V [`lidar_controller.hpp`](file:///e:/robotour/robot-platform/lidar/lidar_controller.hpp) se zapisuje v reálném čase hned vedle `raw_logger`.
2. **`/robot_lidar_deskewed` (`DeskewedLidarRingShm`, `32` slotů, ~`7,4 MB`):**
   * `DeskewedScanSlot` obsahuje `t_ref_ns`, `t_start_ns`, $\delta SE(3)$ (`delta_t`, `delta_q`), kumulovanou pózu `pose_t`/`pose_q`, `cov_diag[6]`, `v_lidar_m_s` a bitovou masku `flags` (`DEGEN_TRANS`, `DEGEN_ROT`, `WHEEL_LIDAR_MISMATCH`, `SLIP_SUSPECTED`, `USED_F9R_IMU`, `USED_ODM`, `STATIONARY`).
   * Až `8 192` narovnaných bodů (`DeskewedPointPod`, `20 B/bod`: `x, y, z, intensity, t_offset_ns`), čímž je od Kroku B připravena jak pro `9225 SLAM-MAP`, tak pro budoucí kanál $\text{Age} = T_{\text{cam}} - t_{\text{point}}$ a odrazivost `905 nm` v `PERCEPTION-TENSOR` (`B6-Q3`).
   * Součástí každého slotu je kompletní `SurfacePatchPod` (`120 × 120` buněk `cls`, `z_mm`, `roughness_mm` + až `512` 3D hraničních bodů).

---

## 3. Přenos do provozu (build a spuštění na Jetson Orin)

Protože ostré binárky (`9002` a `9224`) využívají Linux POSIX SHM (`librt`), `unilidar_sdk2` a `libzmq`, zkompilují se přímo na cílovém počítači robota pomocí aktualizovaného [`lidar/CMakeLists.txt`](file:///e:/robotour/robot-platform/lidar/CMakeLists.txt):

```bash
cd lidar
mkdir -p build && cd build
cmake ..
make -j4
```

* Výstupní binárky: `lidar/bin/robot_lidar_tcp` (port `9002`) a `lidar/bin/lidar_proc_service` (port `9224`, TCP příkazy: `PING`, `START`, `STOP`, `STATUS`, `RESET_ODOM`, `EXIT`, `SHUTDOWN`; volitelně `--calib <cesta> --autostart`).

---

## 4. Výsledky verifikačních testů po finálních úpravách

| Sada testů | Příkaz | Výsledek | Co bylo ověřeno |
| :--- | :--- | :---: | :--- |
| **C++17 jádro & SHM / `LidarProcEngine`** | `g++ -O3 -std=c++17 -Wall -Wextra -I lidar/core lidar/tools/test_lidar_core.cpp -o lidar/build/test_lidar_core.exe` + spuštění | **PASS (0 varování)** | Všech 7 sad testů včetně `ShmRingAccessor` (seqlock + přepis po 32 slotech), end-to-end `LidarProcEngine` (`ODM` + `9016 batch` + `RawLidarRingShm -> DeskewedLidarRingShm`, `used_f9r_imu=true`, `points=2040`, `t_offset_ns=-85000000`, `intensity=77`) a `F9rUbxTimeline`. |
| **`lidar_replay.exe` kompilace** | `g++ -O3 -std=c++17 -Wall -Wextra -I lidar/core lidar/tools/lidar_replay.cpp -o lidar/build/lidar_replay.exe` | **PASS (0 varování)** | Offline nástroj nadále čistě sestavitelný s novým jádrem. |
| **`gnss-imu` (`9016`)** | `python -m unittest test_light_fusion.py` | **PASS (`11` testů)** | Kalibrace 3osého biasu (`bias_x, bias_y, bias_z`), sběr `5–6` surových vzorků do `"batch"`, atomické vyčtení přes `pop_20hz_with_batch()`, zastropování při přetečení i původní 20Hz testy. |
| **`fusion` (`9009` Varianta A + regrese)** | `python -m unittest test_fusion_upgrade.py test_varianta_a.py` | **PASS (`21` testů)** | Všech 18 původních regresních testů + `test_varianta_a.py`: start bez GPS (`UNANCHORED` + funkční `LOCAL_ODOM`), pohlcení `+3,5 m` skoku RTK výhradně v `MAP_CORRECTION` bez skoku v `odom`, režim `wheel_lidar_mismatch` i fallback na `ODM` při `degenerate_trans`. |
| **`drive` (`9003 ODM`)** | `python -m unittest drive/tests/test_odm_handler.py` | **PASS (`1` test)** | Přítomnost `host_mono_ns` a původních polí topicu `ODM`. |
