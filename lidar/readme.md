# LiDAR služby (`9002 LIDAR` + `9224 LIDAR-PROC`, Unitree L2)

Zpracování dat z Unitree L2 LiDARu je rozděleno do dvou nezávislých procesů v Pásmu 1 a Pásmu 2 bez zpětné vazby z `9009 FUSION` (čistě acyklický DAG):

1. **Port `9002` (`LIDAR` — `robot_lidar_tcp`, Pásmo 1 — senzor):**
   - Přímý příjem UDP paketů z Unitree L2 (`unitree_lidar_sdk2`), kalibrace (`CALIBRATE` -> `calibration.dat`), maska podvozku a zápis surového logu (`raw-*.dat`).
   - Zápis surových paketů (Point + L2 IMU) do POSIX sdílené paměti `/dev/shm/robot_lidar_raw` (`RawLidarRingShm`).
   - ZMQ PUB `ipc:///tmp/robot-lidar`: deterministická bezpečnostní vzdálenost `DISTANCE` (20 Hz) pro všechny piloty a logger.
   - ZMQ PUB `ipc:///tmp/robot-lidar-raw`: notifikace `LIDAR_RAW_PTR` (až 200 Hz) pouze pro odběratele SHM.

2. **Port `9224` (`LIDAR-PROC` — `lidar_proc_service`, Pásmo 2 — zpracování):**
   - Čte surový kruhový buffer `/dev/shm/robot_lidar_raw` + notifikace `ipc:///tmp/robot-lidar-raw` (`LIDAR_RAW_PTR`).
   - Odebírá `ODM` (`ipc:///tmp/robot-drive`) a 20 Hz dávku 111 Hz gyroskopu `GYRO` (`ipc:///tmp/robot-gnss-imu`). **Nikdy neodebírá `ipc:///tmp/robot-fusion`**.
   - Provádí motion deskewing v CoR robota (`B`), Point-to-Plane ICP `LIDAR-ODO` s detekcí degenerace i prokluzu kol, a výpočet `SurfacePatch` (`12×12 m @ 10 cm`, hrana cesty / traverzibilita).
   - Zapisuje narovnané skeny (včetně `t_offset_ns` a `intensity`) a `SurfacePatch` do `/dev/shm/robot_lidar_deskewed` (`DeskewedLidarRingShm`).
   - ZMQ PUB `ipc:///tmp/robot-lidar-proc`: `LIDAR_ODO` (~10 Hz), `SURFACE` (~10 Hz), `LIDAR_DESKEW_PTR`.
   - TCP příkazy (`127.0.0.1:9224`): `PING` (`PONG LIDAR_PROC`), `START`, `STOP`, `STATUS`, `RESET_ODOM`, `EXIT`, `SHUTDOWN`.

> Pozn.: Původní profily `9222 LIDAR-COLLISIONS` a `9223 LIDAR-TRAVERSABILITY` jsou *obsolete* (archivovány v `lidar/collisions/` a `lidar/traversability/`).

## Build a unit testy (Jetson Orin)

```bash
cd /opt/projects/robotour/lidar
mkdir -p build && cd build
cmake ..
make -j$(nproc)
chmod +x ../bin/robot_lidar_tcp ../bin/lidar_proc_service ../bin/lidar_replay ../bin/test_lidar_core
/opt/projects/robotour/lidar/bin/test_lidar_core
```

## Registrace systemd a diagnostika

```bash
cd /opt/projects/robotour/install
chmod +x lidar_service_register.sh lidar_service_unregister.sh lidar_proc_register.sh lidar_proc_unregister.sh
./lidar_service_register.sh
./lidar_proc_register.sh

# Živá kontrola obou služeb, /dev/shm i ZMQ toků:
python3 /opt/projects/robotour/lidar/tools/test_lidar_services.py --start --listen 3 --stop
```

## `setMode` bitmaska (Unitree L2)

| Bit | Funkce | Hodnota 0 | Hodnota 1 |
| --- | ------ | --------- | --------- |
| 0 | FOV | Standard FOV (180°) | Wide-angle FOV (192°) |
| 1 | Rozměr skenu | 3D measurement mode | 2D measurement mode |
| 2 | Interní IMU | Disable IMU | Enable IMU |
| 3 | Rozhraní | Network port mode | Serial port mode |
| 4 | Start po zapnutí | AutoStart when powered on | Wait for startup command |
| 5–31 | Reserved | Reserved | Reserved |
