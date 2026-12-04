# Unidroids Robot Platform

Tento repozitář obsahuje zdrojové kódy a dokumentaci autonomního robota týmu **Unidroids**. Náš robot je navržen s důrazem na modularitu, jednoduchost údržby a přehlednou softwarovou architekturu. 

Repozitář vznikl původně pro soutěž Robotour 2025, ale nyní slouží jako obecná softwarová platforma pro různé úkoly a mise.

## 🚗 Hardwarová výbava

| Komponenta         | Popis                                                            |
| ------------------ | ---------------------------------------------------------------- |
| Výpočetní jednotka | NVIDIA Jetson Orin Nano 8GB, JetPack 6.2                         |
| Kamery             | 2× Waveshare IMX219, 200°, CSI (stereo pohled dolů)              |
| LiDAR              | Unitree L2 (Ethernet)                                            |
| GNSS               | UM980 + L1/L2/L5 E6 anténa
| Kompas             | 10-axis IMU (USB)                                                |
| Dual GNSS Heading  | UM982 + 2x heliacal antána (USB)                                 |
| Mobilní základna   | Hoverboard s upraveným firmware (řízení přes USB sériovou linku) |
| Ovládání           | Gamepad a Android telefon (Infinix Smart 8)                      |
| Úložiště           | SSD Lexar NM620 2TB (Jetson root + data)                         |

## 🧠 Softwarová architektura

* **Operační systém:** Ubuntu (JetPack 6)
* **Programovací jazyk:** Python 3.10.12
* **Vývojové prostředí:** VSCode Remote – SSH (headless přes USB-C gadget mód)
* **Struktura:** oddělené služby pro kamery, LiDAR, řízení, GNSS a centrální FastAPI server
* **Komunikace:** 
  * Ovládání služeb probíhá přes TCP.
  * Sdílení dat je řešeno přes sdílenou paměť (shared memory) a ZeroMQ (ZMQ).
  * HTTP se používá pouze pro externí API (FastAPI).
* **Záznamy:** logování obrazu, lidarových dat, pohybu a GNSS do /robot/data/logs


## 🔌 Služby a porty

| Služba           | Port | Popis                                         |
| ---------------- | ---- | --------------------------------------------- |
| **CAMERA-STEREO**| 9001 | Ovládání kamer a vyčítání stereo obrazu       |
| **LIDAR**        | 9002 | Surový ovladač L2 lidaru (`robot_lidar_tcp`), SHM `/robot_lidar_raw`, ZMQ `DISTANCE` |
| **DRIVE**        | 9003 | Řízení podvozku (hoverboard) - Odometrie out |
| **GNSS-GPS**     | 9004 | Zpracování polohy UM980 (GPS + 130mm L1/L2/L5 E6 anténa) |
| **GAMEPAD**      | 9005 | Poskytuje informace z gamepadu                |
| **GNSS-DUAL**    | 9006 | Zpracování polohy UM982 (GPS + Heading) |
| **PERFECT**      | 9007 | PointPerfect NTRIP klient (SPARTAN data)     |
| **FUSION**       | 9009 | Fúze polohy (`LOCAL_ODOM`, `MAP_CORRECTION`, `SOLUTION` + `LIDAR_ODO`) |
| **LOGGER**       | 9012 | Centrální sběr a ukládání zpráv (ZMQ) do logu |
| **COMPASS**      | 9014 | Vyčítání 10-axis IMU (kompas), kalibrace, úhly a kvaterniony |
| **GNSS-RTK**     | 9015 | PointPerfect NTRIP klinet (RTCM data)  |
| **GNSS-IMU**     | 9016 | Zpracování UBX-ESF-RAW (100Hz IMU ze ZED-F9R) a 20Hz úhlový přírůstek |
| **— Telefon (HMI) —** | | *Služby pro telefon připojený k robotovi* |
| **HMI-BRIDGE**   | 9020 | Automatický servis pro HMI bridge na Android telefon|
| **QRSCANER**     | 9021 | Virtual service na skenování QR kódů přes HMI bridge|
| **TERMINAL**     | 9022 | Virtualní Terminál přes HMI bridge|
| **— Mise a dohled —** | | *Služby pro vzdálený dohled a spouštění misí* |
| **OOW-BRIDGE** | 9030 | Office of Watch (BLE server, android client) |
| **MISSION-ROBOTOUR** | 9031 | Robotour |
| **MISSION-TULAK** | 9032 | Tulák po Krasu |
| **MISSION-MARATON** | 9033 | Maraton |
| **MISSION-EXPLORE** | 9034 | Autonomní průzkum okolí bez GNSS |
| **— Mapy —** | | *Mapové služby* |
| **MAPS**   | 9040 | Mapová služba - postavená nad vlastním mapovou strukturou |
| **— Piloti —** | | *Navigační a rozhodovací služby* |
| **PILOT-WAYPOINTS** | 9101 | Autonomní řízení robota podle waypointů        |
| **PILOT-VISION** | 9102 | Vizuální navigace pro autonomní řízení        |
| **PILOT-MANUAL** | 9103 | Manuální řízení robota gamepadem        |
| **PILOT-ROBOTOUR** | 9104 | Řízení dle waypointů se zapojením kamery a LIDARu |
| **PILOT-MARATON**  | 9105 | Řízení pro maraton s vyhýbáním překážkám a detekcí krajnic |
| **PILOT-EXPLORE**  | 9106 | Autonomní průzkum a mapování terénu bez GNSS (`SHM` + `LOCAL_ODOM`) |
| **— Vidění —** | | *Vizuální percepční služby* |
| **VISION-QRCODE** | 9201 | Vyhledání QR Codu v kamerovém vstupu        |
| **VISION-LINE** | 9202 | Future - Vyhledání čáry z kamerovém vstupu      |
| **— Zpracování LiDARu —** | | *Percepce, deskewing a odometrie nad SHM* |
| **LIDAR-PROC** | 9224 | Motion deskewing, `LIDAR_ODO`, `SURFACE`, SHM `/robot_lidar_deskewed` |

## obsolete

| Služba           | Port | Popis                                         |
| ---------------- | ---- | --------------------------------------------- |
| **JOURNEY**      | *9004 | Hlavní orchestrátor workflow - (obsolete)     |
| **PILOT**        | *9008 | Autonomní řízení podle GPS - (obsolete)       |
| **HEADING**      | *9010 | Výpočet orientace (externí kompas/IMU)        |
| **VISION**       | *9011 | Zpracování obrazu z kamer a detekce čáry      |
| **OOW**          | *9013 | Office of Watch (BLE server, watchdog, příkazy z mobilní aplikace) |
| **LIDAR-COLLISIONS** | *9222 | Původní kolizní kurzy - (obsolete, nahrazeno `LIDAR-PROC` 9224) |
| **LIDAR-TRAVERSABILITY** | *9223 | Původní lokální 2D mapa sjízdnosti terénu - (obsolete, nahrazeno `LIDAR-PROC` 9224) |


## 🏆 Soutěže a mise (Challenges)

Architektura je rozdělena na obecné jádro a specifické mise. Dokumentaci a záznamy k jednotlivým soutěžím najdete v podsložce `challenges/`:

* [Robotour 2025](challenges/Robotour_2025/robotour_2025.md) – Původní soutěž, pro kterou byl robot postaven.
* [Tulák po Krasu 2026](challenges/Tulak_po_Krasu_2026/tulak_po_krasu.md) – Úpravy a odladění vizuální navigace po čáře.
* [Dívka 2026 II](challenges/Divka_2026_II/divka_2026_II_analyza.md) – Analýza ne/úspěchu.
* [Robotour 2026](challenges/Robotour_2026/robotour_2026.md) – Jízda podél GNSS.
* **Maraton 2026** – Ujet 5 km za méně než hodinu s vyhýbáním překážkám a detekcí krajnic.

## 📁 Struktura projektu

```
/robot-platform/
├── server/          # socket + HTTP servery
├── journey/         # plánování a workflow
├── camera/          # čtení, segmentace a logování kamer
├── lidar/           # TCP server pro lidar, transformace a analýza bodů
├── gnns/            # čtení pozice a rychlosti
└── install/         # systemd skripty, udev, konfigurace
```

Repozitář: [https://github.com/unidroids/robot-platform/](https://github.com/unidroids/robot-platform/)
