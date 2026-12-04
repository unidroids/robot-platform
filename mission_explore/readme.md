# Služba `MISSION-EXPLORE` (TCP port `9034`)

Orchestrátor autonomního bez-GNSS průzkumu terénu přes HMI displej `TERMINAL` (`9022`):

1. **Krok 0:** `PING` kontrola `10` mikroslužeb (`TERMINAL`, `DRIVE`, `GNSS-IMU`, `LOGGER`, `FUSION`, `CAMERA-STEREO`, `LIDAR`, `LIDAR-PROC`, `OOW-BRIDGE`, `PILOT-EXPLORE`). Nepoužívá `GNSS-GPS`, `GNSS-DUAL`, `RTK`, `MAPS` ani `QRSCANER`.
2. **Krok 1:** Spuštění `LOGGER`, `DRIVE`, `GNSS-IMU`, `FUSION`.
3. **Krok 2:** Výběr okruhu na terminálu (`radius_10`, `radius_20`, `radius_35`, `radius_50`).
4. **Krok 3:** Spuštění `LIDAR START`, `LIDAR-PROC START`, `LIDAR-PROC RESET_ODOM`, neblokující `CAMERA-STEREO START`, `DRIVE ON`, `PILOT-EXPLORE START`.
5. **Krok 4:** Monitoring plochy ($\text{m}^2$, $\%$), počtu frontierů a vzdálenosti od startu (`Pause`, `Domů`, `Stop`).
6. **Krok 5:** Po `FINISHED` / `STOPPED` okamžité zastavení aktivních služeb, zvuková/světelná signalizace a vypnutí motorů po `acknowledge`.

## Spuštění a testy

```bash
python3 mission_explore/main.py --port 9034
python3 -m unittest mission_explore/test_mission_explore.py
```
