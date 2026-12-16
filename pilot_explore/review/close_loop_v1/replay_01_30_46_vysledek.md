# Replay reálných dat `1970-01-01 / 01-30-46` s Krokem 3

Surový záznam L2 LiDARu ([raw-01-30-45-821.dat](file:///e:/robotour/robot-platform/data/robot/lidar/1970-01-01/_raw/raw-01-30-45-821.dat), 6 553 skenů) + telemetrie kol (`ODM`), inerciální jednotky (`GYRO`) a lokální odometrie (`LOCAL_ODOM` z [logger-01-17-23.dat](file:///e:/robotour/robot-platform/data/robot/logger/1970-01-01/logger-01-17-23.dat)) byly znovu přehrány přes reálné jádro `LidarProcEngine` a pipeline `pilot_explore`.

## Srovnání map

![Srovnání původní mapy, baseline replay a nového Kroku 3](comparison_01_30_46.png)

![Nová mapa 01-30-46 po Kroku 3](map_preview_01_30_46_step3.png)

### Co je na nové mapě vidět
- **Středový svislý koridor je čistý a nerozdvojený:** v původním záznamu (`1`) i baseline replayi (`2`) vznikla uprostřed chodby červená dělicí „zeď“ z ~1,5–2,6 m bočního driftu při návratu z dolní části budovy. S Krokem 3 (`3`) se návratové průjezdy srovnaly zpět do stejné chodby bez zdvojení stěn a koncová poloha robota (`y = -0,401 m`) je zpět uprostřed výchozího koridoru místo posunutých `+1,566 m`.
- **Celá budova drží pravé úhly (90°):** v prvních ~98 s jízdy po odjezdu od startu mírně uhnula výchozí odometrie směrem dolů/vpravo; v `BASELINE` ji pak zpětný `+6°` drift v dolní T-křižovatce náhodně narovnal vůči okraji PNG za cenu rozdvojení středové chodby. V `STEP3` je celý půdorys budovy vůči startovnímu směru souměrný a pravoúhlý.

## Číselné srovnání

| Metrika | Původní `01-30-46` | Replay Baseline (Krok 2 bez matcheru) | Replay Krok 3 (Scan-to-Map + LC) |
| --- | ---: | ---: | ---: |
| Zpracované skeny | 6 546 | 6 553 | 6 551 |
| Ujetá trasa (`traveled_m`) | 377,1 m | 377,1 m | 377,1 m |
| Prozkoumaná plocha | 615,37 m² | 613,79 m² | 548,56 m² *(bez duplicit)* |
| Sjízdné buňky | 513,62 m² | 519,39 m² | 461,57 m² |
| 3D překážky | 95,77 m² | 87,85 m² | 80,83 m² |
| Počet polygonů | 13 | 8 | 4 |
| Koncová poloha `(x, y)` | (-6,877; +1,548) m | (-6,873; +1,566) m | (-6,462; -0,401) m |
| Aplikované korekce (`map_corr_count`) | 0 | 0 | 326 |
| Loop closure události | 0 | 0 | 1 (`t=250,59 s`, `dyaw=-3,5°`, inliery 67,9% → 91,0%) |
| Výsledná korekce `T_corr` | — | — | `dx=+0,348 m`, `dy=-2,221 m`, `dyaw=-2,12°` |

## Úprava parametrů zjištěná na reálném replayi
Během ladění na `01-30-46` jsme doplnili 3 klíčová omezení do [scan_matcher.py](file:///e:/robotour/robot-platform/pilot_explore/scan_matcher.py) a [service.py](file:///e:/robotour/robot-platform/pilot_explore/service.py):
1. **Zákaz srovnávání proti čerstvým zdem:** `min_wall_age_local = 60` (~7 s), `min_wall_age_loop = 80` (~9,5 s) — původní práh 4 snímků způsoboval při rychlé jízdě klouzání úhlu (`-10,5°`) vůči zdi právě namalované před robotem.
2. **Úhlová brzda (`max_wz_deg_s = 15°/s`):** při otáčení na místě matcher nekoriguje, aby nechytal zpoždění mezi `LOCAL_ODOM` a `SurfacePatch`.
3. **Odmítnutí okrajových maxim (`|raw_dx|, |raw_dy| >= 1,95 m` nebo `|raw_dyaw| >= 11,5°`):** brání přichycení na okraj prohledávaného okna v dlouhých koridorech.
