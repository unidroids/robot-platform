# Analýza problému: Autonomní průzkum okolí bez GNSS (`Mission Explore` & `Pilot Explore`)

Tento dokument shrnuje systémovou, geometrickou, lokalizační a algoritmickou analýzu nové mise **Explore** pro platformu Unidroids. Cílem je umožnit robotovi autonomně zmapovat sjízdnost terénu a kompletní hranici dosažitelné oblasti v okruhu zadaném při spuštění (výchozí **$R_{\text{limit}} = 50\text{ m}$**) bez jakékoli závislosti na GNSS.

---

## 1. Kontext a formální definice úlohy

### 1.1 Cíl mise
Služba **`PILOT-EXPLORE`** (navrhovaný port `9106`) pod orchestrací **`MISSION-EXPLORE`** (navrhovaný port `9034`) má za úkol:
1. Spustit se v neznámém prostředí bez satelitní navigace (GNSS není dostupné — kryté haly, hustý les, městské kaňony, podzemí či záměrně bez-GNSS režim).
2. Kontinuálně odhadovat vlastní polohu a orientaci $x(t), y(t), \psi(t)$ v lokálním souřadném systému ukotveném v bodě startu.
3. Pomocí dat z 3D LiDARu budovat a postupně rozšiřovat **globální 2D mapu sjízdnosti terénu**.
4. Systematicky prozkoumat **veškerou dosažitelnou sjízdnou plochu** až k její **úplné uzavřené hranici** dané buď fyzickou nesjízdností terénu/překážkou, nebo kruhovým vzdálenostním limitem $R_{\text{limit}}$ předaným v příkazu `START` (výchozí hodnota `50.0 m`).

### 1.2 Lokální souřadný systém $\mathcal{E}$
Aby byla zachována plná konzistence se stávajícími službami platformy ([gnss-imu](file:///e:/robotour/robot-platform/gnss-imu/readme.md), [lidar](file:///e:/robotour/robot-platform/lidar/readme.md), [pilot_maraton](file:///e:/robotour/robot-platform/pilot_maraton/service.py)), používáme následující definici:
- **Počátek $(0, 0)$:** Střed otáčení robota (CoR / RRP) v okamžiku přijetí příkazu `START`.
- **Osy:** Pravotočivý lokální rámec odpovídající orientaci `North-East` v `traversability_evaluator.hpp` při $\psi_0 = 0^\circ$:
  - $+X_{\text{world}}$ = směr pohledu robota při startu (ekvivalent lokálního „severu“ pro transformace).
  - $+Y_{\text{world}}$ = směr kolmo vpravo při startu (hodinový směr, CW).
- **Kurz $\psi \in [0^\circ, 360^\circ)$:** Měřen **po směru hodinových ručiček (CW)** od osy $+X_{\text{world}}$ (shodně s `delta_yaw` ze služby `gnss-imu`, kde `DEFAULT_ORIENTATION_SIGN = -1.0` převádí ENU CCW na CW).

### 1.3 Prostorový limit a obalová mřížka
Při výchozím limitu $R_{\text{limit}} = 50.0\text{ m}$:
- Zájmová oblast $\Omega = \{(x, y) \in \mathbb{R}^2 : \sqrt{x^2 + y^2} \le R_{\text{limit}}\}$ tvoří kruh o průměru **$100\text{ m}$** a ploše:
  $$A_{\Omega} = \pi R_{\text{limit}}^2 \approx 7\,854\text{ m}^2$$
- Aby mapa zachytila i překážky a hranice bezprostředně za limitem (dosah LiDARu vpřed $\sim 6\text{–}12\text{ m}$), volí se obalový čtverec mřížky s rezervou $M_{\text{pad}} = 12.0\text{ m}$ na každou stranu, tj. pro $R_{\text{limit}} = 50\text{ m}$ rozměr **$124 \times 124\text{ m}$** (polovina hrany $62\text{ m}$).

### 1.4 Matematická definice splnění úkolu (Plocha + Hranice)
Nechť $\mathcal{R}_{\text{free}} \subseteq \Omega$ je souvislá komponenta potvrzeně sjízdného konfiguračního prostoru robota (C-space po inflaci o poloměr šasi $R_{\text{robot}} = 37.5\text{ cm}$) obsahující startovní bod $(0, 0)$.

Průzkum je kompletní právě tehdy, když **neexistuje žádná aktivní frontier buňka** — tj. z žádného dosažitelného místa v $\mathcal{R}_{\text{free}}$ nelze bezpečně dojet a natočit přední senzor tak, aby odhalil novou dosud neviděnou buňku (`UNKNOWN`) uvnitř $\Omega$. Tím jsou splněny obě části zadání:
1. **Úplnost plochy:** Uvnitř $\mathcal{R}_{\text{free}}$ nezůstávají neprozkoumané kapsy ani ostrovy (s výjimkou vnitřků neprostupných překážek, kam senzor nevidí).
2. **Úplnost hranice $\partial \mathcal{R}$:** Každý hraniční úsek obklopující $\mathcal{R}_{\text{free}}$ je jednoznačně klasifikován jako:
   - `OBSTACLE_3D` — svislá překážka (zeď, plot, strom, sloup, zaparkované vozidlo),
   - `HAZARD_TERRAIN` — nesjízdný povrch (schod/obrubník $> 4\text{ cm}$, sklon $> 25^\circ$, vysoká drsnost $> 7\text{ cm}$, propad/voda),
   - `CHOKE_POINT` — úzký průchod užší než šířka C-space ($< 75\text{ cm}$), kam se robot bezpečně nevejde,
   - `LIMIT_BOUNDARY` — dosažený vzdálenostní limit $\sqrt{x^2 + y^2} \ge R_{\text{limit}}$.

---

## 2. Forenzní analýza stávající platformy Unidroids bez GNSS

### 2.1 Senzory a fyzikální charakteristika podvozku
Analýzou zdrojových kódů ([readme.md](file:///e:/robotour/robot-platform/readme.md), [lidar_controller.hpp](file:///e:/robotour/robot-platform/lidar/lidar_controller.hpp), [lidar_calibration.hpp](file:///e:/robotour/robot-platform/lidar/lidar_calibration.hpp), [pilot_maraton/service.py](file:///e:/robotour/robot-platform/pilot_maraton/service.py)) byly ověřeny tyto parametry:

| Složka | Zdrojový modul | Klíčové parametry a chování bez GNSS |
| :--- | :--- | :--- |
| **Podvozek & Odometrie** | [drive/service.py](file:///e:/robotour/robot-platform/drive/service.py)<br>[odm_handler.py](file:///e:/robotour/robot-platform/drive/handlers/odm_handler.py) | Diferenciální hoverboard, rozchod kol `530 mm`, čumák `+40 cm` před CoR, poloměr pro kolize `37.5 cm`. Publikuje ZMQ `ODM` (`left_steps`, `right_steps`, `left_speed`, `right_speed` v `mm/s`). Nutné buzení FW po `START` (`DRIVE 1 1 1` $\rightarrow$ `50 ms` $\rightarrow$ `DRIVE 1 0 0`). |
| **Korekce odometrie & ZUPT** | [fusion/core_modules/odometry.py](file:///e:/robotour/robot-platform/fusion/core_modules/odometry.py) | Systematická nadhodnota rychlosti hoverboardu o `+5 %` (`SCALE_FACTOR = 1.05`), ZUPT detekce stání při nulové změně `left_steps`/`right_steps` po `>= 80 ms` a `|v| < 20 mm/s`. |
| **100Hz IMU (ZED-F9R)** | [gnss-imu/service.py](file:///e:/robotour/robot-platform/gnss-imu/service.py)<br>[gnss-imu/light_fusion.py](file:///e:/robotour/robot-platform/gnss-imu/light_fusion.py) | Zprávy `UBX-ESF-RAW` (100 Hz) vycházejí z interního MEMS IMU **zcela nezávisle na příjmu družic GNSS**. Při `START` provádí `gnss-imu` 2s klidovou kalibraci `bias_z`, `pitch_bias`, `roll_bias` a publikuje 20Hz `GYRO` na `ipc:///tmp/robot-gnss-imu` (`delta_yaw` CW, `wz`, `pitch`, `roll`). |
| **3D LiDAR Unitree L2** | [lidar_controller.hpp](file:///e:/robotour/robot-platform/lidar/lidar_controller.hpp)<br>[point_buffer.hpp](file:///e:/robotour/robot-platform/lidar/point_buffer.hpp) | Montáž `+22 cm` před CoR, náklon vpřed ($\theta_y \approx -47.5^\circ$), maska šasi `x ∈ [-0.70, +0.23] m`, `y ∈ [-0.35, +0.35] m`. **Efektivní zorné pole je pouze přední polokoule $180^\circ$** (`-90°..+90°`), zadní polokoule je slepá! Dosah 3D překážek až `20 m`, spolehlivá hustota bodů na zemi pro sjízdnost **$\sim 1.0\text{–}5.5\text{ m}$ před CoR**. |

### 2.2 Čtyři kritické softwarové blokátory při absenci GNSS
Průzkum kódu odhalil, že současný řetězec `FUSION` $\rightarrow$ `LIDAR-*` by bez GNSS **zcela zkolaboval**:

```mermaid
flowchart LR
    IMU["gnss-imu (9016)<br/>20 Hz GYRO (funguje bez GNSS)"] --> FUSION["FUSION (9009)"]
    DRV["drive (9003)<br/>ODM (funguje bez GNSS)"] --> FUSION
    GNSS["gnss-gps / gnss-dual<br/>(NEDOSTUPNÉ)"] -. "Chybí FIX & UNIHEADING" .-> FUSION
    FUSION -. "core.ready == False -> NEPUBLIKUJE SOLUTION!" .-> LCOL["LIDAR-COLLISIONS (9222)<br/>WAITING FOR HEADING (>500 ms)"]
    FUSION -. "core.ready == False -> NEPUBLIKUJE SOLUTION!" .-> LTRAV["LIDAR-TRAVERSABILITY (9223)<br/>WAITING FOR FUSION (>500 ms)"]
```

1. **Blokátor 1 — Mlčení služby `FUSION` ([fusion/core.py](file:///e:/robotour/robot-platform/fusion/core.py#L262-L263), [fusion/publisher.py](file:///e:/robotour/robot-platform/fusion/publisher.py#L54-L56)):**
   `FusionPublisher._loop()` publikuje zprávy `SOLUTION` na `ipc:///tmp/robot-fusion` jen pokud `self.core.ready == True`. Příznak `ready` vyžaduje `self._have_position and self.heading.heading_initialized`. Bez příjmu GNSS fixu a azimutu (`UNIHEADING`/`BESTNAV`) zůstává `ready = False` navždy.
2. **Blokátor 2 — Zamrznutí C++ LiDAR profilů ([collision_service.hpp](file:///e:/robotour/robot-platform/lidar/collisions/collision_service.hpp#L394-L399), [traversability_service.hpp](file:///e:/robotour/robot-platform/lidar/traversability/traversability_service.hpp#L423-L428)):**
   Jak `CollisionService`, tak `TraversabilityService` poslouchají `ipc:///tmp/robot-fusion` (`SOLUTION`) a při stáří dat `> 0.5 s` přejdou do `WAITING_FOR_DATA` a nepublikují nic.
3. **Blokátor 3 — Statická paměťová kotva v `LIDAR-TRAVERSABILITY` ([traversability_evaluator.hpp](file:///e:/robotour/robot-platform/lidar/traversability/traversability_evaluator.hpp#L398-L403)):**
   Metoda `updateMemoryAnchor(lat_deg, lon_deg, ...)` při `|lat| < 1e-5` a `|lon| < 1e-5` vrací nulový posuv (`rem_north_cm = 0, rem_east_cm = 0`). Lokální `140×140` mřížka by se při jízdě neposouvala.
4. **Blokátor 4 — Dvojitá inflace a ztráta surové klasifikace v `grid_b64` ([traversability_evaluator.hpp](file:///e:/robotour/robot-platform/lidar/traversability/traversability_evaluator.hpp#L519-L527)):**
   Výstupní pole `cost_grid` (`80×80` po `10 cm`) obsahuje již provedenou `35 cm` inflaci překážek (`cost = 100`) a `100 cm` kvadratický repulzní polštář.
   - Pokud bychom tento již zinflovaný raster zapisovali do globální mapy a následně nad ním počítali C-space pro plánovač, dojde k **dvojité inflaci** (překážky nabobtnají na poloměr $> 70\text{ cm}$ a zablokují průchody šířky $1.2\text{ m}$).
   - Navíc z hodnoty `cost = 100` nelze zpětně rozlišit, zda jde o **3D zeď**, **terénní schod**, nebo jen **inflační halo** kolem skutečné hrany překážky.

> [!IMPORTANT]
> Z hlediska čistoty architektury je nutné:
> 1. Do C++ služeb v `lidar/` doplnit záložní odběr lokální pózy (`ipc:///tmp/robot-explore-pose`, aktivní kdykoli `fusion` nepublikuje), aniž by došlo ke kolizi bindu na `ipc:///tmp/robot-fusion`.
> 2. V `LIDAR-TRAVERSABILITY` volitelně publikovat i **neinflovanou klasifikaci buněk** (`raw_grid_b64`) a $1^\circ$ strukturální sken pro lokalizaci (viz sekce 4.3 a `implementace_v1.md`), případně zajistit v `pilot_explore` deterministický fallback přes morfologickou erozi.

---

## 3. Hloubková analýza lokalizace bez GNSS

### 3.1 Kvantifikace driftu Dead Reckoningu na ploše $R = 50\text{ m}$
Pro systematické pokrytí plochy o poloměru $50\text{ m}$ (kruh $\sim 7\,854\text{ m}^2$) s efektivním pásem záběru terénu šířky $\Delta w \approx 5\text{–}6\text{ m}$ ujede robot dráhu přibližně:
$$L_{\text{total}} \approx 800\text{–}1\,500\text{ m}, \quad T_{\text{mise}} \approx 15\text{–}25\text{ min}$$

Při samotné integraci `ODM` + `GYRO`:
- **Drift gyra za jízdy:** I po 2s klidové kalibraci biasu u ZED-F9R podléhá MEMS gyroskop teplotnímu a náhodnému driftu řádově $1.5^\circ\text{–}3.0^\circ/\text{min}$ (a chybě měřítka při mnoha otočkách o $90^\circ\text{–}180^\circ$). Po $10\text{ min}$ činí chyba kurzu typicky $\Delta \psi \approx 10^\circ\text{–}20^\circ$.
- **Příčná chyba z orientace:** Na poloměru $50\text{ m}$ znamená úhlová odchylka $15^\circ$ chybu polohy:
  $$e_{\perp} \approx 50\text{ m} \cdot \sin(15^\circ) \approx 12.9\text{ m}$$
- **Chyba dráhy z prokluzu kol:** Na trávě, hlíně či při ostrém otáčení dosahuje odometrická chyba $2\text{–}5\,\%$ (za $1\,000\text{ m}$ až $20\text{–}50\text{ m}$).

**Důsledek:** Samotný Dead Reckoning (`ODM + GYRO`) pro $R = 50\text{ m}$ nestačí — způsobil by „rozevírání“ stěn, překreslení dříve projetých cest falešnými překážkami a chybnou polohu kruhového limitu $50\text{ m}$.

### 3.2 Porovnání architektonických variant lokalizace

| Kritérium | A. Čistý Dead Reckoning (`ODM + GYRO + ZUPT`) | B. Plný 3D LiDAR SLAM (např. FAST-LIO2 / KISS-ICP v C++) | C. Hybridní 2D SE(2) Lokalizátor (`ODM + GYRO` + 2D CSM + Pose-Graph) |
| :--- | :--- | :--- | :--- |
| **Přesnost na $R = 50\text{ m}$** | Špatná ($5\text{–}15\text{ m}$ drift) | Vysoká v zástavbě, ale riziko selhání v otevřené trávě s předním kuželem | **Vysoká ($\le 0.15\text{–}0.40\text{ m}$) se smyčkami v zástavbě/lese, plynulá degradace na louce** |
| **Otevřená louka (bez 3D objektů)** | Funguje (řízeno ZUPT + gyrem) | **Kritické riziko** degenerace a „ustřelení“ Z/pitch osy do nekonečna | **Bezpečné:** Degeneracy Guard stáhne váhu LiDAR korekce na 0, řídí `ODM + GYRO` |
| **Výpočetní náročnost (Orin Nano)** | Zanedbatelná ($< 1\,\%$) | Vysoká (C++ voxelizace, KD-stromy, přepis `lidar/` SDK) | **Nízká ($\sim 5\text{–}8\,\%$ 1 jádra v NumPy/SciPy na 5–10 Hz)** |
| **Složitost integrace** | Nízká | Vysoká (nové C++ závislosti PCL/TBB/GTSAM) | **Optimální:** Čistý Python v `pilot_explore` + lehký $1^\circ$ sken z `lidar/` |

### 3.3 Návrh zvoleného hybridního lokalizátoru
Zvolená **Varianta C** kombinuje tři vzájemně se jistící vrstvy:

1. **Vysokofrekvenční prediktor (20 Hz, `ODM + GYRO + ZUPT`):**
   - Každý krok $\Delta t$ integruje korigovanou rychlost $v = \frac{v_{\text{left}} + v_{\text{right}}}{2 \cdot 1.05 \cdot 1000}\ [\text{m/s}]$ a přírůstek kurzu $\Delta \psi$ z `gnss-imu` (při ZUPT stání $\Delta \psi \equiv 0$, $v \equiv 0$):
     $$\psi_{k} = (\psi_{k-1} + \Delta \psi_k) \bmod 360^\circ$$
     $$x_k = x_{k-1} + v_k \Delta t \cos(\psi_{\text{mid}}), \quad y_k = y_{k-1} + v_k \Delta t \sin(\psi_{\text{mid}})$$
   - Zároveň aktualizuje okamžité náklony `pitch`, `roll`, nutné pro gravitační narovnání LiDAR bodů.

2. **Scan-to-Submap Matching nad 3D vertikální strukturou (5–10 Hz):**
   - **Kritický poznatek pro výběr bodů:** Pro scan matching **nesmíme** používat body na zemi ani nízký schod/trávu, protože jejich poloha v LiDARu závisí na výšce a předklonu robota. Používají se **výhradně body z vertikálních 3D struktur** ($Z_{\text{grav}} \in [25, 130]\text{ cm}$: kmeny stromů, zdi, ploty, sloupky, keře), agregované do $1^\circ$ polárního profilu přední polokoule (`180` paprsků).
   - **Correlative Scan Matcher (CSM):** Hledá maximum pravděpodobnosti shody aktuálního skenu s lokální referenční *strukturální submapou* v okně nejistoty prediktoru ($\Delta x, \Delta y \in [-0.20, +0.20]\text{ m}$, $\Delta \psi \in [-3.0^\circ, +3.0^\circ]$) pomocí vektorizovaného vyhodnocení nad předpočítaným polem vzdáleností (`scipy.ndimage.distance_transform_edt`), následovaného 3 iteracemi Gauss-Newtonova sub-pixelového dotažení.

3. **Degeneracy Guard (Ochrana na louce a u rovné zdi):**
   - Při nedostatku strukturálních bodů ($N_{\text{struct}} < 12$) nebo nízké rozlišitelnosti tvaru se spočte aproximovaná $3 \times 3$ informační (Hessova) matice skore korelace $H = \sum_i J_i^T J_i$ v prostoru $(x, y, \psi)$ a její vlastní čísla $\lambda_1 \ge \lambda_2 \ge \lambda_3$:
     - **Otevřená louka** ($\lambda_1, \lambda_2$ pod prahem): Korekce polohy i kurzu z LiDARu se neaplikuje (0 % riziko skoku), jede čistě kalibrovaný `ODM + GYRO + ZUPT`.
     - **Dlouhá rovná chodba / zeď** ($\lambda_1$ velké, $\lambda_2$ malé podél zdi): Aplikuje se pouze projekce korekce podél vlastního vektoru s vysokou informací (oprava vzdálenosti od zdi a azimutu), zatímco podélný posun zůstává pod kontrolou odometrie kol.

4. **Keyframe Pose-Graph & Loop Closure:**
   - Každých $\Delta s \ge 3.0\text{ m}$ nebo $|\Delta \psi| \ge 30^\circ$ uloží lokalizátor **Keyframe** $K_i = (x_i, y_i, \psi_i, \text{sken}_i, \text{lokální\_trav\_výřez}_i)$. Pro jízdu $1\,000\text{ m}$ vznikne jen $\sim 330$ uzlů.
   - Při přiblížení ke staršímu uzlu $K_j$ ($|i - j| > 8$, vzdálenost $< 6.0\text{ m}$) provede CSM širší hledání ($\pm 1.5\text{ m}, \pm 15^\circ$). Při silné geometrické shodě přidá hranu uzávěru smyčky a vyřeší řídkou linearizovanou soustavu Pose-Graphu (`scipy.sparse.linalg.spsolve`, trvání $< 10\text{ ms}$). Po optimalizaci póz $\{K_i\}$ se globální mapa sjízdnosti okamžitě přeskupí bez „zdvojených stěn“.

---

## 4. Analýza globální mapy sjízdnosti a klasifikace hranic

### 4.1 Proč nestačí klasická 2D raycast Occupancy Grid mapa
Klasická 2D mapa z laseru označí všechny buňky mezi senzorem a prvním odrazem jako `FREE`. U robota s šikmo sklopeným 3D LiDARem v terénu je to fatální chyba:
- Paprsek ve výšce $30\text{–}100\text{ cm}$ přeletí přes otevřený poklop kanálu, schod dolů ze zídky, vodní hladinu (zrcadlový odraz pryč od senzoru) i přes hlubokou strouhu až k protější zdi ve vzdálenosti $12\text{ m}$.
- **Závěr:** Do globální mapy sjízdnosti platí **striktní pravidlo potvrzení země**:
  1. **Přechod `UNKNOWN` $\rightarrow$ `TRAVERSABLE` / `ROUGH` / `TERRAIN_HAZARD`:** pouze na základě **přímého změření terénu** z vrstvy `LIDAR-TRAVERSABILITY` (`seen == True`), typicky v okruhu $1.0\text{–}5.5\text{ m}$ před CoR.
  2. **Zápis `OBSTACLE_3D`:** svislá překážka ze sektorů `COLLISIONS` nebo vysokých bodů ($Z \ge 12\text{ cm}$) se zapisuje v celém dosahu až $15\text{–}20\text{ m}$ (pomáhá pro včasné plánování i lokalizaci, ale prázdno *před* ní nad $5.5\text{ m}$ zůstává `UNKNOWN`, dokud robot nepřijede blíž a nepotvrdí podklad).
  3. **Detekce negativních překážek (voda / schod dolů):** Pokud `LIDAR-TRAVERSABILITY` detekuje neviděnou díru obklopenou zemí (`seen_neighbors >= 5`), zanese se natvrdo jako `TERRAIN_HAZARD`.

### 4.2 Paměťová architektura a rozlišení mapy
Na NVIDIA Jetson Orin Nano (8 GB RAM sdílené s GPU) držíme dvě synchronizované roviny mřížky:
1. **Detailní log-odds mapa (`cell_size = 0.10 m`):**
   - Pro výchozí $R_{\text{limit}} = 50\text{ m}$ ($\pm 62\text{ m}$ okno): rozměr $1240 \times 1240 = 1\,537\,600$ buněk.
   - Datové vrstvy v NumPy:
     - `log_odds_3d` (`float32`, $6.15\text{ MB}$) — pravděpodobnost 3D překážky,
     - `log_odds_trav` (`float32`, $6.15\text{ MB}$) — pravděpodobnost sjíznosti vs. terénní vady,
     - `cell_state` (`uint8`, $1.54\text{ MB}$) — výsledná diskrétní třída (`0=UNKNOWN`, `1=FREE`, `2=ROUGH`, `3=TERRAIN_HAZARD`, `4=OBSTACLE_3D`, `5=OUTSIDE_LIMIT`),
     - `roughness_cost` (`uint8`, $1.54\text{ MB}$) — odhad obtížnosti terénu `0..99`.
   - **Celková spotřeba paměti je pouze $\sim 15.5\text{ MB}$!** Lokální aktualizace `80×80` výřezu na každém kroku trvá v NumPy pod $2\text{ ms}$.
2. **Plánovací C-space mřížka (`cell_size = 0.20 m`):**
   - Downsampling $2\times2$ dává matici **$620 \times 620$ buněk** ($\sim 384\,400$ buněk).
   - Euklidovská vzdálenostní transformace `scipy.ndimage.distance_transform_edt` (nad aktivním obdélníkem změn nebo celou $620\times 620$ mapou) vygeneruje přesnou C-space nafouknutou mapu (`hard_radius = 0.40 m`, `soft_repulse = 0.95 m`) za **$< 12\text{ ms}$**. Wavefront Dijkstra pro všechny dosažené buňky trvá v Cython/Numba nebo prioritní frontě pod $20\text{ ms}$.

### 4.3 Datové rozhraní vůči `robot_lidar_tcp`
Jak bylo zjištěno v sekci 2.2, binárka `robot_lidar_tcp` dnes očekává pouze `ipc:///tmp/robot-fusion` a publikuje předinflovaný `cost_grid`. Nejčistší řešení je popsáno v `implementace_v1.md`:
- Doplnit v C++ odběr sekundární pózy `ipc:///tmp/robot-explore-pose` (při výpadku `fusion` $> 500\text{ ms}$), s přímým posuvem v metrech $(x_{\text{m}}, y_{\text{m}})$.
- Do JSONu `TRAVERSABILITY` doplnit neinflované pole `raw_grid_b64` (`uint8[6400]`: `0..50` sjízdné, `250` neznámé, `251` terénní vada/schod/svah/díra, `252` vysoká 3D překážka) a $1^\circ$ strukturální sken pro CSM.
- V `pilot_explore` zároveň udržet adaptér pro případný běh se starší verzí `grid_b64` (morfologická eroze `cost == 100` poloměrem `35 cm`), aby bylo možné vyvíjet a testovat okamžitě.

---

## 5. Strategie průzkumu a pohyb s předním $180^\circ$ LiDARem

### 5.1 Omezení dané slepou zadní polokoulí
Protože Unitree L2 nevidí dozadu (`90°..270°`), nesmí robot couvat do neprozkoumané nebo potenciálně navštívené oblasti, kde mohla vzniknout dynamická překážka:
- **Úvodní $360^\circ$ panoramatický sken (`INIT_SCAN`):** Ihned po spuštění a naběhnutí dat se robot na místě otočí o $360^\circ$ ($\omega \approx 35^\circ/\text{s}$, doba $\sim 10.5\text{ s}$). Tím okamžitě vytvoří bezpečný kruh potvrzené mapy o poloměru $\sim 5\text{ m}$ kolem startu, ukotví první klíčový snímek pro budoucí loop-closure a vidí všechny počáteční směry průzkumu.
- **Dopředná jízda s prediktivním natáčením:** Při jízdě k cíli robot vždy míří čumákem vpřed. Na začátku nového úseku, kdy cílový směr leží za zády ($|\Delta \psi| > 55^\circ$), robot **nejprve zastaví a otočí se na místě kolem CoR** směrem do již potvrzené oblasti.

### 5.2 Pozorovací body (Viewpoints) místo najíždění na okraj
Robot **nesmí** najíždět koly až na samotnou hranici frontieru, protože:
1. Na okraji může být sráz nebo obrubník,
2. Kruhový limit $R_{\text{limit}} = 50\text{ m}$ nesmí robot svým tělem překročit,
3. LiDAR pod čumákem ($< 0.8\text{ m}$) má mrtvý úhel; optimální měření země je ve vzdálenosti **$1.5\text{–}4.5\text{ m}$ před robotem**.

Proto pro každý detekovaný shluk frontierů $F_k$ generuje plánovač **pozorovací bod (Viewpoint)** $V_k = (x_v, y_v, \psi_v)$:
- Pozice $(x_v, y_v)$ leží uvnitř bezpečného C-space ($\sqrt{x_v^2 + y_v^2} \le R_{\text{limit}} - 0.5\text{ m}$, vzdálenost od překážek $\ge 0.45\text{ m}$) ve vzdálenosti $d_{\text{view}} \in [1.6, 3.0]\text{ m}$ od těžiště frontieru, s ověřenou přímou viditelností bez 3D překážky na spojnici.
- Natočení $\psi_v$ směřuje přímo k frontieru (přesněji po směru největšího počtu neviděných buněk).
- Tím robot dokáže spolehlivě prozkoumat úzké průchody (např. pootevřenou branku šířky $50\text{ cm}$), slepé rohy i **celý obvod kružnice $R_{\text{limit}} = 50\text{ m}$**, aniž by vyjel mimo povolenou oblast!

### 5.3 Plánovací strategie (Next-Best-View + Sledování hranice)
Na 2Hz plánovací smyčce se z jednoho průchodu Wavefront Dijkstry ze současné polohy robota vyhodnotí všechny dostupné pozorovací body $\{V_k\}$ pomocí kombinované cenové funkce (minimalizujeme $J$):

$$J(V_k) = w_d \cdot d_{\text{path}}(V_k) + w_\theta \cdot |\Delta \psi_{\text{start}}(V_k)| - w_g \cdot \text{gain}(F_k) - w_b \cdot B_{\text{boundary}}(F_k) - w_m \cdot B_{\text{micro}}(F_k) - w_h \cdot B_{\text{hyst}}(V_k)$$

Kde jednotlivé členy řeší známé problémy autonomního průzkumu:
- **$w_d \cdot d_{\text{path}}$:** Skutečná geodetická délka cesty v C-space (zabraňuje výběru cíle přes zeď).
- **$w_\theta \cdot |\Delta \psi_{\text{start}}|$:** Penalizace za otočení na místě; podporuje plynulé pokračování vpřed.
- **$-w_g \cdot \text{gain}(F_k)$:** Očekávaný počet nových odhalených buněk (preferuje hlavní neprozkoumané oblasti).
- **$-w_b \cdot B_{\text{boundary}}$ (Sledování hranice):** Bonus, pokud frontier sousedí s již známou překážkou nebo kružnicí $R_{\text{limit}}$. Robot tak systematicky „vyčesává“ prostředí podél zdí a hranice $50\text{ m}$ podobně jako lidský průzkumník, čímž minimalizuje vracení se.
- **$-w_m \cdot B_{\text{micro}}$ (Dočištění kapes):** Pokud je malý lokální frontier ($4\text{–}25$ buněk) blíže než $6\text{ m}$, dostává přednost, aby robot nezanechával malé díry v zádech.
- **$-w_h \cdot B_{\text{hyst}}$ (Hystereze):** Aktuálně sledovaný cíl má bonus proti neustálému přepínání („ping-pong efekt“).

### 5.4 Uzavření mapy, zakryté kapsy a návrat domů
- **Ošetření zakrytí (Occlusion / Blacklist):** Pokud robot dojede na pozorovací bod $V_k$, natočí se směrem $\psi_v$ a stráví na místě $1.5\text{ s}$, ale frontier přesto nelze odkrýt (např. za nízkým valem je stín paprsku nebo je kapsa mezi dvěma kmeny $< 75\text{ cm}$), označí se tento úsek jako `OCCLUDED_BOUNDARY` / `CHOKE_POINT` a zařadí na dočasný blacklist, aby se robot nezacyklil.
- **Dokončení a návrat (`RETURNING_HOME`):** Jakmile nezůstane žádný dosažitelný frontier, robot naplánuje A* cestu po potvrzeném C-space zpět do $(0, 0)$, dorazí s tolerancí $\le 0.5\text{ m}$, provede finální porovnání s úvodním Keyframe #0 (uzávěr smyčky celé mise), zapíše finální mapu a polygon hranice na disk a přejde do stavu `FINISHED`.

---

## 6. Orchestrace s `Mission Explore` a matice rizik

### 6.1 Rozdělení odpovědností v rámci platformy
Služby běžící při misi **Explore**:
- **Nepoužívané (nespouštějí se):** `GNSS-GPS` (`9004`), `GNSS-DUAL` (`9006`), `RTK` (`9015`), `FUSION` (`9009`), `MAPS` (`9040`), `QRSCANER` (`9021`).
- **Spouštěné orchestrátorem `MISSION-EXPLORE` (`9034`):**
  1. **Krok 0–1:** Kontrola dostupnosti potřebných mikroslužeb (`LOGGER`, `TERMINAL`, `DRIVE`, `GNSS-IMU`, `LIDAR`, `LIDAR-COLLISIONS`, `LIDAR-TRAVERSABILITY`, `OOW-BRIDGE`, `PILOT-EXPLORE`, volitelně `CAMERA-STEREO`), start `LOGGER`, `DRIVE`, `GNSS-IMU` (2s kalibrace v klidu).
  2. **Dialog operátora (`TERMINAL` `9022`):** Výběr poloměru průzkumu (tlačítka např. **`15 m`**, **`30 m`**, **`50 m (výchozí)`**) a potvrzení startu.
  3. **Start průzkumu:** `LIDAR START`, `LIDAR-COLLISIONS START`, `LIDAR-TRAVERSABILITY START`, `CAMERA-STEREO START` (neblokující pro záznam), `DRIVE ON`, `PILOT-EXPLORE START {"radius_m": ...}`.
  4. **Monitoring & Zastavení:** Zobrazování prozkoumané plochy ($\text{m}^2$), podílu pokrytí, počtu zbývajících frontierů, vzdálenosti od startu a stavu lokalizace; tlačítka *Pozastavit*, *Návrat na start (`RETURN_HOME`)* a *Stop*.

### 6.2 Analýza rizik a mitigace

| Riziko | Dopad | Mitigace v návrhu `pilot_explore` |
| :--- | :--- | :--- |
| **Prokluz kol na mokré trávě / štěrku** | Zkreslená délka ujeté dráhy, posunutí překážek v mapě | Hybridní lokalizace s 2D CSM nad vertikálními strukturami + omezení úhlové rychlosti otáčení ($\le 35^\circ/\text{s}$) a akcelerace. |
| **Dynamická překážka (chodec / pes) zanechá „ducha“** | Falešná zeď v mapě zablokuje návrat nebo vygeneruje falešnou hranici | Log-odds bayesovská aktualizace + `LIDAR-COLLISIONS` sledování dynamiky; opakované přečtení volného prostoru snižuje `log_odds_3d` pod práh překážky. |
| **Vysoká tráva vs. pevná překážka** | Předčasné ukončení průzkumu na okraji posekané/neposekané louky | Oddělení prahu `LIDAR-COLLISIONS` ($Z \ge 30\text{ cm}$ nebo konfigurovatelné) a směrodatná odchylka drsnosti v `LIDAR-TRAVERSABILITY` (`max_roughness_cm = 7 cm`). |
| **Slepá ulička užší než poloměr otáčení/šířka** | Uvíznutí při pokusu otočit se na místě | Plánovač vpouští robota jen do C-space s rezervou ($R_{\text{hard}} = 38\text{ cm}$ + bezpečnostní pásmo); při náhlém zúžení nouzový krok `ESCAPE` (couvnutí $\le 0.4\text{ m}$ jen do potvrzených `FREE` buněk). |
| **Otevřená plocha bez 3D struktur (drift gyra)** | Postupná rotace celé mapy na dlouhé trati | 2s klidová kalibrace před startem + ZUPT zamykání při stání + Degeneracy Guard (žádné falešné skoky CSM) + konzervativní maximální rychlost (`1.0 m/s`). |
| **Pád ze schodu / vjezd do vody** | Poškození robota | Pravidlo přímého potvrzení terénu (robot nikdy nejede na `UNKNOWN` bez předchozího `seen == True`), detekce vnitřních děr (`seen_neighbors >= 5`), tvrdý nárazník `70 cm` + $\frac{2}{5}\text{TTC}$. |
