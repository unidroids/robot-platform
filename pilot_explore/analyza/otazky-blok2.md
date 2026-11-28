# Architektonické prohloubení a otevřené otázky — Blok 2 (`otazky-blok2.md`)

Tento dokument navazuje na [otazky-blok1.md](file:///e:/robotour/robot-platform/pilot_explore/otazky-blok1.md), fixuje potvrzené fyzikální parametry a architektonická rozhodnutí z odpovědí `Q1–Q10` a rozebírá z prvních principů klíčové inženýrské otázky před zahájením implementace:
- geometrii „kříže“ skloněného vrchlíku LiDARu a nový sjednocený koncept C++ služby `lidar`,
- informační limity a dosažitelnost driftu $\le 20\text{ cm}$ na $50\text{ m}$ včetně problému identických místností při Close-Loop,
- ukládání/načítání prostorových 3D bloků na SSD disk vs. globální **3D graf sjízdné plochy** s otvory a propojení s [MAPS](file:///e:/robotour/robot-platform/maps/map_graph.py) pro Maraton,
- mezivrstvu lokální metrické soustavy vůči `ENU` / `WGS84` při pozdním naskočení GNSS a mez platnosti jedné tečné roviny ENU.

---

## 1. Souhrn potvrzených parametrů a rozhodnutí z Bloku 1 (`Q1–Q10`)

| Položka / Otázka | Potvrzená specifikace | Dopad do nového návrhu |
| :--- | :--- | :--- |
| **Q1: Kola & Limity terénu** | Přední volné kolo (caster): **$\varnothing\ 20\text{ cm}$**.<br>Poháněná kola hoverboardu: **$10''$ ($\approx 25.4\text{ cm}$)**, rozchod $530\text{ mm}$.<br>Kritický schod `step_hazard = 4.0 cm`, max. sklon `max_slope_deg = 18°` ($\tan 18^\circ \approx 0.325$). | Zásadní zpřesnění proti původnímu odhadu $3\text{ cm}$ — větší $20\text{cm}$ přední kolo spolehlivě přejede menší spáry a vyžaduje tvrdou stopku až od skoku $|\Delta z| > 4.0\text{ cm}$. |
| **Q2: Výška & Rezerva** | Výška robota **$120\text{ cm}$** + bezpečnostní rezerva **$20\text{ cm}$**. | Požadovaná **světlá podjezdná výška $H_{\text{clear}} = 140\text{ cm}$ ($1.40\text{ m}$)** nad lokální hladinou terénu (stoly, závory, větve, podhledy). |
| **Q3: Sklon vrchlíku LiDARu** | Vrchlík Unitree L2 zůstává sklopen pod horizont ($\beta \approx 44.5^\circ$ dle [calibration.dat](file:///e:/robotour/robot-platform/server/calibration.dat), ohnisko $\sim 1.4\text{–}1.5\text{ m}$ před CoR). | Speciální natočení vytváří **kříž a hvězdici řezů** přímo v kritické zóně před kolem; kolmé rameno lze využít pro detekci krajnic cesty (viz kapitola 2). |
| **Q4: Sjednocení sjízdnosti** | Plné sjednocení sjízdnosti a kolizí **bez nutnosti držet zpětnou kompatibilitu** (Maraton se na nový stack přepne později). | Opustíme oddělenou dvojici `LIDAR-COLLISIONS` + `LIDAR-TRAVERSABILITY` i pevný práh $Z \ge 30\text{ cm}$; vše poběží nad surovými $2.34\text{ms}$ řezy. |
| **Q5: Řídicí frekvence** | Lokální plánovač (Tentacles / Chapadla nad sjízdnou plochou) na frekvenci **$10\text{ Hz}$**. | Pevná $100\text{ms}$ smyčka s čerstvou lokální mapou a prediktivním natáčením / omezením rychlosti. |
| **Q6: Služba `LIDAR-ODO`** | Paralelní LiDAR odometrie jako součást nového konceptu služby `lidar` (ne izolovaně v `pilot_explore`). | Společná platformní vrstva pro `FUSION` využitelná v `Explore`, `Maraton` i `Robotour`. |
| **Q7: Interní IMU v LiDARu** | Pro okamžitou korekci bodů jednotlivých řezů použít **interní IMU z Unitree L2** (`LidarImuData`). | Nulová IPC latence mezi `LidarPointDataPacket` a orientací šasi při vyrovnání do *Horizon-Frame*; ZED-F9R ([f9r_imu.md](file:///e:/robotour/robot-platform/challenges/Robotour_2026/f9r_imu.md)) zůstává pro stabilní kurz v `FUSION`. |
| **Q8: Reprezentace & Close-Loop** | Opustit poučky a ověřit principy close-loopu, dosažitelnost chyby $\le 20\text{ cm} / 50\text{ m}$, ukládání $2\times 2\times 2\text{ m}$ / $3\times 3\times 3\text{ m}$ bloků na disk a **3D graf sjízdné plochy s otvory** (uzly po $20\text{–}50\text{ cm}$). | Detailně rozebráno v kapitolách 3 a 4 níže. |
| **Q9: Mezivrstva ENU** | Řešení kolize bez-GNSS startu a pozdějšího náběhu GPS přes lokální metrickou soustavu a ukotvení `ENU`. | Rozebráno s geodetickými výpočty pro $1\text{ km}$ a $5\text{ km}$ v kapitole 5. |
| **Q10: Cílový stack** | Nejprve vybudovat spolehlivý LiDAR navigační stack + definici sjízdné plochy (znovupoužitelnou pro Maraton), hledání kužele jako následný krok. | Jasná priorita: 1) `LIDAR (Surface + Odo)`, 2) `FUSION (LOCAL_WORLD + GeoAnchor)`, 3) 3D plocha & `Explore`. |

---

## 2. Geometrie „kříže“ skloněného vrchlíku a nový koncept služby `lidar`

### 2.1 Fyzika „kříže“ a detekce hran cesty ($Y_L, Y_R$)
Při sklonu osy vrchlíku $\beta \approx 44.5^\circ$ pod horizont ([server/calibration.dat](file:///e:/robotour/robot-platform/server/calibration.dat): $h \approx 0.958\text{ m}$, ohnisko na rovině země $P_{\text{apex}} \approx (1.4\text{ m}, 0)$) vykreslují jednotlivé řezy na zemi svazek přímek procházejících tímto ohniskem. Dvakrát za každou otočku základny ($17.6\text{ Hz}$, tedy každých **$56.8\text{ ms}$**) nastávají dva význačné řezy tvořící **kříž**:

1. **Podélné rameno kříže ($\phi \approx 90^\circ / 270^\circ$):**
   - Přímka ležící přímo v ose jízdy ($Y \approx 0$) od prostoru těsně u $20\text{cm}$ předního kolečka přes $1.4\text{ m}$ až k horizontu.
   - Za **$1.17\text{ ms}$** změří podélný sklon cesty $s_i$ (rozliší $15^\circ$ rampu od $4\text{cm}$ schodu) a čelní díry ze skoku v $r_i$.
2. **Příčné rameno kříže ($\phi \approx 0^\circ / 180^\circ$):**
   - Přímka ležící **kolmo na osu robota** ve vzdálenosti $X \approx 1.4\text{ m}$ před CoR, zachycená celá během jediných **$2.34\text{ ms}$** (nulové pohybové rozmazání!).
   - Při průchodu směrem do stran ($Y$ od $-8\text{ m}$ do $+8\text{ m}$) protíná **obě krajnice cesty současně**, takže přímo v tomto jednom 300bodovém poli lze hledat levou a pravou hranu cesty $(Y_L, Y_R)$ podle tří signatur:
     - **1. derivace (skok výšky $\Delta z > 4.0\text{ cm}$ nebo $|s_i| > \tan 18^\circ$):** obrubník, zídka, příkop nebo strmý břeh.
     - **2. derivace (skok drsnosti $R_i$):** přechod hladkého asfaltu/mlatu ($R_i \to 0$) do vysoké trávy nebo hrubého štěrku ($R_i \gg 0$), i když výška země neskočí o $4\text{ cm}$.
     - **Skok odrazivosti `intensities` ($905\text{ nm}$):** chlorofyl trávy v blízké infračervené oblasti vykazuje výrazně odlišnou odrazivost než asfalt či hlína.

> [!IMPORTANT]
> **Dvě fyzikální korekce nutné pro využití příčného ramene kříže:**
> 1. **Šikmá poloha na cestě:** Pokud je robot natočen k ose cesty pod úhlem $\alpha$, příčné rameno měří zdánlivou šířku $W_{\text{meas}} = W / \cos\alpha$ (do $|\alpha| \le 20^\circ$ jen $+6\,\%$, ale při zatáčce o $45^\circ$ už $+41\,\%$). Proto příčné rameno poskytuje **okamžité body krajnic $(X_k, Y_k)$** v lokálních souřadnicích (s latencí $2.34\text{ ms}$), ale vlastní extrakce koryta a šířky cesty se vyhodnocuje nad **lokální skládanou mapou (Scrolling Grid)** naplněnou všemi řezy hvězdice!
> 2. **Projekce sklonu na břehu:** Protože rovina příčného řezu míří šikmo dolů pod úhlem $44.5^\circ$, vyvýšení obrubníku nebo břehu o $\Delta Z = 10\text{ cm}$ posune dopad paprsku nejen do boku ($Y$), ale i blíž k robotu v ose $X$ ($\Delta X \approx -\Delta Z / \tan 44.5^\circ \approx -10\text{ cm}$). Derivace $s_i = \Delta z_i / \sqrt{\Delta x_i^2 + \Delta y_i^2}$ se tedy musí počítat v **3D souřadnicích řezu po rotaci přes interní IMU**, nikoli jen z 1D indexu bodu!

### 2.2 Nový koncept C++ služby `lidar` (sjednocení stacku)
Namísto tří historických výstupů (`DISTANCE`, `LIDAR-COLLISIONS`, `LIDAR-TRAVERSABILITY`) navrhujeme v `robot_lidar_tcp` čistou třívrstvou architekturu nad surovými UDP pakety `LidarPointDataPacket` a `LidarImuDataPacket` ([unitree_lidar_protocol.h](file:///e:/robotour/robot-platform/unitree_lidar_sdk/include/unitree_lidar_protocol.h)):

```mermaid
flowchart TB
    UDP["Unitree L2 UDP Stream<br/>LidarPointDataPacket (300 pts / 2.34 ms)<br/>LidarImuDataPacket (200+ Hz)"] --> CORE["LIDAR-CORE (port 9002)<br/>1. Deskewing & Horizon-Frame (IMU L2)<br/>2. Maska držáku & šasi robota<br/>3. Rozdělení bodů do 1 řezu"]

    CORE -->|"Půl-řez < 1.2 ms<br/>(Horizon-Frame + intensity)"| SURF["LIDAR-SURFACE (port 9223)<br/>• 1. derivace: step_hazard > 4 cm, slope > 18°<br/>• 2. derivace: drsnost R_i<br/>• Skoky v r + intensity: negativní díry<br/>• Světlá výška H_clear = 1.40 m<br/>• Lokální 10Hz mapa + hrany cesty (Y_L, Y_R)"]

    CORE -->|"Horní & boční struktury<br/>+ body terénu"| ODO["LIDAR-ODO (port 9224)<br/>• Paralelní odometrie (Δx, Δy, Δz, Δψ)<br/>• Matice kovariance & indikátor degenerace<br/>• Příprava řídkých 3D bloků (3×3×3 m)"]

    SURF -->|"ZMQ ipc:///tmp/robot-lidar-surface (10 Hz)"| PILOTS["PILOT-EXPLORE / PILOT-MARATON"]
    ODO -->|"ZMQ ipc:///tmp/robot-lidar-odo (17.6 Hz / 20 Hz)"| FUSION["FUSION (9009)<br/>LOCAL_WORLD / ENU"]
```

- **Proč je toto rozdělení pro oba piloty zásadní:**
  - `LIDAR-SURFACE` dává `pilot_maraton` i `pilot_explore` jedinou pravdu o tom, kde je povrch sjízdný, kde je $\ge 4\text{ cm}$ hrana/výmol/překážka (včetně sklonu rampy až $18^\circ$ a podjezdné výšky $1.40\text{ m}$), a jaké jsou hrany cesty $(Y_L, Y_R)$. Tím zcela zmizí rozpor mezi `COLLISIONS` a `TRAVERSABILITY`.
  - `LIDAR-ODO` běží paralelně v C++ přímo nad surovými skeny (bez jakékoli režie JSON/Base64 přes Python) a do `FUSION` posílá čisté metrické přírůstky s kovariancí.

---

## 3. Fyzika lokalizace, drift $\le 20\text{ cm} / 50\text{ m}$ a Close-Loop (`Q8` — část 1)

### 3.1 Rozpočet chyby: Dokážeme dosáhnout $\le 20\text{ cm}$ po $50\text{ m}$ jízdy?
Podívejme se na konkrétní čísla pro tři zmíněná testovací prostředí (**dům / dvůr / tunel**) bez GNSS:

1. **Co dá samotná kolová odometrie + ZED-F9R IMU:**
   - Z měření v [f9r_imu.md](file:///e:/robotour/robot-platform/challenges/Robotour_2026/f9r_imu.md) víme, že F9R má na $50\text{ m}$ medián chyby kurzu **$1.76^\circ$** (95% percentil $5.38^\circ$). S poloměrem dráhy $50\text{ m}$ to bez vnější korekce znamená typickou příčnou chybu:
     $$e_{\perp,\text{IMU}} \approx 50\text{ m} \cdot \sin(1.76^\circ) \approx 1.54\text{ m} \quad (\text{v praxi po zatáčkách } 0.8\text{–}2.0\text{ m})$$
   - K tomu přistupuje chyba měřítka kol hoverboardu na tvrdém podkladu ($\sim 0.3\text{–}0.8\,\%$, tedy $15\text{–}40\text{ cm}$ na $50\text{ m}$) a na trávě/štěrku prokluz až $2\text{–}5\,\%$. **Samotná odometrie + IMU tedy cíl $\le 20\text{ cm}$ na $50\text{ m}$ nesplní.**

2. **Co udělá paralelní `LIDAR-ODO` metodou Scan-to-Anchor-Submap:**
   - Pokud bychom registrovali jen snímek proti předchozímu snímku (*frame-to-frame* na $17.6\text{ Hz}$), nastřádá se za $50\text{ m}$ ($50\text{ s}$) $880$ malých zaokrouhlovacích chyb ($\sqrt{880}\times \sigma$).
   - Místo toho registrujeme každý snímek **vůči pevné lokální referenční submapě (bloku $15\text{–}25\text{ m}$)** a novou referenci zakládáme jen každé $\Delta s = 4\text{ m}$ (tj. pouze **$M \approx 12$ předání na $50\text{ m}$**)!
   - V domě a na dvoře (bohaté svislé roviny zdí a sloupů na rameni $L \approx 6\text{–}15\text{ m}$, náhodná chyba dálkoměru Unitree L2 $\sigma_r \approx 1.5\text{–}2.0\text{ cm}$ po zintegrování stovek bodů $\implies \sigma_{xy} \approx 0.8\text{–}1.5\text{ cm}$ na blok, $\sigma_\psi \approx 0.1^\circ$):
     $$e_{\text{50m}} \approx \sqrt{M} \cdot \sigma_{xy} + L_{\text{path}} \cdot \frac{\sqrt{M} \cdot \sigma_\psi}{\sqrt{3}} \approx \sqrt{12}\cdot 1.5\text{ cm} + 50\text{ m}\cdot 0.0035 \approx \mathbf{5\text{–}18\text{ cm}}$$
   - **Kritický případ — hladký rovný tunel / dlouhá chodba:**
     - Příčná poloha $y$, výška $z$ i azimut $\psi$ jsou stěnami a stropem uzamčeny s přesností **$< 2\text{ cm}$ a $< 0.2^\circ$**.
     - Podélná osa $x$ má v dokonale hladkém tunelu bez výklenků či dveřních zárubní nulový optický gradient (degenerace v ose $X$). V tom okamžiku ji přesně nese kalibrovaná odometrie $10''$ kol na betonu ($0.3\,\%$ z $50\text{ m} = 15\text{ cm}$).
   - **Závěr:** V domě, na dvoře i v reálném tunelu je chyba **$\le 20\text{ cm}$ na $50\text{ m}$ fyzikálně a matematicky dosažitelná** za podmínky kombinace *Scan-to-Submap* `LIDAR-ODO` + kalibrovaná odometrie kol + ZED-F9R IMU!

### 3.2 Co LiDAR potřebuje pro Close-Loop a jak řešit identické místnosti?
Otázka *"co LiDAR potřebuje, aby věděl, že je na stejném místě — a jak rozliší dvě identické místnosti?"* míří přímo k podstatě **Perceptual Aliasingu**.

1. **Co stačí geometricky na jednom místě (pozorovatelnost 4-DoF $(x, y, z, \psi)$):**
   - Náklony `Roll` a `Pitch` drží gravitace IMU (chyba $< 0.5^\circ$).
   - Rovina podlahy jednoznačně zamyká svislou polohu $z$.
   - Pro jednoznačné uzamčení $(x, y, \psi)$ musí mít sken v horizontální rovině **alespoň dvě nerovnoběžné svislé roviny** (roh místnosti, křižovatka chodeb, dveřní výklenek + stěna, případně $\ge 3$ nekolineární sloupy/stromy).
   - Matematicky to poznáme z vlastní hodnoty $\lambda_{\min}$ informační (Hessovy) matice $H = \sum J_i^T J_i$: v kulaté prázdné místnosti je rotace $\psi$ nepozorovatelná, v nekonečné rovné chodbě je nepozorovatelný posuv $x$. Na takovém místě **Close-Loop nikdy nespouštíme**.

2. **Proč samotný LiDAR NEROZLIŠÍ dvě identické místnosti — a jak to vyřešit:**
   - Dvě kanceláře $4 \times 5\text{ m}$ nebo dvě sekce betonového tunelu mají z pohledu LiDARu identickou geometrii — z jediného skenu **nelze** bez kontextu rozhodnout, ve které místnosti robot je.
   - Spolehlivé řešení stojí na třech společných bariérách (bez jediné z nich dojde k falešnému uzávěru smyčky):
     1. **Metrická brána nejistoty ($3\Sigma$ Odometry Gate):** Protože lokální `LIDAR-ODO + IMU` má drift jen $\sim 0.4\,\%$ dráhy (po $200\text{ m}$ pouze $\sim 0.8\text{ m}$!), nehledáme shodu „kdekoliv v celém domě“, ale **výhradně v kouli/elipsoidu $3\Sigma$ kolem aktuálně odhadované polohy $(x, y, z)$** (např. okno $\pm 2.5\text{ m}$ v $XY$ a $\pm 0.8\text{ m}$ v $Z$). Místnost o $10\text{ m}$ vedle ani jiné patro nad mostem do vyhledávání vůbec nevstoupí!
     2. **Test jednoznačnosti minima (Ratio / Multi-Peak Test):** Pokud uvnitř $3\Sigma$ okna existují dvě téměř stejně dobré shody (např. dvě identické kóje těsně vedle sebe po $2\text{ m}$, poměr skóre nejlepší a druhé nejlepší shody $< 1.5$), uzel se označí jako nejednoznačný a smyčka se neuzavře.
     3. **Sekvenční potvrzení (Temporal / Spatial Consistency):** Hranová vazba smyčky se akceptuje až tehdy, když robot projede $2\text{–}3$ po sobě jdoucí bloky (cca $4\text{–}6\text{ m}$), jejichž relativní transformace souhlasí s odometrií i vůči staré mapě.

---

## 4. Ukládání 3D bloků na disk ($2^3$ vs. $3^3\text{ m}$) a 3D Graf sjízdné plochy (`Q8` & `Q10`)

### 4.1 Výpočet objemu dat a práce s 3D bloky na SSD
Uživatel navrhuje ukládat lokální korigovaný 3D sken v prostorové mřížce **$2\times 2\times 2\text{ m}$ nebo $3\times 3\times 3\text{ m}$** na disk a dynamicky bloky načítat/ukládat podle polohy robota.

**Klíčová úspora:** 3D prostor kolem robota není vyplněný pevný blok, ale **2D povrchy (země, stěny, strop, pilíře) vnořené do 3D**. V krychli je tedy obsazeno pouze **$5\text{–}10\,\%$** voxelů (řídká reprezentace). Při rozlišení voxelu $10\text{ cm}$ a kompaktním uložení `12 B` na obsazený voxel/surfel (`uint16` lokální index $(i,j,k)$, `3×int8` sub-voxel přesná poloha $\pm 0.4\text{ mm}$, `uint8` drsnost/step, `uint8` odrazivost, `uint8` váha pozorování, `3×int8` normála):

| Parametr | Blok **$2\times 2\times 2\text{ m}$** | Blok **$3\times 3\times 3\text{ m}$** *(Doporučeno)* |
| :--- | :---: | :---: |
| Počet voxelů $10\text{ cm}$ v krychli | $20^3 = 8\,000$ | $30^3 = 27\,000$ |
| Typicky obsazené povrchové voxely | $\sim 450\text{–}650$ | $\sim 1\,000\text{–}1\,500$ |
| **Velikost 1 bloku (řídce na disku)** | **$\sim 6\text{–}8\text{ KB}$** | **$\sim 12\text{–}18\text{ KB}$** *(po zstd/lz4 $\sim 8\text{ KB}$)* |
| Počet bloků pro **Explore $R = 50\text{ m}$** (vč. mostu) | $\sim 3\,000$ bloků | $\sim 1\,400$ bloků |
| **Celkem na SSD (Explore $50\text{ m}$)** | $\sim 22\text{ MB}$ | **$\sim 21\text{ MB}$** |
| **Celkem na SSD (Maraton $5\text{ km} \times 20\text{ m}$)** | $\sim 350\text{ MB}$ | **$\sim 180\text{ MB}$** |
| Aktivní pracovní okno v RAM ($\pm 21\text{ m}$ kolem robota) | $\sim 900$ bloků ($\sim 6.5\text{ MB}$) | $\sim 400$ bloků (**$\sim 6.5\text{ MB}$**, méně režie I/O) |

**Zásadní poznámka ke správě bloků při Close-Loop (`Anchor-Relative Chunks`):**
- Pokud bychom skeny ukládali do pevných světových souřadnic krychlí $(I_x, I_y, I_z)$ a po $150\text{ m}$ došlo ke korekci smyčky o $30\text{ cm}$, všechny dříve zapsané krychle na disku by měly posunutá data a musely by se zdlouhavě revoxelizovat.
- **Elegantní řešení:** Každý $3\times 3\times 3\text{ m}$ prostorový blok (submapa) se ukládá na SSD **v lokálních souřadnicích své kotevní pózy (uzlu grafu $A_k = (x_k, y_k, z_k, \psi_k)$)** zakládané každé $\sim 2.5\text{–}3.0\text{ m}$. Soubory na disku jsou pak **neměnné (write-once / append-only)**, robot v RAM drží jen index kotev a aktivních $\pm 21\text{ m}$ bloků (načtení ze SSD $< 0.1\text{ ms}$) a po uzávěru smyčky či příjmu GPS pouze přesune souřadnice kotev $A_k$ v paměti!

### 4.2 Reprezentace sjízdné plochy 3D grafem (uzly po $20\text{–}50\text{ cm}$ s otvory) a její informační problém
Uživatel navrhuje nahradit globální 2D/2.5D grid **3D grafem sjízdné plochy** s rozestupem uzlů $20\text{–}50\text{ cm}$, který přirozeně tvoří souvislou plochu s otvory (místa překážek) — tedy v podstatě *topologickou vektorizaci plochy* použitelnou i v `MAPS` pro Maraton.

**1. Kde leží „informační problém“ hrubého 3D grafu a jak ho vyřešit:**
- **Nyquistův limit vzorkování:** Pokud uložíte jen výšky uzlů $z_i$ po $40\text{ cm}$, ztratíte schopnost odlišit sjízdnou rampu od $4\text{cm}$ obrubníku! Dva sousední uzly s rozdílem výšky $\Delta z = 7\text{ cm}$ na vzdálenosti $40\text{ cm}$ mohou znamenat jak **plynulou $10^\circ$ rampu** (sjízdné), tak **kolmý $7\text{cm}$ schod** uprostřed intervalu (smrt pro $20\text{cm}$ přední kolečko)! Stejně tak úzký sloupek nebo výmol široký $20\text{ cm}$ může propadnout mezi uzly mřížky $40\text{ cm}$.
- **Řešení:** Jemná geometrie **se nesmí vyhodnocovat až na hrubých uzlech grafu!**
  1. Všech $4\text{cm}$ schodů, výmolů, drsnosti $R_i$ a tenkých sloupků se vyhodnotí **na plném rozlišení $2.34\text{ms}$ řezů a v lokálním $5\text{–}10\text{cm}$ bufferu** v C++ (`LIDAR-SURFACE`).
  2. Každý uzel $v_i$ globálního 3D grafu ($30\text{ cm}$ rozteč, tj. polovina šířky šasi) už tedy neukládá jen číslo $z_i$, ale **agregovaný certifikát okrsku** `SurfaceNode`:
     $$(x_i, y_i, z_i,\ \mathbf{n}_i,\ \text{max\_step\_cm},\ \text{roughness},\ \text{min\_ceiling\_cm},\ \text{obs\_mask},\ \text{status})$$
  3. Pokud uvnitř $30\text{cm}$ okrsku uzlu $v_i$ prošla jakákoli hrana $> 4\text{ cm}$, výmol nebo překážka pod $1.40\text{ m}$, uzel $v_i$ se označí jako `BLOCKED` (nebo se smaže hrana $e_{ij}$ k sousedovi) — vznikne tak **přesný otvor v grafu plochy**, který bezpečně reprezentuje i $10\text{cm}$ sloupek!

**2. Propojení 3D grafu plochy s Maratonem a službou `MAPS` ([map_graph.py](file:///e:/robotour/robot-platform/maps/map_graph.py)):**
- V `Explore` tvoří graf $G_{\text{surface}} = (V, E)$ souvislou plochu ($30\text{cm}$ mřížku s otvory) schopnou reprezentovat i **most a podjezd současně** (vrchní a spodní vrstva grafu sdílejí $(x, y)$, ale mají různé $z$ a neexistuje mezi nimi svislá hrana mimo rampu!).
- Pro **Maraton** a službu `MAPS` lze z tohoto prozkoumaného povrchového grafu automaticky extrahovat kostru cest (*Medial Axis / Voronoi Skeleton*): uzly leží ve středu volných průchodů a každá hrana dostane přesně změřenou šířku cesty **`width_m`** pro pravostranný offset `MAPS` (`offset_m`)!

---

## 5. Lokální souřadnice vs. ENU / GNSS a platnost tečné roviny (`Q9`)

### 5.1 Mezivrstva `LOCAL_WORLD` a bezskokové připojení GNSS (`GeoAnchor`)
Pro odstranění kolize mezi lokálními souřadnicemi bez GNSS (uvnitř budovy) a globálními GPS souřadnicemi (venku) zavádíme jasně oddělenou dvouvrstvou transformaci:

```mermaid
flowchart LR
    ROBOT["Poloha robota v terénu"] --> LW["1. Vrstva: LOCAL_WORLD (X, Y, Z, ψ_loc)<br/>• Start v (0,0,0), Z zarovnáno gravitací IMU<br/>• Hladká spojitá mapa & graf plochy (bez skoků!)<br/>• Drženo ODM + F9R IMU + LIDAR-ODO"]
    LW -->|"GeoAnchor (ref_lat, ref_lon, ref_h, ψ_anchor)<br/>Vytvoří se až při prvním kvalitním RTK FIX + HDG"| ENU["2. Vrstva: Lokální ENU (East, North, Up)<br/>• Orientace k reálnému severu (ψ_true = ψ_loc + ψ_anchor)<br/>• Plynulý odhad posunu map -> odom při návratu GNSS"]
    ENU -->|"Elipsoid WGS84 (geo_geometry.py)"| WGS["3. Vrstva: GPS (lat, lon, alt)<br/>• Kompatibilita s MAPS, ROUTE a HMI"]
```

- **Chování bez GNSS (uvnitř budovy / tunelu):** Služba `FUSION` pracuje plně v `LOCAL_WORLD`, `GeoAnchor.valid = False`. Robot bezpečně mapuje a vrací se na `(0, 0, 0)`.
- **Chování při pozdním náběhu GPS (výjezd ven na dvůr):** Soustava `LOCAL_WORLD` i všechny již uložené bloky/graf plochy **zůstávají beze změny (žádný skok souřadnic pod koly!)**. Jakmile venku naskočí `RTK FIX` a spolehlivý kurz (`UNIHEADING` nebo 3-anténní konsenzus), `FUSION` z posledních $3\text{–}5\text{ m}$ jízdy spočítá matici `GeoAnchor` — od toho okamžiku známe i přesnou `lat, lon` aktuální soustavy `LOCAL_WORLD` a můžeme trasu exportovat do `MAPS` nebo navázat na GPS waypointy!

### 5.2 Jak dlouho je jedna tečná rovina ENU akceptovatelná? ($1\text{ km}$ vs. $5\text{ km}$)
V [maps/geo_geometry.py](file:///e:/robotour/robot-platform/maps/geo_geometry.py) používá platforma přesné poloměry zakřivení elipsoidu WGS84 ($R_M, R_N$) v referenčním bodě $(\varphi_0, \lambda_0)$. Pro střední Evropu ($\varphi_0 \approx 50^\circ$, $R_E \approx 6\,381\text{ km}$) vycházejí chyby jedné pevné tečné roviny ENU takto:

| Vzdálenost $D$ od počátku ENU | Chyba vodorovné délky | Stáčení severu (konvergence poledníků $\Delta \gamma \approx \frac{D \tan \varphi_0}{R_E}$) | Vertikální pokles zakřivením Země ($\Delta Z \approx -\frac{D^2}{2 R_E}$) | Verdikt použitelnosti |
| :---: | :---: | :---: | :---: | :--- |
| **$50\text{ m}$** *(Explore)* | $< 0.01\text{ mm}$ | $0.0005^\circ$ | **$-0.2\text{ mm}$** | Dokonale euklidovská soustava bez jakýchkoli korekcí. |
| **$500\text{ m}$** | $< 0.1\text{ mm}$ | $0.005^\circ$ | **$-2.0\text{ cm}$** | Plně přesné i pro 3D výšku bez korekce. |
| **$1\,000\text{ m}$ ($1\text{ km}$)** | $< 0.5\text{ mm}$ | **$0.011^\circ$** | **$-7.85\text{ cm}$** | **Zlatý standard pro jednu pevnou ENU kostku** (horizontálně $< 1\text{ mm}$, výškově do $8\text{ cm}$). |
| **$5\,000\text{ m}$ ($5\text{ km}$ Maraton)** | $\sim 1\text{ cm}$ (v $E/N$ bez meridiánové korekce $\sim 1.5\text{ m}$ při jízdě na východ!) | **$0.054^\circ$** | **$-1.96\text{ m}$** | Horizontální úhel je stále výborný ($0.05^\circ$), ale **výška $U$ ujede zakřivením o téměř $2\text{ m}$** (a na čistý východ při prostém `cos(phi0)` vzniká drobná odchylka měřítka). |

**Praktický závěr:** Jedna pevná ENU soustava je bez jakýchkoli úprav zcela bezpečná do poloměru **$1\text{ km}$**. Pro dlouhé mise $> 1\text{ km}$ (např. $5\text{ km}$ Maraton) buď posouváme referenční kotvu ENU každých $500\text{–}1\,000\text{ m}$ (s přepočtem aktivního okna), nebo pro výšku aplikujeme triviální korekci zakřivení $+\frac{E^2 + N^2}{2 R_E}$.

---

## 6. Otevřené otázky k rozhodnutí — Blok 2 (`B2-Q1` až `B2-Q7`)

1. **B2-Q1 (Rozdělení nové služby `lidar` na `SURFACE` a `ODO`):**
   - Potvrzujete navržené přepracování C++ binárky `robot_lidar_tcp` na vrstvy **`LIDAR-CORE`** (`9002`), sjednocenou sjízdnost/překážky z řezů **`LIDAR-SURFACE`** (`9223`) a paralelní **`LIDAR-ODO`** (`9224`, ZMQ `ipc:///tmp/robot-lidar-odo`), s postupným vyřazením starých profilů `COLLISIONS` a `TRAVERSABILITY`?
   - *Doporučení:* **Ano** — pro první testovací přechod lze ponechat port `9222` jen jako tenký alias/nouzový fallback pro `pilot_maraton`, dokud se neověří `LIDAR-SURFACE`.

2. **B2-Q2 (Ukládání 3D skenů na SSD: Bloky vázané na kotvu vs. pevná světová mřížka):**
   - Souhlasíte s ukládáním řídkých povrchových bloků **$3\times 3\times 3\text{ m}$** (`~12–18 KB`/blok na SSD) vztažených k lokálním kotevním uzlům po $2.5\text{–}3.0\text{ m}$ jízdy (`Anchor-Relative Chunks`), místo pevných světových souřadnic?
   - *Doporučení:* **Ano** — eliminuje se tím nutnost přepisovat soubory na disku při uzávěru smyčky nebo při pozdějším připojení GPS.

3. **B2-Q3 (Rozestup uzlů 3D grafu sjízdné plochy):**
   - Zvolíme pro globální **3D graf sjízdné plochy** standardní rozteč uzlů **$30\text{ cm}$** (polovina šířky šasi $60\text{ cm}$), přičemž každý uzel nese certifikát sjízdnosti vyhodnocený v C++ z jemných $2.34\text{ms}$ řezů a $5\text{–}10\text{cm}$ lokálního pole (čímž obcházíme Nyquistův limit $4\text{cm}$ schodu)?
   - *Doporučení:* **Ano** — rozteč $30\text{ cm}$ drží pro $50\text{m}$ kruh max. $\sim 87\,000$ uzlů plochy (velmi rychlé plánování i export) při zachování $100\%$ citlivosti na $4\text{cm}$ hrany.

4. **B2-Q4 (Využití vyextrahované plochy pro `MAPS` v Maratonu):**
   - Má výstup průzkumu ukládat jak plný **3D graf sjízdné plochy** (plocha s otvory pro volný pohyb a mosty), tak odvozenou **kostru cest (`nodes + edges + width_m`)** kompatibilní se stávající službou [MAPS](file:///e:/robotour/robot-platform/maps/readme.md) (`9040`)?
   - *Doporučení:* **Ano** — získáte tím přímý nástroj, jak si robot sám „nakreslí a zaktualizuje mapu parku“ pro Maraton.

5. **B2-Q5 (Rozšíření `FUSION` o `LOCAL_WORLD` + `GeoAnchor`):**
   - Upravíme službu `FUSION` (`9009`) tak, aby po `START` okamžitě publikovala polohu a orientaci v `LOCAL_WORLD` (`ODM + F9R IMU + LIDAR-ODO`, bez čekání na satelity) a při náběhu `RTK FIX` venku pouze přilepila transformaci `GeoAnchor` do ENU/WGS84 (s platností jedné roviny ENU do $1\text{ km}$)?
   - *Doporučení:* **Ano** — vyřeší to jedním krokem indoor testy i přechod most/tunel $\leftrightarrow$ otevřené prostranství pro celou platformu.

6. **B2-Q6 (Pořadí prvních praktických kroků a testovací prostředí):**
   - Začneme implementaci ve dvou jasných krocích: **Krok A** = `LIDAR-SURFACE` + `LIDAR-ODO` + `FUSION (LOCAL_WORLD)` s ověřením na reálných jízdách v budově/chodbě a na dvoře (změření reálné přesnosti $\le 20\text{ cm} / 50\text{ m}$), a teprve poté **Krok B** = `3D graf plochy + Frontier Explore + Mission Explore`?
   - *Doporučení:* **Ano** — jakmile bude `LIDAR-SURFACE` + `LIDAR-ODO` na datech ověřené, nadstavba průzkumu i přechod Maratonu poběží na spolehlivém základě.

7. **B2-Q7 (Ukládání surových UDP paketů LiDARu pro offline verifikaci):**
   - Máme zkontrolovat/doplnit v `lidar/` jednoduchý režim záznamu a přehrávání surových `LidarPointDataPacket` + `LidarImuDataPacket` (+ `ODM` a `F9R GYRO`), abychom mohli každou jízdu chodbou/přes rampu přehrát v PC za pár sekund a exaktně změřit přesnost derivací v řezu i `LIDAR-ODO`?
   - *Doporučení:* **Ano** — deterministické přehrávání surových řezů zkrátí ladění prahů derivací a sken-matchingu z dnů na hodiny.
