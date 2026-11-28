# Architektonické doplnění a otevřené otázky — Blok 1 (`otazky-blok1.md`)

Tento dokument navazuje na [analyza_problemu.md](file:///e:/robotour/robot-platform/pilot_explore/analyza_problemu.md) a [implementace_v1.md](file:///e:/robotour/robot-platform/pilot_explore/implementace_v1.md) a integruje nově dodané empirické a teoretické podklady:
1. Empirickou analýzu stability a šumu IMU u-blox ZED-F9R ([f9r_imu.md](file:///e:/robotour/robot-platform/challenges/Robotour_2026/f9r_imu.md)).
2. Fyzikálně-geometrickou studii zpracování řezů Unitree L2 ([lidar-analyza.pdf](file:///e:/robotour/robot-platform/pilot_explore/lidar-analyza.pdf)) v konfrontaci s reálnou kalibrací robota ([server/calibration.dat](file:///e:/robotour/robot-platform/server/calibration.dat)).
3. Provozní zkušenosti se službami `LIDAR-COLLISIONS` / `LIDAR-TRAVERSABILITY`, požadavek na **paralelní LiDAR odometrii** (pro indoor testy i GPS-denied úseky typu most/tunel/les) a požadavek na **víceúrovňovou lokalizaci a mapování** (scénář jízdy nad mostem i pod mostem).

> [!NOTE]
> Stávající soubory `analyza_problemu.md` a `implementace_v1.md` zůstávají v původní verzi v1 až do vyjasnění otevřených otázek v kapitole 4. Po jejich rozhodnutí vznikne aktualizovaný návrh **v2**.

---

## 1. Reálná geometrie skloněného Unitree L2 a sjednocení překážek se sjízdností

### 1.1 Konfrontace teorie z `lidar-analyza.pdf` s reálnou montáží (`calibration.dat`)
V [lidar-analyza.pdf](file:///e:/robotour/robot-platform/pilot_explore/lidar-analyza.pdf) byl rozebrán případ, kdy osa rotace vrchlíku LiDARu Unitree L2 míří **vodorovně vpřed** ($\beta = 0^\circ$); tehdy jednotlivé řezy na rovině země vykreslují soustavu rovnoběžek $Y = -h \cot \phi$.

Na reálném robotovi je však podle aktuální kalibrační matice $T_{CL}$ v [server/calibration.dat](file:///e:/robotour/robot-platform/server/calibration.dat) montáž LiDARu naklopena výrazně dolů:
- Výška senzoru nad zemí: $h \approx 0.958\text{ m}$ ($T_{CL}[2, 3] = 0.958096\text{ m}$).
- Osa vrchlíku (3. sloupec rotační části $R_{CL}$) má směr přibližně $\mathbf{a} \approx (+0.713,\ -0.021,\ -0.701)$, což odpovídá **sklonu vrchlíku $\beta \approx 44.5^\circ$ pod horizont**.
- Geometrický střed vrchlíku tak dopadá na rovinu země ve vzdálenosti přibližně **$1.4\text{–}1.5\text{ m}$ před středem otáčení robota** (cca $1.0\text{ m}$ před předsazený LiDAR), přesně v souladu s vaším popisem.

**Zásadní geometrické důsledky tohoto sklonu:**
1. **Hvězdicový svazek řezů v ohnisku před robotem:** Průsečnice rovin jednotlivých řezů s rovinou země již netvoří rovnoběžky, ale **hvězdicový svazek přímek protínajících se v ohnisku $P_{\text{apex}} \approx (1.4\text{ m},\ 0)$ s frekvencí $426\text{ Hz}$** — tedy přesně v nejcennější kritické zóně před předním kolem!
2. **Role svislého a vodorovného řezu:**
   - Řez kolem svislé roviny ($\phi \approx 90^\circ$) vykreslí čistý **podélný profil terénu v ose jízdy** ($Y \approx 0$) od těsné blízkosti pod předním kolečkem přes ohnisko $1.5\text{ m}$ až směrem k horizontu.
   - Řez kolmo přes vrchlík ($\phi \approx 0^\circ$) vykreslí **čistý příčný profil cesty** napříč v $X \approx 1.4\text{ m}$ za pouhých **$2.34\text{ ms}$** — zcela bez $52\text{ms}$ rozmazání pohybem napříč 11 řezy!
3. **Zachování horního a bočního výhledu:** Protože má Unitree L2 rozsah řezu $\theta \in [-90^\circ, +90^\circ]$ kolem osy vrchlíku, při sklonu $\beta = 44.5^\circ$ vidí horní polovina řezů stále až **$+90^\circ - 44.5^\circ = +45.5^\circ$ nad horizont** vpředu a $\pm 90^\circ$ do stran. LiDAR tak současně spolehlivě snímá zdi, stromy, pilíře mostů i podhled/strop!

### 1.2 Proč současné oddělení `LIDAR-COLLISIONS` a `LIDAR-TRAVERSABILITY` v praxi selhává
Ve stávajícím kódu ([collision_evaluator.hpp](file:///e:/robotour/robot-platform/lidar/collisions/collision_evaluator.hpp), [collision_config.hpp](file:///e:/robotour/robot-platform/lidar/collisions/collision_config.hpp)) probíhá kolizní vyhodnocení řezem pevné výšky $Z \ge 30\text{ cm}$ v rámu šasi **bez kompenzace `pitch`/`roll` a bez vazby na lokální terén**. To způsobuje dva zásadní defekty:
- **Falešná překážka na rampě (nájezd na most / do budovy):** Rampa se zcela sjízdným sklonem $10^\circ$ ($17.6\,\%$) vystoupá o $+30\text{ cm}$ už ve vzdálenosti $1.70\text{ m}$ před LiDARem. Současný kolizní modul ji vyhodnotí jako pevnou svislou zeď, zatímco pro podvozek jde o plynule sjízdnou plochu.
- **Falešná překážka při předklonu (pitch):** Na tříkolovém podvozku s předním otočným kolečkem stačí dynamické zhoupnutí nebo předklon šasi o $\Delta\text{pitch} = 3^\circ$ při brzdění a dokonale rovná cesta ve vzdálenosti $5.8\text{ m}$ se v souřadnicích šasi zdvihne o $+30\text{ cm}$ do kolizního pásma.

### 1.3 Řešení: Jednotný model sjízdnosti z 1. a 2. derivace uvnitř řezu
Podle [unitree_lidar_protocol.h](file:///e:/robotour/robot-platform/unitree_lidar_sdk/include/unitree_lidar_protocol.h) (`LidarPointDataPacket`) přicházejí surové body po jednotlivých řezech po **300 bodech za $2.34\text{ ms}$** (rozestup dvou sousedních paprsků je jen **$7.8\ \mu\text{s}$**). Během aktivního půl-řezu ($1.17\text{ ms}$) ujede robot i při $2\text{ m/s}$ pouhých **$2.3\text{ mm}$** — geometrie uvnitř jednoho řezu je tedy prakticky **imunní vůči pohybu i houpání robota**.

Po okamžitém vyrovnání každého příchozího řezu podle interního IMU (`Roll`, `Pitch` do *Horizon-Frame*) lze překážky a sjízdnost **sjednotit do jednoho deterministického modelu**:

1. **1. derivace v řezu (Lokální sklon terénu):**
   $$s_i = \frac{z_i - z_{i-1}}{\sqrt{(x_i - x_{i-1})^2 + (y_i - y_{i-1})^2}}$$
   - **Plynulá rampa / kopec:** $|s_i| \le s_{\max}$ (např. $\tan 18^\circ \approx 0.32$) napříč celou délkou řezu $\implies$ **sjízdné**, ať už rampa vystoupá o $30\text{ cm}$ nebo o $4\text{ m}$ na most!
   - **Svislá překážka / obrubník / zeď / kmen:** skoková změna $|\Delta z_i| > 3.0\text{–}3.5\text{ cm}$ při lokálním strmém sklonu $|s_i| > 0.35\text{ (}\approx 20^\circ\text{)}$ $\implies$ **tvrdá stopka (`step_hazard`)**.
2. **2. derivace v řezu (Křivost / Zlom profilu a drsnost):**
   $$c_i = s_i - s_{i-1}, \qquad R_i = \frac{1}{5}\sum_{k=i-2}^{i+2} |c_k|$$
   - Na nakloněné rovině (rampy, mírné stoupání) platí $s_i \approx s_{i-1} \implies c_i \approx 0$ — samotný sklon z výpočtu drsnosti úplně zmizí.
   - Naopak vysoká tráva, hrubý štěrk a rozbitý podklad způsobují rychlé kmitání znaménka $c_i$, takže klouzavá energie $R_i$ spolehlivě odliší drsný terén od hladkého betonu či asfaltu.
3. **Negativní překážky a informační past kolem $2.5\text{ m}$:**
   - Vůči hladkému asfaltu (plynulý pokles kanálu `intensities` pod úhlem dopadu $< 20^\circ$ bez zadního odrazu) rozliší výmol či příkop **signatura zadní stěny** po radiálním skoku $r_i - r_{\text{exp}} > 0.25\text{ m}$ uvnitř téhož řezu.
   - Ostrov chybějících bodů (`NaN`) uvnitř jinak dobře viditelné zóny ($< 2.0\text{ m}$) značí hlubokou díru nebo louži.
   - **Časoprostorová paměť (Scrolling Grid):** Protože bezpečná brzdná dráha hoverboardu při $1\text{–}2\text{ m/s}$ je $0.3\text{–}1.0\text{ m}$, stačí plná viditelnost země do $1.8\text{–}2.2\text{ m}$ a potvrzený povrch pod čumákem se plynule posouvá pod kola.
4. **Podjezdná světlá výška (`Overhang / Ceiling Clearance`):**
   - Body v témže sloupci $(X, Y)$ ležící **nad lokálně odhadnutou hladinou terénu $Z_{\text{zem}}(X, Y)$** v pásmu $\Delta Z \in [0.10\text{ m},\ H_{\text{robot}} + 0.15\text{ m}]$ tvoří podjezdnou překážku (závora, deska stolu, převislá větev), zatímco strop budovy nebo mostovka nad podjezdem s $\Delta Z > 1.3\text{ m}$ zůstává volně průjezdná.
5. **Predikce stability trojkolky ve svahu (Tip-over Index):**
   - U trojkolové konfigurace (dvě hnací kola vzadu o rozchodu $W$, jedno otočné kolečko vpředu ve vzdálenosti $L$) hrozí při jízdě z kopce se zatáčením převrácení přes šikmou spojnici předního kolečka a vnějšího zadního kola. Z filtrované výšky země $Z_{\text{zem}}(X, Y)$ lze v plánovači přímo předpovědět budoucí `Roll_pred` a `Pitch_pred` tří opěrných bodů a omezit rychlost či zakázat traverzování prudkého svahu.

---

## 2. Empirická přesnost IMU ZED-F9R a architektura „Paralelní LiDAR Odometrie“

### 2.1 Klíčové závěry z měření v `f9r_imu.md`
Analýza [f9r_imu.md](file:///e:/robotour/robot-platform/challenges/Robotour_2026/f9r_imu.md) nad 5 soutěžními koly (`323 879` vzorků `GYRO` vůči RTK bázi `UNIHEADING NARROW_INT`) potvrzuje mimořádnou použitelnost interního IMU ze ZED-F9R pro bez-GNSS úseky:

| Režim / Metrika | Naměřená hodnota (ZED-F9R) | Architektonický závěr |
| :--- | :--- | :--- |
| **Klidový bias & ZUPT** | Průměr dne **$+0.0032^\circ/\text{s}$**, max. $3\sigma$ šum **$0.624^\circ/\text{s}$** | ZUPT zámek z nulové změny kroků hoverboardu spolehlivě drží nulový drift při stání (prahování $|w_z| < 1.5^\circ/\text{s}$ má $2.4\times$ rezervu). |
| **Drift za jízdy v čase** | Medián **$1.48^\circ / 30\text{ s}$**, **$1.70^\circ / 60\text{ s}$**, **$1.72^\circ / 120\text{ s}$** | Na krátkých a středních GNSS-denied úsecích (pod mostem, průjezd tunelem) drží F9R azimut velmi přesně bez vnější korekce. |
| **Drift na vzdálenosti** | Medián **$1.76^\circ / 100\text{ m}$** (normaliz. $2.18^\circ/100\text{ m}$), **$2.12^\circ / 200\text{ m}$** | Pro indoor průzkum $> 5\text{–}10\text{ min}$ však kumulace $1\text{–}2^\circ/\text{min}$ vyžaduje průběžnou opravu pomocí LiDAR odometrie / smyček. |
| **3D kompenzace náklonu** | Pokles systematického biasu na $100\text{ m}$ o **$88\,\%$** ($+0.41^\circ \rightarrow +0.05^\circ$) | Projekci $\Delta \psi_{3D} = \Delta \psi \cdot \cos(\text{pitch}) \cdot \cos(\text{roll})$ je vhodné doplnit přímo do [light_fusion.py](file:///e:/robotour/robot-platform/gnss-imu/light_fusion.py). |

### 2.2 Paralelní LiDAR Odometrie (`LIDAR-ODOM`) jako sdílená vrstva platformy
Místo toho, abychom bez-GNSS lokalizaci „zazdili“ pouze uvnitř `pilot_explore`, dává váš podnět zásadně čistší architekturu: postavit **paralelní LiDAR odometrii** jako samostatný zdroj pohybu v `lidar/` a napojit ji do centrální služby **`FUSION` (`9009`)** v dvourámcovém modelu **`map -> odom -> base_link`**:

```mermaid
flowchart LR
    L2["Unitree L2<br/>Surové řezy + interní IMU"] --> SLICE["SliceProcessor (C++)<br/>Horizon-Frame + Derivace"]
    SLICE --> LODOM["LIDAR-ODOM (C++ / Python)<br/>Horní & boční 3D struktury + ΔZ"]
    ODM["DRIVE (9003)<br/>Kroky kol /1.05 + ZUPT"] --> FUS["FUSION (9009)<br/>EKF / Dvourámcová fúze<br/>map -> odom -> base_link"]
    IMU["GNSS-IMU ZED-F9R (9016)<br/>100Hz/20Hz GYRO + 3D cos()"] --> FUS
    LODOM -->|"Δx, Δy, Δz, Δψ + kovariance (degenerace)"| FUS
    GNSS["GNSS RTK / UNIHEADING<br/>(pokud je dostupné)"] -.->|"Pouze při FIX: pomalá korekce map -> odom"| FUS
    FUS -->|"ipc:///tmp/robot-fusion (SOLUTION)"| PILOTS["PILOT-EXPLORE / MARATON / ROBOTOUR"]
```

**Jak se systém chová v jednotlivých prostředích (přirozená komplementarita):**

| Prostředí | Dostupnost 3D struktur (LiDAR) | Dostupnost GNSS | Kdo vede lokalizaci (`odom` a `map`) |
| :--- | :---: | :---: | :--- |
| **1. Hala / Budova / Podzemí** *(prvotní testy Explore)* | Vysoká (zdi, sloupy, stropy) | Žádná (`NONE`) | `map == odom`; polohu a kurz stabilizuje **Odometrie kol + F9R IMU + Paralelní `LIDAR-ODOM`** (a v `Explore` případný Loop Closure). |
| **2. Pod mostem / Tunel / Hustý les** | Vysoká (pilíře, kmeny, zdi, podhled) | Výpadek / Multipath | Váha GNSS klesne na $0$, rámec `odom` drží plynule **Odometrie + F9R IMU + `LIDAR-ODOM`** ($\Delta X, \Delta Y, \Delta Z, \Delta\psi$) bez skoku mřížky pod koly. |
| **3. Otevřená louka / Pole** *(bez 3D záchytných bodů)* | **Degenerace** (prázdný horizont) | **Plná (`NARROW_INT`)** | `LIDAR-ODOM` nahlásí vysokou kovarianci (málo bodů/špatné $\lambda_{\min}$); vedení hladce drží **F9R IMU + ODM** krátkodobě a **RTK GPS + UNIHEADING** globálně. |
| **4. Výjezd zpod mostu (Návrat RTK)** | Střední | Obnovení `RTK FIX` | Lokální `odom` mřížka pod robotem **nikdy neskočí**; plynule (např. $2\text{–}5\text{ cm/s}$) se dotáhne pouze transformace `map -> odom`. |

---

## 3. Modely prostorové lokalizace a mapování pro scénář „Most“ (nad i pod mostem)

### 3.1 Proč v oblasti s mostem nestačí 2D mřížka ani prostá 2.5D mapa
Pokud robot může jezdit **pod mostem i po mostě** (propojeném nájezdovou rampou), selhávají oba standardní 2D/2.5D modely ze tří důvodů:
1. **Kolize souřadnic $(X, Y)$:** Zábradlí mostovky nahoře ($Z \approx +3.5\text{ m}$) se v 2D projekci objeví uprostřed volného podjezdu dole ($Z \approx 0\text{ m}$), a naopak opěrné zdi podjezdu dole zablokují v mapě horní mostovku.
2. **Nejednoznačnost stropu a rampy:** Strop podjezdu leží nad stejným $(X, Y)$ jako cesta pod ním; bez oddělení výškových hladin nelze rozlišit průjezdný podjezd od neprůjezdné stěny.
3. **Nejednoznačný scan-matching a frontiery:** Pod mostem vidí `LIDAR-ODOM` opěry a klenbu dole, na mostě vidí vzdálené budovy a stromy nahoře — 2D mapa na stejných $(X, Y)$ by se při přejezdu přepisovala.

### 3.2 Přehled použitelných prostorových modelů

| Model | Reprezentace prostoru | Lokalizace (Odometrie + Loop Closure) | Vhodnost pro most (nad/pod) | Výpočetní a vývojová náročnost |
| :--- | :--- | :--- | :--- | :--- |
| **A. Pose-Graph lokálních 2.5D submap v 3D (`SE(3)` Submap Graph)** *(Doporučeno)* | Sled překrývajících se lokálních `2.5D` mřížek ($8\times 8\text{ m}$ nebo $10\times 10\text{ m}$) ukotvených v uzlech $(x_k, y_k, z_k, \psi_k)$. Každá submapa obsahuje *sjízdnost z derivací*, *výšku země $Z_{\text{floor}}$* a *světlou výšku stropu $Z_{\text{ceil}}$*. | Predikce přes `ODM + IMU + LIDAR-ODOM` ($\Delta x, \Delta y, \Delta z, \Delta\psi$). Scan-matching i frontiery dotazují **jen submapy ve výškovém okně $\|z_k - z_{\text{rob}}\| < 1.2\text{ m}$** a topologické sousedy na rampě. | **Výborná:** Na délce $8\text{ m}$ je povrch jednoznačný (most se sám nepodkříží). Hladina dole ($z\approx 0$) a nahoře ($z\approx +3.5\text{ m}$) jsou čistě oddělené a spojené rampou. | **Střední** (čistý NumPy/SciPy + lehké C++ řezy; snadná rekonstrukce mapy při Loop Closure). |
| **B. Vícevrstvá výšková mřížka (`Multi-Layer 2.75D Grid`)** | V každé 2D buňce $(i_x, i_y)$ dynamický seznam vrstev `SurfaceLayer(z_floor, z_ceil, cost, state)`. Nové měření s $\|\Delta Z\| > 1.0\text{ m}$ založí v buňce druhé patro. | Stejná 3D póza $(x,y,z,\psi)$; párování bodů jen vůči hladině nejbližší aktuální výšce robota $z_{\text{rob}}$. | **Dobrá:** Přirozeně drží 2+ patra nad sebou. | **Střední až vyšší:** Složitější plynulý přechod mezi vrstvami podél šikmých ramp a obtížnější přepočet mřížky při opravě smyčky. |
| **C. Plná 3D Voxelová mapa + 3D ICP (`VoxelHashMap / OctoMap`)** | Řídká 3D hashovací tabulka voxelů $(i_x, i_y, i_z)$ o hraně $10\text{–}20\text{ cm}$ (normály ploch, průjezdnost na surflech). | Plné 3D Point-to-Plane ICP / NDT (např. architektura typu `KISS-ICP` / `LIO`) + 3D frontiery na průjezdných surflech. | **Maximální obecnost:** Zvládne i spirálové rampy a libovolná patra budov. | **Vysoká:** Nutnost psát v C++, složitější 3D frontier plánování a filtrování dynamických překážek. |
| **D. Lokální `ScrollingGrid` + 3D Topologický graf průzkumu** | Detailní `2.5D` rastr ($6\times 6\text{ m}$) žije jen pod robotem v `odom` rámci; dlouhodobá paměť je řídký 3D graf průjezdných míst a „otevřených portálů“ $(x,y,z,\psi_{\text{dir}})$. | Lokální `LIDAR-ODOM + IMU` pro hladký pohyb; návrat a globální průzkum vede přes 3D graf navštívených uzlů. | **Dobrá pro samotnou navigaci**, ale nevytváří hustou exportovatelnou globální mapu celé plochy. | **Nízká až střední**, vhodná pokud by cílem nebyla hustá souvislá mapa sjízdnosti. |

---

## 4. Otevřené otázky k rozhodnutí — Blok 1 (`Q1` až `Q10`)

Pro převedení analýzy do konkrétní architektury **v2** (a případné oddělení nových C++ modulů) potřebujeme vyjasnit těchto 10 bodů:

### Skupina A — Geometrie podvozku a LiDARu
1. **Q1 (Přední otočné kolečko a stabilita ve svahu):**
   - Jaký je přesný průměr předního volného kolečka (kvůli kritické výšce schodu `step_hazard` — např. $3.0\text{ cm}$ vs. $4.0\text{ cm}$), jeho vzdálenost $L$ před zadní nápravou (`~0.40 m`?) a max. stoupavost motorů hoverboardu na rampě/trávě (např. $15^\circ$ vs. $20^\circ$)?
   - *Doporučení:* Použít práh `step_hazard = 3.0 cm` v dráze předního kolečka a `max_slope_deg = 18°` (s kontrolou Tip-over Indexu při jízdě šikmo ze svahu).
2. **Q2 (Celková výška robota $H_{\text{robot}}$ a maska držáku předního kola):**
   - Jaká je maximální výška nejvyšší části robota nad zemí (včetně GNSS antén / stožáru — např. $120\text{–}130\text{ cm}$), abychom správně nastavili podjezdnou výšku pod mostem, stoly či větvemi? A odpovídá současná maska v `calibration.dat` (`x ∈ [-0.70, +0.23] m`, `y ∈ [-0.35, +0.35] m`) přesně i držáku předního kola pod LiDARem?
   - *Doporučení:* Nastavit bezpečnou podjezdnou rezervu na `H_robot + 15 cm` (cca $135\text{–}145\text{ cm}$) nad lokálně odhadnutou hladinu země.
3. **Q3 (Montáž a sklon vrchlíku LiDARu):**
   - Počítáme pro testy `Explore` i venkovní jízdu trvale se současnou kalibrovanou montáží ($\beta \approx 44.5^\circ$ pod horizont, ohnisko cca $1.4\text{–}1.5\text{ m}$ před robotem), nebo plánujete mechanicky zvednout vrchlík blíž k horizontu?
   - *Doporučení:* Navrhnout algoritmy primárně pro současný sklon ($\beta \approx 44.5^\circ$), ale parametrizovaně přes $T_{CL}$ z `calibration.dat`, aby fungovaly po jakékoli překalibraci beze změny kódu.

### Skupina B — Přepracování LiDAR zpracování (Řezy vs. stávající profily)
4. **Q4 (Nový profil zpracování nad surovými řezy `LidarPointDataPacket`):**
   - Chceme v C++ (`lidar/`) vedle stávajících profilů (nebo jako nový profil např. `LIDAR-SLICE` / `LIDAR-LOCAL`) implementovat přímé vyhodnocování jednotlivých $2.34\text{ms}$ řezů (po $300$ bodech s okamžitým vyrovnáním z IMU: 1. derivace pro rampy/hrany, 2. derivace pro drsnost, detekce děr ze skoku v $r$ a `intensities`, kontrola podjezdné výšky) namísto současné pevné hranice `z >= 30 cm` v `LIDAR-COLLISIONS`?
   - *Doporučení:* **Ano** — sjednotí se tím sjízdnost i překážky a vyřeší problém ramp i předklonu šasi. Stávající `LIDAR-COLLISIONS` (`port 9222`) lze pro zpětnou kompatibilitu `pilot_maraton` zachovat beze změny až do ověření nového profilu.
5. **Q5 (Lokální řízení — Chapadla / Motion Primitives vs. pure grid cesta):**
   - Souhlasíte v `pilot_explore` se dvouvrstvým řízením: lokální deterministická vrstva **Chapadla (Tentacles)** běžící na `20 Hz` nad `ScrollingGridem` (s bezpečnostním zastavením, predikcí náklonu a vyhýbáním podél odhadnutých hran) + globální **Frontier Planner**, který pouze dodává cílový azimut/cestu?
   - *Doporučení:* **Ano** — oddělí se tak rychlá reakce na výmoly a dynamiku od pomalejšího globálního plánování průzkumu.

### Skupina C — Paralelní LiDAR Odometrie a napojení na `FUSION`
6. **Q6 (Kde má žít Paralelní LiDAR Odometrie — v `lidar` + `FUSION`, nebo v `pilot_explore`?):**
   - Preferujete začlenit `LIDAR-ODOM` přímo jako součást platformy (`lidar/` produkuje z horní/boční polokoule 2D/3D odometrii $\Delta x, \Delta y, \Delta z, \Delta\psi$ s indikátorem degenerace $\rightarrow$ odběr v **`FUSION` (`9009`)** v dvourámcové architektuře `map -> odom -> base_link`), takže z ní budou těžit **všechny mise** (`Explore`, `Maraton`, `Robotour` pod mosty a stromy)?
   - *Doporučení:* **Ano** — zabrání se duplikaci lokalizace, `FUSION` začne fungovat i bez GNSS v budově (pro prvotní testy Explore) a venku plynule přejde na fúzi s RTK GPS.
7. **Q7 (Zdroj IMU pro vyrovnání řezů a pro `FUSION`):**
   - Použijeme pro vyrovnání $2.34\text{ms}$ řezů v C++ přímo interní IMU uvnitř Unitree L2 (`LidarImuData`), zatímco pro kurz $\psi$ v `FUSION` ponecháme přesnější `ZED-F9R` (`gnss-imu`, s doplněnou 3D $\cos(\text{pitch})\cos(\text{roll})$ kompenzací)?
   - *Doporučení:* **Ano** — IMU v L2 má nulovou IPC latenci vůči paketům LiDARu pro `Roll/Pitch`, zatímco ZED-F9R má změřenou špičkovou stabilitu osy Z ($1.76^\circ / 100\text{ m}$).

### Skupina D — Prostorový model (Most / Budova) a rozsah mise Explore
8. **Q8 (Prostorový model pro scénář „nad mostem i pod mostem“):**
   - Který prostorový model zvolíme pro globální mapování a průzkum v oblasti s mostem:
     - **Varianta A (Doporučená):** *Pose-Graph 2.5D submap v 3D* (`SE(3)` póza $(x,y,z,\psi)$ + $10\times 10\text{ m}$ submapy s výškou podlahy $Z_{\text{floor}}$ a stropu $Z_{\text{ceil}}$; vyhledávání jen ve vrstvě $|z_k - z_{\text{rob}}| < 1.2\text{ m}$).
     - **Varianta B:** Vícevrstvá mřížka povrchů (`Multi-Layer 2.75D Grid`).
     - **Varianta C:** Plná 3D voxelová mapa v C++.
   - *Doporučení:* **Varianta A** pro nejlepší poměr spolehlivosti na rampách/mostech, rychlosti opravy smyček a jednoduchosti plánování frontierů.
9. **Q9 (Chování GNSS v `Mission Explore`):**
   - Má být `Mission Explore` schopna běžet jak **čistě bez GNSS** (v budově / v GPS-denied testu), tak volitelně venku v režimu **GNSS-assisted** (pokud je `RTK FIX` k dispozici, koriguje `map -> odom` drift na otevřené louce)?
   - *Doporučení:* **Ano** — díky dvourámcové `FUSION` je to přirozené: bez GNSS je `map -> odom` identita, s RTK FIX se pomalu koriguje globální posuv bez trhnutí lokální mapou.
10. **Q10 (Cíl mise Explore — čistá mapa vs. vyhledání objektu):**
    - Je cílem verze 1 „čistý průzkum“ (pokrytí celé dosažitelné sjízdné plochy a hranice v limitu $R$ + uložení mapy a návrat na start), nebo má být už do v1 zahrnuta i detekce cílového objektu (např. dopravní kužel z `lidar-analyza.pdf`)?
    - *Doporučení:* Pro v1 soustředit veškerou energii na spolehlivou lokalizaci, derivace v řezu, víceúrovňovou mapu a úplné pokrytí plochy/hranice; detekci kužele/objektu přidat jako čistou nadstavbu v dalším kroku.
