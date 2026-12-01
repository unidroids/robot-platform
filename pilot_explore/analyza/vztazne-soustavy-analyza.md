# Analýza vztažných soustav: „Dvoje hodinky“, `9009 FUSION` a extrémní scénáře pohybu

> **Navázání:** Rozpracovává otevřenou otázku `B6-Q2` z dokumentu [otazky-blok6.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/otazky-blok6.md) a analyzuje, proč jediný souřadnicový stav v `9009 fusion` nestačí pro GPS-denied prostředí, lokální senzorovou fúzi ani situace s pohyblivým nosičem (eskalátor, pohyblivý pás, výtah, vlak, loď).

---

## 1. Kontext a potvrzená rozhodnutí z Bloku 6

Z předchozí iterace v [otazky-blok6.md](file:///e:/robotour/robot-platform/pilot_explore/analyza/otazky-blok6.md) jsou uzavřeny tyto architektonické body:

* **`B6-Q1` (Oddělení LiDAR služeb):** `9002 LIDAR` (Pásmo 1: UDP příjem, SDK2 dekódování, zápis `L2RAW01`, deterministický bezpečnostní `WATCHDOG/DISTANCE`, zápis do `/dev/shm/robot_lidar_raw`) a `9224 LIDAR-PROC` (Pásmo 2: deskewing, `SURFACE`, `LIDAR-ODO`, zápis do `/dev/shm/robot_lidar_deskewed`) poběží jako **dva samostatné programy**.
* **`B6-Q3` (Připravenost SHM hlavičky):** Sdílený buffer `/dev/shm/robot_lidar_deskewed` ponese od prvního návrhu u každého bodu i `t_offset_ns` (pro pozdější kanál $\text{Age} = T_{\text{cam}} - t_{\text{point}}$) a `intensity` (`905 nm`).
* **`B6-Q4` (Kamera a `V-ODO` později):** `9001 CAMERA-STEREO` zůstává beze změny; Krok D (`V-ODO` a multimodální neuronový tenzor) je odložen, nyní se soustředíme na LiDAR a integraci polohy.

Zbývá vyřešit **`B6-Q2`** — totiž jaké souřadnicové rámce a „hodinky polohy“ v platformě existují, jak se má jmenovat a chovat služba `9009 fusion`, a proč nesmí dojít ke zpětné smyčce s `9224 LIDAR-PROC`.

---

## 2. Proč nestačí „jedny hodinky“ (rozbor současného stavu `9009 fusion`)

Současná služba `9009 fusion` ([fusion/readme.md](file:///e:/robotour/robot-platform/fusion/readme.md)) vystavuje pro piloty jediný datový kontrakt [NavFusionData](file:///e:/robotour/robot-platform/fusion/data/nav_fusion_data.py#L7-L61) se stavem `(lat, lon, hAcc, heading, speed, gyroZ)` v souřadném systému `WGS84`.

Implementace v [position.py](file:///e:/robotour/robot-platform/fusion/core_modules/position.py#L16-L171) (`PositionDeadReckoningTracker`) míchá relativní integraci a absolutní kotvení do **jediné proměnné (`self.lat`, `self.lon`)**:

1. **Skoky polohy při návratu RTK:** Při ztrátě RTK se relativní posun kol (`speed * dt`) a gyra integruje přímo do `self.lat, self.lon`. Jakmile se pod mostem nebo stromy obnoví RTK fix ([position.py](file:///e:/robotour/robot-platform/fusion/core_modules/position.py#L79-L90)), `PositionDeadReckoningTracker` okamžitě skočí o `50 %` chyby (při odchylce `< 1.5 m`) nebo o `100 %` chyby (při `>= 1.5 m`).
   * *Důsledek:* Lokální regulátor, lokální mapa sjízdnosti (`SURFACE`) i časové skládání senzorových oken (`300–500 ms` rolling buffer pro LiDAR + kameru) dostanou skokový teleport robota o desítky centimetrů až metry, což rozbije plynulé řízení i způsobí *ghosting*.
2. **Nemožnost startu bez GPS:** Pokud robot startuje uvnitř budovy, v garáži nebo v podzemí (`have_position == False` v [position.py](file:///e:/robotour/robot-platform/fusion/core_modules/position.py#L32)), nemá `NavFusionData` vůbec žádnou definovanou polohu — přestože kola, IMU i LiDAR normálně měří pohyb a robot by měl umět plně operovat v `pilot_explore`.
3. **Splynutí dvou neslučitelných požadavků:**
   * Lokální řízení, vyhýbání se překážkám a skládání skenů potřebují **hladkou, spojitou trajektorii bez skoků** (nevadí pomalý globální drift v centimetrech za minutu).
   * Mise a mapování potřebují **globální pravdu vůči mapě nebo Zemi**, i kdyby se zpětně opravila skokem po uzavření smyčky nebo po zisku RTK.

Jedny „hodinky“ nedokážou splnit oba požadavky současně.

---

## 3. Fyzikální vztažné soustavy senzorů a zátěžový test

Každý senzor na robotu neměří „pohyb obecně“, ale pohyb vůči **konkrétnímu fyzikálnímu médiu**. Na pevném venkovním chodníku jsou všechna tato média vzájemně nehybná a pevně spojená se Zemí — proto rozdíly nevidíme. Jakmile robota postavíme na **eskalátor, pohyblivý chodník, do výtahu, vlaku nebo na palubu lodi**, vztažné soustavy se od sebe oddělí:

| Senzor / služba | Fyzikální reference (vůči čemu měří) | Chodník (statická Země) | Eskalátor / pohyblivý pás v budově | Kabina výtahu / vlak / podpalubí | Otevřená paluba lodi na vlnách |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Kola (`9003 DRIVE / ODM`)** | Povrch přímo pod pneumatikou | Pevná Země | **Pás eskalátoru** (stojící robot má `v_wheel = 0`, ale jede šikmo vzhůru) | Podlaha kabiny / vagonu | Paluba lodi (`v_wheel = 0` i když loď pluje `5 m/s`) |
| **IMU (`9016` / L2 IMU)** | Inerciální prostor + gravitační vektor $\vec{g}$ | Pevná Země | **Zrychlení při nájezdu + konstantní rychlost** ($\vec{g}$ směřuje dolů, ne kolmo ke schodu) | **Vertikální zrychlení výtahu** / zatáčky vlaku | **Pitch/Roll/Heave vln + otáčení lodi** |
| **LiDAR / Kamera (`LIDAR-ODO`)** | Dominantní 3D geometrie v zorném poli | Stěny, stromy, obrubníky (= Země) | **Stěny haly** (ukáže `0.5 m/s` pod úhlem `30°`) nebo zábradlí | **Stěny kabiny výtahu** (`v = 0`) vs. šachta přes sklo | **Nástavba lodi** (`0`) vs. otevřené moře (degenerace) |
| **Geotagovaná 3D mapa (`SLAM-MAP`)** | Uložená geometrie prostředí (`map`) | Pevná Země | Pevná budova | Pevný vagon / podpalubí (pokud je zmapované) | Pevná konstrukce paluby (`deck`) |
| **GNSS / RTK (`9004/9006`)** | Soustava Země (`ECEF / WGS84`) | Pevná Země | Nedostupný / silný multipath | Nedostupný / spoofing-like skok mezi stanicemi | **Globální plavba lodi vůči Zemi** (včetně bočního snosu) |

### Tři předpoklady dnešního `fusion`, které se v těchto scénářích rozbijí

1. **Slepý ZUPT z kroků kol** ([fusion/readme.md#L32](file:///e:/robotour/robot-platform/fusion/readme.md#L32), [position.py#L152-L154](file:///e:/robotour/robot-platform/fusion/core_modules/position.py#L152-L154)): Dnes při `left_steps == 0` a `right_steps == 0` (`is_stationary == True`) `fusion` úplně ignoruje `Δyaw` gyra a zmrazí polohu.
   * *Selhání:* Na pohyblivém pásu nebo otáčející se lodi kola stojí (`ODM = 0`), ale robot se reálně posouvá i otáčí v prostoru. Naopak při prokluzu kol na blátě nebo obrubníku `ODM` hlásí pohyb, přestože robot stojí na místě.
2. **3-anténní kinematický konsenzus kurzu (`BESTNAV_CONSENSUS`)** ([fusion/readme.md#L17-L25](file:///e:/robotour/robot-platform/fusion/readme.md#L17-L25)): Předpokládá, že směrový vektor rychlosti z GNSS (`trk_gnd`) po odečtení rotace robota odpovídá podélné ose robota (`heading`).
   * *Selhání:* Na bočně splavované lodi, při větru nebo při jízdě šikmo po pohyblivém pásu se vektor $\vec{v}_{\text{GNSS}}$ neshoduje s podélnou osou robota. Jediná metoda, která v tom případě měří skutečné natočení osy robota vůči severu, je **RTK vektor mezi anténami (`UNIHEADING`)** (nezávislý na směru pohybu).
3. **Slepé váhování bez testu konzistence (inovace / Mahalanobisův test):** Pokud by jednoduchý Kalmanův filtr zprůměroval `ODM` (`0 m/s`) a `LIDAR-ODO` (`0.5 m/s` na eskalátoru), vyjde `0.25 m/s` — hodnota, která není správná ani vůči pásu (pro stabilitu řízení), ani vůči hale (pro polohu v budově).

---

## 4. Koncept „dvojích (trojích) hodinek“ a strom vztažných soustav

Standardní a matematicky čisté řešení (princip `ROS REP-105` zobecněný i pro pohyblivou platformu) neřeší problém jednou proměnnou, ale **řetězcem transformací v $SE(3)$**:

$$\text{earth (WGS84)} \xrightarrow{T_{\text{earth} \leftarrow \text{enu}}} \text{enu\_anchor} \xrightarrow{T_{\text{enu} \leftarrow \text{map}}} \text{map} \xrightarrow{T_{\text{map} \leftarrow \text{odom}}} \text{odom} \xrightarrow{T_{\text{odom} \leftarrow \text{base}}} \text{base\_link (CoR B)} \xrightarrow{T_{\text{base} \leftarrow \text{sensor}}} \text{sensors}$$

```mermaid
flowchart TB
    subgraph H3["Hodinky #3: Země a globální kotva (5-20 Hz / události)"]
        EARTH["earth (WGS84 / ECEF)"]
        ENU["enu_anchor (lokální tečná rovina 100-200 m)"]
    end

    subgraph H2["Hodinky #2: Konzistentní svět prostředí (5-20 Hz, smí skočit)"]
        MAP["map (3D atlas / stěny / paluba lodi)"]
    end

    subgraph H1["Hodinky #1: Spojitý lokální svět (50-100 Hz, NIKDY neskáče)"]
        ODOM["odom (kontinuální lokální počátek)"]
        BASE["base_link (střed otáčení CoR B)"]
        SENS["Senzory: lidar_link, camera_link, imu_link, gnss_ant"]
    end

    EARTH -->|"T_earth_enu: RTK kotva nebo UNANCHORED (v budově); u lodi dynamická dráha nosiče"| ENU
    ENU -->|"T_enu_map: orientace mapy vůči severu"| MAP
    MAP -->|"T_map_odom: korekce driftu z GNSS/RTK + SLAM loop-closure"| ODOM
    ODOM -->|"T_odom_base: čistá integrace ODM + IMU + LIDAR-ODO (+ V-ODO)"| BASE
    BASE -->|"T_base_sensor: pevná kalibrace na robotu"| SENS
```

### Role jednotlivých „hodinek“

1. **Hodinky #1 — `odom` ($\mathbf{T}_{\text{odom} \leftarrow \text{base}}$, rychlosti v `base_link`):**
   * **Vlastnosti:** Striktně **spojité v čase**, bez jakýchkoli skoků. Běží od `t = 0` i v podzemí bez GPS a bez předchozí mapy. Postupně může akumulovat pomalý drift (cílově v centimetrech na desítky metrů).
   * **Kdo je krmí:** Pouze relativní přírůstky pohybu — `ODM`, `IMU` (`gnss-imu` / L2 IMU) a `LIDAR-ODO` (později `V-ODO`).
   * **Kdo je čte:** Lokální regulátor rychlosti, `SURFACE` (`12×12 m`), časová kompenzace `500 ms` okna (`PERCEPTION-TENSOR`), interní sledování trajektorie mezi dvěma snímky.

2. **Hodinky #2 — `map` ($\mathbf{T}_{\text{map} \leftarrow \text{odom}}$):**
   * **Vlastnosti:** Udržuje **globální konzistenci** s prostředím. Pokud robot ujede smyčku v budově a `SLAM-MAP` zjistí drift `0.4 m`, nebo pokud pod mostem naskočí `RTK FIXED`, **nepřepisují se Hodinky #1 (`odom`)**. Aktualizuje se pouze opravná matice $T_{\text{map} \leftarrow \text{odom}}(t)$:
     $$T_{\text{map} \leftarrow \text{base}}(t) = T_{\text{map} \leftarrow \text{odom}}(t) \cdot T_{\text{odom} \leftarrow \text{base}}(t)$$
   * **Důsledek:** Lokální sensory a `SURFACE` v `odom` zažijí nulový skok; přitom globální poloha robota v mapě (`pilot_explore`, `9040 MAPS`) je opravena okamžitě nebo plynule vyhlazena.

3. **Hodinky #3 — `earth / WGS84` přes `enu_anchor`:**
   * **Vlastnosti:** Převod lokální metrické roviny `enu_anchor` (platné na `100–200 m` podle závěrů z `otazky-blok2.md`) na zeměpisnou šířku/délku pro `9040 MAPS` a `pilot_robotour`/`pilot_maraton`.
   * **Stav v budově:** Pokud robot ještě nikdy neměl GNSS fix, je hrana `earth -> enu_anchor` označena jako `UNANCHORED` (`has_global_fix = false`). Celá lokální navigace v `map` a `odom` funguje beze změny; jakmile robot vyjede ze dveří na GPS, jednorázově se ukotví `enu_anchor`.

### Jak tento model vyřeší i extrémní scénáře

* **Prokluz kol vs. eskalátor / pohyblivý pás:**
  Místo slepého průměrování se v Pásmu 2 počítá vektorová neshoda (inovace) mezi koly a prostředím:
  $$\Delta \vec{v}_{\text{mismatch}} = \vec{v}_{\text{lidar}} - \vec{v}_{\text{wheel}}$$
  * *Kola se točí, LiDAR i IMU hlásí klid* $\implies$ **prokluz kol** (bláto, sníh, obrubník). ZUPT se neřídí koly, ale konsenzem IMU + LiDARu.
  * *Kola stojí (`ODM = 0`), LiDAR hlásí plynulý šikmý pohyb (úhel stoupání schodů), IMU potvrdilo počáteční ráz zrychlení* $\implies$ **jízda na eskalátoru / pásu**. Robot drží **dvě oddělené rychlosti**: rychlost vůči podložce (`0`, aby na schodu neujel ze schodů) a rychlost v `map` (`0.5 m/s` v budově).
* **Loď / trajekt / vlak (pohyblivá platforma):**
  Rámec `map` nereprezentuje nutně planetu Zemi, ale **lokálně tuhý svět, po kterém se robot pohybuje** (např. palubu lodi `deck`).
  * Na palubě platí, že `ODM` + `LIDAR-ODO` měří pohyb robota vůči palubě a nástavbě $\implies$ lokální navigace i `map` zůstávají 100% přesné i bez GPS nebo při plavbě rychlostí `10 m/s`.
  * Jediný rozdíl je na hraně $T_{\text{earth} \leftarrow \text{map}}(t)$: u statické pozemní mapy je to pevná kotva `enu_anchor`; na pohybující se lodi je $T_{\text{earth} \leftarrow \text{map}}(t)$ **časově proměnná trajektorie samotného nosiče**, měřená GNSS a `UNIHEADING`em. (Dokud jezdíme po pevné zemi, stačí nám `T_earth_map` jako statická kotva na blok `100–200 m`, ale samotná architektura stromu si tím nezavře dveře ani pro loď.)

---

## 5. Pojmenování a struktura `9009 FUSION` + vyřešení `B6-Q2`

### 5.1 Je název `FUSION` vhodný?

Název `fusion` historicky vedl k představě „jedné krabičky, do které spadne všechno a vypadne z ní `(lat, lon)`“. Ve chvíli, kdy rozdělíme **dvoje (troje) hodinky**, existují dvě jasně oddělené role:

1. **Lokální odometrický stav (`LOCAL-ODOM` / *State Estimator*):** Produkuje spojité Hodinky #1 ($T_{\text{odom} \leftarrow \text{base}}$, lineární/úhlové rychlosti, postoj `pitch/roll`, kovarianci, příznaky `slip_detected` / `wheel_lidar_mismatch`).
2. **Globální lokalizace (`GLOBAL-LOCALIZER`):** Produkuje Hodinky #2 a #3 ($T_{\text{map} \leftarrow \text{odom}}$, kotvu `enu_anchor`, `WGS84 (lat, lon, hAcc)` z `GNSS/RTK` + `UNIHEADING` + `SLAM-MAP`) a pro zpětnou kompatibilitu se starými piloty skládá z $T_{\text{map} \leftarrow \text{odom}} \cdot T_{\text{odom} \leftarrow \text{base}}$ klasickou zprávu `SOLUTION`.

### 5.2 Srovnání variant rozdělení služby `9009`

| Kritérium | Varianta A: Evoluční (`9009` rozdělená uvnitř na 2 oddělené výstupy) | Varianta B: Čisté 2 služby (`LOCAL-ODOM` + `GLOBAL-LOCALIZER`) |
| :--- | :--- | :--- |
| **Počet procesů** | 1 proces na portu `9009` (stávající ekosystém bez nového portu) | 2 procesy (např. `9009 LOCAL-ODOM` nebo `9226`, a `9009 FUSION/LOCALIZER`) |
| **ZMQ topicy / kontrakty** | Přísně oddělené `LOCAL_ODOM` (50–100 Hz) a `MAP_CORRECTION` + zpětně kompatibilní `SOLUTION` | Každá služba má svůj výstup; `GLOBAL-LOCALIZER` čte `LOCAL_ODOM` |
| **Ochrana před cykly (DAG)** | Vyžaduje disciplínu v kódu (moduly nesmí číst globální větev zpět do lokální) | Vynuceno přímo na úrovni procesů (striktní DAG bez možnosti cyklu) |
| **Pragmatika nasazení v Kroku B** | Nejrychlejší cesta: stávající `pilot_maraton`, `pilot_robotour` i `LOGGER` fungují bez úprav od prvního dne | Vyšší režie startu, ale nejčistší dlouhodobá separace |

> **Doporučení:** Pro **Krok B** začít architektonicky **Variantou A** — uvnitř `9009` oddělit nezávislé moduly `LocalOdomTracker` (Hodinky #1) a `GlobalLocalizer` (Hodinky #2 + #3) a na ZMQ rovnou publikovat čisté `LOCAL_ODOM` ($T_{\text{odom} \leftarrow \text{base}}$) a `MAP_CORRECTION` ($T_{\text{map} \leftarrow \text{odom}}$), přičemž stávající `SOLUTION` zůstane pro starší piloty jako složený výstup. Jakmile bude potřeba (nebo při přepsání do C++), lze oba moduly bez změny kontraktů kdykoli rozdělit do dvou samostatných binárek podle **Varianty B**.

### 5.3 Uzavření `B6-Q2`: Jak probíhá deskewing v `9224 LIDAR-PROC` bez zpětného cyklu

Pravidlo **„`9224 LIDAR-PROC` NIKDY nečte `9009 FUSION` ani `LOCAL-ODOM`“** má po analýze hodinek ještě hlubší fyzikální opodstatnění:

```mermaid
flowchart LR
    subgraph P1["Pásmo 1: Přímé senzory"]
        RAW["9002 LIDAR\nSHM raw (300 slotů)"]
        DRV["9003 DRIVE\nODM"]
        IMU["9016 GNSS-IMU\n100 Hz gyro/accel"]
        GNSS["9004/9006 GNSS\nRTK + UNIHEADING"]
    end

    subgraph P2A["Pásmo 2a: Krátkodobá geometrie (bez cyklu)"]
        LP["9224 LIDAR-PROC\n1. průchod deskew: ODM + 100 Hz IMU\n(při mismatch lokální 2. průchod z dřív. ICP)\nVýstup: SHM deskewed + SURFACE + LIDAR_ODO"]
    end

    subgraph P2B["Pásmo 2b: Troje hodinky"]
        LO["Hodinky #1: LOCAL-ODOM\nT_odom_base (spojité 50-100 Hz)\n+ detekce slip / mismatch"]
        GL["Hodinky #2+#3: GLOBAL-LOCALIZER\nT_map_odom + enu_anchor + WGS84"]
        SM["9225 SLAM-MAP (opt-in)\n3x3x3 m atlas + loop-closure"]
    end

    RAW --> LP
    DRV --> LP
    IMU --> LP

    LP -->|"LIDAR_ODO + mismatch flag"| LO
    DRV --> LO
    IMU --> LO

    LO -->|"T_odom_base"| GL
    GNSS --> GL
    LP -->|"SHM deskewed"| SM
    LO -->|"T_odom_base"| SM
    SM -->|"loop-closure T_map_odom"| GL
```

1. **Proč nebrat `LOCAL-ODOM` zpět do `9224 LIDAR-PROC`:**
   Do `LOCAL-ODOM` přispívá samotné `LIDAR-ODO`. Pokud by `LIDAR-PROC` bral výsledný `LOCAL-ODOM` zpět pro deskewing dalšího řezu, vznikla by **kladná zpětná vazba** — případná falešná rotace v jednom ICP kroku by zkroutila následující řez a chyba by se lavinovitě zesílila.
2. **Proč stačí přímé `ODM + 100 Hz IMU` na `114 ms` řezu:**
   Na okně jednoho řezu Unitree L2 ($\Delta t \approx 114\text{ ms}$) se na běžném terénu rychlost kol + `100 Hz` gyro shodují se skutečným pohybem s přesností na `1–2 mm`.
3. **Co při prokluzu nebo na eskalátoru (2. průchod uvnitř `LIDAR-PROC`):**
   Pokud má `LIDAR-PROC` po 1. průchodu (`ODM + IMU`) podezření na nesoulad ($\|\vec{v}_{\text{wheel}} - \vec{v}_{\text{lidar\_icp}}\| > \text{práh}$), použije interně **vlastní lokální predikci z předchozího úspěšného scan-to-scan ICP + surové `100 Hz IMU`** pro 2. průchod deskewingu a do `LOCAL-ODOM` rovnou předá příznak `wheel_lidar_mismatch = true` a nízkou důvěryhodnost `ODM`.
   * *Výsledek:* Deskewing přežije i prokluz na ledu nebo jízdu po pohyblivém pásu, a přesto zůstává datový tok **100% acyklický DAG**.

---

## 6. Otevřené otázky k potvrzení (`VS-Q1` až `VS-Q4`)

* **`VS-Q1` (Struktura a název `9009`):** Preferuješ pro **Krok B** jít cestou **Varianty A** (zachovat port `9009` a uvnitř oddělit `LocalOdom` a `GlobalLocalizer` s novými ZMQ výstupy `LOCAL_ODOM` + `MAP_CORRECTION` a kompatibilním `SOLUTION`), nebo rovnou rozdělit na dva samostatné démony dle **Varianty B** (`LOCAL-ODOM` + `GLOBAL-LOCALIZER`)?
* **`VS-Q2` (Kontrakt `LOCAL_ODOM` a bezpečný ZUPT):** Souhlasíš, aby v novém kontraktu mezi `9224 LIDAR-PROC` a `9009` byly od počátku příznaky konzistence (`wheel_lidar_mismatch`, `slip_suspected`, `degenerate_trans`, `degenerate_rot`) a aby ZUPT při nulových krocích kol neblokoval rotaci/posun v případě, že `IMU` + `LIDAR-ODO` shodně hlásí pohyb?
* **`VS-Q3` (Rozsah podpory pohyblivých nosičů pro 1. verzi):** Souhlasíš s tím, že strom transformací $T_{\text{earth} \leftarrow \text{map} \leftarrow \text{odom} \leftarrow \text{base}}$ navrhneme od začátku obecně (včetně podpory `UNANCHORED` startu uvnitř budovy), ale pro první nasazení (`pilot_explore` / `maraton` / `robotour`) ponecháme hranu $T_{\text{earth} \leftarrow \text{map}}$ jako statickou lokální `enu_anchor` (`100–200 m`) a dynamickou platformu typu loď/eskalátor si udržíme pouze jako architektonický invariant bez implementace speciálních námořních filtrů?
* **`VS-Q4` (Start Kroku A2 na datech `2026-10-30`):** Můžeme nyní přejít přímo ke **Kroku A2** — doplnit do `lidar_replay` fúzi `ODM` + `100 Hz gnss-imu` (`08-17-54-rx.bin`) nad reálným datasetem ze dne `2026-10-30` (`logger-08-17-54.dat`, `raw-08-18-10-709.dat`) a změřit přesnost deskewingu i drift `LIDAR-ODO` pod oběma mosty?
