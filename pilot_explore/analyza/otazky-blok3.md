# Pilot Explore — Architektura 3D mapy sjízdné plochy a otevřené otázky (Blok 3)

Tento dokument navazuje na [otazky-blok2.md](file:///e:/robotour/robot-platform/pilot_explore/otazky-blok2.md) a shrnuje odpovědi na Blok 2, upřesňuje chápání 3D reprezentace sjízdné plochy (včetně „Möbiova pásu“, točitých ramp a náměstí), rozpracovává **motion deskewing** ve službě `9002`, porovnává **čtyři styly globální mapy** směrem k formátu OpenStreetMap / `MAPS` a formuluje závěrečné potvrzovací otázky **Blok 3 (`B3-Q1` až `B3-Q8`)**.

---

## 1. Potvrzené body z Bloku 2 & ověření aktuálního stavu kódu

| Téma | Rozhodnutí / Zjištění | Dopad na další postup |
| :--- | :--- | :--- |
| **Archivace starého `lidar/`** | Původní implementace se přesune/zkopíruje do `_obsolete/lidar-v1/` (konzistentní se stávajícími složkami v [_obsolete](file:///e:/robotour/robot-platform/_obsolete), např. `drive-x`, `gnss-x`, `pilot-x`). Zpětná kompatibilita s `pilot_maraton` se teď neudržuje. | Službu `9002` lze navrhnout čistě pro nový koncept (`SURFACE` + `LIDAR-ODO`) a `pilot_maraton` se na ni adaptuje později. |
| **Rozdělení služeb (`9002` vs. `FUSION`)** | Vše na poloze robota nezávislé (`CORE`, `DISTANCE`, `SURFACE`, `LIDAR-ODO` δ-pohyb + `Deskewing`) patří do nové služby **`9002`**. | `FUSION` zůstává autoritou globální polohy (`LOCAL_WORLD + GeoAnchor`); `9002` drží pouze lokální klouzavé okno. |
| **3D skeny a bloky** | Potvrzen model `Anchor-Relative 3×3×3 m` bloků ukládaných/načítaných podle pozice pro loop-closure. | Sjednocuje kotevní uzly `SE(3)` pro 3D bloky i pro pláty sjízdné plochy (viz kapitola 3). |
| **Sjednocená soustava (`FUSION`)** | Stále existuje `LOCAL_WORLD` v ENU (metry, start `(0, 0, 0)`), ke kterému lze kdykoli připojit/odpojit `GeoAnchor` bez skoku v plánování. | Vyžaduje dělení ENU zón při delších trasách (viz kapitola 4). |
| **Dělení ENU mapy** | Lokální ENU rovinu dělit v řádu **`100 až 200 m`**. | Navržena zóna `200×200 m` s hysterezním přepnutím po `100 m` (kapitola 4). |
| **Raw záznam paketů** | **Ověřeno v kódu:** [raw_logger.hpp](file:///e:/robotour/robot-platform/lidar/raw_logger.hpp) a [lidar_controller.hpp](file:///e:/robotour/robot-platform/lidar/lidar_controller.hpp) již zapisují surové pakety `Point`, `Imu` a `Version` do binárního formátu `L2RAW01` (`/data/robot/lidar/<YYYY-MM-DD>/_raw/raw-<HH-MM-SS-mmm>.dat`) s hlavičkou `LogRecordHeader` (`16 B`, `mono_ts_ns`). | **Nalezená mezera:** [odm_handler.py](file:///e:/robotour/robot-platform/drive/handlers/odm_handler.py#L58-L66) posílá v JSON pouze `"ts"` z MCU hodin hoverboardu, nikoli monotonic čas Jetsonu (`host_mono_ns`) pro přesný offline replay deskewingu (viz `B3-Q4`). |
| **Důležité upřesnění (3D plocha)** | Uzly v globální mapě nemají být zarovnány do pevné `3D` mřížky — vzdálenost `10–50 cm` znamená **rozestup sousedních uzlů podél krajnice / konce sjízdné plochy**, tedy vektorovou aproximaci hranice úsečkami ve 3D a export mapových podkladů včetně hrubosti povrchu (styl OSM/`MAPS`). | Zásadně mění návrh kapitoly 3: místo voxelizace hranic porovnáváme 4 skutečné vektorové / topologické reprezentace. |

> [!WARNING]
> **Zjištěný rozpor v konfiguraci polohy LiDARu (`B3-Q2`):**
> V [lidar_calibration.hpp](file:///e:/robotour/robot-platform/lidar/lidar_calibration.hpp#L25-L30) komentáře uvádějí LiDAR **`22 cm`** před středem otáčení (CoR) a čumák `40 cm` před CoR (`kDefaultMaskFrontX = 0.23f`). Naproti tomu v [lidar-analyza.pdf](file:///e:/robotour/robot-platform/pilot_explore/lidar-analyza.pdf) (str. 11) uvádíte, že LiDAR je **`~40 cm`** před osou poháněných kol přímo nad předním kolečkem. Pro motion deskewing při otáčení je tento rozdíl kritický (viz kapitola 2.3).

---

## 2. Motion Deskewing za jízdy uvnitř služby `9002`

Unitree L2 produkuje `128 000 bodů/s` v řezech po `300 bodech` ([unitree_lidar_protocol.h](file:///e:/robotour/robot-platform/unitree_lidar_sdk/include/unitree_lidar_protocol.h)), což dává:
- **1 řez (`300 bodů`):** $\Delta t_{\text{slice}} \approx 2{,}34\text{ ms}$ (aktivní polovina mířící vpřed na zem cca $1{,}17\text{ ms}$),
- **Půl-otáčka (1 pokrytí půlkoule před robotem):** $\Delta t_{\text{half}} \approx 56{,}8\text{ ms}$ ($\approx 17{,}6\text{ Hz}$),
- **Celá otáčka (`360°` azimuth):** $\Delta t_{\text{full}} \approx 113{,}6\text{ ms}$ ($\approx 8{,}8\text{ Hz}$).

Při rychlosti robota $v = 2{,}0\text{ m/s}$ a úhlové rychlosti $\omega = 60^\circ/\text{s}$ ($1{,}05\text{ rad/s}$) se zkreslení mezi dvěma časovými měřítky dramaticky liší:

### 2.1 Řez (`2,34 ms`) pro 1. a 2. derivaci (`SURFACE` v jednom řezu)
- Za aktivní část řezu ($1{,}17\text{ ms}$) se robot posune o pouhých $2{,}3\text{ mm}$ a pootočí o $0{,}07^\circ$.
- Vnitřní geometrie bodů **uvnitř jednoho řezu** (1. derivace $\Delta z / \Delta s$ a 2. derivace / skok schodu dle [lidar-analyza.pdf](file:///e:/robotour/robot-platform/pilot_explore/lidar-analyza.pdf)) je vůči pohybu robota **prakticky nezkreslená**.
- **Závěr pro řez:** Pro detekci hrany/schodu uvnitř jednoho řezu **nepotřebujeme translační odhad rychlosti**. Stačí pouze okamžitá orientace senzoru z interního IMU Unitree L2 (`quaternion` / `(roll, pitch)` z `LidarImuData`), aby derivace měřila skutečný sklon a výškový skok vůči gravitaci i při předklonu/náklonu robota na rampě.

### 2.2 Akumulace půl-otáčky (`56,8 ms`) / celé otáčky (`113,6 ms`) pro `LIDAR-ODO`, mapu sjízdnosti a 3D bloky
- Za půl-otáčku (`56,8 ms`) ujede robot při $2{,}0\text{ m/s}$ již **$11{,}4\text{ cm}$** (za celou otáčku **$22{,}7\text{ cm}$**) a otočí se o **$3{,}4^\circ$** (což na vzdálenosti $10\text{ m}$ posune zeď o **$59\text{ cm}$**!).
- Bez narovnání bodů (deskewingu) v čase $t_i \in [t_0, t_{\text{ref}}]$ by se hrany kříže rozmazaly na desítky centimetrů a `LIDAR-ODO` ICP by systematicky podceňovalo nebo zkreslovalo pohyb.

### 2.3 Konkrétní dvoustupňová pipeline deskewingu ve službě `9002`

Každý bod $p_i$ v řezu s časem $t_i$ se převádí do společného referenčního času skenu $t_{\text{ref}}$ (konec půl-otáčky / celé otáčky):

1. **Rotační deskewing (čistě z L2 IMU, `≥ 200 Hz`, nezávislý na prokluzu kol):**
   Integrací úhlových rychlostí $(\omega_x, \omega_y, \omega_z)$ z interního IMU L2 mezi $t_i$ a $t_{\text{ref}}$ získáme přesnou relativní rotaci $\Delta R(t_i, t_{\text{ref}}) \in SO(3)$. Toto vyrovná `90 %+` zkreslení vzdálených překážek a vyfiltruje pitching/rolling přes nerovnosti bez jakéhokoli zásahu kol.
2. **Translační deskewing (pasivní odběr skalární rychlosti `ODM` + fallback na konstantní rychlost z `LIDAR-ODO`):**
   - Služba `9002` **nespotřebovává globální polohu**, pouze pasivně odebírá rychlostní vektor v rámu podvozku (případně pouze pokud chce používat kolovou rychlost; jinak fallback).
   - Ze zprávy `ODM` ([odm_handler.py](file:///e:/robotour/robot-platform/drive/handlers/odm_handler.py)) známe dopřednou rychlost osy kol:
     $$v_{\text{axle}} = \frac{v_L + v_R}{2 \cdot 1{,}05}$$
     (včetně empirického kalibračního faktoru $1{,}05$ z minulých testů), a z L2 IMU známe aktuální $\omega_z$.
   - **Kritický efekt páky $L_{\text{lidar}}$ (offset LiDARu před středem otáčení kol):**
     Když robot zatáčí úhlovou rychlostí $\omega_z$, má samotný LiDAR ve svém rámu nejen dopřednou rychlost $v_{\text{axle}}$, ale i **boční tečnou rychlost**:
     $$v_y^{\text{lidar}} = \omega_z \cdot L_{\text{lidar}}$$
     Pokud je $\omega_z = 1{,}5\text{ rad/s}$ a skutečné $L_{\text{lidar}}$ se liší od předpokládaného o $18\text{ cm}$ ($22\text{ cm}$ vs. $40\text{ cm}$), je chyba odhadu boční rychlosti **$27\text{ cm/s}$** (cca $3\text{ cm}$ rozmazání v jednom skenu).
   - **Fallback při výpadku `ODM` (nebo velkém prokluzu):** Konstantní lineární rychlost $\hat{v}_{\text{odo}}$ z posledního kroku `LIDAR-ODO`, přičemž výsledný ICP registrátor v `LIDAR-ODO` provádí tzv. *elastic / continuous-time* doladění $(\hat{v}, \hat{\omega})$ na hranách a rovinách.

```
[L2 Point 300 pts (2.34 ms)] ──► Okamžitá rotace (L2 IMU) ──► 1./2. derivace v řezu (BEZ v_odo) ──► Sjízdnost + Hrana
         │
         ▼
[Akumulace 56.8 / 113.6 ms] ──► Rotační deskew (L2 IMU) + Translační (v_axle z ODM + ω·L_lidar nebo fallback v_odo)
         │
         ▼
[Deskewed 3D Scan (t_ref)] ──► LIDAR-ODO (δSE(3)) + Lokální mapa sjízdnosti + 3×3×3 m Anchor bloky
```

---

## 3. Jak popsat 3D sjízdnou plochu včetně Möbiova pásu a generovat mapu stylu OSM (`MAPS`)

V Bloku 2 jste upřesnil klíčový požadavek:
- Uzly `10–50 cm` od sebe tvoří **vektorizované lomené čáry v 3D prostoru** (např. krajnice/konce sjízdné plochy), nikoli body na pravidelné 3D mřížce.
- Mapa musí umět popsat **překrývající se povrchy v různých výškách** (most a podjezd, patra budovy, točitá příjezdová rampa) a dokonce i neorientovatelné / protočené topologie typu **Möbiův pás** spojený rampou.
- Cílem je dlouhodobě tvořit **mapové podklady ve stylu OpenStreetMap / stávající služby `MAPS`** (cesta = osa + šířka + **hrubost povrchu**; náměstí = uzavřený polygon s případnými vnitřními otvory/ostrůvky).

Níže porovnáváme **4 architektonické styly** globální mapy.

### Styl A: Čistý 3D B-Rep (jen 3D obrysové lomené čáry hranic a otvorů)
- **Princip:** Globální mapa ukládá jen 3D úsečky krajnic (`polylines`), kde se změnila sjízdnost ze sjízdné na nesjízdnou.
- **Kde funguje:** Jednovrstvý park nebo jednoduchý chodník.
- **Kde selže (kriticky):**
  - Na **Möbiově pásu**, spirálové rampě nebo křižovatce most/podjezd se při pohledu shora (`XY`) obrysy překrývají a bez explicitního nosiče plochy **nelze rozhodnout, zda je bod uvnitř nebo vně plochy**, ani na které „straně/vrstvě“ plochy leží.
  - Neřeší lokální díry/ostrůvky bez složitého udržování uzavřenosti smyček pod vlivem šumu a při dodatečném skenování z jiného úhlu.

### Styl B: Přímý 3D NavMesh (trojúhelníková nebo polygonální síť s Half-Edge topologií)
- **Princip:** Sjízdné plochy tvoří síť 3D trojúhelníků/konvexních polygonů propojených hranami (`Half-Edge`), která nepotřebuje globální osu `Z` (umí přímo Möbiův pás i šroubovici).
- **Kde funguje:** Statické mapy (herní enginy, offline export z hotového mračna bodů).
- **Problém pro online robota (`10 Hz`):**
  - Kontinuální inkrementální 3D triangulace a oprava děr/překryvů při mírném driftu odometrie a po uzavření smyčky (loop-closure posun o `10–20 cm`) je numericky křehká — vznikají degenerované úzké trojúhelníky (*slivery*), samokřížení hran a nákladné globální přemeshování při každém kroku PGO.

### Styl C (DOPORUČENÝ): Atlas ukotvených lokálních plátů (*Anchored Surface Atlas*) + Vektorová OSM/`MAPS` vrstva
Tento model vychází z diferenciální geometrie (každá složitá plocha včetně Möbiova pásu nebo spirálové rampy je **lokálně homeomorfní s kusem roviny**):

1. **Vrstva 1 — Online navigace a topologie (Atlas plátů na `SE(3)` kotvách):**
   - Každých cca `2,5–3,0 m` dráhy (nebo při změně výšky/orientace) vzniká **kotevní uzel** $K_i$ s pózou $T_i \in SE(3)$ (stejná kotva může nést i `3×3×3 m` 3D blok pro loop-closure!).
   - Ke každé kotvě $K_i$ je přichycen lokální kompaktní **`2,5D` plát sjízdnosti** (`~6×6 m`, rozlišení `10–15 cm`, v rovině tečné k aktuálnímu povrchu kotvy, ne v globálním `XY`!).
   - **Proč zvládne Möbiův pás, most i spirálovou rampu:**
     - Dva pláty na různých podlažích nebo na protilehlých větvích Möbiova pásu jsou v globálním `SE(3)` odděleny výškou $z$ a/nebo orientací normály $\vec{n}_i$.
     - Propojení v grafu existuje **pouze přes explicitní přechodové hrany (*portály*)** tam, kde robot či navazující sken skutečně plynule přejel ze sousedního plátu (tolerance $\Delta z$, souhlasná normála a plynulá sjízdnost).
     - Podjezd pod mostem a cesta nad mostem mají každá vlastní řetězec kotev a nikdy se topologicky nepropojí, dokud je nespojí příjezdová rampa.
     - Při **loop-closure** se posune pouze póza kotvy $T_i \in SE(3)$ v `Pose Graph` — obsah plátu zůstává v lokálním rámci kotvy a **nemusí se přemeshovat!**

2. **Vrstva 2 — Vektorizace krajnic (`10–50 cm`) a tvorba OSM / `MAPS` podkladů (na pozadí / po dojezdu zóny):**
   - Z řetězců/klastrů lokálních plátů se extrahují hranice přechodu *sjízdná → nesjízdná* a zjednoduší se algoritmem Douglas-Peucker s krokem segmentů **`10–50 cm`** ve 3D.
   - Rozlišují se dva geomorfologické typy podle šířky $W$ souvislé plochy (např. práh $W_{\text{plaza}} = 6\text{ m}$):
     - **Úzká cesta ($W < W_{\text{plaza}}$):** Vytvoří se osa cesty (*medial axis / centerline*), šířka `width_m(s)` v bodech podél osy, 3D obrysové lomené čáry levé a pravé krajnice (`left_boundary_3d`, `right_boundary_3d`), **průměrná a maximální hrubost povrchu** ($\sigma_z$ v cm), a podélný sklon/výškový profil. Přímo rozšiřuje stávající JSON strukturu `edges` v [map_graph.py](file:///e:/robotour/robot-platform/maps/map_graph.py).
     - **Otevřené prostranství / Náměstí ($W \ge W_{\text{plaza}}$):** Vytvoří se uzavřená cesta (`outer` 3D polygon s krokem `10–50 cm`), seznam vnitřních překážek/ostrůvků (`holes`, např. záhon, sloup), vnitřní křižovatkové uzly pro průjezd a atributy povrchu (`roughness_cm`, `surface_class`).

### Styl D: Přímý parametrický pruh (*Ribbon / Corridor*)
- **Princip:** Cesta je popsána osou v 3D + vzdáleností levé a pravé meze $(Y_L, Y_R)$ v každém řezu po `20–50 cm`.
- **Kde funguje:** Skvělé pro lesní cesty, cyklostezky a rychlé řízení podél kříže L2 vrchlíku.
- **Kde selže:** Jakmile robot vjede na náměstí s ostrůvkem uprostřed nebo na T-křižovatku/rozcestí, model $(Y_L, Y_R)$ z jediné osy se láme. Hodí se proto jako *extrakt* pro úzké cesty uvnitř Stylu C, ne jako jediná globální reprezentace.

---

### Srovnávací tabulka stylů globální mapy

| Kritérium | Styl A (3D B-Rep polylines) | Styl B (Přímý 3D NavMesh) | Styl C (Atlas plátů + OSM/MAPS vrstva) | Styl D (Ribbon osa + $Y_L/Y_R$) |
| :--- | :---: | :---: | :---: | :---: |
| **Most + podjezd / Patra** | Špatné (nejasné uvnitř/vně) | Výborné | **Výborné** (portály jen přes rampy) | Dobré (s $Z$ osou) |
| **Točitá rampa & Möbiův pás** | Selhává | Výborné teoreticky | **Výborné** (každý plát má vlastní lokální rámec) | Dobré |
| **Náměstí s ostrůvky (díry)** | Obtížné spojování smyček | Dobré | **Výborné** (`outer` + `holes`) | Selhává |
| **Odolnost vůči Loop-Closure** | Špatná (nutné řezat úsečky) | Špatná (remesh celé sítě) | **Výborná** (posunou se jen $T_i$ kotvy) | Střední |
| **Export do OSM / `MAPS` + hrubost** | Pouze obrysy, chybí osa cesty | Složitá konverze na cesty | **Přirozený 1:1** (cesty + náměstí + $\sigma_z$) | Jen pro cesty |
| **Náročnost na CPU Jetson Orin** | Nízká | Vysoká / křehká | **Nízká online + pozadí pro vektorizaci** | Velmi nízká |

```mermaid
flowchart LR
    P["Lokální 2.5D pláty na SE(3) kotvách (K_i, 2.5–3 m)"] --> G["Topologický graf portálů (rampy, mosty, patra, smyčky)"]
    P --> V["Vektorizace hranic (krok 10–50 cm ve 3D) + Hrubost σ_z"]
    V --> R{"Šířka plochy W"}
    R -->|"W < 6 m"| C["OSM/MAPS Edge: osa + width_m + left/right_boundary_3d + roughness_cm"]
    R -->|"W >= 6 m"| N["OSM/MAPS Area: outer polygon + holes[] + routing uzly + roughness_cm"]
```

### Ukázka rozšířeného výstupu kompatibilního s `MAPS` (`defaut_map.json` / `map_graph.py`)

Stávající schéma v [map_graph.py](file:///e:/robotour/robot-platform/maps/map_graph.py) již zná `nodes`, `edges` (`from`, `to`, `width_m`, `offset_m`, `length_m`, `coords`) a transformaci `enu_to_wgs84`. Navrhované rozšíření pro 3D/Explore přidává `z_m`, 3D hranice, `roughness_cm` a sekci `areas` pro náměstí:

```json
{
  "metadata": { "version": "2.0", "origin_enu": { "lat": 50.0, "lon": 14.0, "alt": 250.0 } },
  "nodes": [
    { "id": "n1", "x": 12.4, "y": 4.1, "z": 0.0, "lat": 50.000036, "lon": 14.000173, "kind": "junction" }
  ],
  "edges": [
    {
      "id": "e1", "from": "n1", "to": "n2", "layer": 0,
      "width_m": 2.4, "length_m": 18.5,
      "surface": { "roughness_cm": 1.8, "roughness_max_cm": 3.4, "class": "asphalt_or_pavement", "max_slope_deg": 6.2 },
      "coords_3d": [[12.4, 4.1, 0.0], [18.0, 5.2, 0.4]],
      "left_boundary_3d": [[12.1, 5.3, 0.0], [12.5, 5.4, 0.02]],
      "right_boundary_3d": [[12.7, 2.9, 0.0], [13.1, 3.0, 0.01]]
    }
  ],
  "areas": [
    {
      "id": "plaza_1", "layer": 0,
      "surface": { "roughness_cm": 2.5, "class": "cobblestone" },
      "outer_3d": [[...], [...]],
      "holes_3d": [[[...], [...]]]
    }
  ]
}
```

---

## 4. Dělení lokálních ENU map každých `100 až 200 metrů`

V Bloku 2 jste navrhl dělit lokální ENU rovinu po `100 až 200 m`. Geodetická kontrola zakřivení Země ($R_\oplus \approx 6\,371\text{ km}$) dává:
- Na vzdálenosti $d = 100\text{ m}$: vertikální pokles tečné roviny $\Delta z \approx -\frac{d^2}{2 R_\oplus} = -0{,}78\text{ mm}$, konvergence poledníků $< 0{,}001^\circ$.
- Na vzdálenosti $d = 200\text{ m}$: $\Delta z \approx -3{,}1\text{ mm}$, konvergence poledníků $\approx 0{,}002^\circ$.
- Na $d = 1000\text{ m}$: $\Delta z \approx -78{,}5\text{ mm}$ (téměř `8 cm` systematické odchylky výšky!).

**Doporučené rozdělení na zóny (`Tile / Zone`) s hysterezí:**
- Každá lokální zóna používá vlastní přesně ukotvenou tečnou rovinu **ENU zóny** (velikost **`200 × 200 m`**, tedy max poloměr ~`141 m` od středu, $\Delta z < 1{,}6\text{ mm}$).
- Jakmile robot urazí více než **`100 m`** od počátku aktivní zóny (nebo opustí její jádro `100×100 m`), založí se nová navazující zóna se středem v aktuální póze robota (`Zone_k+1`), stará zóna se archivuje na disk (včetně jejích `3×3×3 m` bloků a vektorizovaných OSM hranic) a mezi `Zone_k` a `Zone_k+1` zůstane přesná transformace $T_{\text{zone}, k \to k+1} \in SE(3)$ (a pokud existuje GNSS, společný WGS-84 `GeoAnchor`).
- **Hystereze (`100 m` vs. `140 m`):** Zabraňuje neustálému přepínání tam a zpět (*ping-pong*), pokud robot manévruje přímo na hranici zóny.

---

## 5. Doplněné nejasné body a otevřené otázky — Blok 3

Prosím o potvrzení nebo upřesnění těchto 8 bodů před zahájením implementace:

### `B3-Q1`: Způsob zálohy původního `lidar/` před přepisem
Souhlasíte se zkopírováním stávajícího adresáře `lidar/` do `_obsolete/lidar-v1/` (včetně případného ponechání zmínky v `README`, proč je archivován), přičemž nová architektura se začne vyvíjet přímo v `lidar/` bez nutnosti držet staré topic formáty pro `pilot_maraton`?

### `B3-Q2`: Rozpor polohy LiDARu ($L_{\text{lidar}}$: `22 cm` vs. `40 cm`) a kalibrace k `server/calibration.dat`
V [lidar_calibration.hpp](file:///e:/robotour/robot-platform/lidar/lidar_calibration.hpp#L25-L30) se v komentářích uvádí LiDAR **`22 cm`** před středem otáčení (CoR) a čumák `40 cm` před CoR, kdežto v [lidar-analyza.pdf](file:///e:/robotour/robot-platform/pilot_explore/lidar-analyza.pdf) (str. 11) píšete **`~40 cm`** před osou kol přímo nad předním kolečkem (v [calibration.dat](file:///e:/robotour/robot-platform/server/calibration.dat) je jen výška `0.958 m` a sklon $\beta \approx 44{,}5^\circ$, nikoli podélný offset od nápravy kol).
- **Jaká je skutečná fyzická vzdálenost optického středu L2 od osy poháněných kol (`x_lidar_from_axle`) a šířka/délka podvozku pro samomasku?** Potřebujeme ji přesně pro výpočet boční rychlosti $\omega_z \cdot L_{\text{lidar}}$ při deskewingu v zatáčkách.

### `B3-Q3`: Zdroj translační rychlosti pro deskewing ve službě `9002`
Pro deskewing `56,8 ms` / `113,6 ms` skenů navrhujeme: **rotace vždy z interního IMU L2**, **translace primárně z `ODM` rychlosti kol (`v_axle / 1.05`) + $\omega_z \cdot L_{\text{lidar}}$**, a při detekci prokluzu nebo výpadku `ODM` automatický fallback na `LIDAR-ODO` predikci.
- Souhlasíte s tím, že služba `9002` bude pasivně poslouchat `ODM` (`ipc:///tmp/robot-drive`) čistě kvůli okamžité rychlosti pro deskewing (bez ukládání globální polohy), nebo má `9002` zůstat od `ODM` úplně izolovaná a používat pro deskewing čistě predikci rychlosti z předchozího `LIDAR-ODO` kroku + L2 IMU?

### `B3-Q4`: Přidání `host_mono_ns` do `ODM` pro synchronizovaný offline replay (`L2RAW01`)
Nyní `L2RAW01` loguje Jetson čas `mono_ts_ns`, ale [odm_handler.py](file:///e:/robotour/robot-platform/drive/handlers/odm_handler.py#L58-L66) posílá jen `"ts"` z hodin MCU hoverboardu.
- Souhlasíte s přidáním pole `"host_mono_ns": time.monotonic_ns()` do `ODM` zpráv (zpětně neškodné pro stávající konzumenty) a případně se záznamem `ODM` zpráv během testů, abychom mohli `9002` a deskewing ladit 100% reprodukovatelně ze záznamů (`replay`) v kanceláři?

### `B3-Q5`: Výběr stylu globální mapy a rozdělení odpovědnosti (`ATLAS` vs. `MAPS` vs. `pilot_explore`)
Pokud vybereme **Styl C (Atlas ukotvených lokálních plátů + vektorová OSM/`MAPS` vrstva)**:
- Kde má běžet online `Atlas` a vektorizace (`explore_map`)? Navrhujeme:
  1. `9002` (`lidar`) publikuje jen **okamžité lokální výstupy** (deskewed body, `SURFACE` segmenty s hrubostí $\sigma_z$, `LIDAR-ODO` $\delta SE(3)$).
  2. `FUSION` drží globální `Pose Graph` kotev $K_i$ (`SE(3)`), loop-closure a správu ENU zón (`200×200 m`, přepnutí po `100 m`).
  3. Samostatná komponenta (uvnitř `pilot_explore` nebo nová služba/modul `explore_map` + rozšíření `MAPS` `9040`) drží `Atlas` plátů na kotvách $K_i$, plánuje průzkum neprozkoumaných hranic (*frontier exploration*) a na pozadí / po ujetí úseku generuje vektorové OSM/`MAPS` cesty a náměstí.
- Vyhovuje toto rozdělení, nebo chcete `Atlas` mít přímo uvnitř `MAPS` (`9040`)?

### `B3-Q6`: Parametry OSM/`MAPS` vektorizace (práh náměstí a hrubost povrchu)
Pro převod Atlasu do mapy navrhujeme:
- Krok lomených čar krajnic: **`10–50 cm`** (adaptivně podle zakřivení — hustší `10 cm` v zatáčkách a na rozích, až `50 cm` na rovince).
- Práh šířky pro rozlišení *Cesta vs. Náměstí*: **$W_{\text{plaza}} = 6{,}0\text{ m}$** (při souvislé šířce $\ge 6\text{ m}$ v délce alespoň `6 m` přepnout na `Area` s `outer` + `holes`).
- Klasifikace hrubosti povrchu (pro budoucí volbu rychlosti v Maratonu i Explore):
  - `smooth` ($\sigma_z < 1{,}5\text{ cm}$ — asfalt, hladká dlažba),
  - `medium` ($1{,}5 \le \sigma_z < 3{,}5\text{ cm}$ — kostky, uježděná hlína),
  - `rough` ($3{,}5 \le \sigma_z \le 7{,}0\text{ cm}$ — hrubá tráva, kamení),
  - `untraversable` ($\sigma_z > 7{,}0\text{ cm}$ nebo schod $> 4{,}0\text{ cm}$ nebo sklon $> 18^\circ$).
- Odpovídají tato čísla vašim představám?

### `B3-Q7`: Dynamické překážky (člověk, pes, auto) vs. statická mapa pro loop-closure a OSM
Když kolem jedoucího robota projde člověk nebo pes (v prvním řezu je tam překážka, za `1 s` už ne):
- Do **krátkodobého řízení (`pilot`)** musí dynamická překážka vstoupit okamžitě.
- Do **`3×3×3 m` bloků (pro loop-closure)** a do **vektorové `MAPS` mapy** se ale nesmí „vypálit“ duch jdoucího chodce natrvalo.
- Souhlasíte s jednoduchým pravidlem pro *Atlas & 3D bloky*: **hit/miss (raycast / časový útlum)**, kdy buňka/bod v lokálním plátu vyžaduje potvrzení z $\ge 2$ průchodů vrchlíku (cca `150 ms`) pro zápis trvalé statické překážky a může být následně „vyčištěna“ volným průchodem paprsku skrz?

### `B3-Q8`: Potvrzení postupu implementace (Krok A — replay & experimentální jádro bez zásahu do ostré jízdy)
Po uzavření Bloku 3 navrhujeme začít **Krokem A**:
1. Zazálohovat `lidar/` do `_obsolete/lidar-v1/`.
2. Doplnit `host_mono_ns` do `odm_handler.py` a ověřit na existujícím / novém krátkém raw záznamu `L2RAW01`.
3. Napsat čistou knihovnu/nástroj pro **deskewing + intra-slice `SURFACE` (1./2. derivace) + `LIDAR-ODO` ICP** a změřit jeho reálný drift (cíl $< 20\text{ cm} / 50\text{ m}$) na datech z budovy a dvora ještě před napojením do ostrého řízení.

Můžeme po zodpovězení otázek výše odstartovat Krok A?
