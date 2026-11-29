# Archiv původní služby `lidar` (`lidar-v1`)

Toto je archivní kopie původního adresáře [`lidar/`](file:///e:/robotour/robot-platform/lidar) před přepisem na novou architekturu (`SURFACE` 1./2. derivace + `LIDAR-ODO` Point-to-Plane ICP + `AnchorBlockStore` v rámci `9002`).

Původní verze obsahovala:
- port `9002` (`LIDAR` — nízkoúrovňový ovladač a publikace `DISTANCE`),
- port `9222` (`LIDAR-COLLISIONS` — 72 sektorů a CBDR kolizní predikce),
- port `9223` (`LIDAR-TRAVERSABILITY` — `80×80` mřížka sjízdnosti).

Kopie byla vytvořena v rámci Kroku A před implementací nového jádra v `lidar/core/`.
