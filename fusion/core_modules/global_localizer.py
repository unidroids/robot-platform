# fusion/core_modules/global_localizer.py
"""
Hodinky #2 + #3 (map & earth/WGS84): korekční transformace T_{map <- odom} a lokální ENU kotva.
Veškeré skoky RTK nebo loop-closure SLAMu mění výhradně T_{map <- odom};
nikdy nepřepisují spojitý lokální rámec `odom`.
"""
from __future__ import annotations

import math
import time
from typing import Any, Dict, Optional, Tuple

try:
    from .geo_math import norm_deg
    from .local_odom import wrap_pi
except (ImportError, ValueError):
    from core_modules.geo_math import norm_deg
    from core_modules.local_odom import wrap_pi


class GlobalLocalizer:
    """
    Spravuje transformaci T_{map <- odom} (tx_m, ty_m, yaw_map_odom_rad) a lokální
    tečnou rovinu ENU nad WGS84 (`anchored == False` uvnitř budovy bez GNSS -> `UNANCHORED`).
    """

    def __init__(self) -> None:
        self.anchored: bool = False
        self.anchor_lat: float = 0.0
        self.anchor_lon: float = 0.0

        self.tx_m: float = 0.0
        self.ty_m: float = 0.0
        self.yaw_map_odom_rad: float = 0.0
        self.hAcc_m: float = 100.0
        self.source: str = "UNANCHORED"
        self.last_correction_ts: float = 0.0
        self.correction_count: int = 0
        self.last_jump_m: float = 0.0

    def latlon_to_enu(self, lat: float, lon: float) -> Tuple[float, float]:
        if not self.anchored or lat == 0.0 or lon == 0.0:
            return 0.0, 0.0
        m_per_deg_lat = 111139.0
        m_per_deg_lon = 111139.0 * max(1e-6, math.cos(math.radians(self.anchor_lat)))
        east_m = (lon - self.anchor_lon) * m_per_deg_lon
        north_m = (lat - self.anchor_lat) * m_per_deg_lat
        return east_m, north_m

    def enu_to_latlon(self, east_m: float, north_m: float) -> Tuple[float, float]:
        if not self.anchored:
            return 0.0, 0.0
        m_per_deg_lat = 111139.0
        m_per_deg_lon = 111139.0 * max(1e-6, math.cos(math.radians(self.anchor_lat)))
        lat = self.anchor_lat + north_m / m_per_deg_lat
        lon = self.anchor_lon + east_m / m_per_deg_lon
        return lat, lon

    def odom_to_map_enu(
        self, odom_x: float, odom_y: float, odom_yaw_rad: float
    ) -> Tuple[float, float, float]:
        """Vrátí (east_or_map_x, north_or_map_y, heading_deg)."""
        c = math.cos(self.yaw_map_odom_rad)
        s = math.sin(self.yaw_map_odom_rad)
        map_x = self.tx_m + c * odom_x - s * odom_y
        map_y = self.ty_m + s * odom_x + c * odom_y
        enu_theta_rad = wrap_pi(self.yaw_map_odom_rad + odom_yaw_rad)
        heading_deg = norm_deg(90.0 - math.degrees(enu_theta_rad))
        return map_x, map_y, heading_deg

    def project_to_wgs84(
        self, odom_x: float, odom_y: float, odom_yaw_rad: float
    ) -> Optional[Tuple[float, float, float]]:
        if not self.anchored:
            return None
        east_m, north_m, heading_deg = self.odom_to_map_enu(odom_x, odom_y, odom_yaw_rad)
        lat, lon = self.enu_to_latlon(east_m, north_m)
        return lat, lon, heading_deg

    def update_rtk_anchor(
        self,
        lat: float,
        lon: float,
        heading_deg: float,
        heading_valid: bool,
        hAcc_m: float,
        is_rtk: bool,
        odom_x: float,
        odom_y: float,
        odom_yaw_rad: float,
        ts_mono: float = 0.0,
    ) -> None:
        if not is_rtk or lat == 0.0 or lon == 0.0:
            return
        now = ts_mono if ts_mono > 0.0 else time.monotonic()

        if not self.anchored:
            self.anchor_lat = float(lat)
            self.anchor_lon = float(lon)
            self.anchored = True

        prev_x, prev_y, _ = self.odom_to_map_enu(odom_x, odom_y, odom_yaw_rad)
        east_rtk, north_rtk = self.latlon_to_enu(float(lat), float(lon))

        if heading_valid:
            enu_theta_rtk = wrap_pi(math.radians(90.0 - float(heading_deg)))
            self.yaw_map_odom_rad = wrap_pi(enu_theta_rtk - odom_yaw_rad)

        c = math.cos(self.yaw_map_odom_rad)
        s = math.sin(self.yaw_map_odom_rad)
        self.tx_m = east_rtk - (c * odom_x - s * odom_y)
        self.ty_m = north_rtk - (s * odom_x + c * odom_y)

        if self.correction_count > 0:
            self.last_jump_m = math.hypot(east_rtk - prev_x, north_rtk - prev_y)
        else:
            self.last_jump_m = 0.0

        self.hAcc_m = float(hAcc_m)
        self.source = "RTK"
        self.last_correction_ts = now
        self.correction_count += 1

    def apply_map_correction(
        self,
        tx_m: float,
        ty_m: float,
        yaw_map_odom_rad: float,
        hAcc_m: float = 0.15,
        source: str = "SLAM_MAP",
        ts_mono: float = 0.0,
    ) -> None:
        now = ts_mono if ts_mono > 0.0 else time.monotonic()
        self.last_jump_m = math.hypot(tx_m - self.tx_m, ty_m - self.ty_m)
        self.tx_m = float(tx_m)
        self.ty_m = float(ty_m)
        self.yaw_map_odom_rad = wrap_pi(float(yaw_map_odom_rad))
        self.hAcc_m = float(hAcc_m)
        self.source = source
        self.last_correction_ts = now
        self.correction_count += 1

    def get_map_correction_dict(
        self,
        odom_x: float = 0.0,
        odom_y: float = 0.0,
        odom_yaw_rad: float = 0.0,
        ts_mono: float = 0.0,
    ) -> Dict[str, Any]:
        now = ts_mono if ts_mono > 0.0 else time.monotonic()
        map_x, map_y, hdg = self.odom_to_map_enu(odom_x, odom_y, odom_yaw_rad)
        wgs = self.project_to_wgs84(odom_x, odom_y, odom_yaw_rad)
        return {
            "ts_mono": round(now, 4),
            "frame_id": "map",
            "child_frame_id": "odom",
            "anchored": self.anchored,
            "anchor_lat": self.anchor_lat,
            "anchor_lon": self.anchor_lon,
            "source": self.source,
            "tx_m": round(self.tx_m, 4),
            "ty_m": round(self.ty_m, 4),
            "yaw_map_odom_deg": round(math.degrees(self.yaw_map_odom_rad), 3),
            "map_x_m": round(map_x, 4),
            "map_y_m": round(map_y, 4),
            "map_heading_deg": round(hdg, 2),
            "lat": wgs[0] if wgs else 0.0,
            "lon": wgs[1] if wgs else 0.0,
            "hAcc_m": round(self.hAcc_m, 4),
            "last_jump_m": round(self.last_jump_m, 4),
            "correction_count": self.correction_count,
        }
