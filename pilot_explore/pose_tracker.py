# pilot_explore/pose_tracker.py
"""
Lokální sledování pózy pro `pilot_explore` v pravotočivém lokálním rámci FLU:
- Počátek (0, 0, yaw=0) se ukotví na první příchozí zprávu při startu mise.
- Primární zdroj: 9009 FUSION -> topic `LOCAL_ODOM` (běží i bez GNSS v budově).
- Záložní zdroj: 9224 LIDAR-PROC -> topic `LIDAR_ODO` (při výpadku `LOCAL_ODOM`).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Dict, Optional


def wrap_pi(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class ExplorePose:
    x_m: float = 0.0
    y_m: float = 0.0
    z_m: float = 0.0
    yaw_rad: float = 0.0          # CCW +, +X vpřed při startu, +Y vlevo
    pitch_deg: float = 0.0
    roll_deg: float = 0.0
    vx_m_s: float = 0.0
    wz_rad_s: float = 0.0
    source: str = "NONE"
    degenerate_trans: bool = False
    degenerate_rot: bool = False
    wheel_lidar_mismatch: bool = False
    slip_suspected: bool = False
    rmse_m: float = 0.0
    inlier_ratio: float = 0.0
    solve_ms: float = 0.0
    ts_mono: float = -1.0
    valid: bool = False


class ExplorePoseTracker:
    """
    Transformuje surové `odom` souřadnice (`LOCAL_ODOM` / `LIDAR_ODO`) vůči startovní póze
    mise tak, aby robot vždy začínal na `(0.0, 0.0)` s `yaw = 0.0 rad`.
    """

    def __init__(self) -> None:
        self.pose = ExplorePose()
        self._has_local_origin = False
        self._origin_local_x = 0.0
        self._origin_local_y = 0.0
        self._origin_local_yaw = 0.0

        self._has_lidar_origin = False
        self._origin_lidar_x = 0.0
        self._origin_lidar_y = 0.0
        self._origin_lidar_yaw = 0.0

        self._last_local_ts = -1.0
        self._last_lidar_ts = -1.0
        self._prev_x = 0.0
        self._prev_y = 0.0
        self._has_prev_pos = False
        self.traveled_m: float = 0.0

    def reset(self) -> None:
        self.pose = ExplorePose()
        self._has_local_origin = False
        self._origin_local_x = 0.0
        self._origin_local_y = 0.0
        self._origin_local_yaw = 0.0

        self._has_lidar_origin = False
        self._origin_lidar_x = 0.0
        self._origin_lidar_y = 0.0
        self._origin_lidar_yaw = 0.0

        self._last_local_ts = -1.0
        self._last_lidar_ts = -1.0
        self._prev_x = 0.0
        self._prev_y = 0.0
        self._has_prev_pos = False
        self.traveled_m = 0.0

    @staticmethod
    def _transform_relative(
        x_raw: float,
        y_raw: float,
        yaw_raw: float,
        x0: float,
        y0: float,
        yaw0: float,
    ) -> tuple[float, float, float]:
        dx = x_raw - x0
        dy = y_raw - y0
        c0 = math.cos(yaw0)
        s0 = math.sin(yaw0)
        # T0^-1 * T_raw v SE(2)
        rx = c0 * dx + s0 * dy
        ry = -s0 * dx + c0 * dy
        ryaw = wrap_pi(yaw_raw - yaw0)
        return rx, ry, ryaw

    def _accumulate_distance(self, nx: float, ny: float) -> None:
        if not self._has_prev_pos:
            self._has_prev_pos = True
            self._prev_x = nx
            self._prev_y = ny
            return
        step = math.hypot(nx - self._prev_x, ny - self._prev_y)
        if step >= 2.0:
            # Přeskok / reset pózy -> jen překotvíme referenční bod bez přičtení
            self._prev_x = nx
            self._prev_y = ny
        elif step >= 0.03:
            self.traveled_m += step
            self._prev_x = nx
            self._prev_y = ny

    def update_local_odom(self, msg: Dict[str, Any], now: Optional[float] = None) -> None:
        """Zpracuje zprávu `LOCAL_ODOM` z 9009 FUSION."""
        if not msg.get("ready", True):
            return
        t = now if now is not None else time.monotonic()
        rx_raw = float(msg.get("x_m", 0.0))
        ry_raw = float(msg.get("y_m", 0.0))
        ryaw_raw = math.radians(float(msg.get("yaw_deg", 0.0)))

        if not self._has_local_origin:
            self._origin_local_x = rx_raw
            self._origin_local_y = ry_raw
            self._origin_local_yaw = ryaw_raw
            self._has_local_origin = True

        x, y, yaw = self._transform_relative(
            rx_raw,
            ry_raw,
            ryaw_raw,
            self._origin_local_x,
            self._origin_local_y,
            self._origin_local_yaw,
        )
        self._accumulate_distance(x, y)
        self._last_local_ts = t

        self.pose.x_m = x
        self.pose.y_m = y
        self.pose.z_m = float(msg.get("z_m", self.pose.z_m))
        self.pose.yaw_rad = yaw
        self.pose.pitch_deg = float(msg.get("pitch_deg", self.pose.pitch_deg))
        self.pose.roll_deg = float(msg.get("roll_deg", self.pose.roll_deg))
        self.pose.vx_m_s = float(msg.get("vx_m_s", 0.0))
        self.pose.wz_rad_s = math.radians(float(msg.get("wz_deg_s", 0.0)))
        self.pose.source = str(msg.get("source", "LOCAL_ODOM"))
        self.pose.degenerate_trans = bool(msg.get("degenerate_trans", False))
        self.pose.degenerate_rot = bool(msg.get("degenerate_rot", False))
        self.pose.wheel_lidar_mismatch = bool(msg.get("wheel_lidar_mismatch", False))
        self.pose.slip_suspected = bool(msg.get("slip_suspected", False))
        self.pose.ts_mono = t
        self.pose.valid = True

    def update_lidar_odo(self, msg: Dict[str, Any], now: Optional[float] = None) -> None:
        """
        Zpracuje zprávu `LIDAR_ODO` z 9224 LIDAR-PROC.
        Ukládá diagnostiku ICP a slouží jako záložní póza, pokud `LOCAL_ODOM` není čerstvé.
        """
        t = now if now is not None else time.monotonic()
        self._last_lidar_ts = t
        self.pose.rmse_m = float(msg.get("rmse_m", self.pose.rmse_m))
        self.pose.inlier_ratio = float(msg.get("inlier_ratio", self.pose.inlier_ratio))
        self.pose.solve_ms = float(msg.get("solve_ms", self.pose.solve_ms))

        rx_raw = float(msg.get("pose_x", 0.0))
        ry_raw = float(msg.get("pose_y", 0.0))
        ryaw_raw = float(msg.get("pose_yaw", 0.0))

        if not self._has_lidar_origin:
            self._origin_lidar_x = rx_raw
            self._origin_lidar_y = ry_raw
            self._origin_lidar_yaw = ryaw_raw
            self._has_lidar_origin = True

        local_fresh = self._last_local_ts > 0.0 and (t - self._last_local_ts) <= 0.6
        if local_fresh:
            return

        x, y, yaw = self._transform_relative(
            rx_raw,
            ry_raw,
            ryaw_raw,
            self._origin_lidar_x,
            self._origin_lidar_y,
            self._origin_lidar_yaw,
        )
        self._accumulate_distance(x, y)

        self.pose.x_m = x
        self.pose.y_m = y
        self.pose.yaw_rad = yaw
        self.pose.vx_m_s = float(msg.get("v_lidar", 0.0))
        dt_s = float(msg.get("dt_s", 0.114))
        dyaw = float(msg.get("dyaw", 0.0))
        self.pose.wz_rad_s = (dyaw / dt_s) if dt_s > 0.01 else 0.0
        self.pose.source = "LIDAR_ODO_FALLBACK"
        self.pose.degenerate_trans = bool(msg.get("degenerate_trans", False))
        self.pose.degenerate_rot = bool(msg.get("degenerate_rot", False))
        self.pose.wheel_lidar_mismatch = bool(msg.get("wheel_lidar_mismatch", False))
        self.pose.slip_suspected = bool(msg.get("slip_suspected", False))
        self.pose.ts_mono = t
        self.pose.valid = True

    def is_fresh(self, now: Optional[float] = None, max_age_s: float = 0.6) -> bool:
        if not self.pose.valid or self.pose.ts_mono < 0.0:
            return False
        t = now if now is not None else time.monotonic()
        return (t - self.pose.ts_mono) <= max_age_s

    def distance_from_start_m(self) -> float:
        return math.hypot(self.pose.x_m, self.pose.y_m)
