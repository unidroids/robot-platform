# fusion/core_modules/local_odom.py
"""
Hodinky #1 (odom): spojitý lokální stav pohybu robota bez skoků v SE(2)/SE(3).
Funguje od t = 0 s i uvnitř budovy bez GNSS a nikdy nepřijímá skokové opravy z RTK/SLAM.
"""
from __future__ import annotations

import math
import time
from typing import Any, Dict, List


def wrap_pi(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


class LocalOdomTracker:
    """
    Fúzuje čistě relativní přírůstky (ODM, 9016 F9R IMU, 9224 LIDAR-ODO) do spojitého
    lokálního rámce `odom` (+X dopředu při startu, +Y vlevo, +Z nahoru, yaw CCW +).
    """

    def __init__(self) -> None:
        self.x: float = 0.0
        self.y: float = 0.0
        self.z: float = 0.0
        self.roll_rad: float = 0.0
        self.pitch_rad: float = 0.0
        self.yaw_rad: float = 0.0

        self.vx_m_s: float = 0.0
        self.vy_m_s: float = 0.0
        self.wz_rad_s: float = 0.0

        self.cov_diag: List[float] = [0.01, 0.01, 0.01, 0.005, 0.005, 0.005]
        self.wheel_lidar_mismatch: bool = False
        self.slip_suspected: bool = False
        self.degenerate_trans: bool = False
        self.degenerate_rot: bool = False
        self.source: str = "NONE"
        self.ready: bool = False

        self.last_imu_mono: float = -1.0
        self.last_odm_mono: float = -1.0
        self.last_lidar_mono: float = -1.0
        self._last_odm_integ_ts: float = -1.0

        self.last_v_odm: float = 0.0
        self.last_odm_stationary: bool = True
        self._yaw_at_last_lidar: float = 0.0
        self._has_lidar_yaw_ref: bool = False

    def has_fresh_lidar(self, ts_mono: float, max_age_s: float = 0.35) -> bool:
        return self.last_lidar_mono > 0.0 and (ts_mono - self.last_lidar_mono) <= max_age_s

    def update_imu(
        self,
        delta_yaw_cw_deg: float,
        wz_cw_deg_s: float,
        pitch_deg: float = 0.0,
        roll_deg: float = 0.0,
        ts_mono: float = 0.0,
    ) -> None:
        now = ts_mono if ts_mono > 0.0 else time.monotonic()

        # Křížově kontrolovaný ZUPT: při podezření na tlačení/prokluz kola smyčku nebrzdí.
        if self.last_odm_stationary and abs(wz_cw_deg_s) < 1.5 and not self.wheel_lidar_mismatch:
            dyaw_ccw = 0.0
        else:
            dyaw_ccw = -math.radians(delta_yaw_cw_deg)

        self.yaw_rad = wrap_pi(self.yaw_rad + dyaw_ccw)
        self.roll_rad = math.radians(roll_deg)
        self.pitch_rad = math.radians(pitch_deg)
        self.wz_rad_s = -math.radians(wz_cw_deg_s)
        self.last_imu_mono = now
        if self.source == "NONE":
            self.source = "IMU"
        self.ready = True

    def update_odometry(
        self,
        v_axle_m_s: float,
        is_stationary: bool,
        ts_mono: float = 0.0,
    ) -> None:
        now = ts_mono if ts_mono > 0.0 else time.monotonic()
        self.last_v_odm = float(v_axle_m_s)
        self.last_odm_stationary = bool(is_stationary)
        self.last_odm_mono = now

        if self.has_fresh_lidar(now):
            self._last_odm_integ_ts = now
            return

        dt = 0.0
        if self._last_odm_integ_ts > 0.0:
            cdt = now - self._last_odm_integ_ts
            if 0.0 < cdt <= 0.5:
                dt = cdt
        self._last_odm_integ_ts = now

        if not (is_stationary or abs(v_axle_m_s) < 0.020) and dt > 0.0:
            ds = float(v_axle_m_s) * dt
            self.x += ds * math.cos(self.yaw_rad)
            self.y += ds * math.sin(self.yaw_rad)
            self.vx_m_s = float(v_axle_m_s)
        else:
            self.vx_m_s = 0.0
        self.vy_m_s = 0.0
        self.source = "ODM_IMU"
        self.ready = True

    def update_lidar_odo(
        self,
        dx: float,
        dy: float,
        dz: float,
        dyaw: float,
        dt_s: float = 0.114,
        cov_diag: List[float] | None = None,
        degenerate_trans: bool = False,
        degenerate_rot: bool = False,
        wheel_lidar_mismatch: bool = False,
        slip_suspected: bool = False,
        used_f9r_imu: bool = False,
        ts_mono: float = 0.0,
    ) -> None:
        now = ts_mono if ts_mono > 0.0 else time.monotonic()
        self.degenerate_trans = bool(degenerate_trans)
        self.degenerate_rot = bool(degenerate_rot)
        self.wheel_lidar_mismatch = bool(wheel_lidar_mismatch)
        self.slip_suspected = bool(slip_suspected)
        if cov_diag is not None and len(cov_diag) == 6:
            self.cov_diag = [float(v) for v in cov_diag]

        have_fresh_odm = self.last_odm_mono > 0.0 and (now - self.last_odm_mono) <= 0.35
        dx_odm = (self.last_v_odm * dt_s) if (have_fresh_odm and 0.0 < dt_s <= 0.5) else float(dx)

        if self.wheel_lidar_mismatch and not self.degenerate_trans:
            # Kola kloužou nebo je robot přenášen/tlačen -> věříme LiDARu
            eff_dx, eff_dy, eff_dz = float(dx), float(dy), float(dz)
            self.source = "LIDAR_ODO"
        elif self.degenerate_trans:
            # Otevřený prostor bez svislých struktur -> podélná vzdálenost z ODM kol
            eff_dx = dx_odm
            eff_dy = 0.25 * float(dy)
            eff_dz = float(dz)
            self.source = "ODM_HYBRID"
        else:
            eff_dx = (0.65 * float(dx) + 0.35 * dx_odm) if have_fresh_odm else float(dx)
            eff_dy = float(dy)
            eff_dz = float(dz)
            self.source = "LIDAR_ODO+F9R" if used_f9r_imu else "LIDAR_ODO"

        # Orientace: primárně kontinuální F9R IMU, s jemnou korekcí proti ICP při plném omezení rotace.
        have_fresh_imu = self.last_imu_mono > 0.0 and (now - self.last_imu_mono) <= 0.30
        if have_fresh_imu and self._has_lidar_yaw_ref:
            imu_dyaw = wrap_pi(self.yaw_rad - self._yaw_at_last_lidar)
            if not self.degenerate_rot:
                corr = wrap_pi(float(dyaw) - imu_dyaw)
                # Omezit korekci na +/-1.5 deg na krok proti vegetačnímu šumu ICP
                corr = max(-0.026, min(0.026, corr))
                self.yaw_rad = wrap_pi(self.yaw_rad + 0.15 * corr)
        else:
            self.yaw_rad = wrap_pi(self.yaw_rad + float(dyaw))

        self._yaw_at_last_lidar = self.yaw_rad
        self._has_lidar_yaw_ref = True

        cy = math.cos(self.yaw_rad)
        sy = math.sin(self.yaw_rad)
        self.x += cy * eff_dx - sy * eff_dy
        self.y += sy * eff_dx + cy * eff_dy
        self.z += eff_dz

        if 0.01 < dt_s < 0.5:
            self.vx_m_s = eff_dx / dt_s
            self.vy_m_s = eff_dy / dt_s
        self.last_lidar_mono = now
        self._last_odm_integ_ts = now
        self.ready = True

    def get_state_dict(self, ts_mono: float = 0.0) -> Dict[str, Any]:
        now = ts_mono if ts_mono > 0.0 else time.monotonic()
        return {
            "ts_mono": round(now, 4),
            "frame_id": "odom",
            "child_frame_id": "base_link",
            "ready": self.ready,
            "source": self.source,
            "x_m": round(self.x, 4),
            "y_m": round(self.y, 4),
            "z_m": round(self.z, 4),
            "roll_deg": round(math.degrees(self.roll_rad), 2),
            "pitch_deg": round(math.degrees(self.pitch_rad), 2),
            "yaw_deg": round(math.degrees(self.yaw_rad), 3),
            "vx_m_s": round(self.vx_m_s, 3),
            "vy_m_s": round(self.vy_m_s, 3),
            "wz_deg_s": round(math.degrees(self.wz_rad_s), 2),
            "wheel_lidar_mismatch": self.wheel_lidar_mismatch,
            "slip_suspected": self.slip_suspected,
            "degenerate_trans": self.degenerate_trans,
            "degenerate_rot": self.degenerate_rot,
            "cov_diag": [round(v, 5) for v in self.cov_diag],
        }
