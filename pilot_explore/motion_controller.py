# pilot_explore/motion_controller.py
"""
10Hz pohybový regulátor (mini-DWA s orientovaným obdélníkem 70 × 75 cm)
a stavový automat `nav_state` pro `pilot_explore`.

Pravotočivý lokální souřadný systém FLU:
- +X vpřed při startu, +Y vlevo, `yaw_rad` proti směru hodinových ručiček (CCW +).
- Diferenciální řízení: kladné zatočení `omega > 0` (vlevo) -> pravé kolo rychlejší než levé.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

try:
    from .footprint import RobotFootprint
    from .frontier_planner import FrontierTarget
    from .grid_map import PlanningGrid
    from .pose_tracker import ExplorePose, wrap_pi
except (ImportError, ValueError):
    from footprint import RobotFootprint
    from frontier_planner import FrontierTarget
    from grid_map import PlanningGrid
    from pose_tracker import ExplorePose, wrap_pi


NAV_IDLE = "IDLE"
NAV_INIT_SCAN = "INIT_SCAN"
NAV_EXPLORING = "EXPLORING"
NAV_BOUNDARY_SCAN = "BOUNDARY_SCAN"
NAV_AVOIDING = "AVOIDING"
NAV_BLOCKED = "BLOCKED"
NAV_RETURNING_HOME = "RETURNING_HOME"
NAV_FINISHED = "FINISHED"


@dataclass
class ControlOutput:
    left_cms: float
    right_cms: float
    target_v_cms: float
    nav_state: str
    nav_info: str
    event: str = ""  # "", "FINISHED", "BLACKLIST_TARGET", "FORCE_REPLAN"


class ExploreMotionController:
    STOP_DISTANCE_M = 0.15
    SLOW_DISTANCE_M = 1.05
    OBSTACLE_WAIT_S = 15.0
    REPLAN_GRACE_S = 1.8
    INPLACE_TURN_RAD = math.radians(52.0)

    def __init__(
        self,
        radius_m: float = 50.0,
        max_speed_cms: float = 85.0,
        max_pwm: int = 160,
        wheelbase_mm: float = 530.0,
        scan_on_start: bool = True,
    ) -> None:
        self.radius_m = float(radius_m)
        self.max_speed_cms = min(float(max_speed_cms), 160.0)
        self.max_pwm = int(max_pwm)
        self.wheelbase_mm = float(wheelbase_mm)
        self.scan_on_start = bool(scan_on_start)

        self.footprint = RobotFootprint()

        self.nav_state = NAV_IDLE
        self.nav_info = ""

        # Stav úvodní 360° otočky
        self._init_accum_yaw_rad = 0.0
        self._init_prev_yaw_rad: Optional[float] = None

        # Sledování cíle & boundary scan
        self._dwell_start_ts: Optional[float] = None
        self._dwell_target_xy: Optional[Tuple[float, float]] = None
        self._no_target_since_ts: Optional[float] = None
        self._no_frontiers_since_ts: Optional[float] = None

        # Čekání na uvolnění cesty / zablokovaný stav / směr otáčení
        self._wait_blocked_since_ts: Optional[float] = None
        self._wait_replan_requested: bool = False
        self._blocked_return_state: str = NAV_EXPLORING
        self._blocked_last_replan_ts: float = -1e9
        self._turn_dir_lock: Optional[float] = None

        # Omezení zrychlení
        self._last_v_cms = 0.0
        self._last_w_cms = 0.0
        self.max_fwd_accel_step = 15.0
        self.max_brk_accel_step = 35.0
        self.max_ang_accel_step = 25.0
        self.max_centrifugal_accel = 0.45

    def start(self) -> None:
        self._init_accum_yaw_rad = 0.0
        self._init_prev_yaw_rad = None
        self._dwell_start_ts = None
        self._dwell_target_xy = None
        self._no_target_since_ts = None
        self._no_frontiers_since_ts = None
        self._wait_blocked_since_ts = None
        self._wait_replan_requested = False
        self._blocked_return_state = NAV_EXPLORING
        self._blocked_last_replan_ts = -1e9
        self._turn_dir_lock = None
        self._last_v_cms = 0.0
        self._last_w_cms = 0.0
        if self.scan_on_start:
            self.nav_state = NAV_INIT_SCAN
            self.nav_info = "Úvodní 360° sken okolí"
        else:
            self.nav_state = NAV_EXPLORING
            self.nav_info = "Hledám první frontier"

    def request_return_home(self) -> None:
        if self.nav_state not in (NAV_IDLE, NAV_FINISHED):
            self.nav_state = NAV_RETURNING_HOME
            self.nav_info = "Návrat na start (0, 0)"
            self._wait_blocked_since_ts = None
            self._wait_replan_requested = False
            self._turn_dir_lock = None
            self._no_frontiers_since_ts = None
            self._dwell_start_ts = None

    def reset_velocity_ramp(self) -> None:
        self._last_v_cms = 0.0
        self._last_w_cms = 0.0

    def _reset_block_wait(self) -> None:
        self._wait_blocked_since_ts = None
        self._wait_replan_requested = False

    def _diff_to_wheels(self, v_fwd_cms: float, omega_rad_s: float) -> Tuple[float, float]:
        """Převede dopřednou rychlost [cm/s] a CCW úhlovou rychlost [rad/s] na kola (levé, pravé)."""
        half_track_cm = 0.5 * (self.wheelbase_mm / 10.0)
        dw_cms = omega_rad_s * half_track_cm
        left = v_fwd_cms - dw_cms
        right = v_fwd_cms + dw_cms
        return left, right

    def _apply_accel_and_limits(
        self,
        target_left: float,
        target_right: float,
        emergency_brake: bool = False,
    ) -> Tuple[float, float]:
        # Kontrola dostředivého zrychlení
        v_m_s = ((target_left + target_right) * 0.5) / 100.0
        w_rad_s = (target_right - target_left) / (self.wheelbase_mm / 10.0)
        a_c = abs(v_m_s * w_rad_s)
        if a_c > self.max_centrifugal_accel and a_c > 1e-6:
            scale = math.sqrt(self.max_centrifugal_accel / a_c)
            target_left *= scale
            target_right *= scale

        v_tgt = 0.5 * (target_left + target_right)
        w_tgt = 0.5 * (target_right - target_left)

        dv = v_tgt - self._last_v_cms
        brk_lim = self.max_brk_accel_step if emergency_brake else 22.0
        if dv > self.max_fwd_accel_step:
            v_tgt = self._last_v_cms + self.max_fwd_accel_step
        elif dv < -brk_lim:
            v_tgt = self._last_v_cms - brk_lim

        dw = w_tgt - self._last_w_cms
        if dw > self.max_ang_accel_step:
            w_tgt = self._last_w_cms + self.max_ang_accel_step
        elif dw < -self.max_ang_accel_step:
            w_tgt = self._last_w_cms - self.max_ang_accel_step

        self._last_v_cms = v_tgt
        self._last_w_cms = w_tgt

        left = max(-self.max_speed_cms, min(self.max_speed_cms, v_tgt - w_tgt))
        right = max(-self.max_speed_cms, min(self.max_speed_cms, v_tgt + w_tgt))
        return left, right

    @staticmethod
    def _pick_lookahead_point(
        path_xy: List[Tuple[float, float]],
        rx: float,
        ry: float,
        lookahead_m: float = 1.0,
    ) -> Tuple[float, float]:
        if len(path_xy) == 1:
            return path_xy[0]
        best_i = 0
        best_d = float("inf")
        for i, (px, py) in enumerate(path_xy):
            d = math.hypot(px - rx, py - ry)
            if d < best_d:
                best_d = d
                best_i = i
        for i in range(best_i, len(path_xy)):
            px, py = path_xy[i]
            if math.hypot(px - rx, py - ry) >= lookahead_m:
                return px, py
        return path_xy[-1]

    @staticmethod
    def _adaptive_lookahead_m(pose: ExplorePose, plan_grid: Optional[PlanningGrid]) -> float:
        if plan_grid is None:
            return 0.60
        ix, iy = plan_grid.world_to_idx(pose.x_m, pose.y_m)
        if not plan_grid.in_bounds(ix, iy):
            return 0.60
        clr = float(plan_grid.dist_m[ix, iy])
        return max(0.50, min(0.95, 0.45 + 0.35 * clr))

    def _check_turn_direction(
        self,
        pose: ExplorePose,
        target_yaw: float,
        direction: float,
        plan_grid: Optional[PlanningGrid],
        cls_patch: Optional[np.ndarray],
        allow_unknown: bool = False,
    ) -> bool:
        state_10 = plan_grid.state_10 if plan_grid is not None else None
        if state_10 is None and cls_patch is None:
            return True
        return self.footprint.check_turn_sweep_on_grid(
            state_10,
            plan_grid.origin_x_10 if plan_grid is not None else 0.0,
            plan_grid.origin_y_10 if plan_grid is not None else 0.0,
            plan_grid.res_10 if plan_grid is not None else 0.10,
            pose.x_m,
            pose.y_m,
            pose.yaw_rad,
            target_yaw,
            direction=direction,
            step_deg=10.0,
            allow_unknown=allow_unknown,
            cls_patch=cls_patch,
            patch_pose=(pose.x_m, pose.y_m, pose.yaw_rad),
        )

    def _choose_safe_turn_cmd(
        self,
        pose: ExplorePose,
        target_yaw: float,
        plan_grid: Optional[PlanningGrid],
        cls_patch: Optional[np.ndarray],
        speed_rad_s: float = 0.58,
        allow_unknown: bool = False,
    ) -> Optional[float]:
        """
        Vybere bezpečný směr otáčení na místě podle skutečného 70 × 75 cm obdélníku.
        Vrací `omega_rad_s`, nebo `None`, pokud jsou oba směry kolizní.
        """
        yaw_err = wrap_pi(target_yaw - pose.yaw_rad)
        if abs(yaw_err) <= math.radians(20.0):
            self._turn_dir_lock = None
        if self._turn_dir_lock is not None:
            pref = self._turn_dir_lock
        elif abs(yaw_err) >= math.radians(165.0):
            pref = -1.0  # Keep-Right preference: CW otočka při 180°
        else:
            pref = 1.0 if yaw_err >= 0.0 else -1.0

        chosen_dir: Optional[float] = None
        for d_try in (pref, -pref):
            if self._check_turn_direction(
                pose, target_yaw, d_try, plan_grid, cls_patch, allow_unknown=allow_unknown
            ):
                chosen_dir = d_try
                break

        # U malého dotočení (<= 60°), kdy konec oblouku těsně hraničí s mřížkou, zkusíme krátký 25° krok k cíli
        if chosen_dir is None and abs(yaw_err) <= math.radians(60.0):
            short_dir = 1.0 if yaw_err >= 0.0 else -1.0
            part_yaw = wrap_pi(pose.yaw_rad + short_dir * min(abs(yaw_err), math.radians(25.0)))
            if self._check_turn_direction(
                pose, part_yaw, short_dir, plan_grid, cls_patch, allow_unknown=allow_unknown
            ):
                chosen_dir = short_dir

        if chosen_dir is None:
            return None

        if abs(yaw_err) > math.radians(20.0):
            self._turn_dir_lock = chosen_dir
        mag = min(speed_rad_s, max(0.28, abs(yaw_err) * 0.9))
        return chosen_dir * mag

    @staticmethod
    def _rollout_candidates(
        x: float,
        y: float,
        yaw: float,
        cand_vw: List[Tuple[float, float]],
        horizon_s: float = 0.80,
        n_steps: int = 6,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Vektorově vygeneruje `(M, n_steps)` globální i relativní trajektorie pro všechny kandidátní oblouky."""
        m = len(cand_vw)
        t_steps = (np.arange(1, n_steps + 1, dtype=np.float32) * (horizon_s / n_steps))[None, :]
        vs = np.array([vw[0] / 100.0 for vw in cand_vw], dtype=np.float32)[:, None]
        ws = np.array([vw[1] for vw in cand_vw], dtype=np.float32)[:, None]

        dyaw = ws * t_steps
        straight = np.abs(ws) < 1e-4
        w_safe = np.where(straight, 1.0, ws)
        r_arc = vs / w_safe

        xr_arc = r_arc * np.sin(dyaw)
        yr_arc = r_arc * (1.0 - np.cos(dyaw))
        xr = np.where(straight, vs * t_steps, xr_arc)
        yr = np.where(straight, np.zeros_like(t_steps), yr_arc)

        cy = math.cos(yaw)
        sy = math.sin(yaw)
        wx = x + cy * xr - sy * yr
        wy = y + sy * xr + cy * yr
        wyaw = yaw + dyaw
        return wx, wy, wyaw, xr, yr, dyaw

    def _select_dwa_forward_cmd(
        self,
        pose: ExplorePose,
        path_xy: List[Tuple[float, float]],
        goal_dist_m: float,
        max_spd_cms: float,
        obstacle_m: float,
        plan_grid: Optional[PlanningGrid],
        cls_patch: Optional[np.ndarray],
    ) -> Tuple[float, float, bool]:
        """
        Mini-DWA: otestuje sadu dopředných oblouků `(v, w)` a otáčení na místě
        orientovaným obdélníkem 70 × 75 cm nad 10cm globální mapou i živým `SurfacePatch`.
        Vrací `(v_fwd_cms, w_rad_s, ok)`.
        """
        la_m = self._adaptive_lookahead_m(pose, plan_grid)
        lx, ly = self._pick_lookahead_point(path_xy, pose.x_m, pose.y_m, lookahead_m=la_m)
        target_yaw = math.atan2(ly - pose.y_m, lx - pose.x_m)
        yaw_err = wrap_pi(target_yaw - pose.yaw_rad)

        if self._turn_dir_lock is not None and abs(yaw_err) <= math.radians(22.0):
            self._turn_dir_lock = None

        # Velká směrová odchylka -> nejprve bezpečná otočka na místě kontrolovaným obdélníkem
        curved_fallback = False
        if abs(yaw_err) > self.INPLACE_TURN_RAD or self._turn_dir_lock is not None:
            w_turn = self._choose_safe_turn_cmd(
                pose, target_yaw, plan_grid, cls_patch, speed_rad_s=0.62, allow_unknown=False
            )
            if w_turn is not None:
                return 0.0, w_turn, True
            if abs(yaw_err) >= math.radians(125.0):
                return 0.0, 0.0, False
            curved_fallback = True

        # Zákaz dopředného pohybu při kriticky blízké čelní překážce bez živého patche
        if cls_patch is None and 0.0 <= obstacle_m <= self.STOP_DISTANCE_M:
            if abs(yaw_err) > math.radians(10.0) and not curved_fallback:
                w_turn = self._choose_safe_turn_cmd(
                    pose, target_yaw, plan_grid, cls_patch, speed_rad_s=0.58, allow_unknown=False
                )
                if w_turn is not None:
                    return 0.0, w_turn, True
            return 0.0, 0.0, False

        # Základní rychlost s plynulým zpomalením před překážkou a cílem
        turn_factor = math.exp(-((abs(yaw_err) / math.radians(42.0)) ** 2))
        if curved_fallback:
            v_base = min(35.0, max_spd_cms * max(0.30, turn_factor))
        else:
            v_base = max_spd_cms * turn_factor
        if goal_dist_m < 1.0:
            v_base = min(v_base, max(28.0, max_spd_cms * (0.4 + 0.6 * goal_dist_m)))
        if 0.0 < obstacle_m < self.SLOW_DISTANCE_M:
            scale = max(0.0, obstacle_m - self.STOP_DISTANCE_M) / max(
                0.1, self.SLOW_DISTANCE_M - self.STOP_DISTANCE_M
            )
            v_base = min(v_base, max_spd_cms * max(0.22, scale))
        v_base = max(18.0, min(max_spd_cms, v_base))

        w_pp = max(-0.85, min(0.85, 1.45 * yaw_err))
        w_vals = sorted({round(w_pp, 3), 0.0, -0.85, -0.60, -0.40, -0.22, -0.10, 0.10, 0.22, 0.40, 0.60, 0.85})
        cand_vw: List[Tuple[float, float]] = []
        for w_c in w_vals:
            if 0.0 <= obstacle_m <= self.STOP_DISTANCE_M and abs(w_c) < 0.25:
                continue
            v_high = v_base
            if abs(w_c) > 1e-4:
                v_cent = (self.max_centrifugal_accel / abs(w_c)) * 100.0
                v_high = min(v_high, max(16.0, v_cent))
            v_low = max(16.0, 0.50 * v_high)
            cand_vw.append((v_high, w_c))
            if v_high - v_low > 6.0:
                cand_vw.append((v_low, w_c))

        if cand_vw:
            horizon_s = max(0.80, min(2.0, 0.50 / max(0.16, v_base / 100.0)))
            wx, wy, wyaw, xr, yr, dyaw = self._rollout_candidates(
                pose.x_m, pose.y_m, pose.yaw_rad, cand_vw, horizon_s=horizon_s, n_steps=8
            )
            m_c, n_st = wx.shape
            valid_mask = np.ones((m_c,), dtype=bool)

            state_10 = plan_grid.state_10 if plan_grid is not None else None
            if state_10 is not None:
                grid_ok = self.footprint.are_poses_free_on_grid(
                    state_10,
                    plan_grid.origin_x_10,
                    plan_grid.origin_y_10,
                    plan_grid.res_10,
                    wx.ravel(),
                    wy.ravel(),
                    wyaw.ravel(),
                    allow_unknown=False,
                ).reshape(m_c, n_st)
                valid_mask &= np.all(grid_ok, axis=1)

            if cls_patch is not None:
                patch_ok = self.footprint.are_poses_free_on_patch(
                    cls_patch, xr.ravel(), yr.ravel(), dyaw.ravel()
                ).reshape(m_c, n_st)
                valid_mask &= np.all(patch_ok, axis=1)

            # Geozámek: zákaz oblouku vedoucího za `radius_m`
            r_now = math.hypot(pose.x_m, pose.y_m)
            r_roll = np.hypot(wx, wy)
            out_geofence = np.any((r_roll > self.radius_m - 0.15) & (r_roll > r_now + 0.01), axis=1)
            valid_mask &= ~out_geofence

            valid_indices = np.flatnonzero(valid_mask)
            if len(valid_indices) > 0:
                prev_w = self._last_w_cms / max(1.0, 0.5 * (self.wheelbase_mm / 10.0))
                best_idx = -1
                best_cost = float("inf")
                for idx in valid_indices:
                    v_c, w_c = cand_vw[int(idx)]
                    end_x = float(wx[idx, -1])
                    end_y = float(wy[idx, -1])
                    end_yaw = float(wyaw[idx, -1])
                    d_end = math.hypot(lx - end_x, ly - end_y)
                    heading_end = abs(wrap_pi(math.atan2(ly - end_y, lx - end_x) - end_yaw))
                    if curved_fallback and heading_end >= abs(yaw_err) - math.radians(5.0):
                        continue

                    clr_min = 0.80
                    if plan_grid is not None:
                        cix, ciy = plan_grid.world_to_idx(end_x, end_y)
                        if plan_grid.in_bounds(cix, ciy):
                            clr_min = min(0.80, float(plan_grid.dist_m[cix, ciy]))

                    cost = (
                        1.6 * d_end
                        + 0.7 * heading_end
                        + 0.18 * abs(w_c - prev_w)
                        - 0.35 * (v_c / max(20.0, max_spd_cms))
                        - 0.25 * clr_min
                    )
                    if cost < best_cost:
                        best_cost = cost
                        best_idx = int(idx)

                if best_idx >= 0:
                    if curved_fallback:
                        self._turn_dir_lock = None
                    return cand_vw[best_idx][0], cand_vw[best_idx][1], True

        # Žádný dopředný oblouk není volný -> pokud cíl není přímo před námi, zkusíme otočení na místě
        if abs(yaw_err) > math.radians(10.0) and not curved_fallback:
            w_turn = self._choose_safe_turn_cmd(
                pose, target_yaw, plan_grid, cls_patch, speed_rad_s=0.58, allow_unknown=False
            )
            if w_turn is not None:
                return 0.0, w_turn, True

        return 0.0, 0.0, False

    def _apply_safety_guards(
        self,
        pose: ExplorePose,
        v_fwd_cms: float,
        w_rad_s: float,
        obstacle_m: float,
    ) -> Tuple[float, float, bool]:
        """Zákaz couvání + pojistka přímé jízdy vpřed (15 cm) + kruhový geozámek R_limit."""
        emergency = False
        if v_fwd_cms < 0.0:
            v_fwd_cms = 0.0

        # Nezávislá čelní pojistka platí jen pro přímou jízdu vpřed (nikdy nebrzdí otočení v=0 ani ostrý úhyb)
        if 0.0 <= obstacle_m <= self.STOP_DISTANCE_M and v_fwd_cms > 0.0 and abs(w_rad_s) < 0.25:
            v_fwd_cms = 0.0
            emergency = True
        elif obstacle_m > self.STOP_DISTANCE_M and obstacle_m < self.SLOW_DISTANCE_M and v_fwd_cms > 0.0:
            scale = (obstacle_m - self.STOP_DISTANCE_M) / max(0.1, self.SLOW_DISTANCE_M - self.STOP_DISTANCE_M)
            v_fwd_cms = min(v_fwd_cms, self.max_speed_cms * max(0.22, scale))

        r = math.hypot(pose.x_m, pose.y_m)
        if r >= self.radius_m - 0.20 and v_fwd_cms > 0.0:
            outward_dot = pose.x_m * math.cos(pose.yaw_rad) + pose.y_m * math.sin(pose.yaw_rad)
            if outward_dot > 0.0:
                v_fwd_cms = 0.0
                emergency = True
                inward_yaw = math.atan2(-pose.y_m, -pose.x_m)
                in_err = wrap_pi(inward_yaw - pose.yaw_rad)
                if abs(w_rad_s) < 0.25:
                    w_rad_s = math.copysign(0.50, in_err)

        return v_fwd_cms, w_rad_s, emergency

    def _handle_blocked_wait(
        self,
        now: float,
        return_state: str,
        wait_state: str,
    ) -> Tuple[float, float, str, bool]:
        """Řídí 15s trpělivé vyčkání -> přeplánování -> neomezené čekání ve stavu NAV_BLOCKED."""
        if self._wait_blocked_since_ts is None:
            self._wait_blocked_since_ts = now
            self._wait_replan_requested = False

        elapsed = now - self._wait_blocked_since_ts
        if elapsed < self.OBSTACLE_WAIT_S:
            self.nav_state = wait_state
            self.nav_info = f"Překážka v cestě – čekám na uvolnění ({elapsed:.0f}/{int(self.OBSTACLE_WAIT_S)} s)"
            return 0.0, 0.0, "", True

        if not self._wait_replan_requested:
            self._wait_replan_requested = True
            self.nav_state = wait_state
            self.nav_info = "Překážka nezmizela po 15 s, hledám jinou cestu"
            return 0.0, 0.0, "FORCE_REPLAN", True

        if elapsed >= self.OBSTACLE_WAIT_S + self.REPLAN_GRACE_S:
            self._blocked_return_state = return_state
            self._blocked_last_replan_ts = now
            self.nav_state = NAV_BLOCKED
            self.nav_info = "Zablokovaná cesta – čekám na uvolnění"
            return 0.0, 0.0, "", True

        self.nav_state = wait_state
        self.nav_info = "Hledám bezkolizní cestu"
        return 0.0, 0.0, "", True

    def step(
        self,
        now: float,
        pose: ExplorePose,
        obstacle_m: float,
        target: Optional[FrontierTarget],
        frontiers_remaining: int,
        home_path: Optional[List[Tuple[float, float]]],
        plan_grid: Optional[PlanningGrid],
        frames_integrated: int,
        cls_patch: Optional[np.ndarray] = None,
    ) -> ControlOutput:
        event = ""
        v_fwd_cms = 0.0
        w_rad_s = 0.0
        emergency = False

        if self.nav_state in (NAV_IDLE, NAV_FINISHED):
            self._apply_accel_and_limits(0.0, 0.0, emergency_brake=True)
            return ControlOutput(0.0, 0.0, 0.0, self.nav_state, self.nav_info)

        # 0. Stav NAV_BLOCKED: trpělivě čekáme (v=0, w=0), periodicky zkoušíme přeplánovat a po uvolnění pokračujeme
        if self.nav_state == NAV_BLOCKED:
            if now - self._blocked_last_replan_ts >= 2.0:
                self._blocked_last_replan_ts = now
                event = "FORCE_REPLAN"

            unblocked = False
            ret_st = self._blocked_return_state
            if ret_st == NAV_INIT_SCAN:
                for d_try in (-1.0, 1.0):
                    part_yaw = wrap_pi(pose.yaw_rad + d_try * math.radians(25.0))
                    if self._check_turn_direction(
                        pose, part_yaw, d_try, plan_grid, cls_patch, allow_unknown=True
                    ):
                        unblocked = True
                        break
            elif ret_st == NAV_RETURNING_HOME:
                home_dist = math.hypot(pose.x_m, pose.y_m)
                if home_dist <= 0.45:
                    self.nav_state = NAV_FINISHED
                    self.nav_info = "Průzkum dokončen, robot je na startu"
                    l, r = self._apply_accel_and_limits(0.0, 0.0, emergency_brake=True)
                    return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info, event="FINISHED")
                path_chk = (
                    home_path
                    if home_path
                    else (
                        [(0.0, 0.0)]
                        if home_dist <= 1.2 and (obstacle_m < 0.0 or obstacle_m > self.STOP_DISTANCE_M + 0.15)
                        else []
                    )
                )
                if path_chk:
                    _, _, ok_h = self._select_dwa_forward_cmd(
                        pose, path_chk, home_dist, self.max_speed_cms * 0.85, obstacle_m, plan_grid, cls_patch
                    )
                    unblocked = ok_h
            else:
                if target is not None:
                    vp_dist = math.hypot(target.viewpoint_x - pose.x_m, target.viewpoint_y - pose.y_m)
                    if vp_dist <= 0.42:
                        y_err = abs(wrap_pi(target.viewpoint_yaw_rad - pose.yaw_rad))
                        if y_err <= math.radians(15.0) or (
                            self._choose_safe_turn_cmd(
                                pose, target.viewpoint_yaw_rad, plan_grid, cls_patch, allow_unknown=False
                            )
                            is not None
                        ):
                            unblocked = True
                    else:
                        path_chk = target.path_xy if target.path_xy else [(target.viewpoint_x, target.viewpoint_y)]
                        _, _, ok_e = self._select_dwa_forward_cmd(
                            pose, path_chk, vp_dist, self.max_speed_cms, obstacle_m, plan_grid, cls_patch
                        )
                        unblocked = ok_e
                elif frontiers_remaining == 0 and frames_integrated >= 4:
                    ret_st = NAV_RETURNING_HOME
                    unblocked = True

            if unblocked:
                self._reset_block_wait()
                self.nav_state = ret_st
            else:
                self.nav_info = "Zablokovaná cesta – čekám na uvolnění"
                l, r = self._apply_accel_and_limits(0.0, 0.0, emergency_brake=True)
                return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info, event)

        # 1. Úvodní 360° sken kolem CoR (jediná výjimka povolující UNKNOWN při startu)
        if self.nav_state == NAV_INIT_SCAN:
            if self._init_prev_yaw_rad is not None:
                dyaw = abs(wrap_pi(pose.yaw_rad - self._init_prev_yaw_rad))
                self._init_accum_yaw_rad += dyaw
            self._init_prev_yaw_rad = pose.yaw_rad

            if self._init_accum_yaw_rad >= math.radians(360.0) and frames_integrated >= 4:
                self._reset_block_wait()
                self.nav_state = NAV_EXPLORING
                self.nav_info = "Úvodní sken hotov, vybírám cíl"
            else:
                turn_dir: Optional[float] = None
                for d_try in (-1.0, 1.0):
                    part_yaw = wrap_pi(pose.yaw_rad + d_try * math.radians(25.0))
                    if self._check_turn_direction(
                        pose, part_yaw, d_try, plan_grid, cls_patch, allow_unknown=True
                    ):
                        turn_dir = d_try
                        break

                if turn_dir is None:
                    v_fwd_cms, w_rad_s, ev_b, emergency = self._handle_blocked_wait(
                        now, return_state=NAV_INIT_SCAN, wait_state=NAV_INIT_SCAN
                    )
                    if ev_b:
                        event = ev_b
                else:
                    self._reset_block_wait()
                    v_fwd_cms = 0.0
                    w_rad_s = turn_dir * math.radians(35.0)
                    deg_done = min(360.0, math.degrees(self._init_accum_yaw_rad))
                    self.nav_info = f"Úvodní 360° sken ({deg_done:.0f}°)"
                v_fwd_cms, w_rad_s, em = self._apply_safety_guards(pose, v_fwd_cms, w_rad_s, obstacle_m)
                l, r = self._diff_to_wheels(v_fwd_cms, w_rad_s)
                l, r = self._apply_accel_and_limits(l, r, emergency_brake=(em or emergency))
                return ControlOutput(l, r, v_fwd_cms, self.nav_state, self.nav_info, event)

        # 2. Návrat domů (0, 0)
        if self.nav_state == NAV_RETURNING_HOME:
            home_dist = math.hypot(pose.x_m, pose.y_m)
            if home_dist <= 0.45:
                self._reset_block_wait()
                self.nav_state = NAV_FINISHED
                self.nav_info = "Průzkum dokončen, robot je na startu"
                l, r = self._apply_accel_and_limits(0.0, 0.0, emergency_brake=True)
                return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info, event="FINISHED")

            if not home_path:
                if home_dist <= 1.2 and (obstacle_m < 0.0 or obstacle_m > self.STOP_DISTANCE_M + 0.15):
                    path = [(0.0, 0.0)]
                else:
                    _, _, ev_b, em_b = self._handle_blocked_wait(
                        now, return_state=NAV_RETURNING_HOME, wait_state=NAV_RETURNING_HOME
                    )
                    event = ev_b if ev_b else "FORCE_REPLAN"
                    if self.nav_state != NAV_BLOCKED:
                        self.nav_info = f"Cesta na start je zablokovaná ({home_dist:.1f} m), čekám na přeplánování"
                    l, r = self._apply_accel_and_limits(0.0, 0.0, emergency_brake=em_b)
                    return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info, event=event)
            else:
                path = home_path

            v_fwd_cms, w_rad_s, ok_move = self._select_dwa_forward_cmd(
                pose, path, home_dist, self.max_speed_cms * 0.85, obstacle_m, plan_grid, cls_patch
            )
            if ok_move:
                self._reset_block_wait()
                if v_fwd_cms == 0.0 and abs(w_rad_s) > 0.0:
                    self.nav_info = "Natáčím se na cestu domů"
                else:
                    self.nav_info = f"Návrat na start ({home_dist:.1f} m)"
            else:
                v_fwd_cms, w_rad_s, ev_b, emergency = self._handle_blocked_wait(
                    now, return_state=NAV_RETURNING_HOME, wait_state=NAV_RETURNING_HOME
                )
                if ev_b:
                    event = ev_b

            v_fwd_cms, w_rad_s, em = self._apply_safety_guards(pose, v_fwd_cms, w_rad_s, obstacle_m)
            l, r = self._diff_to_wheels(v_fwd_cms, w_rad_s)
            l, r = self._apply_accel_and_limits(l, r, emergency_brake=(em or emergency))
            return ControlOutput(l, r, v_fwd_cms, self.nav_state, self.nav_info, event)

        # 3. Sken na pozorovacím bodě (BOUNDARY_SCAN)
        if self.nav_state == NAV_BOUNDARY_SCAN:
            if target is None or frontiers_remaining == 0:
                self._dwell_start_ts = None
                self._reset_block_wait()
                self.nav_state = NAV_EXPLORING
                self.nav_info = "Ověřuji zbývající frontiery"
                l, r = self._apply_accel_and_limits(0.0, 0.0)
                return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info, event="FORCE_REPLAN")

            if self._dwell_target_xy is not None:
                if math.hypot(target.frontier_x - self._dwell_target_xy[0], target.frontier_y - self._dwell_target_xy[1]) > 1.2:
                    self._dwell_start_ts = None
                    self._reset_block_wait()
                    self.nav_state = NAV_EXPLORING
                    l, r = self._apply_accel_and_limits(0.0, 0.0)
                    return ControlOutput(l, r, 0.0, self.nav_state, "Nový frontier nalezen")

            yaw_err = wrap_pi(target.viewpoint_yaw_rad - pose.yaw_rad)
            if abs(yaw_err) > math.radians(15.0):
                w_safe = self._choose_safe_turn_cmd(
                    pose, target.viewpoint_yaw_rad, plan_grid, cls_patch, speed_rad_s=0.60, allow_unknown=False
                )
                if w_safe is None:
                    _, w_rad_s, ev_b, em_b = self._handle_blocked_wait(
                        now, return_state=NAV_BOUNDARY_SCAN, wait_state=NAV_BOUNDARY_SCAN
                    )
                    if ev_b:
                        event = ev_b
                    l, r = self._apply_accel_and_limits(0.0, 0.0, emergency_brake=em_b)
                    return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info, event)
                self._reset_block_wait()
                w_rad_s = w_safe
                self.nav_info = "Natáčím senzor k frontieru"
            else:
                self._reset_block_wait()
                if self._dwell_start_ts is None:
                    self._dwell_start_ts = now
                elapsed = now - self._dwell_start_ts
                self.nav_info = (
                    f"Ověřuji zátaras ({elapsed:.1f} s)" if target.is_recheck else f"Skenuji hranici ({elapsed:.1f} s)"
                )
                if elapsed >= 1.3:
                    self._dwell_start_ts = None
                    self.nav_state = NAV_EXPLORING
                    event = "BLACKLIST_TARGET"

            l, r = self._diff_to_wheels(0.0, w_rad_s)
            l, r = self._apply_accel_and_limits(l, r)
            return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info, event)

        # 4. EXPLORING / AVOIDING
        if target is None:
            self._turn_dir_lock = None
            self._reset_block_wait()
            if frontiers_remaining == 0 and frames_integrated >= 4:
                self._no_target_since_ts = None
                if self._no_frontiers_since_ts is None:
                    self._no_frontiers_since_ts = now
                elapsed_nf = now - self._no_frontiers_since_ts
                if elapsed_nf >= 3.0:
                    self._no_frontiers_since_ts = None
                    self.nav_state = NAV_RETURNING_HOME
                    self.nav_info = "Vše dosažitelné prozkoumáno, návrat domů"
                else:
                    self.nav_state = NAV_EXPLORING
                    self.nav_info = f"Ověřuji konec průzkumu ({elapsed_nf:.1f} s)"
                    event = "FORCE_REPLAN"
            else:
                self._no_frontiers_since_ts = None
                if self._no_target_since_ts is None:
                    self._no_target_since_ts = now
                if frames_integrated >= 4 and (now - self._no_target_since_ts) >= 3.5:
                    self._no_target_since_ts = None
                    self.nav_state = NAV_RETURNING_HOME
                    self.nav_info = "Žádné dosažitelné frontiery, návrat domů"
                else:
                    self.nav_state = NAV_EXPLORING
                    self.nav_info = "Čekám na naplánování dalšího frontieru"
                    event = "FORCE_REPLAN"
            l, r = self._apply_accel_and_limits(0.0, 0.0)
            return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info, event)

        self._no_target_since_ts = None
        self._no_frontiers_since_ts = None
        vp_dist = math.hypot(target.viewpoint_x - pose.x_m, target.viewpoint_y - pose.y_m)
        if vp_dist <= 0.42:
            self._turn_dir_lock = None
            self._reset_block_wait()
            self.nav_state = NAV_BOUNDARY_SCAN
            self._dwell_start_ts = None
            self._dwell_target_xy = (target.frontier_x, target.frontier_y)
            self.nav_info = "Dosažen pozorovací bod"
            l, r = self._apply_accel_and_limits(0.0, 0.0)
            return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info)

        path = target.path_xy if target.path_xy else [(target.viewpoint_x, target.viewpoint_y)]
        v_fwd_cms, w_rad_s, ok_move = self._select_dwa_forward_cmd(
            pose, path, vp_dist, self.max_speed_cms, obstacle_m, plan_grid, cls_patch
        )
        if ok_move:
            self._reset_block_wait()
            self.nav_state = NAV_EXPLORING
            if v_fwd_cms == 0.0 and abs(w_rad_s) > 0.0:
                self.nav_info = f"Natáčím se na trasu ({vp_dist:.1f} m)"
            else:
                self.nav_info = f"Průzkum frontieru ({vp_dist:.1f} m, zbývá {frontiers_remaining} shluků)"
        else:
            v_fwd_cms, w_rad_s, ev_b, emergency = self._handle_blocked_wait(
                now, return_state=NAV_EXPLORING, wait_state=NAV_AVOIDING
            )
            if ev_b:
                event = ev_b

        v_fwd_cms, w_rad_s, em = self._apply_safety_guards(pose, v_fwd_cms, w_rad_s, obstacle_m)
        l, r = self._diff_to_wheels(v_fwd_cms, w_rad_s)
        l, r = self._apply_accel_and_limits(l, r, emergency_brake=(em or emergency))
        return ControlOutput(l, r, v_fwd_cms, self.nav_state, self.nav_info, event)
