# pilot_explore/motion_controller.py
"""
10Hz pohybový regulátor a stavový automat `nav_state` pro `pilot_explore`.
Pravotočivý lokální souřadný systém FLU:
- +X vpřed při startu, +Y vlevo, `yaw_rad` proti směru hodinových ručiček (CCW +).
- Diferenciální řízení: kladné zatočení `omega > 0` (vlevo) -> pravé kolo rychlejší než levé.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

try:
    from .frontier_planner import FrontierTarget
    from .grid_map import PlanningGrid
    from .pose_tracker import ExplorePose, wrap_pi
except (ImportError, ValueError):
    from frontier_planner import FrontierTarget
    from grid_map import PlanningGrid
    from pose_tracker import ExplorePose, wrap_pi


NAV_IDLE = "IDLE"
NAV_INIT_SCAN = "INIT_SCAN"
NAV_EXPLORING = "EXPLORING"
NAV_BOUNDARY_SCAN = "BOUNDARY_SCAN"
NAV_AVOIDING = "AVOIDING"
NAV_ESCAPE = "ESCAPE"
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
    STOP_DISTANCE_M = 0.35
    SLOW_DISTANCE_M = 1.10
    AVOID_DISTANCE_M = 0.70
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

        self.nav_state = NAV_IDLE
        self.nav_info = ""

        # Stav úvodní 360° otočky
        self._init_accum_yaw_rad = 0.0
        self._init_prev_yaw_rad: Optional[float] = None

        # Sledování cíle & boundary scan
        self._dwell_start_ts: Optional[float] = None
        self._dwell_target_xy: Optional[Tuple[float, float]] = None
        self._no_target_since_ts: Optional[float] = None

        # Blokování / ESCAPE
        self._blocked_since_ts: Optional[float] = None
        self._turn_blocked_since_ts: Optional[float] = None
        self._escape_start_ts: float = 0.0
        self._escape_turn_accum_rad: float = 0.0
        self._escape_prev_yaw_rad: Optional[float] = None
        self._escape_turn_dir: float = 1.0
        self._last_escape_dir: float = -1.0
        self._last_escape_ts: float = -1e9
        self._escape_return_state: str = NAV_EXPLORING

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
        self._blocked_since_ts = None
        self._turn_blocked_since_ts = None
        self._escape_turn_accum_rad = 0.0
        self._escape_prev_yaw_rad = None
        self._last_escape_dir = -1.0
        self._last_escape_ts = -1e9
        self._escape_return_state = NAV_EXPLORING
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
            self._blocked_since_ts = None
            self._turn_blocked_since_ts = None
            self._dwell_start_ts = None

    def reset_velocity_ramp(self) -> None:
        self._last_v_cms = 0.0
        self._last_w_cms = 0.0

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
        # Najdeme nejbližší bod na trase a z něj jdeme vpřed o lookahead_m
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

    def _follow_path_cmd(
        self,
        pose: ExplorePose,
        path_xy: List[Tuple[float, float]],
        goal_dist_m: float,
        max_spd_cms: float,
        lookahead_m: float = 0.65,
    ) -> Tuple[float, float]:
        lx, ly = self._pick_lookahead_point(path_xy, pose.x_m, pose.y_m, lookahead_m=lookahead_m)
        target_yaw = math.atan2(ly - pose.y_m, lx - pose.x_m)
        yaw_err = wrap_pi(target_yaw - pose.yaw_rad)

        # Otočení na místě při velkém úhlovém rozdílu
        if abs(yaw_err) > self.INPLACE_TURN_RAD:
            w_rad_s = math.copysign(min(0.65, max(0.30, abs(yaw_err) * 0.9)), yaw_err)
            return 0.0, w_rad_s

        # Plynulý Pure-Pursuit
        turn_factor = math.exp(-((abs(yaw_err) / math.radians(40.0)) ** 2))
        v_cms = max_spd_cms * turn_factor
        if goal_dist_m < 1.0:
            v_cms = min(v_cms, max(28.0, max_spd_cms * (0.4 + 0.6 * goal_dist_m)))
        w_rad_s = max(-0.85, min(0.85, 1.45 * yaw_err))
        return v_cms, w_rad_s

    def _choose_escape_dir(
        self,
        pose: ExplorePose,
        plan_grid: Optional[PlanningGrid],
        now: float,
    ) -> float:
        """Vybere směr únikového otočení: při opakovaném pokusu střídá strany, jinak volí volnější stranu v C-space."""
        if now - self._last_escape_ts < 15.0:
            return -self._last_escape_dir

        if plan_grid is not None:
            left_score = 0.0
            right_score = 0.0
            for sign, deg_list in ((1.0, (45.0, 75.0, 105.0)), (-1.0, (-45.0, -75.0, -105.0))):
                acc = 0.0
                for deg in deg_list:
                    ang = pose.yaw_rad + math.radians(deg)
                    ca, sa = math.cos(ang), math.sin(ang)
                    for r in (0.6, 0.9, 1.2):
                        ix, iy = plan_grid.world_to_idx(pose.x_m + r * ca, pose.y_m + r * sa)
                        if plan_grid.in_bounds(ix, iy):
                            acc += float(plan_grid.dist_m[ix, iy])
                if sign > 0.0:
                    left_score = acc
                else:
                    right_score = acc
            if left_score > right_score + 0.15:
                return 1.0
            if right_score > left_score + 0.15:
                return -1.0

        return -self._last_escape_dir

    def _enter_escape(
        self,
        now: float,
        pose: ExplorePose,
        turn_dir: float,
        return_state: str = NAV_EXPLORING,
    ) -> None:
        self.nav_state = NAV_ESCAPE
        self._escape_start_ts = now
        self._escape_turn_accum_rad = 0.0
        self._escape_prev_yaw_rad = pose.yaw_rad
        self._escape_turn_dir = turn_dir
        self._last_escape_dir = turn_dir
        self._last_escape_ts = now
        self._escape_return_state = return_state
        self.nav_info = "Únik otočením na místě"

    def _apply_safety_guards(
        self,
        pose: ExplorePose,
        v_fwd_cms: float,
        w_rad_s: float,
        obstacle_m: float,
    ) -> Tuple[float, float, bool]:
        """Zákaz couvání + tvrdý nárazník 35 cm před přídí + kruhový geozámek R_limit."""
        emergency = False
        # 0. Zákaz couvání (zadní poloosa nemá 3D pokrytí LiDARu)
        if v_fwd_cms < 0.0:
            v_fwd_cms = 0.0
        # 1. Tvrdý nárazník 35 cm před předním nárazníkem
        if obstacle_m > 0.0 and obstacle_m <= self.STOP_DISTANCE_M and v_fwd_cms > 0.0:
            v_fwd_cms = 0.0
            emergency = True
        elif obstacle_m > self.STOP_DISTANCE_M and obstacle_m < self.SLOW_DISTANCE_M and v_fwd_cms > 0.0:
            scale = (obstacle_m - self.STOP_DISTANCE_M) / (self.SLOW_DISTANCE_M - self.STOP_DISTANCE_M)
            v_fwd_cms = min(v_fwd_cms, self.max_speed_cms * max(0.18, scale))

        # 2. Kruhový geozámek (zákaz vyjetí za R_limit - 0.20 m ven z kruhu)
        r = math.hypot(pose.x_m, pose.y_m)
        if r >= self.radius_m - 0.20 and v_fwd_cms > 0.0:
            outward_dot = pose.x_m * math.cos(pose.yaw_rad) + pose.y_m * math.sin(pose.yaw_rad)
            if outward_dot > 0.0:
                v_fwd_cms = 0.0
                emergency = True
                # Natočení dovnitř kruhu
                inward_yaw = math.atan2(-pose.y_m, -pose.x_m)
                in_err = wrap_pi(inward_yaw - pose.yaw_rad)
                if abs(w_rad_s) < 0.25:
                    w_rad_s = math.copysign(0.50, in_err)

        return v_fwd_cms, w_rad_s, emergency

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
    ) -> ControlOutput:
        event = ""
        v_fwd_cms = 0.0
        w_rad_s = 0.0

        if self.nav_state in (NAV_IDLE, NAV_FINISHED):
            self._apply_accel_and_limits(0.0, 0.0, emergency_brake=True)
            return ControlOutput(0.0, 0.0, 0.0, self.nav_state, self.nav_info)

        # 1. Úvodní 360° sken kolem CoR
        if self.nav_state == NAV_INIT_SCAN:
            if self._init_prev_yaw_rad is not None:
                dyaw = abs(wrap_pi(pose.yaw_rad - self._init_prev_yaw_rad))
                self._init_accum_yaw_rad += dyaw
            self._init_prev_yaw_rad = pose.yaw_rad

            if self._init_accum_yaw_rad >= math.radians(360.0) and frames_integrated >= 4:
                self.nav_state = NAV_EXPLORING
                self.nav_info = "Úvodní sken hotov, vybírám cíl"
            else:
                v_fwd_cms = 0.0
                w_rad_s = math.radians(35.0)
                deg_done = min(360.0, math.degrees(self._init_accum_yaw_rad))
                self.nav_info = f"Úvodní 360° sken ({deg_done:.0f}°)"
                v_fwd_cms, w_rad_s, em = self._apply_safety_guards(pose, v_fwd_cms, w_rad_s, obstacle_m)
                l, r = self._diff_to_wheels(v_fwd_cms, w_rad_s)
                l, r = self._apply_accel_and_limits(l, r, emergency_brake=em)
                return ControlOutput(l, r, v_fwd_cms, self.nav_state, self.nav_info)

        # 2. Nouzový únik ESCAPE (pouze otočka na místě - bez couvání, vzadu není LiDAR)
        if self.nav_state == NAV_ESCAPE:
            dt_esc = now - self._escape_start_ts
            if self._escape_prev_yaw_rad is not None:
                self._escape_turn_accum_rad += abs(wrap_pi(pose.yaw_rad - self._escape_prev_yaw_rad))
            self._escape_prev_yaw_rad = pose.yaw_rad

            corridor_open = obstacle_m < 0.0 or obstacle_m > self.STOP_DISTANCE_M + 0.15
            if (dt_esc >= 2.2 or self._escape_turn_accum_rad >= math.radians(75.0)) or (
                dt_esc >= 0.8 and corridor_open
            ):
                self._blocked_since_ts = None
                self._turn_blocked_since_ts = None
                self._escape_prev_yaw_rad = None
                self.nav_state = self._escape_return_state
                self.nav_info = "Otočka úniku dokončena"
                event = "FORCE_REPLAN"
            else:
                v_fwd_cms = 0.0
                w_rad_s = self._escape_turn_dir * math.radians(40.0)
                self.nav_info = f"Únik otočením na místě ({math.degrees(self._escape_turn_accum_rad):.0f}°)"

            v_fwd_cms, w_rad_s, em = self._apply_safety_guards(pose, v_fwd_cms, w_rad_s, obstacle_m)
            l, r = self._diff_to_wheels(v_fwd_cms, w_rad_s)
            l, r = self._apply_accel_and_limits(l, r, emergency_brake=em)
            return ControlOutput(l, r, v_fwd_cms, self.nav_state, self.nav_info, event)

        # 3. Návrat domů (0, 0)
        if self.nav_state == NAV_RETURNING_HOME:
            home_dist = math.hypot(pose.x_m, pose.y_m)
            if home_dist <= 0.45:
                self.nav_state = NAV_FINISHED
                self.nav_info = "Průzkum dokončen, robot je na startu"
                l, r = self._apply_accel_and_limits(0.0, 0.0, emergency_brake=True)
                return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info, event="FINISHED")

            path = home_path if (home_path and len(home_path) > 0) else [(0.0, 0.0)]
            la_m = self._adaptive_lookahead_m(pose, plan_grid)
            lx, ly = self._pick_lookahead_point(path, pose.x_m, pose.y_m, lookahead_m=la_m)
            err = wrap_pi(math.atan2(ly - pose.y_m, lx - pose.x_m) - pose.yaw_rad)
            if obstacle_m > 0.0 and obstacle_m <= self.STOP_DISTANCE_M:
                if abs(err) > math.radians(10.0):
                    self._blocked_since_ts = None
                    if self._turn_blocked_since_ts is None:
                        self._turn_blocked_since_ts = now
                    if now - self._turn_blocked_since_ts > 12.0:
                        self._enter_escape(
                            now,
                            pose,
                            turn_dir=self._choose_escape_dir(pose, plan_grid, now),
                            return_state=NAV_RETURNING_HOME,
                        )
                        v_fwd_cms = 0.0
                        w_rad_s = 0.0
                    else:
                        v_fwd_cms = 0.0
                        w_rad_s = math.copysign(min(0.60, max(0.30, abs(err) * 0.9)), err)
                        self.nav_info = f"Natáčím na cestu domů (překážka {obstacle_m:.2f} m)"
                else:
                    self._turn_blocked_since_ts = None
                    if self._blocked_since_ts is None:
                        self._blocked_since_ts = now
                    if now - self._blocked_since_ts > 3.0:
                        self._enter_escape(
                            now,
                            pose,
                            turn_dir=self._choose_escape_dir(pose, plan_grid, now),
                            return_state=NAV_RETURNING_HOME,
                        )
                        v_fwd_cms = 0.0
                        w_rad_s = 0.0
                    else:
                        v_fwd_cms = 0.0
                        w_rad_s = 0.0
                        self.nav_info = f"Překážka při návratu ({obstacle_m:.2f} m)"
            else:
                self._blocked_since_ts = None
                self._turn_blocked_since_ts = None
                v_fwd_cms, w_rad_s = self._follow_path_cmd(
                    pose, path, home_dist, self.max_speed_cms * 0.85, lookahead_m=la_m
                )
                self.nav_info = f"Návrat na start ({home_dist:.1f} m)"

            v_fwd_cms, w_rad_s, em = self._apply_safety_guards(pose, v_fwd_cms, w_rad_s, obstacle_m)
            l, r = self._diff_to_wheels(v_fwd_cms, w_rad_s)
            l, r = self._apply_accel_and_limits(l, r, emergency_brake=em)
            return ControlOutput(l, r, v_fwd_cms, self.nav_state, self.nav_info, event)

        # 4. Sken na pozorovacím bodě (BOUNDARY_SCAN)
        if self.nav_state == NAV_BOUNDARY_SCAN:
            if target is None or frontiers_remaining == 0:
                self.nav_state = NAV_RETURNING_HOME
                self.nav_info = "Žádné další frontiery -> návrat domů"
                l, r = self._apply_accel_and_limits(0.0, 0.0)
                return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info)

            # Změnil-li se cíl výrazně (frontier se už odkryl), jedeme dál
            if self._dwell_target_xy is not None:
                if math.hypot(target.frontier_x - self._dwell_target_xy[0], target.frontier_y - self._dwell_target_xy[1]) > 1.2:
                    self._dwell_start_ts = None
                    self.nav_state = NAV_EXPLORING
                    l, r = self._apply_accel_and_limits(0.0, 0.0)
                    return ControlOutput(l, r, 0.0, self.nav_state, "Nový frontier nalezen")

            yaw_err = wrap_pi(target.viewpoint_yaw_rad - pose.yaw_rad)
            if abs(yaw_err) > math.radians(15.0):
                w_rad_s = math.copysign(min(0.60, max(0.28, abs(yaw_err) * 0.9)), yaw_err)
                self.nav_info = "Natáčím senzor k frontieru"
            else:
                if self._dwell_start_ts is None:
                    self._dwell_start_ts = now
                elapsed = now - self._dwell_start_ts
                self.nav_info = f"Skenuji hranici ({elapsed:.1f} s)"
                if elapsed >= 1.3:
                    # Pokud frontier po dotočení stále existuje, zařadíme oblast na blacklist
                    self._dwell_start_ts = None
                    self.nav_state = NAV_EXPLORING
                    event = "BLACKLIST_TARGET"

            l, r = self._diff_to_wheels(0.0, w_rad_s)
            l, r = self._apply_accel_and_limits(l, r)
            return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info, event)

        # 5. EXPLORING / AVOIDING
        if target is None:
            if frontiers_remaining == 0 and frames_integrated >= 4:
                self._no_target_since_ts = None
                self.nav_state = NAV_RETURNING_HOME
                self.nav_info = "Vše dosažitelné prozkoumáno, návrat domů"
            else:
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
        vp_dist = math.hypot(target.viewpoint_x - pose.x_m, target.viewpoint_y - pose.y_m)
        if vp_dist <= 0.42:
            self.nav_state = NAV_BOUNDARY_SCAN
            self._dwell_start_ts = None
            self._dwell_target_xy = (target.frontier_x, target.frontier_y)
            self.nav_info = "Dosažen pozorovací bod"
            l, r = self._apply_accel_and_limits(0.0, 0.0)
            return ControlOutput(l, r, 0.0, self.nav_state, self.nav_info)

        path = target.path_xy if target.path_xy else [(target.viewpoint_x, target.viewpoint_y)]
        la_m = self._adaptive_lookahead_m(pose, plan_grid)
        lx, ly = self._pick_lookahead_point(path, pose.x_m, pose.y_m, lookahead_m=la_m)
        yaw_err = wrap_pi(math.atan2(ly - pose.y_m, lx - pose.x_m) - pose.yaw_rad)

        # Kontrola blokování vpřed
        if obstacle_m > 0.0 and obstacle_m <= self.STOP_DISTANCE_M + 0.05:
            if abs(yaw_err) > math.radians(10.0):
                # Během otáčení na volnou trasu nespouštíme dopředný timer _blocked_since_ts
                self._blocked_since_ts = None
                if self._turn_blocked_since_ts is None:
                    self._turn_blocked_since_ts = now
                if now - self._turn_blocked_since_ts > 12.0:
                    self._enter_escape(now, pose, turn_dir=self._choose_escape_dir(pose, plan_grid, now))
                    v_fwd_cms = 0.0
                    w_rad_s = 0.0
                else:
                    v_fwd_cms = 0.0
                    w_rad_s = math.copysign(min(0.60, max(0.30, abs(yaw_err) * 0.9)), yaw_err)
                    self.nav_state = NAV_EXPLORING
                    self.nav_info = f"Natáčím na volnou trasu (překážka {obstacle_m:.2f} m)"
            else:
                self._turn_blocked_since_ts = None
                if self._blocked_since_ts is None:
                    self._blocked_since_ts = now
                self.nav_state = NAV_AVOIDING
                self.nav_info = f"Překážka {obstacle_m:.2f} m, přeplánovávám"
                event = "FORCE_REPLAN"
                if now - self._blocked_since_ts > 3.0:
                    self._enter_escape(now, pose, turn_dir=self._choose_escape_dir(pose, plan_grid, now))
                    v_fwd_cms = 0.0
                    w_rad_s = 0.0
        else:
            self._blocked_since_ts = None
            self._turn_blocked_since_ts = None
            self.nav_state = NAV_EXPLORING
            v_fwd_cms, w_rad_s = self._follow_path_cmd(pose, path, vp_dist, self.max_speed_cms, lookahead_m=la_m)
            self.nav_info = (
                f"Průzkum frontieru ({vp_dist:.1f} m, zbývá {frontiers_remaining} shluků)"
            )

        v_fwd_cms, w_rad_s, em = self._apply_safety_guards(pose, v_fwd_cms, w_rad_s, obstacle_m)
        l, r = self._diff_to_wheels(v_fwd_cms, w_rad_s)
        l, r = self._apply_accel_and_limits(l, r, emergency_brake=em)
        return ControlOutput(l, r, v_fwd_cms, self.nav_state, self.nav_info, event)
