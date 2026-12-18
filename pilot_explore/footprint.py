# pilot_explore/footprint.py
"""
Orientovaný 2D obdélníkový model půdorysu robota kolem středu otáčení (CoR)
a rychlé vektorizované testy kolizí + asymetrické 180° otočitelnosti nad 10cm mapou.

Rozměry včetně ~5 cm obvodové vůle kolem šasi i horní ochranné tyče:
- Celkový obdélník: 70 × 75 cm
- X (vpřed od CoR): [-0.20, +0.55] m
- Y (vlevo od CoR):  [-0.35, +0.35] m
"""
from __future__ import annotations

import math
from typing import TYPE_CHECKING, Optional, Tuple

import numpy as np

try:
    from .pose_tracker import wrap_pi
    from .shm_reader import CellClass, K_CELL_SIZE_M, K_GRID_N, K_PATCH_SIZE_M
except (ImportError, ValueError):
    from pose_tracker import wrap_pi
    from shm_reader import CellClass, K_CELL_SIZE_M, K_GRID_N, K_PATCH_SIZE_M

if TYPE_CHECKING:
    try:
        from .grid_map import PlanningGrid
    except (ImportError, ValueError):
        from grid_map import PlanningGrid


FOOTPRINT_X_MIN_M = -0.20
FOOTPRINT_X_MAX_M = 0.55
FOOTPRINT_Y_MIN_M = -0.35
FOOTPRINT_Y_MAX_M = 0.35
FOOTPRINT_HALF_WIDTH_M = 0.35
FOOTPRINT_R_FRONT_M = math.hypot(FOOTPRINT_X_MAX_M, FOOTPRINT_Y_MAX_M)
FOOTPRINT_R_REAR_M = math.hypot(abs(FOOTPRINT_X_MIN_M), FOOTPRINT_Y_MAX_M)

_CELL_UNKNOWN = 0
_CELL_FREE = 1
_CELL_ROUGH = 2


class RobotFootprint:
    """
    Reprezentace orientovaného obdélníku robota s předpočítanými vzorkovacími body
    pro bezkolizní testy nad globální 10cm mapou i živým 10cm `SurfacePatch`.
    """

    def __init__(
        self,
        x_min_m: float = FOOTPRINT_X_MIN_M,
        x_max_m: float = FOOTPRINT_X_MAX_M,
        y_min_m: float = FOOTPRINT_Y_MIN_M,
        y_max_m: float = FOOTPRINT_Y_MAX_M,
        sample_step_m: float = 0.08,
    ) -> None:
        self.x_min_m = float(x_min_m)
        self.x_max_m = float(x_max_m)
        self.y_min_m = float(y_min_m)
        self.y_max_m = float(y_max_m)
        self.half_width_m = 0.5 * (self.y_max_m - self.y_min_m)
        self.r_front_m = max(
            math.hypot(self.x_max_m, self.y_min_m),
            math.hypot(self.x_max_m, self.y_max_m),
        )
        self.r_rear_m = max(
            math.hypot(self.x_min_m, self.y_min_m),
            math.hypot(self.x_min_m, self.y_max_m),
        )

        nx = max(2, int(math.ceil((self.x_max_m - self.x_min_m) / max(0.02, sample_step_m))) + 1)
        ny = max(2, int(math.ceil((self.y_max_m - self.y_min_m) / max(0.02, sample_step_m))) + 1)
        gx, gy = np.meshgrid(
            np.linspace(self.x_min_m, self.x_max_m, nx, dtype=np.float32),
            np.linspace(self.y_min_m, self.y_max_m, ny, dtype=np.float32),
            indexing="ij",
        )
        self.local_x = gx.ravel()
        self.local_y = gy.ravel()

    def are_poses_free_on_grid(
        self,
        state_10: np.ndarray,
        origin_x_10: float,
        origin_y_10: float,
        res_10: float,
        xs: np.ndarray,
        ys: np.ndarray,
        yaws: np.ndarray,
        allow_unknown: bool = False,
    ) -> np.ndarray:
        """
        Vektorově ověří sadu pozic `(xs, ys, yaws)` vůči globální 10cm mřížce `state_10`.
        Když `allow_unknown=False`, jakákoli buňka `UNKNOWN`, `TERRAIN_HAZARD`,
        `OBSTACLE_3D` nebo `OUTSIDE_LIMIT` (příp. mimo hranice mapy) znamená kolizi.
        """
        xs_arr = np.asarray(xs, dtype=np.float32)
        ys_arr = np.asarray(ys, dtype=np.float32)
        yaws_arr = np.asarray(yaws, dtype=np.float32)
        if xs_arr.size == 0:
            return np.zeros((0,), dtype=bool)

        c = np.cos(yaws_arr)[:, None]
        s = np.sin(yaws_arr)[:, None]
        lx = self.local_x[None, :]
        ly = self.local_y[None, :]

        wx = xs_arr[:, None] + c * lx - s * ly
        wy = ys_arr[:, None] + s * lx + c * ly

        inv_res = 1.0 / float(res_10)
        ix = np.floor((wx - float(origin_x_10)) * inv_res).astype(np.int32)
        iy = np.floor((wy - float(origin_y_10)) * inv_res).astype(np.int32)

        nx_g, ny_g = state_10.shape
        in_b = (ix >= 0) & (ix < nx_g) & (iy >= 0) & (iy < ny_g)
        ix_clip = np.clip(ix, 0, nx_g - 1)
        iy_clip = np.clip(iy, 0, ny_g - 1)
        vals = state_10[ix_clip, iy_clip]

        if allow_unknown:
            cell_ok = in_b & (
                (vals == _CELL_FREE) | (vals == _CELL_ROUGH) | (vals == _CELL_UNKNOWN)
            )
        else:
            cell_ok = in_b & ((vals == _CELL_FREE) | (vals == _CELL_ROUGH))
        return np.all(cell_ok, axis=1)

    def is_pose_free_on_grid(
        self,
        state_10: np.ndarray,
        origin_x_10: float,
        origin_y_10: float,
        res_10: float,
        x: float,
        y: float,
        yaw: float,
        allow_unknown: bool = False,
    ) -> bool:
        res = self.are_poses_free_on_grid(
            state_10,
            origin_x_10,
            origin_y_10,
            res_10,
            np.array([x], dtype=np.float32),
            np.array([y], dtype=np.float32),
            np.array([yaw], dtype=np.float32),
            allow_unknown=allow_unknown,
        )
        return bool(res[0])

    def are_poses_free_on_patch(
        self,
        cls_patch: np.ndarray,
        xs_rel: np.ndarray,
        ys_rel: np.ndarray,
        yaws_rel: np.ndarray,
        patch_size_m: float = K_PATCH_SIZE_M,
        res_m: float = K_CELL_SIZE_M,
    ) -> np.ndarray:
        """
        Ověří pozice v lokálním rámu `SurfacePatch` `(120 × 120 @ 10 cm)` proti čerstvým
        překážkám a terénním hazardům (`cls >= STEP_HAZARD`).
        `UNKNOWN` (0) ani buňky mimo patch samy neblokují (o `UNKNOWN` rozhoduje `state_10`).
        """
        xs_arr = np.asarray(xs_rel, dtype=np.float32)
        ys_arr = np.asarray(ys_rel, dtype=np.float32)
        yaws_arr = np.asarray(yaws_rel, dtype=np.float32)
        if xs_arr.size == 0:
            return np.zeros((0,), dtype=bool)

        c = np.cos(yaws_arr)[:, None]
        s = np.sin(yaws_arr)[:, None]
        lx = self.local_x[None, :]
        ly = self.local_y[None, :]

        px = xs_arr[:, None] + c * lx - s * ly
        py = ys_arr[:, None] + s * lx + c * ly

        half_p = 0.5 * float(patch_size_m)
        inv_res = 1.0 / float(res_m)
        ix = np.floor((px + half_p) * inv_res).astype(np.int32)
        iy = np.floor((py + half_p) * inv_res).astype(np.int32)

        nx_p, ny_p = cls_patch.shape
        in_b = (ix >= 0) & (ix < nx_p) & (iy >= 0) & (iy < ny_p)
        ix_clip = np.clip(ix, 0, nx_p - 1)
        iy_clip = np.clip(iy, 0, ny_p - 1)
        vals = cls_patch[ix_clip, iy_clip]

        hazard = in_b & (vals >= int(CellClass.STEP_HAZARD))
        return ~np.any(hazard, axis=1)

    @staticmethod
    def compute_signed_sweep_rad(start_yaw: float, target_yaw: float, direction: float) -> float:
        """Vrátí orientovaný úhel otočení z `start_yaw` do `target_yaw` ve směru `direction` (+1 CCW, -1 CW)."""
        raw_diff = wrap_pi(target_yaw - start_yaw)
        if abs(raw_diff) < 1e-5:
            return 0.0
        if abs(abs(raw_diff) - math.pi) < 1e-4:
            return (1.0 if direction >= 0.0 else -1.0) * math.pi
        if direction >= 0.0:
            return raw_diff if raw_diff >= 0.0 else (2.0 * math.pi + raw_diff)
        return raw_diff if raw_diff <= 0.0 else (raw_diff - 2.0 * math.pi)

    def check_turn_sweep_on_grid(
        self,
        state_10: Optional[np.ndarray],
        origin_x_10: float,
        origin_y_10: float,
        res_10: float,
        x: float,
        y: float,
        start_yaw: float,
        target_yaw: float,
        direction: float,
        step_deg: float = 10.0,
        allow_unknown: bool = False,
        cls_patch: Optional[np.ndarray] = None,
        patch_pose: Optional[Tuple[float, float, float]] = None,
    ) -> bool:
        """Ověří, zda celý oblouk otáčení na místě z `start_yaw` do `target_yaw` ve zvoleném směru nekoliduje."""
        sweep = self.compute_signed_sweep_rad(start_yaw, target_yaw, direction)
        n_ang = max(1, int(math.ceil(abs(sweep) / math.radians(max(2.0, step_deg)))))
        yaws = (start_yaw + np.linspace(0.0, sweep, n_ang + 1, dtype=np.float32)).astype(np.float32)
        xs = np.full(yaws.shape, x, dtype=np.float32)
        ys = np.full(yaws.shape, y, dtype=np.float32)

        if state_10 is not None:
            if not bool(
                np.all(
                    self.are_poses_free_on_grid(
                        state_10,
                        origin_x_10,
                        origin_y_10,
                        res_10,
                        xs,
                        ys,
                        yaws,
                        allow_unknown=allow_unknown,
                    )
                )
            ):
                return False

        if cls_patch is not None and patch_pose is not None:
            px_p, py_p, pyaw_p = patch_pose
            dx = x - px_p
            dy = y - py_p
            cp = math.cos(pyaw_p)
            sp = math.sin(pyaw_p)
            xr = cp * dx + sp * dy
            yr = -sp * dx + cp * dy
            xs_rel = np.full(yaws.shape, xr, dtype=np.float32)
            ys_rel = np.full(yaws.shape, yr, dtype=np.float32)
            yaws_rel = (yaws - pyaw_p).astype(np.float32)
            if not bool(np.all(self.are_poses_free_on_patch(cls_patch, xs_rel, ys_rel, yaws_rel))):
                return False

        return True

    def can_turn_180(
        self,
        plan_grid: "PlanningGrid",
        x: float,
        y: float,
        yaw: float,
        preferred_dir: float = -1.0,
        allow_unknown: bool = False,
        cls_patch: Optional[np.ndarray] = None,
        patch_pose: Optional[Tuple[float, float, float]] = None,
    ) -> Tuple[bool, float]:
        """
        Asymetrický test 180° otočitelnosti kolem `(x, y, yaw)`:
        projde, pokud alespoň jeden směr (CW nebo CCW) neškrtne obdélníkem 70 × 75 cm.
        Vrací `(otočitelné, zvolený_směr)`.
        """
        if plan_grid.state_10 is None:
            ix, iy = plan_grid.world_to_idx(x, y)
            if not plan_grid.in_bounds(ix, iy) or not plan_grid.cspace_free[ix, iy]:
                return False, 0.0
            ok = float(plan_grid.dist_m[ix, iy]) >= (self.r_front_m + 0.05)
            return ok, (preferred_dir if ok else 0.0)

        # Rychlé zamítnutí, pokud nejbližší překážka je blíž než zadní poloměr i po započtení 20cm kvantizace
        ix, iy = plan_grid.world_to_idx(x, y)
        if plan_grid.in_bounds(ix, iy) and float(plan_grid.dist_m[ix, iy]) < 0.20:
            return False, 0.0

        d1 = -1.0 if preferred_dir < 0.0 else 1.0
        target_yaw = wrap_pi(yaw + math.pi)
        for d_try in (d1, -d1):
            if self.check_turn_sweep_on_grid(
                plan_grid.state_10,
                plan_grid.origin_x_10,
                plan_grid.origin_y_10,
                plan_grid.res_10,
                x,
                y,
                yaw,
                target_yaw,
                direction=d_try,
                step_deg=10.0,
                allow_unknown=allow_unknown,
                cls_patch=cls_patch,
                patch_pose=patch_pose,
            ):
                return True, d_try
        return False, 0.0

    def is_segment_free_on_grid(
        self,
        state_10: np.ndarray,
        origin_x_10: float,
        origin_y_10: float,
        res_10: float,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        step_m: float = 0.12,
        allow_unknown: bool = False,
        start_skip_m: float = 0.0,
    ) -> bool:
        """Ověří, zda přímý úsek `(x0, y0) -> (x1, y1)` projde obdélníkem robota v orientaci segmentu."""
        dx = x1 - x0
        dy = y1 - y0
        dist = math.hypot(dx, dy)
        if dist < 1e-4:
            return True
        yaw = math.atan2(dy, dx)
        if dist <= start_skip_m + 1e-4:
            s_vals = np.array([dist], dtype=np.float32)
        else:
            n_steps = max(1, int(math.ceil((dist - start_skip_m) / max(0.05, step_m))))
            s_vals = np.linspace(start_skip_m, dist, n_steps + 1, dtype=np.float32)
        ux = dx / dist
        uy = dy / dist
        xs = (x0 + ux * s_vals).astype(np.float32)
        ys = (y0 + uy * s_vals).astype(np.float32)
        yaws = np.full(s_vals.shape, yaw, dtype=np.float32)
        return bool(
            np.all(
                self.are_poses_free_on_grid(
                    state_10,
                    origin_x_10,
                    origin_y_10,
                    res_10,
                    xs,
                    ys,
                    yaws,
                    allow_unknown=allow_unknown,
                )
            )
        )
