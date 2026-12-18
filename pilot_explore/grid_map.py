# pilot_explore/grid_map.py
"""
Globální 2D mapa sjízdnosti terénu pro `pilot_explore`:
- Detailní 10cm log-odds mřížka nad neinflovanou klasifikací `SurfacePatch` ze SHM.
- Striktní pravidlo potvrzení země: `UNKNOWN` nikdy nepřepisuje na `FREE`.
- Plánovací 20cm C-space mřížka bez dvojité inflace (`distance_transform_edt`).
- Extrakce vektorového polygonu hranic (`OBSTACLE_3D`, `TERRAIN_HAZARD`, `DISTANCE_LIMIT`).
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
from PIL import Image

try:
    from .shm_reader import CellClass, K_CELL_SIZE_M, K_GRID_N, K_PATCH_SIZE_M
except (ImportError, ValueError):
    from shm_reader import CellClass, K_CELL_SIZE_M, K_GRID_N, K_PATCH_SIZE_M


# Diskrétní stavy globální mapy (cell_state)
STATE_UNKNOWN = 0
STATE_FREE = 1
STATE_ROUGH = 2
STATE_TERRAIN_HAZARD = 3
STATE_OBSTACLE_3D = 4
STATE_OUTSIDE_LIMIT = 5

STATIC_WALL_LOG_ODDS = 1.65
TEMP_OBS_LOG_ODDS_CAP = 1.80
SEMI_STATIC_LOG_ODDS_CAP = 2.20
DEFAULT_STATIC_CONFIRM_SPAN_S = 20.0


@dataclass
class PlanningGrid:
    res_m: float
    size: int
    origin_x: float
    origin_y: float
    radius_m: float
    state_20: np.ndarray       # (size, size) uint8
    cspace_free: np.ndarray    # (size, size) bool
    obs_20: np.ndarray         # (size, size) bool (OBSTACLE_3D | TERRAIN_HAZARD)
    dist_m: np.ndarray         # (size, size) float32
    cost_20: np.ndarray        # (size, size) float32
    within_limit: np.ndarray   # (size, size) bool
    obs_span_20: Optional[np.ndarray] = None
    obs_last_ts_20: Optional[np.ndarray] = None
    obs_cleared_20: Optional[np.ndarray] = None
    static_confirm_span_s: float = DEFAULT_STATIC_CONFIRM_SPAN_S
    state_10: Optional[np.ndarray] = None
    res_10: float = 0.10
    origin_x_10: float = 0.0
    origin_y_10: float = 0.0

    def world_to_idx(self, x_m: float, y_m: float) -> Tuple[int, int]:
        ix = int(math.floor((x_m - self.origin_x) / self.res_m))
        iy = int(math.floor((y_m - self.origin_y) / self.res_m))
        return ix, iy

    def idx_to_world(self, ix: int, iy: int) -> Tuple[float, float]:
        x = self.origin_x + (ix + 0.5) * self.res_m
        y = self.origin_y + (iy + 0.5) * self.res_m
        return x, y

    def in_bounds(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.size and 0 <= iy < self.size

    def is_cell_free_point(self, x_m: float, y_m: float) -> bool:
        ix, iy = self.world_to_idx(x_m, y_m)
        if not self.in_bounds(ix, iy):
            return False
        s = int(self.state_20[ix, iy])
        return s in (STATE_FREE, STATE_ROUGH)


class TraversabilityGridMap:
    """
    Globální 10cm log-odds mřížka se středem v `(0, 0)` a poloměrem průzkumu `radius_m`.
    Osy: +X vpřed při startu, +Y vlevo (pravotočivé FLU).
    """

    def __init__(
        self,
        radius_m: float = 50.0,
        cell_size_m: float = 0.10,
        pad_m: float = 12.0,
        static_confirm_span_s: float = DEFAULT_STATIC_CONFIRM_SPAN_S,
    ) -> None:
        self.radius_m = float(radius_m)
        self.cell_size_m = float(cell_size_m)
        self.pad_m = float(pad_m)
        self.static_confirm_span_s = float(static_confirm_span_s)

        # Zajistíme sudý počet 10cm buněk pro přesný 2x2 downsampling na 20 cm
        n_raw = int(round(2.0 * (self.radius_m + self.pad_m) / self.cell_size_m))
        if n_raw % 2 != 0:
            n_raw += 1
        self.N = n_raw
        self.half_span_m = 0.5 * self.N * self.cell_size_m
        self.origin_x = -self.half_span_m
        self.origin_y = -self.half_span_m

        self.log_odds_3d = np.zeros((self.N, self.N), dtype=np.float32)
        self.log_odds_trav = np.zeros((self.N, self.N), dtype=np.float32)
        self.cell_state = np.zeros((self.N, self.N), dtype=np.uint8)
        self.roughness_cost = np.zeros((self.N, self.N), dtype=np.uint8)
        self.roughness_min_range_m = np.full((self.N, self.N), np.inf, dtype=np.float32)
        self.wall_first_frame = np.zeros((self.N, self.N), dtype=np.int32)
        self.obs_first_ts = np.full((self.N, self.N), -1.0, dtype=np.float32)
        self.obs_last_ts = np.full((self.N, self.N), -1.0, dtype=np.float32)
        self.obs_cleared_count = np.zeros((self.N, self.N), dtype=np.uint16)
        self._synthetic_time_s: float = 0.0

        # Předpočítaná maska kruhového limitu
        coords = self.origin_x + (np.arange(self.N, dtype=np.float32) + 0.5) * self.cell_size_m
        xx, yy = np.meshgrid(coords, coords, indexing="ij")
        self.r_grid_10 = np.hypot(xx, yy)
        self.within_limit_10 = self.r_grid_10 <= self.radius_m
        self.cell_state[~self.within_limit_10] = STATE_OUTSIDE_LIMIT

        # Předpočítané lokální souřadnice středů buněk pro 120x120 SurfacePatch
        half_patch = 0.5 * K_PATCH_SIZE_M
        loc_c = -half_patch + (np.arange(K_GRID_N, dtype=np.float32) + 0.5) * K_CELL_SIZE_M
        lx, ly = np.meshgrid(loc_c, loc_c, indexing="ij")
        self._patch_lx = lx
        self._patch_ly = ly
        self._patch_lr = np.hypot(lx, ly)
        self._patch_ang = np.arctan2(ly, lx)

        self.frames_integrated = 0

    def world_to_idx_10(self, x_m: float, y_m: float) -> Tuple[int, int]:
        ix = int(math.floor((x_m - self.origin_x) / self.cell_size_m))
        iy = int(math.floor((y_m - self.origin_y) / self.cell_size_m))
        return ix, iy

    def mark_robot_footprint_free(
        self,
        pose_x: float,
        pose_y: float,
        radius_m: float = 0.48,
        yaw_rad: float = 0.0,
    ) -> None:
        """Označí podklad pod koly a orientovaným půdorysem 70 × 75 cm jako potvrzeně sjízdný."""
        ix0, iy0 = self.world_to_idx_10(pose_x, pose_y)
        bound_r = max(float(radius_m), math.hypot(0.57, 0.37))
        r_cells = int(math.ceil(bound_r / self.cell_size_m)) + 1
        x_lo = max(0, ix0 - r_cells)
        x_hi = min(self.N, ix0 + r_cells + 1)
        y_lo = max(0, iy0 - r_cells)
        y_hi = min(self.N, iy0 + r_cells + 1)
        if x_lo >= x_hi or y_lo >= y_hi:
            return
        xs = self.origin_x + (np.arange(x_lo, x_hi, dtype=np.float32) + 0.5) * self.cell_size_m
        ys = self.origin_y + (np.arange(y_lo, y_hi, dtype=np.float32) + 0.5) * self.cell_size_m
        gxx, gyy = np.meshgrid(xs, ys, indexing="ij")
        dx = gxx - pose_x
        dy = gyy - pose_y
        cy = math.cos(yaw_rad)
        sy = math.sin(yaw_rad)
        lx = cy * dx + sy * dy
        ly = -sy * dx + cy * dy
        in_rect = (lx >= -0.22) & (lx <= 0.57) & (ly >= -0.37) & (ly <= 0.37)
        mask = (np.hypot(dx, dy) <= float(radius_m)) | in_rect
        sub_state = self.cell_state[x_lo:x_hi, y_lo:y_hi]
        sub_lt = self.log_odds_trav[x_lo:x_hi, y_lo:y_hi]
        sub_l3 = self.log_odds_3d[x_lo:x_hi, y_lo:y_hi]
        sub_rc = self.roughness_cost[x_lo:x_hi, y_lo:y_hi]
        sub_rr = self.roughness_min_range_m[x_lo:x_hi, y_lo:y_hi]
        protected = (
            (sub_state == STATE_OUTSIDE_LIMIT)
            | (sub_state == STATE_OBSTACLE_3D)
            | (sub_state == STATE_TERRAIN_HAZARD)
        )
        apply_m = mask & (~protected)
        sub_lt[apply_m] = np.maximum(-4.0, sub_lt[apply_m] - 1.5)
        sub_l3[apply_m] = np.maximum(-4.0, sub_l3[apply_m] - 1.5)
        sub_state[apply_m] = STATE_FREE
        sub_rc[apply_m] = 0
        sub_rr[apply_m] = 0.0

    def _mark_under_chassis_free(self, pose_x: float, pose_y: float, pose_yaw_rad: float) -> None:
        """
        Udrží buňky přímo pod fyzickým šasi robota (`UNKNOWN` ze self-masky) označené jako `FREE`,
        aby robot nezanechával za sebou stín `UNKNOWN`. Nikdy nepřepisuje překážky ani hazardy.
        """
        ix0, iy0 = self.world_to_idx_10(pose_x, pose_y)
        r_cells = int(math.ceil(0.65 / self.cell_size_m)) + 1
        x_lo = max(0, ix0 - r_cells)
        x_hi = min(self.N, ix0 + r_cells + 1)
        y_lo = max(0, iy0 - r_cells)
        y_hi = min(self.N, iy0 + r_cells + 1)
        if x_lo >= x_hi or y_lo >= y_hi:
            return
        xs = self.origin_x + (np.arange(x_lo, x_hi, dtype=np.float32) + 0.5) * self.cell_size_m
        ys = self.origin_y + (np.arange(y_lo, y_hi, dtype=np.float32) + 0.5) * self.cell_size_m
        gxx, gyy = np.meshgrid(xs, ys, indexing="ij")
        dx = gxx - pose_x
        dy = gyy - pose_y
        cy = math.cos(pose_yaw_rad)
        sy = math.sin(pose_yaw_rad)
        lx = cy * dx + sy * dy
        ly = -sy * dx + cy * dy
        in_chassis = (lx >= -0.18) & (lx <= 0.52) & (ly >= -0.32) & (ly <= 0.32)

        sub_state = self.cell_state[x_lo:x_hi, y_lo:y_hi]
        sub_lt = self.log_odds_trav[x_lo:x_hi, y_lo:y_hi]
        sub_rc = self.roughness_cost[x_lo:x_hi, y_lo:y_hi]
        sub_rr = self.roughness_min_range_m[x_lo:x_hi, y_lo:y_hi]
        sub_within = self.within_limit_10[x_lo:x_hi, y_lo:y_hi]
        apply_m = in_chassis & (sub_state == STATE_UNKNOWN) & sub_within
        if np.any(apply_m):
            sub_lt[apply_m] = np.minimum(sub_lt[apply_m], -1.0)
            sub_state[apply_m] = STATE_FREE
            sub_rc[apply_m] = 0
            sub_rr[apply_m] = 0.0

    def _carve_dynamic_obstacles(
        self,
        pose_x: float,
        pose_y: float,
        pose_yaw_rad: float,
        cls_arr: np.ndarray,
        protect_old_walls: bool = False,
        min_old_wall_age_frames: int = 40,
    ) -> None:
        """
        Prostřelí 2D paprsky k platným vzdálenějším dopadům (až 5,8 m) a sníží `log_odds_3d`
        dřívějším `STATE_OBSTACLE_3D` buňkám před dopadem (mazání lidí / mobilních překážek).
        Prázdné úseky bez odrazu (`UNKNOWN`) se nikdy neoznačují jako `FREE`.
        """
        valid_hits = (
            (cls_arr == CellClass.OBSTACLE)
            | (cls_arr == CellClass.OVERHANG)
            | (cls_arr == CellClass.SMOOTH)
            | (cls_arr == CellClass.MEDIUM)
            | (cls_arr == CellClass.ROUGH)
        )
        if not np.any(valid_hits):
            return

        two_pi = 2.0 * math.pi
        inv_bin = 360.0 / two_pi
        b_all = np.floor((self._patch_ang[valid_hits] + pose_yaw_rad + math.pi) * inv_bin).astype(np.int32) % 360
        ray_max_r = np.zeros(360, dtype=np.float32)
        np.maximum.at(ray_max_r, b_all, self._patch_lr[valid_hits])

        obs_min_r = np.full(360, np.inf, dtype=np.float32)
        obs_mask = (cls_arr == CellClass.OBSTACLE) | (cls_arr == CellClass.OVERHANG)
        if np.any(obs_mask):
            b_obs = np.floor((self._patch_ang[obs_mask] + pose_yaw_rad + math.pi) * inv_bin).astype(np.int32) % 360
            np.minimum.at(obs_min_r, b_obs, self._patch_lr[obs_mask])
        obs_min_safe = np.minimum(obs_min_r, np.minimum(np.roll(obs_min_r, 1), np.roll(obs_min_r, -1)))
        carve_limit = np.minimum(ray_max_r, obs_min_safe) - 0.30

        ix0, iy0 = self.world_to_idx_10(pose_x, pose_y)
        r_cells = int(math.ceil(6.2 / self.cell_size_m))
        x_lo = max(0, ix0 - r_cells)
        x_hi = min(self.N, ix0 + r_cells + 1)
        y_lo = max(0, iy0 - r_cells)
        y_hi = min(self.N, iy0 + r_cells + 1)
        if x_lo >= x_hi or y_lo >= y_hi:
            return

        sub_state = self.cell_state[x_lo:x_hi, y_lo:y_hi]
        ox_rel, oy_rel = np.where(sub_state == STATE_OBSTACLE_3D)
        if len(ox_rel) == 0:
            return

        cx = (x_lo + ox_rel).astype(np.int32)
        cy = (y_lo + oy_rel).astype(np.int32)
        dx = self.origin_x + (cx.astype(np.float32) + 0.5) * self.cell_size_m - float(pose_x)
        dy = self.origin_y + (cy.astype(np.float32) + 0.5) * self.cell_size_m - float(pose_y)
        r_c = np.hypot(dx, dy)
        b_c = np.floor((np.arctan2(dy, dx) + math.pi) * inv_bin).astype(np.int32) % 360

        carve_m = (r_c >= 0.45) & (r_c <= carve_limit[b_c])
        if protect_old_walls and np.any(carve_m):
            wff = self.wall_first_frame[cx, cy]
            old_static = (
                (self.log_odds_3d[cx, cy] >= STATIC_WALL_LOG_ODDS)
                & (self.obs_cleared_count[cx, cy] == 0)
                & (wff > 0)
                & ((self.frames_integrated + 1 - wff) >= min_old_wall_age_frames)
            )
            carve_m = carve_m & (~old_static)
        if np.any(carve_m):
            ccx = cx[carve_m]
            ccy = cy[carve_m]
            was_obs = self.log_odds_3d[ccx, ccy] >= 0.85
            self.log_odds_3d[ccx, ccy] = np.maximum(-1.5, self.log_odds_3d[ccx, ccy] - 0.75)
            cleared_now = was_obs & (self.log_odds_3d[ccx, ccy] < 0.85)
            if np.any(cleared_now):
                clx = ccx[cleared_now]
                cly = ccy[cleared_now]
                self.obs_cleared_count[clx, cly] = np.minimum(65535, self.obs_cleared_count[clx, cly] + 1)
                self.obs_first_ts[clx, cly] = -1.0
                self.obs_last_ts[clx, cly] = -1.0
            self._reclassify_cells(ccx, ccy)

    def integrate_surface_patch(
        self,
        pose_x: float,
        pose_y: float,
        pose_yaw_rad: float,
        cls_grid: np.ndarray,
        roughness_mm: Optional[np.ndarray] = None,
        max_ground_range_m: float = 2.5,
        max_roughness_range_m: float = 2.0,
        protect_old_walls: bool = False,
        now_s: Optional[float] = None,
    ) -> None:
        """
        Vektorově promítne 120×120 neinflovaný lokální `SurfacePatch` do globální 10cm mapy.
        Buňky `UNKNOWN` (0) se ignorují (striktní pravidlo potvrzení země).
        """
        if now_s is not None:
            t_now = float(now_s)
            self._synthetic_time_s = max(self._synthetic_time_s, t_now)
        else:
            self._synthetic_time_s += 0.12
            t_now = self._synthetic_time_s

        cls_arr = np.asarray(cls_grid, dtype=np.uint8)
        self._carve_dynamic_obstacles(
            pose_x, pose_y, pose_yaw_rad, cls_arr, protect_old_walls=protect_old_walls
        )
        valid_mask = cls_arr != CellClass.UNKNOWN
        if not np.any(valid_mask):
            return

        # Terénní / sjízdné třídy bereme do max_ground_range_m, svislé 3D překážky v celém dosahu patche
        is_obs = (cls_arr == CellClass.OBSTACLE) | (cls_arr == CellClass.OVERHANG)
        in_range = is_obs | (self._patch_lr <= max_ground_range_m)
        mask = valid_mask & in_range
        if not np.any(mask):
            return

        lx = self._patch_lx[mask]
        ly = self._patch_ly[mask]
        lr = self._patch_lr[mask]
        cvals = cls_arr[mask]
        rvals = roughness_mm[mask] if roughness_mm is not None else None

        cy = math.cos(pose_yaw_rad)
        sy = math.sin(pose_yaw_rad)
        wx = pose_x + cy * lx - sy * ly
        wy = pose_y + sy * lx + cy * ly

        gx = np.floor((wx - self.origin_x) / self.cell_size_m).astype(np.int32)
        gy = np.floor((wy - self.origin_y) / self.cell_size_m).astype(np.int32)
        in_grid = (gx >= 0) & (gx < self.N) & (gy >= 0) & (gy < self.N)
        if not np.any(in_grid):
            return

        gx = gx[in_grid]
        gy = gy[in_grid]
        lr = lr[in_grid]
        cvals = cvals[in_grid]
        if rvals is not None:
            rvals = rvals[in_grid]

        # Sloučíme duplicitní dopady do stejných globálních buněk konzervativní prioritou:
        # priorita: OBSTACLE(4) > TERRAIN_HAZARD(3) > ROUGH(2) > FREE(1)
        flat_idx = gx.astype(np.int64) * self.N + gy.astype(np.int64)

        m_obs = (cvals == CellClass.OBSTACLE) | (cvals == CellClass.OVERHANG)
        m_haz = (
            (cvals == CellClass.STEP_HAZARD)
            | (cvals == CellClass.SLOPE_HAZARD)
            | (cvals == CellClass.NEGATIVE_DROP)
        )
        m_free = (cvals == CellClass.SMOOTH) | (cvals == CellClass.MEDIUM) | (cvals == CellClass.ROUGH)

        if np.any(m_free):
            u_free = np.unique(flat_idx[m_free])
            ufx, ufy = u_free // self.N, u_free % self.N
            self.log_odds_trav[ufx, ufy] = np.clip(self.log_odds_trav[ufx, ufy] - 0.45, -4.0, 4.0)
            was_obs_f = self.log_odds_3d[ufx, ufy] >= 0.85
            if protect_old_walls:
                wff = self.wall_first_frame[ufx, ufy]
                old_static = (
                    (self.log_odds_3d[ufx, ufy] >= STATIC_WALL_LOG_ODDS)
                    & (self.obs_cleared_count[ufx, ufy] == 0)
                    & (wff > 0)
                    & ((self.frames_integrated + 1 - wff) >= 40)
                )
                l3_dec = np.where(old_static, self.log_odds_3d[ufx, ufy], self.log_odds_3d[ufx, ufy] - 0.25)
                self.log_odds_3d[ufx, ufy] = np.clip(l3_dec, -4.0, 4.0)
            else:
                self.log_odds_3d[ufx, ufy] = np.clip(self.log_odds_3d[ufx, ufy] - 0.25, -4.0, 4.0)

            cleared_f = was_obs_f & (self.log_odds_3d[ufx, ufy] < 0.85)
            if np.any(cleared_f):
                cfx2 = ufx[cleared_f]
                cfy2 = ufy[cleared_f]
                self.obs_cleared_count[cfx2, cfy2] = np.minimum(65535, self.obs_cleared_count[cfx2, cfy2] + 1)
                self.obs_first_ts[cfx2, cfy2] = -1.0
                self.obs_last_ts[cfx2, cfy2] = -1.0
            washed_f = (self.log_odds_3d[ufx, ufy] < 0.0) & (self.obs_first_ts[ufx, ufy] >= 0.0)
            if np.any(washed_f):
                self.obs_first_ts[ufx[washed_f], ufy[washed_f]] = -1.0
                self.obs_last_ts[ufx[washed_f], ufy[washed_f]] = -1.0

            fx = gx[m_free]
            fy = gy[m_free]
            flr = lr[m_free]
            fc = cvals[m_free]
            order = np.argsort(-flr, kind="mergesort")
            fx_ord = fx[order]
            fy_ord = fy[order]
            flr_ord = flr[order]
            fc_ord = fc[order]
            if rvals is not None:
                rcost = np.clip((rvals[m_free][order].astype(np.int32) * 40) // 70, 0, 50).astype(np.uint8)
                rcost = np.where(fc_ord == CellClass.ROUGH, np.maximum(rcost, 25), rcost)
            else:
                rcost = np.where(fc_ord == CellClass.ROUGH, 35, 0).astype(np.uint8)

            close_m = (flr_ord <= max_roughness_range_m) & (
                flr_ord <= self.roughness_min_range_m[fx_ord, fy_ord] + 0.15
            )
            if np.any(close_m):
                cfx = fx_ord[close_m]
                cfy = fy_ord[close_m]
                self.roughness_cost[cfx, cfy] = rcost[close_m]
                self.roughness_min_range_m[cfx, cfy] = np.minimum(
                    self.roughness_min_range_m[cfx, cfy], flr_ord[close_m]
                )

            self._reclassify_cells(ufx, ufy)

        if np.any(m_haz):
            u_haz = np.unique(flat_idx[m_haz])
            uhx, uhy = u_haz // self.N, u_haz % self.N
            self.log_odds_trav[uhx, uhy] = np.clip(self.log_odds_trav[uhx, uhy] + 0.95, -4.0, 4.0)
            self._reclassify_cells(uhx, uhy)

        if np.any(m_obs):
            obs_idx = flat_idx[m_obs]
            obs_lr = lr[m_obs]
            u_obs, inv = np.unique(obs_idx, return_inverse=True)
            min_lr_u = np.full(len(u_obs), np.inf, dtype=np.float32)
            np.minimum.at(min_lr_u, inv, obs_lr)
            inc = np.where(min_lr_u <= 2.8, 0.65, 0.50).astype(np.float32)

            uox, uoy = u_obs // self.N, u_obs % self.N
            first_ts = self.obs_first_ts[uox, uoy]
            new_obs_m = first_ts < 0.0
            if np.any(new_obs_m):
                self.obs_first_ts[uox[new_obs_m], uoy[new_obs_m]] = t_now
            self.obs_last_ts[uox, uoy] = t_now

            span_s = np.maximum(0.0, t_now - self.obs_first_ts[uox, uoy])
            cleared = self.obs_cleared_count[uox, uoy]
            cap_l3 = np.where(
                span_s < self.static_confirm_span_s,
                TEMP_OBS_LOG_ODDS_CAP,
                np.where(cleared > 0, SEMI_STATIC_LOG_ODDS_CAP, 4.0),
            ).astype(np.float32)

            cur_l3 = self.log_odds_3d[uox, uoy]
            self.log_odds_3d[uox, uoy] = np.where(cur_l3 < cap_l3, np.minimum(cap_l3, cur_l3 + inc), cur_l3)
            self._reclassify_cells(uox, uoy)

        self._mark_under_chassis_free(pose_x, pose_y, pose_yaw_rad)
        self.frames_integrated += 1

    def _reclassify_cells(
        self,
        ux: np.ndarray,
        uy: np.ndarray,
        mark_rough_hint: Optional[np.ndarray] = None,
        gx_all: Optional[np.ndarray] = None,
        gy_all: Optional[np.ndarray] = None,
    ) -> None:
        l3 = self.log_odds_3d[ux, uy]
        lt = self.log_odds_trav[ux, uy]
        rc = self.roughness_cost[ux, uy]
        within = self.within_limit_10[ux, uy]

        new_state = np.where(lt >= -0.05, STATE_UNKNOWN, STATE_FREE).astype(np.uint8)
        new_state[(new_state == STATE_FREE) & (rc >= 25)] = STATE_ROUGH
        new_state[lt >= 0.65] = STATE_TERRAIN_HAZARD
        new_state[l3 >= 0.85] = STATE_OBSTACLE_3D
        new_state[~within & (l3 < 0.85) & (lt < 0.65)] = STATE_OUTSIDE_LIMIT
        self.cell_state[ux, uy] = new_state

        newly_static = (l3 >= STATIC_WALL_LOG_ODDS) & (self.wall_first_frame[ux, uy] == 0)
        if np.any(newly_static):
            self.wall_first_frame[ux[newly_static], uy[newly_static]] = self.frames_integrated + 1
        cleared_wall = l3 < 0.85
        if np.any(cleared_wall):
            self.wall_first_frame[ux[cleared_wall], uy[cleared_wall]] = 0

        if mark_rough_hint is not None and gx_all is not None and gy_all is not None and np.any(mark_rough_hint):
            rx = gx_all[mark_rough_hint]
            ry = gy_all[mark_rough_hint]
            cur = self.cell_state[rx, ry]
            self.cell_state[rx, ry] = np.where(cur == STATE_FREE, STATE_ROUGH, cur)

    def build_planning_grid(self, hard_radius_m: float = 0.34, soft_radius_m: float = 0.90) -> PlanningGrid:
        """
        Vytvoří plánovací 20cm C-space mřížku worst-case downsamplingem 2×2 z 10cm mapy.
        Zabraňuje dvojité inflaci, protože vstupní `SurfacePatch` je neinflovaný.
        """
        n2 = self.N // 2
        res2 = self.cell_size_m * 2.0
        blocks = self.cell_state.reshape(n2, 2, n2, 2)
        rblocks = self.roughness_cost.reshape(n2, 2, n2, 2)

        has_obs3d = np.any(blocks == STATE_OBSTACLE_3D, axis=(1, 3))
        has_haz = np.any(blocks == STATE_TERRAIN_HAZARD, axis=(1, 3))
        has_rough = np.any(blocks == STATE_ROUGH, axis=(1, 3))
        has_free = np.any(blocks == STATE_FREE, axis=(1, 3))
        all_outside = np.all(blocks == STATE_OUTSIDE_LIMIT, axis=(1, 3))

        state_20 = np.full((n2, n2), STATE_UNKNOWN, dtype=np.uint8)
        state_20[all_outside] = STATE_OUTSIDE_LIMIT
        state_20[has_free] = STATE_FREE
        state_20[has_rough] = STATE_ROUGH
        state_20[has_haz] = STATE_TERRAIN_HAZARD
        state_20[has_obs3d] = STATE_OBSTACLE_3D

        coords2 = self.origin_x + (np.arange(n2, dtype=np.float32) + 0.5) * res2
        xx2, yy2 = np.meshgrid(coords2, coords2, indexing="ij")
        within_limit = np.hypot(xx2, yy2) <= self.radius_m

        obs_20 = (state_20 == STATE_OBSTACLE_3D) | (state_20 == STATE_TERRAIN_HAZARD)
        if np.any(obs_20):
            dist_m = cv2.distanceTransform(
                (~obs_20).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE
            ).astype(np.float32) * float(res2)
        else:
            dist_m = np.full((n2, n2), 999.0, dtype=np.float32)

        known_trav = (state_20 == STATE_FREE) | (state_20 == STATE_ROUGH)
        cspace_free = known_trav & (dist_m > float(hard_radius_m)) & within_limit

        max_rough = np.max(rblocks, axis=(1, 3)).astype(np.float32)
        cushion = np.clip((soft_radius_m - dist_m) / max(0.1, soft_radius_m - hard_radius_m), 0.0, 1.0)
        cost_20 = (1.0 + 3.5 * (cushion ** 2) + 0.02 * max_rough).astype(np.float32)

        obs3d_10 = self.cell_state == STATE_OBSTACLE_3D
        span_10 = np.where(
            obs3d_10 & (self.obs_first_ts >= 0.0),
            np.maximum(0.0, self.obs_last_ts - self.obs_first_ts),
            0.0,
        ).astype(np.float32)
        last_10 = np.where(obs3d_10, self.obs_last_ts, -1.0).astype(np.float32)
        obs_span_20 = np.max(span_10.reshape(n2, 2, n2, 2), axis=(1, 3))
        obs_last_ts_20 = np.max(last_10.reshape(n2, 2, n2, 2), axis=(1, 3))
        obs_cleared_20 = np.max(self.obs_cleared_count.reshape(n2, 2, n2, 2), axis=(1, 3))

        return PlanningGrid(
            res_m=res2,
            size=n2,
            origin_x=self.origin_x,
            origin_y=self.origin_y,
            radius_m=self.radius_m,
            state_20=state_20,
            cspace_free=cspace_free,
            obs_20=obs_20,
            dist_m=dist_m,
            cost_20=cost_20,
            within_limit=within_limit,
            obs_span_20=obs_span_20,
            obs_last_ts_20=obs_last_ts_20,
            obs_cleared_20=obs_cleared_20,
            static_confirm_span_s=self.static_confirm_span_s,
            state_10=self.cell_state.copy(),
            res_10=self.cell_size_m,
            origin_x_10=self.origin_x,
            origin_y_10=self.origin_y,
        )

    def compute_stats(self) -> Dict[str, Any]:
        cell_area = self.cell_size_m * self.cell_size_m
        within = self.within_limit_10
        trav = np.sum(within & ((self.cell_state == STATE_FREE) | (self.cell_state == STATE_ROUGH)))
        haz = np.sum(within & (self.cell_state == STATE_TERRAIN_HAZARD))
        obs = np.sum(within & (self.cell_state == STATE_OBSTACLE_3D))
        explored = trav + haz + obs
        target_area = math.pi * (self.radius_m ** 2)
        explored_m2 = float(explored * cell_area)
        return {
            "explored_area_m2": round(explored_m2, 2),
            "explored_ratio": round(explored_m2 / max(1e-6, target_area), 4),
            "traversable_m2": round(float(trav * cell_area), 2),
            "hazard_m2": round(float(haz * cell_area), 2),
            "obstacle_m2": round(float(obs * cell_area), 2),
            "target_circle_m2": round(target_area, 2),
            "frames_integrated": self.frames_integrated,
        }

    def extract_boundary_summary(self) -> Dict[str, Any]:
        """Extrahuje zjednodušené uzavřené polygony prozkoumané plochy a statistiku typů hranic."""
        trav_mask = (
            self.within_limit_10
            & ((self.cell_state == STATE_FREE) | (self.cell_state == STATE_ROUGH))
        ).astype(np.uint8)

        contours, _ = cv2.findContours(trav_mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
        polygons: List[Dict[str, Any]] = []
        eps_px = max(1.0, 0.25 / self.cell_size_m)

        # Spočítáme příčiny ukončení podél okrajových buněk traverzibilní plochy
        st = self.cell_state
        eroded = cv2.erode(trav_mask, np.ones((3, 3), dtype=np.uint8))
        edge_mask = (trav_mask == 1) & (eroded == 0)
        ex, ey = np.where(edge_mask)

        cause_counts = {
            "OBSTACLE_3D": 0,
            "TERRAIN_HAZARD": 0,
            "DISTANCE_LIMIT": 0,
            "UNKNOWN_EDGE": 0,
        }
        for ix, iy in zip(ex, ey):
            nb_vals = st[max(0, ix - 1) : min(self.N, ix + 2), max(0, iy - 1) : min(self.N, iy + 2)]
            if np.any(nb_vals == STATE_OBSTACLE_3D):
                cause_counts["OBSTACLE_3D"] += 1
            elif np.any(nb_vals == STATE_TERRAIN_HAZARD):
                cause_counts["TERRAIN_HAZARD"] += 1
            elif self.r_grid_10[ix, iy] >= self.radius_m - 0.35 or np.any(nb_vals == STATE_OUTSIDE_LIMIT):
                cause_counts["DISTANCE_LIMIT"] += 1
            else:
                cause_counts["UNKNOWN_EDGE"] += 1

        for cnt in contours:
            area_m2 = float(cv2.contourArea(cnt)) * (self.cell_size_m ** 2)
            if area_m2 < 0.25:
                continue
            approx = cv2.approxPolyDP(cnt, eps_px, True)
            pts_m = []
            # OpenCV má osu col=Y, row=X při mapování numpy (X, Y)
            for p in approx[:, 0, :]:
                col_y = float(p[0])
                row_x = float(p[1])
                wx = round(self.origin_x + (row_x + 0.5) * self.cell_size_m, 3)
                wy = round(self.origin_y + (col_y + 0.5) * self.cell_size_m, 3)
                pts_m.append([wx, wy])
            polygons.append({"area_m2": round(area_m2, 2), "points_m": pts_m})

        total_edges = max(1, sum(cause_counts.values()))
        dominant_cause = max(cause_counts.items(), key=lambda kv: kv[1])[0]
        return {
            "radius_limit_m": self.radius_m,
            "polygon_count": len(polygons),
            "boundary_complete": cause_counts["UNKNOWN_EDGE"] < max(8, int(0.03 * total_edges)),
            "dominant_cause": dominant_cause,
            "edge_causes": cause_counts,
            "polygons": polygons,
        }

    def save_outputs(
        self,
        out_dir: Path,
        trajectory_xy: List[Tuple[float, float]],
        summary_extra: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, str]:
        out_dir.mkdir(parents=True, exist_ok=True)
        stats = self.compute_stats()
        boundary = self.extract_boundary_summary()

        # 1. Komprimovaná matice NumPy
        npz_path = out_dir / "map_final.npz"
        meta = {
            "radius_m": self.radius_m,
            "cell_size_m": self.cell_size_m,
            "N": self.N,
            "origin_x": self.origin_x,
            "origin_y": self.origin_y,
        }
        np.savez_compressed(
            npz_path,
            cell_state=self.cell_state,
            log_odds_trav=self.log_odds_trav,
            log_odds_3d=self.log_odds_3d,
            roughness_cost=self.roughness_cost,
            meta_json=json.dumps(meta),
        )

        # 2. Hranice
        poly_path = out_dir / "boundary_polygon.json"
        with open(poly_path, "w", encoding="utf-8") as f:
            json.dump(boundary, f, indent=2, ensure_ascii=False)

        # 3. Náhled PNG (RGB)
        # X nahoru (otáčíme row tak, aby +X bylo nahoře a +Y vlevo = standardní robotický pohled shora)
        img = np.full((self.N, self.N, 3), 120, dtype=np.uint8)  # Šedá UNKNOWN
        img[self.cell_state == STATE_OUTSIDE_LIMIT] = (70, 70, 80)
        img[self.cell_state == STATE_FREE] = (70, 195, 95)
        img[self.cell_state == STATE_ROUGH] = (230, 200, 60)
        img[self.cell_state == STATE_TERRAIN_HAZARD] = (240, 125, 30)
        img[self.cell_state == STATE_OBSTACLE_3D] = (220, 45, 45)

        # Kruhový limit R_limit modře
        lim_ring = np.abs(self.r_grid_10 - self.radius_m) <= self.cell_size_m * 0.8
        img[lim_ring] = (70, 150, 255)

        # Trajektorie robota bíle
        for tx, ty in trajectory_xy:
            ix, iy = self.world_to_idx_10(tx, ty)
            if 0 <= ix < self.N and 0 <= iy < self.N:
                img[ix, iy] = (255, 255, 255)

        # Převedení na pohled s +X nahoru a +Y vlevo (np rotace)
        img_disp = np.flip(img, axis=(0, 1))
        png_path = out_dir / "map_preview.png"
        Image.fromarray(img_disp, mode="RGB").save(png_path)

        # 4. Souhrn
        summary = {
            **stats,
            "boundary_complete": boundary["boundary_complete"],
            "dominant_cause": boundary["dominant_cause"],
            "polygon_count": boundary["polygon_count"],
        }
        if summary_extra:
            summary.update(summary_extra)
        sum_path = out_dir / "explore_summary.json"
        with open(sum_path, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2, ensure_ascii=False)

        return {
            "npz": str(npz_path),
            "polygon": str(poly_path),
            "preview": str(png_path),
            "summary": str(sum_path),
        }
