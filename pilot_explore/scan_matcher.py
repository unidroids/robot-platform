# pilot_explore/scan_matcher.py
"""
2D korelační scan-to-map lokalizace a detekce uzavření smyčky (loop closure)
nad globální 10cm statickou mapou `TraversabilityGridMap` (čistě NumPy + OpenCV, bez SciPy).

- Průběžná korekce (`local`): malá oprava pózy proti statickým zdem v okolí robota.
  V rovném koridoru bez kolmých rysů koriguje přes spektrální analýzu 2×2 Hessiánu
  pouze příčnou polohu a úhel (`yaw`), aby nebojovala s podélnou odometrií.
- Uzavření smyčky (`loop_closure`): při návratu do dříve zmapovaných chodeb nebo T-křižovatek
  prohledá širší okolí (±2,0 m, ±12°) vůči starým potvrzeným zdem a vrátí pózu na mapu.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np

try:
    from .grid_map import STATIC_WALL_LOG_ODDS, STATE_OBSTACLE_3D, TraversabilityGridMap
    from .pose_tracker import wrap_pi
    from .shm_reader import CellClass
except (ImportError, ValueError):
    from grid_map import STATIC_WALL_LOG_ODDS, STATE_OBSTACLE_3D, TraversabilityGridMap
    from pose_tracker import wrap_pi
    from shm_reader import CellClass


@dataclass
class ScanMatchResult:
    accepted: bool = False
    mode: str = "none"  # "none", "local", "loop_closure"
    corrected_x: float = 0.0
    corrected_y: float = 0.0
    corrected_yaw: float = 0.0
    dx: float = 0.0
    dy: float = 0.0
    dyaw_rad: float = 0.0
    score_before: float = 0.0
    score_after: float = 0.0
    inlier_before: float = 0.0
    inlier_after: float = 0.0
    observability_2d: bool = False
    protect_old_walls: bool = False
    skip_integration: bool = False
    reason: str = ""


class ScanToMapMatcher:
    def __init__(
        self,
        local_interval_s: float = 0.45,
        loop_interval_s: float = 1.5,
        loop_cooldown_after_snap_s: float = 3.0,
        min_local_traveled_m: float = 1.0,
        min_loop_traveled_m: float = 10.0,
        min_local_frames: int = 65,
        min_loop_frames: int = 90,
        min_wall_age_local: int = 60,
        min_wall_age_loop: int = 80,
        sigma_fine_m: float = 0.18,
        sigma_coarse_m: float = 0.25,
        inlier_dist_m: float = 0.18,
        local_blend_alpha: float = 0.35,
        max_local_step_m: float = 0.15,
        max_local_step_deg: float = 2.0,
        max_wz_deg_s: float = 15.0,
    ) -> None:
        self.local_interval_s = float(local_interval_s)
        self.loop_interval_s = float(loop_interval_s)
        self.loop_cooldown_after_snap_s = float(loop_cooldown_after_snap_s)
        self.min_local_traveled_m = float(min_local_traveled_m)
        self.min_loop_traveled_m = float(min_loop_traveled_m)
        self.min_local_frames = int(min_local_frames)
        self.min_loop_frames = int(min_loop_frames)
        self.min_wall_age_local = int(min_wall_age_local)
        self.min_wall_age_loop = int(min_wall_age_loop)
        self.sigma_fine_m = float(sigma_fine_m)
        self.sigma_coarse_m = float(sigma_coarse_m)
        self.inlier_dist_m = float(inlier_dist_m)
        self.local_blend_alpha = float(local_blend_alpha)
        self.max_local_step_m = float(max_local_step_m)
        self.max_local_step_rad = math.radians(float(max_local_step_deg))
        self.max_wz_rad_s = math.radians(float(max_wz_deg_s))

        self._last_local_ts = -1e9
        self._last_loop_try_ts = -1e9
        self._last_loop_snap_ts = -1e9
        self._pending_loop_candidate: Optional[Tuple[float, float, float, float]] = None
        self._pending_skip_count = 0

    def reset(self) -> None:
        self._last_local_ts = -1e9
        self._last_loop_try_ts = -1e9
        self._last_loop_snap_ts = -1e9
        self._pending_loop_candidate = None
        self._pending_skip_count = 0

    @staticmethod
    def _extract_scan_wall_points(
        grid_map: TraversabilityGridMap, cls_arr: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        mask = (
            ((cls_arr == CellClass.OBSTACLE) | (cls_arr == CellClass.OVERHANG))
            & (grid_map._patch_lr >= 0.50)
            & (grid_map._patch_lr <= 5.50)
        )
        lx = grid_map._patch_lx[mask].astype(np.float32)
        ly = grid_map._patch_ly[mask].astype(np.float32)
        n = len(lx)
        if n < 18:
            return np.empty(0, dtype=np.float32), np.empty(0, dtype=np.float32)
        if n > 200:
            idx = np.linspace(0, n - 1, 200, dtype=np.int32)
            lx = lx[idx]
            ly = ly[idx]
        return lx, ly

    @staticmethod
    def _build_local_dist_crop(
        grid_map: TraversabilityGridMap,
        pose_x: float,
        pose_y: float,
        window_m: float,
        min_age_frames: int,
    ) -> Tuple[int, int, int, np.ndarray]:
        ix0, iy0 = grid_map.world_to_idx_10(pose_x, pose_y)
        r_cells = int(math.ceil(window_m / grid_map.cell_size_m))
        x_lo = max(0, ix0 - r_cells)
        x_hi = min(grid_map.N, ix0 + r_cells + 1)
        y_lo = max(0, iy0 - r_cells)
        y_hi = min(grid_map.N, iy0 + r_cells + 1)
        if x_lo >= x_hi or y_lo >= y_hi:
            return 0, 0, 0, np.empty((0, 0), dtype=np.float32)

        sub_state = grid_map.cell_state[x_lo:x_hi, y_lo:y_hi]
        sub_l3 = grid_map.log_odds_3d[x_lo:x_hi, y_lo:y_hi]
        sub_wff = grid_map.wall_first_frame[x_lo:x_hi, y_lo:y_hi]
        sub_cleared = grid_map.obs_cleared_count[x_lo:x_hi, y_lo:y_hi]
        wall_mask = (
            (sub_state == STATE_OBSTACLE_3D)
            & (sub_l3 >= STATIC_WALL_LOG_ODDS)
            & (sub_cleared == 0)
            & (sub_wff > 0)
            & ((grid_map.frames_integrated + 1 - sub_wff) >= min_age_frames)
        )
        if np.any(wall_mask):
            wall_conn = (sub_state == STATE_OBSTACLE_3D) & (sub_cleared == 0)
            sub_first = grid_map.obs_first_ts[x_lo:x_hi, y_lo:y_hi]
            sub_last = grid_map.obs_last_ts[x_lo:x_hi, y_lo:y_hi]
            confirmed_span = (sub_first >= 0.0) & ((sub_last - sub_first) >= grid_map.static_confirm_span_s)
            num_cc, labels, stats, _ = cv2.connectedComponentsWithStats(wall_conn.astype(np.uint8), connectivity=8)
            if num_cc > 1:
                areas = stats[:, cv2.CC_STAT_AREA]
                keep_cc = np.zeros(num_cc, dtype=bool)
                keep_cc[1:] = areas[1:] >= 6
                if np.any(confirmed_span):
                    conf_labels = np.unique(labels[wall_mask & confirmed_span])
                    conf_labels = conf_labels[conf_labels > 0]
                    if len(conf_labels) > 0:
                        keep_cc[conf_labels] = True
                wall_mask = wall_mask & keep_cc[labels]
        wall_count = int(np.count_nonzero(wall_mask))
        if wall_count == 0:
            return 0, x_lo, y_lo, np.empty((0, 0), dtype=np.float32)

        dist_m = (
            cv2.distanceTransform(
                (~wall_mask).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE
            ).astype(np.float32)
            * float(grid_map.cell_size_m)
        )
        return wall_count, x_lo, y_lo, dist_m

    @staticmethod
    def _eval_single_bilinear(
        dist_m: np.ndarray,
        score_grid: np.ndarray,
        lx: np.ndarray,
        ly: np.ndarray,
        x: float,
        y: float,
        yaw: float,
        origin_x: float,
        origin_y: float,
        cell_size: float,
        x_lo: int,
        y_lo: int,
        inlier_dist_m: float,
    ) -> Tuple[float, float]:
        h, w = dist_m.shape
        if h < 2 or w < 2 or len(lx) == 0:
            return 0.0, 0.0
        c = math.cos(yaw)
        s = math.sin(yaw)
        wx = x + c * lx - s * ly
        wy = y + s * lx + c * ly
        fx = (wx - origin_x) / cell_size - 0.5 - x_lo
        fy = (wy - origin_y) / cell_size - 0.5 - y_lo

        valid = (fx >= 0.0) & (fx < h - 1.0) & (fy >= 0.0) & (fy < w - 1.0)
        if not np.any(valid):
            return 0.0, 0.0

        fx_v = fx[valid]
        fy_v = fy[valid]
        ix0 = np.floor(fx_v).astype(np.int32)
        iy0 = np.floor(fy_v).astype(np.int32)
        ux = fx_v - ix0
        uy = fy_v - iy0
        ix1 = ix0 + 1
        iy1 = iy0 + 1

        w00 = (1.0 - ux) * (1.0 - uy)
        w10 = ux * (1.0 - uy)
        w01 = (1.0 - ux) * uy
        w11 = ux * uy

        sc_v = (
            w00 * score_grid[ix0, iy0]
            + w10 * score_grid[ix1, iy0]
            + w01 * score_grid[ix0, iy1]
            + w11 * score_grid[ix1, iy1]
        )
        dm_v = (
            w00 * dist_m[ix0, iy0]
            + w10 * dist_m[ix1, iy0]
            + w01 * dist_m[ix0, iy1]
            + w11 * dist_m[ix1, iy1]
        )
        n_tot = float(len(lx))
        mean_score = float(np.sum(sc_v) / n_tot)
        inlier_ratio = float(np.count_nonzero(dm_v <= inlier_dist_m) / n_tot)
        return mean_score, inlier_ratio

    @staticmethod
    def _eval_grid_batch(
        score_grid: np.ndarray,
        lx: np.ndarray,
        ly: np.ndarray,
        pose_x: float,
        pose_y: float,
        pose_yaw: float,
        origin_x: float,
        origin_y: float,
        cell_size: float,
        x_lo: int,
        y_lo: int,
        dyaws_rad: np.ndarray,
        dxs: np.ndarray,
        dys: np.ndarray,
        pen_xy: float,
        pen_yaw: float,
    ) -> Tuple[np.ndarray, np.ndarray]:
        h, w = score_grid.shape
        n_yaw = len(dyaws_rad)
        n_dx = len(dxs)
        n_dy = len(dys)
        raw_vol = np.zeros((n_yaw, n_dx, n_dy), dtype=np.float32)
        inv_cs = 1.0 / cell_size
        base_fx_off = (pose_x - origin_x) * inv_cs - 0.5 - x_lo
        base_fy_off = (pose_y - origin_y) * inv_cs - 0.5 - y_lo
        dxs_cells = (dxs * inv_cs).astype(np.float32)[:, None, None]
        dys_cells = (dys * inv_cs).astype(np.float32)[None, :, None]
        inv_n = 1.0 / float(len(lx))

        for ai, dyaw in enumerate(dyaws_rad):
            yaw = pose_yaw + float(dyaw)
            c = math.cos(yaw)
            s = math.sin(yaw)
            rx = (c * lx - s * ly) * inv_cs
            ry = (s * lx + c * ly) * inv_cs

            fx = base_fx_off + dxs_cells + rx[None, None, :]
            fy = base_fy_off + dys_cells + ry[None, None, :]
            ix = np.rint(fx).astype(np.int32)
            iy = np.rint(fy).astype(np.int32)
            valid = (ix >= 0) & (ix < h) & (iy >= 0) & (iy < w)
            ix_c = np.clip(ix, 0, h - 1)
            iy_c = np.clip(iy, 0, w - 1)
            vals = np.where(valid, score_grid[ix_c, iy_c], 0.0)
            raw_vol[ai] = np.sum(vals, axis=2) * inv_n

        dist_pen = pen_xy * np.hypot(dxs[:, None], dys[None, :])[None, :, :]
        yaw_pen = pen_yaw * np.abs(dyaws_rad)[:, None, None]
        pen_vol = raw_vol - (dist_pen + yaw_pen).astype(np.float32)
        return raw_vol, pen_vol

    def _refine_fine(
        self,
        dist_m: np.ndarray,
        score_grid: np.ndarray,
        lx: np.ndarray,
        ly: np.ndarray,
        base_x: float,
        base_y: float,
        base_yaw: float,
        origin_x: float,
        origin_y: float,
        cell_size: float,
        x_lo: int,
        y_lo: int,
        search_xy_m: float,
        step_xy_m: float,
        search_yaw_deg: float,
        step_yaw_deg: float,
        ref_x: float,
        ref_y: float,
        ref_yaw: float,
        pen_xy: float,
        pen_yaw: float,
    ) -> Tuple[float, float, float, float, float]:
        h, w = dist_m.shape
        n_xy = int(round(search_xy_m / step_xy_m))
        dxs = np.linspace(-n_xy * step_xy_m, n_xy * step_xy_m, 2 * n_xy + 1, dtype=np.float32)
        dys = dxs
        n_yaw = int(round(search_yaw_deg / step_yaw_deg))
        dyaws_rad = np.radians(
            np.linspace(-n_yaw * step_yaw_deg, n_yaw * step_yaw_deg, 2 * n_yaw + 1, dtype=np.float32)
        )

        inv_cs = 1.0 / cell_size
        base_fx_off = (base_x - origin_x) * inv_cs - 0.5 - x_lo
        base_fy_off = (base_y - origin_y) * inv_cs - 0.5 - y_lo
        dxs_cells = (dxs * inv_cs).astype(np.float32)[:, None, None]
        dys_cells = (dys * inv_cs).astype(np.float32)[None, :, None]
        inv_n = 1.0 / float(len(lx))

        best_pen = -1e9
        best_pose = (base_x, base_y, base_yaw)
        best_raw = 0.0

        for dyaw in dyaws_rad:
            yaw = wrap_pi(base_yaw + float(dyaw))
            c = math.cos(yaw)
            s = math.sin(yaw)
            rx = (c * lx - s * ly) * inv_cs
            ry = (s * lx + c * ly) * inv_cs

            fx = base_fx_off + dxs_cells + rx[None, None, :]
            fy = base_fy_off + dys_cells + ry[None, None, :]
            valid = (fx >= 0.0) & (fx < h - 1.0) & (fy >= 0.0) & (fy < w - 1.0)
            fx_c = np.clip(fx, 0.0, max(0.0, h - 1.001))
            fy_c = np.clip(fy, 0.0, max(0.0, w - 1.001))
            ix0 = np.floor(fx_c).astype(np.int32)
            iy0 = np.floor(fy_c).astype(np.int32)
            ux = fx_c - ix0
            uy = fy_c - iy0
            ix1 = np.minimum(ix0 + 1, h - 1)
            iy1 = np.minimum(iy0 + 1, w - 1)

            interp = (
                (1.0 - ux) * (1.0 - uy) * score_grid[ix0, iy0]
                + ux * (1.0 - uy) * score_grid[ix1, iy0]
                + (1.0 - ux) * uy * score_grid[ix0, iy1]
                + ux * uy * score_grid[ix1, iy1]
            )
            vals = np.where(valid, interp, 0.0)
            raw_grid = np.sum(vals, axis=2) * inv_n

            cand_x = base_x + dxs[:, None]
            cand_y = base_y + dys[None, :]
            p_xy = pen_xy * np.hypot(cand_x - ref_x, cand_y - ref_y)
            p_yaw = pen_yaw * abs(wrap_pi(yaw - ref_yaw))
            pen_grid = raw_grid - p_xy - p_yaw

            flat_idx = int(np.argmax(pen_grid))
            ix_b, iy_b = divmod(flat_idx, len(dys))
            val_pen = float(pen_grid[ix_b, iy_b])
            if val_pen > best_pen:
                best_pen = val_pen
                best_raw = float(raw_grid[ix_b, iy_b])
                best_pose = (float(base_x + dxs[ix_b]), float(base_y + dys[iy_b]), yaw)

        bx, by, byaw = best_pose
        _, inlier = self._eval_single_bilinear(
            dist_m,
            score_grid,
            lx,
            ly,
            bx,
            by,
            byaw,
            origin_x,
            origin_y,
            cell_size,
            x_lo,
            y_lo,
            self.inlier_dist_m,
        )
        return bx, by, byaw, best_raw, inlier

    def _compute_observability(
        self,
        dist_m: np.ndarray,
        score_grid: np.ndarray,
        lx: np.ndarray,
        ly: np.ndarray,
        x: float,
        y: float,
        yaw: float,
        origin_x: float,
        origin_y: float,
        cell_size: float,
        x_lo: int,
        y_lo: int,
        h_m: float = 0.30,
        dyaw_deg: float = 5.0,
    ) -> Tuple[float, float, float, np.ndarray, np.ndarray]:
        def ev(dx: float, dy: float, dy_rad: float = 0.0) -> float:
            sc, _ = self._eval_single_bilinear(
                dist_m,
                score_grid,
                lx,
                ly,
                x + dx,
                y + dy,
                wrap_pi(yaw + dy_rad),
                origin_x,
                origin_y,
                cell_size,
                x_lo,
                y_lo,
                self.inlier_dist_m,
            )
            return sc

        s0 = ev(0.0, 0.0, 0.0)
        s_px = ev(h_m, 0.0)
        s_mx = ev(-h_m, 0.0)
        s_py = ev(0.0, h_m)
        s_my = ev(0.0, -h_m)
        s_pp = ev(h_m, h_m)
        s_pm = ev(h_m, -h_m)
        s_mp = ev(-h_m, h_m)
        s_mm = ev(-h_m, -h_m)

        dy_r = math.radians(dyaw_deg)
        s_pyaw = ev(0.0, 0.0, dy_r)
        s_myaw = ev(0.0, 0.0, -dy_r)

        h2 = h_m * h_m
        hxx = (2.0 * s0 - s_px - s_mx) / h2
        hyy = (2.0 * s0 - s_py - s_my) / h2
        hxy = (s_pm + s_mp - s_pp - s_mm) / (4.0 * h2)

        hess = np.array([[hxx, hxy], [hxy, hyy]], dtype=np.float64)
        eigvals, eigvecs = np.linalg.eigh(hess)
        order = np.argsort(eigvals)[::-1]
        lam1 = float(eigvals[order[0]])
        lam2 = float(eigvals[order[1]])
        v1 = eigvecs[:, order[0]].astype(np.float64)
        v2 = eigvecs[:, order[1]].astype(np.float64)

        denom = max(0.30, s0)
        rel_drop1 = (0.5 * max(0.0, lam1) * h2) / denom
        rel_drop2 = (0.5 * max(0.0, lam2) * h2) / denom
        rel_yaw_drop = (s0 - 0.5 * (s_pyaw + s_myaw)) / denom

        w1 = float(np.clip((rel_drop1 - 0.16) / 0.11, 0.0, 1.0))
        w2 = float(np.clip((rel_drop2 - 0.16) / 0.11, 0.0, 1.0))
        w_yaw = float(np.clip((rel_yaw_drop - 0.04) / 0.08, 0.0, 1.0))
        return w1, w2, w_yaw, v1, v2

    def _inlier_side_counts(
        self,
        dist_m: np.ndarray,
        lx: np.ndarray,
        ly: np.ndarray,
        x: float,
        y: float,
        yaw: float,
        axis_vec: np.ndarray,
        origin_x: float,
        origin_y: float,
        cell_size: float,
        x_lo: int,
        y_lo: int,
        min_offset_m: float = 0.35,
    ) -> Tuple[int, int]:
        h, w = dist_m.shape
        c = math.cos(yaw)
        s = math.sin(yaw)
        wx = x + c * lx - s * ly
        wy = y + s * lx + c * ly
        fx = (wx - origin_x) / cell_size - 0.5 - x_lo
        fy = (wy - origin_y) / cell_size - 0.5 - y_lo
        valid = (fx >= 0.0) & (fx < h - 1.0) & (fy >= 0.0) & (fy < w - 1.0)
        if not np.any(valid):
            return 0, 0
        fx_v = fx[valid]
        fy_v = fy[valid]
        ix0 = np.floor(fx_v).astype(np.int32)
        iy0 = np.floor(fy_v).astype(np.int32)
        ux = fx_v - ix0
        uy = fy_v - iy0
        dm = (
            (1.0 - ux) * (1.0 - uy) * dist_m[ix0, iy0]
            + ux * (1.0 - uy) * dist_m[ix0 + 1, iy0]
            + (1.0 - ux) * uy * dist_m[ix0, iy0 + 1]
            + ux * uy * dist_m[ix0 + 1, iy0 + 1]
        )
        inl = dm <= self.inlier_dist_m
        if not np.any(inl):
            return 0, 0
        proj = (wx[valid][inl] - x) * float(axis_vec[0]) + (wy[valid][inl] - y) * float(axis_vec[1])
        pos_cnt = int(np.count_nonzero(proj > min_offset_m))
        neg_cnt = int(np.count_nonzero(proj < -min_offset_m))
        return pos_cnt, neg_cnt

    def _try_loop_closure(
        self,
        grid_map: TraversabilityGridMap,
        lx: np.ndarray,
        ly: np.ndarray,
        pose_x: float,
        pose_y: float,
        pose_yaw: float,
        now: float,
    ) -> Tuple[Optional[ScanMatchResult], bool]:
        wall_count, x_lo, y_lo, dist_m = self._build_local_dist_crop(
            grid_map, pose_x, pose_y, window_m=9.0, min_age_frames=self.min_wall_age_loop
        )
        if wall_count < 40:
            self._pending_loop_candidate = None
            self._pending_skip_count = 0
            return None, False

        score_fine = np.exp(-0.5 * (dist_m / self.sigma_fine_m) ** 2).astype(np.float32)
        score_cur, inl_cur = self._eval_single_bilinear(
            dist_m,
            score_fine,
            lx,
            ly,
            pose_x,
            pose_y,
            pose_yaw,
            grid_map.origin_x,
            grid_map.origin_y,
            grid_map.cell_size_m,
            x_lo,
            y_lo,
            self.inlier_dist_m,
        )
        drift_suspected = score_cur < 0.58 and inl_cur < 0.58
        has_fresh_pending = (
            self._pending_loop_candidate is not None
            and (now - self._pending_loop_candidate[3]) <= 2.5
        )
        due = (now - self._last_loop_try_ts) >= self.loop_interval_s or has_fresh_pending
        if not due or (score_cur >= 0.72 and inl_cur >= 0.70):
            if score_cur >= 0.72 and inl_cur >= 0.70:
                self._pending_loop_candidate = None
                self._pending_skip_count = 0
            return None, drift_suspected

        self._last_loop_try_ts = now
        score_coarse = np.exp(-0.5 * (dist_m / self.sigma_coarse_m) ** 2).astype(np.float32)
        dxs = np.linspace(-2.0, 2.0, 21, dtype=np.float32)
        dys = dxs
        dyaws_deg = np.linspace(-12.0, 12.0, 9, dtype=np.float32)
        dyaws_rad = np.radians(dyaws_deg).astype(np.float32)

        raw_vol, pen_vol = self._eval_grid_batch(
            score_coarse,
            lx,
            ly,
            pose_x,
            pose_y,
            pose_yaw,
            grid_map.origin_x,
            grid_map.origin_y,
            grid_map.cell_size_m,
            x_lo,
            y_lo,
            dyaws_rad,
            dxs,
            dys,
            pen_xy=0.005,
            pen_yaw=0.005,
        )

        # Top-3 odlišná maxima (NMS >= 0.50 m nebo >= 5°)
        work_pen = pen_vol.copy()
        dx_g = dxs[None, :, None]
        dy_g = dys[None, None, :]
        dyaw_g = dyaws_rad[:, None, None]
        peaks = []
        for _ in range(3):
            flat_b = int(np.argmax(work_pen))
            ai, xi, yi = np.unravel_index(flat_b, work_pen.shape)
            if float(work_pen[ai, xi, yi]) < 0.35:
                break
            peaks.append((ai, xi, yi))
            sep_xy = np.hypot(dx_g - dxs[xi], dy_g - dys[yi])
            sep_yaw = np.abs(dyaw_g - dyaws_rad[ai])
            suppress = (sep_xy < 0.55) & (sep_yaw < math.radians(8.0))
            work_pen[suppress] = -1e9

        if not peaks:
            self._pending_loop_candidate = None
            self._pending_skip_count = 0
            return None, drift_suspected

        best_cand = None
        for ai, xi, yi in peaks:
            bx, by, byaw, b_sc, b_inl = self._refine_fine(
                dist_m,
                score_fine,
                lx,
                ly,
                pose_x + float(dxs[xi]),
                pose_y + float(dys[yi]),
                wrap_pi(pose_yaw + float(dyaws_rad[ai])),
                grid_map.origin_x,
                grid_map.origin_y,
                grid_map.cell_size_m,
                x_lo,
                y_lo,
                search_xy_m=0.15,
                step_xy_m=0.05,
                search_yaw_deg=2.0,
                step_yaw_deg=0.5,
                ref_x=pose_x,
                ref_y=pose_y,
                ref_yaw=pose_yaw,
                pen_xy=0.005,
                pen_yaw=0.005,
            )
            if best_cand is None or b_sc > best_cand[3]:
                best_cand = (bx, by, byaw, b_sc, b_inl, (ai, xi, yi))

        bx, by, byaw, _, _, (win_ai, win_xi, win_yi) = best_cand
        w1, w2, w_yaw, v1, v2 = self._compute_observability(
            dist_m,
            score_fine,
            lx,
            ly,
            bx,
            by,
            byaw,
            grid_map.origin_x,
            grid_map.origin_y,
            grid_map.cell_size_m,
            x_lo,
            y_lo,
        )

        raw_dx = bx - pose_x
        raw_dy = by - pose_y
        raw_dyaw = wrap_pi(byaw - pose_yaw)
        p1 = raw_dx * float(v1[0]) + raw_dy * float(v1[1])
        p2 = raw_dx * float(v2[0]) + raw_dy * float(v2[1])
        dx_p = w1 * p1 * float(v1[0]) + w2 * p2 * float(v2[0])
        dy_p = w1 * p1 * float(v1[1]) + w2 * p2 * float(v2[1])
        dyaw_p = w_yaw * raw_dyaw
        if (
            abs(raw_dx) >= 1.95
            or abs(raw_dy) >= 1.95
            or abs(raw_dyaw) >= math.radians(11.5)
            or abs(dyaw_p) > math.radians(10.5)
        ):
            self._pending_loop_candidate = None
            self._pending_skip_count = 0
            return None, drift_suspected

        tx = pose_x + dx_p
        ty = pose_y + dy_p
        tyaw = wrap_pi(pose_yaw + dyaw_p)
        final_score, final_inlier = self._eval_single_bilinear(
            dist_m,
            score_fine,
            lx,
            ly,
            tx,
            ty,
            tyaw,
            grid_map.origin_x,
            grid_map.origin_y,
            grid_map.cell_size_m,
            x_lo,
            y_lo,
            self.inlier_dist_m,
        )
        inl_cnt = int(round(final_inlier * len(lx)))
        is_2d = w1 >= 0.5 and w2 >= 0.5

        geom_ok = False
        if is_2d:
            geom_ok = final_score >= 0.68 and final_inlier >= 0.65 and inl_cnt >= 22
        elif w1 >= 0.5 and w_yaw >= 0.4:
            pos_cnt, neg_cnt = self._inlier_side_counts(
                dist_m,
                lx,
                ly,
                tx,
                ty,
                tyaw,
                v1,
                grid_map.origin_x,
                grid_map.origin_y,
                grid_map.cell_size_m,
                x_lo,
                y_lo,
                min_offset_m=0.35,
            )
            min_side = max(4, int(0.15 * inl_cnt))
            both_sides = pos_cnt >= min_side and neg_cnt >= min_side
            geom_ok = both_sides and final_score >= 0.72 and final_inlier >= 0.72 and inl_cnt >= 24

        jump_ok = math.hypot(dx_p, dy_p) >= 0.20 or abs(dyaw_p) >= math.radians(2.0)
        gain_ok = (final_score - score_cur) >= 0.16 and (final_inlier - inl_cur) >= 0.15

        if not (geom_ok and jump_ok and gain_ok):
            self._pending_loop_candidate = None
            self._pending_skip_count = 0
            return None, drift_suspected

        # Kontrola jednoznačnosti na hrubé i jemné mřížce proti jinému prostorovému maximu
        win_raw = float(raw_vol[win_ai, win_xi, win_yi])
        ddx = dx_g - dxs[win_xi]
        ddy = dy_g - dys[win_yi]
        ddyaw = np.abs(dyaw_g - dyaws_rad[win_ai])
        if is_2d:
            far_mask = (np.hypot(ddx, ddy) >= 0.60) | (ddyaw >= math.radians(9.0))
            min_margin = 0.05
        else:
            proj_v1 = np.abs(ddx * float(v1[0]) + ddy * float(v1[1]))
            far_mask = (proj_v1 >= 0.50) | (ddyaw >= math.radians(9.0))
            min_margin = 0.05
        if np.any(far_mask):
            sec_flat = int(np.argmax(np.where(far_mask, raw_vol, -1.0)))
            s_ai, s_xi, s_yi = np.unravel_index(sec_flat, raw_vol.shape)
            second_peak = float(raw_vol[s_ai, s_xi, s_yi])
            if (win_raw - second_peak) < min_margin:
                sec_fine, _ = self._eval_single_bilinear(
                    dist_m,
                    score_fine,
                    lx,
                    ly,
                    pose_x + float(dxs[s_xi]),
                    pose_y + float(dys[s_yi]),
                    wrap_pi(pose_yaw + float(dyaws_rad[s_ai])),
                    grid_map.origin_x,
                    grid_map.origin_y,
                    grid_map.cell_size_m,
                    x_lo,
                    y_lo,
                    self.inlier_dist_m,
                )
                if (final_score - sec_fine) < min_margin:
                    self._pending_loop_candidate = None
                    self._pending_skip_count = 0
                    return None, True

        high_conf = final_score >= 0.76 and final_inlier >= 0.75 and (final_score - score_cur) >= 0.22
        if not high_conf:
            cand = self._pending_loop_candidate
            confirmed = (
                cand is not None
                and (now - cand[3]) <= 2.5
                and math.hypot(tx - cand[0], ty - cand[1]) <= 0.35
                and abs(wrap_pi(tyaw - cand[2])) <= math.radians(3.5)
            )
            if not confirmed:
                self._pending_loop_candidate = (tx, ty, tyaw, now)
                self._pending_skip_count += 1
                return (
                    ScanMatchResult(
                        accepted=False,
                        mode="none",
                        corrected_x=pose_x,
                        corrected_y=pose_y,
                        corrected_yaw=pose_yaw,
                        score_before=score_cur,
                        score_after=final_score,
                        inlier_before=inl_cur,
                        inlier_after=final_inlier,
                        observability_2d=is_2d,
                        protect_old_walls=True,
                        skip_integration=(self._pending_skip_count <= 2),
                        reason="loop_pending_confirm",
                    ),
                    True,
                )

        self._pending_loop_candidate = None
        self._pending_skip_count = 0
        self._last_loop_snap_ts = now
        self._last_local_ts = now
        return (
            ScanMatchResult(
                accepted=True,
                mode="loop_closure",
                corrected_x=tx,
                corrected_y=ty,
                corrected_yaw=tyaw,
                dx=dx_p,
                dy=dy_p,
                dyaw_rad=dyaw_p,
                score_before=score_cur,
                score_after=final_score,
                inlier_before=inl_cur,
                inlier_after=final_inlier,
                observability_2d=is_2d,
                protect_old_walls=False,
                skip_integration=False,
                reason="ok",
            ),
            False,
        )

    def _try_local_match(
        self,
        grid_map: TraversabilityGridMap,
        lx: np.ndarray,
        ly: np.ndarray,
        pose_x: float,
        pose_y: float,
        pose_yaw: float,
        now: float,
        protect_old_walls: bool,
    ) -> ScanMatchResult:
        base_res = ScanMatchResult(
            corrected_x=pose_x,
            corrected_y=pose_y,
            corrected_yaw=pose_yaw,
            protect_old_walls=protect_old_walls,
        )
        if (now - self._last_local_ts) < self.local_interval_s:
            return base_res
        self._last_local_ts = now

        wall_count, x_lo, y_lo, dist_m = self._build_local_dist_crop(
            grid_map, pose_x, pose_y, window_m=7.5, min_age_frames=self.min_wall_age_local
        )
        if wall_count < 25:
            return base_res

        score_fine = np.exp(-0.5 * (dist_m / self.sigma_fine_m) ** 2).astype(np.float32)
        score_cur, inl_cur = self._eval_single_bilinear(
            dist_m,
            score_fine,
            lx,
            ly,
            pose_x,
            pose_y,
            pose_yaw,
            grid_map.origin_x,
            grid_map.origin_y,
            grid_map.cell_size_m,
            x_lo,
            y_lo,
            self.inlier_dist_m,
        )

        score_coarse = np.exp(-0.5 * (dist_m / 0.22) ** 2).astype(np.float32)
        dxs = np.array([-0.40, -0.20, 0.0, 0.20, 0.40], dtype=np.float32)
        dys = dxs
        dyaws_rad = np.radians(np.array([-4.0, -2.0, 0.0, 2.0, 4.0], dtype=np.float32))
        _, pen_vol = self._eval_grid_batch(
            score_coarse,
            lx,
            ly,
            pose_x,
            pose_y,
            pose_yaw,
            grid_map.origin_x,
            grid_map.origin_y,
            grid_map.cell_size_m,
            x_lo,
            y_lo,
            dyaws_rad,
            dxs,
            dys,
            pen_xy=0.015,
            pen_yaw=0.015,
        )
        ai, xi, yi = np.unravel_index(int(np.argmax(pen_vol)), pen_vol.shape)
        bx, by, byaw, best_sc, best_inl = self._refine_fine(
            dist_m,
            score_fine,
            lx,
            ly,
            pose_x + float(dxs[xi]),
            pose_y + float(dys[yi]),
            wrap_pi(pose_yaw + float(dyaws_rad[ai])),
            grid_map.origin_x,
            grid_map.origin_y,
            grid_map.cell_size_m,
            x_lo,
            y_lo,
            search_xy_m=0.12,
            step_xy_m=0.04,
            search_yaw_deg=1.5,
            step_yaw_deg=0.5,
            ref_x=pose_x,
            ref_y=pose_y,
            ref_yaw=pose_yaw,
            pen_xy=0.015,
            pen_yaw=0.015,
        )

        if best_sc < 0.55 or best_inl < 0.55 or (best_sc - score_cur) < 0.015:
            base_res.score_before = score_cur
            base_res.inlier_before = inl_cur
            base_res.reason = "low_gain_or_score"
            return base_res

        w1, w2, w_yaw, v1, v2 = self._compute_observability(
            dist_m,
            score_fine,
            lx,
            ly,
            bx,
            by,
            byaw,
            grid_map.origin_x,
            grid_map.origin_y,
            grid_map.cell_size_m,
            x_lo,
            y_lo,
        )
        is_2d = w1 >= 0.5 and w2 >= 0.5
        if w1 < 0.5 and w_yaw < 0.5:
            base_res.score_before = score_cur
            base_res.inlier_before = inl_cur
            base_res.reason = "unobservable"
            return base_res

        raw_dx = bx - pose_x
        raw_dy = by - pose_y
        raw_dyaw = wrap_pi(byaw - pose_yaw)
        p1 = raw_dx * float(v1[0]) + raw_dy * float(v1[1])
        p2 = raw_dx * float(v2[0]) + raw_dy * float(v2[1])
        dx_p = w1 * p1 * float(v1[0]) + w2 * p2 * float(v2[0])
        dy_p = w1 * p1 * float(v1[1]) + w2 * p2 * float(v2[1])
        dyaw_p = w_yaw * raw_dyaw

        alpha = self.local_blend_alpha
        dx_b = alpha * dx_p
        dy_b = alpha * dy_p
        step_m = math.hypot(dx_b, dy_b)
        if step_m > self.max_local_step_m and step_m > 1e-6:
            scale = self.max_local_step_m / step_m
            dx_b *= scale
            dy_b *= scale
        dyaw_b = float(np.clip(alpha * dyaw_p, -self.max_local_step_rad, self.max_local_step_rad))

        if math.hypot(dx_b, dy_b) < 0.008 and abs(dyaw_b) < math.radians(0.15):
            base_res.score_before = score_cur
            base_res.inlier_before = inl_cur
            base_res.observability_2d = is_2d
            base_res.reason = "tiny_step"
            return base_res

        tx = pose_x + dx_b
        ty = pose_y + dy_b
        tyaw = wrap_pi(pose_yaw + dyaw_b)
        sc_after, inl_after = self._eval_single_bilinear(
            dist_m,
            score_fine,
            lx,
            ly,
            tx,
            ty,
            tyaw,
            grid_map.origin_x,
            grid_map.origin_y,
            grid_map.cell_size_m,
            x_lo,
            y_lo,
            self.inlier_dist_m,
        )
        if sc_after < score_cur + 0.005:
            base_res.score_before = score_cur
            base_res.score_after = sc_after
            base_res.observability_2d = is_2d
            base_res.reason = "rejected_after_proj"
            return base_res

        return ScanMatchResult(
            accepted=True,
            mode="local",
            corrected_x=tx,
            corrected_y=ty,
            corrected_yaw=tyaw,
            dx=dx_b,
            dy=dy_b,
            dyaw_rad=dyaw_b,
            score_before=score_cur,
            score_after=sc_after,
            inlier_before=inl_cur,
            inlier_after=inl_after,
            observability_2d=is_2d,
            protect_old_walls=protect_old_walls,
            skip_integration=False,
            reason="ok",
        )

    def match(
        self,
        grid_map: TraversabilityGridMap,
        pose_x: float,
        pose_y: float,
        pose_yaw: float,
        cls_grid: np.ndarray,
        traveled_m: float,
        now: float,
        wz_rad_s: float = 0.0,
    ) -> ScanMatchResult:
        if abs(wz_rad_s) > self.max_wz_rad_s:
            return ScanMatchResult(
                corrected_x=pose_x,
                corrected_y=pose_y,
                corrected_yaw=pose_yaw,
                reason="high_wz",
            )
        cls_arr = np.asarray(cls_grid, dtype=np.uint8)
        lx, ly = self._extract_scan_wall_points(grid_map, cls_arr)
        if len(lx) == 0:
            return ScanMatchResult(corrected_x=pose_x, corrected_y=pose_y, corrected_yaw=pose_yaw)

        protect_old = False
        if (
            traveled_m >= self.min_loop_traveled_m
            and grid_map.frames_integrated >= self.min_loop_frames
            and (now - self._last_loop_snap_ts) >= self.loop_cooldown_after_snap_s
        ):
            loop_res, protect_old = self._try_loop_closure(
                grid_map, lx, ly, pose_x, pose_y, pose_yaw, now
            )
            if loop_res is not None:
                return loop_res

        if traveled_m >= self.min_local_traveled_m and grid_map.frames_integrated >= self.min_local_frames:
            return self._try_local_match(
                grid_map, lx, ly, pose_x, pose_y, pose_yaw, now, protect_old
            )

        return ScanMatchResult(
            corrected_x=pose_x,
            corrected_y=pose_y,
            corrected_yaw=pose_yaw,
            protect_old_walls=protect_old,
        )
