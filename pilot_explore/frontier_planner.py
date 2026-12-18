# pilot_explore/frontier_planner.py
"""
Plánovač frontierů a navigačních cest pro `pilot_explore`:
- Detekce hranic mezi potvrzenou `FREE`/`ROUGH` zemí a `UNKNOWN` buňkami uvnitř `radius_m`.
- Shlukování frontierů a dělení dlouhých oblouků na dílčí segmenty.
- Generování pozorovacích bodů (Viewpoints) v bezpečném `C_SPACE_FREE` s Bresenham viditelností.
- Wavefront Dijkstra (jeden průchod pro všechny dosažitelné viewpointy i návrat domů).
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

try:
    from .footprint import RobotFootprint
    from .grid_map import PlanningGrid, STATE_FREE, STATE_OBSTACLE_3D, STATE_ROUGH, STATE_UNKNOWN
    from .pose_tracker import wrap_pi
except (ImportError, ValueError):
    from footprint import RobotFootprint
    from grid_map import PlanningGrid, STATE_FREE, STATE_OBSTACLE_3D, STATE_ROUGH, STATE_UNKNOWN
    from pose_tracker import wrap_pi


@dataclass
class FrontierTarget:
    cluster_id: int
    viewpoint_x: float
    viewpoint_y: float
    viewpoint_yaw_rad: float
    frontier_x: float
    frontier_y: float
    gain_cells: int
    path_dist_m: float
    path_xy: List[Tuple[float, float]]
    is_boundary: bool
    score: float
    is_recheck: bool = False


def _bresenham_cells(x0: int, y0: int, x1: int, y1: int) -> List[Tuple[int, int]]:
    cells = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    cx, cy = x0, y0
    while True:
        cells.append((cx, cy))
        if cx == x1 and cy == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            cx += sx
        if e2 < dx:
            err += dx
            cy += sy
    return cells


class FrontierExplorer:
    def __init__(
        self,
        radius_m: float = 50.0,
        viewpoint_clearance_m: float = 0.44,
        blacklist_ttl_s: float = 120.0,
        keep_right: bool = True,
        right_wall_target_m: float = 0.70,
        right_wall_min_m: float = 0.60,
        left_passing_target_m: float = 1.30,
        right_wall_max_detect_m: float = 2.60,
        right_pref_bonus: float = 1.5,
        enable_barrier_recheck: bool = True,
        recheck_wait_s: float = 15.0,
        recheck_fragment_wait_s: float = 4.0,
    ) -> None:
        self.radius_m = float(radius_m)
        self.viewpoint_clearance_m = float(viewpoint_clearance_m)
        self.blacklist_ttl_s = float(blacklist_ttl_s)
        self.keep_right = bool(keep_right)
        self.right_wall_target_m = float(right_wall_target_m)
        self.right_wall_min_m = float(right_wall_min_m)
        self.left_passing_target_m = float(left_passing_target_m)
        self.right_wall_max_detect_m = float(right_wall_max_detect_m)
        self.right_pref_bonus = float(right_pref_bonus)
        self.enable_barrier_recheck = bool(enable_barrier_recheck)
        self.recheck_wait_s = float(recheck_wait_s)
        self.recheck_fragment_wait_s = float(recheck_fragment_wait_s)
        self.footprint = RobotFootprint()
        # Seznam dočasně zablokovaných oblastí (x_m, y_m, radius_m, expire_ts)
        self._blacklist: List[Tuple[float, float, float, float]] = []
        self._rechecked_regions: List[Tuple[float, float, float]] = []

    def reset(self) -> None:
        self._blacklist.clear()
        self._rechecked_regions.clear()

    def mark_rechecked(self, x_m: float, y_m: float, radius_m: float = 1.6, now: float = 0.0) -> None:
        del now
        self._rechecked_regions.append((float(x_m), float(y_m), float(radius_m)))

    def _is_rechecked(self, x_m: float, y_m: float) -> bool:
        for rx, ry, rr in self._rechecked_regions:
            if math.hypot(x_m - rx, y_m - ry) <= rr:
                return True
        return False

    def blacklist_region(self, x_m: float, y_m: float, radius_m: float = 1.2, now: float = 0.0) -> None:
        self._blacklist.append((float(x_m), float(y_m), float(radius_m), float(now + self.blacklist_ttl_s)))

    def _prune_blacklist(self, now: float) -> None:
        self._blacklist = [b for b in self._blacklist if b[3] > now]

    def _is_blacklisted(self, x_m: float, y_m: float) -> bool:
        for bx, by, br, _ in self._blacklist:
            if math.hypot(x_m - bx, y_m - by) <= br:
                return True
        return False

    def detect_frontier_clusters(
        self, plan_grid: PlanningGrid, now: float = 0.0
    ) -> List[Tuple[np.ndarray, np.ndarray]]:
        """
        Vrátí seznam shluků `(xs_idx, ys_idx)` na 20cm mřížce.
        """
        self._prune_blacklist(now)
        st = plan_grid.state_20
        known_trav = (st == STATE_FREE) | (st == STATE_ROUGH)
        unknown_in_limit = (st == STATE_UNKNOWN) & plan_grid.within_limit

        # 4-okolí UNKNOWN rozšíříme dilatací
        kernel4 = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.uint8)
        near_unknown = cv2.dilate(unknown_in_limit.astype(np.uint8), kernel4) > 0
        coords2 = plan_grid.origin_x + (np.arange(plan_grid.size, dtype=np.float32) + 0.5) * plan_grid.res_m
        xx2, yy2 = np.meshgrid(coords2, coords2, indexing="ij")
        r2 = np.hypot(xx2, yy2)

        frontier_mask = known_trav & near_unknown & (r2 <= self.radius_m - 0.30)

        # Odfiltrujeme aktivní blacklist
        if self._blacklist and np.any(frontier_mask):
            fx, fy = np.where(frontier_mask)
            for idx in range(len(fx)):
                wx, wy = plan_grid.idx_to_world(int(fx[idx]), int(fy[idx]))
                if self._is_blacklisted(wx, wy):
                    frontier_mask[fx[idx], fy[idx]] = False

        if not np.any(frontier_mask):
            return []

        num_comp, labeled = cv2.connectedComponents(frontier_mask.astype(np.uint8), connectivity=8)
        clusters: List[Tuple[np.ndarray, np.ndarray]] = []
        max_len_cells = max(6, int(round(2.4 / plan_grid.res_m)))

        for cid in range(1, num_comp):
            cx, cy = np.where(labeled == cid)
            if len(cx) < 3:
                continue
            # Případné dělení dlouhých shluků (> 2.4 m) podél hlavní osy
            span = max(int(cx.max() - cx.min()), int(cy.max() - cy.min())) * plan_grid.res_m
            if span > 2.4 and len(cx) >= max_len_cells:
                pts = np.stack([cx.astype(np.float32), cy.astype(np.float32)], axis=1)
                centered = pts - pts.mean(axis=0, keepdims=True)
                _, _, vt = np.linalg.svd(centered, full_matrices=False)
                proj = centered @ vt[0]
                n_chunks = max(2, int(math.ceil(span / 2.0)))
                bins = np.linspace(proj.min() - 1e-4, proj.max() + 1e-4, n_chunks + 1)
                for bi in range(n_chunks):
                    sel = (proj >= bins[bi]) & (proj < bins[bi + 1])
                    if np.sum(sel) >= 3:
                        clusters.append((cx[sel], cy[sel]))
            else:
                clusters.append((cx, cy))

        return clusters

    def _snap_to_mask(
        self, plan_grid: PlanningGrid, mask: np.ndarray, ix: int, iy: int, max_radius_cells: int = 4
    ) -> Optional[Tuple[int, int]]:
        if plan_grid.in_bounds(ix, iy) and mask[ix, iy]:
            return ix, iy
        best = None
        best_d2 = 1e9
        for dx in range(-max_radius_cells, max_radius_cells + 1):
            nx = ix + dx
            if nx < 0 or nx >= plan_grid.size:
                continue
            for dy in range(-max_radius_cells, max_radius_cells + 1):
                ny = iy + dy
                if ny < 0 or ny >= plan_grid.size:
                    continue
                if mask[nx, ny]:
                    d2 = dx * dx + dy * dy
                    if d2 < best_d2:
                        best_d2 = d2
                        best = (nx, ny)
        return best

    def _snap_to_cspace_free(self, plan_grid: PlanningGrid, ix: int, iy: int, max_radius_cells: int = 4) -> Optional[Tuple[int, int]]:
        return self._snap_to_mask(plan_grid, plan_grid.cspace_free, ix, iy, max_radius_cells=max_radius_cells)

    def _wavefront_dijkstra_mask(
        self,
        plan_grid: PlanningGrid,
        start_ix: int,
        start_iy: int,
        free_mask: np.ndarray,
        cost_grid: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray, Optional[Tuple[int, int]]]:
        n = plan_grid.size
        dist = np.full((n, n), np.inf, dtype=np.float32)
        parent = np.full((n, n), -1, dtype=np.int32)

        snapped = self._snap_to_mask(plan_grid, free_mask, start_ix, start_iy)
        if snapped is None:
            return dist, parent, None

        sx, sy = snapped
        dist[sx, sy] = 0.0
        pq: List[Tuple[float, int, int]] = [(0.0, sx, sy)]
        res = plan_grid.res_m

        neighbors = (
            (1, 0, res),
            (-1, 0, res),
            (0, 1, res),
            (0, -1, res),
            (1, 1, res * 1.4142135),
            (1, -1, res * 1.4142135),
            (-1, 1, res * 1.4142135),
            (-1, -1, res * 1.4142135),
        )

        while pq:
            d_cur, cx, cy = heapq.heappop(pq)
            if d_cur > dist[cx, cy] + 1e-6:
                continue
            cur_flat = cx * n + cy
            for dx, dy, step_len in neighbors:
                nx, ny = cx + dx, cy + dy
                if nx < 0 or nx >= n or ny < 0 or ny >= n:
                    continue
                if not free_mask[nx, ny]:
                    continue
                nd = d_cur + step_len * float(cost_grid[nx, ny])
                if nd < dist[nx, ny]:
                    dist[nx, ny] = nd
                    parent[nx, ny] = cur_flat
                    heapq.heappush(pq, (nd, nx, ny))

        return dist, parent, (sx, sy)

    def wavefront_dijkstra(
        self, plan_grid: PlanningGrid, start_ix: int, start_iy: int
    ) -> Tuple[np.ndarray, np.ndarray, Optional[Tuple[int, int]]]:
        """
        Jeden průchod Dijkstrova algoritmu ze startovní buňky přes všechna dosažitelná `cspace_free`.
        Vrací `(dist_m, parent_flat, start_cell)`.
        """
        return self._wavefront_dijkstra_mask(plan_grid, start_ix, start_iy, plan_grid.cspace_free, plan_grid.cost_20)

    def _reconstruct_path(
        self,
        plan_grid: PlanningGrid,
        parent: np.ndarray,
        start_cell: Tuple[int, int],
        goal_cell: Tuple[int, int],
    ) -> List[Tuple[float, float]]:
        n = plan_grid.size
        path_cells: List[Tuple[int, int]] = []
        cx, cy = goal_cell
        sx, sy = start_cell
        guard = n * n
        while guard > 0:
            path_cells.append((cx, cy))
            if cx == sx and cy == sy:
                break
            pflat = int(parent[cx, cy])
            if pflat < 0:
                break
            cx, cy = pflat // n, pflat % n
            guard -= 1
        path_cells.reverse()

        # Ředění na krok ~0.40 m (2 buňky po 20 cm) + vždy ponechat poslední bod
        if len(path_cells) <= 2:
            return [plan_grid.idx_to_world(ix, iy) for ix, iy in path_cells]

        pts = [plan_grid.idx_to_world(path_cells[0][0], path_cells[0][1])]
        last_pt = pts[0]
        for ix, iy in path_cells[1:-1]:
            wx, wy = plan_grid.idx_to_world(ix, iy)
            if math.hypot(wx - last_pt[0], wy - last_pt[1]) >= 0.38:
                pts.append((wx, wy))
                last_pt = (wx, wy)
        pts.append(plan_grid.idx_to_world(path_cells[-1][0], path_cells[-1][1]))
        return pts

    def _is_turnable_viewpoint(self, plan_grid: PlanningGrid, vx: float, vy: float, vyaw: float) -> bool:
        """Ověří, že pozice má bezkolizní půdorys 70 × 75 cm a lze se z ní otočit o 180°."""
        if plan_grid.state_10 is None:
            vix, viy = plan_grid.world_to_idx(vx, vy)
            return (
                plan_grid.in_bounds(vix, viy)
                and bool(plan_grid.cspace_free[vix, viy])
                and float(plan_grid.dist_m[vix, viy]) >= 0.40
            )
        if not self.footprint.is_pose_free_on_grid(
            plan_grid.state_10,
            plan_grid.origin_x_10,
            plan_grid.origin_y_10,
            plan_grid.res_10,
            vx,
            vy,
            vyaw,
            allow_unknown=False,
        ):
            return False
        turn_ok, _ = self.footprint.can_turn_180(plan_grid, vx, vy, vyaw, allow_unknown=False)
        return turn_ok

    def _validate_path_segments(
        self,
        plan_grid: PlanningGrid,
        path_xy: List[Tuple[float, float]],
        skip_first_m: float = 0.15,
    ) -> bool:
        """Ověří úseky naplánované trasy orientovaným obdélníkem nad 10cm mapou."""
        if plan_grid.state_10 is None or len(path_xy) < 2:
            return True
        for i in range(len(path_xy) - 1):
            x0, y0 = path_xy[i]
            x1, y1 = path_xy[i + 1]
            if not self.footprint.is_segment_free_on_grid(
                plan_grid.state_10,
                plan_grid.origin_x_10,
                plan_grid.origin_y_10,
                plan_grid.res_10,
                x0,
                y0,
                x1,
                y1,
                step_m=0.12,
                allow_unknown=False,
                start_skip_m=(skip_first_m if i == 0 else 0.0),
            ):
                return False
        return True

    def _has_line_of_sight(
        self, plan_grid: PlanningGrid, x0: float, y0: float, x1: float, y1: float
    ) -> bool:
        ix0, iy0 = plan_grid.world_to_idx(x0, y0)
        ix1, iy1 = plan_grid.world_to_idx(x1, y1)
        for ix, iy in _bresenham_cells(ix0, iy0, ix1, iy1):
            if not plan_grid.in_bounds(ix, iy):
                return False
            if plan_grid.obs_20[ix, iy]:
                return False
        return True

    @staticmethod
    def _ray_wall_dist(
        plan_grid: PlanningGrid,
        px: float,
        py: float,
        dx: float,
        dy: float,
        max_dist_m: float = 3.2,
        step_m: float = 0.10,
    ) -> Tuple[float, bool]:
        """Změří kolmou vzdálenost od `(px, py)` ve směru `(dx, dy)` k první překážce/limitu."""
        n_steps = max(1, int(round(max_dist_m / step_m)))
        for k in range(1, n_steps + 1):
            r = k * step_m
            ix, iy = plan_grid.world_to_idx(px + r * dx, py + r * dy)
            if not plan_grid.in_bounds(ix, iy) or plan_grid.obs_20[ix, iy] or not plan_grid.within_limit[ix, iy]:
                return r, True
            if int(plan_grid.state_20[ix, iy]) == STATE_UNKNOWN:
                return r, False
        return max_dist_m, False

    def _apply_keep_right_offset(
        self,
        plan_grid: PlanningGrid,
        path_xy: List[Tuple[float, float]],
    ) -> List[Tuple[float, float]]:
        """
        Posune vnitřní body trasy směrem k pravé stěně (vůle 0,30–0,50 m od pravého boku robota,
        střed ~0,70 m od pravé stěny), aby vlevo zůstalo >= 1,0 m prostoru pro chodce všude,
        kde to šířka chodby dovolí. V úzkých průchodech (< 1,5 m) drží střed.
        """
        if not self.keep_right or len(path_xy) < 3:
            return path_xy

        n = len(path_xy)
        normals: List[Tuple[float, float]] = [(0.0, 0.0)] * n
        raw_shifts: List[float] = [0.0] * n

        for i in range(1, n - 1):
            px, py = path_xy[i]
            tx = path_xy[i + 1][0] - path_xy[i - 1][0]
            ty = path_xy[i + 1][1] - path_xy[i - 1][1]
            tn = math.hypot(tx, ty)
            if tn < 1e-4:
                continue
            ux, uy = tx / tn, ty / tn
            # Pravotočivé FLU: směr jízdy (ux, uy) -> pravá normála je (uy, -ux)
            rx_n, ry_n = uy, -ux
            normals[i] = (rx_n, ry_n)

            d_right, hit_right = self._ray_wall_dist(plan_grid, px, py, rx_n, ry_n, max_dist_m=3.2)
            d_left, hit_left = self._ray_wall_dist(plan_grid, px, py, -rx_n, -ry_n, max_dist_m=3.2)
            width = d_left + d_right

            shift = 0.0
            if hit_right and d_right <= self.right_wall_max_detect_m:
                if width >= self.right_wall_target_m + self.left_passing_target_m:
                    desired_r = self.right_wall_target_m
                    shift = d_right - desired_r
                elif width >= self.right_wall_min_m + self.left_passing_target_m:
                    desired_r = max(self.right_wall_min_m, width - self.left_passing_target_m)
                    shift = d_right - desired_r
                elif width >= 1.50:
                    denom = max(1e-6, (self.right_wall_min_m + self.left_passing_target_m) - 1.50)
                    alpha = (width - 1.50) / denom
                    desired_r = (1.0 - alpha) * (0.5 * width) + alpha * self.right_wall_min_m
                    shift = d_right - desired_r
                else:
                    shift = 0.0

                if shift > 1.20:
                    shift = 1.20
                elif shift < 0.0:
                    max_left_shift = max(0.0, d_left - 0.55)
                    shift = max(shift, -min(0.60, max_left_shift))
            elif hit_left and d_left < self.left_passing_target_m and d_right > 0.85:
                shift = min(0.80, self.left_passing_target_m - d_left, max(0.0, d_right - 0.80))

            raw_shifts[i] = shift

        shifts = list(raw_shifts)
        for _ in range(2):
            nxt = [0.0] * n
            for i in range(1, n - 1):
                nxt[i] = 0.25 * shifts[i - 1] + 0.50 * shifts[i] + 0.25 * shifts[i + 1]
            shifts = nxt

        out_path: List[Tuple[float, float]] = [path_xy[0]]
        for i in range(1, n - 1):
            px, py = path_xy[i]
            rx_n, ry_n = normals[i]
            sh = shifts[i]
            if abs(sh) < 0.03 or (rx_n == 0.0 and ry_n == 0.0):
                out_path.append((px, py))
                continue

            next_orig = path_xy[i + 1]
            chosen = (px, py)
            for mult in (1.0, 0.65, 0.35):
                sx = px + mult * sh * rx_n
                sy = py + mult * sh * ry_n
                ix, iy = plan_grid.world_to_idx(sx, sy)
                if not plan_grid.in_bounds(ix, iy) or not plan_grid.cspace_free[ix, iy]:
                    continue
                if float(plan_grid.dist_m[ix, iy]) < 0.48:
                    continue
                if not (
                    self._has_line_of_sight(plan_grid, out_path[-1][0], out_path[-1][1], sx, sy)
                    and self._has_line_of_sight(plan_grid, sx, sy, next_orig[0], next_orig[1])
                ):
                    continue
                if plan_grid.state_10 is not None:
                    seg1_ok = self.footprint.is_segment_free_on_grid(
                        plan_grid.state_10,
                        plan_grid.origin_x_10,
                        plan_grid.origin_y_10,
                        plan_grid.res_10,
                        out_path[-1][0],
                        out_path[-1][1],
                        sx,
                        sy,
                        step_m=0.12,
                        allow_unknown=False,
                        start_skip_m=(0.15 if i == 1 else 0.0),
                    )
                    seg2_ok = self.footprint.is_segment_free_on_grid(
                        plan_grid.state_10,
                        plan_grid.origin_x_10,
                        plan_grid.origin_y_10,
                        plan_grid.res_10,
                        sx,
                        sy,
                        next_orig[0],
                        next_orig[1],
                        step_m=0.12,
                        allow_unknown=False,
                    )
                    if not (seg1_ok and seg2_ok):
                        continue
                chosen = (sx, sy)
                break
            out_path.append(chosen)

        out_path.append(path_xy[-1])
        return out_path

    def _find_viewpoint_for_cluster(
        self,
        plan_grid: PlanningGrid,
        cx_arr: np.ndarray,
        cy_arr: np.ndarray,
        wave_dist: np.ndarray,
        parent: Optional[np.ndarray] = None,
        start_cell: Optional[Tuple[int, int]] = None,
    ) -> Optional[Tuple[int, int, float, float, float, float, float, bool]]:
        """
        Najde nejvhodnější dosažitelný pozorovací bod `(vx_idx, vy_idx, vx, vy, vyaw, fx, fy, is_boundary)` pro daný shluk frontierů.
        """
        fxs, fys = [], []
        for ix, iy in zip(cx_arr, cy_arr):
            wx, wy = plan_grid.idx_to_world(int(ix), int(iy))
            fxs.append(wx)
            fys.append(wy)
        fx = float(np.mean(fxs))
        fy = float(np.mean(fys))

        # Směr do UNKNOWN buněk v okolí těžiště frontieru
        st = plan_grid.state_20
        ux_sum, uy_sum = 0.0, 0.0
        has_boundary = False
        for ix, iy in zip(cx_arr, cy_arr):
            wx, wy = plan_grid.idx_to_world(int(ix), int(iy))
            if math.hypot(wx, wy) >= self.radius_m - 1.5:
                has_boundary = True
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = int(ix) + dx, int(iy) + dy
                if not plan_grid.in_bounds(nx, ny):
                    continue
                if st[nx, ny] == STATE_UNKNOWN and plan_grid.within_limit[nx, ny]:
                    ux_sum += dx
                    uy_sum += dy
                elif plan_grid.obs_20[nx, ny]:
                    has_boundary = True

        u_norm = math.hypot(ux_sum, uy_sum)
        if u_norm < 1e-6:
            # Fallback směr od středu
            r = math.hypot(fx, fy)
            ux, uy = (fx / r, fy / r) if r > 1e-3 else (1.0, 0.0)
        else:
            ux, uy = ux_sum / u_norm, uy_sum / u_norm

        base_angle = math.atan2(uy, ux)
        near_idx = int(np.argmin([(wx - fx) ** 2 + (wy - fy) ** 2 for wx, wy in zip(fxs, fys)]))
        near_fx, near_fy = fxs[near_idx], fys[near_idx]
        anchor_x, anchor_y = near_fx, near_fy

        def search_pass(
            distances: Tuple[float, ...],
            angles_deg: Tuple[float, ...],
            min_clearance_m: float,
            los_targets: Tuple[Tuple[float, float], ...],
        ) -> Optional[Tuple[int, int, float, float, float, float, float, bool]]:
            best_cand = None
            best_dist = float("inf")
            for d_view in distances:
                for ang_off_deg in angles_deg:
                    ang = base_angle + math.radians(ang_off_deg)
                    cand_x = anchor_x - d_view * math.cos(ang)
                    cand_y = anchor_y - d_view * math.sin(ang)
                    if math.hypot(cand_x, cand_y) > self.radius_m - 0.35:
                        continue
                    vix, viy = plan_grid.world_to_idx(cand_x, cand_y)
                    if not plan_grid.in_bounds(vix, viy):
                        continue
                    if not plan_grid.cspace_free[vix, viy]:
                        continue
                    if plan_grid.dist_m[vix, viy] < min_clearance_m:
                        continue
                    wd = float(wave_dist[vix, viy])
                    if not math.isfinite(wd):
                        continue
                    if not any(self._has_line_of_sight(plan_grid, cand_x, cand_y, tx, ty) for tx, ty in los_targets):
                        continue
                    vx_w, vy_w = plan_grid.idx_to_world(vix, viy)
                    vyaw = (
                        math.atan2(anchor_y - vy_w, anchor_x - vx_w)
                        if math.hypot(anchor_x - vx_w, anchor_y - vy_w) > 0.1
                        else base_angle
                    )
                    if not self._is_turnable_viewpoint(plan_grid, vx_w, vy_w, vyaw):
                        continue
                    if wd < best_dist:
                        best_dist = wd
                        best_cand = (vix, viy, vx_w, vy_w, vyaw, anchor_x, anchor_y, has_boundary)
                if best_cand is not None:
                    break
            return best_cand

        cand = search_pass(
            distances=(1.0, 0.7, 1.35, 1.75, 2.2, 2.8, 3.5),
            angles_deg=(0.0, -25.0, 25.0, -55.0, 55.0, 180.0),
            min_clearance_m=min(self.viewpoint_clearance_m, 0.36),
            los_targets=((anchor_x, anchor_y),),
        )
        if cand is not None:
            return cand

        # Záložní průchod: širší úhly a vzdálenější pohled do dosahu LiDARu (vždy otočitelné)
        cand2 = search_pass(
            distances=(0.7, 1.1, 1.6, 2.2, 2.9, 3.6, 4.2),
            angles_deg=(0.0, -25.0, 25.0, -55.0, 55.0, -90.0, 90.0, -135.0, 135.0, 180.0),
            min_clearance_m=0.30,
            los_targets=((anchor_x, anchor_y), (fx, fy)),
        )
        if cand2 is not None:
            return cand2

        # Průchod 3 ("nakouknout před vjezdem"): najde poslední otočitelný bod po cestě před úzkou kapsou
        if parent is not None and start_cell is not None:
            aix, aiy = plan_grid.world_to_idx(anchor_x, anchor_y)
            r_cells = int(math.ceil(2.2 / plan_grid.res_m))
            n_g = plan_grid.size
            closest_pass_cell: Optional[Tuple[int, int]] = None
            closest_pass_d2 = float("inf")
            for px_i in range(max(0, aix - r_cells), min(n_g, aix + r_cells + 1)):
                for py_i in range(max(0, aiy - r_cells), min(n_g, aiy + r_cells + 1)):
                    if not plan_grid.cspace_free[px_i, py_i]:
                        continue
                    if not math.isfinite(float(wave_dist[px_i, py_i])):
                        continue
                    pwx, pwy = plan_grid.idx_to_world(px_i, py_i)
                    d2 = (pwx - anchor_x) ** 2 + (pwy - anchor_y) ** 2
                    if d2 > 2.2 * 2.2 or d2 >= closest_pass_d2:
                        continue
                    if self._has_line_of_sight(plan_grid, pwx, pwy, anchor_x, anchor_y):
                        closest_pass_d2 = d2
                        closest_pass_cell = (px_i, py_i)

            if closest_pass_cell is not None:
                cx_i, cy_i = closest_pass_cell
                sx_i, sy_i = start_cell
                guard = n_g * n_g
                while guard > 0:
                    wx_c, wy_c = plan_grid.idx_to_world(cx_i, cy_i)
                    d_to_f = math.hypot(anchor_x - wx_c, anchor_y - wy_c)
                    if d_to_f <= 4.5 and self._has_line_of_sight(plan_grid, wx_c, wy_c, anchor_x, anchor_y):
                        vyaw_c = (
                            math.atan2(anchor_y - wy_c, anchor_x - wx_c)
                            if d_to_f > 0.1
                            else base_angle
                        )
                        if self._is_turnable_viewpoint(plan_grid, wx_c, wy_c, vyaw_c):
                            return (cx_i, cy_i, wx_c, wy_c, vyaw_c, anchor_x, anchor_y, has_boundary)
                    if cx_i == sx_i and cy_i == sy_i:
                        break
                    pflat = int(parent[cx_i, cy_i])
                    if pflat < 0:
                        break
                    cx_i, cy_i = pflat // n_g, pflat % n_g
                    guard -= 1

        return None

    def detect_suspicious_barriers(
        self, plan_grid: PlanningGrid, now: float = 0.0
    ) -> List[Tuple[np.ndarray, np.ndarray]]:
        """
        Najde podezřelé krátkodobé nebo nespojité (děravé) zátarasy `OBSTACLE_3D` na rozhraní
        `FREE <-> UNKNOWN`, které mohou být po odešlém chodci či dveřích (případ 01-25-08).
        Pevné souvislé obvodové zdi ignoruje.
        """
        self._prune_blacklist(now)
        st = plan_grid.state_20
        known_trav = (st == STATE_FREE) | (st == STATE_ROUGH)
        unknown_in = (st == STATE_UNKNOWN) & plan_grid.within_limit
        if not np.any(known_trav) or not np.any(unknown_in):
            return []

        coords2 = plan_grid.origin_x + (np.arange(plan_grid.size, dtype=np.float32) + 0.5) * plan_grid.res_m
        xx2, yy2 = np.meshgrid(coords2, coords2, indexing="ij")
        r2 = np.hypot(xx2, yy2)

        obs3d = (st == STATE_OBSTACLE_3D) & (r2 <= self.radius_m - 0.8)
        if not np.any(obs3d):
            return []

        full_num, full_lbl, full_stats, _ = cv2.connectedComponentsWithStats(obs3d.astype(np.uint8), connectivity=8)
        small_cc = np.zeros(full_num, dtype=bool)
        for cid in range(1, full_num):
            area = int(full_stats[cid, cv2.CC_STAT_AREA])
            span_m = max(int(full_stats[cid, cv2.CC_STAT_WIDTH]), int(full_stats[cid, cv2.CC_STAT_HEIGHT])) * plan_grid.res_m
            if area <= 25 and span_m <= 3.2:
                small_cc[cid] = True
        small_obs = obs3d & small_cc[full_lbl]

        if plan_grid.obs_cleared_20 is not None:
            cleared_obs = obs3d & (plan_grid.obs_cleared_20 > 0)
        else:
            cleared_obs = np.zeros_like(obs3d, dtype=bool)

        near_trav_wide = cv2.dilate(known_trav.astype(np.uint8), np.ones((15, 15), dtype=np.uint8)) > 0
        near_trav_tight = cv2.dilate(known_trav.astype(np.uint8), np.ones((5, 5), dtype=np.uint8)) > 0
        near_unk = cv2.dilate(unknown_in.astype(np.uint8), np.ones((3, 3), dtype=np.uint8)) > 0
        cand_obs = (small_obs & near_trav_wide & near_unk) | (cleared_obs & near_trav_tight & near_unk)
        if not np.any(cand_obs):
            return []

        grp_mask = cv2.dilate(cand_obs.astype(np.uint8), np.ones((5, 5), dtype=np.uint8))
        grp_num, grp_lbl = cv2.connectedComponents(grp_mask, connectivity=8)

        out: List[Tuple[np.ndarray, np.ndarray]] = []
        n = plan_grid.size
        for gid in range(1, grp_num):
            bx, by = np.where((grp_lbl == gid) & cand_obs)
            if len(bx) < 1:
                continue

            fx = plan_grid.origin_x + (float(np.mean(bx)) + 0.5) * plan_grid.res_m
            fy = plan_grid.origin_y + (float(np.mean(by)) + 0.5) * plan_grid.res_m
            if self._is_rechecked(fx, fy) or self._is_blacklisted(fx, fy):
                continue

            cx_i = int(round(float(np.mean(bx))))
            cy_i = int(round(float(np.mean(by))))
            u_sub = unknown_in[
                max(0, cx_i - 6) : min(n, cx_i + 7),
                max(0, cy_i - 6) : min(n, cy_i + 7),
            ]
            if int(np.count_nonzero(u_sub)) < 8:
                continue

            x_lo, x_hi = int(bx.min()), int(bx.max()) + 1
            y_lo, y_hi = int(by.min()), int(by.max()) + 1
            sub_mask = ((grp_lbl[x_lo:x_hi, y_lo:y_hi] == gid) & cand_obs[x_lo:x_hi, y_lo:y_hi]).astype(np.uint8)
            sub_num, _, _, _ = cv2.connectedComponentsWithStats(sub_mask, connectivity=8)
            n_sub = sub_num - 1
            if n_sub <= 0:
                continue

            med_span_s = 0.0
            max_last_ts = -1.0
            has_cleared = False
            if plan_grid.obs_span_20 is not None and plan_grid.obs_last_ts_20 is not None:
                med_span_s = float(np.median(plan_grid.obs_span_20[bx, by]))
                max_last_ts = float(np.max(plan_grid.obs_last_ts_20[bx, by]))
            if plan_grid.obs_cleared_20 is not None:
                has_cleared = bool(np.any(plan_grid.obs_cleared_20[bx, by] > 0))

            if not (n_sub >= 2 or med_span_s < plan_grid.static_confirm_span_s or has_cleared):
                continue

            if max_last_ts >= 0.0 and now > 0.0:
                age_since_seen = now - max_last_ts
                need_wait = self.recheck_fragment_wait_s if n_sub >= 2 else self.recheck_wait_s
                if age_since_seen < need_wait:
                    continue

            out.append((bx, by))
        return out

    def _has_line_of_sight_to_barrier(
        self, plan_grid: PlanningGrid, x0: float, y0: float, x1: float, y1: float
    ) -> bool:
        ix0, iy0 = plan_grid.world_to_idx(x0, y0)
        ix1, iy1 = plan_grid.world_to_idx(x1, y1)
        cells = _bresenham_cells(ix0, iy0, ix1, iy1)
        # Poslední 3 buňky tvoří samotný ověřovaný zátaras a jeho nejbližší okolí
        for ix, iy in cells[:-3]:
            if not plan_grid.in_bounds(ix, iy) or plan_grid.obs_20[ix, iy]:
                return False
        return True

    def _find_recheck_viewpoint(
        self,
        plan_grid: PlanningGrid,
        bx_arr: np.ndarray,
        by_arr: np.ndarray,
        wave_dist: np.ndarray,
    ) -> Optional[Tuple[int, int, float, float, float, float, float]]:
        fx = plan_grid.origin_x + (float(np.mean(bx_arr)) + 0.5) * plan_grid.res_m
        fy = plan_grid.origin_y + (float(np.mean(by_arr)) + 0.5) * plan_grid.res_m

        st = plan_grid.state_20
        ux_sum, uy_sum = 0.0, 0.0
        for ix, iy in zip(bx_arr, by_arr):
            for dx in range(-5, 6):
                for dy in range(-5, 6):
                    nx, ny = int(ix) + dx, int(iy) + dy
                    if not plan_grid.in_bounds(nx, ny):
                        continue
                    if st[nx, ny] == STATE_UNKNOWN and plan_grid.within_limit[nx, ny]:
                        ux_sum += dx
                        uy_sum += dy
                    elif st[nx, ny] in (STATE_FREE, STATE_ROUGH):
                        ux_sum -= dx * 0.5
                        uy_sum -= dy * 0.5

        u_norm = math.hypot(ux_sum, uy_sum)
        if u_norm < 1e-6:
            return None
        base_dir = math.atan2(-uy_sum / u_norm, -ux_sum / u_norm)

        best = None
        best_cost = float("inf")
        min_clr = min(self.viewpoint_clearance_m, 0.34)
        for d_vp in (2.5, 2.0, 1.5, 3.0, 3.6, 1.1):
            for deg in (0.0, -20.0, 20.0, -45.0, 45.0):
                ang = base_dir + math.radians(deg)
                vx = fx + d_vp * math.cos(ang)
                vy = fy + d_vp * math.sin(ang)
                vix, viy = plan_grid.world_to_idx(vx, vy)
                if not plan_grid.in_bounds(vix, viy):
                    continue
                if not plan_grid.cspace_free[vix, viy] or float(plan_grid.dist_m[vix, viy]) < min_clr:
                    continue
                wd = float(wave_dist[vix, viy])
                if not math.isfinite(wd):
                    continue
                wvx, wvy = plan_grid.idx_to_world(vix, viy)
                if not self._has_line_of_sight_to_barrier(plan_grid, wvx, wvy, fx, fy):
                    continue
                vyaw = math.atan2(fy - wvy, fx - wvx)
                if not self._is_turnable_viewpoint(plan_grid, wvx, wvy, vyaw):
                    continue
                cost = wd + 0.015 * abs(deg)
                if cost < best_cost:
                    best_cost = cost
                    best = (vix, viy, wvx, wvy, vyaw, fx, fy)
            if best is not None:
                return best
        return best

    def select_next_target(
        self,
        plan_grid: PlanningGrid,
        robot_x: float,
        robot_y: float,
        robot_yaw_rad: float,
        current_target: Optional[FrontierTarget] = None,
        now: float = 0.0,
    ) -> Tuple[Optional[FrontierTarget], int]:
        """
        Vybere nejlepší další pozorovací bod frontieru a vrátí `(FrontierTarget | None, počet_dosažitelných_shluků)`.
        """
        clusters = self.detect_frontier_clusters(plan_grid, now=now)
        if not clusters and not self.enable_barrier_recheck:
            return None, 0

        rix, riy = plan_grid.world_to_idx(robot_x, robot_y)
        wave_dist, parent, start_cell = self.wavefront_dijkstra(plan_grid, rix, riy)
        if start_cell is None:
            return None, 0

        best_target: Optional[FrontierTarget] = None
        best_score = float("inf")
        reachable_count = 0

        for cid, (cx_arr, cy_arr) in enumerate(clusters):
            vp = self._find_viewpoint_for_cluster(
                plan_grid, cx_arr, cy_arr, wave_dist, parent=parent, start_cell=start_cell
            )
            if vp is None:
                continue
            vix, viy, vx, vy, vyaw, fx, fy, is_boundary = vp
            d_path = float(wave_dist[vix, viy])
            gain = len(cx_arr)

            raw_path = self._reconstruct_path(plan_grid, parent, start_cell, (vix, viy))
            shifted_path = self._apply_keep_right_offset(plan_grid, raw_path)
            if self._validate_path_segments(plan_grid, shifted_path):
                chosen_path = shifted_path
            elif self._validate_path_segments(plan_grid, raw_path):
                chosen_path = raw_path
            else:
                continue

            reachable_count += 1

            # Odhad natočení na začátku trasy k viewpointu (pravidlo pravé ruky dává mírný bonus vpravo)
            ang_to_vp = math.atan2(vy - robot_y, vx - robot_x)
            signed_yaw_err = wrap_pi(ang_to_vp - robot_yaw_rad)
            turn_pen = abs(signed_yaw_err) / math.pi
            b_right = 1.0 if (self.keep_right and -math.radians(145.0) <= signed_yaw_err <= -math.radians(12.0)) else 0.0

            b_boundary = 1.0 if is_boundary else 0.0
            b_micro = 1.0 if (4 <= gain <= 20 and d_path < 6.0) else 0.0
            b_hyst = 0.0
            if current_target is not None:
                if math.hypot(vx - current_target.viewpoint_x, vy - current_target.viewpoint_y) < 1.5:
                    b_hyst = 1.0

            score = (
                1.0 * d_path
                + 2.5 * turn_pen
                - self.right_pref_bonus * b_right
                - 0.08 * gain
                - 3.0 * b_boundary
                - 4.0 * b_micro
                - 3.5 * b_hyst
            )

            if score < best_score:
                best_score = score
                best_target = FrontierTarget(
                    cluster_id=cid,
                    viewpoint_x=vx,
                    viewpoint_y=vy,
                    viewpoint_yaw_rad=vyaw,
                    frontier_x=fx,
                    frontier_y=fy,
                    gain_cells=gain,
                    path_dist_m=d_path,
                    path_xy=chosen_path,
                    is_boundary=is_boundary,
                    score=score,
                )

        if best_target is None and self.enable_barrier_recheck:
            barriers = self.detect_suspicious_barriers(plan_grid, now=now)
            recheck_best = None
            recheck_score = float("inf")
            recheck_cnt = 0
            for bid, (bx_arr, by_arr) in enumerate(barriers):
                rvp = self._find_recheck_viewpoint(plan_grid, bx_arr, by_arr, wave_dist)
                if rvp is None:
                    continue
                recheck_cnt += 1
                vix, viy, vx, vy, vyaw, fx, fy = rvp
                d_path = float(wave_dist[vix, viy])
                if d_path < recheck_score:
                    recheck_score = d_path
                    path_xy = self._reconstruct_path(plan_grid, parent, start_cell, (vix, viy))
                    path_xy = self._apply_keep_right_offset(plan_grid, path_xy)
                    recheck_best = FrontierTarget(
                        cluster_id=10000 + bid,
                        viewpoint_x=vx,
                        viewpoint_y=vy,
                        viewpoint_yaw_rad=vyaw,
                        frontier_x=fx,
                        frontier_y=fy,
                        gain_cells=len(bx_arr),
                        path_dist_m=d_path,
                        path_xy=path_xy,
                        is_boundary=True,
                        score=d_path,
                        is_recheck=True,
                    )
            if recheck_best is not None:
                return recheck_best, recheck_cnt

        return best_target, reachable_count

    def plan_path_to(
        self,
        plan_grid: PlanningGrid,
        robot_x: float,
        robot_y: float,
        goal_x: float,
        goal_y: float,
    ) -> List[Tuple[float, float]]:
        """
        Naplánuje cestu z aktuální polohy k cíli ve 3 úrovních:
        1. Standardní C-space, 2. Úzký průchod (clearance > 0,24 m), 3. Nejbližší dosažitelný bod k cíli.
        """
        rix, riy = plan_grid.world_to_idx(robot_x, robot_y)
        gix, giy = plan_grid.world_to_idx(goal_x, goal_y)

        wave_dist, parent, start_cell = self.wavefront_dijkstra(plan_grid, rix, riy)
        if start_cell is not None:
            snapped_goal = self._snap_to_cspace_free(plan_grid, gix, giy, max_radius_cells=6)
            if snapped_goal is not None and math.isfinite(float(wave_dist[snapped_goal[0], snapped_goal[1]])):
                raw_path = self._reconstruct_path(plan_grid, parent, start_cell, snapped_goal)
                return self._apply_keep_right_offset(plan_grid, raw_path)

        # Tier 2: uvolněná C-space v úzkých chodbách / při drobném posunu mapy
        free_tight = (
            ((plan_grid.state_20 == STATE_FREE) | (plan_grid.state_20 == STATE_ROUGH))
            & (~plan_grid.obs_20)
            & (plan_grid.dist_m > 0.24)
            & plan_grid.within_limit
        )
        cost_tight = plan_grid.cost_20 * np.where(plan_grid.dist_m <= 0.38, 3.0, 1.0).astype(np.float32)
        tight_dist, tight_parent, tight_start = self._wavefront_dijkstra_mask(
            plan_grid, rix, riy, free_tight, cost_tight
        )
        if tight_start is not None:
            snapped_tight = self._snap_to_mask(plan_grid, free_tight, gix, giy, max_radius_cells=6)
            if snapped_tight is not None and math.isfinite(float(tight_dist[snapped_tight[0], snapped_tight[1]])):
                return self._reconstruct_path(plan_grid, tight_parent, tight_start, snapped_tight)

        # Tier 3: nejbližší dosažitelný bod směrem k cíli (nikdy přímka skrz zeď)
        best_dist, best_parent, best_start = (
            (wave_dist, parent, start_cell) if start_cell is not None else (tight_dist, tight_parent, tight_start)
        )
        if best_start is None:
            return []
        fx, fy = np.where(np.isfinite(best_dist))
        if len(fx) == 0:
            return []
        wx = plan_grid.origin_x + (fx.astype(np.float32) + 0.5) * plan_grid.res_m
        wy = plan_grid.origin_y + (fy.astype(np.float32) + 0.5) * plan_grid.res_m
        d_goal = np.hypot(wx - float(goal_x), wy - float(goal_y))
        best_idx = int(np.argmin(d_goal))
        if float(d_goal[best_idx]) <= math.hypot(robot_x - goal_x, robot_y - goal_y) - 0.40:
            return self._reconstruct_path(plan_grid, best_parent, best_start, (int(fx[best_idx]), int(fy[best_idx])))
        return []
