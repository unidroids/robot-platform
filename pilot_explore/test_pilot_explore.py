# pilot_explore/test_pilot_explore.py
import asyncio
import ctypes
import json
import math
import os
import shutil
import socket
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from typing import Callable, Tuple

import numpy as np

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

from pilot_explore.frontier_planner import FrontierExplorer, FrontierTarget
from pilot_explore.grid_map import (
    STATE_FREE,
    STATE_OBSTACLE_3D,
    STATE_ROUGH,
    STATE_TERRAIN_HAZARD,
    STATE_UNKNOWN,
    TraversabilityGridMap,
)
from pilot_explore.main import handle_client, parse_start_args
from pilot_explore.motion_controller import (
    ExploreMotionController,
    NAV_AVOIDING,
    NAV_BLOCKED,
    NAV_BOUNDARY_SCAN,
    NAV_EXPLORING,
    NAV_FINISHED,
    NAV_INIT_SCAN,
    NAV_RETURNING_HOME,
)
from pilot_explore.pose_tracker import ExplorePose, ExplorePoseTracker, wrap_pi
from pilot_explore.scan_matcher import ScanToMapMatcher
from pilot_explore.service import ExplorePilotService
from pilot_explore.shm_reader import (
    CellClass,
    DeskewedLidarRingShmC,
    DeskewedPointPodC,
    DeskewedScanSlotC,
    DeskewedShmReader,
    K_CELL_SIZE_M,
    K_GRID_N,
    K_PATCH_SIZE_M,
    SurfacePatchPodC,
    init_test_shm_buffer,
    write_test_slot,
)


def synthesize_surface_patch(
    rx: float,
    ry: float,
    ryaw: float,
    is_obstacle_fn: Callable[[float, float], bool],
    max_ground_range_m: float = 4.6,
    max_obs_range_m: float = 5.8,
) -> Tuple[np.ndarray, float]:
    """
    Rychlý 2D raycaster předního 180° zorného pole Unitree L2 pro end-to-end simulaci.
    Vrací `(cls_grid (120, 120), front_corridor_obs_m)`.
    """
    cls_grid = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
    angles = np.linspace(-math.radians(86.0), math.radians(86.0), 73)
    steps = np.arange(0.25, max_obs_range_m, 0.10)
    cos_y = math.cos(ryaw)
    sin_y = math.sin(ryaw)

    front_min = 15.0
    half_p = 0.5 * K_PATCH_SIZE_M

    for th in angles:
        ct, st = math.cos(th), math.sin(th)
        for r in steps:
            xb = 0.22 + r * ct
            yb = r * st
            wx = rx + cos_y * xb - sin_y * yb
            wy = ry + sin_y * xb + cos_y * yb
            ix = int(math.floor((xb + half_p) / K_CELL_SIZE_M))
            iy = int(math.floor((yb + half_p) / K_CELL_SIZE_M))
            if ix < 0 or ix >= K_GRID_N or iy < 0 or iy >= K_GRID_N:
                break

            if is_obstacle_fn(wx, wy):
                cls_grid[ix, iy] = CellClass.OBSTACLE
                if abs(yb) <= 0.42 and xb > 0.0:
                    front_min = min(front_min, math.hypot(xb, yb))
                break
            elif r <= max_ground_range_m:
                cls_grid[ix, iy] = CellClass.SMOOTH

    return cls_grid, front_min


class TestDeskewedShmReader(unittest.TestCase):
    def test_ctypes_sizes_match_cpp_header(self):
        self.assertEqual(ctypes.sizeof(DeskewedPointPodC), 20)
        self.assertEqual(ctypes.sizeof(SurfacePatchPodC), 63776)
        self.assertEqual(ctypes.sizeof(DeskewedScanSlotC), 227824)
        self.assertEqual(ctypes.sizeof(DeskewedLidarRingShmC), 7290392)

    def test_seqlock_roundtrip_and_torn_write_rejection(self):
        buf = init_test_shm_buffer()
        reader = DeskewedShmReader()
        self.assertTrue(reader.attach_buffer(buf))

        cls_in = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        cls_in[70, 60] = CellClass.OBSTACLE
        cls_in[68, 60] = CellClass.SMOOTH
        bpts = np.array([[1.2, 0.1, 0.0]], dtype=np.float32)

        write_test_slot(
            buf,
            seq=3,
            cls_grid=cls_in,
            min_corridor_cor_m=1.45,
            min_corridor_clear_m=1.05,
            t_ref_ns=123456789,
            boundary_xyz=bpts,
        )

        frame = reader.read_latest()
        self.assertIsNotNone(frame)
        self.assertEqual(frame.seq, 3)
        self.assertAlmostEqual(frame.min_corridor_clear_m, 1.05, places=3)
        self.assertEqual(int(frame.cls_grid[70, 60]), CellClass.OBSTACLE)
        self.assertEqual(int(frame.cls_grid[68, 60]), CellClass.SMOOTH)
        self.assertEqual(frame.boundary_xyz.shape, (1, 3))

        # Simulace probíhajícího zápisu (lichý seq_guard) -> čtenář musí odmítnout
        ring = DeskewedLidarRingShmC.from_buffer(buf)
        ring.slots[3 % 32].seq_guard = 5
        self.assertIsNone(reader.read_slot(3))


class TestExplorePoseTracker(unittest.TestCase):
    def test_relative_origin_anchoring_and_fallback(self):
        tr = ExplorePoseTracker()
        # Robot už před misí stál na (10, 5) s natočením +90° (CCW)
        tr.update_local_odom({"ready": True, "x_m": 10.0, "y_m": 5.0, "yaw_deg": 90.0}, now=1.0)
        self.assertTrue(tr.pose.valid)
        self.assertAlmostEqual(tr.pose.x_m, 0.0, places=4)
        self.assertAlmostEqual(tr.pose.y_m, 0.0, places=4)
        self.assertAlmostEqual(tr.pose.yaw_rad, 0.0, places=4)

        # Robot se posune o +2 m ve svém směru (+Y ve starém rámci -> +X v explore rámci)
        tr.update_local_odom({"ready": True, "x_m": 10.0, "y_m": 7.0, "yaw_deg": 90.0}, now=1.2)
        self.assertAlmostEqual(tr.pose.x_m, 2.0, places=4)
        self.assertAlmostEqual(tr.pose.y_m, 0.0, places=4)
        self.assertAlmostEqual(tr.distance_from_start_m(), 2.0, places=4)

        # Čerstvý LOCAL_ODOM má přednost před LIDAR_ODO
        tr.update_lidar_odo({"pose_x": 99.0, "pose_y": 99.0, "pose_yaw": 0.0, "rmse_m": 0.025}, now=1.3)
        self.assertAlmostEqual(tr.pose.x_m, 2.0, places=4)
        self.assertAlmostEqual(tr.pose.rmse_m, 0.025, places=4)

        # Po vypršení LOCAL_ODOM (> 0.6 s) převezme řízení LIDAR_ODO_FALLBACK
        tr.update_lidar_odo({"pose_x": 100.0, "pose_y": 99.0, "pose_yaw": 0.1}, now=2.1)
        self.assertEqual(tr.pose.source, "LIDAR_ODO_FALLBACK")
        self.assertAlmostEqual(tr.pose.x_m, 1.0, places=4)

    def test_stationary_jitter_deadband(self):
        tr = ExplorePoseTracker()
        tr.update_local_odom({"ready": True, "x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0}, now=0.0)
        # 100 vzorků stacionárního šumu +-0.008 m nesmí navyšovat traveled_m
        for i in range(1, 101):
            jx = 0.008 if (i % 2 == 0) else -0.008
            jy = -0.006 if (i % 3 == 0) else 0.006
            tr.update_local_odom({"ready": True, "x_m": jx, "y_m": jy, "yaw_deg": 0.0}, now=0.1 * i)
        self.assertEqual(tr.traveled_m, 0.0)

        # Plynulý pohyb o 1.0 m po 1 cm krocích se musí správně nasčítat přes práh 3 cm
        tr.update_local_odom({"ready": True, "x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0}, now=11.0)
        tr.traveled_m = 0.0
        for step_i in range(1, 101):
            tr.update_local_odom({"ready": True, "x_m": 0.01 * step_i, "y_m": 0.0, "yaw_deg": 0.0}, now=11.0 + 0.1 * step_i)
        self.assertGreaterEqual(tr.traveled_m, 0.95)
        self.assertLessEqual(tr.traveled_m, 1.05)


class TestTraversabilityGridMap(unittest.TestCase):
    def setUp(self):
        self.tmp_dir = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp_dir, ignore_errors=True)

    def test_ground_confirmation_and_no_double_inflation_doorway(self):
        gmap = TraversabilityGridMap(radius_m=8.0, cell_size_m=0.10, pad_m=2.0)
        # Vytvoříme hladkou podlahu a dvě zdi nechávající průchod šířky 1.1 m (y in [-0.55, +0.55])
        cls_grid = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(60, 105):  # x in [0, 4.5 m]
            for iy in range(45, 76):  # y in [-1.5, +1.6 m]
                yb = -6.0 + (iy + 0.5) * 0.10
                xb = -6.0 + (ix + 0.5) * 0.10
                if abs(xb - 2.0) < 0.15 and abs(yb) >= 0.55:
                    cls_grid[ix, iy] = CellClass.OBSTACLE
                else:
                    cls_grid[ix, iy] = CellClass.SMOOTH

        for _ in range(2):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_grid)
        # Body mimo patch zůstávají UNKNOWN
        ix_far, iy_far = gmap.world_to_idx_10(-4.0, -4.0)
        self.assertEqual(int(gmap.cell_state[ix_far, iy_far]), STATE_UNKNOWN)

        # Průchod šířky 1.10 m musí zůstat uprostřed průjezdný pro C-space s hard_radius=0.38 m!
        plan = gmap.build_planning_grid(hard_radius_m=0.38)
        dix, diy = plan.world_to_idx(2.0, 0.0)
        self.assertTrue(bool(plan.cspace_free[dix, diy]))

    def test_save_outputs_creates_artifacts_and_polygons(self):
        gmap = TraversabilityGridMap(radius_m=6.0, cell_size_m=0.10, pad_m=2.0)
        cls_grid = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(40, 80):
            for iy in range(40, 80):
                xb = -6.0 + (ix + 0.5) * 0.10
                yb = -6.0 + (iy + 0.5) * 0.10
                if abs(xb) > 1.7 or abs(yb) > 1.7:
                    cls_grid[ix, iy] = CellClass.OBSTACLE
                else:
                    cls_grid[ix, iy] = CellClass.SMOOTH
        for _ in range(2):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_grid)
        paths = gmap.save_outputs(Path(self.tmp_dir), [(0.0, 0.0), (0.5, 0.0)])
        for key in ("npz", "polygon", "preview", "summary"):
            self.assertTrue(os.path.exists(paths[key]))
        with open(paths["polygon"], "r", encoding="utf-8") as f:
            poly = json.load(f)
        self.assertGreaterEqual(poly["polygon_count"], 1)
        self.assertEqual(poly["dominant_cause"], "OBSTACLE_3D")

    def test_ground_and_roughness_range_limits_and_near_priority(self):
        gmap = TraversabilityGridMap(radius_m=8.0, cell_size_m=0.10, pad_m=2.0)

        def make_patch():
            return (
                np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8),
                np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8),
            )

        # 1) Ground at r=3.2 m stays UNKNOWN (> max_ground_range_m=2.5),
        #    while OBSTACLE at r=4.2 m stays UNKNOWN on 1st frame and becomes STATE_OBSTACLE_3D on 2nd frame.
        #    ROUGH at r=2.3 m (between 2.0 and 2.5 m) becomes STATE_FREE; at r=1.4 m becomes STATE_ROUGH.
        cls_grid, rough_mm = make_patch()
        ix_obs, iy0 = 60 + 42, 60      # x = +4.25 m, y = +0.05 m
        ix_far_g = 60 + 32             # x = +3.25 m
        ix_mid_r = 60 + 23             # x = +2.35 m
        ix_near_r = 60 + 14            # x = +1.45 m
        cls_grid[ix_obs, iy0] = CellClass.OBSTACLE
        cls_grid[ix_far_g, iy0] = CellClass.SMOOTH
        cls_grid[ix_mid_r, iy0] = CellClass.ROUGH
        rough_mm[ix_mid_r, iy0] = 50
        cls_grid[ix_near_r, iy0] = CellClass.ROUGH
        rough_mm[ix_near_r, iy0] = 50

        gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_grid, roughness_mm=rough_mm)
        self.assertEqual(int(gmap.cell_state[gmap.world_to_idx_10(4.25, 0.05)]), STATE_UNKNOWN)
        self.assertEqual(int(gmap.cell_state[gmap.world_to_idx_10(3.25, 0.05)]), STATE_UNKNOWN)
        self.assertEqual(int(gmap.cell_state[gmap.world_to_idx_10(2.35, 0.05)]), STATE_FREE)
        self.assertEqual(int(gmap.cell_state[gmap.world_to_idx_10(1.45, 0.05)]), STATE_ROUGH)

        gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_grid, roughness_mm=rough_mm)
        self.assertEqual(int(gmap.cell_state[gmap.world_to_idx_10(4.25, 0.05)]), STATE_OBSTACLE_3D)

        # 2) Close SMOOTH at (1.05, 0.05) from (0, 0) [r=1.05 m] -> later far ROUGH from (-0.8, 0) [r=1.85 m] must NOT overwrite!
        cls_a, rough_a = make_patch()
        cls_a[60 + 10, iy0] = CellClass.SMOOTH
        rough_a[60 + 10, iy0] = 6
        gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_a, roughness_mm=rough_a)
        self.assertEqual(int(gmap.cell_state[gmap.world_to_idx_10(1.05, 0.05)]), STATE_FREE)

        cls_b, rough_b = make_patch()
        cls_b[60 + 18, iy0] = CellClass.ROUGH
        rough_b[60 + 18, iy0] = 55
        gmap.integrate_surface_patch(-0.8, 0.0, 0.0, cls_b, roughness_mm=rough_b)
        self.assertEqual(int(gmap.cell_state[gmap.world_to_idx_10(1.05, 0.05)]), STATE_FREE)

        # 3) Reverse: far ROUGH at (1.85, 0.05) from (0, 0) [r=1.85 m] -> closer SMOOTH from (0.8, 0) [r=1.05 m] DOES overwrite!
        cls_c, rough_c = make_patch()
        cls_c[60 + 18, iy0] = CellClass.ROUGH
        rough_c[60 + 18, iy0] = 55
        gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_c, roughness_mm=rough_c)
        self.assertEqual(int(gmap.cell_state[gmap.world_to_idx_10(1.85, 0.05)]), STATE_ROUGH)

        cls_d, rough_d = make_patch()
        cls_d[60 + 10, iy0] = CellClass.SMOOTH
        rough_d[60 + 10, iy0] = 6
        gmap.integrate_surface_patch(0.8, 0.0, 0.0, cls_d, roughness_mm=rough_d)
        self.assertEqual(int(gmap.cell_state[gmap.world_to_idx_10(1.85, 0.05)]), STATE_FREE)

        # 4) Pro kruhovou potvrzenou podlahu r <= 2.5 m musí frontier_planner zvolit viewpoint vpřed (> 0.8 m), ne u (0, 0)
        gmap_disk = TraversabilityGridMap(radius_m=8.0, cell_size_m=0.10, pad_m=2.0)
        cls_disk = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        lx = -6.0 + (np.arange(K_GRID_N, dtype=np.float32) + 0.5) * 0.10
        gxx, gyy = np.meshgrid(lx, lx, indexing="ij")
        cls_disk[np.hypot(gxx, gyy) <= 2.45] = CellClass.SMOOTH
        for _ in range(3):
            gmap_disk.integrate_surface_patch(0.0, 0.0, 0.0, cls_disk)
        plan_disk = gmap_disk.build_planning_grid(hard_radius_m=0.38)
        tgt_disk, cnt_disk = FrontierExplorer(radius_m=8.0).select_next_target(plan_disk, 0.0, 0.0, 0.0, now=0.0)
        self.assertIsNotNone(tgt_disk)
        self.assertGreater(cnt_disk, 0)
        self.assertGreater(math.hypot(tgt_disk.viewpoint_x, tgt_disk.viewpoint_y), 0.8)


class TestMotionController(unittest.TestCase):
    def test_flu_steering_signs_bumper_and_geofence(self):
        ctrl = ExploreMotionController(radius_m=10.0, max_speed_cms=100.0, scan_on_start=False)
        ctrl.start()

        # Cíl vlevo (+Y): pravé kolo musí jet rychleji než levé (CCW otáčení vlevo)
        pose = ExplorePose(x_m=0.0, y_m=0.0, yaw_rad=0.0, valid=True, ts_mono=1.0)
        v, w, ok = ctrl._select_dwa_forward_cmd(
            pose, [(2.0, 0.8)], goal_dist_m=2.1, max_spd_cms=80.0, obstacle_m=5.0, plan_grid=None, cls_patch=None
        )
        self.assertTrue(ok)
        l, r = ctrl._diff_to_wheels(v, w)
        self.assertGreater(r, l)

        # Tvrdý nárazník <= 0.15 m vynuluje dopřednou rychlost; v pásmu zpomalení (0.30 / 0.65 m) plynule přibrzdí
        v_slow, _, em_slow = ctrl._apply_safety_guards(pose, 80.0, 0.0, obstacle_m=0.30)
        self.assertGreater(v_slow, 0.0)
        self.assertLess(v_slow, 80.0)
        self.assertFalse(em_slow)

        v_safe, _, em = ctrl._apply_safety_guards(pose, 80.0, 0.0, obstacle_m=0.12)
        self.assertEqual(v_safe, 0.0)
        self.assertTrue(em)

        # Geofence na okraji kruhu mířící ven musí zastavit dopřednou jízdu
        edge_pose = ExplorePose(x_m=9.85, y_m=0.0, yaw_rad=0.0, valid=True, ts_mono=1.0)
        v_geo, w_geo, em_geo = ctrl._apply_safety_guards(edge_pose, 80.0, 0.0, obstacle_m=5.0)
        self.assertEqual(v_geo, 0.0)
        self.assertTrue(em_geo)
        self.assertNotEqual(w_geo, 0.0)

        # Adaptivní lookahead: v úzkém koridoru ~0.55-0.65 m, na volné ploše 0.95 m
        gmap_la = TraversabilityGridMap(radius_m=8.0, cell_size_m=0.10, pad_m=2.0)
        plan_open = gmap_la.build_planning_grid(hard_radius_m=0.36)
        self.assertAlmostEqual(ctrl._adaptive_lookahead_m(pose, plan_open), 0.95, places=3)
        cls_narrow = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(45, 76):
            for iy in range(45, 76):
                yb = -6.0 + (iy + 0.5) * 0.10
                cls_narrow[ix, iy] = CellClass.OBSTACLE if abs(yb) >= 0.45 else CellClass.SMOOTH
        for _ in range(2):
            gmap_la.integrate_surface_patch(0.0, 0.0, 0.0, cls_narrow)
        plan_narrow = gmap_la.build_planning_grid(hard_radius_m=0.36)
        la_narrow = ctrl._adaptive_lookahead_m(pose, plan_narrow)
        self.assertGreaterEqual(la_narrow, 0.50)
        self.assertLessEqual(la_narrow, 0.70)


class TestExploreEndToEndSimulation(unittest.TestCase):
    def _run_simulation(
        self, radius_m: float, is_obstacle_fn: Callable[[float, float], bool], max_ticks: int = 1600
    ) -> Tuple[str, float, float, TraversabilityGridMap]:
        gmap = TraversabilityGridMap(radius_m=radius_m, cell_size_m=0.10, pad_m=2.0)
        gmap.mark_robot_footprint_free(0.0, 0.0)
        planner = FrontierExplorer(radius_m=radius_m, viewpoint_clearance_m=0.40)
        ctrl = ExploreMotionController(radius_m=radius_m, max_speed_cms=110.0, scan_on_start=True)
        ctrl.start()

        rx, ry, ryaw = 0.0, 0.0, 0.0
        dt = 0.1
        target = None
        frontiers_count = 0
        home_path = []
        plan_grid = gmap.build_planning_grid(hard_radius_m=0.34)
        obs_m = 5.0
        cls_grid = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        max_r_seen = 0.0

        for tick in range(max_ticks):
            now = tick * dt
            pose = ExplorePose(x_m=rx, y_m=ry, yaw_rad=ryaw, valid=True, ts_mono=now)

            # Každých 0.3 s (~3.3 Hz) vyčteme nový sken a přeplánujeme mapu + frontier
            cls_grid, obs_m = synthesize_surface_patch(rx, ry, ryaw, is_obstacle_fn)
            if tick % 3 == 0:
                gmap.integrate_surface_patch(rx, ry, ryaw, cls_grid, now_s=now)
                plan_grid = gmap.build_planning_grid(hard_radius_m=0.34)
                if ctrl.nav_state == NAV_RETURNING_HOME:
                    home_path = planner.plan_path_to(plan_grid, rx, ry, 0.0, 0.0)
                else:
                    target, frontiers_count = planner.select_next_target(
                        plan_grid, rx, ry, ryaw, current_target=target, now=now
                    )

            out = ctrl.step(
                now=now,
                pose=pose,
                obstacle_m=obs_m,
                target=target,
                frontiers_remaining=frontiers_count,
                home_path=home_path,
                plan_grid=plan_grid,
                frames_integrated=gmap.frames_integrated,
                cls_patch=cls_grid,
            )
            if out.event == "BLACKLIST_TARGET" and target is not None:
                planner.blacklist_region(target.frontier_x, target.frontier_y, radius_m=1.2, now=now)
                target = None
            elif out.event == "FORCE_REPLAN":
                if ctrl.nav_state == NAV_RETURNING_HOME:
                    home_path = planner.plan_path_to(plan_grid, rx, ry, 0.0, 0.0)
                else:
                    target, frontiers_count = planner.select_next_target(
                        plan_grid, rx, ry, ryaw, current_target=None, now=now
                    )

            if out.nav_state == NAV_FINISHED:
                return out.nav_state, math.hypot(rx, ry), max_r_seen, gmap

            # Kinematický krok robota + kontrola všech 4 rohů fyzického šasi
            v_ms = 0.5 * (out.left_cms + out.right_cms) / 100.0
            w_rads = (out.right_cms - out.left_cms) / 53.0
            ryaw = wrap_pi(ryaw + w_rads * dt)
            nx = rx + v_ms * dt * math.cos(ryaw)
            ny = ry + v_ms * dt * math.sin(ryaw)
            cy_n, sy_n = math.cos(ryaw), math.sin(ryaw)
            for cx_loc, cy_loc in ((-0.15, -0.30), (-0.15, 0.30), (0.50, -0.30), (0.50, 0.30)):
                wx_c = nx + cy_n * cx_loc - sy_n * cy_loc
                wy_c = ny + sy_n * cx_loc + cy_n * cy_loc
                self.assertFalse(is_obstacle_fn(wx_c, wy_c), f"Kolize rohu šasi v ({wx_c:.2f}, {wy_c:.2f})")
            rx, ry = nx, ny
            max_r_seen = max(max_r_seen, math.hypot(rx, ry))

        return ctrl.nav_state, math.hypot(rx, ry), max_r_seen, gmap

    def test_scenario_a_walled_room_with_pillar(self):
        """Scénář A: uzavřená místnost 7x7 m se sloupem -> úplný průzkum a návrat na (0, 0)."""
        def room_obs(x: float, y: float) -> bool:
            if abs(x) >= 3.4 or abs(y) >= 3.4:
                return True
            if math.hypot(x - 1.6, y - 1.4) <= 0.45:
                return True
            return False

        final_state, home_err, _, gmap = self._run_simulation(radius_m=6.0, is_obstacle_fn=room_obs, max_ticks=1400)
        self.assertEqual(final_state, NAV_FINISHED)
        self.assertLess(home_err, 0.55)
        stats = gmap.compute_stats()
        # Dosažitelná plocha místnosti 6.8x6.8 minus sloup ~ 45 m² (v mapě včetně stěn)
        self.assertGreater(stats["traversable_m2"], 36.0)
        self.assertGreater(stats["obstacle_m2"], 5.0)

    def test_scenario_b_open_field_with_fence_and_geofence(self):
        """Scénář B: otevřená plocha s jedním plotem a kruhovým limitem R=5 m."""
        def field_obs(x: float, y: float) -> bool:
            return x >= 3.6 and abs(y) <= 3.5

        final_state, home_err, max_r_seen, gmap = self._run_simulation(radius_m=5.0, is_obstacle_fn=field_obs, max_ticks=1600)
        self.assertEqual(final_state, NAV_FINISHED)
        self.assertLess(home_err, 0.55)
        self.assertLessEqual(max_r_seen, 5.15)
        self.assertGreater(gmap.compute_stats()["traversable_m2"], 55.0)


class TestPilotExploreTCP(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.test_port = 19106
        cls.service = ExplorePilotService()
        cls.ready = threading.Event()

        def run_server():
            async def amain():
                cls.stop_event = asyncio.Event()
                holder = {"task": None}
                cls.server = await asyncio.start_server(
                    lambda r, w: handle_client(r, w, cls.service, holder, oow_port=29999),
                    "127.0.0.1",
                    cls.test_port,
                )
                cls.ready.set()
                async with cls.server:
                    await cls.stop_event.wait()

            cls.loop = asyncio.new_event_loop()
            asyncio.set_event_loop(cls.loop)
            cls.loop.run_until_complete(amain())
            cls.loop.close()

        cls.thread = threading.Thread(target=run_server, daemon=True)
        cls.thread.start()
        cls.ready.wait(timeout=2.0)

    @classmethod
    def tearDownClass(cls):
        cls.service.shutdown()
        cls.loop.call_soon_threadsafe(cls.stop_event.set)
        cls.thread.join(timeout=1.5)

    def _cmd(self, cmd: str) -> str:
        with socket.create_connection(("127.0.0.1", self.test_port), timeout=2.0) as s:
            s.sendall((cmd + "\n").encode("utf-8"))
            with s.makefile("r", encoding="utf-8") as f:
                return f.readline().strip()

    def test_tcp_commands_lifecycle(self):
        self.assertEqual(self._cmd("PING"), "PONG PILOT_EXPLORE")
        self.assertTrue(self._cmd("START -5").startswith("ERR:"))
        self.assertTrue(self._cmd("START {bad_json").startswith("ERR:"))

        self.assertEqual(self._cmd('START {"radius_m": 15, "require_oow": false}'), "OK")
        st = json.loads(self._cmd("STATUS"))
        self.assertEqual(st["state"], "RUNNING")
        self.assertEqual(st["radius_limit_m"], 15.0)

        self.assertEqual(self._cmd("PAUSE"), "OK")
        self.assertEqual(json.loads(self._cmd("STATUS"))["state"], "PAUSED")

        self.assertEqual(self._cmd("RESUME"), "OK")
        self.assertEqual(self._cmd("RETURN_HOME"), "OK")
        st2 = json.loads(self._cmd("STATUS"))
        self.assertEqual(st2["nav_state"], NAV_RETURNING_HOME)

        self.assertEqual(self._cmd("STOP"), "OK")
        self.assertEqual(json.loads(self._cmd("STATUS"))["state"], "STOPPED")

        # Výchozí START bez parametrů -> radius 50 m
        self.assertEqual(self._cmd("START"), "OK")
        self.assertEqual(json.loads(self._cmd("STATUS"))["radius_limit_m"], 50.0)
        self.assertEqual(self._cmd("STOP"), "OK")

    def test_parse_start_args(self):
        self.assertEqual(parse_start_args(""), (True, {"radius_m": 50.0}))
        self.assertEqual(parse_start_args("25"), (True, {"radius_m": 25.0}))
        self.assertFalse(parse_start_args("abc")[0])


class TestPilotExploreRegressions(unittest.TestCase):
    def test_oow_zmq_lifecycle_and_distance_units(self):
        svc = ExplorePilotService()
        try:
            ok, msg = svc.start_service({"radius_m": 15.0, "require_oow": True})
            self.assertTrue(ok, msg)
            svc.set_oow_tcp_ok(True)
            self.assertEqual(svc.state, "RUNNING")

            # Explicitní CMD PAUSE (OOW_PAUSE) pozastaví bez otrávení _oow_zmq_ok a nesmí se samo obnovit přes STATUS ON / TCP
            svc._handle_oow_zmq("PAUSE", topic="CMD")
            self.assertEqual(svc.state, "PAUSED")
            self.assertEqual(svc.source, "OOW_PAUSE")
            self.assertTrue(svc._oow_zmq_ok)
            svc._handle_oow_zmq("ON", topic="STATUS")
            self.assertEqual(svc.state, "PAUSED")
            svc._handle_oow_zmq("RESUME", topic="CMD")
            self.assertEqual(svc.state, "RUNNING")

            # Souběh výpadku BLE: STATUS OFF -> TCP False -> přijde STATUS ON před TCP True -> až TCP True obnoví
            svc._handle_oow_zmq("OFF", topic="STATUS")
            self.assertEqual(svc.state, "PAUSED")
            self.assertEqual(svc.source, "OOW_LOST")
            self.assertFalse(svc._oow_zmq_ok)
            svc.set_oow_tcp_ok(False)
            self.assertEqual(svc.state, "PAUSED")
            svc._handle_oow_zmq("ON", topic="STATUS")
            self.assertEqual(svc.state, "PAUSED")
            self.assertTrue(svc._oow_zmq_ok)
            svc.set_oow_tcp_ok(True)
            self.assertEqual(svc.state, "RUNNING")

            # Opačné pořadí: ZMQ OFF + ON při udržení TCP ON
            svc._handle_oow_zmq("OFF", topic="STATUS")
            self.assertEqual(svc.state, "PAUSED")
            svc._handle_oow_zmq("ON", topic="STATUS")
            self.assertEqual(svc.state, "RUNNING")

            # CMD STOP zastaví z RUNNING i z PAUSED na STOPPED
            svc._handle_oow_zmq("STOP", topic="CMD")
            self.assertEqual(svc.state, "STOPPED")
            self.assertEqual(svc.source, "OOW_ZMQ")

            ok2, _ = svc.start_service({"radius_m": 15.0, "require_oow": True})
            self.assertTrue(ok2)
            # Nový START nesmí zdědit staré _oow_tcp_ok=True z předchozí mise
            self.assertFalse(svc._oow_tcp_ok)
            svc.set_oow_tcp_ok(True)
            svc._handle_oow_zmq("PAUSE", topic="CMD")
            self.assertEqual(svc.state, "PAUSED")
            svc._handle_oow_zmq("STOP", topic="CMD")
            self.assertEqual(svc.state, "STOPPED")
            self.assertIsNone(svc.logger)
            # Opakované volání _export_outputs_once po nulování loggeru nesmí vyhodit chybu
            svc._export_outputs_once()

            # DISTANCE v cm -> m a převod na vůli před předním čelem (-0.18 m) jen jako fallback bez SURFACE
            self.assertAlmostEqual(svc._distance_cm_to_m(25.0), 0.25, places=4)
            self.assertAlmostEqual(svc._distance_cm_to_m(70.5), 0.705, places=4)
            now = time.monotonic()
            svc._lidar_distance_m = 0.73
            svc._last_lidar_dist_ts = now
            svc._last_surface_ts = -1.0
            self.assertAlmostEqual(svc._effective_obstacle_m(now), 0.55, places=4)
            # Čerstvý SURFACE má absolutní přednost před širším DISTANCE (ignoruje boční stěny v y ∈ [-60,+60] cm)
            svc._lidar_distance_m = 0.25
            svc._surface_corridor_m = 1.40
            svc._last_surface_ts = now
            self.assertAlmostEqual(svc._effective_obstacle_m(now), 1.40, places=4)
        finally:
            svc.shutdown()

    def test_unreachable_frontiers_finish_cleanly_without_deadlock(self):
        gmap = TraversabilityGridMap(radius_m=8.0, cell_size_m=0.10, pad_m=2.0)
        gmap.mark_robot_footprint_free(0.0, 0.0)
        # Uvnitř uzavřená FREE místnost ([-1.2, 1.2]^2), vně zdi ještě pás FREE sousedící s UNKNOWN -> nedosažitelné shluky
        cls_grid = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(K_GRID_N):
            xb = -6.0 + (ix + 0.5) * 0.10
            for iy in range(K_GRID_N):
                yb = -6.0 + (iy + 0.5) * 0.10
                r_box = max(abs(xb), abs(yb))
                if 1.1 <= r_box <= 1.5:
                    cls_grid[ix, iy] = CellClass.OBSTACLE
                elif r_box < 1.1 or (1.5 < r_box <= 2.3 and abs(xb) < 1.0):
                    cls_grid[ix, iy] = CellClass.SMOOTH
        for _ in range(4):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_grid)

        plan = gmap.build_planning_grid(hard_radius_m=0.36)
        planner = FrontierExplorer(radius_m=8.0)
        raw_clusters = planner.detect_frontier_clusters(plan, now=0.0)
        self.assertGreater(len(raw_clusters), 0)

        target, reachable_cnt = planner.select_next_target(plan, 0.0, 0.0, 0.0, now=0.0)
        self.assertIsNone(target)
        self.assertEqual(reachable_cnt, 0)

        ctrl = ExploreMotionController(radius_m=8.0, scan_on_start=False)
        ctrl.start()
        pose = ExplorePose(x_m=0.0, y_m=0.0, yaw_rad=0.0, valid=True, ts_mono=1.0)
        # 3.0 s hystereze při frontiers_remaining == 0 -> nejprve čeká s FORCE_REPLAN, po >= 3.0 s jde do RETURNING_HOME
        out1 = ctrl.step(1.0, pose, obstacle_m=2.0, target=None, frontiers_remaining=0, home_path=[], plan_grid=plan, frames_integrated=4)
        self.assertEqual(out1.nav_state, NAV_EXPLORING)
        self.assertEqual(out1.event, "FORCE_REPLAN")
        out_rh = ctrl.step(4.1, pose, obstacle_m=2.0, target=None, frontiers_remaining=0, home_path=[], plan_grid=plan, frames_integrated=4)
        self.assertEqual(out_rh.nav_state, NAV_RETURNING_HOME)
        out2 = ctrl.step(4.2, pose, obstacle_m=2.0, target=None, frontiers_remaining=0, home_path=[], plan_grid=plan, frames_integrated=4)
        self.assertEqual(out2.nav_state, NAV_FINISHED)

        # Záložní timeout i kdyby frontiers_remaining zůstalo > 0 bez cíle
        ctrl2 = ExploreMotionController(radius_m=8.0, scan_on_start=False)
        ctrl2.start()
        out_wait = ctrl2.step(10.0, pose, obstacle_m=2.0, target=None, frontiers_remaining=2, home_path=[], plan_grid=plan, frames_integrated=4)
        self.assertEqual(out_wait.nav_state, NAV_EXPLORING)
        out_timeout = ctrl2.step(13.6, pose, obstacle_m=2.0, target=None, frontiers_remaining=2, home_path=[], plan_grid=plan, frames_integrated=4)
        self.assertEqual(out_timeout.nav_state, NAV_RETURNING_HOME)

    def test_tight_indoor_doorway_viewpoint_and_blocked_front_rotation(self):
        gmap = TraversabilityGridMap(radius_m=10.0, cell_size_m=0.10, pad_m=2.0)
        gmap.mark_robot_footprint_free(0.0, 0.0)
        # Místnost s úzkými dveřmi širokými ~0.9 m na x=1.6..1.8, y in [-0.45, +0.45], za dveřmi kousek FREE vedoucí do UNKNOWN
        cls_grid = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(K_GRID_N):
            xb = -6.0 + (ix + 0.5) * 0.10
            for iy in range(K_GRID_N):
                yb = -6.0 + (iy + 0.5) * 0.10
                if abs(xb) <= 2.2 and abs(yb) <= 2.2:
                    if xb >= 1.6 and xb <= 1.8 and abs(yb) >= 0.45:
                        cls_grid[ix, iy] = CellClass.OBSTACLE
                    elif xb <= 1.9 or abs(yb) < 0.45:
                        cls_grid[ix, iy] = CellClass.SMOOTH
        for _ in range(4):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_grid)

        plan = gmap.build_planning_grid(hard_radius_m=0.36)
        planner = FrontierExplorer(radius_m=10.0)
        tgt, reachable_cnt = planner.select_next_target(plan, 0.0, 0.0, 0.0, now=0.0)
        self.assertIsNotNone(tgt)
        self.assertGreaterEqual(reachable_cnt, 1)

        # Robot stojí čelem ke zdi (obstacle_m=0.30), ale trasa vede vlevo (+Y): musí se bezpečně otáčet na místě
        ctrl = ExploreMotionController(radius_m=10.0, scan_on_start=False)
        ctrl.start()
        pose = ExplorePose(x_m=0.0, y_m=0.0, yaw_rad=0.0, valid=True, ts_mono=1.0)
        side_tgt = FrontierTarget(
            cluster_id=0,
            viewpoint_x=0.0,
            viewpoint_y=2.0,
            viewpoint_yaw_rad=math.pi / 2.0,
            frontier_x=0.0,
            frontier_y=2.5,
            gain_cells=5,
            path_dist_m=2.0,
            path_xy=[(0.0, 1.0), (0.0, 2.0)],
            is_boundary=False,
            score=1.0,
        )
        out = ctrl.step(1.0, pose, obstacle_m=0.30, target=side_tgt, frontiers_remaining=1, home_path=[], plan_grid=plan, frames_integrated=5)
        self.assertEqual(out.nav_state, NAV_EXPLORING)
        self.assertAlmostEqual(out.left_cms + out.right_cms, 0.0, places=3)
        self.assertGreater(out.right_cms, out.left_cms)

    def test_no_backing_up_and_safe_return_home_tiers(self):
        # 1) _apply_safety_guards vždy zakáže zápornou dopřednou rychlost a v=0 otáčku nezablokuje čelní pojistkou
        ctrl = ExploreMotionController(radius_m=10.0, scan_on_start=False)
        ctrl.start()
        pose = ExplorePose(x_m=0.0, y_m=0.0, yaw_rad=0.0, valid=True, ts_mono=1.0)
        v_safe, _, _ = ctrl._apply_safety_guards(pose, -20.0, 0.0, obstacle_m=2.0)
        self.assertEqual(v_safe, 0.0)
        v_rot, w_rot, em_rot = ctrl._apply_safety_guards(pose, 0.0, 0.50, obstacle_m=0.10)
        self.assertEqual(v_rot, 0.0)
        self.assertAlmostEqual(w_rot, 0.50, places=4)
        self.assertFalse(em_rot)

        # 2) Tier 3 plan_path_to: přepážka odděluje start (0,0) od robota (-4.0, 0.0) -> nesmí projít zdí,
        #    vrátí cestu k nejbližšímu dosažitelnému bodu; při prázdné home_path motion_controller stojí (v=0)
        gmap = TraversabilityGridMap(radius_m=10.0, cell_size_m=0.10, pad_m=2.0)
        cls_left = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        cls_left[50:88, 45:76] = CellClass.SMOOTH      # podlaha kolem robota (-4.0, 0.0) .. (-2.2, 0.0)
        cls_left[78:83, 45:76] = CellClass.OBSTACLE    # dělicí zeď v x = -2.2..-1.8
        cls_right = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        cls_right[45:75, 45:76] = CellClass.SMOOTH     # podlaha kolem startu (0, 0)
        cls_right[38:43, 45:76] = CellClass.OBSTACLE   # táž dělicí zeď z pohledu od startu
        for _ in range(3):
            gmap.integrate_surface_patch(-4.0, 0.0, 0.0, cls_left)
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_right)
        plan = gmap.build_planning_grid(hard_radius_m=0.34)
        fe = FrontierExplorer(radius_m=10.0)
        hp = fe.plan_path_to(plan, -4.0, 0.0, 0.0, 0.0)
        self.assertGreater(len(hp), 0)
        self.assertLess(hp[-1][0], -2.0)  # zůstane bezpečně před dělicí zdí

        ctrl_h = ExploreMotionController(radius_m=10.0, scan_on_start=False)
        ctrl_h.start()
        ctrl_h.request_return_home()
        pose_blocked = ExplorePose(x_m=-8.0, y_m=0.0, yaw_rad=0.0, valid=True, ts_mono=1.0)
        out_stop = ctrl_h.step(
            1.0, pose_blocked, obstacle_m=2.0, target=None, frontiers_remaining=0, home_path=[], plan_grid=plan, frames_integrated=5
        )
        self.assertEqual(out_stop.nav_state, NAV_RETURNING_HOME)
        self.assertAlmostEqual(out_stop.target_v_cms, 0.0, places=3)
        self.assertEqual(out_stop.event, "FORCE_REPLAN")

        # 3) Asymetrická otočka o 180° při RETURNING_HOME v chodbě u pravé stěny vybere volnější stranu (+Y CCW)
        gmap_c = TraversabilityGridMap(radius_m=10.0, cell_size_m=0.10, pad_m=2.0)
        gmap_c.mark_robot_footprint_free(0.0, 0.0, yaw_rad=0.0)
        cls_c = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(45, 76):
            for iy in range(42, 79):
                yb = -6.0 + (iy + 0.5) * 0.10
                if yb <= -0.45 or yb >= 0.75:
                    cls_c[ix, iy] = CellClass.OBSTACLE
                else:
                    cls_c[ix, iy] = CellClass.SMOOTH
        for _ in range(3):
            gmap_c.integrate_surface_patch(0.0, 0.0, 0.0, cls_c)
        plan_c = gmap_c.build_planning_grid(hard_radius_m=0.34)
        ctrl_ta = ExploreMotionController(radius_m=10.0, scan_on_start=False)
        ctrl_ta.start()
        pose_ta = ExplorePose(x_m=0.0, y_m=0.0, yaw_rad=0.0, valid=True, ts_mono=1.0)
        back_tgt = FrontierTarget(
            cluster_id=0, viewpoint_x=-1.0, viewpoint_y=0.0, viewpoint_yaw_rad=math.pi,
            frontier_x=-1.4, frontier_y=0.0, gain_cells=5, path_dist_m=1.0,
            path_xy=[(-0.5, 0.0), (-1.0, 0.0)], is_boundary=False, score=1.0,
        )
        out_ta = ctrl_ta.step(
            1.0, pose_ta, obstacle_m=2.0, target=back_tgt, frontiers_remaining=1, home_path=[], plan_grid=plan_c, frames_integrated=5
        )
        self.assertEqual(out_ta.nav_state, NAV_EXPLORING)
        self.assertAlmostEqual(out_ta.target_v_cms, 0.0, places=3)
        self.assertGreater(out_ta.right_cms, out_ta.left_cms)  # CCW (+Y) mimo pravou zeď

    def test_ray_carving_clears_dynamic_walker_and_protects_static_wall(self):
        gmap = TraversabilityGridMap(radius_m=10.0, cell_size_m=0.10, pad_m=2.0)
        gmap.mark_robot_footprint_free(0.0, 0.0)

        # Podlaha pod x=1.6 m nejprve potvrzená jako FREE
        cls_g = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(74, 80):  # x in [1.4, 2.0]
            for iy in range(58, 63):  # y in [-0.2, +0.3]
                cls_g[ix, iy] = CellClass.SMOOTH
        gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_g)
        self.assertEqual(int(gmap.cell_state[gmap.world_to_idx_10(1.65, 0.05)]), STATE_FREE)

        # 1) Chodec na x=3.55 m (> 2.8 m) po 4 snímcích + chodec na x=1.65 m + tenký statický sloup na (2.05, 0.85)
        cls_w = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        cls_w[60 + 35, 60] = CellClass.OBSTACLE  # walker at (3.55, 0.05)
        cls_w[60 + 16, 60] = CellClass.OBSTACLE  # walker at (1.65, 0.05)
        cls_w[60 + 20, 60 + 8] = CellClass.OBSTACLE  # static pole at (2.05, 0.85)
        for _ in range(4):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_w)

        w35 = gmap.world_to_idx_10(3.55, 0.05)
        w16 = gmap.world_to_idx_10(1.65, 0.05)
        pole = gmap.world_to_idx_10(2.05, 0.85)
        self.assertEqual(int(gmap.cell_state[w35]), STATE_OBSTACLE_3D)
        self.assertLessEqual(float(gmap.log_odds_3d[w35]), 1.85)
        self.assertEqual(int(gmap.cell_state[w16]), STATE_OBSTACLE_3D)
        self.assertEqual(int(gmap.cell_state[pole]), STATE_OBSTACLE_3D)

        # 2) Chodec odejde: paprsek teď trefí zadní stěnu na x=5.25 m, y in [-0.2,+0.3], zatímco sloup na (2.05, 0.85) zůstává
        cls_clear = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        cls_clear[60 + 52, 58:63] = CellClass.OBSTACLE  # back wall across y in [-0.2, +0.3] at x=5.25 m
        cls_clear[60 + 20, 60 + 8] = CellClass.OBSTACLE  # pole still present
        for _ in range(3):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_clear)

        back_w = gmap.world_to_idx_10(5.25, 0.05)
        self.assertEqual(int(gmap.cell_state[w35]), STATE_UNKNOWN)  # vzdálený chodec vyčištěn zpět na UNKNOWN
        self.assertEqual(int(gmap.cell_state[w16]), STATE_FREE)     # blízký chodec nad potvrzenou zemí zpět na FREE
        self.assertEqual(int(gmap.cell_state[back_w]), STATE_OBSTACLE_3D)
        self.assertEqual(int(gmap.cell_state[pole]), STATE_OBSTACLE_3D)


class TestScanToMapLocalization(unittest.TestCase):
    @staticmethod
    def _corridor_obs_fn(theta_rad: float = 0.0, t_junction: bool = False):
        c = math.cos(theta_rad)
        s = math.sin(theta_rad)

        def obs(wx: float, wy: float) -> bool:
            # Převod do souřadného systému chodby: u podél chodby, v napříč chodby
            u = c * wx + s * wy
            v = -s * wx + c * wy
            if not t_junction:
                return -2.0 <= u <= 18.0 and (1.35 <= abs(v) <= 1.75)
            # T-křižovatka na konci chodby: hlavní koridor u in [-2, 12], |v|=1.4..1.8;
            # příčná chodba u in [12, 15.2] s koncovou zdí v u in [15.0, 15.4] a bočními v |v|<=4.0
            if -2.0 <= u <= 12.0 and (1.35 <= abs(v) <= 1.75):
                return True
            if 15.0 <= u <= 15.4 and abs(v) <= 4.2:
                return True
            if 11.8 <= u <= 15.2 and (3.8 <= abs(v) <= 4.2):
                return True
            return False

        return obs

    def _build_corridor_map(
        self,
        theta_rad: float = 0.0,
        t_junction: bool = False,
        n_frames: int = 55,
        age_pad_frames: int = 0,
    ) -> TraversabilityGridMap:
        gmap = TraversabilityGridMap(radius_m=22.0, cell_size_m=0.10, pad_m=4.0)
        gmap.mark_robot_footprint_free(0.0, 0.0)
        obs_fn = self._corridor_obs_fn(theta_rad=theta_rad, t_junction=t_junction)
        c = math.cos(theta_rad)
        s = math.sin(theta_rad)
        u_max = 12.5 if t_junction else 13.0
        for i in range(n_frames):
            u = 0.5 + (u_max * i) / max(1, n_frames - 1)
            rx = u * c
            ry = u * s
            cls_grid, _ = synthesize_surface_patch(rx, ry, theta_rad, obs_fn)
            gmap.integrate_surface_patch(rx, ry, theta_rad, cls_grid)
        if age_pad_frames > 0:
            cls_pad = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
            # Označíme vzdálené dummy ground buňky mimo chodbu, aby frames_integrated postoupilo dopředu
            cls_pad[60, 60] = CellClass.SMOOTH
            for _ in range(age_pad_frames):
                gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_pad)
        return gmap

    def test_pose_tracker_se2_correction_preserves_traveled_and_rotates_motion(self):
        tr = ExplorePoseTracker()
        for step_i, xm in enumerate((0.0, 1.0, 2.0, 3.0, 4.0)):
            tr.update_local_odom({"x_m": xm, "y_m": 0.0, "yaw_deg": 0.0, "ready": True}, now=1.0 + 0.25 * step_i)
        traveled_before = tr.traveled_m
        self.assertAlmostEqual(traveled_before, 4.0, places=3)

        # Aplikujeme opravu pózy z (4, 0, 0°) na (4.0, -1.5, -10°) při stejné odometrii
        ox, oy, oyaw = tr.get_raw_odom_pose()
        tr.set_map_pose_for_odom(
            ox, oy, oyaw, 4.0, -1.5, math.radians(-10.0), is_loop_closure=True
        )
        self.assertAlmostEqual(tr.traveled_m, traveled_before, places=4)
        mx, my, myaw = tr.get_map_pose()
        self.assertAlmostEqual(mx, 4.0, places=3)
        self.assertAlmostEqual(my, -1.5, places=3)
        self.assertAlmostEqual(math.degrees(myaw), -10.0, places=2)
        self.assertEqual(tr.loop_closure_count, 1)

        # Další kroky vpřed v surové odometrii (+2.0 m v +X_odom) musí jet pod opraveným úhlem -10°
        tr.update_local_odom({"x_m": 5.0, "y_m": 0.0, "yaw_deg": 0.0, "ready": True}, now=2.5)
        tr.update_local_odom({"x_m": 6.0, "y_m": 0.0, "yaw_deg": 0.0, "ready": True}, now=3.0)
        mx2, my2, myaw2 = tr.get_map_pose()
        self.assertAlmostEqual(mx2, 4.0 + 2.0 * math.cos(math.radians(-10.0)), places=3)
        self.assertAlmostEqual(my2, -1.5 + 2.0 * math.sin(math.radians(-10.0)), places=3)
        self.assertAlmostEqual(math.degrees(myaw2), -10.0, places=2)

        tr.reset()
        self.assertEqual(tr.map_corr_count, 0)
        self.assertEqual(tr.loop_closure_count, 0)
        self.assertEqual(tr.odom_to_map(1.0, 2.0, 0.5), (1.0, 2.0, 0.5))

    def test_local_matcher_1d_corridor_observability_vs_2d_junction(self):
        # 1) Rovná chodba otočená o 35°: koriguje příčnou chybu + yaw, ale podélnou složku nechá na pokoji
        theta = math.radians(35.0)
        gmap = self._build_corridor_map(theta_rad=theta, t_junction=False, n_frames=55, age_pad_frames=65)
        obs_fn = self._corridor_obs_fn(theta_rad=theta, t_junction=False)

        c = math.cos(theta)
        s = math.sin(theta)
        true_u, true_v = 6.5, 0.0
        true_x = true_u * c - true_v * s
        true_y = true_u * s + true_v * c
        cls_grid, _ = synthesize_surface_patch(true_x, true_y, theta, obs_fn)

        # Injektujeme chybu: podélně +0.22 m, příčně +0.26 m, yaw +3.2°
        err_u, err_v = 0.22, 0.26
        pose_x = true_x + err_u * c - err_v * s
        pose_y = true_y + err_u * s + err_v * c
        pose_yaw = wrap_pi(theta + math.radians(3.2))

        matcher = ScanToMapMatcher()
        res_spin = matcher.match(
            gmap, pose_x, pose_y, pose_yaw, cls_grid, traveled_m=6.5, now=9.5, wz_rad_s=math.radians(30.0)
        )
        self.assertFalse(res_spin.accepted)
        self.assertEqual(res_spin.reason, "high_wz")

        res = matcher.match(gmap, pose_x, pose_y, pose_yaw, cls_grid, traveled_m=6.5, now=10.0)
        self.assertTrue(res.accepted, f"Local match neuspěl: {res}")
        self.assertEqual(res.mode, "local")
        self.assertFalse(res.observability_2d)

        corr_u = res.dx * c + res.dy * s
        corr_v = -res.dx * s + res.dy * c
        self.assertLess(abs(corr_u), 0.035, f"Podélná korekce v rovném koridoru byla moc velká: {corr_u:.3f} m")
        self.assertLess(corr_v, -0.04, f"Příčná korekce měla opravit +0.26 m chybu směrem k 0: {corr_v:.3f} m")
        self.assertLess(res.dyaw_rad, -math.radians(0.4))

        # 2) T-křižovatka u koncové stěny -> plná 2D pozorovatelnost
        gmap_t = self._build_corridor_map(theta_rad=0.0, t_junction=True, n_frames=55, age_pad_frames=65)
        obs_t = self._corridor_obs_fn(theta_rad=0.0, t_junction=True)
        cls_t, _ = synthesize_surface_patch(11.0, 0.0, 0.0, obs_t)
        matcher_t = ScanToMapMatcher()
        res_t = matcher_t.match(
            gmap_t, 11.24, 0.22, math.radians(3.0), cls_t, traveled_m=11.0, now=10.0
        )
        self.assertTrue(res_t.accepted, f"2D local match neuspěl: {res_t}")
        self.assertTrue(res_t.observability_2d)
        self.assertLess(res_t.dx, -0.04)
        self.assertLess(res_t.dy, -0.04)
        self.assertLess(res_t.dyaw_rad, 0.0)

    def test_wide_loop_closure_hallway_return_and_t_junction(self):
        # 1) Scénář 01-30-46: návrat chodbou k (0, 0) s velkým driftem (+1.25 m stranou, +5.0° yaw)
        gmap = self._build_corridor_map(theta_rad=0.0, t_junction=False, n_frames=60, age_pad_frames=85)
        obs_fn = self._corridor_obs_fn(theta_rad=0.0, t_junction=False)

        # Robot jede zpět chodbou směrem k (0, 0) na skutečné poloze (5.5, 0.0, yaw=pi), ale odometrie je posunutá
        true_x, true_y, true_yaw = 5.5, 0.0, math.pi
        cls_ret, _ = synthesize_surface_patch(true_x, true_y, true_yaw, obs_fn)

        tr = ExplorePoseTracker()
        tr.update_local_odom({"x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0, "ready": True}, now=1.0)
        tr.update_local_odom({"x_m": 5.5, "y_m": 1.25, "yaw_deg": 185.0, "ready": True}, now=2.0)

        matcher = ScanToMapMatcher()
        ox, oy, oyaw = tr.get_raw_odom_pose()
        mx, my, myaw = tr.odom_to_map(ox, oy, oyaw)
        res = matcher.match(gmap, mx, my, myaw, cls_ret, traveled_m=32.0, now=60.0)
        self.assertTrue(res.accepted, f"Loop-closure v koridoru se neaktivovalo: {res}")
        self.assertEqual(res.mode, "loop_closure")

        tr.set_map_pose_for_odom(
            ox, oy, oyaw, res.corrected_x, res.corrected_y, res.corrected_yaw, is_loop_closure=True
        )
        snapped_x, snapped_y, snapped_yaw = tr.get_map_pose()
        self.assertLess(abs(snapped_y - true_y), 0.18)
        self.assertLess(abs(math.degrees(wrap_pi(snapped_yaw - true_yaw))), 1.5)

        # Následný návrat domů přes FrontierExplorer vede bezpečně koridorem na (0, 0)
        plan = gmap.build_planning_grid(hard_radius_m=0.38)
        fe = FrontierExplorer(radius_m=22.0)
        hp = fe.plan_path_to(plan, snapped_x, snapped_y, 0.0, 0.0)
        self.assertGreater(len(hp), 2)
        self.assertLess(math.hypot(hp[-1][0], hp[-1][1]), 0.45)

        # 2) Plný 2D loop-closure při návratu k T-křižovatce s 2D driftem (dx=+1.10, dy=+1.20, dyaw=+6°)
        gmap_t = self._build_corridor_map(theta_rad=0.0, t_junction=True, n_frames=60)
        obs_t = self._corridor_obs_fn(theta_rad=0.0, t_junction=True)
        # Simulujeme, že robot po zmapování křižovatky odjel prozkoumat boční odbočku (85 snímků),
        # takže stěny T-křižovatky mají věk >= 85 snímků (staré statické stěny)
        cls_branch, _ = synthesize_surface_patch(13.5, 2.5, math.pi / 2.0, obs_t)
        for _ in range(85):
            gmap_t.integrate_surface_patch(13.5, 2.5, math.pi / 2.0, cls_branch)
        cls_tj, _ = synthesize_surface_patch(10.8, 0.0, 0.0, obs_t)
        matcher_t = ScanToMapMatcher()
        res_tj = matcher_t.match(
            gmap_t,
            10.8 + 1.10,
            1.20,
            math.radians(6.0),
            cls_tj,
            traveled_m=35.0,
            now=70.0,
        )
        self.assertTrue(res_tj.accepted, f"2D loop-closure neuspělo: {res_tj}")
        self.assertEqual(res_tj.mode, "loop_closure")
        self.assertTrue(res_tj.observability_2d)
        self.assertLess(math.hypot(res_tj.corrected_x - 10.8, res_tj.corrected_y), 0.18)
        self.assertLess(abs(math.degrees(res_tj.corrected_yaw)), 1.5)

    def test_single_wall_never_false_snaps_and_old_walls_are_protected(self):
        # 1) Viditelná jen jedna stěna (y=+1.4) + v mapě obě stěny (y=±1.4): s velkým driftem nesmí 1D loop-closure přeskočit
        gmap = self._build_corridor_map(theta_rad=0.0, t_junction=False, n_frames=55, age_pad_frames=85)

        def single_wall_obs(wx: float, wy: float) -> bool:
            return -2.0 <= wx <= 18.0 and (1.35 <= wy <= 1.75)

        cls_one, _ = synthesize_surface_patch(6.0, 0.0, 0.0, single_wall_obs)
        matcher = ScanToMapMatcher()
        res = matcher.match(gmap, 6.0, 1.35, 0.0, cls_one, traveled_m=30.0, now=50.0)
        self.assertNotEqual(res.mode, "loop_closure")

        # 2) protect_old_walls=True zachová starou potvrzenou zeď (>=40 snímků), ale novou dočasnou překážku vygumuje
        gmap_p = TraversabilityGridMap(radius_m=10.0, cell_size_m=0.10, pad_m=2.0)
        cls_old = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        cls_old[60 + 20, 56:65] = CellClass.OBSTACLE  # stará zeď na x=2.05 m
        for _ in range(5):
            gmap_p.integrate_surface_patch(0.0, 0.0, 0.0, cls_old)

        # Posuneme věk mapy o 42 snímků prázdným okolím tak, aby stará zeď měla věk >= 42
        cls_pad = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for _ in range(42):
            gmap_p.integrate_surface_patch(0.0, 0.0, 0.0, cls_pad)

        # Teď přidáme čerstvého "chodce" na x=1.25 m (věk < 40)
        cls_new = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        cls_new[60 + 12, 59:62] = CellClass.OBSTACLE
        for _ in range(3):
            gmap_p.integrate_surface_patch(0.0, 0.0, 0.0, cls_new)

        old_idx = gmap_p.world_to_idx_10(2.05, 0.05)
        new_idx = gmap_p.world_to_idx_10(1.25, 0.05)
        self.assertEqual(int(gmap_p.cell_state[old_idx]), STATE_OBSTACLE_3D)
        self.assertEqual(int(gmap_p.cell_state[new_idx]), STATE_OBSTACLE_3D)

        # Přijde pohled skrz až k x=4.05 m s protect_old_walls=True -> chodec (věk < 40) zmizí, stará zeď přežije
        cls_through = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        cls_through[60 + 40, 56:65] = CellClass.OBSTACLE
        for _ in range(3):
            gmap_p.integrate_surface_patch(0.0, 0.0, 0.0, cls_through, protect_old_walls=True)

        self.assertEqual(int(gmap_p.cell_state[old_idx]), STATE_OBSTACLE_3D)
        self.assertEqual(int(gmap_p.cell_state[new_idx]), STATE_UNKNOWN)


class TestKeepRightNavigation(unittest.TestCase):
    @staticmethod
    def _build_corridor_plan(half_width_m: float, x_max_m: float = 11.0, hard_radius_m: float = 0.36):
        gmap = TraversabilityGridMap(radius_m=15.0, cell_size_m=0.10, pad_m=2.0)
        gmap.mark_robot_footprint_free(0.0, 0.0)
        cls_corridor = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(K_GRID_N):
            xb = -6.0 + (ix + 0.5) * 0.10
            for iy in range(K_GRID_N):
                yb = -6.0 + (iy + 0.5) * 0.10
                if abs(xb) <= 5.5 and abs(yb) <= half_width_m + 0.5:
                    if abs(yb) >= half_width_m:
                        cls_corridor[ix, iy] = CellClass.OBSTACLE
                    else:
                        cls_corridor[ix, iy] = CellClass.SMOOTH
        for step_x in np.arange(0.0, x_max_m - 1.5, 2.0):
            for _ in range(3):
                gmap.integrate_surface_patch(float(step_x), 0.0, 0.0, cls_corridor)
        return gmap.build_planning_grid(hard_radius_m=hard_radius_m)

    def test_corridor_keep_right_outbound_and_return_and_narrow_centerline(self):
        fe = FrontierExplorer(radius_m=15.0, keep_right=True)

        # 1) Široká chodba 3,0 m (y = ±1,5 m): tam (+X) drží pravou stranu (y ~ -0,75 m), zpět (-X) opačnou pravou (y ~ +0,75 m)
        plan_3m = self._build_corridor_plan(half_width_m=1.50, x_max_m=11.0)
        path_out = fe.plan_path_to(plan_3m, 0.5, 0.0, 9.5, 0.0)
        mid_out = [y for x, y in path_out if 2.0 <= x <= 8.0]
        self.assertGreater(len(mid_out), 2)
        self.assertTrue(all(-1.00 <= y <= -0.55 for y in mid_out), f"3m outbound y={mid_out}")

        path_ret = fe.plan_path_to(plan_3m, 9.5, 0.0, 0.5, 0.0)
        mid_ret = [y for x, y in path_ret if 2.0 <= x <= 8.0]
        self.assertGreater(len(mid_ret), 2)
        self.assertTrue(all(0.55 <= y <= 1.00 for y in mid_ret), f"3m return y={mid_ret}")

        # 2) Střední chodba 2,0 m (y = ±1,0 m): posune se doprava na střed ~0,65 m od pravé zdi (>=0,35 m bok, >=1,0 m vlevo)
        plan_2m = self._build_corridor_plan(half_width_m=1.00, x_max_m=11.0)
        path_2m = fe.plan_path_to(plan_2m, 0.5, 0.0, 9.5, 0.0)
        mid_2m = [y for x, y in path_2m if 2.0 <= x <= 8.0]
        self.assertGreater(len(mid_2m), 2)
        self.assertTrue(all(-0.50 <= y <= -0.20 for y in mid_2m), f"2m outbound y={mid_2m}")

        # 3) Úzký průchod / dveře 1,30 m (y = ±0,65 m): drží střed, netiskne se ke zdi
        plan_narrow = self._build_corridor_plan(half_width_m=0.65, x_max_m=9.0, hard_radius_m=0.34)
        path_narrow = fe.plan_path_to(plan_narrow, 0.5, 0.0, 7.5, 0.0)
        mid_narrow = [y for x, y in path_narrow if 2.0 <= x <= 6.0]
        self.assertGreater(len(mid_narrow), 2)
        self.assertTrue(all(abs(y) <= 0.16 for y in mid_narrow), f"1.3m narrow y={mid_narrow}")

    def test_right_hand_rule_at_symmetric_t_junction_and_cw_init_scan(self):
        # Symetrická T-křižovatka: vepředu zeď, vlevo (+Y) i vpravo (-Y) totožné frontiery
        gmap = TraversabilityGridMap(radius_m=12.0, cell_size_m=0.10, pad_m=2.0)
        gmap.mark_robot_footprint_free(0.0, 0.0)
        cls_tj = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(K_GRID_N):
            xb = -6.0 + (ix + 0.5) * 0.10
            for iy in range(K_GRID_N):
                yb = -6.0 + (iy + 0.5) * 0.10
                if -1.5 <= xb <= 2.2 and abs(yb) <= 3.6:
                    if xb >= 1.6:
                        cls_tj[ix, iy] = CellClass.OBSTACLE
                    elif xb <= 0.2 and abs(yb) >= 1.3:
                        cls_tj[ix, iy] = CellClass.OBSTACLE
                    elif abs(yb) <= 2.8:
                        cls_tj[ix, iy] = CellClass.SMOOTH
        for _ in range(4):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_tj)

        plan = gmap.build_planning_grid(hard_radius_m=0.36)
        fe = FrontierExplorer(radius_m=12.0, keep_right=True)
        tgt, cnt = fe.select_next_target(plan, 0.0, 0.0, 0.0, now=0.0)
        self.assertIsNotNone(tgt)
        self.assertGreaterEqual(cnt, 2)
        self.assertLess(tgt.viewpoint_y, -0.5, f"Očekávána pravá odbočka (y<0), vybráno {tgt}")

        # Úvodní 360° sken točí doprava (CW: left_cms > right_cms)
        ctrl = ExploreMotionController(radius_m=10.0, scan_on_start=True)
        ctrl.start()
        pose = ExplorePose(x_m=0.0, y_m=0.0, yaw_rad=0.0, valid=True, ts_mono=1.0)
        out = ctrl.step(1.0, pose, obstacle_m=3.0, target=None, frontiers_remaining=0, home_path=[], plan_grid=plan, frames_integrated=1)
        self.assertEqual(out.nav_state, NAV_INIT_SCAN)
        self.assertGreater(out.left_cms, out.right_cms)


class TestTemporalPersistenceAndRecheck(unittest.TestCase):
    def test_20s_temporal_persistence_caps_near_walker_and_promotes_static_wall(self):
        gmap = TraversabilityGridMap(radius_m=10.0, cell_size_m=0.10, pad_m=2.0, static_confirm_span_s=20.0)
        gmap.mark_robot_footprint_free(0.0, 0.0)

        # 1) Blízký chodec na x=1.55 m (hluboko pod starým prahem 2.8 m!) po dobu 3 s (10 snímků):
        #    log_odds_3d musí mít strop <= 1.80 (nikoliv 4.0) a zmizet při průhledu do x=4.55 m
        cls_walk = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        cls_walk[60 + 15, 58:63] = CellClass.OBSTACLE  # x=1.55 m, y in [-0.2, +0.3]
        for k in range(10):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_walk, now_s=1.0 + 0.3 * k)
        w_idx = gmap.world_to_idx_10(1.55, 0.05)
        self.assertEqual(int(gmap.cell_state[w_idx]), STATE_OBSTACLE_3D)
        self.assertLessEqual(float(gmap.log_odds_3d[w_idx]), 1.81)

        cls_clear = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        cls_clear[60 + 45, 53:68] = CellClass.OBSTACLE
        for k in range(2):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_clear, now_s=5.0 + 0.2 * k)
        self.assertEqual(int(gmap.cell_state[w_idx]), STATE_UNKNOWN)
        self.assertGreaterEqual(int(gmap.obs_cleared_count[w_idx]), 1)
        self.assertLess(float(gmap.obs_first_ts[w_idx]), 0.0)

        # 2) Zavřené dveře na stejném místě (obs_cleared_count >= 1) viděné přes > 20 s:
        #    zůstanou semi-statické (log_odds_3d <= 2.20) a scan_matcher je vyřadí z kotev
        for t in (10.0, 15.0, 22.0, 28.0, 35.0):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_walk, now_s=t)
        self.assertEqual(int(gmap.cell_state[w_idx]), STATE_OBSTACLE_3D)
        self.assertLessEqual(float(gmap.log_odds_3d[w_idx]), 2.21)

        # 3) Pravá statická zeď na x=2.55 m (obs_cleared_count == 0) viděná >= 20 s dosáhne plné jistoty > 2.5
        cls_wall = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        cls_wall[60 + 25, 45:76] = CellClass.OBSTACLE
        for k, t in enumerate((1.0, 2.0, 5.0, 12.0, 22.0, 23.0, 24.0)):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_wall, now_s=t)
        st_idx = gmap.world_to_idx_10(2.55, 1.05)
        self.assertEqual(int(gmap.cell_state[st_idx]), STATE_OBSTACLE_3D)
        self.assertGreater(float(gmap.log_odds_3d[st_idx]), 2.5)
        self.assertEqual(int(gmap.obs_cleared_count[st_idx]), 0)

        # Ověření vyloučení semi-statické buňky ze ScanToMapMatcher._build_local_dist_crop
        for _ in range(10):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8), now_s=36.0)
        wc, xlo, ylo, dm = ScanToMapMatcher._build_local_dist_crop(gmap, 0.0, 0.0, window_m=4.0, min_age_frames=2)
        self.assertGreater(wc, 10)
        self.assertGreater(float(dm[w_idx[0] - xlo, w_idx[1] - ylo]), 0.5)
        self.assertAlmostEqual(float(dm[st_idx[0] - xlo, st_idx[1] - ylo]), 0.0, places=3)

    def test_fragmented_01_25_08_corridor_blockage_triggers_recheck_while_solid_wall_does_not(self):
        # 1) Chodba s rozptýleným děravým zátarasem (případ 01-25-08) a UNKNOWN za ním:
        #    běžné frontiery neexistují -> select_next_target vybere cílený re-check
        gmap = TraversabilityGridMap(radius_m=12.0, cell_size_m=0.10, pad_m=2.0)
        gmap.mark_robot_footprint_free(0.0, 0.0)
        cls_base = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for rx in (0.0, 2.0):
            cls_scan = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
            for ix in range(K_GRID_N):
                xw = rx + (-6.0 + (ix + 0.5) * 0.10)
                for iy in range(K_GRID_N):
                    yw = -6.0 + (iy + 0.5) * 0.10
                    if -1.5 <= xw <= 5.2 and abs(yw) <= 1.8:
                        if abs(yw) >= 1.35 or xw <= -1.0:
                            cls_scan[ix, iy] = CellClass.OBSTACLE
                        elif xw <= 4.35:
                            cls_scan[ix, iy] = CellClass.SMOOTH
            for _ in range(3):
                gmap.integrate_surface_patch(rx, 0.0, 0.0, cls_scan, now_s=2.0)

        # Nespojité červené shluky chodce napříč chodbou v x ~ 4.4..4.6 m s mezerami
        cls_frag = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for x_off in (44, 45):
            cls_frag[60 + x_off, 48:52] = CellClass.OBSTACLE
            cls_frag[60 + x_off, 55:59] = CellClass.OBSTACLE
            cls_frag[60 + x_off, 62:66] = CellClass.OBSTACLE
            cls_frag[60 + x_off, 69:73] = CellClass.OBSTACLE
        for _ in range(3):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_frag, now_s=4.0)

        plan = gmap.build_planning_grid(hard_radius_m=0.36)
        fe = FrontierExplorer(radius_m=12.0)
        tgt, cnt = fe.select_next_target(plan, 0.0, 0.0, 0.0, now=25.0)
        self.assertIsNotNone(tgt)
        self.assertTrue(tgt.is_recheck)
        self.assertGreaterEqual(cnt, 1)
        self.assertGreater(tgt.frontier_x, 4.0)

        fe.mark_rechecked(tgt.frontier_x, tgt.frontier_y, radius_m=1.6, now=26.0)
        tgt2, cnt2 = fe.select_next_target(plan, 0.0, 0.0, 0.0, now=27.0)
        self.assertIsNone(tgt2)
        self.assertEqual(cnt2, 0)

        # 2) Souvislá pevná čelní zeď od kraje ke kraji (bez mezer) spojená s bočními stěnami re-check nespouští
        gmap_solid = TraversabilityGridMap(radius_m=12.0, cell_size_m=0.10, pad_m=2.0)
        gmap_solid.mark_robot_footprint_free(0.0, 0.0)
        cls_solid = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(K_GRID_N):
            xb = -6.0 + (ix + 0.5) * 0.10
            for iy in range(K_GRID_N):
                yb = -6.0 + (iy + 0.5) * 0.10
                if -1.5 <= xb <= 5.2 and abs(yb) <= 1.8:
                    if abs(yb) >= 1.35 or xb <= -1.0 or xb >= 4.4:
                        cls_solid[ix, iy] = CellClass.OBSTACLE
                    else:
                        cls_solid[ix, iy] = CellClass.SMOOTH
        for _ in range(4):
            gmap_solid.integrate_surface_patch(0.0, 0.0, 0.0, cls_solid, now_s=2.0)
        plan_solid = gmap_solid.build_planning_grid(hard_radius_m=0.36)
        fe_solid = FrontierExplorer(radius_m=12.0)
        self.assertEqual(len(fe_solid.detect_suspicious_barriers(plan_solid, now=25.0)), 0)


class TestOrientedFootprintMiniDwaAndBlocked(unittest.TestCase):
    def test_asymmetric_180_turnability_in_corridor_vs_narrow_dead_end(self):
        from pilot_explore.footprint import RobotFootprint

        fp = RobotFootprint()
        # 1) Chodba šířky 1,20 m: pravá zeď v y <= -0,45 m (vůle 45 cm), levá v y >= +0,75 m (vůle 75 cm)
        #    Otočka doprava (CW) koliduje, otočka doleva (CCW) projde čistě
        gmap = TraversabilityGridMap(radius_m=8.0, cell_size_m=0.10, pad_m=2.0)
        cls_c = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(40, 80):
            for iy in range(40, 80):
                yb = -6.0 + (iy + 0.5) * 0.10
                if yb <= -0.45 or yb >= 0.75:
                    cls_c[ix, iy] = CellClass.OBSTACLE
                else:
                    cls_c[ix, iy] = CellClass.SMOOTH
        for _ in range(3):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_c)
        plan = gmap.build_planning_grid(hard_radius_m=0.34)

        self.assertFalse(
            fp.check_turn_sweep_on_grid(
                plan.state_10, plan.origin_x_10, plan.origin_y_10, plan.res_10,
                0.0, 0.0, 0.0, math.pi, direction=-1.0, allow_unknown=False,
            )
        )
        self.assertTrue(
            fp.check_turn_sweep_on_grid(
                plan.state_10, plan.origin_x_10, plan.origin_y_10, plan.res_10,
                0.0, 0.0, 0.0, math.pi, direction=1.0, allow_unknown=False,
            )
        )
        ok_turn, chosen_dir = fp.can_turn_180(plan, 0.0, 0.0, 0.0, preferred_dir=-1.0)
        self.assertTrue(ok_turn)
        self.assertEqual(chosen_dir, 1.0)

        # 2) Úzká slepá kapsa 1,00 m (|y| >= 0,50 m): neotočitelná ani na jednu stranu
        gmap_n = TraversabilityGridMap(radius_m=8.0, cell_size_m=0.10, pad_m=2.0)
        cls_n = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(40, 80):
            for iy in range(40, 80):
                yb = -6.0 + (iy + 0.5) * 0.10
                cls_n[ix, iy] = CellClass.OBSTACLE if abs(yb) >= 0.50 else CellClass.SMOOTH
        for _ in range(3):
            gmap_n.integrate_surface_patch(0.0, 0.0, 0.0, cls_n)
        plan_n = gmap_n.build_planning_grid(hard_radius_m=0.34)
        ok_n, _ = fp.can_turn_180(plan_n, 0.0, 0.0, 0.0)
        self.assertFalse(ok_n)

    def test_dead_end_guard_01_09_24_places_peek_viewpoint_outside_pocket(self):
        # Široká místnost x in [-2.2, +1.5], y in [-1.8, +1.8] + úzká kapsa 1,0 m hluboká x in [1.5, 4.0], |y| < 0.50
        gmap = TraversabilityGridMap(radius_m=10.0, cell_size_m=0.10, pad_m=2.0)
        gmap.mark_robot_footprint_free(0.0, 0.0)
        cls = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(K_GRID_N):
            xb = -6.0 + (ix + 0.5) * 0.10
            for iy in range(K_GRID_N):
                yb = -6.0 + (iy + 0.5) * 0.10
                if -2.2 <= xb <= 4.6 and abs(yb) <= 2.2:
                    if xb <= 1.5:
                        if abs(yb) >= 1.8 or xb <= -1.9:
                            cls[ix, iy] = CellClass.OBSTACLE
                        else:
                            cls[ix, iy] = CellClass.SMOOTH
                    elif xb <= 4.0:
                        if abs(yb) >= 0.50:
                            cls[ix, iy] = CellClass.OBSTACLE
                        elif xb <= 3.7:
                            cls[ix, iy] = CellClass.SMOOTH
        for _ in range(4):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls)
        plan = gmap.build_planning_grid(hard_radius_m=0.34)
        fe = FrontierExplorer(radius_m=10.0)
        tgt, cnt = fe.select_next_target(plan, 0.0, 0.0, 0.0, now=0.0)
        self.assertIsNotNone(tgt)
        self.assertGreaterEqual(cnt, 1)
        # Robot nesmí zajet dovnitř do neotočitelné kapsy (x > 1.55); zastaví před ní a nakoukne
        self.assertLessEqual(tgt.viewpoint_x, 1.55, f"Viewpoint vjel do slepé kapsy: {tgt}")
        self.assertTrue(fe._is_turnable_viewpoint(plan, tgt.viewpoint_x, tgt.viewpoint_y, tgt.viewpoint_yaw_rad))

    def test_narrow_doorway_peek_then_traverse_once_room_mapped(self):
        # Místnost A (x in [-2.2, 1.5]) a úzké dveře 1,0 m (x in [1.5, 1.9], |y| < 0.50)
        def make_map(room_b_open: bool):
            gm = TraversabilityGridMap(radius_m=12.0, cell_size_m=0.10, pad_m=2.0)
            gm.mark_robot_footprint_free(0.0, 0.0)
            for rx in (0.0, 2.2) if room_b_open else (0.0,):
                cls = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
                for ix in range(K_GRID_N):
                    xw = rx + (-6.0 + (ix + 0.5) * 0.10)
                    for iy in range(K_GRID_N):
                        yw = -6.0 + (iy + 0.5) * 0.10
                        if -2.2 <= xw <= 5.2 and abs(yw) <= 2.2:
                            if xw <= -1.9 or (abs(yw) >= 1.8 and (xw < 1.5 or xw > 1.9)):
                                cls[ix, iy] = CellClass.OBSTACLE
                            elif 1.5 <= xw <= 1.9:
                                cls[ix, iy] = CellClass.OBSTACLE if abs(yw) >= 0.50 else CellClass.SMOOTH
                            elif xw < 1.5:
                                cls[ix, iy] = CellClass.SMOOTH
                            elif room_b_open:
                                if xw <= 4.3:
                                    cls[ix, iy] = CellClass.SMOOTH
                            else:
                                if xw <= 2.6 and abs(yw) < 0.50:
                                    cls[ix, iy] = CellClass.SMOOTH
                for _ in range(4):
                    gm.integrate_surface_patch(rx, 0.0, 0.0, cls)
            return gm.build_planning_grid(hard_radius_m=0.34)

        fe = FrontierExplorer(radius_m=12.0)
        plan_a = make_map(room_b_open=False)
        tgt_a, _ = fe.select_next_target(plan_a, 0.0, 0.0, 0.0, now=0.0)
        self.assertIsNotNone(tgt_a)
        self.assertLessEqual(tgt_a.viewpoint_x, 1.55)

        plan_b = make_map(room_b_open=True)
        tgt_b, _ = fe.select_next_target(plan_b, 0.0, 0.0, 0.0, now=0.0)
        self.assertIsNotNone(tgt_b)
        self.assertGreater(tgt_b.viewpoint_x, 2.2, f"Po odhalení místnosti B má projet dveřmi: {tgt_b}")

    def test_unknown_strictly_blocked_except_init_scan(self):
        from pilot_explore.footprint import RobotFootprint

        gmap = TraversabilityGridMap(radius_m=8.0, cell_size_m=0.10, pad_m=2.0)
        gmap.mark_robot_footprint_free(0.0, 0.0)  # pouze těsný půdorys pod šasi, okolí je UNKNOWN
        plan = gmap.build_planning_grid(hard_radius_m=0.34)

        fp = RobotFootprint()
        ok_turn, _ = fp.can_turn_180(plan, 0.0, 0.0, 0.0, allow_unknown=False)
        self.assertFalse(ok_turn)

        ctrl = ExploreMotionController(radius_m=8.0, scan_on_start=True)
        ctrl.start()
        pose = ExplorePose(x_m=0.0, y_m=0.0, yaw_rad=0.0, valid=True, ts_mono=1.0)
        out = ctrl.step(
            1.0, pose, obstacle_m=2.0, target=None, frontiers_remaining=0, home_path=[], plan_grid=plan, frames_integrated=1
        )
        self.assertEqual(out.nav_state, NAV_INIT_SCAN)
        self.assertGreater(abs(out.left_cms - out.right_cms), 5.0)

    def test_mini_dwa_forward_arc_avoidance_without_reverse(self):
        # Místnost se známou FREE podlahou vpřed, do živého SurfacePatch vstoupí částečná překážka vpravo-střed
        gmap = TraversabilityGridMap(radius_m=10.0, cell_size_m=0.10, pad_m=2.0)
        cls_room = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(45, 95):
            for iy in range(35, 86):
                cls_room[ix, iy] = CellClass.SMOOTH
        for _ in range(3):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_room)
        plan = gmap.build_planning_grid(hard_radius_m=0.34)

        # Živý SurfacePatch má pravou zeď (y <= -0,5) a překážku vyčnívající zprava přes osu robota (x in [0.8, 1.3], y <= +0.1)
        cls_live = cls_room.copy()
        for ix in range(45, 95):
            for iy in range(35, 60 - 5):
                cls_live[ix, iy] = CellClass.OBSTACLE
        for ix in range(60 + 8, 60 + 13):
            for iy in range(60 - 5, 60 + 1):
                cls_live[ix, iy] = CellClass.OBSTACLE

        ctrl = ExploreMotionController(radius_m=10.0, scan_on_start=False)
        ctrl.start()
        pose = ExplorePose(x_m=0.0, y_m=0.0, yaw_rad=0.0, valid=True, ts_mono=1.0)
        tgt = FrontierTarget(
            cluster_id=0, viewpoint_x=2.5, viewpoint_y=0.0, viewpoint_yaw_rad=0.0,
            frontier_x=3.0, frontier_y=0.0, gain_cells=8, path_dist_m=2.5,
            path_xy=[(0.0, 0.0), (1.2, 0.0), (2.5, 0.0)], is_boundary=False, score=1.0,
        )
        out = ctrl.step(
            1.0, pose, obstacle_m=0.25, target=tgt, frontiers_remaining=1, home_path=[],
            plan_grid=plan, frames_integrated=5, cls_patch=cls_live,
        )
        self.assertEqual(out.nav_state, NAV_EXPLORING)
        self.assertGreater(out.target_v_cms, 10.0)
        self.assertGreater(out.right_cms, out.left_cms)  # vyhne se doleva (+Y) kolem překážky

    def test_15s_wait_resumes_on_clear_and_escalates_to_blocked(self):
        # Robot v těsné kapse, ze všech stran úzké stěny, vpředu náhlá překážka v živém patchi
        gmap = TraversabilityGridMap(radius_m=10.0, cell_size_m=0.10, pad_m=2.0)
        gmap.mark_robot_footprint_free(0.0, 0.0, yaw_rad=0.0)
        cls_box = np.zeros((K_GRID_N, K_GRID_N), dtype=np.uint8)
        for ix in range(52, 90):
            for iy in range(48, 72):
                yb = -6.0 + (iy + 0.5) * 0.10
                xb = -6.0 + (ix + 0.5) * 0.10
                if abs(yb) >= 0.45:
                    cls_box[ix, iy] = CellClass.OBSTACLE
                elif xb >= -0.25:
                    cls_box[ix, iy] = CellClass.SMOOTH
        for _ in range(3):
            gmap.integrate_surface_patch(0.0, 0.0, 0.0, cls_box)
        plan = gmap.build_planning_grid(hard_radius_m=0.34)

        cls_blocked = cls_box.copy()
        cls_blocked[60 + 6 : 60 + 10, 55:65] = CellClass.OBSTACLE  # překážka přímo vpřed x in [0.6, 1.0]

        tgt = FrontierTarget(
            cluster_id=0, viewpoint_x=2.0, viewpoint_y=0.0, viewpoint_yaw_rad=0.0,
            frontier_x=2.5, frontier_y=0.0, gain_cells=5, path_dist_m=2.0,
            path_xy=[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)], is_boundary=False, score=1.0,
        )
        pose = ExplorePose(x_m=0.0, y_m=0.0, yaw_rad=0.0, valid=True, ts_mono=1.0)

        # A) Překážka zmizí po 8 s -> čeká v NAV_AVOIDING (v=0) a hned po uvolnění v t=8.1 s pokračuje
        ctrl1 = ExploreMotionController(radius_m=10.0, scan_on_start=False)
        ctrl1.start()
        out0 = ctrl1.step(
            10.0, pose, obstacle_m=0.10, target=tgt, frontiers_remaining=1, home_path=[],
            plan_grid=plan, frames_integrated=5, cls_patch=cls_blocked,
        )
        self.assertEqual(out0.nav_state, NAV_AVOIDING)
        self.assertAlmostEqual(out0.target_v_cms, 0.0, places=3)
        out8 = ctrl1.step(
            18.0, pose, obstacle_m=0.10, target=tgt, frontiers_remaining=1, home_path=[],
            plan_grid=plan, frames_integrated=5, cls_patch=cls_blocked,
        )
        self.assertEqual(out8.nav_state, NAV_AVOIDING)
        self.assertAlmostEqual(out8.target_v_cms, 0.0, places=3)
        out_clr = ctrl1.step(
            18.1, pose, obstacle_m=2.0, target=tgt, frontiers_remaining=1, home_path=[],
            plan_grid=plan, frames_integrated=5, cls_patch=cls_box,
        )
        self.assertEqual(out_clr.nav_state, NAV_EXPLORING)
        self.assertGreater(out_clr.target_v_cms, 10.0)

        # B) Překážka nezmizí po 15 s -> FORCE_REPLAN -> NAV_BLOCKED -> po uvolnění v t=30 s se sám rozjede
        ctrl2 = ExploreMotionController(radius_m=10.0, scan_on_start=False)
        ctrl2.start()
        ctrl2.step(
            10.0, pose, obstacle_m=0.10, target=tgt, frontiers_remaining=1, home_path=[],
            plan_grid=plan, frames_integrated=5, cls_patch=cls_blocked,
        )
        out15 = ctrl2.step(
            25.1, pose, obstacle_m=0.10, target=tgt, frontiers_remaining=1, home_path=[],
            plan_grid=plan, frames_integrated=5, cls_patch=cls_blocked,
        )
        self.assertEqual(out15.event, "FORCE_REPLAN")
        out_blk = ctrl2.step(
            27.2, pose, obstacle_m=0.10, target=tgt, frontiers_remaining=1, home_path=[],
            plan_grid=plan, frames_integrated=5, cls_patch=cls_blocked,
        )
        self.assertEqual(out_blk.nav_state, NAV_BLOCKED)
        self.assertAlmostEqual(out_blk.target_v_cms, 0.0, places=3)

        out_resumed = ctrl2.step(
            30.0, pose, obstacle_m=2.0, target=tgt, frontiers_remaining=1, home_path=[],
            plan_grid=plan, frames_integrated=5, cls_patch=cls_box,
        )
        self.assertEqual(out_resumed.nav_state, NAV_EXPLORING)
        self.assertGreater(out_resumed.target_v_cms, 10.0)


if __name__ == "__main__":
    unittest.main()
