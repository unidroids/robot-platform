# pilot_explore/service.py
"""
Služba `PILOT-EXPLORE` (TCP port 9106):
- Odebírá ZMQ:
  * `ipc:///tmp/robot-fusion` (LOCAL_ODOM)
  * `ipc:///tmp/robot-lidar-proc` (LIDAR_ODO, SURFACE, LIDAR_DESKEW_PTR)
  * `ipc:///tmp/robot-lidar` (DISTANCE)
  * `ipc:///tmp/robot-oow` (STATUS, CMD)
- Čte neinflovanou `120×120` mapu povrchu z POSIX SHM `/dev/shm/robot_lidar_deskewed`.
- Ve 2Hz smyčce integruje globální mapu a vybírá další frontier (Wavefront Dijkstra).
- V 10Hz smyčce řídí podvozek `9003 DRIVE`, hlídá bezpečnost a publikuje ZMQ `STATE`.
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import zmq

try:
    from .data_logger import ExploreDataLogger
    from .drive_client import DriveClient
    from .frontier_planner import FrontierExplorer, FrontierTarget
    from .grid_map import PlanningGrid, TraversabilityGridMap
    from .motion_controller import ExploreMotionController, NAV_FINISHED, NAV_IDLE, NAV_RETURNING_HOME
    from .pose_tracker import ExplorePose, ExplorePoseTracker
    from .scan_matcher import ScanToMapMatcher
    from .shm_reader import DeskewedFrame, DeskewedShmReader
except (ImportError, ValueError):
    from data_logger import ExploreDataLogger
    from drive_client import DriveClient
    from frontier_planner import FrontierExplorer, FrontierTarget
    from grid_map import PlanningGrid, TraversabilityGridMap
    from motion_controller import ExploreMotionController, NAV_FINISHED, NAV_IDLE, NAV_RETURNING_HOME
    from pose_tracker import ExplorePose, ExplorePoseTracker
    from scan_matcher import ScanToMapMatcher
    from shm_reader import DeskewedFrame, DeskewedShmReader


class ExplorePilotService:
    def __init__(self, drive_host: str = "127.0.0.1", drive_port: int = 9003) -> None:
        self.state = "IDLE"   # IDLE, RUNNING, PAUSED, STOPPED, FINISHED
        self.source = ""
        self.status_info = ""

        self.radius_m = 50.0
        self.max_speed_cms = 85.0
        self.max_pwm = 160
        self.require_oow = True

        self.drive = DriveClient(host=drive_host, port=drive_port)
        self.logger: Optional[ExploreDataLogger] = None
        self.shm_reader = DeskewedShmReader()
        self.pose_tracker = ExplorePoseTracker()

        self.grid_map: Optional[TraversabilityGridMap] = None
        self.planner: Optional[FrontierExplorer] = None
        self.controller: Optional[ExploreMotionController] = None
        self.scan_matcher: Optional[ScanToMapMatcher] = None

        self.running = False
        self._zmq_thread: Optional[threading.Thread] = None
        self._plan_thread: Optional[threading.Thread] = None
        self._ctrl_thread: Optional[threading.Thread] = None

        # Sdílený stav pod zámkem
        self._lock = threading.Lock()
        self._latest_frame: Optional[DeskewedFrame] = None
        self._last_integrated_seq = 0
        self._pending_frames: List[Tuple[DeskewedFrame, Tuple[float, float, float]]] = []
        self._last_queued_seq = 0
        self._plan_grid: Optional[PlanningGrid] = None
        self._current_target: Optional[FrontierTarget] = None
        self._frontiers_count = 0
        self._home_path: List[Tuple[float, float]] = []
        self._map_stats: Dict[str, Any] = {}
        self._trajectory_xy: List[Tuple[float, float]] = []
        self._force_replan_event = threading.Event()
        self._outputs_saved = False

        # Vstupní telemetrie a watchdog časovače
        self._lidar_distance_m = -1.0
        self._last_lidar_dist_ts = -1.0
        self._lidar_wait_since_ts: Optional[float] = None
        self._surface_corridor_m = -1.0
        self._last_surface_ts = -1.0
        self._oow_tcp_ok = False
        self._oow_zmq_ok = True
        self._current_speed_cms = 0.0
        self._nav_state = NAV_IDLE
        self._nav_info = ""

        # ZMQ PUB (`ipc:///tmp/robot-pilot-explore`, topic `STATE`)
        self._pub_lock = threading.Lock()
        self._zmq_pub_ctx = None
        self._zmq_pub = None
        self._zmq_pub_failed = False
        self._last_pub_sig = None
        self._last_pub_ts = 0.0

    def _ensure_state_publisher(self) -> None:
        if self._zmq_pub is not None or self._zmq_pub_failed:
            return
        pub = None
        try:
            self._zmq_pub_ctx = zmq.Context.instance()
            pub = self._zmq_pub_ctx.socket(zmq.PUB)
            pub.setsockopt(zmq.LINGER, 0)
            pub.bind("ipc:///tmp/robot-pilot-explore")
            try:
                os.chmod("/tmp/robot-pilot-explore", 0o777)
            except Exception:
                pass
            self._zmq_pub = pub
        except Exception as e:
            if pub is not None:
                try:
                    pub.close(linger=0)
                except Exception:
                    pass
            self._zmq_pub = None
            self._zmq_pub_failed = True
            print(f"[PilotExplore] ZMQ PUB bind warning: {e}")

    def _publish_state(self, force: bool = False) -> None:
        with self._pub_lock:
            self._ensure_state_publisher()
            if self._zmq_pub is None:
                return
            now = time.monotonic()
            sig = (self.state, self._nav_state, self._nav_info, self.source)
            if not force and sig == self._last_pub_sig and (now - self._last_pub_ts) < 1.0:
                return
            try:
                payload = self.get_status()
                self._zmq_pub.send_multipart([b"STATE", payload.encode("utf-8")])
                self._last_pub_sig = sig
                self._last_pub_ts = now
            except Exception:
                pass

    def _close_state_publisher(self) -> None:
        with self._pub_lock:
            if self._zmq_pub is not None:
                try:
                    self._zmq_pub.close(linger=0)
                except Exception:
                    pass
                self._zmq_pub = None

    def set_oow_tcp_ok(self, ok: bool) -> None:
        self._oow_tcp_ok = ok
        if not self.require_oow or not self.running:
            return
        if not ok and self.state == "RUNNING":
            self.pause_service(source="OOW_LOST", info="Ztraceno OOW spojení")
        elif ok and self.state == "PAUSED" and self.source == "OOW_LOST" and self._oow_zmq_ok:
            self.resume_service(source="OOW_TCP", info="OOW spojení obnoveno")

    def start_service(self, config: Optional[Dict[str, Any]] = None) -> Tuple[bool, str]:
        if self.state == "RUNNING":
            return False, "ERR: ALREADY RUNNING"

        cfg = config or {}
        try:
            radius_m = float(cfg.get("radius_m", 50.0))
        except (TypeError, ValueError):
            return False, "ERR: Neplatny radius_m"
        if not (5.0 <= radius_m <= 200.0):
            return False, f"ERR: radius_m mimo rozsah [5, 200]: {radius_m}"

        self.radius_m = radius_m
        self.max_speed_cms = min(float(cfg.get("max_speed_cms", 85.0)), 160.0)
        self.max_pwm = int(cfg.get("max_pwm", 160))
        self.require_oow = bool(cfg.get("require_oow", True))
        cell_size_m = float(cfg.get("cell_size_m", 0.10))
        viewpoint_clearance_m = float(cfg.get("viewpoint_clearance_m", 0.44))
        scan_on_start = bool(cfg.get("scan_on_start", True))
        enable_scan_matching = bool(cfg.get("enable_scan_matching", True))
        keep_right = bool(cfg.get("keep_right", True))
        static_confirm_span_s = float(cfg.get("static_confirm_span_s", 20.0))

        self.pose_tracker.reset()
        self.grid_map = TraversabilityGridMap(
            radius_m=self.radius_m,
            cell_size_m=cell_size_m,
            pad_m=12.0,
            static_confirm_span_s=static_confirm_span_s,
        )
        self.grid_map.mark_robot_footprint_free(0.0, 0.0)
        self.planner = FrontierExplorer(
            radius_m=self.radius_m,
            viewpoint_clearance_m=viewpoint_clearance_m,
            keep_right=keep_right,
        )
        self.controller = ExploreMotionController(
            radius_m=self.radius_m,
            max_speed_cms=self.max_speed_cms,
            max_pwm=self.max_pwm,
            scan_on_start=scan_on_start,
        )
        self.controller.start()
        self.scan_matcher = ScanToMapMatcher() if enable_scan_matching else None

        with self._lock:
            self._latest_frame = None
            self._last_integrated_seq = 0
            self._pending_frames = []
            self._last_queued_seq = 0
            self._plan_grid = self.grid_map.build_planning_grid()
            self._current_target = None
            self._frontiers_count = 0
            self._home_path = []
            self._map_stats = self.grid_map.compute_stats()
            self._trajectory_xy = [(0.0, 0.0)]
            self._outputs_saved = False

        self._nav_state = self.controller.nav_state
        self._nav_info = self.controller.nav_info
        self._current_speed_cms = 0.0
        self._lidar_wait_since_ts = None
        self._oow_tcp_ok = False
        self._oow_zmq_ok = True
        self._force_replan_event.set()

        if self.logger:
            self.logger.close()
        self.logger = ExploreDataLogger()
        self.logger.write_header(
            "time,x_m,y_m,yaw_deg,v_cms,wz_degs,source,explored_m2,frontiers,nav_state,target_left,target_right,obs_m"
        )

        # Wakeup hoverboard FW (stejný workaround jako pilot_maraton)
        try:
            self.drive.connect(timeout=0.15)
            if self.drive.sock is not None:
                self.drive.send_start()
                self.drive.send_drive(1, 1, 1)
                time.sleep(0.05)
                self.drive.send_drive(1, 0, 0)
        except Exception as e:
            print(f"[PilotExplore] Drive init warning: {e}")

        self.state = "RUNNING"
        self.source = "USER"
        self.status_info = f"Průzkum spuštěn (R={self.radius_m:.1f} m)"
        self._publish_state(force=True)

        if not self.running:
            self.running = True
            self._zmq_thread = threading.Thread(target=self._zmq_loop, daemon=True)
            self._zmq_thread.start()
            self._plan_thread = threading.Thread(target=self._planning_loop, daemon=True)
            self._plan_thread.start()
            self._ctrl_thread = threading.Thread(target=self._control_loop, daemon=True)
            self._ctrl_thread.start()

        print(f"[PilotExplore] START R={self.radius_m} m, max_speed={self.max_speed_cms} cm/s")
        return True, "OK"

    def pause_service(self, source: str = "USER", info: str = "") -> str:
        if self.state == "RUNNING":
            self.state = "PAUSED"
            self.source = source
            self.status_info = info or "Pozastaveno"
            if self.controller:
                self.controller.reset_velocity_ramp()
            self._publish_state(force=True)
        return "OK"

    def resume_service(self, source: str = "USER", info: str = "") -> str:
        if self.state == "PAUSED":
            self.state = "RUNNING"
            self.source = source
            self.status_info = info or "Obnoveno"
            self._publish_state(force=True)
        return "OK"

    def return_home(self) -> str:
        if self.state in ("RUNNING", "PAUSED") and self.controller:
            if self.state == "PAUSED":
                self.state = "RUNNING"
                self.source = "USER"
            self.controller.request_return_home()
            self._nav_state = self.controller.nav_state
            self._nav_info = self.controller.nav_info
            self._force_replan_event.set()
            self._publish_state(force=True)
            return "OK"
        return "ERR: NOT RUNNING"

    def stop_service(self, source: str = "USER", info: str = "Zastaveno příkazem STOP") -> str:
        self.state = "STOPPED"
        self.source = source
        self.status_info = info
        self._nav_state = NAV_IDLE
        self._send_stop_motors()
        self._export_outputs_once()
        if self.logger:
            self.logger.close()
            self.logger = None
        self._publish_state(force=True)
        return "OK"

    def shutdown(self) -> None:
        self.running = False
        if self.state == "RUNNING":
            self.stop_service()
        self._send_stop_motors()
        if self.logger:
            self.logger.close()
        self.shm_reader.close()
        self._close_state_publisher()
        for th in (self._ctrl_thread, self._plan_thread, self._zmq_thread):
            if th and th.is_alive():
                th.join(timeout=1.0)
        self.drive.disconnect()

    def _send_stop_motors(self) -> None:
        try:
            if self.drive.sock:
                self.drive.send_drive(self.max_pwm, 0, 0)
        except Exception:
            pass

    def _export_outputs_once(self) -> None:
        with self._lock:
            if self._outputs_saved or self.grid_map is None or self.logger is None:
                return
            self._outputs_saved = True
            traj = list(self._trajectory_xy)
            gmap = self.grid_map
            run_dir = self.logger.run_dir

        try:
            corr = self.pose_tracker.get_correction_stats()
            mx, my, _ = self.pose_tracker.get_map_pose()
            gmap.save_outputs(
                run_dir,
                traj,
                summary_extra={
                    "final_state": self.state,
                    "final_nav_state": self._nav_state,
                    "traveled_m": round(self.pose_tracker.traveled_m, 2),
                    "pose_x_m": round(mx, 3),
                    "pose_y_m": round(my, 3),
                    "map_corr_count": corr["map_corr_count"],
                    "loop_closure_count": corr["loop_closure_count"],
                    "map_corr_x_m": corr["corr_x_m"],
                    "map_corr_y_m": corr["corr_y_m"],
                    "map_corr_yaw_deg": corr["corr_yaw_deg"],
                },
            )
            print(f"[PilotExplore] Výstupy mapy uloženy do: {run_dir}")
        except Exception as e:
            print(f"[PilotExplore] Chyba při ukládání mapy: {e}")

    def get_status(self) -> str:
        with self._lock:
            stats = dict(self._map_stats) if self._map_stats else {}
            f_cnt = self._frontiers_count
        p = self.pose_tracker.pose
        mx, my, myaw = self.pose_tracker.get_map_pose()
        corr = self.pose_tracker.get_correction_stats()
        obs_m = self._effective_obstacle_m(time.monotonic())
        data = {
            "state": self.state,
            "nav_state": self._nav_state,
            "nav_info": self._nav_info,
            "source": self.source,
            "info": self.status_info,
            "x_m": round(mx, 3),
            "y_m": round(my, 3),
            "yaw_deg": round(math.degrees(myaw), 2),
            "distance_from_start_m": round(math.hypot(mx, my), 2),
            "traveled_m": round(self.pose_tracker.traveled_m, 2),
            "radius_limit_m": self.radius_m,
            "explored_area_m2": stats.get("explored_area_m2", 0.0),
            "explored_ratio": stats.get("explored_ratio", 0.0),
            "frontiers_count": f_cnt,
            "loc_source": p.source,
            "loc_rmse_m": round(p.rmse_m, 4),
            "map_corr_count": corr["map_corr_count"],
            "loop_closure_count": corr["loop_closure_count"],
            "map_corr_x_m": corr["corr_x_m"],
            "map_corr_y_m": corr["corr_y_m"],
            "map_corr_yaw_deg": corr["corr_yaw_deg"],
            "speed_cms": round(self._current_speed_cms, 1),
            "obstacle_distance_cm": round(obs_m * 100.0, 1) if obs_m > 0 else -1.0,
            "map_dir": str(self.logger.run_dir) if self.logger else "",
        }
        return json.dumps(data, ensure_ascii=False)

    @staticmethod
    def _distance_cm_to_m(d_cm: float) -> float:
        return d_cm / 100.0

    def _effective_obstacle_m(self, now: float) -> float:
        # Primárně přesný čelní pruh z SURFACE (|y| <= 0.35 m od x > 0.55 m)
        if self._last_surface_ts > 0.0 and (now - self._last_surface_ts) <= 1.0 and self._surface_corridor_m >= 0.0:
            return self._surface_corridor_m
        # Záložní DISTANCE (y ∈ [-60, +60] cm) jen při výpadku SURFACE; čelo obdélníku je +0.18 m před L2
        if self._last_lidar_dist_ts > 0.0 and (now - self._last_lidar_dist_ts) <= 1.0 and self._lidar_distance_m >= 0.0:
            return max(0.0, self._lidar_distance_m - 0.18)
        return -1.0

    def _zmq_loop(self) -> None:
        ctx = zmq.Context.instance()
        sub = ctx.socket(zmq.SUB)
        connected = False
        try:
            sub.connect("ipc:///tmp/robot-fusion")
            sub.connect("ipc:///tmp/robot-lidar-proc")
            sub.connect("ipc:///tmp/robot-lidar")
            sub.connect("ipc:///tmp/robot-oow")
            sub.setsockopt_string(zmq.SUBSCRIBE, "")
            connected = True
        except Exception as e:
            print(f"[PilotExplore] ZMQ connect warning: {e}")

        while self.running and connected:
            try:
                parts = sub.recv_multipart(flags=zmq.NOBLOCK)
                now = time.monotonic()
                if len(parts) != 2:
                    continue
                topic = parts[0].decode("utf-8", errors="ignore")
                payload_str = parts[1].decode("utf-8", errors="ignore")

                if topic == "LOCAL_ODOM":
                    self.pose_tracker.update_local_odom(json.loads(payload_str), now=now)
                elif topic == "LIDAR_ODO":
                    self.pose_tracker.update_lidar_odo(json.loads(payload_str), now=now)
                elif topic == "SURFACE":
                    msg = json.loads(payload_str)
                    val = float(msg.get("min_corridor_clear_m", -1.0))
                    if val >= 0.0:
                        self._surface_corridor_m = val
                        self._last_surface_ts = now
                    if not self.shm_reader.is_open:
                        self.shm_reader.open_posix()
                    frame = self.shm_reader.read_latest()
                    if frame is not None:
                        self._queue_surface_frame(frame)
                elif topic == "LIDAR_DESKEW_PTR":
                    msg = json.loads(payload_str)
                    seq = int(msg.get("seq", 0))
                    if not self.shm_reader.is_open:
                        self.shm_reader.open_posix()
                    frame = self.shm_reader.read_slot(seq) if seq > 0 else self.shm_reader.read_latest()
                    if frame is not None:
                        self._queue_surface_frame(frame)
                elif topic == "DISTANCE":
                    msg = json.loads(payload_str)
                    d_cm = float(msg.get("distance", -1.0))
                    if d_cm >= 0.0:
                        self._lidar_distance_m = self._distance_cm_to_m(d_cm)
                        self._last_lidar_dist_ts = now
                elif topic in ("STATUS", "CMD"):
                    self._handle_oow_zmq(payload_str, topic=topic)
            except zmq.Again:
                time.sleep(0.01)
            except Exception as e:
                print(f"[PilotExplore] ZMQ error: {e}")
                time.sleep(0.05)

        try:
            sub.close(linger=0)
        except Exception:
            pass

    def _queue_surface_frame(self, frame: DeskewedFrame) -> None:
        p_valid = self.pose_tracker.pose.valid
        odom_pose = self.pose_tracker.get_raw_odom_pose()
        with self._lock:
            self._latest_frame = frame
            if p_valid and frame.seq != self._last_queued_seq:
                self._pending_frames.append((frame, odom_pose))
                if len(self._pending_frames) > 8:
                    self._pending_frames = self._pending_frames[-8:]
                self._last_queued_seq = frame.seq

    def _handle_oow_zmq(self, payload: str, topic: str = "CMD") -> None:
        up = payload.strip().upper()
        if up == "STOP":
            if self.state in ("RUNNING", "PAUSED"):
                self.stop_service(source="OOW_ZMQ", info="Zastaveno příkazem OOW STOP")
            return
        if up == "PAUSE":
            if self.state == "RUNNING":
                self.pause_service(source="OOW_PAUSE", info="Pozastaveno příkazem OOW PAUSE")
            return
        if up == "RESUME":
            self._oow_zmq_ok = True
            if self.state == "PAUSED" and (not self.require_oow or self._oow_tcp_ok):
                self.resume_service(source="OOW_ZMQ", info="Obnoveno příkazem OOW RESUME")
            return

        if not self.require_oow:
            return
        if up == "OFF":
            self._oow_zmq_ok = False
            if self.state == "RUNNING":
                self.pause_service(source="OOW_LOST", info="OOW dohled odpojen (timeout BLE)")
        elif up == "ON":
            self._oow_zmq_ok = True
            if self.state == "PAUSED" and self.source == "OOW_LOST" and self._oow_tcp_ok:
                self.resume_service(source="OOW_ZMQ", info="OOW dohled obnoven")

    def _process_surface_frame(
        self, frame: DeskewedFrame, odom_pose: Tuple[float, float, float], now: float
    ) -> None:
        if self.grid_map is None:
            return
        ox, oy, oyaw = odom_pose
        mx, my, myaw = self.pose_tracker.odom_to_map(ox, oy, oyaw)
        protect_old = False
        if self.scan_matcher is not None:
            mres = self.scan_matcher.match(
                self.grid_map,
                mx,
                my,
                myaw,
                frame.cls_grid,
                traveled_m=self.pose_tracker.traveled_m,
                now=now,
                wz_rad_s=self.pose_tracker.pose.wz_rad_s,
            )
            protect_old = mres.protect_old_walls
            if mres.accepted:
                self.pose_tracker.set_map_pose_for_odom(
                    ox,
                    oy,
                    oyaw,
                    mres.corrected_x,
                    mres.corrected_y,
                    mres.corrected_yaw,
                    is_loop_closure=(mres.mode == "loop_closure"),
                )
                mx, my, myaw = mres.corrected_x, mres.corrected_y, mres.corrected_yaw
                if mres.mode == "loop_closure":
                    print(
                        f"[PilotExplore] LOOP-CLOSURE: dx={mres.dx:+.2f}m, dy={mres.dy:+.2f}m, "
                        f"dyaw={math.degrees(mres.dyaw_rad):+.1f}deg "
                        f"(score {mres.score_before:.2f}->{mres.score_after:.2f}, inliers {mres.inlier_after * 100:.0f}%)"
                    )
                    self._force_replan_event.set()
            if mres.skip_integration:
                return

        self.grid_map.integrate_surface_patch(
            mx,
            my,
            myaw,
            frame.cls_grid,
            roughness_mm=frame.roughness_mm,
            protect_old_walls=protect_old,
            now_s=now,
        )

    def _planning_loop(self) -> None:
        while self.running:
            self._force_replan_event.wait(timeout=0.25)
            self._force_replan_event.clear()

            if self.state not in ("RUNNING", "PAUSED") or self.grid_map is None or self.planner is None:
                continue

            now = time.monotonic()
            pose = self.pose_tracker.pose
            if not pose.valid:
                continue

            with self._lock:
                pending = list(self._pending_frames)
                self._pending_frames.clear()
                frame = self._latest_frame
                prev_seq = self._last_integrated_seq
                cur_tgt = self._current_target

            integrated_any = False
            for q_frame, odom_pose in pending:
                if q_frame.seq > prev_seq:
                    self._process_surface_frame(q_frame, odom_pose, now)
                    prev_seq = q_frame.seq
                    integrated_any = True

            if not integrated_any and frame is not None and frame.seq != prev_seq:
                self._process_surface_frame(frame, self.pose_tracker.get_raw_odom_pose(), now)
                prev_seq = frame.seq

            if prev_seq != self._last_integrated_seq:
                with self._lock:
                    self._last_integrated_seq = prev_seq

            px, py, pyaw = self.pose_tracker.get_map_pose()
            plan_grid = self.grid_map.build_planning_grid()
            stats = self.grid_map.compute_stats()

            if self._nav_state == NAV_RETURNING_HOME:
                home_path = self.planner.plan_path_to(plan_grid, px, py, 0.0, 0.0)
                next_tgt = None
                f_cnt = 0
            else:
                next_tgt, f_cnt = self.planner.select_next_target(
                    plan_grid, px, py, pyaw, current_target=cur_tgt, now=now
                )
                home_path = []

            with self._lock:
                self._plan_grid = plan_grid
                self._map_stats = stats
                self._current_target = next_tgt
                self._frontiers_count = f_cnt
                self._home_path = home_path
                if (
                    len(self._trajectory_xy) == 0
                    or math.hypot(px - self._trajectory_xy[-1][0], py - self._trajectory_xy[-1][1]) >= 0.25
                ):
                    self._trajectory_xy.append((px, py))

    def _control_loop(self) -> None:
        while self.running:
            t_start = time.monotonic()
            if self.state == "RUNNING" and self.controller is not None:
                now = t_start
                pose = self.pose_tracker.pose
                obs_m = self._effective_obstacle_m(now)

                pose_ok = self.pose_tracker.is_fresh(now, max_age_s=0.8)
                lidar_ok = obs_m >= 0.0
                if lidar_ok:
                    self._lidar_wait_since_ts = None
                oow_ok = (not self.require_oow) or (self._oow_tcp_ok and self._oow_zmq_ok)

                if not pose_ok or not lidar_ok or not oow_ok:
                    left_cmd, right_cmd = 0.0, 0.0
                    self.controller.reset_velocity_ramp()
                    if not pose_ok:
                        self._nav_info = "Čekám na LOCAL_ODOM / LIDAR_ODO"
                    elif not lidar_ok:
                        if self._lidar_wait_since_ts is None:
                            self._lidar_wait_since_ts = now
                        wait_s = int(now - self._lidar_wait_since_ts)
                        self._nav_info = f"Rozbíhám LiDAR ({wait_s} s, čekám na 1. sken)"
                    else:
                        self._nav_info = "Čekám na OOW povolení"
                else:
                    with self._lock:
                        tgt = self._current_target
                        f_cnt = self._frontiers_count
                        h_path = list(self._home_path)
                        pgrid = self._plan_grid
                        latest_frame = self._latest_frame
                        frames_n = self.grid_map.frames_integrated if self.grid_map else 0

                    cls_patch = (
                        latest_frame.cls_grid
                        if (latest_frame is not None and (now - self._last_surface_ts) <= 1.0)
                        else None
                    )
                    out = self.controller.step(
                        now=now,
                        pose=pose,
                        obstacle_m=obs_m,
                        target=tgt,
                        frontiers_remaining=f_cnt,
                        home_path=h_path,
                        plan_grid=pgrid,
                        frames_integrated=frames_n,
                        cls_patch=cls_patch,
                    )
                    left_cmd = out.left_cms
                    right_cmd = out.right_cms
                    self._nav_state = out.nav_state
                    self._nav_info = out.nav_info
                    self._current_speed_cms = 0.5 * (left_cmd + right_cmd)

                    if out.event == "BLACKLIST_TARGET" and tgt is not None and self.planner is not None:
                        self.planner.blacklist_region(tgt.frontier_x, tgt.frontier_y, radius_m=1.2, now=now)
                        if tgt.is_recheck:
                            self.planner.mark_rechecked(tgt.frontier_x, tgt.frontier_y, radius_m=1.6, now=now)
                        with self._lock:
                            self._current_target = None
                        self._force_replan_event.set()
                    elif out.event == "FORCE_REPLAN":
                        self._force_replan_event.set()
                    elif out.event == "FINISHED" or out.nav_state == NAV_FINISHED:
                        self.state = "FINISHED"
                        self.source = "PILOT"
                        self.status_info = out.nav_info
                        self._send_stop_motors()
                        self._export_outputs_once()
                        self._publish_state(force=True)
                        continue

                try:
                    self.drive.send_drive(self.max_pwm, left_cmd, right_cmd)
                except Exception:
                    pass

                if self.logger:
                    with self._lock:
                        em2 = self._map_stats.get("explored_area_m2", 0.0)
                        fcnt = self._frontiers_count
                    self.logger.log_row(
                        f"{pose.x_m:.3f},{pose.y_m:.3f},{math.degrees(pose.yaw_rad):.2f},"
                        f"{self._current_speed_cms:.1f},{math.degrees(pose.wz_rad_s):.2f},"
                        f"{pose.source},{em2:.2f},{fcnt},{self._nav_state},"
                        f"{left_cmd:.1f},{right_cmd:.1f},{obs_m:.3f}"
                    )

                self._publish_state(force=False)
            elif self.state in ("PAUSED", "STOPPED"):
                self._current_speed_cms = 0.0
                self._send_stop_motors()
                self._publish_state(force=False)

            dt = time.monotonic() - t_start
            if dt < 0.1:
                time.sleep(0.1 - dt)
