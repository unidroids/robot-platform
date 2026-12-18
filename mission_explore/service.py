# mission_explore/service.py
"""
Orchestrátor bez-GNSS průzkumné mise `MISSION-EXPLORE` (TCP port 9034).

Workflow:
- Krok 0: PING kontrola 10 služeb (`TERMINAL`, `DRIVE`, `GNSS-IMU`, `LOGGER`, `FUSION`, `CAMERA-STEREO`, `LIDAR`, `LIDAR-PROC`, `OOW-BRIDGE`, `PILOT-EXPLORE`).
- Krok 1: Start základních senzorických/lokačních služeb (`LOGGER`, `DRIVE`, `GNSS-IMU`, `FUSION`).
- Krok 2: HMI dialog volby poloměru průzkumu (`10 m`, `20 m`, `35 m`, `50 m`).
- Krok 3: Start LiDARu (`LIDAR START`, `LIDAR-PROC START`, `RESET_ODOM`), neblokující `CAMERA-STEREO`, `DRIVE ON`, `PILOT-EXPLORE START`.
- Krok 4: Monitoring přes `PILOT-EXPLORE STATUS` + ZMQ `STATE` (`Pause`, `Návrat domů`, `Stop`).
- Krok 5: Ukončení / návrat na start, uložení mapy, potvrzení obsluhou.
"""
from __future__ import annotations

import asyncio
import json
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

try:
    import zmq
except ImportError:
    zmq = None

try:
    from .data_logger import MissionDataLogger
    from .microservices import MICROSERVICES_CONFIG, check_all_services, send_tcp_command
    from .terminal_client import TerminalClient
except (ImportError, ValueError):
    from data_logger import MissionDataLogger
    from microservices import MICROSERVICES_CONFIG, check_all_services, send_tcp_command
    from terminal_client import TerminalClient


RADIUS_BUTTON_MAP = {
    "radius_10": 10.0,
    "radius_20": 20.0,
    "radius_35": 35.0,
    "radius_50": 50.0,
}


class MissionExploreService:
    def __init__(self, host: str = "127.0.0.1") -> None:
        self.host = host
        self.running = False
        self.current_step = 0
        self.state_name = "IDLE"

        self.logger = MissionDataLogger()
        self.terminal = TerminalClient(host=self.host, port=9022)

        self._stop_requested = False
        self._loop_task: Optional[asyncio.Task] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._state_lock = threading.Lock()

        self._last_button: Optional[str] = None
        self._button_event = asyncio.Event()

        self._pilot_state_event = asyncio.Event()
        self._pushed_pilot_status: Optional[Dict[str, Any]] = None
        self._pushed_pilot_ts: float = 0.0

        self.selected_radius_m: Optional[float] = None
        self.pilot_status: Dict[str, Any] = {}

        self._zmq_shutdown = threading.Event()
        self._zmq_thread: Optional[threading.Thread] = None

    def _set_state(self, step: int, state_name: str, desc: str = "") -> None:
        self.current_step = step
        self.state_name = state_name
        detail = f" - {desc}" if desc else ""
        print(f"[MissionExplore] [Krok {step}] {state_name}{detail}")
        self.logger.log(state_name, {"step": step, "description": desc} if desc else {"step": step})

    def _send_cmd(self, service_name: str, cmd: str, timeout: Optional[float] = None) -> Tuple[bool, str]:
        cfg = MICROSERVICES_CONFIG.get(service_name)
        if not cfg:
            return False, f"Unknown service {service_name}"
        port = cfg["port"]
        to = timeout if timeout is not None else 2.0
        ok, resp = send_tcp_command(self.host, port, cmd, timeout=to)
        print(f"[MissionExplore] -> {service_name} ({port}): '{cmd[:60]}' => ok={ok}, resp='{resp[:80]}'")
        return ok, resp

    def get_status_dict(self) -> Dict[str, Any]:
        with self._state_lock:
            return {
                "service": "MISSION-EXPLORE",
                "running": self.running,
                "step": self.current_step,
                "state": self.state_name,
                "radius_m": self.selected_radius_m,
                "pilot_status": self.pilot_status,
            }

    def start_mission(self) -> Tuple[bool, str]:
        if self.running:
            return False, "ALREADY_RUNNING"
        self.running = True
        self._stop_requested = False
        self._last_button = None
        self._button_event = asyncio.Event()
        self._pilot_state_event = asyncio.Event()
        try:
            self._loop = asyncio.get_running_loop()
        except RuntimeError:
            self._loop = None

        self._start_zmq_subscriber()
        self._loop_task = asyncio.create_task(self._run_mission_workflow())
        return True, "OK"

    def stop_mission(self) -> Tuple[bool, str]:
        if hasattr(self, "terminal") and self.terminal:
            self.terminal.hide_message()
        if not self.running:
            return False, "WAS_NOT_RUNNING"
        self._stop_requested = True
        self.running = False
        if self._loop_task and not self._loop_task.done():
            self._loop_task.cancel()

        self._stop_zmq_subscriber()
        self._stop_all_services()
        self.logger.close()
        self.state_name = "STOPPED"
        self.current_step = 0
        self._last_button = None
        return True, "OK"

    def shutdown(self) -> None:
        if hasattr(self, "terminal") and self.terminal:
            self.terminal.hide_message()
        self.stop_mission()
        self._stop_zmq_subscriber()

    def _start_zmq_subscriber(self) -> None:
        if zmq is None:
            return
        if self._zmq_thread is not None and self._zmq_thread.is_alive():
            return
        self._zmq_shutdown.clear()

        def zmq_worker() -> None:
            ctx = zmq.Context.instance()
            sub_term = ctx.socket(zmq.SUB)
            sub_pilot = ctx.socket(zmq.SUB)
            poller = zmq.Poller()

            try:
                sub_term.connect("ipc:///tmp/robot-terminal")
                sub_term.setsockopt_string(zmq.SUBSCRIBE, "")
                poller.register(sub_term, zmq.POLLIN)
            except Exception as e:
                print(f"[MissionExplore] ZMQ connect robot-terminal warning: {e}")

            try:
                sub_pilot.connect("ipc:///tmp/robot-pilot-explore")
                sub_pilot.setsockopt_string(zmq.SUBSCRIBE, "STATE")
                poller.register(sub_pilot, zmq.POLLIN)
            except Exception as e:
                print(f"[MissionExplore] ZMQ connect robot-pilot-explore warning: {e}")

            try:
                while not self._zmq_shutdown.is_set():
                    events = dict(poller.poll(timeout=100))
                    if sub_term in events and events[sub_term] == zmq.POLLIN:
                        msg = sub_term.recv_multipart()
                        if len(msg) >= 2:
                            ftype = msg[0].decode("utf-8", errors="ignore")
                            fval = msg[1].decode("utf-8", errors="ignore")
                            if ftype == "button":
                                self.on_button_pressed(fval)
                    if sub_pilot in events and events[sub_pilot] == zmq.POLLIN:
                        msg = sub_pilot.recv_multipart()
                        if len(msg) >= 2:
                            ftype = msg[0].decode("utf-8", errors="ignore")
                            fval = msg[1].decode("utf-8", errors="ignore")
                            if ftype == "STATE":
                                self.on_pilot_state_update(fval)
            except Exception as e:
                if not self._zmq_shutdown.is_set():
                    print(f"[MissionExplore] ZMQ worker error: {e}")
            finally:
                for sock in (sub_term, sub_pilot):
                    try:
                        poller.unregister(sock)
                    except Exception:
                        pass
                    try:
                        sock.close(linger=0)
                    except Exception:
                        pass

        self._zmq_thread = threading.Thread(target=zmq_worker, daemon=True)
        self._zmq_thread.start()

    def _stop_zmq_subscriber(self) -> None:
        if self._zmq_thread is None:
            return
        self._zmq_shutdown.set()
        if self._zmq_thread.is_alive():
            self._zmq_thread.join(timeout=1.5)
        self._zmq_thread = None

    def on_button_pressed(self, btn_id: str) -> None:
        print(f"[MissionExplore] [ZMQ] Tlačítko '{btn_id}' (krok {self.current_step})")
        if self.running:
            self.logger.log("BUTTON_CLICKED", {"button": btn_id, "step": self.current_step})
        self._last_button = btn_id
        try:
            if self._loop and self._loop.is_running():
                self._loop.call_soon_threadsafe(self._button_event.set)
            else:
                self._button_event.set()
        except RuntimeError:
            self._button_event.set()

    def on_pilot_state_update(self, state_json: str) -> None:
        try:
            data = json.loads(state_json)
        except Exception:
            return
        prev_nav = (self._pushed_pilot_status or {}).get("nav_state")
        prev_st = (self._pushed_pilot_status or {}).get("state")
        self._pushed_pilot_status = data
        self._pushed_pilot_ts = time.time()
        if data.get("nav_state") != prev_nav or data.get("state") != prev_st:
            try:
                if self._loop and self._loop.is_running():
                    self._loop.call_soon_threadsafe(self._pilot_state_event.set)
                else:
                    self._pilot_state_event.set()
            except RuntimeError:
                self._pilot_state_event.set()

    async def _wait_for_button(self, allowed_buttons: List[str], timeout: Optional[float] = None) -> Optional[str]:
        start_t = time.time()
        while self.running and not self._stop_requested:
            if self._last_button in allowed_buttons:
                btn = self._last_button
                self._last_button = None
                return btn
            self._button_event.clear()
            if self._last_button in allowed_buttons:
                btn = self._last_button
                self._last_button = None
                return btn
            try:
                to = timeout - (time.time() - start_t) if timeout else 1.0
                if to <= 0:
                    break
                await asyncio.wait_for(self._button_event.wait(), timeout=min(to, 1.0))
            except asyncio.TimeoutError:
                pass
            if self._last_button in allowed_buttons:
                btn = self._last_button
                self._last_button = None
                return btn
            if timeout and (time.time() - start_t) >= timeout:
                break
        return None

    async def _wait_for_button_or_pilot_change(
        self, allowed_buttons: List[str], timeout: float = 2.0
    ) -> Optional[str]:
        start_t = time.time()
        while self.running and not self._stop_requested:
            if self._last_button in allowed_buttons:
                btn = self._last_button
                self._last_button = None
                return btn
            if self._pilot_state_event.is_set():
                self._pilot_state_event.clear()
                return None

            self._button_event.clear()
            rem = timeout - (time.time() - start_t)
            if rem <= 0:
                break

            btn_task = asyncio.create_task(self._button_event.wait())
            pilot_task = asyncio.create_task(self._pilot_state_event.wait())
            _, pending = await asyncio.wait(
                {btn_task, pilot_task},
                timeout=min(rem, 0.5),
                return_when=asyncio.FIRST_COMPLETED,
            )
            for t in pending:
                t.cancel()

            if self._last_button in allowed_buttons:
                btn = self._last_button
                self._last_button = None
                return btn
            if self._pilot_state_event.is_set():
                self._pilot_state_event.clear()
                return None
            if (time.time() - start_t) >= timeout:
                break
        return None

    async def _run_mission_workflow(self) -> None:
        print("[MissionExplore] Spouštím workflow Explore...")
        try:
            # Krok 0: PING kontrola všech 10 služeb
            while self.running and not self._stop_requested:
                self._set_state(0, "STEP_0_CHECK_SERVICES", f"Kontrola {len(MICROSERVICES_CONFIG)} mikroslužeb")
                all_ok, errors = check_all_services(host=self.host, timeout=1.5)
                if all_ok:
                    self.logger.log("STEP_0_SUCCESS")
                    break
                err_desc = ", ".join([f"{k}: {v}" for k, v in errors.items()])
                self.logger.log("STEP_0_FAILED", {"errors": errors})
                self.terminal.show_message(
                    header="Chyba komunikace",
                    text=f"Nedostupné služby pro Explore:\n{err_desc}",
                    buttons=[{"id": "retry_check", "text": "Zkusit znovu"}],
                )
                btn = await self._wait_for_button(["retry_check"])
                if btn != "retry_check":
                    return

            if not self.running or self._stop_requested:
                return

            # Krok 1: Start základních senzorických a lokačních služeb
            self._set_state(1, "STEP_1_START_SERVICES", "Start LOGGER, DRIVE, GNSS-IMU, FUSION")
            for s_name in ("LOGGER", "DRIVE", "GNSS-IMU", "FUSION"):
                self._send_cmd(s_name, "START", timeout=2.5)
            await asyncio.sleep(0.5)

            # Hlavní smyčka misí Explore
            while self.running and not self._stop_requested:
                await self._run_single_explore_cycle()
        except asyncio.CancelledError:
            print("[MissionExplore] Workflow přerušeno (CancelledError).")
        except Exception as e:
            print(f"[MissionExplore] Kritická chyba workflow: {e}")
        finally:
            print("[MissionExplore] Workflow mise Explore ukončeno.")

    async def _run_single_explore_cycle(self) -> None:
        self.selected_radius_m = None
        self.pilot_status = {}
        self.logger.start_mission()

        # Krok 2: Výběr poloměru průzkumu na terminálu
        self._set_state(2, "STEP_2_SELECT_RADIUS", "Výběr poloměru průzkumu")
        self.terminal.show_message(
            header="Explore - Průzkum bez GNSS",
            text="Vyberte okruh průzkumu okolí kolem startu:",
            buttons=[
                {"id": "radius_10", "text": "Test 10 m"},
                {"id": "radius_20", "text": "Okruh 20 m"},
                {"id": "radius_35", "text": "Okruh 35 m"},
                {"id": "radius_50", "text": "Okruh 50 m"},
            ],
        )
        btn = await self._wait_for_button(list(RADIUS_BUTTON_MAP.keys()))
        if btn is None:
            return
        self.selected_radius_m = RADIUS_BUTTON_MAP[btn]
        self.logger.log("RADIUS_SELECTED", {"radius_m": self.selected_radius_m})

        # Krok 3: Start senzorů a pilota Explore
        self._set_state(
            3,
            "STEP_3_START_EXPLORE",
            f"Spuštění LIDAR, LIDAR-PROC, CAMERA-STEREO, DRIVE ON a PILOT-EXPLORE (R={self.selected_radius_m} m)",
        )
        self._send_cmd("LIDAR", "START", timeout=3.0)
        self._send_cmd("LIDAR-PROC", "START", timeout=2.0)
        self._send_cmd("LIDAR-PROC", "RESET_ODOM", timeout=1.5)

        ok_cam, resp_cam = self._send_cmd("CAMERA-STEREO", "START", timeout=3.0)
        if not ok_cam or not resp_cam.upper().startswith(("OK", "STARTED", "ALREADY")):
            self.logger.log("CAMERA_STEREO_START_WARNING", {"ok": ok_cam, "response": resp_cam})

        self._send_cmd("DRIVE", "ON", timeout=2.0)

        pilot_cfg = json.dumps({"radius_m": self.selected_radius_m, "return_to_start": True})
        ok_pilot, resp_pilot = self._send_cmd("PILOT-EXPLORE", f"START {pilot_cfg}", timeout=4.0)
        if not ok_pilot or not resp_pilot.upper().startswith("OK"):
            self._stop_active_run_services()
            self.terminal.sound("game-over")
            self.terminal.blink("#FF0000", 2.0, 3000)
            self.terminal.show_message(
                header="Explore - Chyba startu",
                text=f"Nepodařilo se spustit PILOT-EXPLORE:\n{resp_pilot}",
                buttons=[{"id": "acknowledge", "text": "Rozumím"}],
            )
            await self._wait_for_button(["acknowledge"])
            self._stop_driving_services()
            return

        self.terminal.sound("barking")
        self.terminal.blink("#FFA500", 2.0, 3000)
        self._pushed_pilot_status = None
        self._pilot_state_event.clear()
        prev_nav_state = ""

        # Krok 4: Monitorovací smyčka
        while self.running and not self._stop_requested:
            ok, st_resp = self._send_cmd("PILOT-EXPLORE", "STATUS", timeout=2.0)
            status_data: Dict[str, Any] = {}
            if ok and st_resp.startswith("{"):
                try:
                    status_data = json.loads(st_resp)
                except Exception:
                    pass
            elif self._pushed_pilot_status and (time.time() - self._pushed_pilot_ts) < 3.0:
                status_data = dict(self._pushed_pilot_status)

            self.pilot_status = status_data
            p_state = status_data.get("state", "IDLE")
            nav_state = status_data.get("nav_state", "IDLE")
            nav_info = status_data.get("nav_info", "") or status_data.get("info", "")
            area_m2 = float(status_data.get("explored_area_m2", 0.0))
            ratio_pct = float(status_data.get("explored_ratio", 0.0)) * 100.0
            f_cnt = int(status_data.get("frontiers_count", 0))
            d_start = float(status_data.get("distance_from_start_m", 0.0))
            r_lim = float(status_data.get("radius_limit_m", self.selected_radius_m or 50.0))
            loc_src = status_data.get("loc_source", "NONE")

            if p_state == "STOPPED":
                self._set_state(5, "STEP_5_EXPLORE_STOPPED", f"Průzkum zastaven: {nav_info}")
                self._stop_active_run_services()
                self.terminal.sound("game-over")
                self.terminal.blink("#FF0000", 2.0, 3000)
                self.terminal.show_message(
                    header="Explore - Průzkum zastaven",
                    text=f"Prozkoumáno: {area_m2:.1f} m² ({ratio_pct:.1f} %)\nDůvod: {nav_info}",
                    buttons=[{"id": "acknowledge", "text": "Rozumím"}],
                )
                await self._wait_for_button(["acknowledge"])
                self._stop_driving_services()
                return

            if p_state == "FINISHED":
                self._set_state(5, "STEP_5_EXPLORE_FINISHED", f"Průzkum dokončen ({area_m2:.1f} m²)")
                self._stop_active_run_services()
                self.terminal.sound("meow")
                self.terminal.blink("#00FF00", 2.0, 2000)
                self.terminal.show_message(
                    header="Explore - Průzkum dokončen!",
                    text=(
                        f"Plocha: {area_m2:.1f} m² ({ratio_pct:.1f} % okruhu {r_lim:.0f} m)\n"
                        "Mapa a polygon hranic byly uloženy na disk."
                    ),
                    buttons=[{"id": "acknowledge", "text": "Rozumím"}],
                )
                await self._wait_for_button(["acknowledge"])
                self._stop_driving_services()
                return

            if p_state == "PAUSED":
                self._set_state(4, "STEP_4_EXPLORE_PAUSED", f"Pozastaveno ({nav_info})")
                self.terminal.show_message(
                    header="Explore - Pozastaveno",
                    text=(
                        f"Plocha: {area_m2:.1f} m² ({ratio_pct:.1f} %) | Frontiery: {f_cnt}\n"
                        f"Vzdálenost: {d_start:.1f}/{r_lim:.0f} m | {nav_info}"
                    ),
                    buttons=[
                        {"id": "resume_mission", "text": "Pokračovat"},
                        {"id": "return_home", "text": "Domů"},
                        {"id": "stop_mission", "text": "Stop"},
                    ],
                )
                btn = await self._wait_for_button(["resume_mission", "return_home", "stop_mission"], timeout=2.0)
                if btn == "resume_mission":
                    self._send_cmd("PILOT-EXPLORE", "RESUME", timeout=2.0)
                elif btn == "return_home":
                    self._send_cmd("PILOT-EXPLORE", "RETURN_HOME", timeout=2.0)
                elif btn == "stop_mission":
                    self._send_cmd("PILOT-EXPLORE", "STOP", timeout=2.0)
                    self._stop_driving_services()
                    return
            else:
                if nav_state == "BLOCKED":
                    if prev_nav_state != "BLOCKED":
                        self.terminal.blink("#FFA500", 2.0, 3000)
                        self.terminal.sound("barking")
                    self._set_state(4, "STEP_4_EXPLORE_BLOCKED", f"Zablokovaná cesta: {nav_info}")
                    header_msg = "Explore - Zablokovaná cesta"
                else:
                    self._set_state(
                        4,
                        "STEP_4_EXPLORING",
                        f"{nav_state} | {area_m2:.1f} m² ({ratio_pct:.1f}%) | front={f_cnt} | r={d_start:.1f}/{r_lim:.0f} m",
                    )
                    header_msg = f"Explore - {nav_state}"
                self.terminal.show_message(
                    header=header_msg,
                    text=(
                        f"Plocha: {area_m2:.1f} m² ({ratio_pct:.1f} %) | Frontiery: {f_cnt}\n"
                        f"Vzdálenost: {d_start:.1f} / {r_lim:.0f} m | Lok.: {loc_src}\n"
                        f"{nav_info}"
                    ),
                    buttons=[
                        {"id": "pause_mission", "text": "Pause"},
                        {"id": "return_home", "text": "Domů"},
                        {"id": "stop_mission", "text": "Stop"},
                    ],
                )
                btn = await self._wait_for_button_or_pilot_change(
                    ["pause_mission", "return_home", "stop_mission"], timeout=2.0
                )
                if btn == "pause_mission":
                    self._send_cmd("PILOT-EXPLORE", "PAUSE", timeout=2.0)
                elif btn == "return_home":
                    self._send_cmd("PILOT-EXPLORE", "RETURN_HOME", timeout=2.0)
                elif btn == "stop_mission":
                    self._send_cmd("PILOT-EXPLORE", "STOP", timeout=2.0)
                    self._stop_driving_services()
                    return

            prev_nav_state = nav_state
            await asyncio.sleep(0.5)

    def _stop_active_run_services(self) -> None:
        self._send_cmd("PILOT-EXPLORE", "STOP", timeout=1.5)
        self._send_cmd("LIDAR-PROC", "STOP", timeout=1.5)
        self._send_cmd("LIDAR", "STOP", timeout=1.5)
        self._send_cmd("CAMERA-STEREO", "STOP", timeout=3.0)

    def _stop_driving_services(self) -> None:
        self._send_cmd("PILOT-EXPLORE", "STOP", timeout=1.5)
        self._send_cmd("DRIVE", "OFF", timeout=1.5)
        self._send_cmd("LIDAR-PROC", "STOP", timeout=1.5)
        self._send_cmd("LIDAR", "STOP", timeout=1.5)
        self._send_cmd("CAMERA-STEREO", "STOP", timeout=3.0)
        self.logger.close()

    def _stop_all_services(self) -> None:
        if hasattr(self, "terminal") and self.terminal:
            self.terminal.hide_message()
        self._send_cmd("DRIVE", "OFF", timeout=1.5)
        self._send_cmd("DRIVE", "STOP", timeout=1.5)
        for s_name in ("PILOT-EXPLORE", "LIDAR-PROC", "LIDAR", "CAMERA-STEREO", "LOGGER", "FUSION", "GNSS-IMU"):
            to = 3.0 if s_name == "CAMERA-STEREO" else 1.5
            self._send_cmd(s_name, "STOP", timeout=to)
