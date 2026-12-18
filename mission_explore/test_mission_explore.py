# mission_explore/test_mission_explore.py
import asyncio
import json
import os
import socket
import sys
import threading
import unittest
from importlib import import_module

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

from mission_explore.main import handle_client
from mission_explore.microservices import MICROSERVICES_CONFIG
from mission_explore.service import MissionExploreService
from mission_explore.terminal_client import TerminalClient


class MockTcpServer:
    def __init__(self, port: int, response_map: dict):
        self.port = port
        self.response_map = response_map
        self.received_cmds = []
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", self.port))
        self.sock.listen(5)
        self.sock.settimeout(0.5)
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            try:
                conn, _ = self.sock.accept()
                with conn:
                    conn.settimeout(1.0)
                    f = conn.makefile("rwb", buffering=0)
                    line = f.readline()
                    if line:
                        cmd = line.decode("utf-8").strip()
                        self.received_cmds.append(cmd)
                        cmd_word = cmd.split()[0].upper() if cmd else ""
                        resp = self.response_map.get(cmd_word, self.response_map.get(cmd, "OK"))
                        if not resp.endswith("\n"):
                            resp += "\n"
                        conn.sendall(resp.encode("utf-8"))
            except socket.timeout:
                continue
            except Exception:
                break

    def stop(self):
        self.running = False
        try:
            self.sock.close()
        except Exception:
            pass
        self.thread.join(timeout=1.0)


class TestMissionExploreWorkflow(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.ports = {
            "TERMINAL": 39122,
            "DRIVE": 39103,
            "GNSS-IMU": 39116,
            "LOGGER": 39112,
            "FUSION": 39109,
            "CAMERA-STEREO": 39101,
            "LIDAR": 39102,
            "LIDAR-PROC": 39324,
            "OOW-BRIDGE": 39130,
            "PILOT-EXPLORE": 39206,
        }
        self.orig_config = {k: v["port"] for k, v in MICROSERVICES_CONFIG.items()}
        for k, p in self.ports.items():
            MICROSERVICES_CONFIG[k]["port"] = p

        self.mocks = {}
        for name, port in self.ports.items():
            resp_map = {
                "PING": MICROSERVICES_CONFIG[name]["expected_pong"][0],
                "START": "STARTED" if name == "CAMERA-STEREO" else "OK",
                "STOP": "STOPPED" if name == "CAMERA-STEREO" else "OK",
                "ON": "OK",
                "OFF": "OK",
            }
            if name == "PILOT-EXPLORE":
                resp_map["STATUS"] = json.dumps({
                    "state": "RUNNING",
                    "nav_state": "EXPLORING",
                    "nav_info": "Průzkum frontieru",
                    "explored_area_m2": 142.5,
                    "explored_ratio": 0.113,
                    "frontiers_count": 3,
                    "distance_from_start_m": 6.2,
                    "radius_limit_m": 20.0,
                    "loc_source": "LIDAR_ODO+F9R",
                })
            self.mocks[name] = MockTcpServer(port, resp_map)

        self.service = MissionExploreService()
        self.service.terminal = TerminalClient(host="127.0.0.1", port=self.ports["TERMINAL"])

    async def asyncTearDown(self):
        self.service.stop_mission()
        for k, p in self.orig_config.items():
            MICROSERVICES_CONFIG[k]["port"] = p
        for m in self.mocks.values():
            m.stop()

    async def test_full_explore_workflow_with_return_home_and_finish(self):
        ok, msg = self.service.start_mission()
        self.assertTrue(ok)
        self.assertEqual(msg, "OK")

        for _ in range(40):
            if self.service.current_step == 2:
                break
            await asyncio.sleep(0.1)
        self.assertEqual(self.service.current_step, 2)

        # Operátor zvolí okruh 20 m
        self.service.on_button_pressed("radius_20")
        for _ in range(40):
            if self.service.current_step == 4:
                break
            await asyncio.sleep(0.1)
        self.assertEqual(self.service.current_step, 4)

        self.assertIn("START", self.mocks["LIDAR"].received_cmds)
        self.assertIn("START", self.mocks["LIDAR-PROC"].received_cmds)
        self.assertIn("RESET_ODOM", self.mocks["LIDAR-PROC"].received_cmds)
        self.assertIn("START", self.mocks["CAMERA-STEREO"].received_cmds)
        self.assertIn("ON", self.mocks["DRIVE"].received_cmds)
        self.assertTrue(any('"radius_m": 20.0' in c for c in self.mocks["PILOT-EXPLORE"].received_cmds))

        # Uživatel klikne return_home
        self.service.on_button_pressed("return_home")
        for _ in range(25):
            if "RETURN_HOME" in self.mocks["PILOT-EXPLORE"].received_cmds:
                break
            await asyncio.sleep(0.1)
        self.assertIn("RETURN_HOME", self.mocks["PILOT-EXPLORE"].received_cmds)

        # Pilot dokončí průzkum (FINISHED)
        self.mocks["PILOT-EXPLORE"].response_map["STATUS"] = json.dumps({
            "state": "FINISHED",
            "nav_state": "FINISHED",
            "explored_area_m2": 820.0,
            "explored_ratio": 0.65,
            "radius_limit_m": 20.0,
        })
        for _ in range(40):
            if self.service.current_step == 5:
                break
            await asyncio.sleep(0.1)
        self.assertEqual(self.service.current_step, 5)
        self.assertIn("STOP", self.mocks["LIDAR"].received_cmds)
        self.assertIn("STOP", self.mocks["LIDAR-PROC"].received_cmds)
        self.assertNotIn("OFF", self.mocks["DRIVE"].received_cmds)

        # Potvrzení obsluhou -> DRIVE OFF a návrat na Krok 2
        self.service.on_button_pressed("acknowledge")
        for _ in range(40):
            if self.service.current_step == 2:
                break
            await asyncio.sleep(0.1)
        self.assertEqual(self.service.current_step, 2)
        self.assertIn("OFF", self.mocks["DRIVE"].received_cmds)

    async def test_camera_failure_non_blocking(self):
        self.mocks["CAMERA-STEREO"].response_map["START"] = "ERR FAIL"
        self.service.start_mission()
        for _ in range(40):
            if self.service.current_step == 2:
                break
            await asyncio.sleep(0.1)
        self.service.on_button_pressed("radius_10")
        for _ in range(40):
            if self.service.current_step == 4:
                break
            await asyncio.sleep(0.1)
        self.assertEqual(self.service.current_step, 4)

    async def test_blocked_state_notifies_terminal_once(self):
        self.service.start_mission()
        for _ in range(40):
            if self.service.current_step == 2:
                break
            await asyncio.sleep(0.1)
        self.service.on_button_pressed("radius_20")
        for _ in range(40):
            if self.service.current_step == 4:
                break
            await asyncio.sleep(0.1)

        cmds_before = len(self.mocks["TERMINAL"].received_cmds)
        self.mocks["PILOT-EXPLORE"].response_map["STATUS"] = json.dumps({
            "state": "RUNNING",
            "nav_state": "BLOCKED",
            "nav_info": "Zablokovaná cesta – čekám na uvolnění",
            "explored_area_m2": 50.0,
            "explored_ratio": 0.04,
            "frontiers_count": 2,
            "distance_from_start_m": 3.0,
            "radius_limit_m": 20.0,
            "loc_source": "LIDAR_ODO+F9R",
        })
        for _ in range(40):
            if self.service.state_name == "STEP_4_EXPLORE_BLOCKED":
                break
            await asyncio.sleep(0.1)
        self.assertEqual(self.service.state_name, "STEP_4_EXPLORE_BLOCKED")

        # Počkáme několik dalších cyklů, nesmí opakovaně pípat
        await asyncio.sleep(1.3)
        after_cmds = self.mocks["TERMINAL"].received_cmds[cmds_before:]
        self.assertTrue(any("Explore - Zablokovaná cesta" in c for c in after_cmds))
        bark_cnt = sum(1 for c in after_cmds if '"barking"' in c or "'barking'" in c or "barking" in c)
        self.assertEqual(bark_cnt, 1, f"Očekáváno přesně jedno zvukové upozornění: {after_cmds}")

        # Po uvolnění cesty se stav vrátí zpět na EXPLORING
        self.mocks["PILOT-EXPLORE"].response_map["STATUS"] = json.dumps({
            "state": "RUNNING",
            "nav_state": "EXPLORING",
            "nav_info": "Průzkum frontieru",
            "explored_area_m2": 52.0,
            "explored_ratio": 0.041,
            "frontiers_count": 2,
            "distance_from_start_m": 3.1,
            "radius_limit_m": 20.0,
            "loc_source": "LIDAR_ODO+F9R",
        })
        for _ in range(40):
            if self.service.state_name == "STEP_4_EXPLORING":
                break
            await asyncio.sleep(0.1)
        self.assertEqual(self.service.state_name, "STEP_4_EXPLORING")


class TestMissionExploreTCP(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.port = 19034
        cls.service = MissionExploreService()
        cls.ready = threading.Event()

        def run_server():
            async def amain():
                cls.stop_event = asyncio.Event()
                cls.server = await asyncio.start_server(
                    lambda r, w: handle_client(r, w, cls.service), "127.0.0.1", cls.port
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
        with socket.create_connection(("127.0.0.1", self.port), timeout=2.0) as s:
            s.sendall((cmd + "\n").encode("utf-8"))
            return s.makefile("r", encoding="utf-8").readline().strip()

    def test_tcp_ping_status_stop(self):
        self.assertEqual(self._cmd("PING"), "PONG MISSION_EXPLORE")
        st = json.loads(self._cmd("STATUS"))
        self.assertEqual(st["service"], "MISSION-EXPLORE")
        self.assertIn(self._cmd("STOP"), ["OK", "ERROR WAS_NOT_RUNNING"])


if __name__ == "__main__":
    unittest.main()
