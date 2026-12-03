import asyncio
import json
import socket
import threading
import unittest

from lidar_client import LidarClient

class MockLidarServiceServer:
    def __init__(self, port: int, service_name: str, status_payload: str = "RUNNING"):
        self.port = port
        self.service_name = service_name
        self.status_payload = status_payload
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
                    while True:
                        line = f.readline()
                        if not line:
                            break
                        cmd = line.decode("utf-8").strip()
                        self.received_cmds.append(cmd)
                        if cmd == "PING":
                            conn.sendall(f"PONG {self.service_name}\n".encode("utf-8"))
                        elif cmd == "START":
                            conn.sendall(b"OK STARTED\n")
                        elif cmd == "STOP":
                            conn.sendall(b"OK STOPPED\n")
                        elif cmd == "STATUS":
                            conn.sendall(f"{self.status_payload}\n".encode("utf-8"))
                        else:
                            conn.sendall(b"ERR UNKNOWN\n")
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

class TestLidarClient(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.port_lidar = 39002
        self.port_proc = 39224

        self.server_lidar = MockLidarServiceServer(self.port_lidar, "LIDAR", status_payload="RUNNING 1.45")
        self.server_proc = MockLidarServiceServer(
            self.port_proc,
            "LIDAR_PROC",
            status_payload='RUNNING {"frames": 42, "raw_seq": 840, "shm_open": true}'
        )

        self.client = LidarClient(
            host="127.0.0.1",
            port=self.port_lidar,
            proc_port=self.port_proc,
        )

    async def asyncTearDown(self):
        self.server_lidar.stop()
        self.server_proc.stop()

    async def test_lidar_on_starts_both_services(self):
        res = await self.client.handle_command("LIDAR_ON")
        self.assertIsNotNone(res)
        data = json.loads(res)

        self.assertEqual(data["lidar_status"], "ON")
        self.assertEqual(data["LIDAR"], "OK STARTED")
        self.assertEqual(data["LIDAR-PROC"], "OK STARTED")

        self.assertIn("START", self.server_lidar.received_cmds)
        self.assertIn("START", self.server_proc.received_cmds)

    async def test_lidar_off_stops_both_services(self):
        res = await self.client.handle_command("LIDAR_OFF")
        self.assertIsNotNone(res)
        data = json.loads(res)

        self.assertEqual(data["lidar_status"], "OFF")
        self.assertEqual(data["LIDAR"], "OK STOPPED")
        self.assertEqual(data["LIDAR-PROC"], "OK STOPPED")

        self.assertIn("STOP", self.server_proc.received_cmds)
        self.assertIn("STOP", self.server_lidar.received_cmds)

    async def test_lidar_status_returns_both_statuses(self):
        res = await self.client.handle_command("LIDAR_STATUS")
        self.assertIsNotNone(res)
        data = json.loads(res)

        self.assertEqual(data["lidar_status"], "ON")
        self.assertEqual(data["LIDAR"], "RUNNING 1.45")
        self.assertIsInstance(data["LIDAR-PROC"], dict)
        self.assertEqual(data["LIDAR-PROC"]["state"], "RUNNING")
        self.assertEqual(data["LIDAR-PROC"]["frames"], 42)
        self.assertEqual(data["LIDAR-PROC"]["shm_open"], True)

    async def test_lidar_status_idle(self):
        self.server_lidar.status_payload = "IDLE"
        self.server_proc.status_payload = "IDLE"

        res = await self.client.handle_command("LIDAR_STATUS")
        data = json.loads(res)

        self.assertEqual(data["lidar_status"], "OFF")
        self.assertEqual(data["LIDAR"], "IDLE")
        self.assertEqual(data["LIDAR-PROC"], "IDLE")

    async def test_partial_failure_tolerance(self):
        # Zastavíme server pro LIDAR-PROC
        self.server_proc.stop()

        res = await self.client.handle_command("LIDAR_ON")
        self.assertIsNotNone(res)
        data = json.loads(res)

        # Hlavní lidar se spustí, LIDAR-PROC má ERR
        self.assertEqual(data["lidar_status"], "ON")
        self.assertEqual(data["LIDAR"], "OK STARTED")
        self.assertTrue(data["LIDAR-PROC"].startswith("ERR:"))

    async def test_unknown_command(self):
        res = await self.client.handle_command("SOME_OTHER_CMD")
        self.assertIsNone(res)

if __name__ == "__main__":
    unittest.main()

