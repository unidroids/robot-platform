import socket
import threading
import unittest

from mission_explore_client import MissionExploreClient


class MockMissionExploreServer:
    def __init__(self, port: int):
        self.port = port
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
                        if cmd == "START":
                            conn.sendall(b"OK\n")
                        elif cmd == "STOP":
                            conn.sendall(b"OK\n")
                        elif cmd == "STATUS":
                            conn.sendall(b'{"service": "MISSION-EXPLORE", "running": true}\n')
                        else:
                            conn.sendall(b"ERROR UNKNOWN\n")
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


class TestMissionExploreClient(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.port = 39034
        self.server = MockMissionExploreServer(self.port)
        self.client = MissionExploreClient(host="127.0.0.1", port=self.port)

    async def asyncTearDown(self):
        self.server.stop()

    async def test_commands(self):
        self.assertEqual(await self.client.handle_command("MISSION_EXPLORE_ON"), "OK")
        self.assertEqual(
            await self.client.handle_command("MISSION_EXPLORE_STATUS"),
            '{"service": "MISSION-EXPLORE", "running": true}',
        )
        self.assertEqual(await self.client.handle_command("MISSION_EXPLORE_OFF"), "OK")
        self.assertIsNone(await self.client.handle_command("OTHER_CMD"))
        self.assertEqual(self.server.received_cmds, ["START", "STATUS", "STOP"])


if __name__ == "__main__":
    unittest.main()
