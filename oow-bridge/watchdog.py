import asyncio
import time
import zmq
import zmq.asyncio
from camera_client import CameraClient
from fusion_client import FusionClient
from lidar_client import LidarClient
from pilot_waypoints_client import PilotWaypointsClient
from pilot_manual_client import PilotManualClient
from drive_client import DriveClient
from rtk_client import RtkClient
from gamepad_client import GamepadClient
from logger_client import LoggerClient
from mission_robotour_client import MissionRobotourClient
from mission_maraton_client import MissionMaratonClient
from mission_explore_client import MissionExploreClient

class OfficerWatchdog:
    HEARTBEAT_TIMEOUT_S = 2.0
    MIN_CONSECUTIVE_HEARTBEATS = 2
    CONSECUTIVE_WINDOW_S = 1.2

    def __init__(self, logger, zmq_address="ipc:///tmp/robot-oow", fallback_address="tcp://127.0.0.1:5555"):
        self.logger = logger
        self.last_heartbeat = 0.0
        self._consecutive_heartbeats = 0
        self._active = False
        self.is_running = False
        self.ble_server = None
        self.logger_client = LoggerClient()
        self.camera_client = CameraClient()
        self.fusion_client = FusionClient()
        self.lidar_client = LidarClient()
        self.gamepad_client = GamepadClient()
        self.pilot_waypoints_client = PilotWaypointsClient()
        self.pilot_manual_client = PilotManualClient()
        self.drive_client = DriveClient()
        self.rtk_client = RtkClient()
        self.mission_robotour_client = MissionRobotourClient()
        self.mission_maraton_client = MissionMaratonClient()
        self.mission_explore_client = MissionExploreClient()
        
        self.zmq_address = zmq_address
        self.fallback_address = fallback_address
        
        self.zmq_context = zmq.asyncio.Context()
        self.zmq_pub = self.zmq_context.socket(zmq.PUB)
        
        # Pokus o bind na IPC, pokud selže (např. nepodporované na Windows), fallback na TCP
        try:
            self.zmq_pub.bind(self.zmq_address)
            print(f"[Watchdog][INFO] ZeroMQ Publisher bound to {self.zmq_address}")
        except Exception as e:
            print(f"[Watchdog][WARNING] Failed to bind to IPC {self.zmq_address}: {e}. Falling back to {self.fallback_address}")
            self.zmq_pub.bind(self.fallback_address)
            print(f"[Watchdog][INFO] ZeroMQ Publisher bound to {self.fallback_address}")

    async def emit_off(self):
        await self._send_zmq("STATUS", "OFF")

    def update_heartbeat(self, client_id, now=None):
        if not self.is_running:
            return
        t = time.monotonic() if now is None else float(now)
        if self.last_heartbeat > 0.0 and (t - self.last_heartbeat) >= self.HEARTBEAT_TIMEOUT_S:
            self._active = False
        if self.last_heartbeat > 0.0 and (t - self.last_heartbeat) <= self.CONSECUTIVE_WINDOW_S:
            self._consecutive_heartbeats += 1
        else:
            self._consecutive_heartbeats = 1
        self.last_heartbeat = t
        if self._consecutive_heartbeats >= self.MIN_CONSECUTIVE_HEARTBEATS:
            self._active = True
        self.logger.log_event(client_id, "HEARTBEAT")

    def handle_command(self, client_id, command):
        """Zpracování explicitního příkazu."""
        if not self.is_running:
            return
            
        self.logger.log_event(client_id, "COMMAND", command)
        
        if command == "STOP":
            print(f"[Watchdog][WARNING] Client {client_id} sent STOP command!")
            asyncio.create_task(self._send_zmq("CMD", "STOP"))
            return
        elif command == "PAUSE":
            asyncio.create_task(self._send_zmq("CMD", "PAUSE"))
            return
        elif command == "RESUME":
            asyncio.create_task(self._send_zmq("CMD", "RESUME"))
            return
        elif command == "POWEROFF":
            print(f"[Watchdog][WARNING] Client {client_id} sent POWEROFF command!")
            asyncio.create_task(self._poweroff())
            return
            
        clients = [
            self.logger_client,
            self.camera_client,
            self.fusion_client,
            self.lidar_client,
            self.gamepad_client,
            self.pilot_waypoints_client,
            self.pilot_manual_client,
            self.drive_client,
            self.rtk_client,
            self.mission_robotour_client,
            self.mission_maraton_client,
            self.mission_explore_client
        ]
        for client in clients:
            asyncio.create_task(self._try_client_command(client, command, client_id))

    async def _try_client_command(self, client, command, client_id):
        response = await client.handle_command(command)
        if response is not None:
            print(f"[Watchdog][INFO] Client {client_id} command '{command}' response: {response}")
            if self.ble_server and hasattr(self.ble_server, 'send_response'):
                self.ble_server.send_response(response)

    async def _poweroff(self):
        print("[Watchdog][WARNING] Executing sudo poweroff...")
        try:
            proc = await asyncio.create_subprocess_exec("sudo", "poweroff")
            await proc.wait()
        except Exception as e:
            print(f"[Watchdog][ERROR] Failed to execute poweroff: {e}")

    def get_status(self, now=None):
        t = time.monotonic() if now is None else float(now)
        if (
            not self.is_running
            or self.last_heartbeat <= 0.0
            or (t - self.last_heartbeat) >= self.HEARTBEAT_TIMEOUT_S
        ):
            self._active = False
            self._consecutive_heartbeats = 0
            return "OFF"
        return "ON" if self._active else "OFF"

    async def _send_zmq(self, topic, message):
        print(f"[Watchdog][DEBUG] ZMQ PUB -> {topic} {message}")
        await self.zmq_pub.send_multipart([topic.encode('utf-8'), message.encode('utf-8')])

    async def run_loop(self):
        """Watchdog smyčka, která kontroluje ztrátu spojení a posílá varování."""
        print("[Watchdog][INFO] Watchdog loop started.")
        self.is_running = True
        
        await self.emit_off()
        last_state = "OFF"
        
        while self.is_running:
            current_state = self.get_status()
            
            if current_state != last_state:
                if current_state == "ON":
                    print("[Watchdog][INFO] OOW ON: Active heartbeat detected.")
                    await self._send_zmq("STATUS", "ON")
                else:
                    print("[Watchdog][WARNING] OOW OFF: Heartbeat lost (timeout).")
                    await self._send_zmq("STATUS", "OFF")
                last_state = current_state
                
            await asyncio.sleep(0.1)  # Kontrola každých 100 ms
