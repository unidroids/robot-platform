# pilot_explore/drive_client.py
import socket
import time


class DriveClient:
    """TCP klient pro řízení podvozku (port 9003 DRIVE)."""

    def __init__(self, host: str = "127.0.0.1", port: int = 9003):
        self.host = host
        self.port = port
        self.sock = None

    def connect(self, timeout: float = 0.2) -> None:
        try:
            self.sock = socket.create_connection((self.host, self.port), timeout=timeout)
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except Exception:
            self.sock = None

    def _reconnect(self) -> None:
        retries = 0
        while not self.sock:
            self.connect()
            if self.sock:
                break
            retries += 1
            if retries >= 2:
                raise ConnectionError("Unable to reconnect to drive server.")
            time.sleep(0.05)

    def _send_and_read(self, msg: str) -> str:
        self._reconnect()
        self.sock.sendall(msg.encode("ascii"))
        return self.sock.recv(1024).decode(errors="ignore").strip()

    def disconnect(self) -> None:
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            finally:
                self.sock = None

    def send_start(self) -> str:
        return self._send_and_read("START\n")

    def send_stop(self) -> str:
        return self._send_and_read("STOP\n")

    def send_motors_off(self) -> str:
        return self._send_and_read("OFF\n")

    def send_motors_on(self) -> str:
        return self._send_and_read("ON\n")

    def send_drive(self, pwm: int, left_speed: float, right_speed: float) -> str:
        return self._send_and_read(f"DRIVE {int(pwm)} {int(round(left_speed))} {int(round(right_speed))}\n")

    def send_break(self, brake: int = 0) -> str:
        return self._send_and_read(f"BREAK {brake}\n")

    def send_ping(self) -> str:
        return self._send_and_read("PING\n")

    def send_status(self) -> str:
        return self._send_and_read("STATUS\n")
