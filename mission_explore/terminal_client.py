# mission_explore/terminal_client.py
from __future__ import annotations

import json
from typing import Dict, List, Optional

try:
    from .microservices import send_tcp_command
except (ImportError, ValueError):
    from microservices import send_tcp_command


class TerminalClient:
    """Klient pro HMI displej TERMINAL (port 9022)."""

    def __init__(self, host: str = "127.0.0.1", port: int = 9022, timeout: float = 2.0):
        self.host = host
        self.port = port
        self.timeout = timeout

    def show_message(self, header: str, text: str, buttons: Optional[List[Dict[str, str]]] = None) -> bool:
        msg_payload = {
            "header": header,
            "text": text,
            "buttons": buttons if buttons is not None else [],
        }
        cmd = f"MESSAGE {json.dumps(msg_payload, ensure_ascii=False)}"
        ok, _ = send_tcp_command(self.host, self.port, cmd, timeout=self.timeout)
        return ok

    def hide_message(self, timeout: Optional[float] = 1.0) -> bool:
        to = timeout if timeout is not None else self.timeout
        ok, _ = send_tcp_command(self.host, self.port, "MESSAGE CLEAR", timeout=to)
        return ok

    def sound(self, name: str) -> bool:
        ok, _ = send_tcp_command(self.host, self.port, f"SOUND {name.strip()}", timeout=self.timeout)
        return ok

    def blink(self, color_hex: str, freq_hz: float, duration_ms: int) -> bool:
        ok, _ = send_tcp_command(
            self.host,
            self.port,
            f"BLINK {color_hex.strip()} {freq_hz} {duration_ms}",
            timeout=self.timeout,
        )
        return ok
