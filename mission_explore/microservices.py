# mission_explore/microservices.py
from __future__ import annotations

import socket
from typing import Any, Dict, Optional, Tuple

DEFAULT_TIMEOUT = 2.0

# 10 mikroslužeb pro bez-GNSS misi Explore (bez GNSS-GPS, GNSS-DUAL, RTK, MAPS, QRSCANER)
MICROSERVICES_CONFIG: Dict[str, Dict[str, Any]] = {
    "TERMINAL": {
        "port": 9022,
        "expected_pong": ["PONG TERMINAL"],
    },
    "DRIVE": {
        "port": 9003,
        "expected_pong": ["PONG DRIVE"],
    },
    "GNSS-IMU": {
        "port": 9016,
        "expected_pong": ["PONG GNSS-IMU"],
    },
    "LOGGER": {
        "port": 9012,
        "expected_pong": ["PONG LOGGER"],
    },
    "FUSION": {
        "port": 9009,
        "expected_pong": ["PONG FUSION"],
    },
    "CAMERA-STEREO": {
        "port": 9001,
        "expected_pong": ["PONG CAMERA_STEREO", "PONG CAMERA-STEREO"],
    },
    "LIDAR": {
        "port": 9002,
        "expected_pong": ["PONG LIDAR"],
    },
    "LIDAR-PROC": {
        "port": 9224,
        "expected_pong": ["PONG LIDAR_PROC", "PONG LIDAR-PROC"],
    },
    "OOW-BRIDGE": {
        "port": 9030,
        "expected_pong": ["PONG OOW", "PONG OOW-BRIDGE"],
    },
    "PILOT-EXPLORE": {
        "port": 9106,
        "expected_pong": ["PONG PILOT_EXPLORE", "PONG PILOT-EXPLORE"],
    },
}


def send_tcp_command(host: str, port: int, cmd: str, timeout: float = DEFAULT_TIMEOUT) -> Tuple[bool, str]:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(timeout)
    try:
        s.connect((host, port))
        s.sendall((cmd.strip() + "\n").encode("utf-8"))
        with s.makefile("rb", buffering=65536) as f:
            raw_line = f.readline()
        if not raw_line:
            return False, "Prázdná odpověď (EOF)"
        return True, raw_line.decode("utf-8").strip()
    except Exception as e:
        return False, str(e)
    finally:
        try:
            s.close()
        except Exception:
            pass


def ping_service(
    name: str, host: str = "127.0.0.1", port: Optional[int] = None, timeout: float = DEFAULT_TIMEOUT
) -> Tuple[bool, str]:
    cfg = MICROSERVICES_CONFIG.get(name)
    target_port = port if port is not None else (cfg["port"] if cfg else None)
    if target_port is None:
        return False, f"Neznámá služba {name}"

    expected = cfg["expected_pong"] if cfg else [f"PONG {name}"]
    ok, resp = send_tcp_command(host, target_port, "PING", timeout=timeout)
    if not ok:
        return False, f"Nedostupná (port {target_port}): {resp}"
    if resp not in expected:
        return False, f"Chybný název na portu {target_port}: očekáváno {expected}, obdrženo '{resp}'"
    return True, resp


def check_all_services(host: str = "127.0.0.1", timeout: float = DEFAULT_TIMEOUT) -> Tuple[bool, Dict[str, str]]:
    errors = {}
    for name, cfg in MICROSERVICES_CONFIG.items():
        ok, msg = ping_service(name, host=host, port=cfg["port"], timeout=timeout)
        if not ok:
            errors[name] = msg
    return len(errors) == 0, errors
