#!/usr/bin/env python3
"""
Živý diagnostický smoke-test pro rozdělené LiDAR služby na Jetsonu:
- 9002 LIDAR (robot_lidar_tcp): TCP PING/STATUS, SHM /dev/shm/robot_lidar_raw, ZMQ ipc:///tmp/robot-lidar
- 9224 LIDAR-PROC (lidar_proc_service): TCP PING/STATUS, SHM /dev/shm/robot_lidar_deskewed, ZMQ ipc:///tmp/robot-lidar-proc
- 200Hz raw notifikace: ZMQ ipc:///tmp/robot-lidar-raw (LIDAR_RAW_PTR)

Použití:
  python3 /opt/projects/robotour/lidar/tools/test_lidar_services.py --listen 2
  python3 /opt/projects/robotour/lidar/tools/test_lidar_services.py --start --listen 3 --stop
"""

import argparse
import json
import os
import socket
import time
from collections import Counter


def tcp_cmd(host: str, port: int, cmd: str, timeout: float = 2.0) -> str:
    try:
        with socket.create_connection((host, port), timeout=timeout) as s:
            s.settimeout(timeout)
            s.sendall((cmd.strip() + "\n").encode("utf-8"))
            with s.makefile("r", encoding="utf-8", errors="replace") as f:
                return f.readline().strip()
    except Exception as exc:
        return f"ERR: {exc}"


def check_shm() -> None:
    print("\n== POSIX SHM (/dev/shm) ==")
    for name in ("robot_lidar_raw", "robot_lidar_deskewed"):
        path = os.path.join("/dev/shm", name)
        if os.path.exists(path):
            size_mb = os.path.getsize(path) / (1024.0 * 1024.0)
            print(f"  [OK] {path} ({size_mb:.2f} MiB)")
        else:
            print(f"  [--] {path} neexistuje (vytvoří se po START příslušné služby)")


def listen_zmq(duration_s: float) -> None:
    try:
        import zmq
    except ImportError:
        print("\n[WARN] Balíček pyzmq není nainstalován – přeskakuji ZMQ poslech.")
        return

    endpoints = [
        ("ipc:///tmp/robot-lidar", "DISTANCE (9002)"),
        ("ipc:///tmp/robot-lidar-raw", "LIDAR_RAW_PTR (9002)"),
        ("ipc:///tmp/robot-lidar-proc", "LIDAR_ODO / SURFACE / PTR (9224)"),
    ]
    ctx = zmq.Context.instance()
    poller = zmq.Poller()
    sockets = {}

    print(f"\n== ZMQ poslech ({duration_s:.1f} s) ==")
    for ep, desc in endpoints:
        sub = ctx.socket(zmq.SUB)
        sub.connect(ep)
        sub.setsockopt_string(zmq.SUBSCRIBE, "")
        sockets[sub] = ep
        poller.register(sub, zmq.POLLIN)
        print(f"  Připojeno: {ep} [{desc}]")

    counts = Counter()
    last_payload = {}
    t_end = time.monotonic() + duration_s
    t_start = time.monotonic()
    try:
        while time.monotonic() < t_end:
            rem_ms = max(1, int((t_end - time.monotonic()) * 1000))
            events = dict(poller.poll(min(rem_ms, 100)))
            for sock in events:
                parts = sock.recv_multipart()
                ep = sockets[sock]
                topic = parts[0].decode("utf-8", errors="replace") if parts else ""
                payload = parts[1].decode("utf-8", errors="replace") if len(parts) > 1 else ""
                counts[(ep, topic)] += 1
                last_payload[(ep, topic)] = payload
    finally:
        for sock in sockets:
            sock.close(linger=0)

    elapsed = max(0.001, time.monotonic() - t_start)
    if not counts:
        print("  [WARN] Žádné ZMQ zprávy nezachyceny (zkontrolujte, zda jsou LIDAR a LIDAR-PROC ve stavu START).")
        return

    for (ep, topic), cnt in sorted(counts.items()):
        hz = cnt / elapsed
        print(f"  {ep} | {topic:18s} | {cnt:4d} zpráv ({hz:6.1f} Hz)")

    for topic_key in (
        ("ipc:///tmp/robot-lidar", "DISTANCE"),
        ("ipc:///tmp/robot-lidar-proc", "LIDAR_ODO"),
        ("ipc:///tmp/robot-lidar-proc", "SURFACE"),
    ):
        if topic_key in last_payload:
            raw = last_payload[topic_key]
            try:
                parsed = json.loads(raw)
                if topic_key[1] == "LIDAR_ODO":
                    summary = (
                        f"v_lidar={parsed.get('v_lidar')} v_odm={parsed.get('v_odm')} "
                        f"pose=({parsed.get('pose_x')},{parsed.get('pose_y')}) yaw={parsed.get('pose_yaw')} "
                        f"degen=({parsed.get('degenerate_trans')},{parsed.get('degenerate_rot')}) "
                        f"solve_ms={parsed.get('solve_ms')}"
                    )
                elif topic_key[1] == "SURFACE":
                    summary = (
                        f"corridor_cor={parsed.get('min_corridor_cor_m')}m "
                        f"clear={parsed.get('min_corridor_clear_m')}m "
                        f"trav={parsed.get('traversable_cells')} hazard={parsed.get('hazard_cells')} "
                        f"obst={parsed.get('obstacle_cells')} shm_seq={parsed.get('shm_seq')}"
                    )
                else:
                    summary = json.dumps(parsed)
                print(f"  -> Poslední {topic_key[1]}: {summary}")
            except Exception:
                print(f"  -> Poslední {topic_key[1]}: {raw[:160]}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Smoke-test LiDAR služeb (9002 LIDAR + 9224 LIDAR-PROC)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--lidar-port", type=int, default=9002)
    parser.add_argument("--proc-port", type=int, default=9224)
    parser.add_argument("--start", action="store_true", help="Odeslat START oběma službám před testem")
    parser.add_argument("--stop", action="store_true", help="Odeslat STOP oběma službám po testu")
    parser.add_argument("--listen", type=float, default=2.0, help="Doba poslechu ZMQ v sekundách (0 = přeskočit)")
    args = parser.parse_args()

    print("== TCP PING / STATUS ==")
    print(f"  LIDAR ({args.lidar_port}) PING   -> {tcp_cmd(args.host, args.lidar_port, 'PING')}")
    print(f"  LIDAR-PROC ({args.proc_port}) PING -> {tcp_cmd(args.host, args.proc_port, 'PING')}")

    if args.start:
        print("\n== START ==")
        print(f"  LIDAR START      -> {tcp_cmd(args.host, args.lidar_port, 'START', timeout=5.0)}")
        print(f"  LIDAR-PROC START -> {tcp_cmd(args.host, args.proc_port, 'START', timeout=5.0)}")
        time.sleep(0.5)

    print(f"  LIDAR STATUS      -> {tcp_cmd(args.host, args.lidar_port, 'STATUS')}")
    print(f"  LIDAR-PROC STATUS -> {tcp_cmd(args.host, args.proc_port, 'STATUS')[:180]}")

    check_shm()

    if args.listen > 0:
        listen_zmq(args.listen)

    if args.stop:
        print("\n== STOP ==")
        print(f"  LIDAR-PROC STOP -> {tcp_cmd(args.host, args.proc_port, 'STOP')}")
        print(f"  LIDAR STOP      -> {tcp_cmd(args.host, args.lidar_port, 'STOP')}")


if __name__ == "__main__":
    main()
