# mission_explore/main.py
"""Vstupní bod síťové služby MISSION-EXPLORE na TCP portu 9034."""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import signal
import sys

_CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
if _CURRENT_DIR not in sys.path:
    sys.path.insert(0, _CURRENT_DIR)

try:
    from .service import MissionExploreService
except (ImportError, ValueError):
    from service import MissionExploreService

DEFAULT_PORT = 9034


async def handle_client(
    reader: asyncio.StreamReader, writer: asyncio.StreamWriter, service: MissionExploreService
) -> None:
    try:
        while True:
            try:
                data = await asyncio.wait_for(reader.readline(), timeout=2.0)
                if not data:
                    break
                line = data.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                cmd = line.split()[0].upper()

                if cmd == "PING":
                    writer.write(b"PONG MISSION_EXPLORE\n")
                elif cmd == "START":
                    ok, msg = service.start_mission()
                    writer.write(b"OK\n" if ok else f"ERROR {msg}\n".encode("utf-8"))
                elif cmd == "STOP":
                    ok, msg = service.stop_mission()
                    writer.write(b"OK\n" if ok else f"ERROR {msg}\n".encode("utf-8"))
                elif cmd == "STATUS":
                    writer.write(f"{json.dumps(service.get_status_dict(), ensure_ascii=False)}\n".encode("utf-8"))
                elif cmd == "EXIT":
                    writer.write(b"BYE\n")
                    await writer.drain()
                    break
                elif cmd == "SHUTDOWN":
                    writer.write(b"OK SHUTDOWN\n")
                    await writer.drain()
                    service.shutdown()
                    sys.exit(0)
                else:
                    writer.write(b"ERROR UNKNOWN_CMD\n")
                await writer.drain()
            except asyncio.TimeoutError:
                pass
    except Exception as e:
        print(f"[MISSION-EXPLORE] Chyba klienta: {e}")
    finally:
        try:
            writer.close()
            await writer.wait_closed()
        except Exception:
            pass


async def amain(host: str, port: int) -> None:
    service = MissionExploreService(host=host)
    server = await asyncio.start_server(lambda r, w: handle_client(r, w, service), host, port)
    print(f"[MISSION-EXPLORE] Služba naslouchá na {host}:{port}")

    loop = asyncio.get_running_loop()
    stop_event = asyncio.Event()

    def handle_signal() -> None:
        service.shutdown()
        stop_event.set()

    try:
        loop.add_signal_handler(signal.SIGINT, handle_signal)
        loop.add_signal_handler(signal.SIGTERM, handle_signal)
    except NotImplementedError:
        signal.signal(signal.SIGINT, lambda s, f: handle_signal())

    async with server:
        await stop_event.wait()


def main() -> None:
    parser = argparse.ArgumentParser(description="MISSION-EXPLORE Orchestrator (port 9034)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    args = parser.parse_args()
    try:
        asyncio.run(amain(args.host, args.port))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
