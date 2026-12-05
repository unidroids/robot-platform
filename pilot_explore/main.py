# pilot_explore/main.py
"""
Vstupní bod síťové služby `PILOT-EXPLORE` na TCP portu 9106.
Příkazy: PING, START [radius | json], PAUSE, RESUME, RETURN_HOME, STOP, STATUS, EXIT, SHUTDOWN.
"""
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
    from .service import ExplorePilotService
except (ImportError, ValueError):
    from service import ExplorePilotService

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 9106
OOW_PORT = 9030


async def oow_poller(service: ExplorePilotService, oow_port: int = OOW_PORT) -> None:
    print(f"[PILOT-EXPLORE][OOW] Spouštím poller na portu {oow_port}")
    consec_err = 0
    while service.running:
        try:
            reader, writer = await asyncio.open_connection("127.0.0.1", oow_port)
            writer.write(b"OOW\n")
            await writer.drain()
            data = await asyncio.wait_for(reader.readline(), timeout=1.0)
            status = data.decode("utf-8", errors="ignore").strip()
            consec_err = 0
            service.set_oow_tcp_ok(status == "ON")
            writer.close()
            await writer.wait_closed()
        except Exception:
            consec_err += 1
            if consec_err >= 2:
                service.set_oow_tcp_ok(False)
        await asyncio.sleep(1.0)


def parse_start_args(rest: str) -> tuple[bool, dict | str]:
    """Parsuje volitelné argumenty příkazu START (prázdno / číslo radius / JSON)."""
    s = rest.strip()
    if not s:
        return True, {"radius_m": 50.0}

    if s.startswith("{"):
        try:
            obj = json.loads(s)
            if not isinstance(obj, dict):
                return False, "ERR: START JSON musi byt objekt"
            return True, obj
        except Exception as e:
            return False, f"ERR: Neplatny JSON ({e})"

    # Povolí `START 25` nebo `START 25.0`
    parts = s.split()
    try:
        r = float(parts[0])
        return True, {"radius_m": r}
    except ValueError:
        return False, "ERR: Neplatny argument START (očekáván poloměr nebo JSON)"


async def handle_client(
    reader: asyncio.StreamReader,
    writer: asyncio.StreamWriter,
    service: ExplorePilotService,
    oow_task_holder: dict,
    oow_port: int = OOW_PORT,
) -> None:
    addr = writer.get_extra_info("peername")
    print(f"[PILOT-EXPLORE][TCP] Klient připojen: {addr}")

    try:
        while True:
            try:
                data = await asyncio.wait_for(reader.readline(), timeout=1.0)
                if not data:
                    break
                line = data.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                parts = line.split(maxsplit=1)
                cmd = parts[0].upper()
                rest = parts[1] if len(parts) > 1 else ""

                if cmd == "PING":
                    writer.write(b"PONG PILOT_EXPLORE\n")
                elif cmd == "START":
                    ok_parse, parsed = parse_start_args(rest)
                    if not ok_parse:
                        writer.write(f"{parsed}\n".encode("utf-8"))
                    else:
                        ok, msg = service.start_service(parsed)
                        if ok:
                            task = oow_task_holder.get("task")
                            if task is None or task.done():
                                oow_task_holder["task"] = asyncio.create_task(oow_poller(service, oow_port=oow_port))
                            writer.write(b"OK\n")
                        else:
                            writer.write(f"{msg}\n".encode("utf-8"))
                elif cmd == "PAUSE":
                    service.pause_service(source="USER", info="Pozastaveno příkazem PAUSE")
                    writer.write(b"OK\n")
                elif cmd == "RESUME":
                    service.resume_service(source="USER", info="Obnoveno příkazem RESUME")
                    writer.write(b"OK\n")
                elif cmd == "RETURN_HOME":
                    resp = service.return_home()
                    writer.write(f"{resp}\n".encode("utf-8"))
                elif cmd == "STOP":
                    service.stop_service()
                    writer.write(b"OK\n")
                elif cmd == "STATUS":
                    st = service.get_status()
                    writer.write(f"{st}\n".encode("utf-8"))
                elif cmd == "EXIT":
                    writer.write(b"BYE\n")
                    await writer.drain()
                    break
                elif cmd == "SHUTDOWN":
                    writer.write(b"SHUTTING DOWN\n")
                    await writer.drain()
                    service.shutdown()
                    sys.exit(0)
                else:
                    writer.write(b"ERR Unknown\n")
                await writer.drain()
            except asyncio.TimeoutError:
                pass
    except Exception as e:
        print(f"[PILOT-EXPLORE][TCP] Chyba klienta: {e}")
    finally:
        try:
            writer.close()
            await writer.wait_closed()
        except Exception:
            pass


async def amain(host: str, port: int, oow_port: int) -> None:
    service = ExplorePilotService()
    oow_task_holder: dict = {"task": None}

    server = await asyncio.start_server(
        lambda r, w: handle_client(r, w, service, oow_task_holder, oow_port=oow_port),
        host,
        port,
        limit=1024 * 1024,
    )
    print(f"[PILOT-EXPLORE] Služba naslouchá na {host}:{port}")

    loop = asyncio.get_running_loop()
    stop_event = asyncio.Event()

    def handle_sig() -> None:
        print("\n[PILOT-EXPLORE] Zachycen signál ukončení, vypínám...")
        service.shutdown()
        stop_event.set()

    try:
        loop.add_signal_handler(signal.SIGINT, handle_sig)
        loop.add_signal_handler(signal.SIGTERM, handle_sig)
    except NotImplementedError:
        signal.signal(signal.SIGINT, lambda s, f: handle_sig())

    async with server:
        await stop_event.wait()
    task = oow_task_holder.get("task")
    if task is not None and not task.done():
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description="PILOT-EXPLORE služba (port 9106)")
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--oow-port", type=int, default=OOW_PORT)
    args = parser.parse_args()
    try:
        asyncio.run(amain(args.host, args.port, args.oow_port))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
