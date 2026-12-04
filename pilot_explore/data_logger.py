# pilot_explore/data_logger.py
"""
Správce běhového adresáře a 10Hz CSV telemetrie pro `pilot_explore`.
Ukládá do `/data/robot/pilot_explore/<YYYY-MM-DD>/<HH-MM-SS>/` (s lokálním fallbackem).
"""
from __future__ import annotations

import os
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Optional


class ExploreDataLogger:
    def __init__(self, base_dir: str = "/data/robot/pilot_explore") -> None:
        now = datetime.now()
        rel = Path(now.strftime("%Y-%m-%d")) / now.strftime("%H-%M-%S")
        candidate = Path(base_dir) / rel
        try:
            candidate.mkdir(parents=True, exist_ok=True)
            self.run_dir = candidate
        except (PermissionError, OSError):
            fallback = Path(os.path.dirname(os.path.abspath(__file__))) / "data" / rel
            fallback.mkdir(parents=True, exist_ok=True)
            self.run_dir = fallback

        self.csv_path = self.run_dir / "explore_log.csv"
        self._file = open(self.csv_path, "w", encoding="utf-8")
        self._lock = threading.Lock()
        self.t0 = time.monotonic()

    def write_header(self, header_line: str) -> None:
        with self._lock:
            if self._file:
                self._file.write(header_line.rstrip("\n") + "\n")
                self._file.flush()

    def log_row(self, line: str) -> None:
        t = time.monotonic() - self.t0
        with self._lock:
            if self._file:
                self._file.write(f"{t:.3f},{line.rstrip(chr(10))}\n")

    def close(self) -> None:
        with self._lock:
            if self._file:
                try:
                    self._file.flush()
                    self._file.close()
                except Exception:
                    pass
                self._file = None
