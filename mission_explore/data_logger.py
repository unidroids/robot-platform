# mission_explore/data_logger.py
from __future__ import annotations

import json
import os
from datetime import datetime
from pathlib import Path
from typing import Any, Optional


class MissionDataLogger:
    """Záznam průběhu mise Explore do `/data/robot/mission_explore/<yyyy-mm-dd>/mission-<HH-MM-SS>.dat`."""

    def __init__(self, base_dir: str = "/data/robot/mission_explore"):
        self.base_dir = Path(base_dir)
        self.file_handle = None
        self.file_path: Optional[Path] = None

    def start_mission(self) -> str:
        self.close()
        now = datetime.now()
        date_str = now.strftime("%Y-%m-%d")
        time_str = now.strftime("%H-%M-%S")

        target_dir = self.base_dir / date_str
        try:
            target_dir.mkdir(parents=True, exist_ok=True)
            self.file_path = target_dir / f"mission-{time_str}.dat"
            self.file_handle = open(self.file_path, "w", encoding="utf-8")
        except (PermissionError, OSError):
            local_base = (
                Path(os.path.dirname(os.path.abspath(__file__)))
                / "data"
                / "robot"
                / "mission_explore"
                / date_str
            )
            local_base.mkdir(parents=True, exist_ok=True)
            self.file_path = local_base / f"mission-{time_str}.dat"
            self.file_handle = open(self.file_path, "w", encoding="utf-8")

        self.log("MISSION_INIT", {"start_time": now.isoformat(), "file": str(self.file_path)})
        return str(self.file_path)

    def log(self, event: str, details: Any = None) -> None:
        if not self.file_handle or self.file_handle.closed:
            return
        ts = datetime.now().isoformat()
        if details is not None:
            payload = json.dumps(details, ensure_ascii=False) if isinstance(details, (dict, list)) else str(details)
            line = f"{ts} [{event}] {payload}\n"
        else:
            line = f"{ts} [{event}]\n"
        try:
            self.file_handle.write(line)
            self.file_handle.flush()
        except Exception:
            pass

    def close(self) -> None:
        if self.file_handle and not self.file_handle.closed:
            self.log("MISSION_CLOSED", {"close_time": datetime.now().isoformat()})
            try:
                self.file_handle.close()
            except Exception:
                pass
            self.file_handle = None
            self.file_path = None
