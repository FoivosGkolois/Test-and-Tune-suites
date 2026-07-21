from __future__ import annotations

import csv
import json
from datetime import datetime
from pathlib import Path
from typing import Any

from protocol import TEL_FIELDS, Telemetry


class SessionLogger:
    def __init__(self, base_dir: Path, port: str, demo: bool = False) -> None:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        safe_port = port.replace(":", "_").replace("/", "_").replace("\\", "_")
        self.session_dir = base_dir / f"unor4_mks_chain_{safe_port}_{stamp}"
        self.session_dir.mkdir(parents=True, exist_ok=False)
        self._raw = (self.session_dir / "raw_serial.log").open("w", encoding="utf-8", buffering=1)
        self._events = (self.session_dir / "events.log").open("w", encoding="utf-8", buffering=1)
        self._csv_file = (self.session_dir / "telemetry.csv").open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._csv_file, fieldnames=TEL_FIELDS)
        self._writer.writeheader()
        self.rows = 0
        self.metadata: dict[str, Any] = {
            "created_at": datetime.now().isoformat(timespec="seconds"),
            "port": port,
            "demo": demo,
            "tool": "UNO R4 + MKS Master-Slave Motor Bench Tool",
            "protocol_version": "4.0.0",
        }
        self._write_metadata()

    def _write_metadata(self) -> None:
        (self.session_dir / "metadata.json").write_text(
            json.dumps(self.metadata, indent=2, ensure_ascii=False), encoding="utf-8"
        )

    def set_metadata(self, **values: Any) -> None:
        self.metadata.update(values)
        self._write_metadata()

    def raw(self, direction: str, line: str) -> None:
        self._raw.write(f"{datetime.now().isoformat(timespec='milliseconds')} {direction} {line.rstrip()}\n")

    def event(self, text: str) -> None:
        self._events.write(f"{datetime.now().isoformat(timespec='milliseconds')} {text.rstrip()}\n")

    def telemetry(self, frame: Telemetry) -> None:
        self._writer.writerow(frame.as_dict())
        self.rows += 1
        if self.rows % 25 == 0:
            self._csv_file.flush()

    def close(self) -> None:
        self.metadata["closed_at"] = datetime.now().isoformat(timespec="seconds")
        self.metadata["telemetry_rows"] = self.rows
        self._write_metadata()
        self._raw.close()
        self._events.close()
        self._csv_file.close()
