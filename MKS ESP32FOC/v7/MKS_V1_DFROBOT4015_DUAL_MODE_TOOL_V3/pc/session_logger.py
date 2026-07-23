from __future__ import annotations
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import csv
import json

TELEMETRY_FIELDS = [
    "t_ms", "elapsed_ms", "mode", "test", "bench_phase", "command_unit",
    "command_requested_user", "command_applied_user", "motor_target_user",
    "current_sp_user", "effort", "iq_limit_a", "iq_target_user_a",
    "iq_user_a", "id_a", "dq_mag_a", "angle_user_rad",
    "velocity_user_rad_s", "uq_v", "ud_v", "actual_period_us",
    "actual_loop_hz", "simplefoc_period_us", "missed_ticks",
    "estimated_torque_nm",
]

@dataclass
class ActiveTest:
    folder: Path
    file_handle: object
    writer: csv.DictWriter

class SessionLogger:
    def __init__(self, root: Path):
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_folder = root / f"{stamp}_current_effort_session"
        self.session_folder.mkdir(parents=True, exist_ok=False)
        self.events_path = self.session_folder / "events.log"
        self.index = 0
        self.active: ActiveTest | None = None

    def event(self, text: str) -> None:
        stamp = datetime.now().isoformat(timespec="milliseconds")
        with self.events_path.open("a", encoding="utf-8") as handle:
            handle.write(f"{stamp} {text}\n")

    def start_test(self, config: dict) -> Path:
        self.close_test()
        self.index += 1
        folder = self.session_folder / f"test_{self.index:03d}"
        folder.mkdir()
        (folder / "config.json").write_text(json.dumps(config, indent=2), encoding="utf-8")
        handle = (folder / "telemetry.csv").open("w", newline="", encoding="utf-8")
        writer = csv.DictWriter(handle, fieldnames=TELEMETRY_FIELDS, extrasaction="ignore")
        writer.writeheader()
        self.active = ActiveTest(folder, handle, writer)
        return folder

    def write_sample(self, sample: dict) -> None:
        if self.active is None:
            return
        self.active.writer.writerow({key: sample.get(key, "") for key in TELEMETRY_FIELDS})
        self.active.file_handle.flush()

    def finish_test(self, summary: dict) -> Path | None:
        if self.active is None:
            return None
        folder = self.active.folder
        (folder / "summary.json").write_text(
            json.dumps(summary, indent=2, allow_nan=True),
            encoding="utf-8",
        )
        self.close_test()
        return folder

    def close_test(self) -> None:
        if self.active is not None:
            try:
                self.active.file_handle.close()
            except Exception:
                pass
        self.active = None
