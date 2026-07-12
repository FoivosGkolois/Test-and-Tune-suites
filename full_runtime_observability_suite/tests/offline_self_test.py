from __future__ import annotations

import tempfile
from pathlib import Path
import sys
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "host"))

from observer_runtime import EvidenceCollector


def main() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        master = Path(tmp) / "Thesis_master"
        (master / "diagnostic_logs").mkdir(parents=True)
        collector = EvidenceCollector(master)
        collector.record_raw("RX", "TELEM,1", classification="telemetry", gap_ms=10.0)
        collector.record_firmware_debug(
            {
                "stage": "LOOP_EXIT",
                "thigh_ok": 1,
                "shank_ok": 1,
                "as5600_ok": 1,
                "sensor_us": 1000,
                "wire1_restarts": 0,
                "wire1_recovery_attempts": 0,
            }
        )
        collector.record_pc_metric(
            {
                "gui_lag_ms": 5.0,
                "event_queue_depth": 0,
                "recorder_queue_depth": 0,
                "packet_rate_hz": 100.0,
                "telemetry_state": "HEALTHY",
                "recording_active": False,
            }
        )
        collector.detect_sensor_transitions(
            {
                "sample_index": 1,
                "imu_thigh_ready": True,
                "imu_shank_ready": True,
                "motor_encoder_ready": True,
                "knee_angle_ready": True,
                "motor_state": "DISABLED",
                "motor_driver_enable_request": False,
            }
        )
        collector.detect_sensor_transitions(
            {
                "sample_index": 2,
                "imu_thigh_ready": False,
                "imu_shank_ready": True,
                "motor_encoder_ready": True,
                "knee_angle_ready": False,
                "motor_state": "DISABLED",
                "motor_driver_enable_request": False,
            }
        )
        findings = collector.build_findings()
        assert any("State propagation conflict" in item["title"] for item in findings), findings
        zip_path = collector.finalize()
        assert zip_path.exists()
        assert list(zip_path.parent.iterdir()) == [zip_path]
        with zipfile.ZipFile(zip_path) as archive:
            names = set(archive.namelist())
            assert "evidence_report.txt" in names
            assert "summary.txt" in names
            assert "raw_serial.jsonl" in names
        print("OFFLINE_SELF_TEST_PASS")


if __name__ == "__main__":
    main()
