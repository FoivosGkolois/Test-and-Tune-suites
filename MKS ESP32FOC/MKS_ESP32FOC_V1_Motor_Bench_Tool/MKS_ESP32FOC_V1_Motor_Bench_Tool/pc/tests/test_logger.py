from pathlib import Path
from protocol import Telemetry
from session_logger import SessionLogger


def frame() -> Telemetry:
    return Telemetry("BENCH", 1, 20, "RUNNING", "TORQUE", "HOLD", True, True, True,
                     0.1, 5.7, 0.2, 0.1, 0.1, 0.1, 0.09, 0.0, 0.1, -0.1, 0.0,
                     0.004, 0.5, 12.0, -3.14, 3.14, "OK", "NONE", 100, 0.02)


def test_logger(tmp_path: Path) -> None:
    logger = SessionLogger(tmp_path, "DEMO", True)
    logger.telemetry(frame())
    directory = logger.session_dir
    logger.close()
    assert (directory / "telemetry.csv").exists()
    assert "RUNNING" in (directory / "telemetry.csv").read_text(encoding="utf-8")
