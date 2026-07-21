from pathlib import Path
import json
import sys

PC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PC))

from protocol import parse_line
from session_logger import SessionLogger
from test_protocol import sample_tel


def test_session_logger(tmp_path: Path) -> None:
    logger = SessionLogger(tmp_path, "DEMO", demo=True)
    _, frame = parse_line(sample_tel())
    logger.raw("RX", sample_tel())
    logger.event("test event")
    logger.telemetry(frame)
    session = logger.session_dir
    logger.close()
    assert (session / "telemetry.csv").read_text(encoding="utf-8").count("\n") == 2
    metadata = json.loads((session / "metadata.json").read_text(encoding="utf-8"))
    assert metadata["telemetry_rows"] == 1
    assert metadata["protocol_version"] == "3.0.0"
