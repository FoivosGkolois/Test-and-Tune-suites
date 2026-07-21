import json
import sys
from pathlib import Path

PC_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PC_DIR))

from protocol import parse_line
from session_logger import SessionLogger


def test_logger_writes_session(tmp_path):
    logger = SessionLogger(tmp_path, "COM_TEST", demo=True)
    _, frame = parse_line("TEL,ENCODER,1,20,READY,0,0,1.0,0.0,100,OK,-1,-1,nan,nan,nan,nan,nan,0,NONE,0")
    logger.telemetry(frame)
    logger.event("test")
    session = logger.session_dir
    logger.close()
    assert (session / "telemetry.csv").exists()
    metadata = json.loads((session / "metadata.json").read_text())
    assert metadata["telemetry_rows"] == 1
