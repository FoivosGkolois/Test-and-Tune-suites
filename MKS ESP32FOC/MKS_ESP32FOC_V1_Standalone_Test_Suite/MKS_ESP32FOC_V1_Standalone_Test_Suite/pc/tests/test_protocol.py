import math
import sys
from pathlib import Path

PC_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PC_DIR))

from protocol import format_command, parse_line


def test_parse_telemetry():
    line = "TEL,CURRENT_FOC,4,100,SAFE_IDLE,0,1,1.2,-0.3,800,OK,2048,2050,0.01,-0.01,0,0.02,0.001,0.1,NONE,120"
    kind, frame = parse_line(line)
    assert kind == "TEL"
    assert frame.stage == "CURRENT_FOC"
    assert frame.foc_ready is True
    assert frame.enabled is False
    assert frame.raw_angle == 800
    assert math.isclose(frame.iq_A, 0.02)


def test_parse_nan():
    line = "TEL,ENCODER,1,20,READY,0,0,nan,nan,100,OK,-1,-1,nan,nan,nan,nan,nan,0,NONE,0"
    _, frame = parse_line(line)
    assert math.isnan(frame.angle_rad)
    assert math.isnan(frame.ia_A)


def test_command_format():
    assert format_command(7, "set_target", 0.1) == "CMD,7,SET_TARGET,0.1\n"


def test_reject_bad_telemetry_length():
    try:
        parse_line("TEL,too,short")
    except ValueError:
        pass
    else:
        raise AssertionError("Expected ValueError")
