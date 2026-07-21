from pathlib import Path
import sys

PC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PC))

from protocol import TEL_FIELDS, format_command, parse_line


def sample_tel() -> str:
    values = [
        "CHAIN", "12", "345", "READY_DISABLED", "READY_DISABLED",
        "TORQUE", "HOLD", "0", "0", "1", "1",
        "0.1", "5.729578", "0.2", "0.0", "0.0",
        "0.0", "0.01", "0.0", "0.0", "0.0", "0.0", "0.0005",
        "0.5", "12.0", "-3.14", "3.14", "ENCODER_OK", "NONE", "NONE",
        "5", "110", "0.0", "44",
    ]
    assert len(values) == len(TEL_FIELDS)
    return "TEL," + ",".join(values)


def test_parse_chain_telemetry() -> None:
    kind, frame = parse_line(sample_tel())
    assert kind == "TEL"
    assert frame.stage == "CHAIN"
    assert frame.calibrated is True
    assert frame.slave_ready is True
    assert frame.node_link_age_ms == 5
    assert frame.command_seq == 44


def test_reject_wrong_telemetry_width() -> None:
    try:
        parse_line("TEL,CHAIN,1")
    except ValueError as exc:
        assert "expected 35 fields" in str(exc)
    else:
        raise AssertionError("Malformed telemetry must fail")


def test_command_format() -> None:
    assert format_command(7, "set_mode", "TORQUE") == "CMD,7,SET_MODE,TORQUE\n"
