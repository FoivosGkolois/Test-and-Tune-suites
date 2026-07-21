from protocol import Telemetry, format_command, parse_line


def test_command_format() -> None:
    assert format_command(7, "set_mode", "TORQUE") == "CMD,7,SET_MODE,TORQUE\n"


def test_parse_telemetry() -> None:
    line = (
        "TEL,BENCH,1,20,RUNNING,TORQUE,HOLD,1,1,1,0.1,5.729578,0.2,0.1,0.1,"
        "0.1,0.095,0.001,0.1,-0.1,0.0,0.00475,0.5,12.0,-3.14,3.14,OK,NONE,110,0.02"
    )
    kind, value = parse_line(line)
    assert kind == "TEL"
    assert isinstance(value, Telemetry)
    assert value.running is True
    assert value.mode == "TORQUE"
    assert value.iq_command_A == 0.1


def test_parse_status() -> None:
    kind, status = parse_line("STATUS,BENCH,FOC_READY,0,0,1,TORQUE,HOLD,NONE,supply=12")
    assert kind == "STATUS"
    assert status["foc_ready"] is True
