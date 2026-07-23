from pc.protocol import build_command, parse_line

def test_voltage_command():
    line = build_command(3, "RUN_VOLTAGE", uq_v=0.5, duration_ms=1000)
    assert "name=RUN_VOLTAGE" in line
    assert "uq_v=0.5" in line

def test_current_sample():
    parsed = parse_line("SAMPLE,mode=CURRENT,command_unit=A,iq_target_user_a=0.2,iq_user_a=0.19")
    assert parsed is not None
    assert parsed.values["mode"] == "CURRENT"
    assert parsed.values["iq_user_a"] == 0.19
