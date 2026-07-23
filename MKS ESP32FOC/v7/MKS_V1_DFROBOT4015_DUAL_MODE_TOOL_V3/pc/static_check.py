from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
inos = list(ROOT.rglob("*.ino"))
assert len(inos) == 1
text = inos[0].read_text(encoding="utf-8")

required = [
    "TorqueControlType::voltage",
    "TorqueControlType::foc_current",
    "current_sense.getFOCCurrents(motor.electrical_angle)",
    "current_sense.skip_align = false",
    '"FOC_FAST"',
    '"COMM_SLOW"',
    "esp_timer_start_periodic",
    "ulTaskNotifyTake(pdTRUE, portMAX_DELAY)",
    "RUN_VOLTAGE",
    "RUN_VOLTAGE_BENCH",
    "RUN_CURRENT",
    "RUN_CURRENT_BENCH",
    "command_unit",
    "iq_target_user_a",
]
for item in required:
    assert item in text, item

foc_body = text[text.index("void focTask"):text.index("void focTimerCallback")]
assert "Serial." not in foc_body
assert "sendTelemetry" not in foc_body

comm_body = text[text.index("void communicationTask"):text.index("bool startRuntimeTasks")]
assert "motor." not in comm_body
assert "sensor." not in comm_body
assert "current_sense." not in comm_body

init_body = text[text.index("bool initializeFOC()"):text.index("void handlePreinitCommand")]
assert "startRuntimeTasks" not in init_body
assert "current_sense.getPhaseCurrents()" not in text
assert "axis_inductance" not in text
assert "phase_resistance" not in text
print("Firmware V3 architecture invariants: PASS")
