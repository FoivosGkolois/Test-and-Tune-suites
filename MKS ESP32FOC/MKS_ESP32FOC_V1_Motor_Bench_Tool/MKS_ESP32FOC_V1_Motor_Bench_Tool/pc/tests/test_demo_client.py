import time
from mks_motor_bench_gui import DemoClient
from protocol import format_command, parse_line


def drain(client: DemoClient) -> list[str]:
    lines: list[str] = []
    while not client.rx.empty():
        lines.append(client.rx.get())
    return lines


def test_demo_sequence_and_telemetry() -> None:
    client = DemoClient()
    try:
        client.write(format_command(1, "INIT_FOC"))
        client.write(format_command(2, "ARM"))
        client.write(format_command(3, "SET_MODE", "TORQUE"))
        client.write(format_command(4, "SET_PROFILE", "HOLD", 0.1, 0, 0, 0.2))
        client.write(format_command(5, "START_TEST"))
        time.sleep(0.06)
        lines = drain(client)
        telemetry = [parse_line(line)[1] for line in lines if line.startswith("TEL,")]
        assert telemetry
        assert any(frame.foc_ready for frame in telemetry)
        assert any(frame.armed for frame in telemetry)
    finally:
        client.close()
