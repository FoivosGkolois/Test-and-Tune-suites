from pathlib import Path
import queue
import sys
import time

PC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PC))

from protocol import format_command, parse_line
from mks_master_slave_gui import DemoClient


def drain_until(client: DemoClient, wanted: str, timeout: float = 1.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            line = client.rx.get(timeout=0.05)
        except queue.Empty:
            continue
        kind, payload = parse_line(line)
        if kind == wanted:
            return payload
    raise AssertionError(f"Did not receive {wanted}")


def test_demo_chain_commission_arm_and_telemetry() -> None:
    client = DemoClient()
    try:
        drain_until(client, "HELLO")
        client.write(format_command(1, "CALIBRATE_MKS"))
        # ACK can be preceded by EVENT.
        end = time.monotonic() + 1.0
        saw_ack = False
        while time.monotonic() < end:
            line = client.rx.get(timeout=0.1)
            kind, payload = parse_line(line)
            if kind == "ACK" and payload[1] == "CALIBRATE_MKS":
                saw_ack = True
                break
        assert saw_ack
        client.write(format_command(2, "ARM"))
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            line = client.rx.get(timeout=0.1)
            kind, payload = parse_line(line)
            if kind == "ACK" and payload[1] == "ARM":
                break
        else:
            raise AssertionError("ARM ACK missing")
        frame = drain_until(client, "TEL")
        assert frame.calibrated
        assert frame.slave_ready
    finally:
        client.close()
