from __future__ import annotations

import argparse
import time

from protocol import format_command, parse_line


def main() -> None:
    parser = argparse.ArgumentParser(description="Passive MKS suite smoke test. Never enables the motor.")
    parser.add_argument("--port", required=True)
    parser.add_argument("--seconds", type=float, default=10.0)
    args = parser.parse_args()

    try:
        import serial
    except ImportError as exc:
        raise SystemExit("pyserial is missing. Run 00_INSTALL.bat first.") from exc

    command_id = 1
    frames = 0
    bad = 0
    first_ms = None
    last_ms = None
    stage = "UNKNOWN"
    states: set[str] = set()

    with serial.Serial(args.port, 115200, timeout=0.2, write_timeout=0.5) as ser:
        time.sleep(0.5)
        for verb in ("HELLO", "STATUS", "START_TELEM"):
            ser.write(format_command(command_id, verb).encode())
            command_id += 1
        deadline = time.monotonic() + args.seconds
        next_ping = 0.0
        while time.monotonic() < deadline:
            if time.monotonic() >= next_ping:
                ser.write(format_command(command_id, "PING").encode())
                command_id += 1
                next_ping = time.monotonic() + 0.25
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode(errors="replace").strip()
            try:
                kind, payload = parse_line(line)
            except Exception:
                bad += 1
                continue
            if kind == "HELLO":
                stage = payload["stage"]
            elif kind == "TEL":
                frames += 1
                stage = payload.stage
                states.add(payload.state)
                first_ms = payload.timestamp_ms if first_ms is None else first_ms
                last_ms = payload.timestamp_ms
        ser.write(format_command(command_id, "DISABLE").encode())
        command_id += 1
        ser.write(format_command(command_id, "STOP_TELEM").encode())

    duration = ((last_ms - first_ms) / 1000.0) if first_ms is not None and last_ms is not None and last_ms > first_ms else args.seconds
    rate = frames / duration if duration > 0 else 0.0
    print("=== MKS V1 passive smoke ===")
    print(f"Stage: {stage}")
    print(f"Frames: {frames}")
    print(f"Rate: {rate:.1f} Hz")
    print(f"States: {sorted(states)}")
    print(f"Bad lines: {bad}")
    print("Motor commands sent: NONE (only DISABLE at shutdown)")
    passed = frames >= max(10, int(args.seconds * 35)) and bad == 0
    print(f"RESULT: {'PASS' if passed else 'REVIEW'}")
    raise SystemExit(0 if passed else 2)


if __name__ == "__main__":
    main()
