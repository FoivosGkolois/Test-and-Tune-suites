#!/usr/bin/env python3
"""Host runner for the standalone sensor stability rescue diagnostic."""

from __future__ import annotations

import argparse
import csv
import shutil
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, Iterable, List, Optional, TextIO

try:
    import serial
    from serial import SerialException
except ImportError:  # pragma: no cover - environment-specific
    serial = None

    class SerialException(Exception):
        pass

VALID_MODES = (
    "IMU_NO_RECOVERY",
    "AS5600_NO_RECOVERY",
    "BOTH_NO_RECOVERY",
    "PRODUCTION_RECOVERY",
)

EXPECTED_FIELDS = [
    "mode", "sample_index", "timestamp_us", "interval_us",
    "thigh_ok", "thigh_reason", "thigh_ax", "thigh_ay", "thigh_az",
    "thigh_gx", "thigh_gy", "thigh_gz", "thigh_failed_reads",
    "thigh_first_failure_us",
    "shank_ok", "shank_reason", "shank_ax", "shank_ay", "shank_az",
    "shank_gx", "shank_gy", "shank_gz", "shank_failed_reads",
    "shank_first_failure_us",
    "as5600_ok", "as5600_reason", "as5600_raw", "as5600_failed_reads",
    "as5600_first_failure_us",
]

TARGETS_BY_MODE = {
    "IMU_NO_RECOVERY": ("thigh", "shank"),
    "AS5600_NO_RECOVERY": ("as5600",),
    "BOTH_NO_RECOVERY": ("thigh", "shank", "as5600"),
    "PRODUCTION_RECOVERY": ("thigh", "shank", "as5600"),
}

DEFAULT_OUTPUT_ROOT = Path(
    r"C:\Users\phevo\Desktop\Thesis_master\diagnostic_logs"
)


@dataclass
class SensorStats:
    success_reads: int = 0
    failed_reads: int = 0
    first_failure_s: Optional[float] = None
    longest_failure_run: int = 0
    current_failure_run: int = 0
    transitions: int = 0
    previous_ok: Optional[bool] = None
    final_ok: Optional[bool] = None
    final_reason: str = "unused"

    def update(self, ok: bool, reason: str, elapsed_s: float) -> None:
        physical_success = ok and reason == "none"
        if physical_success:
            self.success_reads += 1
            self.current_failure_run = 0
        else:
            self.failed_reads += 1
            self.current_failure_run += 1
            self.longest_failure_run = max(
                self.longest_failure_run, self.current_failure_run
            )
            if self.first_failure_s is None:
                self.first_failure_s = elapsed_s

        if self.previous_ok is not None and self.previous_ok != physical_success:
            self.transitions += 1
        self.previous_ok = physical_success
        self.final_ok = physical_success
        self.final_reason = reason


@dataclass
class RunStats:
    mode: str
    valid_samples: int = 0
    malformed_sample_lines: int = 0
    missing_indices: int = 0
    non_monotonic_indices: int = 0
    first_index: Optional[int] = None
    last_index: Optional[int] = None
    first_timestamp_us: Optional[int] = None
    last_timestamp_us: Optional[int] = None
    serial_stopped: bool = False
    boot_identity: str = "not_seen"
    mode_ack: str = "not_seen"
    sensors: Dict[str, SensorStats] = field(
        default_factory=lambda: {
            "thigh": SensorStats(),
            "shank": SensorStats(),
            "as5600": SensorStats(),
        }
    )

    def update_index(self, index: int) -> None:
        if self.first_index is None:
            self.first_index = index
        if self.last_index is not None:
            if index <= self.last_index:
                self.non_monotonic_indices += 1
            elif index > self.last_index + 1:
                self.missing_indices += index - self.last_index - 1
        self.last_index = index

    @property
    def measured_rate_hz(self) -> float:
        if (
            self.valid_samples < 2
            or self.first_timestamp_us is None
            or self.last_timestamp_us is None
        ):
            return 0.0
        delta_s = (self.last_timestamp_us - self.first_timestamp_us) / 1_000_000.0
        if delta_s <= 0:
            return 0.0
        return (self.valid_samples - 1) / delta_s


def parse_kv_line(line: str, prefix: str) -> Dict[str, str]:
    if not line.startswith(prefix + ","):
        raise ValueError(f"expected {prefix} line")
    values: Dict[str, str] = {}
    for part in line.split(",")[1:]:
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        values[key.strip()] = value.strip()
    return values


def parse_sample(line: str) -> Dict[str, str]:
    values = parse_kv_line(line, "SAMPLE")
    missing = [field for field in EXPECTED_FIELDS if field not in values]
    if missing:
        raise ValueError(f"missing fields: {', '.join(missing)}")
    return values


def bool_from_sample(value: str) -> bool:
    return int(value) == 1


def open_serial(port: str, baud: int, timeout: float):
    if serial is None:
        raise RuntimeError(
            "pyserial is required. Install it with: python -m pip install pyserial"
        )
    try:
        return serial.Serial(
            port=port,
            baudrate=baud,
            timeout=timeout,
            write_timeout=2.0,
        )
    except SerialException as exc:
        raise RuntimeError(f"Could not open {port}: {exc}") from exc


def write_command(ser, command: str) -> None:
    ser.write((command + "\n").encode("ascii"))
    ser.flush()


def read_line(ser) -> Optional[str]:
    raw = ser.readline()
    if not raw:
        return None
    return raw.decode("utf-8", errors="replace").strip()


def wait_for_boot(ser, raw_log: TextIO, timeout_s: float) -> str:
    deadline = time.monotonic() + timeout_s
    next_hello = 0.0
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_hello:
            write_command(ser, "HELLO")
            next_hello = now + 1.0
        line = read_line(ser)
        if line is None:
            continue
        raw_log.write(line + "\n")
        raw_log.flush()
        if line.startswith("BOOT,name=SENSOR_STABILITY_RESCUE,"):
            return line
    raise TimeoutError("BOOT identity not received")


def wait_for_mode_ack(
    ser, raw_log: TextIO, mode: str, timeout_s: float
) -> str:
    write_command(ser, f"MODE,{mode}")
    expected = f"ACK,MODE,{mode}"
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        line = read_line(ser)
        if line is None:
            continue
        raw_log.write(line + "\n")
        raw_log.flush()
        if line.startswith(expected):
            return line
        if line.startswith("NACK,MODE"):
            raise RuntimeError(f"Firmware rejected mode: {line}")
    raise TimeoutError(f"Matching mode ACK not received for {mode}")


def update_stats(stats: RunStats, sample: Dict[str, str], elapsed_s: float) -> None:
    index = int(sample["sample_index"])
    timestamp_us = int(sample["timestamp_us"])
    stats.update_index(index)
    if stats.first_timestamp_us is None:
        stats.first_timestamp_us = timestamp_us
    stats.last_timestamp_us = timestamp_us
    stats.valid_samples += 1

    for sensor_name in TARGETS_BY_MODE[stats.mode]:
        ok = bool_from_sample(sample[f"{sensor_name}_ok"])
        reason = sample[f"{sensor_name}_reason"]
        stats.sensors[sensor_name].update(ok, reason, elapsed_s)


def run_acquisition(
    ser,
    raw_log: TextIO,
    csv_writer: csv.DictWriter,
    stats: RunStats,
    duration_s: float,
    sample_timeout_s: float,
) -> float:
    start = time.monotonic()
    end = start + duration_s
    last_sample_time = start
    first_sample_seen = False

    while time.monotonic() < end:
        line = read_line(ser)
        now = time.monotonic()
        if line is None:
            if first_sample_seen and now - last_sample_time > sample_timeout_s:
                stats.serial_stopped = True
                break
            continue

        raw_log.write(line + "\n")
        if not line.startswith("SAMPLE,"):
            continue

        try:
            sample = parse_sample(line)
            if sample["mode"] != stats.mode:
                raise ValueError(
                    f"sample mode {sample['mode']} does not match {stats.mode}"
                )
            csv_writer.writerow(sample)
            update_stats(stats, sample, now - start)
            raw_log.flush()
            first_sample_seen = True
            last_sample_time = now
        except (ValueError, KeyError) as exc:
            stats.malformed_sample_lines += 1
            raw_log.write(f"HOST_PARSE_ERROR,{exc}\n")
            raw_log.flush()

    return time.monotonic() - start


def format_optional(value: Optional[float]) -> str:
    return "none" if value is None else f"{value:.6f}"


def determine_result(stats: RunStats) -> tuple[str, List[str]]:
    reasons: List[str] = []
    if stats.serial_stopped:
        reasons.append("serial acquisition stopped")
    if stats.valid_samples == 0:
        reasons.append("no valid samples")
    if stats.measured_rate_hz < 95.0:
        reasons.append(f"sample rate below 95 Hz ({stats.measured_rate_hz:.3f} Hz)")
    if stats.missing_indices:
        reasons.append(f"missing sample indices: {stats.missing_indices}")
    if stats.non_monotonic_indices:
        reasons.append(
            f"non-monotonic sample indices: {stats.non_monotonic_indices}"
        )
    if stats.malformed_sample_lines:
        reasons.append(f"malformed sample lines: {stats.malformed_sample_lines}")

    for sensor_name in TARGETS_BY_MODE[stats.mode]:
        sensor = stats.sensors[sensor_name]
        if sensor.failed_reads > 0:
            reasons.append(
                f"{sensor_name} failed reads: {sensor.failed_reads}, "
                f"first={format_optional(sensor.first_failure_s)} s, "
                f"longest_run={sensor.longest_failure_run}"
            )

    return ("PASS" if not reasons else "FAIL", reasons)


def write_summary(
    path: Path,
    stats: RunStats,
    requested_duration_s: float,
    elapsed_s: float,
    result: str,
    reasons: Iterable[str],
) -> None:
    lines = [
        "SENSOR STABILITY RESCUE SUMMARY",
        "",
        f"selected_mode: {stats.mode}",
        f"boot_identity: {stats.boot_identity}",
        f"mode_ack: {stats.mode_ack}",
        f"requested_duration_s: {requested_duration_s:.3f}",
        f"actual_acquisition_duration_s: {elapsed_s:.3f}",
        f"valid_samples: {stats.valid_samples}",
        f"measured_sample_rate_hz: {stats.measured_rate_hz:.3f}",
        f"missing_sample_indices: {stats.missing_indices}",
        f"non_monotonic_sample_indices: {stats.non_monotonic_indices}",
        f"malformed_sample_lines: {stats.malformed_sample_lines}",
        f"serial_acquisition_stopped: {stats.serial_stopped}",
        "",
    ]

    for sensor_name in ("thigh", "shank", "as5600"):
        sensor = stats.sensors[sensor_name]
        used = sensor_name in TARGETS_BY_MODE[stats.mode]
        lines.extend(
            [
                f"[{sensor_name}]",
                f"targeted: {used}",
                f"successful_reads: {sensor.success_reads if used else 0}",
                f"failed_reads: {sensor.failed_reads if used else 0}",
                f"first_failure_s: {format_optional(sensor.first_failure_s) if used else 'unused'}",
                f"longest_consecutive_failure_run: {sensor.longest_failure_run if used else 0}",
                f"ok_transitions: {sensor.transitions if used else 0}",
                f"final_status: {sensor.final_ok if used else 'unused'}",
                f"final_reason: {sensor.final_reason if used else 'unused'}",
                "",
            ]
        )

    lines.append(f"RESULT: {result}")
    if reasons:
        lines.append("FAIL_REASONS:")
        lines.extend(f"- {reason}" for reason in reasons)
    else:
        lines.append("PASS_CRITERIA: all target reads succeeded, rate >= 95 Hz, indices continuous")

    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def create_output_dir(root: Path, mode: str) -> Path:
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    path = root / f"{timestamp}_sensor_stability_rescue_{mode.lower()}"
    path.mkdir(parents=True, exist_ok=False)
    return path


def create_run_zip(output_dir: Path) -> Path:
    return Path(shutil.make_archive(str(output_dir), "zip", root_dir=output_dir))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Standalone sensor stability isolation runner"
    )
    parser.add_argument("--port", required=True, help="Serial port, e.g. COM3")
    parser.add_argument("--mode", required=True, choices=VALID_MODES)
    parser.add_argument("--duration", required=True, type=float)
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument(
        "--output-root",
        type=Path,
        default=DEFAULT_OUTPUT_ROOT,
        help="Override diagnostic output root only when required",
    )
    parser.add_argument("--boot-timeout", type=float, default=15.0)
    parser.add_argument("--sample-timeout", type=float, default=3.0)
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.duration <= 0:
        raise SystemExit("--duration must be greater than zero")

    output_dir = create_output_dir(args.output_root, args.mode)
    raw_path = output_dir / "raw_serial.txt"
    csv_path = output_dir / "samples.csv"
    summary_path = output_dir / "summary.txt"

    stats = RunStats(mode=args.mode)
    elapsed_s = 0.0
    primary_error: Optional[str] = None
    ser = None

    try:
        with raw_path.open("w", encoding="utf-8", buffering=1) as raw_log, csv_path.open(
            "w", newline="", encoding="utf-8"
        ) as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=EXPECTED_FIELDS)
            writer.writeheader()

            ser = open_serial(args.port, args.baud, timeout=0.2)
            time.sleep(0.3)
            ser.reset_input_buffer()
            stats.boot_identity = wait_for_boot(ser, raw_log, args.boot_timeout)
            stats.mode_ack = wait_for_mode_ack(
                ser, raw_log, args.mode, args.boot_timeout
            )
            elapsed_s = run_acquisition(
                ser,
                raw_log,
                writer,
                stats,
                args.duration,
                args.sample_timeout,
            )
    except KeyboardInterrupt:
        primary_error = "interrupted by user"
    except Exception as exc:  # keep logs even on failure
        primary_error = f"{type(exc).__name__}: {exc}"
    finally:
        if ser is not None and ser.is_open:
            ser.close()

    result, reasons = determine_result(stats)
    if primary_error is not None:
        result = "FAIL"
        reasons.insert(0, primary_error)

    write_summary(
        summary_path, stats, args.duration, elapsed_s, result, reasons
    )
    zip_path = create_run_zip(output_dir)

    print("=== Sensor Stability Rescue ===")
    print(f"Mode: {args.mode}")
    print(f"Result: {result}")
    print(f"Samples: {stats.valid_samples}")
    print(f"Rate: {stats.measured_rate_hz:.3f} Hz")
    print(f"Missing indices: {stats.missing_indices}")
    print(f"Non-monotonic indices: {stats.non_monotonic_indices}")
    for sensor_name in TARGETS_BY_MODE[args.mode]:
        sensor = stats.sensors[sensor_name]
        print(
            f"{sensor_name}: success={sensor.success_reads}, "
            f"fail={sensor.failed_reads}, first_fail_s={format_optional(sensor.first_failure_s)}, "
            f"longest_fail_run={sensor.longest_failure_run}, "
            f"final={sensor.final_ok}/{sensor.final_reason}"
        )
    if reasons:
        print("Reasons:")
        for reason in reasons:
            print(f"- {reason}")
    print(f"Output folder: {output_dir}")
    print(f"Diagnostic ZIP: {zip_path}")
    return 0 if result == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
