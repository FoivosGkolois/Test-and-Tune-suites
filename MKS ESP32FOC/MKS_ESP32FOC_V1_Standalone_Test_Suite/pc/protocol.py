from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Any

TEL_FIELDS = (
    "stage", "sample_index", "timestamp_ms", "state", "enabled", "foc_ready",
    "angle_rad", "velocity_rad_s", "raw_angle", "magnet", "adc_a_raw", "adc_b_raw",
    "ia_A", "ib_A", "ic_A", "iq_A", "id_A", "target", "fault", "loop_us",
)


def _float(value: str) -> float:
    try:
        return float(value)
    except ValueError:
        return math.nan


@dataclass(frozen=True)
class Telemetry:
    stage: str
    sample_index: int
    timestamp_ms: int
    state: str
    enabled: bool
    foc_ready: bool
    angle_rad: float
    velocity_rad_s: float
    raw_angle: int
    magnet: str
    adc_a_raw: int
    adc_b_raw: int
    ia_A: float
    ib_A: float
    ic_A: float
    iq_A: float
    id_A: float
    target: float
    fault: str
    loop_us: int

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def parse_line(line: str) -> tuple[str, Any]:
    line = line.strip()
    if not line:
        return "EMPTY", None
    parts = line.split(",")
    kind = parts[0]
    if kind == "TEL":
        if len(parts) != 21:
            raise ValueError(f"TEL expected 21 fields, got {len(parts)}: {line}")
        return "TEL", Telemetry(
            stage=parts[1],
            sample_index=int(parts[2]),
            timestamp_ms=int(parts[3]),
            state=parts[4],
            enabled=parts[5] == "1",
            foc_ready=parts[6] == "1",
            angle_rad=_float(parts[7]),
            velocity_rad_s=_float(parts[8]),
            raw_angle=int(parts[9]),
            magnet=parts[10],
            adc_a_raw=int(parts[11]),
            adc_b_raw=int(parts[12]),
            ia_A=_float(parts[13]),
            ib_A=_float(parts[14]),
            ic_A=_float(parts[15]),
            iq_A=_float(parts[16]),
            id_A=_float(parts[17]),
            target=_float(parts[18]),
            fault=parts[19],
            loop_us=int(parts[20]),
        )
    if kind == "HELLO":
        if len(parts) < 6:
            raise ValueError(f"Malformed HELLO: {line}")
        return "HELLO", {
            "product": parts[1], "stage": parts[2], "version": parts[3],
            "baud": int(parts[4]), "capabilities": parts[5], "raw": line,
        }
    if kind == "STATUS":
        if len(parts) < 6:
            raise ValueError(f"Malformed STATUS: {line}")
        return "STATUS", {
            "stage": parts[1], "state": parts[2], "enabled": parts[3] == "1",
            "foc_ready": parts[4] == "1", "fault": parts[5],
            "extra": ",".join(parts[6:]) if len(parts) > 6 else "", "raw": line,
        }
    if kind in {"ACK", "NACK", "EVENT"}:
        return kind, parts[1:]
    return "RAW", line


def format_command(command_id: int, verb: str, *args: object) -> str:
    clean_verb = verb.strip().upper()
    if not clean_verb or "," in clean_verb:
        raise ValueError("Invalid command verb")
    clean_args = []
    for arg in args:
        text = str(arg).strip()
        if "," in text or "\n" in text or "\r" in text:
            raise ValueError("Command arguments cannot contain commas or newlines")
        clean_args.append(text)
    fields = ["CMD", str(int(command_id)), clean_verb, *clean_args]
    return ",".join(fields) + "\n"
