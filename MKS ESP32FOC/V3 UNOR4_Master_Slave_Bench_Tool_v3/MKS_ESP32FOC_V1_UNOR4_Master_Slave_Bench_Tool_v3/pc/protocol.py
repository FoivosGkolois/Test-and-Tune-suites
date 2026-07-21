from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Any

TEL_FIELDS = (
    "stage", "sample_index", "timestamp_ms", "master_state", "slave_state",
    "mode", "profile", "armed", "running", "slave_ready", "calibrated",
    "angle_rad", "angle_deg", "velocity_rad_s", "user_target",
    "generated_target", "iq_command_A", "iq_measured_A", "id_A", "ia_A",
    "ib_A", "ic_A", "estimated_torque_Nm", "max_current_A",
    "max_velocity_rad_s", "min_position_rad", "max_position_rad", "encoder_health",
    "master_fault", "slave_fault", "node_link_age_ms", "slave_loop_us",
    "test_elapsed_s", "command_seq",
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
    master_state: str
    slave_state: str
    mode: str
    profile: str
    armed: bool
    running: bool
    slave_ready: bool
    calibrated: bool
    angle_rad: float
    angle_deg: float
    velocity_rad_s: float
    user_target: float
    generated_target: float
    iq_command_A: float
    iq_measured_A: float
    id_A: float
    ia_A: float
    ib_A: float
    ic_A: float
    estimated_torque_Nm: float
    max_current_A: float
    max_velocity_rad_s: float
    min_position_rad: float
    max_position_rad: float
    encoder_health: str
    master_fault: str
    slave_fault: str
    node_link_age_ms: int
    slave_loop_us: int
    test_elapsed_s: float
    command_seq: int

    @property
    def state(self) -> str:
        return self.master_state

    @property
    def fault(self) -> str:
        if self.master_fault != "NONE":
            return self.master_fault
        return self.slave_fault

    @property
    def foc_ready(self) -> bool:
        return self.slave_ready

    @property
    def loop_us(self) -> int:
        return self.slave_loop_us

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def parse_line(line: str) -> tuple[str, Any]:
    line = line.strip()
    if not line:
        return "EMPTY", None
    parts = line.split(",")
    kind = parts[0]
    if kind == "TEL":
        if len(parts) != 35:
            raise ValueError(f"TEL expected 35 fields, got {len(parts)}: {line}")
        return "TEL", Telemetry(
            stage=parts[1], sample_index=int(parts[2]), timestamp_ms=int(parts[3]),
            master_state=parts[4], slave_state=parts[5], mode=parts[6], profile=parts[7],
            armed=parts[8] == "1", running=parts[9] == "1",
            slave_ready=parts[10] == "1", calibrated=parts[11] == "1",
            angle_rad=_float(parts[12]), angle_deg=_float(parts[13]),
            velocity_rad_s=_float(parts[14]), user_target=_float(parts[15]),
            generated_target=_float(parts[16]), iq_command_A=_float(parts[17]),
            iq_measured_A=_float(parts[18]), id_A=_float(parts[19]),
            ia_A=_float(parts[20]), ib_A=_float(parts[21]), ic_A=_float(parts[22]),
            estimated_torque_Nm=_float(parts[23]), max_current_A=_float(parts[24]),
            max_velocity_rad_s=_float(parts[25]), min_position_rad=_float(parts[26]),
            max_position_rad=_float(parts[27]), encoder_health=parts[28],
            master_fault=parts[29], slave_fault=parts[30],
            node_link_age_ms=int(parts[31]), slave_loop_us=int(parts[32]),
            test_elapsed_s=_float(parts[33]), command_seq=int(parts[34]),
        )
    if kind == "HELLO":
        if len(parts) < 6:
            raise ValueError(f"Malformed HELLO: {line}")
        return "HELLO", {
            "product": parts[1], "stage": parts[2], "version": parts[3],
            "baud": int(parts[4]), "capabilities": parts[5], "raw": line,
        }
    if kind == "STATUS":
        if len(parts) < 12:
            raise ValueError(f"Malformed STATUS: {line}")
        return "STATUS", {
            "stage": parts[1], "state": parts[2], "armed": parts[3] == "1",
            "running": parts[4] == "1", "slave_ready": parts[5] == "1",
            "calibrated": parts[6] == "1", "mode": parts[7], "profile": parts[8],
            "master_fault": parts[9], "slave_fault": parts[10],
            "extra": ",".join(parts[11:]), "raw": line,
        }
    if kind == "CONFIG":
        return "CONFIG", parts[1:]
    if kind in {"ACK", "NACK", "EVENT"}:
        return kind, parts[1:]
    return "RAW", line


def format_command(command_id: int, verb: str, *args: object) -> str:
    clean_verb = verb.strip().upper()
    if not clean_verb or "," in clean_verb:
        raise ValueError("Invalid command verb")
    clean_args: list[str] = []
    for arg in args:
        text = str(arg).strip()
        if "," in text or "\n" in text or "\r" in text:
            raise ValueError("Command arguments cannot contain commas or newlines")
        clean_args.append(text)
    return ",".join(["CMD", str(int(command_id)), clean_verb, *clean_args]) + "\n"
