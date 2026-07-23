from __future__ import annotations
from dataclasses import dataclass, asdict
from pathlib import Path
import json

HARD_CURRENT_CEILING_A = 4.0

@dataclass
class ToolConfig:
    voltage_limit_v: float = 22.0
    alignment_voltage_v: float = 3.0
    foc_period_us: int = 250
    modulation: str = "SinePWM"

    link_dq: bool = True
    p_q: float = 10.0
    i_q: float = 2.0
    tf_q_s: float = 0.002
    p_d: float = 10.0
    i_d: float = 2.0
    tf_d_s: float = 0.002

    voltage_uq_v: float = 0.50
    voltage_duration_s: float = 1.5
    voltage_slew_v_s: float = 5.0
    voltage_bench_uq_v: float = 0.50
    voltage_bench_hold_s: float = 1.2
    voltage_bench_zero_s: float = 0.5

    effort: float = 0.20
    iq_limit_a: float = 0.50
    current_duration_s: float = 1.5
    current_slew_a_s: float = 2.0
    current_bench_a: float = 0.20
    current_bench_hold_s: float = 1.2
    current_bench_zero_s: float = 0.5

    command_sign: int = 1
    display_angle_sign: int = -1
    telemetry_ms: int = 50
    torque_constant_nm_per_a: float = 0.0

    def normalized(self) -> "ToolConfig":
        if self.link_dq:
            self.p_d = self.p_q
            self.i_d = self.i_q
            self.tf_d_s = self.tf_q_s
        return self

    def validate(self) -> None:
        self.normalized()
        checks = [
            (1.0 <= self.voltage_limit_v <= 22.0, "Voltage limit must be 1..22 V"),
            (0.5 <= self.alignment_voltage_v <= min(6.0, self.voltage_limit_v),
             "Alignment voltage must be 0.5..6 V and <= voltage limit"),
            (100 <= self.foc_period_us <= 2000, "FOC period must be 100..2000 us"),
            (self.modulation in {"SinePWM", "SpaceVectorPWM"}, "Unknown modulation"),
            (0.0 <= self.p_q <= 100.0 and 0.0 <= self.p_d <= 100.0, "P gains must be 0..100"),
            (0.0 <= self.i_q <= 20000.0 and 0.0 <= self.i_d <= 20000.0, "I gains must be 0..20000"),
            (0.00001 <= self.tf_q_s <= 0.05 and 0.00001 <= self.tf_d_s <= 0.05,
             "Current filters Tf must be 0.00001..0.05 s"),

            (0.05 <= abs(self.voltage_uq_v) <= self.voltage_limit_v, "Timed Uq must be within voltage limit"),
            (0.2 <= self.voltage_duration_s <= 120.0, "Voltage duration must be 0.2..120 s"),
            (0.01 <= self.voltage_slew_v_s <= 200.0, "Voltage slew must be 0.01..200 V/s"),
            (0.05 <= self.voltage_bench_uq_v <= self.voltage_limit_v, "Voltage bench Uq is out of range"),
            (0.2 <= self.voltage_bench_hold_s <= 120.0, "Voltage bench hold must be 0.2..120 s"),
            (0.0 <= self.voltage_bench_zero_s <= 120.0, "Voltage bench zero must be 0..120 s"),

            (-1.0 <= self.effort <= 1.0, "Effort must be -1..1"),
            (0.05 <= self.iq_limit_a <= HARD_CURRENT_CEILING_A, "Iq limit must be 0.05..4 A"),
            (0.2 <= self.current_duration_s <= 120.0, "Current duration must be 0.2..120 s"),
            (0.01 <= self.current_slew_a_s <= 200.0, "Current slew must be 0.01..200 A/s"),
            (0.05 <= self.current_bench_a <= HARD_CURRENT_CEILING_A, "Current bench must be 0.05..4 A"),
            (0.2 <= self.current_bench_hold_s <= 120.0, "Current bench hold must be 0.2..120 s"),
            (0.0 <= self.current_bench_zero_s <= 120.0, "Current bench zero must be 0..120 s"),

            (self.command_sign in (-1, 1), "Command sign must be -1 or +1"),
            (self.display_angle_sign in (-1, 1), "Display angle sign must be -1 or +1"),
            (50 <= self.telemetry_ms <= 1000, "Telemetry period must be 50..1000 ms"),
            (self.torque_constant_nm_per_a >= 0.0, "Torque constant cannot be negative"),
        ]
        for ok, message in checks:
            if not ok:
                raise ValueError(message)

    @property
    def modulation_code(self) -> int:
        return 1 if self.modulation == "SpaceVectorPWM" else 0

    def pi_values(self) -> dict[str, float]:
        self.normalized()
        return {
            "p_q": self.p_q,
            "i_q": self.i_q,
            "tf_q_s": self.tf_q_s,
            "p_d": self.p_d,
            "i_d": self.i_d,
            "tf_d_s": self.tf_d_s,
        }

    def common_values(self) -> dict[str, int]:
        return {
            "command_sign": self.command_sign,
            "display_angle_sign": self.display_angle_sign,
            "telemetry_ms": self.telemetry_ms,
        }

    def to_dict(self) -> dict:
        self.normalized()
        return asdict(self)

def load_config(path: Path) -> ToolConfig:
    if not path.exists():
        return ToolConfig()
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        allowed = ToolConfig.__dataclass_fields__.keys()
        cfg = ToolConfig(**{key: value for key, value in data.items() if key in allowed})
        cfg.validate()
        return cfg
    except Exception:
        return ToolConfig()

def save_config(path: Path, cfg: ToolConfig) -> None:
    cfg.validate()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(cfg.to_dict(), indent=2), encoding="utf-8")
