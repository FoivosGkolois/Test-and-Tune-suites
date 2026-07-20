#!/usr/bin/env python3
"""
Exoskeleton Motor Live Debug GUI

Purpose:
  - Reliable serial terminal for the GUI-ready Arduino sketch.
  - Motor init sequence: s -> i -> p.
  - Basic V/M diagnostic commands.
  - Controller parameter editing with human-readable labels.
  - Full Arduino log visible in the raw console.
  - Live plots in a separate window only; no CSV saving.

Requires:
  pip install pyserial matplotlib
"""

from __future__ import annotations

import csv
import datetime as dt
import json
import os
import statistics
from pathlib import Path
import zipfile
import queue
import sys
import threading
import time
import tkinter as tk
from dataclasses import dataclass
from tkinter import filedialog, messagebox, ttk

try:
    import serial  # type: ignore
    from serial.tools import list_ports  # type: ignore
except Exception:  # pragma: no cover
    serial = None
    list_ports = None


APP_TITLE = "MotorSuite V14.9.7 — Guided Search-Based Winch Characterization"
DEFAULT_BAUD = 115200
FIRMWARE_PULSE_MAX_Q_V = 4.00
RECOMMENDED_BENCH_Q_MAX_V = 2.00
FIRMWARE_CONTINUOUS_MAX_Q_V = 4.00
DEFAULT_DRUM_RADIUS_MM = 12.0

LOAD_CONDITION_LABELS: dict[str, str] = {
    "no_load": "No load (motor only)",
    "drum_only": "Drum only",
    "cable_no_load": "Drum + cable (no external load)",
    "dummy_load": "Dummy load / spring / weight",
    "bench_mechanism": "Full bench mechanism",
}
LOAD_CONDITION_REVERSE = {v: k for k, v in LOAD_CONDITION_LABELS.items()}

PLOT_CHANNELS: list[tuple[str, str, str]] = [
    ("angle_rad", "Encoder angle [rad]", "Absolute unwrapped AS5600 angle reported by firmware."),
    ("delta_rad", "Speed-test rotation Δθ [rad]", "Relative rotation during V speed characterization."),
    ("measured_delta_rad", "Move measured rotation Δθ [rad]", "Relative rotation achieved during M diagnostic move."),
    ("estimated_cable_delta_mm", "Estimated cable displacement [mm]", "Estimated cable displacement from motor angle and configured drum radius."),
    ("force_n", "Force sensor estimate [N]", "Optional calibrated analog force/tension estimate when force sensor is enabled."),
    ("force_peak_n", "Peak force estimate [N]", "Peak optional force/tension estimate captured during a diagnostic command."),
    ("desired_angle_rad", "Move desired angle [rad]", "Planned reference angle during M diagnostic move."),
    ("pos_error_rad", "Position error [rad]", "Desired angle minus measured angle; main tracking error."),
    ("raw_velocity_rad_s", "Raw velocity [rad/s]", "Instantaneous encoder velocity estimate from firmware."),
    ("filtered_velocity_rad_s", "Filtered velocity [rad/s]", "Smoothed velocity estimate used for diagnostics/logging."),
    ("avg_velocity_rad_s", "Average velocity [rad/s]", "Cumulative average velocity during V characterization."),
    ("desired_velocity_rad_s", "Desired velocity [rad/s]", "Planned velocity profile during M diagnostic move."),
    ("velocity_error_rad_s", "Velocity error [rad/s]", "Desired velocity minus filtered measured velocity."),
    ("q_cmd_v", "Applied q-axis voltage [V]", "Final voltage effort command sent to SimpleFOC motor.move()."),
    ("q_unsat_v", "Unsaturated q-axis voltage [V]", "Controller request before effort/output limiting."),
    ("progress_pct", "Motion progress [%]", "Achieved rotation as percentage of requested M command."),
    ("nFT", "Driver fault pin nFT", "DRV8313 fault indicator: 1=OK, 0=fault."),
]

DEFAULT_PLOT_SELECTION = {"delta_rad", "measured_delta_rad", "pos_error_rad", "q_cmd_v"}

# Stable run colors used both in the plot window and in the run visibility controls.
PLOT_COLORS = [
    "#4dabf7", "#ff922b", "#69db7c", "#f06595", "#b197fc",
    "#ffd43b", "#66d9e8", "#ffa8a8", "#c0eb75", "#e599f7",
]


def run_color(run_id: int) -> str:
    if run_id <= 0:
        return PLOT_COLORS[0]
    return PLOT_COLORS[(run_id - 1) % len(PLOT_COLORS)]


PLOT_PRESETS: dict[str, set[str]] = {
    # Presets intentionally group signals by physical meaning/test purpose.
    # set_plot_preset() filters these against channels that are actually available in live data.
    "No-force response": {"delta_rad", "estimated_cable_delta_mm", "avg_velocity_rad_s", "q_cmd_v"},
    "Winch motion diagnostic": {"desired_angle_rad", "measured_delta_rad", "estimated_cable_delta_mm", "pos_error_rad", "q_cmd_v", "progress_pct"},
    "Force/tension response": {"force_n", "force_peak_n", "estimated_cable_delta_mm", "q_cmd_v"},
    "Controller internals": {"pos_error_rad", "velocity_error_rad_s", "q_unsat_v", "q_cmd_v"},
}

SIMPLE_SEARCH_PROFILES: dict[str, dict[str, object]] = {
    # Search profiles define internal candidate sets for guided auto-tests.
    # They are not user-tuned sweeps. They reflect a staged bench characterization approach:
    # low-energy pulse search first, wider exploration only on explicit profile escalation.
    "Conservative": {
        "v_effort_v": 0.60,
        "v_duration_s": 0.35,
        "pulse_q_values_v": [0.20, 0.35, 0.50, 0.70, 0.90],
        "pulse_durations_ms": [10, 20, 30],
        "settle_ms": 180,
        "repeats": 4,
        "motion_threshold_rad": 0.005,
        "default_slew_v_per_s": 0.50,
    },
    "Standard": {
        "v_effort_v": 0.80,
        "v_duration_s": 0.40,
        "pulse_q_values_v": [0.20, 0.35, 0.50, 0.70, 0.90, 1.20, 1.50],
        "pulse_durations_ms": [10, 20, 30, 50],
        "settle_ms": 220,
        "repeats": 5,
        "motion_threshold_rad": 0.005,
        "default_slew_v_per_s": 0.50,
    },
    "Extended": {
        "v_effort_v": 1.00,
        "v_duration_s": 0.50,
        "pulse_q_values_v": [0.20, 0.35, 0.50, 0.70, 0.90, 1.20, 1.50, 2.00],
        "pulse_durations_ms": [10, 20, 30, 50, 75],
        "settle_ms": 250,
        "repeats": 5,
        "motion_threshold_rad": 0.005,
        "default_slew_v_per_s": 0.40,
    },
}


PARAM_SPECS: list[tuple[str, str]] = [
    ("p_kp", "Position Kp"),
    ("p_ki", "Position Ki"),
    ("p_kd", "Position Kd"),
    ("v_kp", "Velocity Kp"),
    ("v_ki", "Velocity Ki"),
    ("v_kd", "Velocity Kd"),
    ("pos_out", "Max Position Correction Voltage"),
    ("vel_out", "Max Velocity Correction Voltage"),
    ("pos_i_lim", "Position Integral Limit"),
    ("vel_i_lim", "Velocity Integral Limit"),
    ("pos_db", "Position Deadband"),
    ("vel_db", "Velocity Deadband"),
    ("pos_tau", "Position Derivative Filter Tau"),
    ("vel_tau", "Velocity Derivative Filter Tau"),
    ("ff_v", "Feedforward Voltage"),
    ("floor_v", "Drive Floor Voltage"),
    ("slew", "Q-command Slew Rate"),
    ("ctrl_sign", "Control Sign"),
]

PARAM_KEY_TO_NAME = dict(PARAM_SPECS)
PARAM_NAME_TO_KEY = {name: key for key, name in PARAM_SPECS}
PARAM_NAMES = [name for _key, name in PARAM_SPECS]

MOTOR_METRIC_FIELDS = [
    "session_id", "trial_id", "test_type", "sweep_name", "candidate_id", "command_sent",
    "result", "fault", "abort_reason", "timestamp", "tag", "run_id", "verdict",
    *PARAM_NAMES,
    "active_parameter_source", "firmware_begin_tag", "firmware_begin_direction",
    "firmware_begin_duration_s", "firmware_begin_effort_v", "firmware_begin_target_rad",
    "intended_position_limit_v", "firmware_pidPosOutLimitV", "requested_effort_limit_v",
    "requested_effort_v", "requested_q_v", "applied_q_v", "pulse_ms", "settle_ms", "repeat_index", "control_sign", "excitation_ratio",
    "q_cmd_v", "target_rad", "duration_s", "effort_v", "direction",
    "start_angle_rad", "final_angle_rad", "delta_rad", "abs_delta_rad", "avg_velocity_rad_s", "max_velocity_rad_s",
    "motion_detected", "first_motion_detected", "first_motion_time_ms", "direction_correct", "excessive_jump", "fault_detected", "fault_latched",
    "final_error_rad", "final_error_abs_rad", "achieved_pct", "overshoot_pct",
    "peak_progress_pct", "final_progress_pct", "settling_time_s", "max_q_cmd_v",
    "q_saturation_pct", "saturation_fraction_against_effective_limit",
    "oscillation_score", "time_to_first_motion_ms", "q_at_first_motion_v",
    "first_motion_direction_correct", "max_step_delta_rad_per_log", "jump_score",
    "direction_asymmetry_pct", "candidate_pair_verdict", "failure_reason", "score",
]

GUIDANCE_TEXT = """Voltage-Effort Characterization guidance

This tool is a staged diagnostic assistant for q-voltage actuator characterization. It is not a validated industrial autotuner, not a current controller, and not a final exoskeleton controller and it does not make human-attached safety claims. q_cmd_v is q-axis voltage effort, not measured torque/current.

1. V Benchmark
Purpose: basic motor-stack and sign validation.
Command family: V direct q-axis voltage speed characterization.
GUI parameters: V benchmark effort [V], V benchmark duration [s], V benchmark repeats.
Reveals: whether V 1 produces positive measured delta and V -1 produces negative measured delta.
Run when: first after connect/init, before all other automated tuning.
Do not run when: motor is mechanically attached to anything unsafe or free rotation is blocked.
Risk/caution: continuous voltage can produce rotation; keep duration/effort conservative.
Allows next stage if: both directions move with the expected sign and no fault.

2. Pulse Breakaway Sweep
Purpose: default low-effort characterization of small repeatable q-voltage pulses.
Command family: PB <direction> <pulse_ms> <q_v> <settle_ms> <repeats>.
GUI parameters: Pulse q [V] Start/Stop/Step, pulse duration [ms] Start/Stop/Step, settle time, repeats, motion threshold, max delta per pulse.
Reveals: whether short direct q-axis pulses can create small, repeatable steps in both directions.
Run when: V Benchmark sign validation has passed.
Do not run when: mechanism is attached to a human or cable path can release suddenly.
Risk/caution: even short pulses can cause sudden release if friction/stick-slip is present.
Allows next stage if: same pulse duration and q value produce repeatable controlled_step in both directions.

3. Continuous Q Effort Sweep (Advanced)
Purpose: coarse direct q-voltage characterization using longer V commands.
Command family: V direct q-axis voltage.
GUI parameters: Q effort [V] Start/Stop/Step, duration per direction, repeats per condition.
Reveals: rough excitation/sign/fault behavior under continuous effort.
Run when: you explicitly need a coarse direct-voltage diagnostic.
Do not run when: low-energy pulse characterization has not been reviewed or large motion is unsafe.
Risk/caution: higher energy than pulse sweep; can produce large motion or overshoot.
Allows next stage if: it supports, but does not replace, pulse breakaway evidence.

4. Deadband / Effort Sweep
Purpose: estimate minimum useful position-controller effort after pulse breakaway is known.
Command family: setup J/D/T/F/A/C/L plus M diagnostic moves.
GUI parameters: Effort [V] Start/Stop/Step, M target, M duration, repeats, excitation ratio threshold.
Reveals: whether conservative P-only M moves can overcome static friction/deadband in both directions.
Run when: Pulse Breakaway Sweep has found a bidirectional repeatable controlled_step region.
Do not run when: pulse stage failed, sign validation failed, or large stick-slip is present.
Risk/caution: still closed-loop position motion; candidates must be interpreted as voltage effort, not torque.
Allows next stage if: at least one bidirectional candidate passes with matching L and M effort.

5. M Baseline
Purpose: check gentle P-only tracking using one conservative target and effort.
Command family: M diagnostic moves.
GUI parameters: M target, M duration, max q, repeats.
Reveals: final progress, overshoot, jump behavior, saturation, and direction symmetry.
Run when: pulse breakaway and deadband characterization are acceptable.
Do not run when: pulse stage is inconsistent or excessive_jump occurred.
Risk/caution: closed-loop motion can still overshoot if parameters are too aggressive.
Allows next stage if: both directions pass with no fault/abort and controlled progress.

6. Gain Sweep
Purpose: evaluate conservative Position Kp candidates with repeated M moves.
Command family: J gain command followed by M moves.
GUI parameters: Position Kp Start/Stop/Step, M target, M duration, max q, repeats.
Reveals: which P-only gain gives lower error without overshoot/jump/saturation.
Run when: pulse breakaway and deadband characterization have passed.
Do not run when: Pulse Breakaway Sweep has not found a bidirectional controlled_step region.
Risk/caution: bad gains can create jump/overshoot; the GUI blocks this before characterization.
Allows next stage if: a candidate pair improves score without instability.

7. Feedforward / Floor / Slew Sweep
Purpose: evaluate motion-shaping values after baseline P-only behavior is acceptable.
Command family: F feedforward/floor, A slew, then M moves.
GUI parameters: Feedforward, drive floor, and Q-command slew Start/Stop/Step rows, M target, M duration, max q, repeats.
Reveals: whether small shaping terms improve response without jump, overshoot, or wrong-direction correction.
Run when: Gentle M Baseline has passed.
Do not run when: baseline tracking is unstable or breakaway is not repeatable.
Risk/caution: drive floor/feedforward can worsen overshoot if applied too early.
Allows next stage if: shaping improves score and keeps both directions stable.

8. Repeatability Validation
Purpose: repeat the selected setup to check consistency.
Command family: M diagnostic moves.
GUI parameters: selected profile/source, M target, M duration, max q, repeats.
Reveals: trial-to-trial variability, faults, drift, or inconsistent mechanics.
Run when: a conservative recommended candidate has been applied.
Do not run when: no candidate recommendation exists or earlier stages failed.
Risk/caution: repeated motion can heat electronics or reveal mechanical slack; monitor the bench.
Allows next stage if: repeated bidirectional results stay consistent with no fault/abort.
"""


@dataclass
class ParsedLine:
    tag: str
    values: dict[str, float | str]
    raw: str


def parse_key_value_line(line: str) -> ParsedLine | None:
    line = line.strip()
    if not line:
        return None
    parts = line.split(",")
    tag = parts[0].strip()
    values: dict[str, float | str] = {}
    for item in parts[1:]:
        if "=" not in item:
            continue
        key, val = item.split("=", 1)
        key = key.strip()
        val = val.strip()
        try:
            values[key] = float(val)
        except ValueError:
            values[key] = val
    return ParsedLine(tag=tag, values=values, raw=line)


class SerialClient:
    def __init__(self, on_bytes, on_status):
        self.on_bytes = on_bytes
        self.on_status = on_status
        self.ser = None
        self.thread: threading.Thread | None = None
        self.stop_event = threading.Event()
        self.rx_bytes = 0
        self.tx_bytes = 0

    def is_connected(self) -> bool:
        return self.ser is not None and getattr(self.ser, "is_open", False)

    def connect(self, port: str, baud: int, dtr_mode: str, rts_low: bool) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed. Run: pip install pyserial")
        self.disconnect()
        self.rx_bytes = 0
        self.tx_bytes = 0
        self.stop_event.clear()

        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0
        self.ser.write_timeout = 1
        self.ser.dsrdtr = False
        self.ser.rtscts = False
        self.ser.open()

        if rts_low:
            try:
                self.ser.setRTS(False)
            except Exception:
                pass

        # Different Arduino/USB CDC combinations behave differently.
        # The GUI makes this explicit rather than hiding it.
        if dtr_mode == "Reset pulse":
            self.ser.setDTR(False)
            time.sleep(0.15)
            self.ser.reset_input_buffer()
            self.ser.setDTR(True)
        elif dtr_mode == "DTR high":
            self.ser.setDTR(True)
        elif dtr_mode == "DTR low":
            self.ser.setDTR(False)
        # "Leave default" does nothing.

        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()
        self.on_status(f"Connected to {port} @ {baud}. DTR mode: {dtr_mode}. Waiting for GUI_READY or command response. Use B for one heartbeat.")

    def disconnect(self) -> None:
        self.stop_event.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=0.5)
        self.thread = None
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def _read_loop(self) -> None:
        assert self.ser is not None
        while not self.stop_event.is_set():
            try:
                n = self.ser.in_waiting
                data = self.ser.read(n if n else 1)
                if data:
                    self.rx_bytes += len(data)
                    self.on_bytes(data)
                else:
                    time.sleep(0.01)
            except Exception as exc:
                self.on_status(f"Serial read error: {exc}")
                break

    def send_line(self, line: str, line_ending: str = "LF") -> None:
        if not self.is_connected():
            raise RuntimeError("Not connected")
        line = line.strip()
        ending = "\n" if line_ending == "LF" else "\r\n"
        data = (line + ending).encode("ascii", errors="replace")
        assert self.ser is not None
        self.ser.write(data)
        try:
            self.ser.flush()
        except Exception:
            pass
        self.tx_bytes += len(data)


class MotorGui(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title(APP_TITLE)
        self.geometry("1280x900")
        self.minsize(980, 620)
        self.configure(bg="#101418")

        self.rx_queue: queue.Queue[bytes] = queue.Queue()
        self.status_queue: queue.Queue[str] = queue.Queue()
        self.serial_client = SerialClient(self.rx_queue.put, self.status_queue.put)
        self.decode_buffer = ""
        self.last_rx_total_when_command_sent = 0
        self.last_command_time = 0.0
        self.command_history: list[str] = []
        self.serial_event_log: list[str] = []

        self.parsed_rows: list[ParsedLine] = []
        self.speed_header: list[str] | None = None
        self.move_header: list[str] | None = None
        self.last_result_line = "No result yet."
        self.current_run_id = 0
        self.active_run_id = 0
        self.plot_window = None
        self.plot_figure = None
        self.plot_canvas = None
        self.plot_toolbar = None
        self.plot_update_pending = False
        self.last_plot_refresh_time = 0.0
        self.motion_active = False
        self.deferred_command_warned = False
        # Init is intentionally one-shot in normal workflow. Re-running SimpleFOC init
        # after a successful bring-up can put this hardware stack into a bad actuation state.
        self.init_attempted = False
        self.init_verified = False
        self.init_in_progress = False
        self.init_button = None
        self.init_state_dot = None
        self.init_state_label = None
        self.foundation_button = None
        self.controller_window = None
        self.plot_controls_frame = None
        self.run_visible_vars: dict[int, tk.BooleanVar] = {}
        self.run_metadata: dict[int, dict[str, str]] = {}
        self.plot_mode_var = tk.StringVar(value="overlay")
        self.plot_line_metadata = []
        self.hover_annotation = None
        self.plot_motion_cid = None
        self.automation_active = False
        self.automation_steps: list[tuple[str, str, int]] = []
        self.automation_name = ""
        self.metrics_rows: list[dict[str, str]] = []
        self.automation_session_id = ""
        self.automation_start_metric_index = 0
        self.automation_trial_counter = 0
        self.automation_active_params: dict[str, str] = {}
        self.pending_trial_context: dict[str, str] = {}
        self.latest_recommendation_text = ""
        self.recommended_candidate_available = False
        self.last_recommended_candidate_id = ""
        self.last_report_dir: Path | None = None
        self.foundation_v_passed = False
        self.sign_validated = False
        self.breakaway_characterized = False
        self.breakaway_plus_v: float | None = None
        self.breakaway_minus_v: float | None = None
        self.pulse_breakaway_passed = False
        self.pulse_breakaway_candidate = ""
        self.deadband_characterized = False
        self.gentle_m_passed = False
        self.gain_sweep_allowed = False
        self.repeatability_allowed = False
        self.status_dot = None
        self.status_label = None
        self.left_notebook = None
        self.results_notebook = None
        self.autotune_status_text = None
        self.applied_snapshot_text = None

        # Controller parameter values represent applied/active values as last confirmed
        # by Arduino responses or initialized GUI defaults. Draft edits live only inside
        # the controller editor window until Apply is pressed.
        # while the full editor lives in a separate window.
        self.p_kp_var = tk.StringVar(value="0.03")
        self.p_ki_var = tk.StringVar(value="0.00")
        self.p_kd_var = tk.StringVar(value="0.00")
        self.v_kp_var = tk.StringVar(value="0.00")
        self.v_ki_var = tk.StringVar(value="0.00")
        self.v_kd_var = tk.StringVar(value="0.00")
        self.pos_out_var = tk.StringVar(value="0.20")
        self.vel_out_var = tk.StringVar(value="0.00")
        self.pos_i_lim_var = tk.StringVar(value="0.00")
        self.vel_i_lim_var = tk.StringVar(value="0.00")
        self.pos_db_var = tk.StringVar(value="0.02")
        self.vel_db_var = tk.StringVar(value="0.00")
        self.pos_tau_var = tk.StringVar(value="0.00")
        self.vel_tau_var = tk.StringVar(value="0.00")
        self.ff_v_var = tk.StringVar(value="0.00")
        self.floor_v_var = tk.StringVar(value="0.00")
        self.slew_var = tk.StringVar(value="0.50")
        self.ctrl_sign_var = tk.StringVar(value="-1")
        self.supply_v_var = tk.StringVar(value="12.0")

        # Persist the last firmware-confirmed applied parameter set.
        # Startup loads it into the GUI fields for continuity, but does not send
        # anything to the motor automatically.
        self.parameter_state_dir = Path(__file__).resolve().parent / "motor_tuning_state"
        self.last_applied_parameters_path = self.parameter_state_dir / "last_applied_parameters.json"
        self.parameter_profiles_dir = Path(__file__).resolve().parent / "motor_parameter_profiles"
        self.loaded_parameter_state_note = self._load_last_applied_parameters_on_startup()

        self._build_style()
        self._build_layout()
        self._install_simple_preview_watchers()
        self.after(150, self._update_simple_result_preview)
        self.after(180, self._configure_main_panes_initial)
        self.refresh_ports()
        self.after(30, self._poll_queues)
        self.after(300, self._poll_no_rx_warning)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    def _build_style(self) -> None:
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except Exception:
            pass

        self.bg = "#0b1117"
        self.panel_bg = "#111923"
        self.card_bg = "#15202b"
        self.field_bg = "#0f1720"
        self.text_fg = "#edf2f7"
        self.muted_fg = "#aeb9c6"
        self.warning_fg = "#ffd166"
        self.border = "#293544"
        self.accent_blue = "#1f6feb"
        self.accent_green = "#218838"
        self.accent_orange = "#d97706"
        self.accent_teal = "#0ca678"
        self.danger_red = "#a61e31"
        self.disabled_fg = "#697386"

        style.configure("TFrame", background=self.bg)
        style.configure("Panel.TFrame", background=self.panel_bg)
        style.configure("Card.TFrame", background=self.card_bg)
        style.configure("TLabelframe", background=self.bg, foreground=self.text_fg, bordercolor=self.border, relief="solid")
        style.configure("TLabelframe.Label", background=self.bg, foreground=self.text_fg, font=("Segoe UI", 10, "bold"))
        style.configure("TLabel", background=self.bg, foreground=self.text_fg, font=("Segoe UI", 9))
        style.configure("Panel.TLabel", background=self.panel_bg, foreground=self.text_fg, font=("Segoe UI", 9))
        style.configure("Card.TLabel", background=self.card_bg, foreground=self.text_fg, font=("Segoe UI", 9))
        style.configure("Muted.TLabel", background=self.bg, foreground=self.muted_fg, font=("Segoe UI", 9))
        style.configure("MutedPanel.TLabel", background=self.panel_bg, foreground=self.muted_fg, font=("Segoe UI", 8))
        style.configure("Warn.TLabel", background=self.bg, foreground=self.warning_fg)
        style.configure("InitOk.TLabel", background=self.bg, foreground="#51cf66", font=("Segoe UI", 9, "bold"))
        style.configure("InitUnknown.TLabel", background=self.bg, foreground="#ffd43b", font=("Segoe UI", 9, "bold"))
        style.configure("TButton", padding=(8, 5), font=("Segoe UI", 9), background="#202a36", foreground=self.text_fg, bordercolor="#3a4656")
        style.map("TButton", background=[("active", "#2a3544"), ("disabled", "#1a2028")], foreground=[("disabled", self.disabled_fg)])
        style.configure("Small.TButton", padding=(6, 3), font=("Segoe UI", 8), background="#202a36", foreground=self.text_fg)
        style.configure("Danger.TButton", foreground="#ffffff", background=self.danger_red, padding=(8, 5), font=("Segoe UI", 9, "bold"))
        style.map("Danger.TButton", background=[("active", "#c92a3e"), ("disabled", "#432028")])
        style.configure("Accent.TButton", foreground="#ffffff", background=self.accent_blue, padding=(10, 7), font=("Segoe UI", 10, "bold"))
        style.map("Accent.TButton", background=[("active", "#1d4ed8")])
        style.configure("TCheckbutton", background=self.bg, foreground=self.text_fg)
        style.configure("TNotebook", background=self.bg, borderwidth=0)
        style.configure("TNotebook.Tab", padding=(12, 6), background="#141c26", foreground=self.text_fg)
        style.map("TNotebook.Tab", background=[("selected", "#10233a"), ("active", "#182638")], foreground=[("selected", "#74c0fc")])
        style.configure("TCombobox", fieldbackground=self.field_bg, background=self.field_bg, foreground=self.text_fg, arrowcolor=self.text_fg)
    def _build_layout(self) -> None:
        self.columnconfigure(0, weight=1)
        self.rowconfigure(0, weight=1)

        root = ttk.Frame(self)
        root.grid(row=0, column=0, sticky="nsew", padx=8, pady=8)
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)

        self._build_top_toolbar(root)

        main = ttk.PanedWindow(root, orient=tk.HORIZONTAL)
        self.main_paned = main
        main.grid(row=1, column=0, sticky="nsew", pady=(8, 0))

        left_outer = ttk.Frame(main)
        right = ttk.Frame(main)
        main.add(left_outer, weight=3)
        main.add(right, weight=2)

        left_outer.rowconfigure(0, weight=1)
        left_outer.columnconfigure(0, weight=1)
        self.left_notebook = ttk.Notebook(left_outer)
        self.left_notebook.grid(row=0, column=0, sticky="nsew")

        guided_tab = ttk.Frame(self.left_notebook)
        auto_no_force_tab = ttk.Frame(self.left_notebook)
        auto_force_tab = ttk.Frame(self.left_notebook)
        self.left_notebook.add(guided_tab, text="Simple Workflow")
        self.left_notebook.add(auto_no_force_tab, text="Expert Tools — Motor Only")
        self.left_notebook.add(auto_force_tab, text="Expert Tools — Force/Tension")

        self._build_guided_actions_tab(guided_tab)
        self._build_autotune_tab(auto_no_force_tab)
        self._build_force_sensor_tab(auto_force_tab)
        self._build_results_tabs(right)

    def _entry(self, parent, default: str, width: int = 8) -> tk.Entry:
        e = tk.Entry(parent, width=width, bg="#0f1720", fg="#edf2f7", insertbackground="#edf2f7", relief="solid", bd=1)
        e.insert(0, default)
        return e

    def _colored_button(self, parent, text: str, command, bg: str, *, fg: str = "#ffffff", height: int = 1) -> tk.Button:
        """Use tk.Button for reliable color rendering across Tk themes.

        Wrap long labels dynamically so the button stays readable when the window is resized.
        """
        btn = tk.Button(
            parent,
            text=text,
            command=command,
            bg=bg,
            fg=fg,
            activebackground=bg,
            activeforeground=fg,
            relief="flat",
            borderwidth=0,
            padx=10,
            pady=8,
            height=height,
            font=("Segoe UI", 9, "bold"),
            cursor="hand2",
            justify="center",
            wraplength=220,
        )
        def _sync_wrap(event=None):
            try:
                width = max(140, btn.winfo_width() - 18)
                btn.configure(wraplength=width)
            except Exception:
                pass
        btn.bind("<Configure>", _sync_wrap)
        return btn

    def _configure_main_panes_initial(self) -> None:
        try:
            if not hasattr(self, "main_paned") or self.main_paned is None:
                return
            self.update_idletasks()
            total = max(1, self.main_paned.winfo_width())
            if total > 900:
                self.main_paned.sashpos(0, int(total * 0.54))
        except Exception:
            pass

    def _install_simple_preview_watchers(self) -> None:
        watched_vars = [
            getattr(self, "load_condition_display_var", None),
            getattr(self, "simple_search_profile_var", None),
            getattr(self, "drum_radius_mm_var", None),
            getattr(self, "motor_pole_pairs_var", None),
            getattr(self, "motor_phase_resistance_ohm_var", None),
            getattr(self, "motor_kv_rpm_per_v_var", None),
            getattr(self, "force_sensor_enabled_var", None),
            getattr(self, "force_zero_raw_var", None),
            getattr(self, "force_n_per_raw_var", None),
            getattr(self, "ctrl_sign_var", None),
        ]
        for var in watched_vars:
            try:
                if var is not None:
                    var.trace_add("write", lambda *_args: self._schedule_simple_result_preview())
            except Exception:
                pass
        for entry_name in ["supply_v_entry"]:
            try:
                entry = getattr(self, entry_name)
                entry.bind("<KeyRelease>", lambda _e: self._schedule_simple_result_preview(), add="+")
                entry.bind("<FocusOut>", lambda _e: self._sync_supply_var_from_entry() or self._schedule_simple_result_preview(), add="+")
            except Exception:
                pass

    def _sync_supply_var_from_entry(self):
        try:
            if hasattr(self, "supply_v_entry"):
                txt = self.supply_v_entry.get().strip()
                if txt:
                    self.supply_v_var.set(txt)
        except Exception:
            pass

    def _schedule_simple_result_preview(self) -> None:
        if getattr(self, "_simple_preview_after_id", None):
            try:
                self.after_cancel(self._simple_preview_after_id)
            except Exception:
                pass
        self._simple_preview_after_id = self.after(120, self._update_simple_result_preview)

    def _update_simple_result_preview(self) -> None:
        try:
            self._simple_preview_after_id = None
            if hasattr(self, "simple_status_text"):
                self.simple_status_text.delete("1.0", tk.END)
                self.simple_status_text.insert(tk.END, "Workflow: Apply setup + initialize → Run auto test → Export suggested parameters.\n\n")
                self.simple_status_text.insert(tk.END, self._suggested_parameters_text(include_header=True) + "\n")
        except Exception:
            pass


    def _show_tab_help(self, tab_kind: str) -> None:
        help_texts = {
            "guided": (
                "Simple Workflow help\n\n"
                "1. Setup: enter supply voltage, drum radius, mechanical setup, and motor values.\n"
                "2. Motor-only auto test: use this first when you do not have a force sensor. It finds useful q-voltage values automatically.\n"
                "3. Force-aware auto test: optional. Use only if a force sensor is connected and calibrated.\n"
                "4. Export suggested parameters: writes a short human-readable parameter list and a YAML file for your controller.\n\n"
                "Goal: obtain controller-ready values such as minimum useful q voltage, suggested max q voltage, drive floor, q slew rate, and control sign."
            ),
            "expert_no_force": (
                "Expert Tools — Motor Only\n\n"
                "Use this tab only when the simple workflow is not enough. It exposes individual bench tests for motor-only debugging: direct V response, pulse breakaway, continuous q response, gentle winch motion, and repeatability.\n\n"
                "Use it to investigate why the automatic search passed, failed, or gave suspicious results."
            ),
            "expert_force": (
                "Expert Tools — Force/Tension\n\n"
                "Use this tab only when a force sensor is connected. It exposes force-aware pulse, safe-max, and repeatability diagnostics.\n\n"
                "Goal: add force/tension observations on top of the normal q-voltage characterization, not to claim current or torque control."
            ),
        }
        messagebox.showinfo("Help me", help_texts.get(tab_kind, "No help available."))

    def copy_console_text(self) -> None:
        try:
            txt = self.console.get("1.0", "end-1c")
        except Exception:
            txt = ""
        self.clipboard_clear()
        self.clipboard_append(txt)
        self.update_idletasks()
        self._console_write("[GUI] Log copied to clipboard.\n")

    def _build_top_toolbar(self, parent) -> None:
        bar = ttk.Frame(parent, style="Panel.TFrame")
        bar.grid(row=0, column=0, sticky="ew")
        for c in range(12):
            bar.columnconfigure(c, weight=0)
        bar.columnconfigure(8, weight=1)

        ttk.Label(bar, text="Port:", style="Panel.TLabel").grid(row=0, column=0, sticky="w", padx=(8, 4), pady=6)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(bar, textvariable=self.port_var, width=11, state="readonly")
        self.port_combo.grid(row=0, column=1, sticky="ew", padx=4, pady=6)

        ttk.Label(bar, text="Baud:", style="Panel.TLabel").grid(row=0, column=2, sticky="w", padx=(12, 4), pady=6)
        self.baud_entry = self._entry(bar, str(DEFAULT_BAUD), 8)
        self.baud_entry.grid(row=0, column=3, sticky="ew", padx=4, pady=6)

        self.connect_btn = self._colored_button(bar, "Connect", self.toggle_connect, self.accent_green)
        self.connect_btn.grid(row=0, column=4, sticky="ew", padx=4, pady=6)
        ttk.Button(bar, text="Refresh", style="Small.TButton", command=self.refresh_ports).grid(row=0, column=5, sticky="ew", padx=4, pady=6)

        self.init_state_dot = tk.Label(bar, text="●", fg="#868e96", bg=self.panel_bg, font=("Segoe UI", 11, "bold"))
        self.init_state_dot.grid(row=0, column=6, sticky="e", padx=(12, 2), pady=6)
        self.init_state_label = ttk.Label(bar, text="Motor init: unknown", style="MutedPanel.TLabel")
        self.init_state_label.grid(row=0, column=7, sticky="w", padx=(2, 8), pady=6)

        self.command_entry = tk.Entry(bar, bg="#0f1720", fg="#edf2f7", insertbackground="#edf2f7", relief="solid", bd=1)
        self.command_entry.grid(row=0, column=8, sticky="ew", padx=(10, 4), pady=6)
        self.command_entry.insert(0, "")
        self.command_entry.bind("<Return>", lambda e: self.send_manual())
        ttk.Button(bar, text="Send", width=8, command=self.send_manual).grid(row=0, column=9, sticky="ew", padx=4, pady=6)

        self.status_dot = tk.Label(bar, text="●", fg="#e03131", bg=self.panel_bg, font=("Segoe UI", 11, "bold"))
        self.status_dot.grid(row=0, column=10, sticky="e", padx=(10, 2), pady=6)
        self.status_label = ttk.Label(bar, text="Not connected", style="MutedPanel.TLabel")
        self.status_label.grid(row=0, column=11, sticky="w", padx=(2, 8), pady=6)

        self.line_ending_var = tk.StringVar(value="LF")
        self.dtr_var = tk.StringVar(value="Reset pulse")
        self.rts_low_var = tk.BooleanVar(value=True)
        self.advanced_serial_visible = tk.BooleanVar(value=False)
        self.advanced_serial_button = ttk.Button(bar, text="Advanced serial/debug ▾", style="Small.TButton", command=lambda: self.advanced_serial_visible.set(not self.advanced_serial_visible.get()) or self._toggle_advanced_serial())
        self.advanced_serial_button.grid(row=0, column=12, sticky="e", padx=(4, 8), pady=6)

        self.advanced_serial_frame = ttk.Frame(parent, style="Panel.TFrame")
        for c in range(6):
            self.advanced_serial_frame.columnconfigure(c, weight=1)
        ttk.Label(self.advanced_serial_frame, text="Line ending", style="Panel.TLabel").grid(row=0, column=0, sticky="w", padx=6, pady=2)
        ttk.Combobox(self.advanced_serial_frame, textvariable=self.line_ending_var, values=["LF", "CRLF"], width=7, state="readonly").grid(row=0, column=1, sticky="w", padx=6, pady=2)
        ttk.Label(self.advanced_serial_frame, text="DTR", style="Panel.TLabel").grid(row=0, column=2, sticky="e", padx=6, pady=2)
        ttk.Combobox(self.advanced_serial_frame, textvariable=self.dtr_var, values=["Reset pulse", "DTR high", "DTR low", "Leave default"], width=13, state="readonly").grid(row=0, column=3, sticky="ew", padx=6, pady=2)
        ttk.Checkbutton(self.advanced_serial_frame, text="RTS low", variable=self.rts_low_var).grid(row=0, column=4, sticky="w", padx=6, pady=2)

        self.conn_status = ttk.Label(parent, text="Disconnected. Select port and connect.", style="Muted.TLabel")
        self.byte_status = ttk.Label(parent, text="RX 0 B / TX 0 B", style="Muted.TLabel")
        self._set_motor_init_indicator("unknown")
    def _toggle_advanced_serial(self) -> None:
        if getattr(self, "advanced_serial_visible", None) and self.advanced_serial_visible.get():
            self.advanced_serial_frame.grid(row=1, column=0, sticky="ew", padx=0, pady=(4, 0))
            try:
                self.advanced_serial_button.config(text="Advanced serial/debug ▴")
            except Exception:
                pass
        else:
            self.advanced_serial_frame.grid_remove()
            try:
                self.advanced_serial_button.config(text="Advanced serial/debug ▾")
            except Exception:
                pass

    def _section_card(self, parent, title: str, accent: str, row: int, *, columnspan: int = 2) -> tk.Frame:
        outer = tk.Frame(parent, bg=accent, bd=0)
        outer.grid(row=row, column=0, columnspan=columnspan, sticky="ew", padx=8, pady=7)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(0, weight=1)
        inner = tk.Frame(outer, bg=self.panel_bg, bd=0)
        inner.grid(row=0, column=0, sticky="ew", padx=1, pady=1)
        inner.columnconfigure(0, weight=1)
        tk.Label(inner, text=title, bg=self.panel_bg, fg=accent, font=("Segoe UI", 10, "bold")).grid(row=0, column=0, sticky="w", padx=9, pady=(7, 4))
        return inner

    def _build_guided_actions_tab(self, parent) -> None:
        self._ensure_characterization_context_vars()
        body = self._make_vertical_scrolled_frame(parent)
        body.columnconfigure(0, weight=1, uniform="guided")
        body.columnconfigure(1, weight=1, uniform="guided")

        header = tk.Frame(body, bg=self.bg)
        header.grid(row=0, column=0, columnspan=2, sticky="ew", padx=8, pady=(8, 6))
        header.columnconfigure(0, weight=1)
        ttk.Label(header, text="Guided BLDC Winch Characterization", font=("Segoe UI", 12, "bold")).grid(row=0, column=0, sticky="w")
        ttk.Button(header, text="Help me", style="Small.TButton", command=lambda: self._show_tab_help("guided")).grid(row=0, column=1, sticky="e", padx=(8,0))
        ttk.Label(
            header,
            text="Fast workflow for BLDC winch characterization. Enter only the essentials, run the guided search, then export suggested controller values. This tool estimates voltage-effort parameters; it does not prove current, torque, or human-use safety.",
            style="Muted.TLabel",
            wraplength=760,
        ).grid(row=1, column=0, sticky="w", pady=(3, 0))

        setup = ttk.LabelFrame(body, text="1. Setup")
        setup.grid(row=1, column=0, columnspan=2, sticky="ew", padx=8, pady=6)
        for c in range(8):
            setup.columnconfigure(c, weight=1, uniform="setup")

        ttk.Label(setup, text="Supply voltage [V]").grid(row=0, column=0, sticky="w", padx=6, pady=4)
        self.supply_v_entry = self._entry(setup, self.supply_v_var.get(), 8)
        self.supply_v_entry.grid(row=0, column=1, sticky="ew", padx=6, pady=4)

        ttk.Label(setup, text="Drum radius [mm]").grid(row=0, column=2, sticky="w", padx=6, pady=4)
        drum_entry = tk.Entry(setup, textvariable=self.drum_radius_mm_var, width=8, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg)
        drum_entry.grid(row=0, column=3, sticky="ew", padx=6, pady=4)

        ttk.Label(setup, text="Mechanical setup").grid(row=0, column=4, sticky="w", padx=6, pady=4)
        self.load_condition_combo = ttk.Combobox(
            setup,
            textvariable=self.load_condition_display_var,
            values=list(LOAD_CONDITION_REVERSE.keys()),
            width=24,
            state="readonly",
        )
        self.load_condition_combo.grid(row=0, column=5, columnspan=3, sticky="ew", padx=6, pady=4)

        ttk.Label(setup, text="Search depth").grid(row=1, column=0, sticky="w", padx=6, pady=4)
        ttk.Combobox(setup, textvariable=self.simple_search_profile_var, values=list(SIMPLE_SEARCH_PROFILES.keys()), width=14, state="readonly").grid(row=1, column=1, sticky="ew", padx=6, pady=4)
        ttk.Label(setup, text="The search profile controls how broadly the tool explores candidate pulses internally. You do not enter start/stop/step values here.", style="Muted.TLabel", wraplength=520).grid(row=1, column=2, columnspan=6, sticky="w", padx=6, pady=4)

        motor_card = tk.Frame(setup, bg=self.card_bg, highlightthickness=1, highlightbackground=self.border)
        motor_card.grid(row=2, column=0, columnspan=5, sticky="ew", padx=6, pady=(4, 6))
        for c in range(6):
            motor_card.columnconfigure(c, weight=1, uniform="motorcfg")
        tk.Label(motor_card, text="Motor parameters", bg=self.card_bg, fg=self.text_fg, font=("Segoe UI", 9, "bold")).grid(row=0, column=0, columnspan=6, sticky="w", padx=8, pady=(6, 2))
        tk.Label(motor_card, text="Pole pairs", bg=self.card_bg, fg=self.muted_fg).grid(row=1, column=0, sticky="w", padx=8, pady=(0,2))
        tk.Label(motor_card, text="Phase R [Ω]", bg=self.card_bg, fg=self.muted_fg).grid(row=1, column=2, sticky="w", padx=8, pady=(0,2))
        tk.Label(motor_card, text="KV [rpm/V]", bg=self.card_bg, fg=self.muted_fg).grid(row=1, column=4, sticky="w", padx=8, pady=(0,2))
        tk.Entry(motor_card, textvariable=self.motor_pole_pairs_var, width=6, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=2, column=0, columnspan=2, sticky="ew", padx=8, pady=(0,6))
        tk.Entry(motor_card, textvariable=self.motor_phase_resistance_ohm_var, width=8, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=2, column=2, columnspan=2, sticky="ew", padx=8, pady=(0,6))
        tk.Entry(motor_card, textvariable=self.motor_kv_rpm_per_v_var, width=8, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=2, column=4, columnspan=2, sticky="ew", padx=8, pady=(0,6))

        action_frame = tk.Frame(setup, bg=self.bg)
        action_frame.grid(row=2, column=5, columnspan=3, sticky="nsew", padx=6, pady=(4, 6))
        action_frame.columnconfigure(0, weight=1)
        action_frame.columnconfigure(1, weight=1)
        self._colored_button(action_frame, "Apply setup + initialize", self.apply_simple_setup_and_init, self.accent_blue, height=2).grid(row=0, column=0, sticky="nsew", padx=(0,6), pady=2)
        self._colored_button(action_frame, "STOP", lambda: self.send_command("0"), self.danger_red, height=2).grid(row=0, column=1, sticky="nsew", padx=(6,0), pady=2)

        ttk.Label(setup, text="Defaults match the DFRobot FIT1036 4015 / AS5600 setup. Change them only if your measured or configured motor values differ.", style="Muted.TLabel", wraplength=760).grid(row=3, column=0, columnspan=8, sticky="w", padx=6, pady=(2, 6))

        no_force = tk.Frame(body, bg=self.card_bg, highlightthickness=1, highlightbackground="#20c997")
        no_force.grid(row=2, column=0, sticky="nsew", padx=8, pady=6)
        no_force.columnconfigure(0, weight=1)
        tk.Label(no_force, text="2A. Find suggested values (motor only)", bg=self.card_bg, fg="#20c997", font=("Segoe UI", 11, "bold")).grid(row=0, column=0, sticky="w", padx=9, pady=(8, 3))
        tk.Label(no_force, text="Use this first. The tool checks motor direction, runs a low-energy pulse search, and estimates the minimum useful, maximum tested acceptable, and optimal q-voltage values.", bg=self.card_bg, fg=self.muted_fg, wraplength=360, justify="left").grid(row=1, column=0, sticky="ew", padx=9, pady=(0, 8))
        self._colored_button(no_force, "Run motor-only auto test", self.run_simple_no_force_characterization, "#20c997", height=2).grid(row=2, column=0, sticky="ew", padx=9, pady=(0, 9))

        force = tk.Frame(body, bg=self.card_bg, highlightthickness=1, highlightbackground="#4dabf7")
        force.grid(row=2, column=1, sticky="nsew", padx=8, pady=6)
        force.columnconfigure(0, weight=1)
        force.columnconfigure(1, weight=1)
        force.columnconfigure(2, weight=1)
        tk.Label(force, text="2B. Optional: add force / tension information", bg=self.card_bg, fg="#4dabf7", font=("Segoe UI", 11, "bold")).grid(row=0, column=0, columnspan=3, sticky="w", padx=9, pady=(8, 3))
        tk.Label(force, text="Use this only if a force sensor is connected. It runs the same search, while also logging estimated force peaks and force-aware notes.", bg=self.card_bg, fg=self.muted_fg, wraplength=360, justify="left").grid(row=1, column=0, columnspan=3, sticky="ew", padx=9, pady=(0, 6))
        ttk.Checkbutton(force, text="Force sensor enabled", variable=self.force_sensor_enabled_var).grid(row=2, column=0, sticky="w", padx=9, pady=3)
        ttk.Label(force, text="Sensor zero [raw]", style="Muted.TLabel").grid(row=2, column=1, sticky="e", padx=3, pady=3)
        tk.Entry(force, textvariable=self.force_zero_raw_var, width=7, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=2, column=2, sticky="ew", padx=3, pady=3)
        ttk.Label(force, text="Scale [N/raw]", style="Muted.TLabel").grid(row=3, column=1, sticky="e", padx=3, pady=3)
        tk.Entry(force, textvariable=self.force_n_per_raw_var, width=7, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=3, column=2, sticky="ew", padx=3, pady=3)
        self._colored_button(force, "Run force-aware auto test", self.run_simple_force_characterization, "#4dabf7", height=2).grid(row=4, column=0, columnspan=3, sticky="ew", padx=9, pady=(8, 9))

        export = ttk.LabelFrame(body, text="3. Export handoff to final controller")
        export.grid(row=3, column=0, columnspan=2, sticky="ew", padx=8, pady=6)
        export.columnconfigure(0, weight=1, uniform="exp")
        export.columnconfigure(1, weight=1, uniform="exp")
        self._colored_button(export, "Export suggested parameters", self.export_suggested_parameters, self.accent_blue, height=2).grid(row=0, column=0, sticky="ew", padx=6, pady=6)
        self._colored_button(export, "Copy suggested parameters", self.copy_suggested_parameters, "#334155", height=2).grid(row=0, column=1, sticky="ew", padx=6, pady=6)
        ttk.Label(export, text="Creates a simple suggested_parameters.txt plus suggested_parameters.yaml. These are the values to copy into the final exoskeleton configuration.", style="Muted.TLabel", wraplength=760).grid(row=1, column=0, columnspan=2, sticky="w", padx=6, pady=(0, 6))

        status = ttk.LabelFrame(body, text="Simple result preview")
        status.grid(row=4, column=0, columnspan=2, sticky="nsew", padx=8, pady=(6, 10))
        status.rowconfigure(0, weight=1)
        status.columnconfigure(0, weight=1)
        self.simple_status_text = tk.Text(status, height=14, bg="#050505", fg="#f5f5f5", wrap="word")
        self.simple_status_text.grid(row=0, column=0, sticky="nsew", padx=6, pady=6)
        self._make_text_copyable(self.simple_status_text)
        self.simple_status_text.insert(tk.END, "Workflow: Apply setup + initialize → Run auto test → Export suggested parameters.\n\n")
        self.simple_status_text.insert(tk.END, self._suggested_parameters_text(include_header=True) + "\n")

    def apply_simple_setup_and_init(self) -> None:
        """Apply minimal setup commands in a safe order, then start the existing init sequence."""
        self._ensure_characterization_context_vars()
        if self.init_attempted or self.init_verified:
            self._console_write("[GUI] Motor was already initialized/attempted. Not re-sending setup. Use Arduino reset/power-cycle before changing motor config.\n")
            return
        try:
            v = float(self.supply_v_entry.get().strip() if hasattr(self, "supply_v_entry") else self.supply_v_var.get().strip())
            pp = self._parse_positive_int(self.motor_pole_pairs_var.get(), "Motor pole pairs")
            phase_r = self._parse_positive_float(self.motor_phase_resistance_ohm_var.get(), "Motor phase resistance [ohm]")
            kv = self._parse_positive_float(self.motor_kv_rpm_per_v_var.get(), "Motor KV [rpm/V]")
            radius = self._parse_positive_float(self.drum_radius_mm_var.get(), "Drum radius [mm]")
        except ValueError as exc:
            self._show_validation_error("Invalid simple setup", exc)
            return
        if not (8.0 <= v <= 35.0):
            self._show_validation_error("Invalid supply voltage", ValueError("Supply voltage must be within 8.0–35.0 V."))
            return
        self.supply_v_var.set(f"{v:.2f}")
        self.drum_radius_mm_var.set(f"{radius:g}")
        self._sync_load_condition_id_from_display()
        self._summary_set(f"Applying setup: supply={v:.2f} V, pp={pp}, R={phase_r:g} ohm, KV={kv:g}, drum_radius={radius:g} mm.\n")
        self.send_command(f"U {v:.2f}")
        self.after(250, lambda: self.send_command(f"MC {pp} {phase_r:g} {kv:g}"))
        self.after(600, self.run_init_sequence)

    def _sync_load_condition_id_from_display(self) -> None:
        try:
            display = self.load_condition_display_var.get().strip()
            if display in LOAD_CONDITION_REVERSE:
                self.load_condition_var.set(LOAD_CONDITION_REVERSE[display])
        except Exception:
            pass

    def _load_condition_label(self, value: str) -> str:
        return LOAD_CONDITION_LABELS.get(value, value)

    def _guided_search_profile(self) -> dict[str, object]:
        self._ensure_characterization_context_vars()
        name = self.simple_search_profile_var.get() or "Conservative"
        profile = SIMPLE_SEARCH_PROFILES.get(name) or SIMPLE_SEARCH_PROFILES["Conservative"]
        # Return a shallow copy so test builders cannot mutate the global profile.
        return dict(profile, profile_name=name)

    def _simple_no_force_steps(self) -> list[dict[str, object]]:
        """Build guided no-force auto-search steps from the selected profile, not Advanced tab sweep fields."""
        profile = self._guided_search_profile()
        try:
            sec = float(profile["v_duration_s"])
            effort = float(profile["v_effort_v"])
            q_candidates = [float(v) for v in profile["pulse_q_values_v"]]
            pulse_candidates = [int(v) for v in profile["pulse_durations_ms"]]
            settle_ms = int(profile["settle_ms"])
            repeats = int(profile["repeats"])
            motion_threshold = float(profile["motion_threshold_rad"])
        except Exception as exc:
            self._show_validation_error("Invalid guided search profile", ValueError(str(exc)))
            return []
        q_candidates = [q for q in q_candidates if 0.0 < q <= FIRMWARE_PULSE_MAX_Q_V + 1e-9]
        if not q_candidates or not pulse_candidates:
            self._show_validation_error("Invalid guided search profile", ValueError("Search profile produced no valid q-voltage or pulse-duration candidates."))
            return []

        steps: list[dict[str, object]] = []
        profile_name = str(profile.get("profile_name", "Conservative"))
        v_delay = self._motion_delay_ms(f"{sec:g}")
        for direction in [1, -1]:
            steps.append(self._step(
                f"V {'+' if direction > 0 else '-'} sign sanity ({profile_name})",
                f"V {direction} {sec:g} {effort:g}",
                v_delay,
                test_type="V Benchmark",
                sweep_name="Guided Search Characterization",
                candidate_id=f"V {'+' if direction > 0 else '-'}",
                direction=str(direction),
                duration_s=f"{sec:g}",
                effort_v=f"{effort:g}",
                guided_search_logic="internal_profile_not_user_sweep",
                no_force_restrictions="none",
                **self._context_metadata(),
            ))
        q_values_text = ", ".join(f"{q:.3f}" for q in q_candidates)
        pulse_ms_text = ", ".join(str(ms) for ms in pulse_candidates)
        for pulse_ms in pulse_candidates:
            for q_v in q_candidates:
                for direction in [1, -1]:
                    delay_ms = repeats * (pulse_ms + settle_ms + 10) + 900
                    cid = f"pulse {pulse_ms} ms {q_v:.3f} V"
                    steps.append(self._step(
                        f"PB {'+' if direction > 0 else '-'} {pulse_ms} ms {q_v:.3f} V",
                        f"PB {direction} {pulse_ms} {q_v:.3f} {settle_ms} {repeats}",
                        delay_ms,
                        test_type="Pulse Breakaway Sweep",
                        sweep_name="Guided Search Characterization",
                        candidate_id=cid,
                        direction=str(direction),
                        pulse_ms=str(pulse_ms),
                        requested_q_v=f"{q_v:.3f}",
                        settle_ms=str(settle_ms),
                        repeats=str(repeats),
                        config_pulse_q_values_v=q_values_text,
                        config_pulse_durations_ms=pulse_ms_text,
                        config_pulse_motion_threshold_rad=f"{motion_threshold:g}",
                        guided_search_logic="min_acceptable_max_acceptable_optimal_search",
                        no_force_restrictions="none",
                        **self._context_metadata(),
                    ))
        return steps

    def run_simple_no_force_characterization(self) -> None:
        if not self.init_verified:
            if not messagebox.askyesno("Motor not confirmed initialized", "Motor init has not been confirmed by STATUS/INIT_END. Continue anyway?"):
                return
        self.set_plot_preset("No-force response", open_after=True)
        steps = self._simple_no_force_steps()
        if not steps:
            return
        self._start_automation("Simple No-Force Characterization", steps)

    def run_simple_force_characterization(self) -> None:
        if not self.force_sensor_enabled_var.get():
            if not messagebox.askyesno("Force sensor disabled", "Force sensor is disabled. This will run like no-force characterization but still export force fields as disabled. Continue?"):
                return
        self.set_plot_preset("Force/tension response", open_after=True)
        steps = self._force_setup_steps("Simple Force-Sensor Characterization") + self._simple_no_force_steps()
        if not steps:
            return
        self._start_automation("Simple Force-Sensor Characterization", steps)

    def _latest_relevant_rows(self) -> list[dict[str, str]]:
        rows = self._rows_for_current_automation()
        return rows if rows else list(self.metrics_rows)

    def _suggested_parameters_payload(self) -> dict[str, object]:
        self._ensure_characterization_context_vars()
        rows = self._latest_relevant_rows()
        if rows:
            # Ensure manually loaded/exported rows get the same GUI pulse verdict fields
            # normally added by _record_metric().
            for row in rows:
                if row.get("tag") == "PULSE_RESULT":
                    try:
                        self._add_gui_pulse_verdict_fields(row)
                    except Exception:
                        pass
            self._annotate_bidirectional_candidates(rows)
        acceptable = self._acceptable_bidirectional_pulse_candidates(rows)
        optimal = self._best_bidirectional_pulse_candidate(rows)
        min_acceptable = None
        max_tested_acceptable = None
        optimal_q = None
        optimal_pulse_ms = None
        median_delta_rad = None
        repeatability_score = None
        if acceptable:
            min_acceptable = min(float(c.get("requested_q_v", 0.0) or 0.0) for c in acceptable)
            max_tested_acceptable = max(float(c.get("requested_q_v", 0.0) or 0.0) for c in acceptable)
        if optimal:
            optimal_q = float(optimal.get("requested_q_v", 0.0) or 0.0)
            optimal_pulse_ms = int(optimal.get("pulse_ms", 0) or 0)
            median_delta_rad = self._float_or_none(optimal.get("mean_delta_rad"))
            repeatability_score = self._float_or_none(optimal.get("repeatability_score"))
        # In voltage mode this is a search result, not a proven force/torque limit.
        # For controller handoff, use the highest tested bidirectionally acceptable q-voltage as max.
        suggested_max = max_tested_acceptable
        drive_floor = min_acceptable if min_acceptable is not None else optimal_q
        profile = self._guided_search_profile()
        profile_slew = profile.get("default_slew_v_per_s", None)
        q_slew = profile_slew if profile_slew is not None else self.slew_var.get()
        radius = self._float_or_none(self.drum_radius_mm_var.get()) or DEFAULT_DRUM_RADIUS_MM
        cable_per_rad = radius
        cable_delta = median_delta_rad * radius if median_delta_rad is not None else None
        force_enabled = bool(self.force_sensor_enabled_var.get())
        force_peaks = [self._float_or_none(r.get("force_peak_n") or r.get("forcePeakN")) for r in rows]
        force_peaks = [v for v in force_peaks if v is not None]
        return {
            "tool_version": APP_TITLE,
            "control_mode": "simplefoc_torque_voltage",
            "current_sensing": False,
            "human_test_ready": False,
            "search_profile": self.simple_search_profile_var.get(),
            "load_condition": self._load_condition_label(self.load_condition_var.get()),
            "supply_voltage_V": self.supply_v_var.get(),
            "drum_radius_mm": radius,
            "cable_mm_per_motor_rad": cable_per_rad,
            "control_sign": self.ctrl_sign_var.get(),
            "min_acceptable_q_voltage_V": min_acceptable,
            "max_tested_acceptable_q_voltage_V": max_tested_acceptable,
            "optimal_q_voltage_V": optimal_q,
            "optimal_pulse_ms": optimal_pulse_ms,
            "min_useful_q_voltage_V": min_acceptable,
            "selected_pulse_ms": optimal_pulse_ms,
            "suggested_max_q_voltage_V": suggested_max,
            "drive_floor_q_voltage_V": drive_floor,
            "q_slew_rate_V_per_s": q_slew,
            "firmware_absolute_q_cap_V": FIRMWARE_CONTINUOUS_MAX_Q_V,
            "mean_controlled_step_delta_rad": median_delta_rad,
            "mean_controlled_step_cable_mm": cable_delta,
            "pulse_repeatability_score": repeatability_score,
            "acceptable_candidate_count": len(acceptable),
            "force_sensor_enabled": force_enabled,
            "force_peak_max_N": max(force_peaks) if force_peaks else None,
            "data_status": "acceptable_search_window_found" if acceptable else "insufficient_data_run_auto_test_first",
            "notes": [
                "q-voltage is an effort command, not measured torque/current/force.",
                "Max q voltage is the highest tested bidirectionally acceptable pulse candidate for this search profile, not a medical safety limit.",
                "Optimal q voltage is the lowest repeatably useful pulse impulse; use it for gentle initial commands.",
                "Values are valid only for the recorded load condition and mechanical setup.",
            ],
        }

    def _format_optional_number(self, value, unit: str = "", digits: int = 3) -> str:
        if value is None:
            return "not characterized"
        try:
            return f"{float(value):.{digits}f}{(' ' + unit) if unit else ''}"
        except Exception:
            return f"{value}{(' ' + unit) if unit else ''}"

    def _suggested_parameters_text(self, *, include_header: bool = True) -> str:
        data = self._suggested_parameters_payload()
        lines: list[str] = []
        if include_header:
            lines.append("Suggested parameters")
            lines.append("====================")
        lines.extend([
            f"Control mode: {data['control_mode']}",
            f"Current sensing: {str(data['current_sensing']).lower()}",
            f"Search profile: {data['search_profile']}",
            f"Load condition: {data['load_condition']}",
            f"Supply voltage: {data['supply_voltage_V']} Volt",
            f"Drum radius: {self._format_optional_number(data['drum_radius_mm'], 'mm')}",
            "",
            f"Min acceptable q voltage: {self._format_optional_number(data['min_acceptable_q_voltage_V'], 'Volt')}",
            f"Max q voltage: {self._format_optional_number(data['max_tested_acceptable_q_voltage_V'], 'Volt')}",
            f"Optimal q voltage: {self._format_optional_number(data['optimal_q_voltage_V'], 'Volt')}",
            f"Optimal pulse duration: {self._format_optional_number(data['optimal_pulse_ms'], 'ms', digits=0)}",
            f"Drive floor q voltage: {self._format_optional_number(data['drive_floor_q_voltage_V'], 'Volt')}",
            f"Q slew rate: {self._format_optional_number(data['q_slew_rate_V_per_s'], 'Volt/s')}",
            f"Control sign: {data['control_sign']}",
            "",
            f"Cable per motor rad: {self._format_optional_number(data['cable_mm_per_motor_rad'], 'mm/rad')}",
            f"Mean controlled step: {self._format_optional_number(data['mean_controlled_step_delta_rad'], 'rad')}",
            f"Mean cable step: {self._format_optional_number(data['mean_controlled_step_cable_mm'], 'mm')}",
            f"Pulse repeatability score: {self._format_optional_number(data['pulse_repeatability_score'], '')}",
            "",
            f"Force sensor enabled: {str(data['force_sensor_enabled']).lower()}",
            f"Max observed force peak: {self._format_optional_number(data['force_peak_max_N'], 'N')}",
            "",
            f"Human test ready: {str(data['human_test_ready']).lower()}",
            f"Data status: {data['data_status']}",
            "",
            "Notes:",
        ])
        lines.extend(f"- {note}" for note in data["notes"])
        return "\n".join(lines)

    def _suggested_parameters_yaml(self) -> str:
        data = self._suggested_parameters_payload()
        def value(v):
            if v is None:
                return "null"
            if isinstance(v, bool):
                return "true" if v else "false"
            if isinstance(v, (int, float)):
                return f"{v:.6g}" if isinstance(v, float) else str(v)
            return '"' + str(v).replace('"', '\\"') + '"'
        lines = ["suggested_parameters:"]
        for key, val in data.items():
            if key == "notes":
                lines.append("  notes:")
                for note in val:
                    lines.append(f"    - {value(note)}")
            else:
                lines.append(f"  {key}: {value(val)}")
        return "\n".join(lines) + "\n"

    def copy_suggested_parameters(self) -> None:
        text = self._suggested_parameters_text(include_header=True)
        self.clipboard_clear()
        self.clipboard_append(text)
        self.update_idletasks()
        self.latest_recommendation_text = text
        self._summary_set("Suggested parameters copied to clipboard.\n\n" + text + "\n")
        try:
            if hasattr(self, "simple_status_text"):
                self.simple_status_text.delete("1.0", tk.END)
                self.simple_status_text.insert(tk.END, text + "\n")
        except Exception:
            pass

    def export_suggested_parameters(self) -> None:
        stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        base = Path.cwd() / "motor_suggested_parameters"
        out_dir = base / f"suggested_{stamp}"
        out_dir.mkdir(parents=True, exist_ok=True)
        text = self._suggested_parameters_text(include_header=True)
        yaml_text = self._suggested_parameters_yaml()
        (out_dir / "suggested_parameters.txt").write_text(text + "\n", encoding="utf-8")
        (out_dir / "suggested_parameters.yaml").write_text(yaml_text, encoding="utf-8")
        if self.metrics_rows:
            self._write_metrics_csv(out_dir / "metrics.csv", self.metrics_rows)
        self.latest_recommendation_text = text
        msg = f"Suggested parameters exported to:\n{out_dir}\n\n{text}"
        self._summary_set(msg + "\n")
        self._console_write(f"[GUI] Suggested parameters exported: {out_dir}\n")
        try:
            if hasattr(self, "simple_status_text"):
                self.simple_status_text.delete("1.0", tk.END)
                self.simple_status_text.insert(tk.END, msg + "\n")
        except Exception:
            pass
        messagebox.showinfo("Export suggested parameters", f"Exported suggested_parameters.txt and suggested_parameters.yaml to:\n{out_dir}")

    def _ensure_characterization_context_vars(self) -> None:
        if hasattr(self, "load_condition_var"):
            return
        self.load_condition_var = tk.StringVar(value="no_load")
        self.load_condition_display_var = tk.StringVar(value=LOAD_CONDITION_LABELS["no_load"])
        self.simple_search_profile_var = tk.StringVar(value="Conservative")
        self.load_notes_var = tk.StringVar(value="bench only")
        self.drum_radius_mm_var = tk.StringVar(value=f"{DEFAULT_DRUM_RADIUS_MM:g}")
        # 0 disables the V/VA motor-angle abort. This is reasonable for pure no-load bench spin tests.
        # Use a positive value for cable/dummy-load tests where displacement bounds matter.
        self.max_speed_delta_abort_rad = tk.StringVar(value="0")
        self.motor_pole_pairs_var = tk.StringVar(value="11")
        self.motor_phase_resistance_ohm_var = tk.StringVar(value="7.2")
        self.motor_kv_rpm_per_v_var = tk.StringVar(value="61")
        self.force_sensor_enabled_var = tk.BooleanVar(value=False)
        self.force_zero_raw_var = tk.StringVar(value="0")
        self.force_n_per_raw_var = tk.StringVar(value="0.10")
        self.force_peak_abort_n_var = tk.StringVar(value="40.0")
        self.force_sample_note_var = tk.StringVar(value="not sampled")

    def _context_metadata(self) -> dict[str, str]:
        self._ensure_characterization_context_vars()
        radius = self.drum_radius_mm_var.get()
        return {
            "load_condition": self._load_condition_label(self.load_condition_var.get()),
            "load_notes": self.load_notes_var.get(),
            "guided_search_profile": self.simple_search_profile_var.get(),
            "drum_radius_mm": radius,
            "cable_mm_per_motor_rad": radius,
            "max_speed_delta_abort_rad": self.max_speed_delta_abort_rad.get(),
            "no_force_auto_restrictions": "none",
            "motor_pole_pairs": self.motor_pole_pairs_var.get(),
            "motor_phase_resistance_ohm": self.motor_phase_resistance_ohm_var.get(),
            "motor_kv_rpm_per_v": self.motor_kv_rpm_per_v_var.get(),
            "force_sensor_enabled": "1" if self.force_sensor_enabled_var.get() else "0",
            "force_zero_raw": self.force_zero_raw_var.get(),
            "force_n_per_raw": self.force_n_per_raw_var.get(),
            "force_peak_abort_n": self.force_peak_abort_n_var.get(),
        }

    def _build_context_card(self, body, row: int, *, force_visible: bool = False) -> None:
        self._ensure_characterization_context_vars()
        card = ttk.LabelFrame(body, text="Characterization context — saved with every automated result")
        card.grid(row=row, column=0, columnspan=2, sticky="ew", padx=8, pady=6)
        for c in range(6):
            card.columnconfigure(c, weight=1)
        ttk.Label(card, text="Load condition").grid(row=0, column=0, sticky="w", padx=6, pady=4)
        load_combo = ttk.Combobox(card, textvariable=self.load_condition_var, values=[
            "no_load_electrical_sanity", "drum_only", "cable_attached_no_load", "dummy_elastic_load", "dummy_weight_load", "bench_mechanism", "custom"
        ], width=24)
        load_combo.grid(row=0, column=1, sticky="ew", padx=6, pady=4)
        ttk.Label(card, text="Notes").grid(row=0, column=2, sticky="w", padx=6, pady=4)
        tk.Entry(card, textvariable=self.load_notes_var, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=0, column=3, columnspan=3, sticky="ew", padx=6, pady=4)
        ttk.Label(card, text="Drum radius [mm]").grid(row=1, column=0, sticky="w", padx=6, pady=4)
        tk.Entry(card, textvariable=self.drum_radius_mm_var, width=10, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=1, column=1, sticky="ew", padx=6, pady=4)
        if force_visible:
            ttk.Label(card, text="V Δ abort [rad, 0=off]").grid(row=1, column=2, sticky="w", padx=6, pady=4)
            tk.Entry(card, textvariable=self.max_speed_delta_abort_rad, width=10, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=1, column=3, sticky="ew", padx=6, pady=4)
        else:
            ttk.Label(card, text="No-force mode: no angle/force aborts are applied by auto-tests. Manual STOP, driver faults, and firmware electrical caps still apply.", style="Muted.TLabel", wraplength=460).grid(row=1, column=2, columnspan=4, sticky="w", padx=6, pady=4)
        ttk.Label(card, text="Motor pp / RΩ / KV").grid(row=2, column=0, sticky="w", padx=6, pady=4)
        tk.Entry(card, textvariable=self.motor_pole_pairs_var, width=7, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=2, column=1, sticky="ew", padx=6, pady=4)
        tk.Entry(card, textvariable=self.motor_phase_resistance_ohm_var, width=7, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=2, column=2, sticky="ew", padx=6, pady=4)
        tk.Entry(card, textvariable=self.motor_kv_rpm_per_v_var, width=7, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=2, column=3, sticky="ew", padx=6, pady=4)
        ttk.Button(card, text="Apply motor config", command=self.apply_motor_config).grid(row=2, column=4, sticky="ew", padx=6, pady=4)
        ttk.Label(card, text="Motor config and supply voltage must be applied before init. Cable mm/rad = drum radius. No-force auto-tests are unrestricted by angle/force aborts; force tab keeps optional aborts. Bench-characterization only; human_test_ready is always false.", style="Muted.TLabel", wraplength=720).grid(row=3, column=0, columnspan=6, sticky="w", padx=6, pady=(2,6))
        if force_visible:
            ttk.Checkbutton(card, text="Force sensor enabled", variable=self.force_sensor_enabled_var).grid(row=4, column=0, sticky="w", padx=6, pady=4)
            ttk.Label(card, text="Zero raw").grid(row=4, column=1, sticky="w", padx=6, pady=4)
            tk.Entry(card, textvariable=self.force_zero_raw_var, width=10, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=4, column=2, sticky="ew", padx=6, pady=4)
            ttk.Label(card, text="N/raw").grid(row=4, column=3, sticky="w", padx=6, pady=4)
            tk.Entry(card, textvariable=self.force_n_per_raw_var, width=10, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=4, column=4, sticky="ew", padx=6, pady=4)
            ttk.Label(card, text="Peak abort [N]").grid(row=5, column=1, sticky="w", padx=6, pady=4)
            tk.Entry(card, textvariable=self.force_peak_abort_n_var, width=10, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg).grid(row=5, column=2, sticky="ew", padx=6, pady=4)
            ttk.Button(card, text="Apply force config", command=self.apply_force_sensor_config).grid(row=5, column=3, sticky="ew", padx=6, pady=4)
            ttk.Button(card, text="Sample force", command=self.sample_force_sensor).grid(row=5, column=4, sticky="ew", padx=6, pady=4)
            ttk.Label(card, textvariable=self.force_sample_note_var, style="Muted.TLabel").grid(row=5, column=5, sticky="w", padx=6, pady=4)

    def _build_autotune_tab(self, parent) -> None:
        self._ensure_characterization_context_vars()
        parent.rowconfigure(0, weight=1)
        parent.columnconfigure(0, weight=1)
        body = self._make_vertical_scrolled_frame(parent)
        for c in range(2):
            body.columnconfigure(c, weight=1, uniform="auto")

        header = tk.Frame(body, bg=self.bg)
        header.grid(row=0, column=0, columnspan=2, sticky="ew", padx=8, pady=(8, 4))
        header.columnconfigure(0, weight=1)
        ttk.Label(header, text="Expert Tools — Motor Only", font=("Segoe UI", 11, "bold")).grid(row=0, column=0, sticky="w")
        ttk.Button(header, text="Help me", style="Small.TButton", command=lambda: self._show_tab_help("expert_no_force")).grid(row=0, column=1, sticky="e", padx=(8,0))
        ttk.Label(
            header,
            text="Use this tab only for deeper motor-only debugging. It exposes the individual bench tests behind the simple workflow. No angle or force aborts are used here.",
            style="Muted.TLabel",
            wraplength=640,
        ).grid(row=1, column=0, sticky="w", pady=(2, 0))

        # Visible configuration for every automated test button.
        self.auto_v_benchmark_effort = tk.StringVar(value="1.0")
        self.auto_v_benchmark_duration = tk.StringVar(value="0.35")
        self.auto_v_benchmark_repeats = tk.StringVar(value="1")

        # Sweep rows use Start / Stop / Step. Values are generated internally;
        # stop is rounded upward to the next reachable value based on step.
        self.pulse_q_start = tk.StringVar(value="0.20")
        self.pulse_q_stop = tk.StringVar(value="1.20")
        self.pulse_q_step = tk.StringVar(value="0.20")
        self.pulse_duration_start = tk.StringVar(value="10")
        self.pulse_duration_stop = tk.StringVar(value="50")
        self.pulse_duration_step = tk.StringVar(value="10")
        self.pulse_settle_ms = tk.StringVar(value="300")
        self.pulse_repeats = tk.StringVar(value="5")
        self.pulse_motion_threshold_rad = tk.StringVar(value="0.005")
        self.pulse_max_delta_rad = tk.StringVar(value="0.20")

        self.continuous_q_start = tk.StringVar(value="0.30")
        self.continuous_q_stop = tk.StringVar(value="1.50")
        self.continuous_q_step = tk.StringVar(value="0.30")
        self.continuous_q_duration = tk.StringVar(value="0.60")
        self.continuous_q_repeats = tk.StringVar(value="1")

        self.deadband_effort_start = tk.StringVar(value="0.40")
        self.deadband_effort_stop = tk.StringVar(value="1.60")
        self.deadband_effort_step = tk.StringVar(value="0.20")
        self.deadband_m_target = tk.StringVar(value="0.30")
        self.deadband_m_duration = tk.StringVar(value="8.0")
        self.deadband_repeats = tk.StringVar(value="1")
        self.excitation_ratio_threshold = tk.StringVar(value="0.75")

        self.m_baseline_target = tk.StringVar(value="0.30")
        self.m_baseline_duration = tk.StringVar(value="8.0")
        self.m_baseline_effort = tk.StringVar(value="1.00")
        self.m_baseline_repeats = tk.StringVar(value="1")

        self.gain_kp_start = tk.StringVar(value="0.03")
        self.gain_kp_stop = tk.StringVar(value="0.12")
        self.gain_kp_step = tk.StringVar(value="0.03")
        self.gain_m_target = tk.StringVar(value="0.30")
        self.gain_m_duration = tk.StringVar(value="8.0")
        self.gain_m_effort = tk.StringVar(value="1.00")
        self.gain_repeats = tk.StringVar(value="1")

        self.ff_start = tk.StringVar(value="0.00")
        self.ff_stop = tk.StringVar(value="0.30")
        self.ff_step = tk.StringVar(value="0.10")
        self.floor_start = tk.StringVar(value="0.00")
        self.floor_stop = tk.StringVar(value="0.40")
        self.floor_step = tk.StringVar(value="0.10")
        self.slew_start = tk.StringVar(value="0.50")
        self.slew_stop = tk.StringVar(value="2.00")
        self.slew_step = tk.StringVar(value="0.50")
        self.ff_m_target = tk.StringVar(value="0.30")
        self.ff_m_duration = tk.StringVar(value="8.0")
        self.ff_m_effort = tk.StringVar(value="1.00")
        self.ff_repeats = tk.StringVar(value="1")

        self.repeatability_profile_source = tk.StringVar(value="current applied parameters")
        self.repeat_m_target = tk.StringVar(value="0.30")
        self.repeat_m_duration = tk.StringVar(value="8.0")
        self.repeat_m_effort = tk.StringVar(value="1.00")
        self.repeat_repeats = tk.StringVar(value="5")

        self._build_context_card(body, 1, force_visible=False)

        # Core no-force workflow: unrestricted by angle/force aborts.
        self._test_config_card(
            body, 2, 0,
            "V Benchmark",
            "Plain V commands validate sign and basic motor/encoder path. No angle/force abort in no-force mode.",
            "#2f9e44",
            [("field", "Effort [V]", self.auto_v_benchmark_effort), ("field", "Duration [s]", self.auto_v_benchmark_duration), ("field", "Repeats", self.auto_v_benchmark_repeats)],
            self.run_auto_v_benchmark,
        )
        self._test_config_card(
            body, 2, 1,
            "Pulse Breakaway Sweep",
            "Primary no-force test: PB q-voltage pulses for first-motion/stick-slip. No max-delta restriction is applied in no-force mode.",
            "#20c997",
            [("sweep_float", "Pulse q [V]", self.pulse_q_start, self.pulse_q_stop, self.pulse_q_step, 20, "positive"), ("sweep_int", "Pulse duration [ms]", self.pulse_duration_start, self.pulse_duration_stop, self.pulse_duration_step, 20, "positive"), ("field", "Settle after pulse [ms]", self.pulse_settle_ms), ("field", "Repeats/condition", self.pulse_repeats), ("field", "Motion threshold [rad]", self.pulse_motion_threshold_rad)],
            self.run_auto_pulse_breakaway_sweep,
        )

        self._test_config_card(
            body, 3, 0,
            "Continuous Q Response Sweep (Advanced)",
            "Advanced plain V sweep. No angle/force abort in no-force mode; use only on a mechanically safe bench setup.",
            "#868e96",
            [("sweep_float", "Q effort [V]", self.continuous_q_start, self.continuous_q_stop, self.continuous_q_step, 50, "positive"), ("field", "Duration/direction [s]", self.continuous_q_duration), ("field", "Repeats/condition", self.continuous_q_repeats)],
            self.run_auto_q_effort_breakaway_sweep,
        )
        self._test_config_card(
            body, 3, 1,
            "Gentle Winch Motion Diagnostic",
            "Optional M diagnostic for small rewind/release/pre-tension moves. Not final assistance control and not PID tuning.",
            "#e67700",
            [("field", "M target [rad]", self.m_baseline_target), ("field", "M duration [s]", self.m_baseline_duration), ("field", "Max q [V]", self.m_baseline_effort), ("field", "Repeats", self.m_baseline_repeats)],
            self.run_auto_m_baseline,
        )

        self._test_config_card(
            body, 4, 0,
            "Repeatability",
            "Repeats the selected/applied setup after V/PB characterization. Thesis-useful evidence; not servo tuning.",
            "#1971c2",
            [("field", "Selected profile/source", self.repeatability_profile_source), ("field", "M target [rad]", self.repeat_m_target), ("field", "M duration [s]", self.repeat_m_duration), ("field", "Max q [V]", self.repeat_m_effort), ("field", "Repeats", self.repeat_repeats)],
            self.run_auto_repeatability,
        )
        ttk.Label(body, text="Removed from the no-force workflow: Deadband/Effort Sweep, Gain Sweep, FF/Floor/Slew Sweep, and visible PID editor. Those were servo-diagnostic distractions, not required for q-voltage characterization.", style="Muted.TLabel", wraplength=760).grid(row=4, column=1, sticky="nsew", padx=8, pady=6)

        actions = ttk.LabelFrame(body, text="Export / recommendation")
        actions.grid(row=5, column=0, columnspan=2, sticky="ew", padx=8, pady=6)
        for c in range(2):
            actions.columnconfigure(c, weight=1, uniform="export")
        ttk.Button(actions, text="Export troubleshooting bundle", command=self.export_tuning_report).grid(row=0, column=0, sticky="ew", padx=6, pady=6)
        ttk.Button(actions, text="Copy controller limits", command=self.copy_controller_limits_recommendation).grid(row=0, column=1, sticky="ew", padx=6, pady=6)

        status = ttk.LabelFrame(body, text="Automation status")
        status.grid(row=6, column=0, columnspan=2, sticky="nsew", padx=8, pady=(6, 10))
        status.rowconfigure(0, weight=1)
        status.columnconfigure(0, weight=1)
        self.autotune_status_text = tk.Text(status, height=10, bg="#050505", fg="#f5f5f5", wrap="word")
        self.autotune_status_text.grid(row=0, column=0, sticky="nsew", padx=6, pady=6)
        self._make_text_copyable(self.autotune_status_text)
        self.autotune_status_text.insert(tk.END, "No automation running. No-force workflow: V Benchmark → Pulse Breakaway → optional Continuous Q/M → Repeatability → export controller_limits.yaml. No angle/force abort restrictions are applied in this tab.\n")
        self.autotune_status_text.insert(tk.END, f"Parameter memory: {self.loaded_parameter_state_note}\n")

    def _test_config_card(self, parent, row: int, col: int, title: str, helper: str, accent: str, fields: list[tuple], command) -> None:
        card = tk.Frame(parent, bg=self.card_bg, highlightthickness=1, highlightbackground=accent)
        card.grid(row=row, column=col, sticky="nsew", padx=8, pady=6)
        card.columnconfigure(0, weight=0)
        for c in range(1, 4):
            card.columnconfigure(c, weight=1, uniform=f"{title}_sweep_cols")
        tk.Label(card, text=title, bg=self.card_bg, fg=accent, font=("Segoe UI", 10, "bold")).grid(row=0, column=0, columnspan=4, sticky="w", padx=8, pady=(7, 2))
        tk.Label(card, text=helper, bg=self.card_bg, fg=self.muted_fg, wraplength=390, justify="left", font=("Segoe UI", 8)).grid(row=1, column=0, columnspan=4, sticky="ew", padx=8, pady=(0, 5))
        current_row = 2
        sweep_header_written = False
        for field in fields:
            kind = field[0] if field else "field"
            if kind == "field":
                _kind, label, var = field
                tk.Label(card, text=label, bg=self.card_bg, fg=self.text_fg, font=("Segoe UI", 8)).grid(row=current_row, column=0, sticky="w", padx=8, pady=2)
                tk.Entry(card, textvariable=var, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg, relief="solid", bd=1, font=("Consolas", 9)).grid(row=current_row, column=1, columnspan=3, sticky="ew", padx=8, pady=2)
                current_row += 1
            elif kind in {"sweep_float", "sweep_int"}:
                _kind, label, start_var, stop_var, step_var, max_count, domain = field
                if not sweep_header_written:
                    for col, text in enumerate(["", "Start", "Stop", "Step"]):
                        tk.Label(card, text=text, bg=self.card_bg, fg=self.muted_fg, font=("Segoe UI", 8, "bold")).grid(row=current_row, column=col, sticky="ew", padx=8, pady=(4, 1))
                    current_row += 1
                    sweep_header_written = True
                tk.Label(card, text=label, bg=self.card_bg, fg=self.text_fg, font=("Segoe UI", 8)).grid(row=current_row, column=0, sticky="w", padx=8, pady=2)
                for col, var in enumerate([start_var, stop_var, step_var], start=1):
                    tk.Entry(card, textvariable=var, bg=self.field_bg, fg=self.text_fg, insertbackground=self.text_fg, relief="solid", bd=1, font=("Consolas", 9), width=7).grid(row=current_row, column=col, sticky="ew", padx=4, pady=2)
                current_row += 1
                preview = tk.Label(card, text="", bg=self.card_bg, fg=self.muted_fg, font=("Segoe UI", 7), anchor="w", justify="left")
                preview.grid(row=current_row, column=0, columnspan=4, sticky="ew", padx=8, pady=(0, 4))
                self._bind_sweep_preview(preview, label, start_var, stop_var, step_var, integer=(kind == "sweep_int"), max_count=int(max_count), domain=str(domain))
                current_row += 1
            else:
                raise ValueError(f"Unknown test config field kind: {kind}")
        count_label = tk.Label(card, text="", bg=self.card_bg, fg=self.muted_fg, font=("Segoe UI", 8), anchor="w")
        count_label.grid(row=current_row, column=0, columnspan=4, sticky="ew", padx=8, pady=(3, 1))
        self._bind_test_count_preview(count_label, title, fields)
        current_row += 1
        self._colored_button(card, f"Run {title}", command, accent).grid(row=current_row, column=0, columnspan=4, sticky="ew", padx=8, pady=(7, 8))

    def _bind_test_count_preview(self, label_widget: tk.Label, title: str, fields: list[tuple]) -> None:
        vars_to_trace: list[tk.StringVar] = []
        for field in fields:
            if not field:
                continue
            if field[0] == "field":
                vars_to_trace.append(field[2])
            elif field[0] in {"sweep_float", "sweep_int"}:
                vars_to_trace.extend([field[2], field[3], field[4]])
        def update_preview(*_args) -> None:
            try:
                label_widget.config(text=self._estimated_test_count_text(title), fg=self.muted_fg)
            except Exception as exc:
                label_widget.config(text=f"Estimated test count: invalid settings ({exc})", fg="#ff8787")
        for var in vars_to_trace:
            var.trace_add("write", update_preview)
        update_preview()

    def _estimated_test_count_text(self, title: str) -> str:
        if title == "V Benchmark":
            repeats = self._parse_positive_int(self.auto_v_benchmark_repeats.get(), "V Benchmark repeats")
            return f"Estimated test count: {2 * repeats} V moves"
        if title == "Pulse Breakaway Sweep":
            q_count = len(self._sweep_values_float(self.pulse_q_start, self.pulse_q_stop, self.pulse_q_step, "Pulse q [V]", max_count=20, domain="positive"))
            duration_count = len(self._sweep_values_int(self.pulse_duration_start, self.pulse_duration_stop, self.pulse_duration_step, "Pulse duration [ms]", max_count=20, domain="positive"))
            repeats = self._parse_positive_int(self.pulse_repeats.get(), "Repeats per condition")
            return f"Estimated test count: {2 * q_count * duration_count * repeats} pulses ({2 * q_count * duration_count} PB commands)"
        if title in {"Safe Max Voltage Search (Advanced)", "Continuous Q Response Sweep (Advanced)"}:
            q_count = len(self._sweep_values_float(self.continuous_q_start, self.continuous_q_stop, self.continuous_q_step, "Continuous Q effort [V]", max_count=50, domain="positive"))
            repeats = self._parse_positive_int(self.continuous_q_repeats.get(), "Repeats per condition")
            return f"Estimated test count: {2 * q_count * repeats} continuous V moves"
        if title == "Deadband / Effort Sweep":
            efforts = len(self._sweep_values_float(self.deadband_effort_start, self.deadband_effort_stop, self.deadband_effort_step, "Deadband Effort [V]", max_count=50, domain="positive"))
            repeats = self._parse_positive_int(self.deadband_repeats.get(), "Deadband repeats")
            return f"Estimated test count: {2 * efforts * repeats} M moves (+ setup commands)"
        if title == "Gentle Winch Motion Diagnostic":
            repeats = self._parse_positive_int(self.m_baseline_repeats.get(), "Gentle Winch repeats")
            return f"Estimated test count: {2 * repeats} M moves"
        if title in {"Gain Sweep", "Gain Sweep (Advanced)", "Gain Sweep (Advanced Servo Diagnostics)"}:
            gains = len(self._sweep_values_float(self.gain_kp_start, self.gain_kp_stop, self.gain_kp_step, "Position Kp", max_count=50, domain="positive"))
            repeats = self._parse_positive_int(self.gain_repeats.get(), "Gain Sweep repeats")
            return f"Estimated test count: {2 * gains * repeats} M moves"
        if title in {"Feedforward / Floor / Slew Sweep", "Feedforward / Floor / Slew Sweep (Advanced)"}:
            ff = len(self._sweep_values_float(self.ff_start, self.ff_stop, self.ff_step, "Feedforward [V]", max_count=50, domain="nonnegative"))
            floor = len(self._sweep_values_float(self.floor_start, self.floor_stop, self.floor_step, "Drive floor [V]", max_count=50, domain="nonnegative"))
            slew = len(self._sweep_values_float(self.slew_start, self.slew_stop, self.slew_step, "Q-command slew [V/s]", max_count=50, domain="positive"))
            repeats = self._parse_positive_int(self.ff_repeats.get(), "FF/Floor/Slew repeats")
            return f"Estimated test count: {2 * ff * floor * slew * repeats} M moves"
        if title == "Repeatability":
            repeats = self._parse_positive_int(self.repeat_repeats.get(), "Repeatability repeats")
            return f"Estimated test count: {2 * repeats} M moves"
        if title == "Force Sensor Pulse Characterization":
            q_count = len(self._sweep_values_float(self.pulse_q_start, self.pulse_q_stop, self.pulse_q_step, "Pulse q [V]", max_count=20, domain="positive"))
            duration_count = len(self._sweep_values_int(self.pulse_duration_start, self.pulse_duration_stop, self.pulse_duration_step, "Pulse duration [ms]", max_count=20, domain="positive"))
            repeats = self._parse_positive_int(self.pulse_repeats.get(), "Repeats per condition")
            return f"Estimated test count: {2 * q_count * duration_count * repeats} force-logged pulses (+ setup)"
        if title == "Force Sensor Safe Max Search":
            q_count = len(self._sweep_values_float(self.continuous_q_start, self.continuous_q_stop, self.continuous_q_step, "Q effort [V]", max_count=50, domain="positive"))
            repeats = self._parse_positive_int(self.continuous_q_repeats.get(), "Repeats per condition")
            return f"Estimated test count: {2 * q_count * repeats} force-logged VA moves (+ setup)"
        if title == "Force Sensor Repeatability":
            repeats = self._parse_positive_int(self.repeat_repeats.get(), "Force repeatability repeats")
            return f"Estimated test count: {2 * repeats} force-logged M moves (+ setup)"
        return "Estimated test count: unavailable"

    def _bind_sweep_preview(self, label_widget: tk.Label, label: str, start_var: tk.StringVar, stop_var: tk.StringVar, step_var: tk.StringVar, *, integer: bool, max_count: int, domain: str) -> None:
        def update_preview(*_args) -> None:
            try:
                values = self._generate_sweep_values(
                    start_var.get(),
                    stop_var.get(),
                    step_var.get(),
                    label,
                    integer=integer,
                    max_count=max_count,
                    domain=domain,
                )
                label_widget.config(text=self._format_generated_preview(values), fg=self.muted_fg)
            except Exception as exc:
                label_widget.config(text=f"Invalid sweep: {exc}", fg="#ff8787")
        for var in (start_var, stop_var, step_var):
            var.trace_add("write", update_preview)
        update_preview()

    def _format_generated_preview(self, values: list[float | int]) -> str:
        def fmt(v: float | int) -> str:
            if isinstance(v, int):
                return str(v)
            if abs(v) < 1.0:
                return f"{v:.3f}".rstrip("0").rstrip(".") if v != 0 else "0.000"
            return f"{v:g}"
        shown = [fmt(v) for v in values]
        if len(shown) > 8:
            preview = ", ".join(shown[:4]) + ", ... " + shown[-1]
            return f"Generated: {preview}    Count: {len(shown)}"
        return f"Generated: {', '.join(shown)}    Count: {len(shown)}"

    def _generate_sweep_values(
        self,
        start_text: str,
        stop_text: str,
        step_text: str,
        label: str,
        *,
        integer: bool = False,
        max_count: int = 50,
        domain: str = "positive",
    ) -> list[float | int]:
        try:
            start = float(str(start_text).strip())
            stop = float(str(stop_text).strip())
            step = float(str(step_text).strip())
        except Exception as exc:
            raise ValueError(f"{label}: Start, Stop, and Step must be numeric.") from exc
        if step <= 0:
            raise ValueError(f"{label}: Step must be > 0.")
        if stop < start:
            raise ValueError(f"{label}: Stop must be >= Start.")
        if domain == "positive" and start <= 0:
            raise ValueError(f"{label}: Start must be > 0.")
        if domain == "nonnegative" and start < 0:
            raise ValueError(f"{label}: Start must be >= 0.")
        if integer:
            for name, value in [("Start", start), ("Stop", stop), ("Step", step)]:
                if abs(value - round(value)) > 1e-9:
                    raise ValueError(f"{label}: {name} must be an integer value.")
        values: list[float | int] = []
        n = 0
        eps = max(abs(step) * 1e-9, 1e-12)
        while True:
            value = start + n * step
            if integer:
                out_value: float | int = int(round(value))
            else:
                out_value = round(value, 9)
            values.append(out_value)
            if len(values) > max_count:
                raise ValueError(f"{label}: generated {len(values)} values; limit is {max_count}.")
            if value >= stop - eps:
                break
            n += 1
        if not values:
            raise ValueError(f"{label}: generated value count must be >= 1.")
        return values

    def _sweep_values_float(self, start_var: tk.StringVar, stop_var: tk.StringVar, step_var: tk.StringVar, label: str, *, max_count: int = 50, domain: str = "positive") -> list[float]:
        return [float(v) for v in self._generate_sweep_values(start_var.get(), stop_var.get(), step_var.get(), label, integer=False, max_count=max_count, domain=domain)]

    def _sweep_values_int(self, start_var: tk.StringVar, stop_var: tk.StringVar, step_var: tk.StringVar, label: str, *, max_count: int = 20, domain: str = "positive") -> list[int]:
        return [int(v) for v in self._generate_sweep_values(start_var.get(), stop_var.get(), step_var.get(), label, integer=True, max_count=max_count, domain=domain)]

    def _sweep_definition_text(self, start_var: tk.StringVar, stop_var: tk.StringVar, step_var: tk.StringVar) -> str:
        return f"Start: {start_var.get()}, Stop: {stop_var.get()}, Step: {step_var.get()}"

    def _values_csv(self, values: list[float | int], *, decimals: int | None = None) -> str:
        out: list[str] = []
        for value in values:
            if isinstance(value, int):
                out.append(str(value))
            elif decimals is not None:
                out.append(f"{value:.{decimals}f}")
            else:
                out.append(f"{value:g}")
        return ", ".join(out)

    def _compact_field_row(self, parent, row: int, label: str, entry: tk.Entry) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", padx=6, pady=2)
        entry.grid(row=row, column=1, sticky="e", padx=6, pady=2)

    def _field_row(self, parent, row: int, label: str, entry: tk.Entry, help_text: str) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", padx=6, pady=2)
        entry.grid(row=row, column=1, sticky="w", padx=6, pady=2)
        ttk.Label(parent, text=help_text, style="Muted.TLabel", wraplength=260).grid(row=row, column=2, sticky="w", padx=6, pady=2)


    def _named_var_row(self, parent, row: int, items: list[tuple[str, tk.StringVar]]) -> None:
        for idx, (label, var) in enumerate(items):
            box = tk.Frame(parent, bg=self.card_bg)
            box.grid(row=row, column=idx, sticky="ew", padx=8, pady=(2, 8))
            box.columnconfigure(0, weight=1)
            tk.Label(box, text=label, bg=self.card_bg, fg=self.muted_fg, font=("Segoe UI", 8)).grid(row=0, column=0, sticky="w")
            tk.Entry(box, textvariable=var, bg="#0f1720", fg="#edf2f7", insertbackground="#edf2f7", font=("Consolas", 10)).grid(row=1, column=0, sticky="ew", pady=(2, 0))

    def _var_row(self, parent, row: int, label: str, *vars_: tk.StringVar) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", padx=6, pady=3)
        for idx, var in enumerate(vars_):
            e = tk.Entry(parent, textvariable=var, bg="#0f1720", fg="#edf2f7", insertbackground="#edf2f7")
            e.grid(row=row, column=1 + idx, sticky="ew", padx=4, pady=3)

    def _sweep_row(self, parent, row: int, label: str, start_var: tk.StringVar, end_var: tk.StringVar, step_var: tk.StringVar) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", padx=6, pady=3)
        for idx, (caption, var) in enumerate([("start", start_var), ("end", end_var), ("step", step_var)]):
            sub = ttk.Frame(parent)
            sub.grid(row=row, column=1 + 2 * idx, columnspan=2, sticky="ew", padx=4, pady=3)
            sub.columnconfigure(1, weight=1)
            ttk.Label(sub, text=caption, style="Muted.TLabel").grid(row=0, column=0, sticky="w", padx=(0, 3))
            tk.Entry(sub, textvariable=var, width=7, bg="#0f1720", fg="#edf2f7", insertbackground="#edf2f7").grid(row=0, column=1, sticky="ew")

    def _auto_button(self, parent, row: int, col: int, text: str, command, color: str) -> None:
        btn = self._colored_button(parent, text, command, color, height=2)
        btn.grid(row=row, column=col, sticky="ew", padx=6, pady=5)

    def _entry_var(self, parent, var: tk.StringVar, width: int = 8) -> tk.Entry:
        return tk.Entry(parent, textvariable=var, width=width, bg="#0f1720", fg="#edf2f7", insertbackground="#edf2f7")



    def _close_controller_parameter_window(self) -> None:
        """Close editor without applying draft edits. Applied values remain the source of truth."""
        if self.controller_window is not None:
            try:
                self.controller_window.destroy()
            except Exception:
                pass
        self.controller_window = None

    def open_controller_parameter_window(self) -> None:
        if self.controller_window is not None and tk.Toplevel.winfo_exists(self.controller_window):
            self.controller_window.lift()
            return

        win = tk.Toplevel(self)
        self.controller_window = win
        win.title("Advanced M/Winch Diagnostic Parameter Editor")
        win.geometry("1240x820")
        win.minsize(1040, 650)
        win.configure(bg=self.bg)
        win.protocol("WM_DELETE_WINDOW", self._close_controller_parameter_window)

        draft: dict[str, tk.StringVar] = {}
        for key, var in self._param_var_map().items():
            draft[key] = tk.StringVar(value=var.get())
        win._draft_param_vars = draft  # type: ignore[attr-defined]

        win.columnconfigure(0, weight=1)
        win.rowconfigure(1, weight=1)

        header = tk.Frame(win, bg=self.bg)
        header.grid(row=0, column=0, sticky="ew", padx=12, pady=(10, 6))
        header.columnconfigure(0, weight=1)
        tk.Label(header, text="Advanced M/Winch Diagnostic Parameter Editor", bg=self.bg, fg=self.text_fg, font=("Segoe UI", 18, "bold")).grid(row=0, column=0, sticky="w")
        tk.Label(
            header,
            text="Applied values are the active truth. Draft edits are temporary until Apply sends serial commands to Arduino.",
            bg=self.bg,
            fg=self.muted_fg,
            font=("Segoe UI", 9),
        ).grid(row=1, column=0, sticky="w", pady=(2, 0))
        warn = tk.Frame(header, bg="#3b2a06", highlightbackground="#f59f00", highlightthickness=1)
        warn.grid(row=0, column=1, rowspan=2, sticky="e", padx=(12, 0))
        tk.Label(warn, text="⚠  Closing without Apply discards draft edits", bg="#3b2a06", fg="#ffd43b", font=("Segoe UI", 10, "bold")).grid(row=0, column=0, sticky="w", padx=10, pady=8)

        canvas = tk.Canvas(win, bg=self.bg, highlightthickness=0)
        scrollbar = ttk.Scrollbar(win, orient="vertical", command=canvas.yview)
        canvas.grid(row=1, column=0, sticky="nsew", padx=(12, 0), pady=(0, 8))
        scrollbar.grid(row=1, column=1, sticky="ns", pady=(0, 8))
        canvas.configure(yscrollcommand=scrollbar.set)
        body = tk.Frame(canvas, bg=self.bg)
        body_id = canvas.create_window((0, 0), window=body, anchor="nw")
        body.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(body_id, width=max(1000, e.width)))
        for c in range(2):
            body.columnconfigure(c, weight=1, uniform="param_col")

        top = self._plain_card(body, 0, 0, "Advanced diagnostic profiles + bulk input", "#66d9e8", columnspan=2)
        top.columnconfigure(0, weight=1)
        top.columnconfigure(1, weight=2)

        profile_box = tk.Frame(top, bg=self.card_bg, highlightthickness=1, highlightbackground="#1c7ed6")
        profile_box.grid(row=1, column=0, sticky="nsew", padx=(8, 4), pady=(4, 8))
        profile_box.columnconfigure(0, weight=1)
        tk.Label(profile_box, text="Recommended profiles", bg=self.card_bg, fg="#74c0fc", font=("Segoe UI", 9, "bold")).grid(row=0, column=0, sticky="w", padx=8, pady=(7, 3))
        self._colored_button(profile_box, "Load + Apply Safe Defaults", self.apply_safe_defaults, self.accent_blue).grid(row=1, column=0, sticky="ew", padx=8, pady=(2, 5))
        self._colored_button(profile_box, "Load + Apply Previous Working Defaults", self.apply_working_defaults, "#1c5fb8").grid(row=2, column=0, sticky="ew", padx=8, pady=(0, 5))
        ttk.Button(profile_box, text="Save Applied As TXT", command=self.save_applied_parameters_as_txt).grid(row=3, column=0, sticky="ew", padx=8, pady=(0, 5))
        ttk.Button(profile_box, text="Import TXT into Draft", command=lambda: self.import_parameter_txt_into_draft(draft)).grid(row=4, column=0, sticky="ew", padx=8, pady=(0, 5))
        tk.Label(profile_box, text="Startup loads the last firmware-confirmed applied settings locally. Import loads a TXT profile into Draft only; it does not apply to the motor until you press Apply.", bg=self.card_bg, fg=self.muted_fg, wraplength=285, justify="left", font=("Segoe UI", 8)).grid(row=5, column=0, sticky="w", padx=8, pady=(0, 7))

        bulk = tk.Frame(top, bg=self.card_bg, highlightthickness=1, highlightbackground="#20c997")
        bulk.grid(row=1, column=1, sticky="nsew", padx=(4, 8), pady=(4, 8))
        bulk.columnconfigure(0, weight=1)
        tk.Label(bulk, text="Advanced M/servo parameter input", bg=self.card_bg, fg="#63e6be", font=("Segoe UI", 9, "bold")).grid(row=0, column=0, sticky="w", padx=8, pady=(7, 2))
        tk.Label(bulk, text="One line per parameter: Parameter Name: value", bg=self.card_bg, fg=self.muted_fg, font=("Segoe UI", 8)).grid(row=1, column=0, sticky="w", padx=8, pady=(0, 2))
        self.bulk_parameter_text = tk.Text(bulk, height=5, bg="#050505", fg="#f5f5f5", insertbackground="#f5f5f5", wrap="none", font=("Consolas", 10))
        self.bulk_parameter_text.grid(row=2, column=0, sticky="nsew", padx=8, pady=(2, 6))
        self.bulk_parameter_text.insert(tk.END, "Position Kp: 0.2\nMax Position Correction Voltage: 0.3\nFeedforward Voltage: 0.30\n")
        self._make_text_copyable(self.bulk_parameter_text)
        bar_bulk = tk.Frame(bulk, bg=self.card_bg)
        bar_bulk.grid(row=3, column=0, sticky="ew", padx=8, pady=(0, 8))
        bar_bulk.columnconfigure(0, weight=1); bar_bulk.columnconfigure(1, weight=1)
        self._colored_button(bar_bulk, "Apply Bulk Input", lambda: self.apply_bulk_parameter_text(self.bulk_parameter_text.get("1.0", tk.END), draft), self.accent_teal).grid(row=0, column=0, sticky="ew", padx=(0, 4))
        ttk.Button(bar_bulk, text="Clear Input", command=lambda: self.bulk_parameter_text.delete("1.0", tk.END)).grid(row=0, column=1, sticky="ew", padx=(4, 0))

        pid = self._param_card(body, 5, 0, "PID Gains", "Primary gains. Start with Position Kp; keep Ki/Kd and velocity PID at 0 until there is a reason.", "#51cf66")
        self._param_rows(pid, draft, [
            ("p_kp", "Position Kp", "reacts to angle error"),
            ("p_ki", "Position Ki", "accumulates persistent angle error; keep 0 initially"),
            ("p_kd", "Position Kd", "damping from error rate; noise-sensitive"),
            ("v_kp", "Velocity Kp", "velocity correction; diagnostic only now"),
            ("v_ki", "Velocity Ki", "keep 0 unless validated"),
            ("v_kd", "Velocity Kd", "usually 0 unless velocity is stable"),
        ])
        self._param_apply_bar(pid, lambda: self.apply_pid_gains_from_values({k: draft[k].get() for k in ["p_kp","p_ki","p_kd","v_kp","v_ki","v_kd"]}), lambda: self._revert_draft_keys(draft, ["p_kp","p_ki","p_kd","v_kp","v_ki","v_kd"]), "Apply PID Gains (J)")

        limits = self._param_card(body, 5, 1, "PID Voltage / Integral Limits", "Bounds protect against excessive correction and integral windup.", "#ff922b")
        self._param_rows(limits, draft, [
            ("pos_out", "Max Position Correction Voltage", "max q-axis voltage from position PID"),
            ("vel_out", "Max Velocity Correction Voltage", "max q-axis voltage from velocity PID"),
            ("pos_i_lim", "Position Integral Limit", "anti-windup limit for angle integral"),
            ("vel_i_lim", "Velocity Integral Limit", "anti-windup limit for velocity integral"),
        ])
        self._param_apply_bar(limits, lambda: self.apply_pid_limits_from_values({k: draft[k].get() for k in ["pos_out","vel_out","pos_i_lim","vel_i_lim"]}), lambda: self._revert_draft_keys(draft, ["pos_out","vel_out","pos_i_lim","vel_i_lim"]), "Apply PID Limits (L)")

        dead = self._param_card(body, 5, 0, "Deadband / Derivative Filter", "Deadband ignores tiny errors; derivative filter reduces noise sensitivity.", "#cc5de8")
        self._param_rows(dead, draft, [
            ("pos_db", "Position Deadband", "ignore very small angle error"),
            ("vel_db", "Velocity Deadband", "ignore very small velocity error"),
            ("pos_tau", "Position Derivative Filter Tau", "low-pass for derivative term"),
            ("vel_tau", "Velocity Derivative Filter Tau", "low-pass for velocity derivative"),
        ])
        self._param_apply_bar(dead, lambda: self.apply_deadband_filter_group(draft), lambda: self._revert_draft_keys(draft, ["pos_db","vel_db","pos_tau","vel_tau"]), "Apply Deadband + Derivative Filter (D + T)")

        motion = self._param_card(body, 5, 1, "Motion Shaping / Advanced", "Feedforward/floor/slew shape motion; control sign is wiring convention.", "#20c997")
        self._param_rows(motion, draft, [
            ("ff_v", "Feedforward Voltage", "planned push in desired motion direction"),
            ("floor_v", "Drive Floor Voltage", "minimum push to overcome static friction"),
            ("slew", "Q-command Slew Rate", "limits how fast q voltage changes"),
            ("ctrl_sign", "Control Sign", "advanced; -1 is current known-good sign"),
        ])
        self._param_apply_bar(motion, lambda: self.apply_motion_shaping_group(draft), lambda: self._revert_draft_keys(draft, ["ff_v","floor_v","slew","ctrl_sign"]), "Apply Motion Shaping (F + A + C)")

        actions = self._plain_card(body, 5, 0, "Actions", "#4dabf7", columnspan=2)
        actions.columnconfigure(0, weight=1)
        actions.columnconfigure(1, weight=1)
        ttk.Button(actions, text="Apply All Draft Changes (All Groups)", style="Accent.TButton", command=lambda: self.apply_all_draft_changes(draft)).grid(row=1, column=0, sticky="ew", padx=8, pady=(4, 4))
        ttk.Button(actions, text="Reset All Draft Changes to Applied Values", command=lambda: self._revert_draft_keys(draft, list(draft))).grid(row=2, column=0, sticky="ew", padx=8, pady=4)
        snap = tk.Frame(actions, bg="#050505", highlightthickness=1, highlightbackground="#334155")
        snap.grid(row=1, column=1, rowspan=3, sticky="nsew", padx=8, pady=(4, 8))
        snap.columnconfigure(0, weight=1)
        tk.Label(snap, text="Applied Parameter Snapshot", bg="#050505", fg=self.text_fg, font=("Segoe UI", 9, "bold")).grid(row=0, column=0, sticky="w", padx=8, pady=(6, 2))
        ttk.Button(snap, text="Copy Snapshot", command=self.copy_applied_parameter_snapshot).grid(row=0, column=1, sticky="e", padx=8, pady=(6, 2))
        self.applied_snapshot_text = tk.Text(snap, height=9, bg="#050505", fg="#f5f5f5", wrap="none", font=("Consolas", 9))
        self.applied_snapshot_text.grid(row=1, column=0, columnspan=2, sticky="nsew", padx=8, pady=(2, 8))
        self._make_text_copyable(self.applied_snapshot_text)
        self._refresh_applied_snapshot_widget()

        footer = tk.Frame(win, bg=self.bg)
        footer.grid(row=2, column=0, columnspan=2, sticky="ew", padx=12, pady=(0, 10))
        footer.columnconfigure(0, weight=1)
        self.param_editor_status = tk.Label(footer, text="Applied values are the truth. Draft edits are temporary until Apply.", bg=self.bg, fg=self.muted_fg, font=("Segoe UI", 9))
        self.param_editor_status.grid(row=0, column=0, sticky="w")
        ttk.Button(footer, text="Close", command=self._close_controller_parameter_window).grid(row=0, column=1, sticky="e")

    def _plain_card(self, parent, row: int, col: int, title: str, accent: str, *, columnspan: int = 1):
        outer = tk.Frame(parent, bg=accent, bd=0)
        outer.grid(row=row, column=col, columnspan=columnspan, sticky="nsew", padx=6, pady=6)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(0, weight=1)
        inner = tk.Frame(outer, bg=self.panel_bg, bd=0)
        inner.grid(row=0, column=0, sticky="nsew", padx=1, pady=1)
        inner.columnconfigure(0, weight=1)
        tk.Label(inner, text=title, bg=self.panel_bg, fg=accent, font=("Segoe UI", 11, "bold")).grid(row=0, column=0, sticky="w", padx=8, pady=(7, 4))
        return inner

    def _param_card(self, parent, row: int, col: int, title: str, subtitle: str, accent: str = "#4dabf7"):
        outer = tk.Frame(parent, bg=accent, bd=0)
        outer.grid(row=row, column=col, sticky="nsew", padx=6, pady=6)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(0, weight=1)
        card = tk.Frame(outer, bg=self.panel_bg, bd=0)
        card.grid(row=0, column=0, sticky="nsew", padx=1, pady=1)
        card.columnconfigure(0, weight=3, minsize=150)
        card.columnconfigure(1, weight=1, minsize=85)
        card.columnconfigure(2, weight=1, minsize=95)
        card.columnconfigure(3, weight=3, minsize=180)
        tk.Label(card, text=title, bg=self.panel_bg, fg=accent, font=("Segoe UI", 11, "bold")).grid(row=0, column=0, columnspan=4, sticky="w", padx=8, pady=(7, 1))
        tk.Label(card, text=subtitle, bg=self.panel_bg, fg=self.muted_fg, font=("Segoe UI", 8), wraplength=520, justify="left").grid(row=1, column=0, columnspan=4, sticky="w", padx=8, pady=(0, 6))
        for c, h in enumerate(["Parameter", "Applied", "Draft", "Meaning"]):
            tk.Label(card, text=h, bg=self.panel_bg, fg=self.text_fg, font=("Segoe UI", 9, "bold")).grid(row=2, column=c, sticky="w", padx=8, pady=(4, 4))
        return card

    def _param_rows(self, parent, draft: dict[str, tk.StringVar], rows: list[tuple[str, str, str]]) -> None:
        param_vars = self._param_var_map()
        for idx, (key, label, meaning) in enumerate(rows, start=3):
            tk.Label(parent, text=label, bg=self.panel_bg, fg=self.text_fg, font=("Segoe UI", 9), wraplength=150, justify="left").grid(row=idx, column=0, sticky="w", padx=8, pady=10)
            applied = tk.Label(parent, textvariable=param_vars[key], bg="#10251a", fg="#69db7c", font=("Consolas", 13, "bold"), width=8, relief="solid", bd=1)
            applied.grid(row=idx, column=1, sticky="w", padx=8, pady=9)
            tk.Entry(parent, textvariable=draft[key], width=10, bg="#f8f9fa", fg="#000000", insertbackground="#000000", font=("Consolas", 13)).grid(row=idx, column=2, sticky="w", padx=8, pady=10)
            tk.Label(parent, text=meaning, bg=self.panel_bg, fg=self.muted_fg, font=("Segoe UI", 8), wraplength=230, justify="left").grid(row=idx, column=3, sticky="w", padx=8, pady=10)

    def _handle_rx_bytes(self, data: bytes) -> None:
        text = data.decode("utf-8", errors="replace")
        self._console_write(text)
        self.decode_buffer += text
        while "\n" in self.decode_buffer:
            line, self.decode_buffer = self.decode_buffer.split("\n", 1)
            self._handle_line(line.rstrip("\r"))

    def _revert_draft_keys(self, draft: dict[str, tk.StringVar], keys: list[str]) -> None:
        """Reset controller-editor draft fields back to the last applied values."""
        mapping = self._param_var_map()
        for key in keys:
            if key in draft and key in mapping:
                draft[key].set(mapping[key].get())

    def _param_apply_bar(self, parent, apply_cmd, revert_cmd, apply_text: str) -> None:
        bar = tk.Frame(parent, bg=self.panel_bg)
        bar.grid(row=20, column=0, columnspan=4, sticky="ew", padx=8, pady=(7, 9))
        bar.columnconfigure(0, weight=1)
        bar.columnconfigure(1, weight=1)
        ttk.Button(bar, text=apply_text, command=apply_cmd).grid(row=0, column=0, sticky="ew", padx=(0, 4))
        ttk.Button(bar, text="Revert Draft", command=revert_cmd).grid(row=0, column=1, sticky="ew", padx=(4, 0))

    def _bulk_parameter_options(self) -> dict[str, str]:
        # Canonical user-facing format is always: Parameter Name: value.
        mapping = {name: key for key, name in PARAM_SPECS}
        mapping.update({
            "Max Pos Correction V": "pos_out",
            "Maximum Position Correction Voltage": "pos_out",
            "Max Vel Correction V": "vel_out",
            "Maximum Velocity Correction Voltage": "vel_out",
            "Pos Integral Limit": "pos_i_lim",
            "Vel Integral Limit": "vel_i_lim",
            "Position Deadband [rad]": "pos_db",
            "Velocity Deadband [rad/s]": "vel_db",
            "Position Derivative Filter Tau [s]": "pos_tau",
            "Velocity Derivative Filter Tau [s]": "vel_tau",
            "Feedforward V": "ff_v",
            "Drive Floor V": "floor_v",
        })
        return mapping
    def _parse_bulk_parameter_text(self, text: str) -> list[tuple[str, str, str]]:
        mapping = self._bulk_parameter_options()
        parsed: list[tuple[str, str, str]] = []
        for line_no, raw in enumerate(text.splitlines(), start=1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            if ":" in line:
                name, value = line.rsplit(":", 1)
            elif "=" in line:
                name, value = line.rsplit("=", 1)
            else:
                parts = line.rsplit(None, 1)
                if len(parts) != 2:
                    raise ValueError(f"Line {line_no}: expected 'parameter value'.")
                name, value = parts
            name = name.strip()
            value = value.strip()
            if name not in mapping:
                lower_matches = [k for k in mapping if k.lower() == name.lower()]
                if len(lower_matches) == 1:
                    name = lower_matches[0]
                else:
                    valid = "\n".join(PARAM_NAMES)
                    raise ValueError(f"Line {line_no}: unknown parameter '{name}'.\n\nValid names include:\n{valid}")
            try:
                float(value)
            except Exception:
                raise ValueError(f"Line {line_no}: value for '{name}' is not numeric: {value!r}")
            parsed.append((mapping[name], name, value))
        return parsed

    def apply_bulk_parameter_text(self, text: str, draft: dict[str, tk.StringVar]) -> None:
        try:
            parsed = self._parse_bulk_parameter_text(text)
        except ValueError as exc:
            messagebox.showerror("Invalid bulk parameter input", str(exc))
            return
        if not parsed:
            messagebox.showinfo("No parameters", "No valid parameter lines were found.")
            return
        touched: set[str] = set()
        for key, _name, value in parsed:
            draft[key].set(value)
            touched.add(key)

        delay = 0
        if touched & {"p_kp","p_ki","p_kd","v_kp","v_ki","v_kd"}:
            self.after(delay, lambda: self.apply_pid_gains_from_values({k: draft[k].get() for k in ["p_kp","p_ki","p_kd","v_kp","v_ki","v_kd"]})); delay += 160
        if touched & {"pos_out","vel_out","pos_i_lim","vel_i_lim"}:
            self.after(delay, lambda: self.apply_pid_limits_from_values({k: draft[k].get() for k in ["pos_out","vel_out","pos_i_lim","vel_i_lim"]})); delay += 160
        if touched & {"pos_db","vel_db","pos_tau","vel_tau"}:
            self.after(delay, lambda: self.apply_deadband_filter_group(draft)); delay += 160
        if touched & {"ff_v","floor_v","slew","ctrl_sign"}:
            self.after(delay, lambda: self.apply_motion_shaping_group(draft)); delay += 160
        self._summary_set(f"Bulk parameter apply queued for {len(touched)} unique parameter(s).\n")

    def _make_vertical_scrolled_frame(self, parent) -> ttk.Frame:
        """Create a scroll-safe frame whose inner width follows the available window width."""
        parent.rowconfigure(0, weight=1)
        parent.columnconfigure(0, weight=1)
        canvas = tk.Canvas(parent, bg=self.bg, highlightthickness=0)
        scrollbar = ttk.Scrollbar(parent, orient="vertical", command=canvas.yview)
        canvas.grid(row=0, column=0, sticky="nsew")
        scrollbar.grid(row=0, column=1, sticky="ns")
        canvas.configure(yscrollcommand=scrollbar.set)

        inner = ttk.Frame(canvas)
        window_id = canvas.create_window((0, 0), window=inner, anchor="nw")

        def _update_scroll_region(_event=None):
            canvas.configure(scrollregion=canvas.bbox("all"))

        def _fit_inner_width(event):
            canvas.itemconfigure(window_id, width=event.width)

        inner.bind("<Configure>", _update_scroll_region)
        canvas.bind("<Configure>", _fit_inner_width)
        return inner


    def _make_text_copyable(self, widget: tk.Text) -> None:
        def _select_all(_event=None):
            widget.tag_add("sel", "1.0", "end-1c")
            widget.mark_set("insert", "1.0")
            widget.see("insert")
            return "break"
        widget.bind("<Control-a>", _select_all)
        widget.bind("<Control-A>", _select_all)

    def _build_force_sensor_tab(self, parent) -> None:
        self._ensure_characterization_context_vars()
        parent.rowconfigure(0, weight=1)
        parent.columnconfigure(0, weight=1)
        body = self._make_vertical_scrolled_frame(parent)
        for c in range(2):
            body.columnconfigure(c, weight=1, uniform="force")
        header = tk.Frame(body, bg=self.bg)
        header.grid(row=0, column=0, columnspan=2, sticky="ew", padx=8, pady=(8, 4))
        header.columnconfigure(0, weight=1)
        ttk.Label(header, text="Expert Tools — Force/Tension", font=("Segoe UI", 11, "bold")).grid(row=0, column=0, sticky="w")
        ttk.Button(header, text="Help me", style="Small.TButton", command=lambda: self._show_tab_help("expert_force")).grid(row=0, column=1, sticky="e", padx=(8,0))
        ttk.Label(header, text="Use this tab only when a force sensor is connected. It keeps the same q-voltage characterization logic, but adds force/tension logging and optional force-based aborts.", style="Muted.TLabel", wraplength=640).grid(row=1, column=0, sticky="w", pady=(2, 0))
        self._build_context_card(body, 1, force_visible=True)
        self._test_config_card(
            body, 2, 0,
            "Force Sensor Pulse Characterization",
            "Runs PB sweep while logging force_start/peak/final estimates. Use after force zero/calibration is applied.",
            "#20c997",
            [("sweep_float", "Pulse q [V]", self.pulse_q_start, self.pulse_q_stop, self.pulse_q_step, 20, "positive"), ("sweep_int", "Pulse duration [ms]", self.pulse_duration_start, self.pulse_duration_stop, self.pulse_duration_step, 20, "positive"), ("field", "Settle after pulse [ms]", self.pulse_settle_ms), ("field", "Repeats/condition", self.pulse_repeats), ("field", "Motion threshold [rad]", self.pulse_motion_threshold_rad), ("field", "Max useful delta/pulse [rad]", self.pulse_max_delta_rad)],
            self.run_auto_force_pulse_characterization,
        )
        self._test_config_card(
            body, 2, 1,
            "Force Sensor Safe Max Search",
            "Runs bounded VA sweep with motor Δ abort and force peak abort. Output is still q-voltage-limited, not current control.",
            "#1971c2",
            [("sweep_float", "Q effort [V]", self.continuous_q_start, self.continuous_q_stop, self.continuous_q_step, 50, "positive"), ("field", "Duration/direction [s]", self.continuous_q_duration), ("field", "Repeats/condition", self.continuous_q_repeats), ("field", "Δ abort [rad, 0=off]", self.max_speed_delta_abort_rad), ("field", "Peak force abort [N]", self.force_peak_abort_n_var)],
            self.run_auto_force_safe_max_search,
        )
        self._test_config_card(
            body, 3, 0,
            "Force Sensor Repeatability",
            "Repeats gentle M diagnostic while logging peak force. Use only after pulse + safe max are acceptable.",
            "#7048e8",
            [("field", "M target [rad]", self.repeat_m_target), ("field", "M duration [s]", self.repeat_m_duration), ("field", "Max q [V]", self.repeat_m_effort), ("field", "Repeats", self.repeat_repeats)],
            self.run_auto_force_repeatability,
        )
        export = ttk.LabelFrame(body, text="Export / controller handoff")
        export.grid(row=4, column=0, columnspan=2, sticky="ew", padx=8, pady=6)
        export.columnconfigure(0, weight=1)
        export.columnconfigure(1, weight=1)
        ttk.Button(export, text="Export troubleshooting bundle", command=self.export_tuning_report).grid(row=0, column=0, sticky="ew", padx=6, pady=6)
        ttk.Button(export, text="Copy controller limits", command=self.copy_controller_limits_recommendation).grid(row=0, column=1, sticky="ew", padx=6, pady=6)

    def apply_motor_config(self) -> None:
        """Apply editable motor model parameters before FOC init."""
        self._ensure_characterization_context_vars()
        try:
            pole_pairs = self._parse_positive_int(self.motor_pole_pairs_var.get(), "Motor pole pairs")
            phase_r = self._parse_positive_float(self.motor_phase_resistance_ohm_var.get(), "Motor phase resistance [ohm]")
            kv = self._parse_positive_float(self.motor_kv_rpm_per_v_var.get(), "Motor KV [rpm/V]")
        except ValueError as exc:
            self._show_validation_error("Invalid motor config", exc)
            return
        self.send_command(f"MC {pole_pairs} {phase_r:g} {kv:g}")
        self._summary_set(f"Motor config queued: pole_pairs={pole_pairs}, phase_R={phase_r:g} ohm, KV={kv:g} rpm/V. Apply before init only.\n")

    def apply_force_sensor_config(self) -> bool:
        self._ensure_characterization_context_vars()
        enabled = 1 if self.force_sensor_enabled_var.get() else 0
        try:
            float(self.force_zero_raw_var.get()); float(self.force_n_per_raw_var.get()); float(self.force_peak_abort_n_var.get())
        except ValueError:
            messagebox.showerror("Invalid force config", "Force zero, N/raw and peak abort must be numeric.")
            return False
        return self.send_command(f"FC {enabled} {self.force_zero_raw_var.get()} {self.force_n_per_raw_var.get()} {self.force_peak_abort_n_var.get()}")

    def sample_force_sensor(self) -> None:
        self.send_command("FS")
        self.force_sample_note_var.set("sample requested; see console")

    def _force_setup_steps(self, test_type: str) -> list[dict[str, object]]:
        enabled = 1 if self.force_sensor_enabled_var.get() else 0
        return [
            self._step("Apply force sensor config", f"FC {enabled} {self.force_zero_raw_var.get()} {self.force_n_per_raw_var.get()} {self.force_peak_abort_n_var.get()}", 350, test_type=test_type, sweep_name=test_type, candidate_id="force_setup", **self._context_metadata()),
            self._step("Sample force sensor", "FS", 250, test_type=test_type, sweep_name=test_type, candidate_id="force_sample", **self._context_metadata()),
        ]

    def run_auto_force_pulse_characterization(self) -> None:
        if not self.force_sensor_enabled_var.get():
            if not messagebox.askyesno("Force sensor disabled", "Force sensor is disabled. The test will run but force_N fields will be zero/disabled. Continue?"):
                return
        try:
            q_candidates = self._sweep_values_float(self.pulse_q_start, self.pulse_q_stop, self.pulse_q_step, "Pulse q [V]", max_count=20, domain="positive")
            pulse_candidates = self._sweep_values_int(self.pulse_duration_start, self.pulse_duration_stop, self.pulse_duration_step, "Pulse duration [ms]", max_count=20, domain="positive")
            settle_ms = self._parse_positive_int(self.pulse_settle_ms.get(), "Settle after pulse [ms]")
            repeats = self._parse_positive_int(self.pulse_repeats.get(), "Repeats per condition")
        except ValueError as exc:
            self._show_validation_error("Invalid Force Pulse settings", exc); return
        over_limit = [q for q in q_candidates if q > FIRMWARE_PULSE_MAX_Q_V + 1e-9]
        if over_limit:
            self._show_validation_error("Invalid Force Pulse q sweep", ValueError(f"Pulse q exceeds firmware cap {FIRMWARE_PULSE_MAX_Q_V:.2f} V.")); return
        steps = self._force_setup_steps("Force Sensor Pulse Characterization")
        q_values_text = ", ".join(f"{q:.3f}" for q in q_candidates)
        pulse_ms_text = ", ".join(str(ms) for ms in pulse_candidates)
        for pulse_ms in pulse_candidates:
            for q_v in q_candidates:
                for direction in [1, -1]:
                    cid = f"force pulse {pulse_ms} ms {q_v:.3f} V"
                    delay_ms = repeats * (pulse_ms + settle_ms + 10) + 900
                    steps.append(self._step(f"Force pulse {'+' if direction>0 else '-'} {pulse_ms} ms {q_v:.3f} V", f"PB {direction} {pulse_ms} {q_v:.3f} {settle_ms} {repeats}", delay_ms, test_type="Force Sensor Pulse Characterization", sweep_name="Force Sensor Pulse Characterization", candidate_id=cid, direction=str(direction), requested_q_v=f"{q_v:.3f}", pulse_ms=str(pulse_ms), settle_ms=str(settle_ms), repeats=str(repeats), config_pulse_q_values_v=q_values_text, config_pulse_durations_ms=pulse_ms_text, **self._context_metadata()))
        self._start_automation("Force Sensor Pulse Characterization", steps)

    def run_auto_force_safe_max_search(self) -> None:
        try:
            efforts = self._sweep_values_float(self.continuous_q_start, self.continuous_q_stop, self.continuous_q_step, "Q effort [V]", max_count=50, domain="positive")
            sec = self._parse_positive_float(self.continuous_q_duration.get(), "Duration per direction [s]")
            repeats = self._parse_positive_int(self.continuous_q_repeats.get(), "Repeats per condition")
            max_delta = self._parse_nonnegative_float(self.max_speed_delta_abort_rad.get(), "Max Δ abort [rad, 0=off]")
        except ValueError as exc:
            self._show_validation_error("Invalid Force Safe Max Search settings", exc); return
        if not messagebox.askyesno("Force safe max search", "This runs continuous q-voltage commands with force and angle aborts. Bench only. Continue?"):
            return
        steps = self._force_setup_steps("Force Sensor Safe Max Search")
        delay = self._motion_delay_ms(f"{sec:g}", margin_s=0.9)
        values_text = ", ".join(f"{e:g}" for e in efforts)
        for effort in efforts:
            cid = f"force safe max {effort:g} V"
            common = dict(test_type="Force Sensor Safe Max Search", sweep_name="Force Sensor Safe Max Search", candidate_id=cid, duration_s=f"{sec:g}", effort_v=f"{effort:g}", requested_effort_v=f"{effort:g}", config_safe_max_q_values_v=values_text, config_max_delta_abort_rad=f"{max_delta:g}", **self._context_metadata())
            for i in range(1, repeats + 1):
                steps.append(self._step(f"Force VA + {effort:g} V r{i}", f"VA 1 {sec:g} {effort:g} {max_delta:g}", delay, direction="1", **common))
                steps.append(self._step(f"Force VA - {effort:g} V r{i}", f"VA -1 {sec:g} {effort:g} {max_delta:g}", delay, direction="-1", **common))
        self._start_automation("Force Sensor Safe Max Search", steps)

    def run_auto_force_repeatability(self) -> None:
        try:
            repeats = self._parse_positive_int(self.repeat_repeats.get(), "Force repeatability repeats")
            rad = self._parse_positive_float(self.repeat_m_target.get(), "M target [rad]")
            sec = self._parse_positive_float(self.repeat_m_duration.get(), "M duration [s]")
            effort = self._parse_positive_float(self.repeat_m_effort.get(), "Max q [V]")
        except ValueError as exc:
            self._show_validation_error("Invalid Force Repeatability settings", exc); return
        steps = self._force_setup_steps("Force Sensor Repeatability")
        delay = self._motion_delay_ms(f"{sec:g}", margin_s=1.2)
        for i in range(1, repeats + 1):
            for direction, sign in [('+', 1), ('-', -1)]:
                steps.append(self._step(f"Force repeat {direction} r{i}", f"M {sign*rad:g} {sec:g} {effort:g}", delay, test_type="Force Sensor Repeatability", sweep_name="Force Sensor Repeatability", candidate_id=f"force repeatability {effort:g} V", direction=str(sign), duration_s=f"{sec:g}", effort_v=f"{effort:g}", target_rad=f"{sign*rad:g}", **self._context_metadata()))
        self._start_automation("Force Sensor Repeatability", steps)

    def _build_results_tabs(self, parent) -> None:
        parent.rowconfigure(0, weight=1)
        parent.columnconfigure(0, weight=1)
        self.results_notebook = ttk.Notebook(parent)
        self.results_notebook.grid(row=0, column=0, sticky="nsew")

        console_frame = ttk.Frame(self.results_notebook)
        self.results_notebook.add(console_frame, text="Log")
        console_frame.rowconfigure(0, weight=1)
        console_frame.columnconfigure(0, weight=1)
        self.console = tk.Text(console_frame, bg="#000000", fg="#d8f3dc", insertbackground="#ffffff", wrap="none", undo=False)
        self.console.grid(row=0, column=0, sticky="nsew")
        self._make_text_copyable(self.console)
        yscroll = ttk.Scrollbar(console_frame, orient="vertical", command=self.console.yview)
        xscroll = ttk.Scrollbar(console_frame, orient="horizontal", command=self.console.xview)
        yscroll.grid(row=0, column=1, sticky="ns")
        xscroll.grid(row=1, column=0, sticky="ew")
        self.console.configure(yscrollcommand=yscroll.set, xscrollcommand=xscroll.set)
        log_actions = ttk.Frame(console_frame)
        log_actions.grid(row=2, column=0, sticky="w", padx=6, pady=4)
        ttk.Button(log_actions, text="Clear Log", style="Small.TButton", command=self.clear_console).grid(row=0, column=0, sticky="w", padx=(0, 6))
        ttk.Button(log_actions, text="Copy Log", style="Small.TButton", command=self.copy_console_text).grid(row=0, column=1, sticky="w")

        summary_frame = ttk.Frame(self.results_notebook)
        self.results_notebook.add(summary_frame, text="Summary")
        summary_frame.rowconfigure(0, weight=1)
        summary_frame.columnconfigure(0, weight=1)
        self.summary = tk.Text(summary_frame, bg="#050505", fg="#f5f5f5", wrap="word")
        self.summary.grid(row=0, column=0, sticky="nsew")
        self._make_text_copyable(self.summary)
        self._summary_write("Run summary appears here after SPEED_RESULT / MOVE_RESULT / ABORT / FAULT.\nAll text in this tab is selectable/copyable.\n")

        plots_outer = ttk.Frame(self.results_notebook)
        self.results_notebook.add(plots_outer, text="Plots")
        plots_frame = self._make_vertical_scrolled_frame(plots_outer)
        plots_frame.columnconfigure(0, weight=1)
        plots_frame.columnconfigure(1, weight=2)
        self.plot_vars: dict[str, tk.BooleanVar] = {}
        ttk.Label(plots_frame, text="Preset plots are grouped by test purpose. The GUI uses only the channels that actually exist in the currently loaded live data.", wraplength=760).grid(row=0, column=0, columnspan=2, sticky="w", padx=10, pady=(8, 10))
        preset_frame = ttk.LabelFrame(plots_frame, text="Preset plot buttons")
        preset_frame.grid(row=1, column=0, columnspan=2, sticky="ew", padx=10, pady=(0, 8))
        for c in range(4):
            preset_frame.columnconfigure(c, weight=1)
        ttk.Button(preset_frame, text="No-force response", command=lambda: self.set_plot_preset("No-force response", open_after=True)).grid(row=0, column=0, sticky="ew", padx=3, pady=4)
        ttk.Button(preset_frame, text="Winch motion", command=lambda: self.set_plot_preset("Winch motion diagnostic", open_after=True)).grid(row=0, column=1, sticky="ew", padx=3, pady=4)
        ttk.Button(preset_frame, text="Force/tension", command=lambda: self.set_plot_preset("Force/tension response", open_after=True)).grid(row=0, column=2, sticky="ew", padx=3, pady=4)
        ttk.Button(preset_frame, text="Controller internals", command=lambda: self.set_plot_preset("Controller internals", open_after=True)).grid(row=0, column=3, sticky="ew", padx=3, pady=4)
        ttk.Separator(plots_frame).grid(row=2, column=0, columnspan=2, sticky="ew", padx=10, pady=(2, 8))
        r = 3
        channel_groups = [
            ("Angle & cable displacement", {"angle_rad", "delta_rad", "measured_delta_rad", "estimated_cable_delta_mm", "desired_angle_rad", "pos_error_rad", "progress_pct"}),
            ("Velocity", {"raw_velocity_rad_s", "filtered_velocity_rad_s", "avg_velocity_rad_s", "desired_velocity_rad_s", "velocity_error_rad_s"}),
            ("Voltage command", {"q_cmd_v", "q_unsat_v"}),
            ("Force & status", {"force_n", "force_peak_n", "nFT"}),
        ]
        plotted_keys = set()
        channel_lookup = {key: (label, description) for key, label, description in PLOT_CHANNELS}
        for group_name, keys in channel_groups:
            ttk.Label(plots_frame, text=group_name, font=("Segoe UI", 9, "bold")).grid(row=r, column=0, columnspan=2, sticky="w", padx=10, pady=(8, 2)); r += 1
            for key in [k for k, _label, _desc in PLOT_CHANNELS if k in keys]:
                plotted_keys.add(key)
                label, description = channel_lookup[key]
                var = tk.BooleanVar(value=key in DEFAULT_PLOT_SELECTION)
                self.plot_vars[key] = var
                ttk.Checkbutton(plots_frame, text=label, variable=var).grid(row=r, column=0, sticky="w", padx=18, pady=2)
                ttk.Label(plots_frame, text=description, foreground="#b7c7d9", wraplength=620).grid(row=r, column=1, sticky="w", padx=10, pady=2)
                r += 1
        for key, label, description in PLOT_CHANNELS:
            if key in plotted_keys:
                continue
            var = tk.BooleanVar(value=key in DEFAULT_PLOT_SELECTION)
            self.plot_vars[key] = var
            ttk.Checkbutton(plots_frame, text=label, variable=var).grid(row=r, column=0, sticky="w", padx=18, pady=2)
            ttk.Label(plots_frame, text=description, foreground="#b7c7d9", wraplength=620).grid(row=r, column=1, sticky="w", padx=10, pady=2)
            r += 1
        ttk.Separator(plots_frame).grid(row=r, column=0, columnspan=2, sticky="ew", padx=10, pady=(8, 6)); r += 1
        plot_control = ttk.LabelFrame(plots_frame, text="Live plot controls")
        plot_control.grid(row=r, column=0, columnspan=2, sticky="ew", padx=10, pady=4); r += 1
        for c in range(4):
            plot_control.columnconfigure(c, weight=1)
        ttk.Label(plot_control, text="Plot mode").grid(row=0, column=0, sticky="w", padx=6, pady=3)
        ttk.Radiobutton(plot_control, text="Overlay from t=0", variable=self.plot_mode_var, value="overlay", command=lambda: self._refresh_live_plots(force=True)).grid(row=0, column=1, sticky="w", padx=6, pady=3)
        ttk.Radiobutton(plot_control, text="Timeline sequence", variable=self.plot_mode_var, value="timeline", command=lambda: self._refresh_live_plots(force=True)).grid(row=0, column=2, sticky="w", padx=6, pady=3)
        ttk.Button(plot_control, text="Open / update plot window", command=self.open_plots).grid(row=0, column=3, sticky="ew", padx=6, pady=3)
        ttk.Button(plot_control, text="Reset live plot data", command=self.clear_parsed_data).grid(row=1, column=3, sticky="ew", padx=6, pady=3)
        ttk.Label(plot_control, text="Visible runs — hide/show traces without deleting data", foreground="#b7c7d9").grid(row=1, column=0, columnspan=3, sticky="w", padx=6, pady=3)
        self.run_visibility_frame = ttk.Frame(plot_control)
        self.run_visibility_frame.grid(row=2, column=0, columnspan=4, sticky="ew", padx=4, pady=(2, 4))
        self._rebuild_run_visibility_controls()

        guidance_frame = ttk.Frame(self.results_notebook)
        self.results_notebook.add(guidance_frame, text="Guidance")
        guidance_frame.rowconfigure(0, weight=1)
        guidance_frame.columnconfigure(0, weight=1)
        self.guidance_text = tk.Text(guidance_frame, bg="#050505", fg="#f5f5f5", wrap="word")
        self.guidance_text.grid(row=0, column=0, sticky="nsew")
        self._make_text_copyable(self.guidance_text)
        self.guidance_text.insert(tk.END, GUIDANCE_TEXT)

        hist_frame = ttk.Frame(self.results_notebook)
        self.results_notebook.add(hist_frame, text="History")
        hist_frame.rowconfigure(0, weight=1)
        hist_frame.columnconfigure(0, weight=1)
        self.history_text = tk.Text(hist_frame, bg="#050505", fg="#f5f5f5")
        self.history_text.grid(row=0, column=0, sticky="nsew")
        self._make_text_copyable(self.history_text)

    def refresh_ports(self) -> None:
        if list_ports is None:
            self.port_combo["values"] = []
            self.conn_status.config(text="pyserial not installed. Run: pip install pyserial")
            return
        ports = [p.device for p in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def toggle_connect(self) -> None:
        if self.serial_client.is_connected():
            self.serial_client.disconnect()
            self.connect_btn.config(text="Connect", bg=self.accent_green, activebackground=self.accent_green)
            self.conn_status.config(text="Disconnected")
            self._set_motor_init_indicator("unknown")
            self._set_init_button_state(False)
            if self.status_dot is not None:
                self.status_dot.config(fg="#e03131")
            if self.status_label is not None:
                self.status_label.config(text="Not connected")
            self._console_write("[GUI] Disconnected.\n")
            return
        try:
            port = self.port_var.get().strip()
            baud = int(self.baud_entry.get().strip())
            self._reset_session_state_on_connect()
            self.serial_client.connect(port, baud, self.dtr_var.get(), self.rts_low_var.get())
            self.connect_btn.config(text="Disconnect", bg=self.danger_red, activebackground=self.danger_red)
            if self.status_dot is not None:
                self.status_dot.config(fg="#2f9e44")
            if self.status_label is not None:
                self.status_label.config(text=f"Connected {port}")
            # Query status after connect so a GUI restart cannot accidentally re-run FOC init when focReady is already true.
            self.after(3200, lambda: self.send_command("p"))
        except Exception as exc:
            messagebox.showerror("Connection error", str(exc))

    def send_manual(self) -> None:
        cmd = self.command_entry.get().strip()
        if not cmd:
            return
        self.command_entry.delete(0, tk.END)
        self.send_command(cmd)

    def send_command(self, cmd: str, *, allow_during_motion: bool = False, allow_init_command: bool = False) -> bool:
        cmd = cmd.strip()
        if not cmd:
            return False
        is_stop = cmd in {"0", "!"}
        is_init = cmd.lower() == "i"
        if is_init and (self.init_attempted or self.init_verified) and not allow_init_command:
            self._console_write("[GUI BLOCKED] Init is locked after attempted/verified initialization. Do not re-run init from GUI.\n")
            return False
        if getattr(self, "motion_active", False) and not allow_during_motion and not is_stop:
            self._console_write(
                f"[GUI BLOCKED] Command '{cmd}' was not sent because a V/M motion is active. "
                "Use STOP (0) if you need to abort.\n"
            )
            return False
        try:
            before = self.serial_client.rx_bytes
            self.serial_client.send_line(cmd, self.line_ending_var.get())
            self.last_rx_total_when_command_sent = before
            self.last_command_time = time.time()
            self.command_history.append(cmd)
            self._record_serial_event("TX", cmd)
            self._console_write(f">>> {cmd}\n")
            self._history_write(cmd)
            return True
        except Exception as exc:
            self._console_write(f"[GUI ERROR] Could not send '{cmd}': {exc}\n")
            return False

    def send_command_when_idle(self, cmd: str, retry_ms: int = 200, max_retries: int = 80) -> None:
        if getattr(self, "motion_active", False):
            if max_retries <= 0:
                self._console_write(f"[GUI WARNING] Deferred command timed out and was not sent: {cmd}\n")
                return
            if not self.deferred_command_warned:
                self._console_write("[GUI] Waiting for current motion to finish before sending next queued command.\n")
                self.deferred_command_warned = True
            self.after(retry_ms, lambda: self.send_command_when_idle(cmd, retry_ms, max_retries - 1))
            return
        self.deferred_command_warned = False
        self.send_command(cmd)

    def _set_motor_init_indicator(self, state: str) -> None:
        """state: initialized | not_initialized | checking | unknown | failed

        Keep the text neutral/readable. Only the lamp changes color:
        red = not initialized / failed, green = initialized, blue = checking, gray = unknown.
        """
        if state == "initialized":
            color = "#51cf66"
            text = "initialized"
        elif state == "not_initialized":
            color = "#e03131"
            text = "not initialized"
        elif state == "checking":
            color = "#74c0fc"
            text = "checking"
        elif state == "failed":
            color = "#e03131"
            text = "init failed"
        else:
            color = "#868e96"
            text = "unknown"
        for widget in (getattr(self, "init_state_dot", None), getattr(self, "critical_init_dot", None)):
            try:
                widget.config(fg=color)
            except Exception:
                pass
        for widget in (getattr(self, "init_state_label", None), getattr(self, "critical_init_label", None)):
            try:
                widget.config(text=text)
            except Exception:
                pass


    def _set_init_button_state(self, enabled: bool) -> None:
        # Hardware rule: once focReady is observed, GUI must not allow another init.
        if self.init_verified:
            enabled = False
        state = "normal" if enabled else "disabled"
        if self.init_button is not None:
            try:
                self.init_button.config(state=state)
            except Exception:
                pass

    def _update_motor_init_from_flags(self, parsed: ParsedLine) -> None:
        foc = self._float_or_none(parsed.values.get("focReady"))
        sensor = self._float_or_none(parsed.values.get("sensorReady"))
        driver = self._float_or_none(parsed.values.get("driverReady"))
        motor = self._float_or_none(parsed.values.get("motorReady"))
        nft = self._float_or_none(parsed.values.get("nFT"))
        if foc == 1:
            self.init_verified = True
            self.init_attempted = True
            self.init_in_progress = False
            self._set_motor_init_indicator("initialized")
            self._set_init_button_state(False)
            return
        # A STATUS/BOOT line with focReady=0 is enough to show that init is not active.
        if parsed.tag in {"STATUS", "BOOT", "BEFORE_INIT", "AFTER_SENSOR_INIT", "AFTER_MOTOR_INIT"} and foc == 0:
            if not self.init_attempted and not self.init_in_progress:
                self._set_motor_init_indicator("not_initialized")
                self._set_init_button_state(True)
            elif self.init_attempted and not self.init_verified and not self.init_in_progress:
                self._set_motor_init_indicator("failed")
                self._set_init_button_state(False)
        if parsed.tag == "STATUS" and sensor == 1 and driver == 1 and motor == 1 and foc == 1 and (nft is None or nft == 1):
            self.init_verified = True
            self.init_attempted = True
            self.init_in_progress = False
            self._set_motor_init_indicator("initialized")
            self._set_init_button_state(False)

    def _reset_session_state_on_connect(self) -> None:
        self.init_attempted = False
        self.init_verified = False
        self.init_in_progress = False
        self.motion_active = False
        self.deferred_command_warned = False
        # Disable init until status is read. This prevents accidental re-init after GUI restart.
        self._set_motor_init_indicator("checking")
        self._set_init_button_state(False)

    def run_init_sequence(self) -> None:
        if self.init_verified:
            self._console_write("[GUI BLOCKED] Motor is already initialized (focReady=1). Init is locked to protect the controller state.\n")
            self._set_init_button_state(False)
            self._set_motor_init_indicator("initialized")
            return
        if self.init_attempted:
            self._console_write("[GUI BLOCKED] Init already ran/was attempted. Do not re-run init; use Status (p) or power-cycle/reconnect.\n")
            self._set_init_button_state(False)
            return
        self._console_write("[GUI] Init sequence queued once: U -> s -> i -> p\n")
        if not self.apply_supply_voltage():
            return
        self.init_attempted = True
        self.init_in_progress = True
        self._set_init_button_state(False)
        self._set_motor_init_indicator("checking")
        self.after(150, lambda: self.send_command("s"))
        self.after(500, lambda: self.send_command("i", allow_init_command=True))
        # initFOC can take several seconds; wait for INIT_END/STATUS instead of false timeout warnings.
        self.after(5600, lambda: self.send_command("p"))


    def apply_supply_voltage(self) -> bool:
        value = self.supply_v_entry.get().strip() if hasattr(self, "supply_v_entry") else self.supply_v_var.get().strip()
        try:
            v = float(value)
        except ValueError:
            self._show_validation_error("Invalid supply voltage", ValueError("Supply voltage must be a number, e.g. 24.0"))
            return False
        if not (8.0 <= v <= 35.0):
            self._show_validation_error("Invalid supply voltage", ValueError("Supply voltage must be within SimpleFOC Mini range 8.0–35.0 V."))
            return False
        if self.init_attempted or self.init_verified:
            self._console_write("[GUI BLOCKED] Supply voltage must be set before init. Power-cycle/reconnect before changing it.\n")
            return False
        self.supply_v_var.set(f"{v:.2f}")
        return self.send_command(f"U {v:.2f}")

    def run_v(self) -> None:
        self.set_plot_preset("No-force response", open_after=False)
        self.send_command(f"V {self.v_dir.get()} {self.v_sec.get()} {self.v_effort.get()}")

    def run_v_sanity(self) -> None:
        self.set_plot_preset("No-force response", open_after=True)
        sec = self.v_sec.get()
        effort = self.v_effort.get()
        self.send_command(f"V 1 {sec} {effort}")
        delay_ms = int(max(1.5, float(sec) + 0.8) * 1000) if self._is_float(sec) else 1800
        self.after(delay_ms, lambda: self.send_command_when_idle(f"V -1 {sec} {effort}"))

    def run_foundation_check(self) -> None:
        """Guided acceptance test. Init is sent only once; later checks reuse the existing init state."""
        self.set_plot_preset("No-force response", open_after=True)
        self._summary_set(
            "Foundation Check queued.\n\n"
            "Expected pass: ready flags after init; both directions produce opposite-sign motor delta with nFT=1 and no abort/fault. No fixed rad/s target is assumed.\n"
        )
        sec = self.v_sec.get() or "0.5"
        effort = self.v_effort.get() or "1.5"
        delay_ms = int(max(1.5, float(sec) + 0.8) * 1000) if self._is_float(sec) else 1800

        if self.init_verified:
            self._console_write("[GUI] Foundation Check: init already verified, skipping s/i and running p + ±V.\n")
            self.send_command("p")
            self.after(400, lambda: self.send_command_when_idle(f"V 1 {sec} {effort}"))
            self.after(400 + delay_ms, lambda: self.send_command_when_idle(f"V -1 {sec} {effort}"))
            return

        if self.init_attempted:
            self._console_write("[GUI BLOCKED] Init was attempted but not verified. Do not run V; power-cycle/reconnect before trying init again.\n")
            return

        if not self.apply_supply_voltage():
            return
        self.init_attempted = True
        self.init_in_progress = True
        self._set_init_button_state(False)
        self.after(150, lambda: self.send_command("s"))
        self.after(500, lambda: self.send_command("i", allow_init_command=True))
        self.after(5800, lambda: self.send_command("p"))
        self.after(6400, lambda: self.send_command_when_idle(f"V 1 {sec} {effort}"))
        self.after(6400 + delay_ms, lambda: self.send_command_when_idle(f"V -1 {sec} {effort}"))

    def run_gentle_m_check(self) -> None:
        """Guided M diagnostic: gentle move both directions."""
        self.set_plot_preset("Winch motion diagnostic", open_after=True)
        self._summary_set(
            "Gentle M Check queued.\n\n"
            "This is a diagnostic, not a locked motion primitive. Watch desired angle, measured rotation, position error, q command, and progress. Add nFT manually only when debugging status/faults.\n"
        )
        rad = self.m_rad.get() or "0.30"
        sec = self.m_sec.get() or "8.0"
        effort = self.m_effort.get() or "0.20"
        self.send_command(f"M {rad} {sec} {effort}")
        delay_ms = int(max(2.0, float(sec) + 1.0) * 1000) if self._is_float(sec) else 6500
        self.after(delay_ms, lambda: self.send_command_when_idle(f"M -{str(rad).lstrip('-')} {sec} {effort}"))

    def run_m(self) -> None:
        self.set_plot_preset("Winch motion diagnostic", open_after=False)
        self.send_command(f"M {self.m_rad.get()} {self.m_sec.get()} {self.m_effort.get()}")

    def _set_entry(self, entry: tk.Entry, value: str) -> None:
        entry.delete(0, tk.END)
        entry.insert(0, value)


    def apply_safe_defaults(self) -> None:
        """Conservative defaults for first M diagnostic attempts. Applied values update from Arduino responses."""
        self._summary_set("Safe Defaults queued. Applied values will refresh only from Arduino SET response lines.\n")
        if self.send_command("J 0.03 0.00 0.00 0.00 0.00 0.00"):
            self.after(120, lambda: self.send_command("L 0.20 0.00 0.00 0.00"))
            self.after(240, lambda: self.send_command("D 0.02 0.00"))
            self.after(360, lambda: self.send_command("T 0.00 0.00"))
            self.after(480, lambda: self.send_command("F 0.00 0.00"))
            self.after(600, lambda: self.send_command("A 0.50"))
            self.after(720, lambda: self.send_command("C -1"))


    def apply_working_defaults(self) -> None:
        """Previous working but more aggressive defaults from earlier V/M tests. Applied values update from Arduino responses."""
        self._summary_set("Previous Working Defaults queued. Applied values will refresh only from Arduino SET response lines.\n")
        if self.send_command("J 0.80 0.00 0.00 0.00 0.00 0.00"):
            self.after(120, lambda: self.send_command("L 0.80 0.00 0.00 0.00"))
            self.after(240, lambda: self.send_command("D 0.00 0.00"))
            self.after(360, lambda: self.send_command("T 0.00 0.00"))
            self.after(480, lambda: self.send_command("F 0.30 0.12"))
            self.after(600, lambda: self.send_command("A 3.0"))
            self.after(720, lambda: self.send_command("C -1"))

    def _available_numeric_plot_channels(self) -> set[str]:
        available: set[str] = set()
        for row in self.parsed_rows:
            if row.tag not in {"SPEED_LOG", "MOVE_LOG"}:
                continue
            for key, value in row.values.items():
                if isinstance(value, (int, float)):
                    available.add(str(key))
        return available

    def set_plot_preset(self, preset_name: str, open_after: bool = False) -> None:
        selected = PLOT_PRESETS.get(preset_name)
        if not selected:
            return
        available = self._available_numeric_plot_channels()
        effective = set(selected)
        skipped: set[str] = set()
        if available:
            effective = selected.intersection(available)
            skipped = selected.difference(available)
            # If no collected rows contain this preset yet, keep the intended selection
            # so the user can open the window before the next run.
            if not effective:
                effective = set(selected)
        for key, var in self.plot_vars.items():
            var.set(key in effective)
        note = f"Plot preset selected: {preset_name}."
        if skipped:
            note += " Skipped unavailable channels: " + ", ".join(sorted(skipped)) + "."
        note += " Plot data was not reset.\n"
        self._summary_set(note)
        if open_after:
            self.open_plots()
        else:
            self._refresh_live_plots(force=True)


    def _param_var_map(self) -> dict[str, tk.StringVar]:
        return {
            "p_kp": self.p_kp_var,
            "p_ki": self.p_ki_var,
            "p_kd": self.p_kd_var,
            "v_kp": self.v_kp_var,
            "v_ki": self.v_ki_var,
            "v_kd": self.v_kd_var,
            "pos_out": self.pos_out_var,
            "vel_out": self.vel_out_var,
            "pos_i_lim": self.pos_i_lim_var,
            "vel_i_lim": self.vel_i_lim_var,
            "pos_db": self.pos_db_var,
            "vel_db": self.vel_db_var,
            "pos_tau": self.pos_tau_var,
            "vel_tau": self.vel_tau_var,
            "ff_v": self.ff_v_var,
            "floor_v": self.floor_v_var,
            "slew": self.slew_var,
            "ctrl_sign": self.ctrl_sign_var,
        }

    def _validate_float_values(self, values: dict[str, str]) -> bool:
        for key, value in values.items():
            try:
                float(str(value).strip())
            except Exception:
                messagebox.showerror("Invalid parameter", f"{key} must be numeric. Current value: {value!r}")
                return False
        return True

    def _set_parameter_values_from_names(self, params: dict[str, str]) -> int:
        """Set GUI parameter variables from canonical human-readable names."""
        mapping = {name: key for key, name in PARAM_SPECS}
        vars_ = self._param_var_map()
        updated = 0
        for name, value in params.items():
            if name in mapping:
                try:
                    float(str(value).strip())
                except Exception:
                    continue
                vars_[mapping[name]].set(str(value).strip())
                updated += 1
        return updated

    def _canonical_parameter_text_from_dict(self, params: dict[str, str] | None = None) -> str:
        """Return parameters in the exact Bulk Input TXT profile format."""
        source = params if params is not None else self._current_parameter_snapshot_dict()
        return "\n".join(f"{name}: {source.get(name, '')}" for name in PARAM_NAMES) + "\n"

    def _save_last_applied_parameters_state(self, source: str = "GUI") -> None:
        """Persist last known applied values. No motor command is sent by this method."""
        try:
            self.parameter_state_dir.mkdir(parents=True, exist_ok=True)
            payload = {
                "saved_at": dt.datetime.now().isoformat(timespec="seconds"),
                "application": APP_TITLE,
                "source": source,
                "parameters": self._current_parameter_snapshot_dict(),
                "bulk_input_text": self._canonical_parameter_text_from_dict(),
            }
            self.last_applied_parameters_path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
        except Exception as exc:
            try:
                self._console_write(f"[GUI] Could not save last applied parameter state: {exc}\n")
            except Exception:
                pass

    def _load_last_applied_parameters_on_startup(self) -> str:
        """Load last remembered applied parameters into GUI fields. Does not apply them to firmware."""
        try:
            if not self.last_applied_parameters_path.exists():
                return "No remembered parameter profile found; using built-in GUI defaults."
            payload = json.loads(self.last_applied_parameters_path.read_text(encoding="utf-8"))
            params = payload.get("parameters", {})
            if not isinstance(params, dict):
                return "Remembered parameter file exists but has invalid format; using built-in GUI defaults."
            updated = self._set_parameter_values_from_names({str(k): str(v) for k, v in params.items()})
            saved_at = payload.get("saved_at", "unknown time")
            return f"Loaded {updated} remembered applied parameter(s) from {saved_at}. Not sent to motor automatically."
        except Exception as exc:
            return f"Could not load remembered parameter profile: {exc}"

    def save_applied_parameters_as_txt(self) -> None:
        """Save current GUI/applied parameters as a Bulk Input-compatible TXT profile."""
        try:
            self.parameter_profiles_dir.mkdir(parents=True, exist_ok=True)
        except Exception:
            pass
        path = filedialog.asksaveasfilename(
            parent=self.controller_window if self.controller_window is not None else self,
            title="Save applied parameter profile as TXT",
            initialdir=str(self.parameter_profiles_dir if self.parameter_profiles_dir.exists() else Path.cwd()),
            defaultextension=".txt",
            filetypes=[("Text files", "*.txt"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            Path(path).write_text(self._canonical_parameter_text_from_dict(), encoding="utf-8")
            self._console_write(f"[GUI] Parameter TXT profile saved: {path}\n")
            if hasattr(self, "param_editor_status"):
                self.param_editor_status.config(text=f"Saved applied parameter TXT profile: {Path(path).name}")
        except Exception as exc:
            messagebox.showerror("Save failed", f"Could not save parameter profile:\n{exc}")

    def import_parameter_txt_into_draft(self, draft: dict[str, tk.StringVar]) -> None:
        """Load a Bulk Input-compatible TXT profile into Draft fields only."""
        path = filedialog.askopenfilename(
            parent=self.controller_window if self.controller_window is not None else self,
            title="Import parameter profile TXT into Draft",
            initialdir=str(self.parameter_profiles_dir if self.parameter_profiles_dir.exists() else Path.cwd()),
            filetypes=[("Text files", "*.txt"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            text = Path(path).read_text(encoding="utf-8")
            parsed = self._parse_bulk_parameter_text(text)
        except Exception as exc:
            messagebox.showerror("Import failed", f"Could not import parameter profile:\n{exc}")
            return
        if not parsed:
            messagebox.showinfo("No parameters", "The selected file did not contain valid parameter lines.")
            return
        params_by_name: dict[str, str] = {}
        for key, _name, value in parsed:
            draft[key].set(value)
            params_by_name[PARAM_KEY_TO_NAME[key]] = value
        if getattr(self, "bulk_parameter_text", None) is not None:
            try:
                self.bulk_parameter_text.delete("1.0", tk.END)
                self.bulk_parameter_text.insert(tk.END, self._canonical_parameter_text_from_dict({name: params_by_name.get(name, self._current_parameter_snapshot_dict().get(name, "")) for name in PARAM_NAMES}))
            except tk.TclError:
                pass
        if hasattr(self, "param_editor_status"):
            self.param_editor_status.config(text=f"Imported {len(params_by_name)} parameter(s) into Draft from {Path(path).name}. Not applied yet.")
        self._console_write(f"[GUI] Parameter TXT profile imported into Draft only: {path}\n")

    def _snapshot_text(self) -> str:
        return "\n".join(
            f"{name}: {self._param_var_map()[key].get()}"
            for key, name in PARAM_SPECS
        )
    def _current_parameter_snapshot_dict(self) -> dict[str, str]:
        vars_ = self._param_var_map()
        return {name: vars_[key].get() for key, name in PARAM_SPECS}

    def _parameter_lines_from_dict(self, params: dict[str, str], *, only_names: list[str] | None = None) -> str:
        names = only_names if only_names is not None else PARAM_NAMES
        return "\n".join(f"{name}: {params[name]}" for name in names if name in params)

    def _format_recommendation(self, changes: dict[str, str]) -> str:
        if not changes:
            return "No parameter change recommended."
        return "Recommended parameter changes:\n" + self._parameter_lines_from_dict(changes, only_names=[n for n in PARAM_NAMES if n in changes])

    def copy_latest_recommendation(self) -> None:
        text = self.latest_recommendation_text.strip() or "No parameter change recommended."
        self.clipboard_clear()
        self.clipboard_append(text)
        self.update_idletasks()
        self._console_write("[GUI] Latest parameter recommendation copied to clipboard.\n")

    def _safe_max_voltage_estimate(self) -> tuple[str, str]:
        rows = [r for r in self.metrics_rows if r.get("tag") == "SPEED_RESULT" and r.get("fault") == "0"]
        good_plus: list[float] = []
        good_minus: list[float] = []
        for r in rows:
            verdict = str(r.get("verdict", ""))
            if verdict not in {"FOUNDATION_PASS", "BREAKAWAY_FOUND"}:
                continue
            if str(r.get("excessive_jump", "0")) in {"1", "1.0"}:
                continue
            effort = self._float_or_none(r.get("requested_effort_v")) or self._float_or_none(r.get("effort_v"))
            if effort is None:
                continue
            direction = self._float_or_none(r.get("direction")) or 0.0
            if direction > 0:
                good_plus.append(effort)
            elif direction < 0:
                good_minus.append(effort)
        return (f"{max(good_plus):.3f}" if good_plus else "not characterized", f"{max(good_minus):.3f}" if good_minus else "not characterized")

    def _controller_limits_text(self) -> str:
        params = self._current_parameter_snapshot_dict()
        pulse_q = self.pulse_breakaway_candidate or "not characterized"
        qmax_plus, qmax_minus = self._safe_max_voltage_estimate()
        radius = self.drum_radius_mm_var.get() if hasattr(self, "drum_radius_mm_var") else "not set"
        force_enabled = "true" if getattr(self, "force_sensor_enabled_var", tk.BooleanVar(value=False)).get() else "false"
        lines = [
            "# MotorSuite controller_limits.yaml",
            "system:",
            f"  tool_version: \"{APP_TITLE}\"",
            "  control_mode: \"simplefoc_torque_voltage\"",
            "  current_sensing: false",
            "  human_test_ready: false",
            "test_context:",
            f"  load_condition: \"{self.load_condition_var.get() if hasattr(self, 'load_condition_var') else 'unknown'}\"",
            f"  load_notes: \"{self.load_notes_var.get() if hasattr(self, 'load_notes_var') else ''}\"",
            f"  supply_voltage_V: {self.supply_v_var.get()}",
            f"  drum_radius_mm: {radius}",
            "motor:",
            f"  control_sign: {params.get('Control Sign', self.ctrl_sign_var.get())}",
            "voltage_effort_limits:",
            f"  q_voltage_min_effective: \"{pulse_q}\"",
            f"  q_voltage_max_safe_forward_V: \"{qmax_plus}\"",
            f"  q_voltage_max_safe_reverse_V: \"{qmax_minus}\"",
            f"  q_voltage_absolute_firmware_cap_V: {FIRMWARE_CONTINUOUS_MAX_Q_V:.2f}",
            f"  q_slew_rate_safe_V_per_s: {params.get('Q-command Slew Rate', self.slew_var.get())}",
            f"  drive_floor_V: {params.get('Drive Floor Voltage', self.floor_v_var.get())}",
            "motion_bounds:",
            f"  cable_mm_per_motor_rad: {radius}",
            "  no_force_angle_abort_rad: disabled",
            f"  force_mode_max_delta_abort_rad: {self.max_speed_delta_abort_rad.get() if hasattr(self, 'max_speed_delta_abort_rad') else 'not set'}",
            f"  gentle_m_diagnostic_target_rad: {self.m_baseline_target.get()}",
            f"  gentle_m_diagnostic_duration_s: {self.m_baseline_duration.get()}",
            "force_sensor:",
            f"  enabled: {force_enabled}",
            f"  zero_raw: {self.force_zero_raw_var.get() if hasattr(self, 'force_zero_raw_var') else '0'}",
            f"  newton_per_raw_count: {self.force_n_per_raw_var.get() if hasattr(self, 'force_n_per_raw_var') else '0'}",
            f"  peak_abort_N: {self.force_peak_abort_n_var.get() if hasattr(self, 'force_peak_abort_n_var') else 'not set'}",
            "notes:",
            "  - q_voltage is an effort command, not measured torque/current/force.",
            "  - Safe limits are valid only for the stored load_condition and mechanical setup.",
            "  - If a tension sensor is used, these q-voltage values are PID output/safety limits, not proof of assistance safety.",
        ]
        return "\n".join(lines)

    def copy_controller_limits_recommendation(self) -> None:
        text = self._controller_limits_text()
        self.clipboard_clear()
        self.clipboard_append(text)
        self.update_idletasks()
        self.latest_recommendation_text = text + "\n\n" + (self.latest_recommendation_text or "")
        self._summary_write("\nController limits copied to clipboard:\n" + text + "\n")
        self._console_write("[GUI] Controller limits proposal copied to clipboard.\n")
    def _text_widget_is_alive(self, widget) -> bool:
        try:
            return widget is not None and bool(widget.winfo_exists())
        except tk.TclError:
            return False

    def _refresh_applied_snapshot_widget(self) -> None:
        if not self._text_widget_is_alive(self.applied_snapshot_text):
            self.applied_snapshot_text = None
            return
        try:
            self.applied_snapshot_text.delete("1.0", tk.END)
            self.applied_snapshot_text.insert(tk.END, self._snapshot_text())
        except tk.TclError:
            # The parameter-editor Toplevel can be closed while serial lines are still
            # updating applied values. Drop the stale widget reference instead of
            # killing the GUI polling loop.
            self.applied_snapshot_text = None


    def copy_applied_parameter_snapshot(self) -> None:
        text = self._snapshot_text()
        self.clipboard_clear()
        self.clipboard_append(text)
        self.update_idletasks()
        self._console_write("[GUI] Applied parameter snapshot copied to clipboard.\n")

    def _update_applied_params_from_parsed(self, parsed: ParsedLine) -> None:
        values = parsed.values
        updated = False
        mapping = {
            "kpPos": self.p_kp_var, "kiPos": self.p_ki_var, "kdPos": self.p_kd_var,
            "kpVel": self.v_kp_var, "kiVel": self.v_ki_var, "kdVel": self.v_kd_var,
            "pidPosOutLimitV": self.pos_out_var, "pidVelOutLimitV": self.vel_out_var,
            "posOutV": self.pos_out_var, "velOutV": self.vel_out_var,
            "posIntegralLimit": self.pos_i_lim_var, "velIntegralLimit": self.vel_i_lim_var,
            "posDeadbandRad": self.pos_db_var, "velDeadbandRadS": self.vel_db_var,
            "posDerivativeTauS": self.pos_tau_var, "velDerivativeTauS": self.vel_tau_var,
            "ffV": self.ff_v_var, "driveFloorV": self.floor_v_var,
            "qSlewRateVPerS": self.slew_var,
            "controlSign": self.ctrl_sign_var,
        }
        for key, var in mapping.items():
            if key in values:
                val = values[key]
                if isinstance(val, float):
                    # Keep compact but stable display formatting.
                    if key == "controlSign":
                        text = str(int(round(val)))
                    elif abs(val) >= 10:
                        text = f"{val:.2f}".rstrip("0").rstrip(".")
                    else:
                        text = f"{val:.4f}".rstrip("0").rstrip(".")
                else:
                    text = str(val)
                var.set(text)
                updated = True
        if updated:
            self._refresh_applied_snapshot_widget()
            self._save_last_applied_parameters_state(source=f"firmware:{parsed.tag}")
            if hasattr(self, "param_editor_status"):
                try:
                    self.param_editor_status.config(text=f"Applied values refreshed from Arduino line: {parsed.tag}; saved as latest local profile")
                except Exception:
                    pass

    def apply_pid_gains_from_values(self, values: dict[str, str]) -> bool:
        if not self._validate_float_values(values):
            return False
        return self.send_command(f"J {values['p_kp']} {values['p_ki']} {values['p_kd']} {values['v_kp']} {values['v_ki']} {values['v_kd']}")

    def apply_pid_limits_from_values(self, values: dict[str, str]) -> bool:
        if not self._validate_float_values(values):
            return False
        return self.send_command(f"L {values['pos_out']} {values['vel_out']} {values['pos_i_lim']} {values['vel_i_lim']}")

    def apply_deadbands_from_values(self, values: dict[str, str]) -> bool:
        if not self._validate_float_values(values):
            return False
        return self.send_command(f"D {values['pos_db']} {values['vel_db']}")

    def apply_taus_from_values(self, values: dict[str, str]) -> bool:
        if not self._validate_float_values(values):
            return False
        return self.send_command(f"T {values['pos_tau']} {values['vel_tau']}")

    def apply_feedforward_from_values(self, values: dict[str, str]) -> bool:
        if not self._validate_float_values(values):
            return False
        return self.send_command(f"F {values['ff_v']} {values['floor_v']}")

    def apply_slew_from_values(self, values: dict[str, str]) -> bool:
        if not self._validate_float_values(values):
            return False
        return self.send_command(f"A {values['slew']}")

    def apply_control_sign_from_values(self, values: dict[str, str]) -> bool:
        if not self._validate_float_values(values):
            return False
        sign = str(values['ctrl_sign']).strip()
        try:
            sign_int = int(float(sign))
        except Exception:
            messagebox.showerror("Invalid control sign", "Control Sign must be 1 or -1.")
            return False
        if sign_int not in {-1, 1}:
            messagebox.showerror("Invalid control sign", "Control Sign must be 1 or -1.")
            return False
        return self.send_command(f"C {sign_int}")













    def apply_deadband_filter_group(self, draft: dict[str, tk.StringVar]) -> None:
        if self.apply_deadbands_from_values({k: draft[k].get() for k in ["pos_db", "vel_db"]}):
            self.after(140, lambda: self.apply_taus_from_values({k: draft[k].get() for k in ["pos_tau", "vel_tau"]}))

    def apply_motion_shaping_group(self, draft: dict[str, tk.StringVar]) -> None:
        if self.apply_feedforward_from_values({k: draft[k].get() for k in ["ff_v", "floor_v"]}):
            self.after(140, lambda: self.apply_slew_from_values({"slew": draft["slew"].get()}))
            self.after(280, lambda: self.apply_control_sign_from_values({"ctrl_sign": draft["ctrl_sign"].get()}))

    def apply_all_draft_changes(self, draft: dict[str, tk.StringVar]) -> None:
        self.apply_pid_gains_from_values({k: draft[k].get() for k in ["p_kp","p_ki","p_kd","v_kp","v_ki","v_kd"]})
        self.after(120, lambda: self.apply_pid_limits_from_values({k: draft[k].get() for k in ["pos_out","vel_out","pos_i_lim","vel_i_lim"]}))
        self.after(240, lambda: self.apply_deadbands_from_values({k: draft[k].get() for k in ["pos_db","vel_db"]}))
        self.after(360, lambda: self.apply_taus_from_values({k: draft[k].get() for k in ["pos_tau","vel_tau"]}))
        self.after(480, lambda: self.apply_feedforward_from_values({k: draft[k].get() for k in ["ff_v","floor_v"]}))
        self.after(600, lambda: self.apply_slew_from_values({"slew": draft["slew"].get()}))
        self.after(720, lambda: self.apply_control_sign_from_values({"ctrl_sign": draft["ctrl_sign"].get()}))
        self._summary_set("Apply All Draft Changes queued. Applied values will refresh from Arduino SET response lines.\n")

    def apply_pid_gains(self) -> None:
        self.apply_pid_gains_from_values({"p_kp": self.p_kp_var.get(), "p_ki": self.p_ki_var.get(), "p_kd": self.p_kd_var.get(), "v_kp": self.v_kp_var.get(), "v_ki": self.v_ki_var.get(), "v_kd": self.v_kd_var.get()})

    def apply_pid_limits(self) -> None:
        self.apply_pid_limits_from_values({"pos_out": self.pos_out_var.get(), "vel_out": self.vel_out_var.get(), "pos_i_lim": self.pos_i_lim_var.get(), "vel_i_lim": self.vel_i_lim_var.get()})

    def apply_deadbands(self) -> None:
        self.apply_deadbands_from_values({"pos_db": self.pos_db_var.get(), "vel_db": self.vel_db_var.get()})

    def apply_taus(self) -> None:
        self.apply_taus_from_values({"pos_tau": self.pos_tau_var.get(), "vel_tau": self.vel_tau_var.get()})

    def apply_feedforward(self) -> None:
        self.apply_feedforward_from_values({"ff_v": self.ff_v_var.get(), "floor_v": self.floor_v_var.get()})

    def apply_slew(self) -> None:
        self.apply_slew_from_values({"slew": self.slew_var.get()})

    def apply_control_sign(self) -> None:
        self.apply_control_sign_from_values({"ctrl_sign": self.ctrl_sign_var.get()})


    def _parse_csv_floats(self, text: str) -> list[float]:
        out: list[float] = []
        for item in text.replace(";", ",").split(","):
            item = item.strip()
            if not item:
                continue
            out.append(float(item))
        return out

    def _parse_positive_float_list(self, text: str, label: str) -> list[float]:
        try:
            values = self._parse_csv_floats(text)
        except Exception as exc:
            raise ValueError(f"{label}: enter numeric list values") from exc
        if not values:
            raise ValueError(f"{label}: at least one value is required.")
        if any(v <= 0 for v in values):
            raise ValueError(f"{label}: all values must be positive.")
        return values

    def _parse_nonnegative_float_list(self, text: str, label: str) -> list[float]:
        try:
            values = self._parse_csv_floats(text)
        except Exception as exc:
            raise ValueError(f"{label}: enter numeric list values.") from exc
        if not values:
            raise ValueError(f"{label}: at least one value is required.")
        if any(v < 0 for v in values):
            raise ValueError(f"{label}: values must be >= 0.")
        return values

    def _parse_positive_int_list(self, text: str, label: str) -> list[int]:
        try:
            raw = self._parse_csv_floats(text)
        except Exception as exc:
            raise ValueError(f"{label}: enter positive integer list values") from exc
        if not raw:
            raise ValueError(f"{label}: at least one value is required.")
        values = [int(round(v)) for v in raw]
        if any(v <= 0 for v in values):
            raise ValueError(f"{label}: all values must be positive integers.")
        return values

    def _parse_positive_float(self, text: str, label: str) -> float:
        try:
            v = float(str(text).strip())
        except Exception as exc:
            raise ValueError(f"{label}: enter a positive number.") from exc
        if v <= 0:
            raise ValueError(f"{label}: value must be positive.")
        return v

    def _parse_nonnegative_float(self, text: str, label: str) -> float:
        try:
            v = float(str(text).strip())
        except Exception as exc:
            raise ValueError(f"{label}: enter a number.") from exc
        if v < 0:
            raise ValueError(f"{label}: value must be >= 0.")
        return v

    def _parse_positive_int(self, text: str, label: str) -> int:
        try:
            v = int(round(float(str(text).strip())))
        except Exception as exc:
            raise ValueError(f"{label}: enter a positive integer.") from exc
        if v <= 0:
            raise ValueError(f"{label}: value must be >= 1.")
        return v

    def _show_validation_error(self, title: str, exc: Exception) -> None:
        messagebox.showerror(title, str(exc))

    def _selected_test_config_snapshot(self) -> dict[str, str]:
        def get(name: str, default: str = "") -> str:
            var = getattr(self, name, None)
            return var.get() if hasattr(var, "get") else default

        def sweep(prefix: str, start_name: str, stop_name: str, step_name: str, *, integer: bool = False, max_count: int = 50, domain: str = "positive", decimals: int | None = None) -> dict[str, str]:
            start_var = getattr(self, start_name)
            stop_var = getattr(self, stop_name)
            step_var = getattr(self, step_name)
            out = {
                f"{prefix} sweep": self._sweep_definition_text(start_var, stop_var, step_var),
                f"{prefix} Start": start_var.get(),
                f"{prefix} Stop": stop_var.get(),
                f"{prefix} Step": step_var.get(),
            }
            try:
                values = self._generate_sweep_values(start_var.get(), stop_var.get(), step_var.get(), prefix, integer=integer, max_count=max_count, domain=domain)
                out[f"{prefix} generated"] = self._values_csv(values, decimals=decimals)
                out[f"{prefix} count"] = str(len(values))
            except Exception as exc:
                out[f"{prefix} generated"] = f"INVALID: {exc}"
                out[f"{prefix} count"] = "0"
            return out

        data: dict[str, str] = {
            "Supply voltage [V]": self.supply_v_var.get(),
            "Load condition": get("load_condition_var"),
            "Load notes": get("load_notes_var"),
            "Drum radius [mm]": get("drum_radius_mm_var"),
            "Force-mode V max delta abort [rad, 0=off]": get("max_speed_delta_abort_rad"),
            "Motor pole pairs": get("motor_pole_pairs_var"),
            "Motor phase resistance [ohm]": get("motor_phase_resistance_ohm_var"),
            "Motor KV [rpm/V]": get("motor_kv_rpm_per_v_var"),
            "Force sensor enabled": "1" if getattr(self, "force_sensor_enabled_var", tk.BooleanVar(value=False)).get() else "0",
            "Force zero raw": get("force_zero_raw_var"),
            "Force N/raw": get("force_n_per_raw_var"),
            "Force peak abort [N]": get("force_peak_abort_n_var"),
            "V Benchmark Effort [V]": get("auto_v_benchmark_effort"),
            "V Benchmark Duration [s]": get("auto_v_benchmark_duration"),
            "V Benchmark Repeats": get("auto_v_benchmark_repeats"),
            "Settle after pulse [ms]": get("pulse_settle_ms"),
            "Pulse repeats per condition": get("pulse_repeats"),
            "Pulse motion threshold [rad]": get("pulse_motion_threshold_rad"),
            "Force-mode pulse max delta per pulse [rad]": get("pulse_max_delta_rad"),
            "Firmware pulse max q [V]": f"{FIRMWARE_PULSE_MAX_Q_V:.2f}",
            "Continuous Q duration [s]": get("continuous_q_duration"),
            "Continuous Q repeats": get("continuous_q_repeats"),
            "Gentle Winch target [rad]": get("m_baseline_target"),
            "Gentle Winch duration [s]": get("m_baseline_duration"),
            "Gentle Winch max q [V]": get("m_baseline_effort"),
            "Gentle Winch repeats": get("m_baseline_repeats"),
            "Removed legacy no-force controls": "Deadband/Effort Sweep, Gain Sweep, FF/Floor/Slew Sweep, visible PID editor",
            "Repeatability profile/source": get("repeatability_profile_source"),
            "Repeatability M target [rad]": get("repeat_m_target"),
            "Repeatability M duration [s]": get("repeat_m_duration"),
            "Repeatability max q [V]": get("repeat_m_effort"),
            "Repeatability repeats": get("repeat_repeats"),
        }
        data.update(sweep("Pulse q [V]", "pulse_q_start", "pulse_q_stop", "pulse_q_step", max_count=20, domain="positive", decimals=3))
        data.update(sweep("Pulse duration [ms]", "pulse_duration_start", "pulse_duration_stop", "pulse_duration_step", integer=True, max_count=20, domain="positive"))
        data.update(sweep("Continuous Q effort [V]", "continuous_q_start", "continuous_q_stop", "continuous_q_step", max_count=50, domain="positive"))
        return data

    def _selected_test_config_text(self) -> str:
        return "\n".join(f"{k}: {v}" for k, v in self._selected_test_config_snapshot().items())

    def _range_values(self, start_text: str, end_text: str, step_text: str) -> list[float]:
        return [float(v) for v in self._generate_sweep_values(start_text, end_text, step_text, "Sweep", integer=False, max_count=200, domain="positive")]

    def _automation_log(self, text: str) -> None:
        line = f"[{time.strftime('%H:%M:%S')}] {text}\n"
        if self.autotune_status_text is not None:
            self.autotune_status_text.insert(tk.END, line)
            self.autotune_status_text.see(tk.END)
        self._history_write(f"AUTO {text}")

    def _is_motion_result_command(self, cmd: str) -> bool:
        return cmd.strip().upper().startswith(("V ", "VA ", "M ", "PB "))

    def _update_automation_active_params_from_command(self, cmd: str) -> None:
        parts = cmd.strip().split()
        if not parts:
            return
        c = parts[0].upper()
        try:
            if c == "J" and len(parts) >= 7:
                for name, val in zip(["Position Kp", "Position Ki", "Position Kd", "Velocity Kp", "Velocity Ki", "Velocity Kd"], parts[1:7]):
                    self.automation_active_params[name] = val
            elif c == "L" and len(parts) >= 5:
                for name, val in zip(["Max Position Correction Voltage", "Max Velocity Correction Voltage", "Position Integral Limit", "Velocity Integral Limit"], parts[1:5]):
                    self.automation_active_params[name] = val
            elif c == "D" and len(parts) >= 3:
                self.automation_active_params["Position Deadband"] = parts[1]
                self.automation_active_params["Velocity Deadband"] = parts[2]
            elif c == "T" and len(parts) >= 3:
                self.automation_active_params["Position Derivative Filter Tau"] = parts[1]
                self.automation_active_params["Velocity Derivative Filter Tau"] = parts[2]
            elif c == "F" and len(parts) >= 3:
                self.automation_active_params["Feedforward Voltage"] = parts[1]
                self.automation_active_params["Drive Floor Voltage"] = parts[2]
            elif c == "A" and len(parts) >= 2:
                self.automation_active_params["Q-command Slew Rate"] = parts[1]
            elif c == "C" and len(parts) >= 2:
                self.automation_active_params["Control Sign"] = parts[1]
        except Exception:
            return

    def _step(self, label: str, cmd: str, delay_ms: int, **context: object) -> dict[str, object]:
        merged: dict[str, object] = {}
        try:
            merged.update(self._context_metadata())
        except Exception:
            pass
        merged.update(context)
        return {"label": label, "cmd": cmd, "delay_ms": delay_ms, "context": {k: str(v) for k, v in merged.items()}}
    def _start_automation(self, name: str, steps: list[dict[str, object] | tuple[str, str, int]]) -> None:
        if self.automation_active:
            messagebox.showwarning("Automation already active", "Wait until the current automated test sequence finishes.")
            return
        if not steps:
            return
        normalized: list[dict[str, object]] = []
        for item in steps:
            if isinstance(item, dict):
                normalized.append(item)
            else:
                label, cmd, post_delay_ms = item
                normalized.append({"label": label, "cmd": cmd, "delay_ms": post_delay_ms, "context": {}})
        self.automation_active = True
        self.automation_name = name
        normalized.insert(0, {"label": "Read firmware status", "cmd": "p", "delay_ms": 350, "context": {}})
        self.automation_steps = normalized  # type: ignore[assignment]
        self.automation_session_id = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.automation_start_metric_index = len(self.metrics_rows)
        self.automation_trial_counter = 0
        self.automation_active_params = self._current_parameter_snapshot_dict()
        self.pending_trial_context = {}
        self.latest_recommendation_text = ""
        self._automation_log(f"START {name}: {len(normalized)} queued commands")
        self._summary_set(f"Automation started: {name}\nQueued commands: {len(normalized)}\nWorkflow state before run:\n{self._workflow_state_text()}\n\nMetrics and recommendations will update as Arduino result lines arrive.\n")
        self._run_next_automation_step()
    def _run_next_automation_step(self) -> None:
        if not self.automation_steps:
            self.automation_active = False
            self._automation_log(f"DONE {self.automation_name}")
            self._finalize_automation_summary()
            return
        step = self.automation_steps.pop(0)
        if isinstance(step, tuple):
            label, cmd, post_delay_ms = step
            context: dict[str, str] = {}
        else:
            label = str(step.get("label", "command"))
            cmd = str(step.get("cmd", ""))
            post_delay_ms = int(step.get("delay_ms", 300))
            raw_context = step.get("context", {})
            context = {str(k): str(v) for k, v in raw_context.items()} if isinstance(raw_context, dict) else {}

        self._automation_log(f"SEND {label}: {cmd}")
        self._update_automation_active_params_from_command(cmd)
        if self._is_motion_result_command(cmd):
            self.automation_trial_counter += 1
            trial_context = dict(self.automation_active_params)
            trial_context.update(context)
            trial_context.setdefault("trial_id", str(self.automation_trial_counter))
            trial_context.setdefault("candidate_id", context.get("candidate_id", "manual"))
            trial_context.setdefault("command_sent", cmd)
            self.pending_trial_context = trial_context
        self.send_command_when_idle(cmd)
        self.after(max(200, post_delay_ms), self._run_next_automation_step)
    def _motion_delay_ms(self, duration_s: str, margin_s: float = 0.9) -> int:
        try:
            return int((float(duration_s) + margin_s) * 1000)
        except Exception:
            return 2000

    def _current_aggressiveness_flags(self, *, rad: str, sec: str, effort: str, kp: str | float | None = None) -> list[str]:
        flags: list[str] = []
        r = abs(self._float_or_none(rad) or 0.0)
        d = self._float_or_none(sec) or 0.0
        e = self._float_or_none(effort) or 0.0
        k = self._float_or_none(kp if kp is not None else self.p_kp_var.get()) or 0.0
        if d < 3.0:
            flags.append("duration < 3 s")
        if d > 8.0:
            flags.append("duration > conservative default 8 s")
        if r > 0.30:
            flags.append("target angle above conservative default 0.30 rad")
        if r >= 1.0:
            flags.append("abs(target_rad) >= 1.0")
        if e > 0.20:
            flags.append("max q above conservative default 0.20 V")
        if e >= 0.8:
            flags.append("effort >= 0.8 V")
        if k >= 0.2:
            flags.append("Position Kp >= 0.2")
        return flags

    def _confirm_if_not_characterized(self, sweep_name: str) -> bool:
        if not self.pulse_breakaway_passed:
            return messagebox.askyesno(
                f"{sweep_name} before pulse breakaway",
                "Pulse Breakaway Sweep has not found a repeatable bidirectional small-step region.\n\n"
                "Continue only as an advanced diagnostic?",
            )
        if self.deadband_characterized:
            return True
        return messagebox.askyesno(
            f"{sweep_name} blocked until characterization",
            "Deadband characterization has not been completed. This sweep may produce misleading results.\n\n"
            "Default action is to stop here. Continue only as an advanced override?"
        )

    def _confirm_large_generated_count(self, title: str, count: int, *, limit: int = 120) -> bool:
        if count <= limit:
            return True
        return messagebox.askyesno(
            "Large generated test matrix",
            f"{title} will run {count} generated test actions/repeats.\n\n"
            "Continue only if the bench setup is safe and you have enough time to supervise it.",
        )

    def _confirm_aggressiveness(self, *, sweep_name: str, rad: str, sec: str, effort: str, kp: str | float | None = None) -> bool:
        flags = self._current_aggressiveness_flags(rad=rad, sec=sec, effort=effort, kp=kp)
        if not flags:
            return True
        return messagebox.askyesno(
            f"Confirm {sweep_name} settings",
            "These settings exceed conservative defaults or normal characterization limits:\n- " + "\n- ".join(flags) + "\n\nContinue only if the bench setup is mechanically safe."
        )

    def _workflow_gate_for_later_sweep(self, sweep_name: str) -> bool:
        if sweep_name in {"Gain Sweep", "FF/Floor/Slew Sweep", "Repeatability Validation"} and not self.pulse_breakaway_passed:
            messagebox.showwarning(
                f"{sweep_name} blocked",
                "Pulse Breakaway Sweep has not found a repeatable bidirectional controlled_step region.\n\n"
                "Do not run automated tuning from unvalidated excitation data.",
            )
            return False
        if sweep_name == "Gain Sweep":
            if self.deadband_characterized:
                return True
            return messagebox.askyesno(
                "Gain Sweep blocked",
                "Deadband / Effort Sweep has not produced a valid bidirectional candidate.\n\n"
                "Default action is to stop here. Continue only as an advanced override?",
            )
        if sweep_name == "FF/Floor/Slew Sweep":
            if self.gentle_m_passed:
                return True
            return messagebox.askyesno(
                "FF/Floor/Slew Sweep blocked",
                "Gentle M Baseline has not passed in both directions.\n\n"
                "Default action is to stop here. Continue only as an advanced override?",
            )
        if sweep_name == "Repeatability Validation":
            if self.recommended_candidate_available:
                return True
            return messagebox.askyesno(
                "Repeatability blocked",
                "No recommended candidate is available yet. Run characterization/sweep and apply a recommendation first.\n\n"
                "Default action is to stop here. Continue only as an advanced override?",
            )
        return self._confirm_if_not_characterized(sweep_name)

    def _update_workflow_flags_from_rows(self, rows: list[dict[str, str]]) -> None:
        if not rows:
            return
        self._annotate_bidirectional_candidates(rows)
        test_type = rows[-1].get("test_type", self.automation_name)
        speed_rows = [r for r in rows if r.get("tag") == "SPEED_RESULT" and r.get("fault") == "0"]
        move_rows = [r for r in rows if r.get("tag") == "MOVE_RESULT" and r.get("fault") == "0"]
        if test_type in {"V Benchmark", "Voltage Sweep", "Q Effort / Breakaway Sweep"} and speed_rows:
            # Known convention for the current hardware/control sign:
            # V 1  -> measured delta must be positive.
            # V -1 -> measured delta must be negative.
            moving_rows = [r for r in speed_rows if abs(self._float_or_none(r.get("delta_rad")) or 0.0) > 0.03]
            valid_plus = any((self._float_or_none(r.get("direction")) or 0.0) > 0 and (self._float_or_none(r.get("delta_rad")) or 0.0) > 0 for r in moving_rows)
            valid_minus = any((self._float_or_none(r.get("direction")) or 0.0) < 0 and (self._float_or_none(r.get("delta_rad")) or 0.0) < 0 for r in moving_rows)
            failed_sign = any(r.get("verdict") == "SIGN_FAIL" for r in speed_rows)
            if valid_plus and valid_minus and not failed_sign:
                self.foundation_v_passed = True
                self.sign_validated = True
            elif failed_sign:
                self.sign_validated = False
        if test_type == "Pulse Breakaway Sweep":
            best_pulse = self._best_bidirectional_pulse_candidate(rows)
            if best_pulse:
                self.pulse_breakaway_passed = True
                self.pulse_breakaway_candidate = f"{best_pulse['pulse_ms']} ms @ {float(best_pulse['requested_q_v']):.3f} V"
        if test_type == "Q Effort / Breakaway Sweep" and speed_rows:
            pairs = self._analyze_breakaway_candidates(speed_rows)
            valid_pairs = [pair for pair in pairs.values() if pair.get("valid")]
            if valid_pairs:
                best = sorted(valid_pairs, key=lambda pair: float(pair.get("effort") or 999.0))[0]
                effort = float(best.get("effort") or 0.0)
                self.breakaway_characterized = True
                self.breakaway_plus_v = effort
                self.breakaway_minus_v = effort
        if test_type == "Deadband / Effort Sweep" and move_rows:
            pairs = self._analyze_bidirectional_candidates(move_rows)
            if any(pair.get("valid") for pair in pairs.values()):
                self.deadband_characterized = True
                self.gain_sweep_allowed = True
        if test_type == "Gentle Winch Motion Diagnostic" and move_rows:
            pairs = self._analyze_bidirectional_candidates(move_rows, require_stable=True)
            if any(pair.get("valid") for pair in pairs.values()):
                self.gentle_m_passed = True
        if test_type == "Repeatability Validation" and move_rows:
            pairs = self._analyze_bidirectional_candidates(move_rows, require_stable=True)
            if pairs and all(pair.get("valid") for pair in pairs.values()):
                self.repeatability_allowed = True

    def _workflow_state_text(self) -> str:
        states = [
            ("foundation_v_passed", self.foundation_v_passed),
            ("sign_validated", self.sign_validated),
            ("pulse_breakaway_passed", self.pulse_breakaway_passed),
            ("pulse_breakaway_candidate", self.pulse_breakaway_candidate or "none"),
            ("breakaway_characterized", self.breakaway_characterized),
            ("deadband_characterized", self.deadband_characterized),
            ("gentle_m_passed", self.gentle_m_passed),
            ("gain_sweep_allowed", self.gain_sweep_allowed),
            ("repeatability_allowed", self.repeatability_allowed),
        ]
        return "\n".join(f"{name}: {1 if isinstance(value, bool) and value else (0 if isinstance(value, bool) else value)}" for name, value in states)

    def run_auto_v_benchmark(self) -> None:
        self.set_plot_preset("No-force response", open_after=True)
        try:
            sec = self._parse_positive_float(self.auto_v_benchmark_duration.get(), "V benchmark duration [s]")
            effort = self._parse_positive_float(self.auto_v_benchmark_effort.get(), "V benchmark effort [V]")
            repeats = self._parse_positive_int(self.auto_v_benchmark_repeats.get(), "V benchmark repeats")
        except ValueError as exc:
            self._show_validation_error("Invalid V Benchmark settings", exc)
            return
        delay = self._motion_delay_ms(f"{sec:g}")
        steps: list[dict[str, object]] = []
        for i in range(1, repeats + 1):
            steps.append(self._step("V + benchmark", f"V 1 {sec:g} {effort:g}", delay, test_type="V Benchmark", sweep_name="V Benchmark", candidate_id=f"V+ repeat {i}", direction="1", duration_s=f"{sec:g}", effort_v=f"{effort:g}", config_v_benchmark_effort_v=f"{effort:g}", config_v_benchmark_duration_s=f"{sec:g}", config_v_benchmark_repeats=str(repeats), no_force_restrictions="none"))
            steps.append(self._step("V - benchmark", f"V -1 {sec:g} {effort:g}", delay, test_type="V Benchmark", sweep_name="V Benchmark", candidate_id=f"V- repeat {i}", direction="-1", duration_s=f"{sec:g}", effort_v=f"{effort:g}", config_v_benchmark_effort_v=f"{effort:g}", config_v_benchmark_duration_s=f"{sec:g}", config_v_benchmark_repeats=str(repeats), no_force_restrictions="none"))
        self._start_automation("V Benchmark", steps)


    def run_auto_pulse_breakaway_sweep(self) -> None:
        """Default low-effort direct q-axis pulse breakaway characterization."""
        if not self.sign_validated:
            if not messagebox.askyesno(
                "Sign validation not completed",
                "V Benchmark has not validated the required convention:\n"
                "V 1 -> positive measured delta, V -1 -> negative measured delta.\n\n"
                "Pulse Breakaway Sweep should normally run after V Benchmark. Continue as an advanced diagnostic?",
            ):
                return
        try:
            q_candidates = self._sweep_values_float(self.pulse_q_start, self.pulse_q_stop, self.pulse_q_step, "Pulse q [V]", max_count=20, domain="positive")
            pulse_candidates = self._sweep_values_int(self.pulse_duration_start, self.pulse_duration_stop, self.pulse_duration_step, "Pulse duration [ms]", max_count=20, domain="positive")
            settle_ms = self._parse_positive_int(self.pulse_settle_ms.get(), "Settle after pulse [ms]")
            repeats = self._parse_positive_int(self.pulse_repeats.get(), "Repeats per condition")
            motion_threshold = self._parse_positive_float(self.pulse_motion_threshold_rad.get(), "Motion threshold [rad]")
            if settle_ms < 100:
                raise ValueError("Settle after pulse [ms]: must be >= 100.")
        except ValueError as exc:
            self._show_validation_error("Invalid Pulse Breakaway settings", exc)
            return
        pulse_firmware_max_q = FIRMWARE_PULSE_MAX_Q_V
        over_limit = [q for q in q_candidates if q > pulse_firmware_max_q + 1e-9]
        if over_limit:
            self._show_validation_error(
                "Invalid Pulse Breakaway q sweep",
                ValueError(
                    f"Pulse q [V] generated values exceed the firmware q-voltage cap of {FIRMWARE_PULSE_MAX_Q_V:.2f} V. "
                    "The firmware would clamp them, making the sweep misleading. "
                    "Reduce Stop/Step or change the firmware electrical cap deliberately. "
                    f"Generated max: {max(over_limit):.3f} V."
                ),
            )
            return
        steps: list[dict[str, object]] = []
        q_values_text = ", ".join(f"{q:.3f}" for q in q_candidates)
        pulse_ms_text = ", ".join(str(ms) for ms in pulse_candidates)
        for pulse_ms in pulse_candidates:
            for q_v in q_candidates:
                for direction in [1, -1]:
                    cid = f"pulse {pulse_ms} ms {q_v:.3f} V"
                    cmd = f"PB {direction} {pulse_ms} {q_v:.3f} {settle_ms} {repeats}"
                    delay_ms = repeats * (pulse_ms + settle_ms + 10) + 900
                    steps.append(self._step(
                        f"Pulse {'+' if direction > 0 else '-'} {pulse_ms} ms {q_v:.3f} V",
                        cmd,
                        delay_ms,
                        test_type="Pulse Breakaway Sweep",
                        sweep_name="Pulse Breakaway Sweep",
                        candidate_id=cid,
                        direction=str(direction),
                        pulse_ms=str(pulse_ms),
                        requested_q_v=f"{q_v:.3f}",
                        settle_ms=str(settle_ms),
                        repeats=str(repeats),
                        config_pulse_q_sweep=self._sweep_definition_text(self.pulse_q_start, self.pulse_q_stop, self.pulse_q_step),
                        config_pulse_q_values_v=q_values_text,
                        config_pulse_duration_sweep=self._sweep_definition_text(self.pulse_duration_start, self.pulse_duration_stop, self.pulse_duration_step),
                        config_pulse_durations_ms=pulse_ms_text,
                        config_pulse_settle_ms=str(settle_ms),
                        config_pulse_repeats=str(repeats),
                        config_pulse_motion_threshold_rad=f"{motion_threshold:g}",
                        no_force_restrictions="none",
                        config_pulse_firmware_max_q_v=f"{FIRMWARE_PULSE_MAX_Q_V:.2f}",
                    ))
        self._start_automation("Pulse Breakaway Sweep", steps)


    def run_auto_q_effort_breakaway_sweep(self) -> None:
        """Advanced/coarse continuous direct q-axis voltage characterization using V commands."""
        self.set_plot_preset("No-force response", open_after=True)
        try:
            efforts = self._sweep_values_float(self.continuous_q_start, self.continuous_q_stop, self.continuous_q_step, "Continuous Q effort [V]", max_count=50, domain="positive")
            sec = self._parse_positive_float(self.continuous_q_duration.get(), "Duration per direction [s]")
            repeats = self._parse_positive_int(self.continuous_q_repeats.get(), "Repeats per condition")
        except ValueError as exc:
            self._show_validation_error("Invalid Continuous Q Effort Sweep settings", exc)
            return
        if not messagebox.askyesno(
            "Continuous Q Response Sweep is advanced",
            "This uses continuous V commands and can produce large motion.\n\n"
            "No-force mode applies no angle/force aborts. Continue with continuous sweep?",
        ):
            return
        if not self.sign_validated:
            if not messagebox.askyesno(
                "Sign validation not completed",
                "V Benchmark has not validated the required convention:\n"
                "V 1 -> positive measured delta, V -1 -> negative measured delta.\n\n"
                "Continuous Q Effort Sweep can still run as an advanced diagnostic, but SIGN_FAIL results must not be ignored. Continue?",
            ):
                return
        continuous_test_count = 2 * len(efforts) * repeats
        if not self._confirm_large_generated_count("Continuous Q Response Sweep", continuous_test_count, limit=100):
            return
        delay = self._motion_delay_ms(f"{sec:g}", margin_s=0.7)
        steps: list[dict[str, object]] = []
        values_text = ", ".join(f"{e:g}" for e in efforts)
        for effort in efforts:
            effort_text = f"{effort:g}"
            cid = f"continuous q effort {effort_text} V"
            common = {
                "test_type": "Q Effort / Breakaway Sweep",
                "sweep_name": "Continuous Q Response Sweep (Advanced)",
                "candidate_id": cid,
                "duration_s": f"{sec:g}",
                "effort_v": effort_text,
                "requested_effort_v": effort_text,
                "requested_effort_limit_v": effort_text,
                "config_continuous_q_sweep": self._sweep_definition_text(self.continuous_q_start, self.continuous_q_stop, self.continuous_q_step),
                "config_continuous_q_values_v": values_text,
                "config_continuous_duration_s": f"{sec:g}",
                "config_continuous_repeats": str(repeats),
                "no_force_restrictions": "none",
            }
            for i in range(1, repeats + 1):
                steps.append(self._step(f"Continuous Q effort + {effort_text} V r{i}", f"V 1 {sec:g} {effort_text}", delay, direction="1", **common))
                steps.append(self._step(f"Continuous Q effort - {effort_text} V r{i}", f"V -1 {sec:g} {effort_text}", delay, direction="-1", **common))
        self._start_automation("Continuous Q Response Sweep (Advanced)", steps)


    def run_auto_voltage_sweep(self) -> None:
        self.set_plot_preset("No-force response", open_after=True)
        sec = self.v_sec.get() or "0.5"
        try:
            efforts = self._range_values(self.auto_v_start.get(), self.auto_v_end.get(), self.auto_v_step.get())
        except ValueError as exc:
            messagebox.showerror("Invalid voltage sweep", str(exc))
            return
        delay = self._motion_delay_ms(sec)
        steps: list[dict[str, object]] = []
        for effort in efforts:
            cid = f"V effort {effort:g}"
            steps.append(self._step(f"V + {effort:g} V", f"V 1 {sec} {effort:g}", delay, test_type="Voltage Sweep", sweep_name="Voltage Sweep", candidate_id=cid, direction="1", duration_s=sec, effort_v=f"{effort:g}"))
            steps.append(self._step(f"V - {effort:g} V", f"V -1 {sec} {effort:g}", delay, test_type="Voltage Sweep", sweep_name="Voltage Sweep", candidate_id=cid, direction="-1", duration_s=sec, effort_v=f"{effort:g}"))
        self._start_automation("Voltage Sweep", steps)

    def run_auto_deadband_effort_sweep(self) -> None:
        self.set_plot_preset("Winch motion diagnostic", open_after=True)
        if not self.pulse_breakaway_passed:
            messagebox.showwarning(
                "Pulse Breakaway required",
                "Pulse Breakaway Sweep has not found a repeatable bidirectional controlled_step region.\n\n"
                "Deadband / Effort Sweep is blocked by default. Run Pulse Breakaway Sweep first.",
            )
            return
        if not self.sign_validated:
            if not messagebox.askyesno(
                "Sign validation not completed",
                "V Benchmark has not validated the required convention. Deadband / Effort Sweep may be misleading. Continue only as an advanced override?",
            ):
                return
        try:
            efforts = self._sweep_values_float(self.deadband_effort_start, self.deadband_effort_stop, self.deadband_effort_step, "Deadband Effort [V]", max_count=50, domain="positive")
            rad = self._parse_positive_float(self.deadband_m_target.get(), "M target [rad]")
            sec = self._parse_positive_float(self.deadband_m_duration.get(), "M duration [s]")
            repeats = self._parse_positive_int(self.deadband_repeats.get(), "Deadband repeats")
            excitation_threshold = self._parse_positive_float(self.excitation_ratio_threshold.get(), "Excitation ratio threshold")
        except ValueError as exc:
            self._show_validation_error("Invalid Deadband / Effort Sweep settings", exc)
            return
        if not self._confirm_aggressiveness(sweep_name="Deadband / Effort Sweep", rad=f"{rad:g}", sec=f"{sec:g}", effort=f"{max(efforts):g}", kp="0.03"):
            return
        if not self._confirm_large_generated_count("Deadband / Effort Sweep", 2 * len(efforts) * repeats, limit=100):
            return
        delay = self._motion_delay_ms(f"{sec:g}", margin_s=1.2)
        steps: list[dict[str, object]] = [
            self._step("Set conservative P-only gains", "J 0.03 0 0 0 0 0", 300, test_type="Deadband / Effort Sweep", sweep_name="Deadband / Effort Sweep", candidate_id="setup", **{"Position Kp": "0.03", "Position Ki": "0", "Position Kd": "0", "Velocity Kp": "0", "Velocity Ki": "0", "Velocity Kd": "0"}),
            self._step("Set deadband", "D 0.02 0.00", 250, test_type="Deadband / Effort Sweep", sweep_name="Deadband / Effort Sweep", candidate_id="setup", **{"Position Deadband": "0.02", "Velocity Deadband": "0.00"}),
            self._step("Disable derivative filters", "T 0.00 0.00", 250, test_type="Deadband / Effort Sweep", sweep_name="Deadband / Effort Sweep", candidate_id="setup", **{"Position Derivative Filter Tau": "0.00", "Velocity Derivative Filter Tau": "0.00"}),
            self._step("Disable feedforward/floor", "F 0.00 0.00", 250, test_type="Deadband / Effort Sweep", sweep_name="Deadband / Effort Sweep", candidate_id="setup", **{"Feedforward Voltage": "0.00", "Drive Floor Voltage": "0.00"}),
            self._step("Set slow slew", "A 0.50", 250, test_type="Deadband / Effort Sweep", sweep_name="Deadband / Effort Sweep", candidate_id="setup", **{"Q-command Slew Rate": "0.50"}),
            self._step("Set known control sign", "C -1", 250, test_type="Deadband / Effort Sweep", sweep_name="Deadband / Effort Sweep", candidate_id="setup", **{"Control Sign": "-1"}),
        ]
        clean_rad = f"{rad:g}"
        effort_values_text = ", ".join(f"{e:g}" for e in efforts)
        for effort in efforts:
            effort_text = f"{effort:g}"
            cid = f"effort {effort_text} V"
            steps.append(self._step(
                f"Set position limit {effort_text} V",
                f"L {effort_text} 0.00 0.00 0.00",
                300,
                test_type="Deadband / Effort Sweep",
                sweep_name="Deadband / Effort Sweep",
                candidate_id=cid,
                intended_position_limit_v=effort_text,
                requested_effort_limit_v=effort_text,
                config_deadband_effort_sweep=self._sweep_definition_text(self.deadband_effort_start, self.deadband_effort_stop, self.deadband_effort_step),
                config_deadband_effort_candidates_v=effort_values_text,
                config_deadband_m_target_rad=clean_rad,
                config_deadband_m_duration_s=f"{sec:g}",
                config_deadband_repeats=str(repeats),
                config_excitation_ratio_threshold=f"{excitation_threshold:g}",
                **{"Max Position Correction Voltage": effort_text, "Max Velocity Correction Voltage": "0.00", "Position Integral Limit": "0.00", "Velocity Integral Limit": "0.00"},
            ))
            common = {
                "test_type": "Deadband / Effort Sweep",
                "sweep_name": "Deadband / Effort Sweep",
                "candidate_id": cid,
                "duration_s": f"{sec:g}",
                "effort_v": effort_text,
                "intended_position_limit_v": effort_text,
                "requested_effort_limit_v": effort_text,
                "config_deadband_effort_sweep": self._sweep_definition_text(self.deadband_effort_start, self.deadband_effort_stop, self.deadband_effort_step),
                "config_deadband_effort_candidates_v": effort_values_text,
                "config_deadband_m_target_rad": clean_rad,
                "config_deadband_m_duration_s": f"{sec:g}",
                "config_deadband_repeats": str(repeats),
                "config_excitation_ratio_threshold": f"{excitation_threshold:g}",
                "Position Kp": "0.03",
                "Max Position Correction Voltage": effort_text,
                "Feedforward Voltage": "0",
                "Drive Floor Voltage": "0",
                "Q-command Slew Rate": "0.50",
            }
            for i in range(1, repeats + 1):
                steps.append(self._step(f"M + effort {effort_text} r{i}", f"M {clean_rad} {sec:g} {effort_text}", delay, direction="1", target_rad=clean_rad, **common))
                steps.append(self._step(f"M - effort {effort_text} r{i}", f"M -{clean_rad} {sec:g} {effort_text}", delay, direction="-1", target_rad=f"-{clean_rad}", **common))
        self._start_automation("Deadband / Effort Sweep", steps)


    def run_auto_m_baseline(self) -> None:
        self.set_plot_preset("Winch motion diagnostic", open_after=True)
        try:
            rad = self._parse_positive_float(self.m_baseline_target.get(), "Gentle Winch target [rad]")
            sec = self._parse_positive_float(self.m_baseline_duration.get(), "Gentle Winch duration [s]")
            effort = self._parse_positive_float(self.m_baseline_effort.get(), "Gentle Winch max q [V]")
            repeats = self._parse_positive_int(self.m_baseline_repeats.get(), "Gentle Winch repeats")
        except ValueError as exc:
            self._show_validation_error("Invalid M Baseline settings", exc)
            return
        if not self.pulse_breakaway_passed:
            if not messagebox.askyesno(
                "M Baseline before pulse breakaway",
                "Pulse Breakaway Sweep has not found a repeatable bidirectional controlled_step region.\n\n"
                "M Baseline may produce misleading or jumpy results. Continue only as an advanced diagnostic?",
            ):
                return
        if not self._confirm_aggressiveness(sweep_name="Gentle Winch Motion Diagnostic", rad=f"{rad:g}", sec=f"{sec:g}", effort=f"{effort:g}"):
            return
        delay = self._motion_delay_ms(f"{sec:g}", margin_s=1.2)
        clean_rad = f"{rad:g}"
        steps: list[dict[str, object]] = []
        for i in range(1, repeats + 1):
            cid = f"baseline repeat {i}"
            common = dict(test_type="Gentle Winch Motion Diagnostic", sweep_name="Gentle Winch Motion Diagnostic", candidate_id=cid, duration_s=f"{sec:g}", effort_v=f"{effort:g}", config_m_baseline_target_rad=clean_rad, config_m_baseline_duration_s=f"{sec:g}", config_m_baseline_effort_v=f"{effort:g}", config_m_baseline_repeats=str(repeats))
            steps.append(self._step("M + baseline", f"M {clean_rad} {sec:g} {effort:g}", delay, direction="1", target_rad=clean_rad, **common))
            steps.append(self._step("M - baseline", f"M -{clean_rad} {sec:g} {effort:g}", delay, direction="-1", target_rad=f"-{clean_rad}", **common))
        self._start_automation("Gentle Winch Motion Diagnostic", steps)


    def run_auto_gain_sweep(self) -> None:
        self.set_plot_preset("Winch motion diagnostic", open_after=True)
        if not self._workflow_gate_for_later_sweep("Gain Sweep"):
            return
        try:
            gains = self._sweep_values_float(self.gain_kp_start, self.gain_kp_stop, self.gain_kp_step, "Position Kp", max_count=50, domain="positive")
            rad = self._parse_positive_float(self.gain_m_target.get(), "Gain Sweep M target [rad]")
            sec = self._parse_positive_float(self.gain_m_duration.get(), "Gain Sweep M duration [s]")
            effort = self._parse_positive_float(self.gain_m_effort.get(), "Gain Sweep max q [V]")
            repeats = self._parse_positive_int(self.gain_repeats.get(), "Gain Sweep repeats")
        except ValueError as exc:
            self._show_validation_error("Invalid Gain Sweep settings", exc)
            return
        if not self._confirm_aggressiveness(sweep_name="Gain Sweep", rad=f"{rad:g}", sec=f"{sec:g}", effort=f"{effort:g}", kp=max(gains) if gains else None):
            return
        if not self._confirm_large_generated_count("Gain Sweep", 2 * len(gains) * repeats, limit=100):
            return
        delay = self._motion_delay_ms(f"{sec:g}", margin_s=1.2)
        steps: list[dict[str, object]] = []
        clean_rad = f"{rad:g}"
        gains_text = ", ".join(f"{g:g}" for g in gains)
        for kp in gains:
            cid = f"Position Kp {kp:g}"
            steps.append(self._step(f"Set Position Kp {kp:g}", f"J {kp:g} 0 0 0 0 0", 350, candidate_id=cid, **{"Position Kp": f"{kp:g}", "Position Ki": "0", "Position Kd": "0", "Velocity Kp": "0", "Velocity Ki": "0", "Velocity Kd": "0"}))
            common = dict(test_type="Gain Sweep", sweep_name="Gain Sweep", candidate_id=cid, duration_s=f"{sec:g}", effort_v=f"{effort:g}", config_gain_kp_sweep=self._sweep_definition_text(self.gain_kp_start, self.gain_kp_stop, self.gain_kp_step), config_gain_kp_values=gains_text, config_gain_m_target_rad=clean_rad, config_gain_m_duration_s=f"{sec:g}", config_gain_m_effort_v=f"{effort:g}", config_gain_repeats=str(repeats), **{"Position Kp": f"{kp:g}"})
            for i in range(1, repeats + 1):
                steps.append(self._step(f"M + Position Kp {kp:g} r{i}", f"M {clean_rad} {sec:g} {effort:g}", delay, direction="1", target_rad=clean_rad, **common))
                steps.append(self._step(f"M - Position Kp {kp:g} r{i}", f"M -{clean_rad} {sec:g} {effort:g}", delay, direction="-1", target_rad=f"-{clean_rad}", **common))
        self._start_automation("Gain Sweep", steps)


    def run_auto_ff_slew_sweep(self) -> None:
        self.set_plot_preset("Winch motion diagnostic", open_after=True)
        if not self._workflow_gate_for_later_sweep("FF/Floor/Slew Sweep"):
            return
        try:
            ff_values = self._sweep_values_float(self.ff_start, self.ff_stop, self.ff_step, "Feedforward [V]", max_count=50, domain="nonnegative")
            floor_values = self._sweep_values_float(self.floor_start, self.floor_stop, self.floor_step, "Drive floor [V]", max_count=50, domain="nonnegative")
            slew_values = self._sweep_values_float(self.slew_start, self.slew_stop, self.slew_step, "Q-command slew [V/s]", max_count=50, domain="positive")
            rad = self._parse_positive_float(self.ff_m_target.get(), "FF/Floor/Slew M target [rad]")
            sec = self._parse_positive_float(self.ff_m_duration.get(), "FF/Floor/Slew M duration [s]")
            effort = self._parse_positive_float(self.ff_m_effort.get(), "FF/Floor/Slew max q [V]")
            repeats = self._parse_positive_int(self.ff_repeats.get(), "FF/Floor/Slew repeats")
        except ValueError as exc:
            self._show_validation_error("Invalid FF/Floor/Slew sweep", exc)
            return
        candidates = [(ff, floor, slew) for ff in ff_values for floor in floor_values for slew in slew_values]
        if len(candidates) > 80:
            if not messagebox.askyesno("Large sweep", f"This creates {len(candidates)} parameter candidates and {len(candidates) * 2 * repeats} M tests. Continue?"):
                return
        if not self._confirm_large_generated_count("FF/Floor/Slew Sweep", 2 * len(candidates) * repeats, limit=120):
            return
        if not self._confirm_aggressiveness(sweep_name="FF/Floor/Slew Sweep", rad=f"{rad:g}", sec=f"{sec:g}", effort=f"{effort:g}"):
            return
        delay = self._motion_delay_ms(f"{sec:g}", margin_s=1.2)
        steps: list[dict[str, object]] = []
        clean_rad = f"{rad:g}"
        ff_text = ", ".join(f"{x:g}" for x in ff_values)
        floor_text = ", ".join(f"{x:g}" for x in floor_values)
        slew_text = ", ".join(f"{x:g}" for x in slew_values)
        for ff, floor, slew in candidates:
            cid = f"FF {ff:g} Floor {floor:g} Slew {slew:g}"
            steps.append(self._step(f"Set Feedforward/Floor {ff:g}/{floor:g}", f"F {ff:g} {floor:g}", 250, candidate_id=cid, **{"Feedforward Voltage": f"{ff:g}", "Drive Floor Voltage": f"{floor:g}"}))
            steps.append(self._step(f"Set Q Slew {slew:g}", f"A {slew:g}", 250, candidate_id=cid, **{"Q-command Slew Rate": f"{slew:g}"}))
            common = dict(test_type="FF/Floor/Slew Sweep", sweep_name="FF/Floor/Slew Sweep", candidate_id=cid, duration_s=f"{sec:g}", effort_v=f"{effort:g}", config_ff_sweep=self._sweep_definition_text(self.ff_start, self.ff_stop, self.ff_step), config_ff_values_v=ff_text, config_drive_floor_sweep=self._sweep_definition_text(self.floor_start, self.floor_stop, self.floor_step), config_drive_floor_values_v=floor_text, config_slew_sweep=self._sweep_definition_text(self.slew_start, self.slew_stop, self.slew_step), config_slew_values_v_per_s=slew_text, config_ff_m_target_rad=clean_rad, config_ff_m_duration_s=f"{sec:g}", config_ff_m_effort_v=f"{effort:g}", config_ff_repeats=str(repeats), **{"Feedforward Voltage": f"{ff:g}", "Drive Floor Voltage": f"{floor:g}", "Q-command Slew Rate": f"{slew:g}"})
            for i in range(1, repeats + 1):
                steps.append(self._step(f"M + {cid} r{i}", f"M {clean_rad} {sec:g} {effort:g}", delay, direction="1", target_rad=clean_rad, **common))
                steps.append(self._step(f"M - {cid} r{i}", f"M -{clean_rad} {sec:g} {effort:g}", delay, direction="-1", target_rad=f"-{clean_rad}", **common))
        self._start_automation("Feedforward/Floor/Slew Sweep", steps)


    def run_auto_repeatability(self) -> None:
        self.set_plot_preset("Winch motion diagnostic", open_after=True)
        if not self._workflow_gate_for_later_sweep("Repeatability Validation"):
            return
        try:
            repeats = self._parse_positive_int(self.repeat_repeats.get(), "Repeatability repeats")
            rad = self._parse_positive_float(self.repeat_m_target.get(), "Repeatability M target [rad]")
            sec = self._parse_positive_float(self.repeat_m_duration.get(), "Repeatability M duration [s]")
            effort = self._parse_positive_float(self.repeat_m_effort.get(), "Repeatability max q [V]")
        except ValueError as exc:
            self._show_validation_error("Invalid Repeatability settings", exc)
            return
        if not self._confirm_aggressiveness(sweep_name="Repeatability Validation", rad=f"{rad:g}", sec=f"{sec:g}", effort=f"{effort:g}"):
            return
        delay = self._motion_delay_ms(f"{sec:g}", margin_s=1.2)
        clean_rad = f"{rad:g}"
        steps: list[dict[str, object]] = []
        for i in range(1, repeats + 1):
            cid = f"repeat {i}"
            common = dict(test_type="Repeatability Validation", sweep_name="Repeatability Validation", candidate_id=cid, duration_s=f"{sec:g}", effort_v=f"{effort:g}", config_repeat_profile_source=self.repeatability_profile_source.get(), config_repeat_m_target_rad=clean_rad, config_repeat_m_duration_s=f"{sec:g}", config_repeat_m_effort_v=f"{effort:g}", config_repeat_repeats=str(repeats))
            steps.append(self._step(f"repeat {i} M+", f"M {clean_rad} {sec:g} {effort:g}", delay, direction="1", target_rad=clean_rad, **common))
            steps.append(self._step(f"repeat {i} M-", f"M -{clean_rad} {sec:g} {effort:g}", delay, direction="-1", target_rad=f"-{clean_rad}", **common))
        self._start_automation("Repeatability Validation", steps)


    def _add_speed_log_metrics(self, row: dict[str, str]) -> None:
        """Derive breakaway/foundation metrics from SPEED_LOG samples for the active run."""
        run_rows = [r for r in self.parsed_rows if r.tag == "SPEED_LOG" and int(float(r.values.get("_run_id", -1))) == self.active_run_id]
        requested = self._float_or_none(row.get("requested_effort_v"))
        if requested is None:
            requested = self._float_or_none(row.get("effort_v"))
        q_cmd = self._float_or_none(row.get("q_cmd_v"))
        if q_cmd is None:
            q_cmd = self._float_or_none(row.get("max_q_cmd_v"))
        if requested is not None and requested > 0 and q_cmd is not None:
            row["excitation_ratio"] = f"{abs(q_cmd) / requested:.6f}"
        delta_vals: list[float] = []
        time_vals: list[float] = []
        q_vals: list[float] = []
        for sample in run_rows:
            v = sample.values
            if isinstance(v.get("delta_rad"), (float, int)):
                delta_vals.append(float(v["delta_rad"]))
            if isinstance(v.get("t_ms"), (float, int)):
                time_vals.append(float(v["t_ms"]))
            if isinstance(v.get("q_cmd_v"), (float, int)):
                q_vals.append(abs(float(v["q_cmd_v"])))
        threshold = 0.03
        first_idx = None
        for idx, delta in enumerate(delta_vals):
            if abs(delta) > threshold:
                first_idx = idx
                break
        if first_idx is None and not delta_vals:
            final_delta = self._float_or_none(row.get("delta_rad")) or 0.0
            if abs(final_delta) > threshold:
                delta_vals = [final_delta]
                time_vals = [self._float_or_none(row.get("duration_s")) or 0.0]
                q_vals = [abs(q_cmd or 0.0)]
                first_idx = 0
        if first_idx is None:
            row["first_motion_detected"] = "0"
            row["first_motion_time_ms"] = ""
            row["first_motion_direction_correct"] = "0"
            row["direction_correct"] = "0"
        else:
            row["first_motion_detected"] = "1"
            row["first_motion_time_ms"] = f"{time_vals[first_idx] if first_idx < len(time_vals) else 0.0:.3f}"
            row["time_to_first_motion_ms"] = row["first_motion_time_ms"]
            if q_vals and first_idx < len(q_vals):
                row["q_at_first_motion_v"] = f"{q_vals[first_idx]:.6f}"
            expected_dir = 1.0 if (self._float_or_none(row.get("direction")) or 1.0) >= 0 else -1.0
            actual_dir = 1.0 if delta_vals[first_idx] >= 0 else -1.0
            correct = actual_dir == expected_dir
            row["first_motion_direction_correct"] = "1" if correct else "0"
            row["direction_correct"] = "1" if correct else "0"
        if len(delta_vals) >= 2:
            steps = [abs(b - a) for a, b in zip(delta_vals, delta_vals[1:])]
            max_step = max(steps)
            final_delta = max(abs(delta_vals[-1]), threshold)
            row["max_step_delta_rad_per_log"] = f"{max_step:.6f}"
            row["jump_score"] = f"{max_step / final_delta:.6f}"
            row["excessive_jump"] = "1" if max_step > max(0.20, 0.80 * final_delta) else "0"
        else:
            row.setdefault("excessive_jump", "0")
        row["fault_detected"] = row.get("fault", "0")


    def _poll_queues(self) -> None:
        try:
            while True:
                data = self.rx_queue.get_nowait()
                self._handle_rx_bytes(data)
        except queue.Empty:
            pass
        try:
            while True:
                msg = self.status_queue.get_nowait()
                self.conn_status.config(text=msg)
                self._console_write(f"[GUI] {msg}\n")
        except queue.Empty:
            pass
        self.byte_status.config(text=f"RX {self.serial_client.rx_bytes} B / TX {self.serial_client.tx_bytes} B")
        self.after(30, self._poll_queues)

    def _poll_no_rx_warning(self) -> None:
        if self.init_in_progress:
            self.after(500, self._poll_no_rx_warning)
            return
        if self.last_command_time and time.time() - self.last_command_time > 6.0:
            if self.serial_client.rx_bytes == self.last_rx_total_when_command_sent:
                self._console_write("[GUI WARNING] No Arduino bytes received after last command. Try DTR mode 'Reset pulse' or verify port/firmware.\n")
            self.last_command_time = 0.0
        self.after(500, self._poll_no_rx_warning)

    def _record_serial_event(self, direction: str, payload: str) -> None:
        """Keep a timestamped TX/RX log for troubleshooting exports."""
        try:
            stamp = dt.datetime.now().isoformat(timespec="milliseconds")
        except Exception:
            stamp = str(time.time())
        clean = str(payload).rstrip("\r\n")
        self.serial_event_log.append(f"{stamp}\t{direction}\t{clean}")
        # Prevent unbounded growth during very long sessions.
        if len(self.serial_event_log) > 250000:
            self.serial_event_log = self.serial_event_log[-200000:]

    def _register_run_metadata(self, run_id: int, parsed: ParsedLine) -> None:
        if parsed.tag == "SPEED_BEGIN":
            direction = self._float_or_none(parsed.values.get("direction"))
            sign = "+" if direction is not None and direction >= 0 else "-"
            duration = self._fmt_number(parsed.values.get("durationS", "?"))
            effort = self._fmt_number(parsed.values.get("effortV", "?"))
            command_label = f"V{sign}"
            detail = f"{command_label} | {duration} s | {effort} V"
        elif parsed.tag == "MOVE_BEGIN":
            delta = self._float_or_none(parsed.values.get("cmdDeltaRad"))
            sign_delta = "+" if delta is not None and delta >= 0 else ""
            duration = self._fmt_number(parsed.values.get("durationS", "?"))
            effort = self._fmt_number(parsed.values.get("effortLimitV", "?"))
            command_label = f"M {sign_delta}{self._fmt_number(delta if delta is not None else '?')} rad"
            detail = f"{command_label} | {duration} s | {effort} V"
        elif parsed.tag == "PULSE_BEGIN":
            direction = self._float_or_none(parsed.values.get("direction"))
            sign = "+" if direction is not None and direction >= 0 else "-"
            pulse_ms = self._fmt_number(parsed.values.get("pulse_ms", "?"))
            qv = self._fmt_number(parsed.values.get("requested_q_v", "?"), 3)
            command_label = f"P{sign} pulse"
            detail = f"{command_label} | {pulse_ms} ms | {qv} V"
        else:
            command_label = parsed.tag
            detail = parsed.raw

        self.run_metadata[run_id] = {
            "short": f"run {run_id}",
            "detail": detail,
            "result": "running",
            "hover": f"run {run_id} | {detail} | running",
        }
        self.run_visible_vars.setdefault(run_id, tk.BooleanVar(value=True))
        self._rebuild_run_visibility_controls()

    def _capture_firmware_begin_context(self, parsed: ParsedLine) -> None:
        if not self.pending_trial_context:
            self.pending_trial_context = {}
        self.pending_trial_context["firmware_begin_tag"] = parsed.tag
        if parsed.tag == "SPEED_BEGIN":
            for source, dest in [("direction", "firmware_begin_direction"), ("durationS", "firmware_begin_duration_s"), ("effortV", "firmware_begin_effort_v")]:
                if source in parsed.values:
                    self.pending_trial_context[dest] = str(parsed.values[source])
            if "pidPosOutLimitV" in parsed.values:
                self.pending_trial_context["firmware_pidPosOutLimitV"] = str(parsed.values["pidPosOutLimitV"])
        elif parsed.tag == "MOVE_BEGIN":
            for source, dest in [("cmdDeltaRad", "firmware_begin_target_rad"), ("durationS", "firmware_begin_duration_s"), ("effortLimitV", "firmware_begin_effort_v")]:
                if source in parsed.values:
                    self.pending_trial_context[dest] = str(parsed.values[source])
            if "pidPosOutLimitV" in parsed.values:
                self.pending_trial_context["firmware_pidPosOutLimitV"] = str(parsed.values["pidPosOutLimitV"])
                # Prefer firmware-confirmed limit over any GUI-intended context for this trial.
                self.pending_trial_context["Max Position Correction Voltage"] = str(parsed.values["pidPosOutLimitV"])
        elif parsed.tag == "PULSE_BEGIN":
            for source, dest in [("direction", "firmware_begin_direction"), ("pulse_ms", "pulse_ms"), ("requested_q_v", "requested_q_v"), ("applied_q_v", "applied_q_v"), ("control_sign", "control_sign")]:
                if source in parsed.values:
                    self.pending_trial_context[dest] = str(parsed.values[source])

    def _update_run_result(self, run_id: int, parsed: ParsedLine) -> None:
        if run_id not in self.run_metadata:
            return
        result = "done"
        if parsed.tag in {"SPEED_ABORT", "MOVE_ABORT"}:
            result = f"ABORT: {parsed.values.get('reason', 'unknown')}"
        elif parsed.tag in {"SPEED_FAULT", "MOVE_FAULT"}:
            result = f"FAULT: {parsed.values.get('reason', 'unknown')}"
        elif parsed.tag == "SPEED_RESULT":
            delta = self._float_or_none(parsed.values.get("deltaRad"))
            avg = self._float_or_none(parsed.values.get("avgVelocityRadS"))
            nft = parsed.values.get("nFT", "?")
            if delta is not None and avg is not None:
                result = f"Δ={delta:.2f} rad | avg={avg:.2f} rad/s | nFT={nft}"
        elif parsed.tag == "MOVE_RESULT":
            achieved = self._float_or_none(parsed.values.get("achievedPct"))
            nft = parsed.values.get("nFT", "?")
            if achieved is not None:
                result = f"achieved={achieved:.1f}% | nFT={nft}"
        elif parsed.tag == "PULSE_RESULT":
            verdict = parsed.values.get("verdict", "?")
            delta = self._float_or_none(parsed.values.get("delta_rad"))
            if delta is not None:
                result = f"{verdict} | Δ={delta:.4f} rad"
        elif parsed.tag == "PULSE_ABORT":
            result = f"ABORT: {parsed.values.get('reason', 'unknown')}"
        meta = self.run_metadata[run_id]
        meta["result"] = result
        meta["hover"] = f"run {run_id} | {meta['detail']} | {result}"

    def _finalize_automation_summary(self) -> None:
        rows = self._rows_for_current_automation()
        self._annotate_bidirectional_candidates(rows)
        self._update_workflow_flags_from_rows(rows)
        self.latest_recommendation_text = self._build_recommendation_from_rows(rows)
        self._append_metrics_summary(final=True)

    def _add_gui_pulse_verdict_fields(self, row: dict[str, str]) -> None:
        """Recompute pulse verdict using GUI-selected thresholds, not only firmware constants."""
        try:
            motion_threshold = self._parse_positive_float(getattr(self, "pulse_motion_threshold_rad", tk.StringVar(value="0.005")).get(), "Motion threshold [rad]")
            max_delta = self._parse_positive_float(getattr(self, "pulse_max_delta_rad", tk.StringVar(value="0.15")).get(), "Max delta per pulse [rad]")
        except Exception:
            motion_threshold = 0.005
            max_delta = 0.15
        abs_delta = abs(self._float_or_none(row.get("abs_delta_rad")) or self._float_or_none(row.get("delta_rad")) or 0.0)
        delta = self._float_or_none(row.get("delta_rad")) or 0.0
        direction = self._float_or_none(row.get("direction")) or 0.0
        clamp_active = str(row.get("clamp_active", "0")).strip() in {"1", "1.0", "true", "True"}
        force_mode = str(row.get("forceEnabled", row.get("force_sensor_enabled", "0"))).strip() in {"1", "1.0", "true", "True"}
        gui_motion = abs_delta >= motion_threshold
        gui_excessive = bool(force_mode and abs_delta > max_delta)
        gui_direction_ok = bool(gui_motion and ((direction > 0.0 and delta > 0.0) or (direction < 0.0 and delta < 0.0)))
        row["gui_motion_threshold_rad"] = f"{motion_threshold:.6f}"
        row["gui_max_delta_per_pulse_rad"] = f"{max_delta:.6f}" if force_mode else "disabled_no_force_mode"
        row["gui_motion_detected"] = "1" if gui_motion else "0"
        row["gui_direction_correct"] = "1" if gui_direction_ok else "0"
        row["gui_excessive_jump"] = "1" if gui_excessive else "0"
        if clamp_active:
            row["gui_pulse_verdict"] = "candidate_clamped"
            row.setdefault("failure_reason", "requested_q_v_exceeds_firmware_pulse_limit")
        elif row.get("fault_detected") == "1":
            row["gui_pulse_verdict"] = "fault"
        elif gui_excessive:
            row["gui_pulse_verdict"] = "excessive_jump"
        elif not gui_motion:
            row["gui_pulse_verdict"] = "no_motion"
        elif not gui_direction_ok:
            row["gui_pulse_verdict"] = "wrong_direction"
        else:
            row["gui_pulse_verdict"] = "controlled_step"
        # Use the GUI-evaluated pulse verdict for downstream recommendation logic.
        # Firmware verdict is still available as firmware_verdict in recorded rows.
        row["verdict"] = row.get("gui_pulse_verdict", row.get("verdict", ""))

    def _annotate_bidirectional_candidates(self, rows: list[dict[str, str]]) -> None:
        self._analyze_bidirectional_candidates([r for r in rows if r.get("tag") == "MOVE_RESULT"])

    def _analyze_bidirectional_candidates(self, rows: list[dict[str, str]], *, require_stable: bool = False) -> dict[str, dict[str, object]]:
        grouped: dict[str, list[dict[str, str]]] = {}
        for row in rows:
            if row.get("tag") == "MOVE_RESULT":
                cid = row.get("candidate_id", "current")
                if cid == "setup":
                    continue
                grouped.setdefault(cid, []).append(row)
        results: dict[str, dict[str, object]] = {}
        for cid, vals in grouped.items():
            plus_rows = [r for r in vals if self._direction_key(r) == "plus"]
            minus_rows = [r for r in vals if self._direction_key(r) == "minus"]
            plus = plus_rows[-1] if plus_rows else None
            minus = minus_rows[-1] if minus_rows else None
            reasons: list[str] = []
            valid = False
            asym = None
            if plus is None:
                reasons.append("missing_plus_result")
            if minus is None:
                reasons.append("missing_minus_result")
            if plus is not None and minus is not None:
                p_ok, p_reason = self._row_passes_characterization(plus, require_stable=require_stable)
                m_ok, m_reason = self._row_passes_characterization(minus, require_stable=require_stable)
                if not p_ok:
                    reasons.append(f"plus:{p_reason}")
                if not m_ok:
                    reasons.append(f"minus:{m_reason}")
                p_req = self._float_or_none(plus.get("requested_effort_limit_v")) or self._float_or_none(plus.get("effort_v"))
                m_req = self._float_or_none(minus.get("requested_effort_limit_v")) or self._float_or_none(minus.get("effort_v"))
                p_int = self._float_or_none(plus.get("intended_position_limit_v"))
                m_int = self._float_or_none(minus.get("intended_position_limit_v"))
                p_fw = self._float_or_none(plus.get("firmware_pidPosOutLimitV"))
                m_fw = self._float_or_none(minus.get("firmware_pidPosOutLimitV"))
                for label, a, b in [("requested_effort", p_req, m_req), ("intended_position_limit", p_int, m_int), ("firmware_pidPosOutLimitV", p_fw, m_fw)]:
                    if a is None or b is None:
                        reasons.append(f"pair_missing_{label}")
                    elif abs(a - b) > 1e-2:
                        reasons.append(f"pair_mismatched_{label}")
                p_ach = abs(self._float_or_none(plus.get("achieved_pct")) or 0.0)
                m_ach = abs(self._float_or_none(minus.get("achieved_pct")) or 0.0)
                asym = 100.0 * abs(p_ach - m_ach) / max((p_ach + m_ach) / 2.0, 1e-6)
                p_pair_values_ok = all(v is not None for v in [p_req, m_req, p_int, m_int, p_fw, m_fw])
                pair_values_match = p_pair_values_ok and abs((p_req or 0) - (m_req or 0)) <= 1e-2 and abs((p_int or 0) - (m_int or 0)) <= 1e-2 and abs((p_fw or 0) - (m_fw or 0)) <= 1e-2
                valid = p_ok and m_ok and pair_values_match
                if asym > 35.0:
                    reasons.append("direction_asymmetry_above_35_pct")
            pair_verdict = "BIDIRECTIONAL_PASS" if valid else "BIDIRECTIONAL_FAIL"
            if valid and asym is not None and asym > 35.0:
                pair_verdict = "BIDIRECTIONAL_PASS_ASYMMETRY_WARN"
            failure_reason = "; ".join(reasons) if reasons else ""
            if asym is not None:
                for r in vals:
                    r["direction_asymmetry_pct"] = f"{asym:.3f}"
            for r in vals:
                r["candidate_pair_verdict"] = pair_verdict
                if failure_reason and not r.get("failure_reason"):
                    r["failure_reason"] = failure_reason
            effort = None
            if plus is not None:
                effort = self._float_or_none(plus.get("requested_effort_limit_v")) or self._float_or_none(plus.get("effort_v"))
            elif minus is not None:
                effort = self._float_or_none(minus.get("requested_effort_limit_v")) or self._float_or_none(minus.get("effort_v"))
            results[cid] = {"valid": valid, "pair_verdict": pair_verdict, "failure_reason": failure_reason, "plus": plus, "minus": minus, "effort": effort, "asymmetry": asym}
        return results

    def _build_recommendation_from_rows(self, rows: list[dict[str, str]]) -> str:
        if not rows:
            return "No parameter change recommended."
        self._annotate_bidirectional_candidates(rows)
        test_type = rows[-1].get("test_type", self.automation_name)
        move_rows = [r for r in rows if r.get("tag") == "MOVE_RESULT"]
        if test_type == "Pulse Breakaway Sweep":
            summary = self._pulse_breakaway_summary_text(rows)
            best = self._best_bidirectional_pulse_candidate(rows)
            if best:
                self.recommended_candidate_available = True
                self.last_recommended_candidate_id = f"pulse {best['pulse_ms']} ms {float(best['requested_q_v']):.3f} V"
                return "No parameter change recommended.\nRecommended next action: proceed to very conservative M baseline only.\n\n" + summary
            self.recommended_candidate_available = False
            return "No parameter change recommended.\nReason: no bidirectional repeatable controlled_step pulse region found. Do not continue PID tuning.\n\n" + summary
        if test_type == "Voltage Sweep":
            return "No parameter change recommended. Use V sweep only for foundation/sign validation; use Pulse Breakaway Sweep as the default effort characterization."
        if test_type == "Q Effort / Breakaway Sweep":
            speed_rows = [r for r in rows if r.get("tag") == "SPEED_RESULT"]
            pairs = self._analyze_breakaway_candidates(speed_rows)
            valid_pairs = {cid: pair for cid, pair in pairs.items() if pair.get("valid")}
            summary = self._breakaway_summary_text(rows)
            if not valid_pairs:
                self.recommended_candidate_available = False
                return "No parameter change recommended.\nReason: no bidirectional breakaway candidate passed.\n\n" + summary
            best_cid, best_pair = sorted(valid_pairs.items(), key=lambda item: float(item[1].get("effort") or 999.0))[0]
            effort = float(best_pair.get("effort") or 0.0)
            proposed = {"Max Position Correction Voltage": f"{1.2 * effort:.4g}"}
            current = self._current_parameter_snapshot_dict()
            changes: dict[str, str] = {}
            for name, value in proposed.items():
                cur_val = self._float_or_none(current.get(name, ""))
                new_val = self._float_or_none(value)
                if cur_val is None or new_val is None or abs(cur_val - new_val) > 1e-6:
                    changes[name] = value
            self.recommended_candidate_available = True
            self.last_recommended_candidate_id = best_cid
            return self._format_recommendation(changes) + f"\nBREAKAWAY_FOUND\nSelected bidirectional breakaway candidate: {best_cid}\nDo not infer Drive Floor from direct V breakaway alone; validate with M tests first.\n\n" + summary
        if test_type == "Deadband / Effort Sweep" and move_rows:
            pairs = self._analyze_bidirectional_candidates(move_rows)
            valid_pairs = {cid: pair for cid, pair in pairs.items() if pair.get("valid")}
            pair_summary = self._candidate_pair_summary_text(rows)
            if not valid_pairs:
                self.recommended_candidate_available = False
                self.last_recommended_candidate_id = ""
                return "DEADBAND_NOT_CHARACTERIZED\nNo parameter change recommended.\nReason: no effort candidate passed in both directions.\n\n" + pair_summary
            best_cid, best_pair = sorted(valid_pairs.items(), key=lambda item: (float(item[1].get("effort") or 999.0), str(item[0])))[0]
            effort = float(best_pair.get("effort") or 0.20)
            proposed = {
                "Position Kp": "0.03",
                "Max Position Correction Voltage": f"{effort:.4g}",
                "Position Deadband": "0.02",
                "Feedforward Voltage": "0",
                "Drive Floor Voltage": "0",
                "Q-command Slew Rate": "0.50",
            }
            current = self._current_parameter_snapshot_dict()
            changes: dict[str, str] = {}
            for name, value in proposed.items():
                cur_val = self._float_or_none(current.get(name, ""))
                new_val = self._float_or_none(value)
                if cur_val is None or new_val is None or abs(cur_val - new_val) > 1e-6:
                    changes[name] = value
            self.recommended_candidate_available = True
            self.last_recommended_candidate_id = best_cid
            return self._format_recommendation(changes) + f"\nDEADBAND_ESTIMATED\nSelected bidirectional candidate: {best_cid}\n\n" + pair_summary
        if test_type in {"Gain Sweep", "FF/Floor/Slew Sweep"} and move_rows:
            pairs = self._analyze_bidirectional_candidates(move_rows, require_stable=True)
            valid_pairs = {cid: pair for cid, pair in pairs.items() if pair.get("valid")}
            if not valid_pairs:
                return "No parameter change recommended. No bidirectional stable candidate passed.\n\n" + self._candidate_pair_summary_text(rows)
            candidate_scores: dict[str, float] = {}
            for cid, pair in valid_pairs.items():
                pair_rows = [r for r in (pair.get("plus"), pair.get("minus")) if isinstance(r, dict)]
                scores = [self._float_or_none(r.get("score")) for r in pair_rows]
                scores = [v for v in scores if v is not None]
                if scores:
                    candidate_scores[cid] = sum(scores) / len(scores)
            if not candidate_scores:
                return "No parameter change recommended."
            ordered = sorted(candidate_scores.items(), key=lambda item: item[1])
            best_cid, best_score = ordered[0]
            second = ordered[1][1] if len(ordered) > 1 else best_score * 1.25
            best_pair = valid_pairs[best_cid]
            best_row = best_pair.get("plus") if isinstance(best_pair.get("plus"), dict) else best_pair.get("minus")
            if not isinstance(best_row, dict):
                return "No parameter change recommended."
            names = ["Position Kp"] if test_type == "Gain Sweep" else ["Feedforward Voltage", "Drive Floor Voltage", "Q-command Slew Rate"]
            changes = self._candidate_param_changes(best_row, names)
            if not changes:
                return "No parameter change recommended."
            if second and best_score > 0.97 * second:
                return "No parameter change recommended. Best candidate is not meaningfully better than the alternatives.\n\n" + self._candidate_pair_summary_text(rows)
            self.recommended_candidate_available = True
            self.last_recommended_candidate_id = best_cid
            return self._format_recommendation(changes) + f"\nSelected bidirectional candidate: {best_cid}\n\n" + self._candidate_pair_summary_text(rows)
        if test_type in {"M Baseline", "Repeatability Validation"} and move_rows:
            pairs = self._analyze_bidirectional_candidates(move_rows, require_stable=True)
            if not any(pair.get("valid") for pair in pairs.values()):
                return "No parameter change recommended. Motion is not stable in both directions.\n\n" + self._candidate_pair_summary_text(rows)
            max_over = max((self._float_or_none(r.get("overshoot_pct")) or 0.0) for r in move_rows)
            avg_err = sum((self._float_or_none(r.get("final_error_abs_rad")) or abs(self._float_or_none(r.get("final_error_rad")) or 0.0)) for r in move_rows) / max(1, len(move_rows))
            params = self._current_parameter_snapshot_dict(); changes = {}
            def scale(name, factor, floor=0.0, ceiling=10.0):
                val = self._float_or_none(params.get(name))
                if val is None:
                    return
                nv = min(ceiling, max(floor, val * factor))
                if abs(nv - val) > 1e-9:
                    changes[name] = f"{nv:.4g}"
            if max_over > 12.0:
                scale("Position Kp", 0.85); scale("Feedforward Voltage", 0.85); scale("Drive Floor Voltage", 0.85); scale("Q-command Slew Rate", 0.85, 0.1)
            elif avg_err > 0.10:
                scale("Position Kp", 1.10, ceiling=0.20); scale("Max Position Correction Voltage", 1.10, ceiling=0.80)
            if changes:
                self.recommended_candidate_available = True
            return self._format_recommendation(changes) + "\n\n" + self._candidate_pair_summary_text(rows)
        return "No parameter change recommended."

    def _score_metric_row(self, row: dict[str, str]) -> None:
        if row.get("fault")=="1":
            row["score"]="1000000.000"; return
        tag=row.get("tag","")
        verdict=row.get("verdict","")
        if tag=="MOVE_RESULT":
            final_err=self._float_or_none(row.get("final_error_abs_rad")) or abs(self._float_or_none(row.get("final_error_rad")) or 0.0)
            achieved=self._float_or_none(row.get("achieved_pct"))
            overshoot=self._float_or_none(row.get("overshoot_pct")) or 0.0
            q_sat=self._float_or_none(row.get("q_saturation_pct")) or 0.0
            oscillation=self._float_or_none(row.get("oscillation_score")) or 0.0
            jump=self._float_or_none(row.get("jump_score")) or 0.0
            first_ms=self._float_or_none(row.get("time_to_first_motion_ms"))
            q_first=self._float_or_none(row.get("q_at_first_motion_v"))
            effort=self._float_or_none(row.get("effort_v")) or 0.0
            achieved_penalty=abs((achieved if achieved is not None else 100.0)-100.0)*0.015
            score=3.0*final_err+0.03*overshoot+0.02*q_sat+0.08*oscillation+0.5*jump+achieved_penalty
            if row.get("test_type")=="Deadband / Effort Sweep": score+=effort*2.0
            if verdict in {"TRACKING_UNSTABLE","OVERSHOOT_FAIL","SATURATION_FAIL","SIGN_FAIL","CANDIDATE_NOT_EXCITED"}: score+=10000.0
            if achieved is not None and (achieved<50.0 or achieved>150.0): score+=10000.0
            if overshoot>30.0: score+=10000.0
            if row.get("first_motion_direction_correct")=="0": score+=10000.0
            if first_ms is not None and first_ms>0 and first_ms>0.75*1000.0*(self._float_or_none(row.get("duration_s")) or 1.0): score+=1.0
            if q_first is not None and effort>0 and q_first>0.9*effort: score+=0.5
            row["score"]=f"{score:.6f}"
        elif tag=="PULSE_RESULT":
            qv = self._float_or_none(row.get("requested_q_v")) or 0.0
            pulse_ms = self._float_or_none(row.get("pulse_ms")) or 0.0
            abs_delta = self._float_or_none(row.get("abs_delta_rad")) or abs(self._float_or_none(row.get("delta_rad")) or 0.0)
            score = qv * pulse_ms + 0.2 * abs_delta
            if verdict != "controlled_step":
                score += 1000.0
            if verdict == "candidate_clamped":
                score += 5000.0
            if verdict in {"wrong_direction", "excessive_jump", "fault"}:
                score += 10000.0
            row["score"] = f"{score:.6f}"
        elif tag=="SPEED_RESULT":
            avg=abs(self._float_or_none(row.get("avg_velocity_rad_s")) or 0.0)
            effort=self._float_or_none(row.get("requested_effort_v")) or self._float_or_none(row.get("effort_v")) or 0.0
            score=effort + 1.0/max(avg,1e-6)
            if verdict in {"SIGN_FAIL", "EXCESSIVE_JUMP", "FAULT", "CANDIDATE_NOT_EXCITED"}:
                score += 10000.0
            if verdict == "NO_MOTION":
                score += 1000.0
            row["score"]=f"{score:.6f}"
        else:
            row["score"]="1000000.000"

    def _candidate_param_changes(self, row: dict[str, str], param_names: list[str]) -> dict[str, str]:
        current = self._current_parameter_snapshot_dict()
        changes: dict[str, str] = {}
        for name in param_names:
            val = row.get(name, "").strip()
            if val and str(current.get(name, "")).strip() != val:
                changes[name] = val
        return changes

    def _candidate_pair_summary_text(self, rows: list[dict[str, str]]) -> str:
        pairs = self._analyze_bidirectional_candidates([r for r in rows if r.get("tag") == "MOVE_RESULT"])
        if not pairs:
            return "Candidate pair summary:\nNo bidirectional MOVE_RESULT pairs available."
        lines = ["Candidate pair summary:"]
        def effort_key(item):
            _cid, pair = item
            effort = pair.get("effort")
            return effort if isinstance(effort, (float, int)) else 999.0
        for cid, pair in sorted(pairs.items(), key=effort_key):
            plus = pair.get("plus")
            minus = pair.get("minus")
            def short(row):
                if not isinstance(row, dict):
                    return "MISSING"
                verdict = row.get("verdict", "?")
                if verdict in {"DEADBAND_ESTIMATED", "TRACKING_PASS"}:
                    return "PASS"
                if verdict == "UNDERSHOOT_FAIL":
                    return "UNDERSHOOT"
                if verdict == "OVERSHOOT_FAIL":
                    return "OVERSHOOT"
                if verdict == "SATURATION_FAIL":
                    return "SATURATION"
                if verdict == "SIGN_FAIL":
                    return "SIGN_FAIL"
                return "FAIL"
            effort = pair.get("effort")
            effort_text = f"effort {float(effort):.3g} V" if isinstance(effort, (float, int)) else cid
            asym = pair.get("asymmetry")
            asym_text = f", asymmetry {float(asym):.1f}%" if isinstance(asym, (float, int)) else ""
            reason = str(pair.get("failure_reason") or "")
            reason_text = f", reason: {reason}" if reason and pair.get("pair_verdict") == "BIDIRECTIONAL_FAIL" else ""
            lines.append(f"{effort_text}: + {short(plus)}, - {short(minus)}{asym_text}{reason_text}")
        return "\n".join(lines)

    def _average_score_by_candidate(self, rows: list[dict[str, str]]) -> dict[str, float]:
        grouped: dict[str, list[float]] = {}
        for row in rows:
            if row.get("tag") != "MOVE_RESULT" or row.get("fault") == "1":
                continue
            cid = row.get("candidate_id", "current")
            score = self._float_or_none(row.get("score"))
            if score is None:
                continue
            grouped.setdefault(cid, []).append(score)
        return {cid: sum(vals) / len(vals) for cid, vals in grouped.items() if vals}

    def _append_metrics_summary(self, final: bool = False) -> None:
        if not self.metrics_rows:
            return
        rows = self._rows_for_current_automation() or self.metrics_rows[-10:]
        last = self.metrics_rows[-1]
        lines = ["", "Latest automated metrics:"]
        for key in ["timestamp", "test_type", "candidate_id", "tag", "trial_id", "verdict", "direction", "effort_v", "avg_velocity_rad_s", "delta_rad", "target_rad", "achieved_pct", "final_error_rad", "peak_progress_pct", "final_progress_pct", "overshoot_pct", "time_to_first_motion_ms", "q_at_first_motion_v", "first_motion_direction_correct", "q_saturation_pct", "jump_score", "direction_asymmetry_pct", "candidate_pair_verdict", "failure_reason", "score", "abort_reason"]:
            if key in last and str(last[key]) != "":
                lines.append(f"{key}: {last[key]}")
        if final:
            if any(r.get("tag") == "PULSE_RESULT" for r in rows):
                lines += ["", self._pulse_breakaway_summary_text(rows)]
            if any(r.get("tag") == "MOVE_RESULT" for r in rows):
                lines += ["", self._candidate_pair_summary_text(rows)]
            lines += ["", "Workflow state:", self._workflow_state_text(), "", "Automation recommendation:", self.latest_recommendation_text or self._build_recommendation_from_rows(rows), "", "Safety verdict:", "HUMAN_TEST_NOT_READY"]
        else:
            recommendation = self._build_recommendation_from_rows(rows)
            self.latest_recommendation_text = recommendation
            lines += ["", "Current recommendation preview:", recommendation]
        self._summary_write("\n".join(lines) + "\n")

    def _assign_verdict(self, row: dict[str, str]) -> None:
        tag = row.get("tag", "")
        if row.get("fault") == "1":
            if tag.startswith("PULSE"):
                row["verdict"] = "fault"
                row.setdefault("failure_reason", row.get("abort_reason", "pulse_fault_or_abort"))
                row["fault_detected"] = "1"
                return
            if tag.startswith("SPEED") and row.get("test_type") == "Q Effort / Breakaway Sweep":
                row["verdict"] = "FAULT"
            else:
                row["verdict"] = "SATURATION_FAIL" if "saturation" in row.get("abort_reason", "") else ("FOUNDATION_FAIL" if "SPEED" in tag else "TRACKING_UNSTABLE")
            row.setdefault("failure_reason", row.get("abort_reason", "fault_or_abort"))
            row["fault_detected"] = "1"
            return
        if tag == "PULSE_RESULT":
            # GUI verdict is authoritative because the GUI exposes motion threshold and max-delta fields.
            # Firmware verdict is retained separately as firmware_verdict for auditability.
            gui_verdict = str(row.get("gui_pulse_verdict", "")).strip().lower()
            if gui_verdict:
                row["verdict"] = gui_verdict
            elif row.get("fault_detected") == "1":
                row["verdict"] = "fault"
            elif row.get("excessive_jump") in {"1", "1.0"}:
                row["verdict"] = "excessive_jump"
            elif row.get("motion_detected") not in {"1", "1.0"}:
                row["verdict"] = "no_motion"
            elif row.get("direction_correct") not in {"1", "1.0"}:
                row["verdict"] = "wrong_direction"
            else:
                row["verdict"] = "controlled_step"
            if row["verdict"] != "controlled_step":
                row.setdefault("failure_reason", row["verdict"])
            return
        if tag == "SPEED_RESULT":
            avg = abs(self._float_or_none(row.get("avg_velocity_rad_s")) or 0.0)
            delta_signed = self._float_or_none(row.get("delta_rad")) or 0.0
            delta = abs(delta_signed)
            direction = self._float_or_none(row.get("direction"))
            test_type = row.get("test_type", "")
            if test_type == "Q Effort / Breakaway Sweep":
                row["fault_detected"] = row.get("fault", "0")
                if row.get("first_motion_detected") != "1" or delta <= 0.03:
                    row["verdict"] = "NO_MOTION"
                    row["failure_reason"] = "no_motion_above_threshold"
                    return
                if direction is not None:
                    expected_positive = direction > 0
                    if (expected_positive and delta_signed <= 0) or ((not expected_positive) and delta_signed >= 0):
                        row["verdict"] = "SIGN_FAIL"
                        row["failure_reason"] = "V direction-to-delta sign mapping failed"
                        return
                if row.get("excessive_jump") == "1":
                    row["verdict"] = "EXCESSIVE_JUMP"
                    row["failure_reason"] = "excessive_delta_jump"
                    return
                excitation_ratio = self._float_or_none(row.get("excitation_ratio"))
                if excitation_ratio is not None and excitation_ratio < 0.75:
                    row["verdict"] = "CANDIDATE_NOT_EXCITED"
                    row["failure_reason"] = "q_cmd_below_75_pct_of_requested_effort"
                    return
                row["verdict"] = "BREAKAWAY_FOUND"
                return
            if direction is not None:
                expected_positive = direction > 0
                if (expected_positive and delta_signed <= 0) or ((not expected_positive) and delta_signed >= 0):
                    row["verdict"] = "SIGN_FAIL"
                    row["failure_reason"] = "V direction-to-delta sign mapping failed"
                    return
            row["verdict"] = "FOUNDATION_PASS" if delta > 0.03 else "FOUNDATION_FAIL"
            if row["verdict"] == "FOUNDATION_FAIL":
                row["failure_reason"] = "insufficient_delta"
            return
        if tag == "MOVE_RESULT":
            achieved = self._float_or_none(row.get("achieved_pct"))
            abs_achieved = abs(achieved) if achieved is not None else None
            overshoot = self._float_or_none(row.get("overshoot_pct")) or 0.0
            qsat = self._float_or_none(row.get("q_saturation_pct")) or 0.0
            first_ok = row.get("first_motion_direction_correct") == "1"
            excitation_ratio = self._float_or_none(row.get("excitation_ratio"))
            if excitation_ratio is not None and excitation_ratio < 0.75:
                row["verdict"] = "CANDIDATE_NOT_EXCITED"
                row["failure_reason"] = "maxAbsQVolt_below_75_pct_of_requested_effort"
            elif achieved is None:
                row["verdict"] = "TRACKING_UNSTABLE"
                row["failure_reason"] = "missing_achievedPct"
            elif not first_ok:
                row["verdict"] = "SIGN_FAIL"
                row["failure_reason"] = "first_motion_wrong_direction"
            elif abs_achieved is not None and (abs_achieved < 50 or abs_achieved > 150):
                row["verdict"] = "TRACKING_UNSTABLE"
                row["failure_reason"] = "achievedPct_outside_50_150"
            elif qsat > 80:
                row["verdict"] = "SATURATION_FAIL"
                row["failure_reason"] = "saturation_fraction_high"
            elif row.get("test_type") == "Deadband / Effort Sweep":
                if overshoot > 30:
                    row["verdict"] = "OVERSHOOT_FAIL"
                    row["failure_reason"] = "overshoot_above_30_pct"
                else:
                    row["verdict"] = "DEADBAND_ESTIMATED"
            elif abs_achieved is not None and abs_achieved < 80:
                row["verdict"] = "UNDERSHOOT_FAIL"
                row["failure_reason"] = "achievedPct_below_80"
            elif abs_achieved is not None and (abs_achieved > 120 or overshoot > 20):
                row["verdict"] = "OVERSHOOT_FAIL"
                row["failure_reason"] = "achievedPct_or_overshoot_high"
            elif qsat > 50:
                row["verdict"] = "SATURATION_FAIL"
                row["failure_reason"] = "saturation_fraction_high"
            else:
                row["verdict"] = "TRACKING_PASS"
            return
        row["verdict"] = "HUMAN_TEST_NOT_READY"

    def _row_passes_characterization(self, row: dict[str, str], *, require_stable: bool = False) -> tuple[bool, str]:
        if row.get("tag") != "MOVE_RESULT":
            return False, "not_MOVE_RESULT"
        if row.get("fault") == "1":
            return False, row.get("abort_reason") or "fault_or_abort"
        if row.get("first_motion_direction_correct") != "1":
            return False, "first_motion_direction_not_confirmed"
        limits_ok, reason = self._limits_match_for_row(row)
        if not limits_ok:
            return False, reason
        verdict = row.get("verdict", "")
        if verdict not in {"DEADBAND_ESTIMATED", "TRACKING_PASS"}:
            return False, f"row_verdict_{verdict or 'missing'}"
        achieved = self._float_or_none(row.get("achieved_pct"))
        abs_achieved = abs(achieved) if achieved is not None else None
        if abs_achieved is None or abs_achieved < 50 or abs_achieved > 150:
            return False, "achievedPct_outside_50_150"
        if require_stable:
            overshoot = self._float_or_none(row.get("overshoot_pct")) or 0.0
            jump = self._float_or_none(row.get("jump_score")) or 0.0
            sat = self._float_or_none(row.get("saturation_fraction_against_effective_limit"))
            if sat is None:
                sat = (self._float_or_none(row.get("q_saturation_pct")) or 0.0) / 100.0
            if abs_achieved < 80 or abs_achieved > 120:
                return False, "achievedPct_outside_80_120"
            if overshoot > 20:
                return False, "overshoot_above_20_pct"
            if jump > 0.45:
                return False, "jump_score_excessive"
            if sat > 0.60:
                return False, "saturation_fraction_excessive"
        return True, ""

    def _deadband_candidate_was_actually_tested(self, row: dict[str, str], tolerance: float = 1e-3) -> bool:
        """Return true only when M effort and active position limit match."""
        requested = self._float_or_none(row.get("requested_effort_limit_v"))
        if requested is None:
            requested = self._float_or_none(row.get("effort_v"))
        intended = self._float_or_none(row.get("intended_position_limit_v"))
        active = self._float_or_none(row.get("firmware_pidPosOutLimitV"))
        if active is None:
            active = self._float_or_none(row.get("Max Position Correction Voltage"))
        if requested is None or intended is None or active is None:
            return False
        return abs(requested - intended) <= tolerance and abs(requested - active) <= tolerance

    def _limits_match_for_row(self, row: dict[str, str], tolerance: float = 1e-2) -> tuple[bool, str]:
        requested = self._float_or_none(row.get("requested_effort_limit_v"))
        if requested is None:
            requested = self._float_or_none(row.get("effort_v"))
        intended = self._float_or_none(row.get("intended_position_limit_v"))
        firmware = self._float_or_none(row.get("firmware_pidPosOutLimitV"))
        if requested is None:
            return False, "missing_requested_effort_limit_v"
        if intended is None:
            return False, "missing_intended_position_limit_v"
        if firmware is None:
            return False, "missing_firmware_pidPosOutLimitV"
        if abs(requested - intended) > tolerance:
            return False, "requested_effort_does_not_match_intended_position_limit"
        if abs(requested - firmware) > tolerance:
            return False, "requested_effort_does_not_match_firmware_pidPosOutLimitV"
        return True, ""

    def _direction_key(self, row: dict[str, str]) -> str:
        direction = self._float_or_none(row.get("direction"))
        if direction is None:
            direction = self._float_or_none(row.get("target_rad"))
        if direction is None:
            parts = row.get("command_sent", "").split()
            if len(parts) >= 2 and parts[0].upper() == "M":
                direction = self._float_or_none(parts[1])
        return "plus" if (direction or 0.0) >= 0 else "minus"

    def _fmt_number(self, value, digits: int = 2) -> str:
        try:
            x = float(value)
            if abs(x - round(x)) < 1e-6:
                return str(int(round(x)))
            return f"{x:.{digits}f}".rstrip("0").rstrip(".")
        except Exception:
            return str(value)

    def _write_metrics_csv(self, path: Path, rows: list[dict[str, str]]) -> None:
        fields = list(MOTOR_METRIC_FIELDS)
        extras = sorted({k for row in rows for k in row if k not in fields})
        fields.extend(extras)
        with path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            for row in rows:
                writer.writerow(row)

    def _write_time_series_csv(self, path: Path) -> int:
        samples = [p for p in self.parsed_rows if p.tag in {"SPEED_LOG", "MOVE_LOG"}]
        base_fields = ["tag", "run_id", "run_detail", "run_result"]
        dynamic_fields = sorted({str(k) for sample in samples for k in sample.values.keys() if str(k) != "_run_id"})
        fields = base_fields + dynamic_fields + ["raw"]
        with path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            for sample in samples:
                run_id = int(float(sample.values.get("_run_id", 0) or 0))
                meta = self.run_metadata.get(run_id, {})
                row = {
                    "tag": sample.tag,
                    "run_id": str(run_id),
                    "run_detail": str(meta.get("detail", "")),
                    "run_result": str(meta.get("result", "")),
                    "raw": sample.raw,
                }
                for key, value in sample.values.items():
                    if str(key) == "_run_id":
                        continue
                    row[str(key)] = str(value)
                writer.writerow(row)
        return len(samples)

    def _write_parameter_history_csv(self, path: Path, rows: list[dict[str, str]]) -> None:
        fields = [
            "session_id", "trial_id", "timestamp", "test_type", "sweep_name",
            "candidate_id", "command_sent", "tag", "verdict",
            "requested_effort_limit_v", "intended_position_limit_v", "firmware_pidPosOutLimitV",
            *PARAM_NAMES,
        ]
        extras = sorted({k for row in rows for k in row if k not in fields and (k.startswith("firmware_") or k.startswith("intended_"))})
        fields.extend(extras)
        with path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            for row in rows:
                writer.writerow(row)

    def _write_session_summary(self, path: Path, rows: list[dict[str, str]], sample_count: int) -> None:
        move_rows = [r for r in rows if r.get("tag") == "MOVE_RESULT"]
        lines = [
            "# MotorSuite troubleshooting export",
            "",
            f"Generated: {dt.datetime.now().isoformat(timespec='seconds')}",
            f"Application: {APP_TITLE}",
            "",
            "## Contents",
            "- metrics.csv: one row per trial/result with verdicts, scores, and parameter snapshots.",
            "- raw_serial_log.txt: timestamped TX/RX serial transcript captured by the GUI.",
            "- pulse_breakaway_results.csv: one row per direct q-axis voltage pulse repeat.",
            "- pulse_breakaway_summary.md: condition-level pulse repeatability verdicts.",
            "- breakaway_sweep.csv: filtered Continuous Q Effort Sweep rows for advanced excitation troubleshooting.",
            "- move_timeseries.csv: all SPEED_LOG and MOVE_LOG samples parsed by the GUI.",
            "- parameter_history.csv: compact parameter snapshot per trial/result.",
            "- current_parameters.json: current GUI/applied parameter snapshot and workflow flags.",
            "",
            "## Counts",
            f"Metric rows: {len(rows)}",
            f"Time-series samples: {sample_count}",
            f"Serial events: {len(self.serial_event_log)}",
            "",
            "## Workflow state",
            self._workflow_state_text(),
            "",
            "## Latest selected test configuration",
            self._selected_test_config_text(),
            "",
            "## Latest recommendation",
            self.latest_recommendation_text or "No recommendation available.",
            "",
            "## Pulse breakaway summary",
            self._pulse_breakaway_summary_text(rows),
            "",
            "## Continuous Q effort breakaway summary",
            self._breakaway_summary_text(rows),
            "",
            "## Candidate pair summary",
            self._candidate_pair_summary_text(move_rows),
            "",
            "## Safety verdict",
            "HUMAN_TEST_NOT_READY",
        ]
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    def _rows_for_current_automation(self) -> list[dict[str, str]]:
        return self.metrics_rows[self.automation_start_metric_index:]

    def export_tuning_report(self) -> None:
        """Export a troubleshooting bundle: metrics, raw serial, time-series samples, and parameter history."""
        stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        base = Path.cwd() / "motor_tuning_exports"
        bundle_dir = base / f"troubleshooting_{stamp}"
        bundle_dir.mkdir(parents=True, exist_ok=True)

        if self.metrics_rows:
            self._annotate_bidirectional_candidates(self.metrics_rows)
        rows = self.metrics_rows if self.metrics_rows else [{
            "session_id": stamp,
            "trial_id": "0",
            "test_type": "NO_METRICS_YET",
            "sweep_name": "NO_METRICS_YET",
            "candidate_id": "none",
            "command_sent": "",
            "result": "NO_METRICS_YET",
            "fault": "",
            "abort_reason": "",
            "timestamp": dt.datetime.now().isoformat(timespec="seconds"),
            **self._current_parameter_snapshot_dict(),
        }]

        metrics_path = bundle_dir / "metrics.csv"
        raw_log_path = bundle_dir / "raw_serial_log.txt"
        pulse_results_path = bundle_dir / "pulse_breakaway_results.csv"
        pulse_summary_path = bundle_dir / "pulse_breakaway_summary.md"
        breakaway_path = bundle_dir / "breakaway_sweep.csv"
        time_series_path = bundle_dir / "move_timeseries.csv"
        parameter_history_path = bundle_dir / "parameter_history.csv"
        current_params_path = bundle_dir / "current_parameters.json"
        controller_limits_path = bundle_dir / "controller_limits.yaml"
        summary_path = bundle_dir / "summary.md"

        self._write_metrics_csv(metrics_path, rows)
        raw_log_path.write_text("\n".join(self.serial_event_log) + ("\n" if self.serial_event_log else ""), encoding="utf-8")
        self._write_pulse_breakaway_csv(pulse_results_path, rows)
        self._write_pulse_breakaway_summary(pulse_summary_path, rows)
        self._write_breakaway_csv(breakaway_path, rows)
        sample_count = self._write_time_series_csv(time_series_path)
        self._write_parameter_history_csv(parameter_history_path, rows)
        current_payload = {
            "generated_at": dt.datetime.now().isoformat(timespec="seconds"),
            "application": APP_TITLE,
            "current_parameters": self._current_parameter_snapshot_dict(),
            "selected_test_configuration": self._selected_test_config_snapshot(),
            "workflow_state": {
                "foundation_v_passed": self.foundation_v_passed,
                "sign_validated": self.sign_validated,
                "pulse_breakaway_passed": self.pulse_breakaway_passed,
                "pulse_breakaway_candidate": self.pulse_breakaway_candidate,
                "breakaway_characterized": self.breakaway_characterized,
                "breakaway_plus_v": self.breakaway_plus_v,
                "breakaway_minus_v": self.breakaway_minus_v,
                "deadband_characterized": self.deadband_characterized,
                "gentle_m_passed": self.gentle_m_passed,
                "gain_sweep_allowed": self.gain_sweep_allowed,
                "repeatability_allowed": self.repeatability_allowed,
            },
            "latest_recommendation_text": self.latest_recommendation_text,
        }
        current_params_path.write_text(json.dumps(current_payload, indent=2, ensure_ascii=False), encoding="utf-8")
        controller_limits_path.write_text(self._controller_limits_text() + "\n", encoding="utf-8")
        self._write_session_summary(summary_path, rows, sample_count)

        zip_path = base / f"troubleshooting_{stamp}.zip"
        with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
            for path in [metrics_path, pulse_results_path, pulse_summary_path, breakaway_path, raw_log_path, time_series_path, parameter_history_path, current_params_path, controller_limits_path, summary_path]:
                zf.write(path, arcname=path.name)

        self.last_report_dir = zip_path
        self._console_write(f"[GUI] Troubleshooting bundle exported: {zip_path}\n")
        self._summary_write(
            f"\nTroubleshooting bundle exported:\n{zip_path}\n"
            "Includes metrics.csv, raw_serial_log.txt, move_timeseries.csv, "
            "parameter_history.csv, current_parameters.json, controller_limits.yaml, and summary.md.\n"
        )
        self._automation_log(f"EXPORT_BUNDLE {zip_path}")

    def _write_pulse_breakaway_csv(self, path: Path, rows: list[dict[str, str]]) -> None:
        pulse_rows = [r for r in rows if r.get("test_type") == "Pulse Breakaway Sweep" or r.get("tag") in {"PULSE_RESULT", "PULSE_ABORT"}]
        fields = [
            "session_id", "trial_id", "test_type", "candidate_id", "direction", "pulse_ms",
            "requested_q_v", "requested_q_v_raw", "requested_q_v_limited", "pulse_max_q_v", "clamp_active", "applied_q_v", "control_sign", "repeat_index",
            "start_angle_rad", "final_angle_rad", "delta_rad", "abs_delta_rad",
            "motion_detected", "direction_correct", "excessive_jump", "gui_motion_threshold_rad", "gui_max_delta_per_pulse_rad", "gui_motion_detected", "gui_direction_correct", "gui_excessive_jump", "nFT", "fault_latched",
            "verdict", "failure_reason", "command_sent", "timestamp",
            "config_pulse_q_sweep", "config_pulse_q_values_v", "config_pulse_duration_sweep", "config_pulse_durations_ms", "config_pulse_settle_ms",
            "config_pulse_repeats", "config_pulse_motion_threshold_rad", "config_pulse_max_delta_per_pulse_rad",
        ]
        extras = sorted({k for row in pulse_rows for k in row if k not in fields})
        with path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fields + extras, extrasaction="ignore")
            writer.writeheader()
            for row in pulse_rows:
                writer.writerow(row)

    def _analyze_pulse_breakaway_conditions(self, rows: list[dict[str, str]]) -> dict[str, dict[str, object]]:
        pulse_rows = [r for r in rows if r.get("test_type") == "Pulse Breakaway Sweep" and r.get("tag") == "PULSE_RESULT"]
        grouped: dict[tuple[str, str, str], list[dict[str, str]]] = {}
        for row in pulse_rows:
            direction = "1" if (self._float_or_none(row.get("direction")) or 0.0) >= 0 else "-1"
            pulse_ms = str(int(round(self._float_or_none(row.get("pulse_ms")) or 0.0)))
            qv = f"{(self._float_or_none(row.get('requested_q_v_raw')) or self._float_or_none(row.get('requested_q_v')) or 0.0):.3f}"
            grouped.setdefault((direction, pulse_ms, qv), []).append(row)
        try:
            motion_threshold = self._parse_positive_float(getattr(self, "pulse_motion_threshold_rad", tk.StringVar(value="0.005")).get(), "Motion threshold [rad]")
            max_delta = self._parse_positive_float(getattr(self, "pulse_max_delta_rad", tk.StringVar(value="0.15")).get(), "Max delta per pulse [rad]")
        except Exception:
            motion_threshold = 0.005
            max_delta = 0.15
        conditions: dict[str, dict[str, object]] = {}
        for (direction, pulse_ms, qv), vals in grouped.items():
            counts: dict[str, int] = {}
            for row in vals:
                v = str(row.get("verdict", "unknown")).lower()
                counts[v] = counts.get(v, 0) + 1
            deltas = [abs(self._float_or_none(r.get("abs_delta_rad")) or self._float_or_none(r.get("delta_rad")) or 0.0) for r in vals]
            median_delta = statistics.median(deltas) if deltas else 0.0
            std_delta = statistics.pstdev(deltas) if len(deltas) >= 2 else 0.0
            controlled = counts.get("controlled_step", 0)
            no_motion = counts.get("no_motion", 0)
            wrong = counts.get("wrong_direction", 0)
            jump = counts.get("excessive_jump", 0)
            fault = counts.get("fault", 0)
            clamped = counts.get("candidate_clamped", 0)
            repeats = len(vals)
            repeatability_score = 0.0
            if median_delta > 0:
                repeatability_score = max(0.0, 1.0 - std_delta / max(0.01, 0.50 * median_delta))
            min_required = min(4, repeats) if repeats < 5 else 4
            if controlled >= min_required and fault == 0 and clamped == 0 and median_delta >= motion_threshold and std_delta <= max(0.01, 0.50 * median_delta):
                verdict = "repeatable_controlled_step"
            elif fault > 0:
                verdict = "fault"
            elif jump > 0:
                # In v14.9.3 no-force pulse sweeps do not use max-delta as a restriction.
                # This branch remains only for legacy/force-enabled rows that report excessive_jump.
                verdict = "unsafe_excessive_jump"
            elif clamped > 0:
                verdict = "candidate_clamped"
            elif repeats > 0 and no_motion == repeats:
                verdict = "no_motion"
            elif wrong > 0:
                verdict = "wrong_direction"
            else:
                verdict = "inconsistent"
            key = f"dir {direction} | {pulse_ms} ms | {qv} V"
            conditions[key] = {
                "direction": direction,
                "pulse_ms": int(float(pulse_ms or 0)),
                "requested_q_v": float(qv),
                "rows": vals,
                "repeats": repeats,
                "controlled_step_count": controlled,
                "no_motion_count": no_motion,
                "wrong_direction_count": wrong,
                "excessive_jump_count": jump,
                "fault_count": fault,
                "candidate_clamped_count": clamped,
                "median_delta_rad": median_delta,
                "std_delta_rad": std_delta,
                "repeatability_score": repeatability_score,
                "condition_verdict": verdict,
                "motion_threshold_rad": motion_threshold,
                "max_delta_per_pulse_rad": "disabled_no_force_mode",
            }
        return conditions

    def _acceptable_bidirectional_pulse_candidates(self, rows: list[dict[str, str]]) -> list[dict[str, object]]:
        """Return bidirectional pulse candidates that met the repeatable controlled-step criterion.

        This is the core guided-search result: accepted candidates form the empirical
        min-acceptable / max-tested-acceptable / optimal q-voltage window.
        """
        conditions = self._analyze_pulse_breakaway_conditions(rows)
        by_pair: dict[tuple[int, float], dict[str, dict[str, object]]] = {}
        for cond in conditions.values():
            pulse_ms = int(cond.get("pulse_ms", 0) or 0)
            qv = float(cond.get("requested_q_v", 0.0) or 0.0)
            direction = str(cond.get("direction", ""))
            by_pair.setdefault((pulse_ms, qv), {})[direction] = cond
        valid: list[dict[str, object]] = []
        for (pulse_ms, qv), dirs in by_pair.items():
            plus = dirs.get("1")
            minus = dirs.get("-1")
            if plus and minus and plus.get("condition_verdict") == "repeatable_controlled_step" and minus.get("condition_verdict") == "repeatable_controlled_step":
                deltas = []
                scores = []
                for cond in [plus, minus]:
                    val = self._float_or_none(cond.get("median_delta_rad"))
                    if val is not None:
                        deltas.append(abs(val))
                    score = self._float_or_none(cond.get("repeatability_score"))
                    if score is not None:
                        scores.append(score)
                mean_delta = sum(deltas) / len(deltas) if deltas else None
                mean_score = sum(scores) / len(scores) if scores else None
                valid.append({
                    "pulse_ms": pulse_ms,
                    "requested_q_v": qv,
                    "impulse_score": qv * pulse_ms,
                    "mean_delta_rad": mean_delta,
                    "repeatability_score": mean_score,
                    "plus": plus,
                    "minus": minus,
                })
        return sorted(valid, key=lambda item: (float(item["requested_q_v"]), int(item["pulse_ms"]), float(item["impulse_score"])))

    def _best_bidirectional_pulse_candidate(self, rows: list[dict[str, str]]) -> dict[str, object] | None:
        valid = self._acceptable_bidirectional_pulse_candidates(rows)
        if not valid:
            return None
        # Optimal is the lowest pulse impulse that is already repeatably useful,
        # not the highest excitation. This reduces unnecessary energy/jerk.
        return sorted(valid, key=lambda item: (float(item["impulse_score"]), float(item["requested_q_v"]), int(item["pulse_ms"])))[0]

    def _pulse_breakaway_summary_text(self, rows: list[dict[str, str]]) -> str:
        conditions = self._analyze_pulse_breakaway_conditions(rows)
        if not conditions:
            return "Pulse breakaway summary:\nNo Pulse Breakaway Sweep rows available."
        lines = ["Pulse breakaway summary:", "", "Selected pulse configuration:"]
        for key in ["Pulse q [V] sweep", "Pulse q [V] generated", "Pulse duration [ms] sweep", "Pulse duration [ms] generated", "Settle after pulse [ms]", "Pulse repeats per condition", "Pulse motion threshold [rad]"]:
            value = self._selected_test_config_snapshot().get(key, "")
            lines.append(f"{key}: {value}")
        lines.append("")
        def key_fn(item):
            cond = item[1]
            return (float(cond.get("requested_q_v", 0.0)), int(cond.get("pulse_ms", 0)), str(cond.get("direction", "")))
        for _key, cond in sorted(conditions.items(), key=key_fn):
            lines.append(
                f"direction {cond['direction']}, {cond['pulse_ms']} ms, {float(cond['requested_q_v']):.3f} V: "
                f"repeats {cond['repeats']}, controlled_step {cond['controlled_step_count']}, "
                f"no_motion {cond['no_motion_count']}, wrong_direction {cond['wrong_direction_count']}, "
                f"excessive_jump {cond['excessive_jump_count']}, fault {cond['fault_count']}, clamped {cond.get('candidate_clamped_count', 0)}, "
                f"median_delta_rad {float(cond['median_delta_rad']):.6f}, std_delta_rad {float(cond['std_delta_rad']):.6f}, "
                f"repeatability_score {float(cond['repeatability_score']):.3f}, condition_verdict {cond['condition_verdict']}"
            )
        best = self._best_bidirectional_pulse_candidate(rows)
        lines.append("")
        clamped_conditions = [cond for cond in conditions.values() if cond.get("condition_verdict") == "candidate_clamped"]
        if clamped_conditions:
            lines.append("")
            lines.append("Clamp warning: one or more requested pulse q values exceeded the firmware pulse cap. Those candidates were not used for breakaway recommendations.")
        if best:
            lines.append("Bidirectional repeatable controlled_step region found.")
            lines.append(f"Selected lowest impulse candidate: {best['pulse_ms']} ms at {float(best['requested_q_v']):.3f} V")
            lines.append("Recommended next action: proceed to very conservative M baseline only.")
        else:
            any_jump = any(cond.get("condition_verdict") == "unsafe_excessive_jump" for cond in conditions.values())
            one_side = any(cond.get("condition_verdict") == "repeatable_controlled_step" for cond in conditions.values())
            if any_jump:
                lines.append("No bidirectional usable pulse region. Excessive jump detected: stop tuning and inspect mechanics/driver/control mode.")
            elif one_side:
                lines.append("No bidirectional usable pulse region. One-direction-only behavior suggests asymmetry/slack/friction; do not continue PID tuning.")
            else:
                lines.append("No usable pulse region. Do not continue PID tuning.")
        return "\n".join(lines)

    def _write_pulse_breakaway_summary(self, path: Path, rows: list[dict[str, str]]) -> None:
        path.write_text("# Pulse Breakaway Summary\n\n" + self._pulse_breakaway_summary_text(rows) + "\n", encoding="utf-8")

    def _write_breakaway_csv(self, path: Path, rows: list[dict[str, str]]) -> None:
        breakaway_rows = [r for r in rows if r.get("test_type") == "Q Effort / Breakaway Sweep"]
        fields = [
            "session_id", "trial_id", "timestamp", "candidate_id", "requested_effort_v",
            "direction", "q_cmd_v", "start_angle_rad", "final_angle_rad", "delta_rad",
            "avg_velocity_rad_s", "first_motion_detected", "first_motion_time_ms",
            "direction_correct", "excessive_jump", "fault_detected", "excitation_ratio",
            "verdict", "failure_reason", "score", "command_sent",
        ]
        extras = sorted({k for row in breakaway_rows for k in row if k not in fields})
        with path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fields + extras, extrasaction="ignore")
            writer.writeheader()
            for row in breakaway_rows:
                writer.writerow(row)

    def _analyze_breakaway_candidates(self, rows: list[dict[str, str]]) -> dict[str, dict[str, object]]:
        grouped: dict[str, list[dict[str, str]]] = {}
        for row in rows:
            if row.get("test_type") != "Q Effort / Breakaway Sweep" or row.get("tag") != "SPEED_RESULT":
                continue
            cid = row.get("candidate_id", "unknown")
            grouped.setdefault(cid, []).append(row)
        results: dict[str, dict[str, object]] = {}
        for cid, vals in grouped.items():
            plus_rows = [r for r in vals if (self._float_or_none(r.get("direction")) or 0.0) > 0]
            minus_rows = [r for r in vals if (self._float_or_none(r.get("direction")) or 0.0) < 0]
            plus = plus_rows[-1] if plus_rows else None
            minus = minus_rows[-1] if minus_rows else None
            reasons: list[str] = []
            if plus is None:
                reasons.append("missing_plus_result")
            if minus is None:
                reasons.append("missing_minus_result")
            plus_ok = plus is not None and plus.get("verdict") == "BREAKAWAY_FOUND"
            minus_ok = minus is not None and minus.get("verdict") == "BREAKAWAY_FOUND"
            if plus is not None and not plus_ok:
                reasons.append(f"plus:{plus.get('verdict', 'UNKNOWN')}")
            if minus is not None and not minus_ok:
                reasons.append(f"minus:{minus.get('verdict', 'UNKNOWN')}")
            effort = None
            if plus is not None:
                effort = self._float_or_none(plus.get("requested_effort_v")) or self._float_or_none(plus.get("effort_v"))
            if effort is None and minus is not None:
                effort = self._float_or_none(minus.get("requested_effort_v")) or self._float_or_none(minus.get("effort_v"))
            asym = None
            if plus is not None and minus is not None:
                p = abs(self._float_or_none(plus.get("avg_velocity_rad_s")) or self._float_or_none(plus.get("delta_rad")) or 0.0)
                m = abs(self._float_or_none(minus.get("avg_velocity_rad_s")) or self._float_or_none(minus.get("delta_rad")) or 0.0)
                if p > 0 or m > 0:
                    asym = 100.0 * abs(p - m) / max((p + m) / 2.0, 1e-6)
            valid = plus_ok and minus_ok
            results[cid] = {"valid": valid, "plus": plus, "minus": minus, "effort": effort, "asymmetry": asym, "failure_reason": "; ".join(reasons)}
        return results

    def _breakaway_summary_text(self, rows: list[dict[str, str]]) -> str:
        pairs = self._analyze_breakaway_candidates(rows)
        if not pairs:
            return "Breakaway summary:\nNo Continuous Q Effort Sweep rows available."
        lines = ["Breakaway summary:"]
        def effort_key(item):
            effort = item[1].get("effort")
            return effort if isinstance(effort, (float, int)) else 999.0
        valid_pairs = []
        for cid, pair in sorted(pairs.items(), key=effort_key):
            effort = pair.get("effort")
            effort_text = f"effort {float(effort):.3g} V" if isinstance(effort, (float, int)) else cid
            def short(row):
                if not isinstance(row, dict):
                    return "MISSING"
                verdict = row.get("verdict", "?")
                if verdict == "BREAKAWAY_FOUND":
                    return "BREAKAWAY_FOUND"
                return verdict or "FAIL"
            asym = pair.get("asymmetry")
            asym_text = f", asymmetry {float(asym):.1f}%" if isinstance(asym, (float, int)) else ""
            reason = str(pair.get("failure_reason") or "")
            reason_text = f", reason: {reason}" if reason and not pair.get("valid") else ""
            lines.append(f"{effort_text}: + {short(pair.get('plus'))}, - {short(pair.get('minus'))}{asym_text}{reason_text}")
            if pair.get("valid"):
                valid_pairs.append(pair)
        if valid_pairs:
            lowest = sorted(valid_pairs, key=lambda pair: float(pair.get("effort") or 999.0))[0]
            effort = float(lowest.get("effort") or 0.0)
            lines.append(f"Breakaway + direction: {effort:.3g} V")
            lines.append(f"Breakaway - direction: {effort:.3g} V")
            lines.append(f"Recommended safe starting effort range: {effort:.3g}–{1.2 * effort:.3g} V")
        else:
            lines.append("No bidirectional breakaway found.")
        return "\n".join(lines)

    def _record_metric(self, parsed: ParsedLine) -> None:
        if parsed.tag not in {"SPEED_RESULT", "MOVE_RESULT", "PULSE_RESULT", "PULSE_ABORT", "SPEED_ABORT", "MOVE_ABORT", "SPEED_FAULT", "MOVE_FAULT"}:
            return
        ctx = dict(self.pending_trial_context)
        row: dict[str, str] = {
            "session_id": self.automation_session_id or dt.datetime.now().strftime("%Y%m%d_%H%M%S"),
            "trial_id": ctx.get("trial_id", str(len(self.metrics_rows) + 1)),
            "test_type": ctx.get("test_type", self.automation_name or "manual"),
            "sweep_name": ctx.get("sweep_name", self.automation_name or "manual"),
            "candidate_id": ctx.get("candidate_id", "current"),
            "command_sent": ctx.get("command_sent", ""),
            "result": "FAULT" if "FAULT" in parsed.tag else ("ABORT" if "ABORT" in parsed.tag else "RESULT"),
            "fault": "1" if "FAULT" in parsed.tag or "ABORT" in parsed.tag else "0",
            "abort_reason": str(parsed.values.get("reason", "")),
            "timestamp": dt.datetime.now().isoformat(timespec="seconds"),
            "tag": parsed.tag,
            "run_id": str(self.active_run_id),
            "active_parameter_source": "GUI intended + latest firmware SET/STATUS parse",
        }
        for key in ["firmware_begin_tag", "firmware_begin_direction", "firmware_begin_duration_s", "firmware_begin_effort_v", "firmware_begin_target_rad", "intended_position_limit_v", "firmware_pidPosOutLimitV", "requested_effort_limit_v", "requested_effort_v", "requested_q_v", "requested_q_v_raw", "requested_q_v_limited", "pulse_max_q_v", "clamp_active", "pulse_ms", "settle_ms", "repeat_index", "control_sign"]:
            if key in ctx:
                row[key] = ctx[key]
        for key, value in ctx.items():
            if key.startswith("config_"):
                row[key] = value
        params = self._current_parameter_snapshot_dict()
        params.update({name: ctx[name] for name in PARAM_NAMES if name in ctx})
        for name in PARAM_NAMES:
            row[name] = str(params.get(name, ""))
        for source, dest in [("target_rad", "target_rad"), ("duration_s", "duration_s"), ("effort_v", "effort_v"), ("direction", "direction")]:
            if source in ctx:
                row[dest] = ctx[source]
        row.setdefault("requested_effort_limit_v", row.get("effort_v", ""))
        row.setdefault("requested_effort_v", row.get("effort_v", ""))
        row.setdefault("intended_position_limit_v", ctx.get("Max Position Correction Voltage", row.get("Max Position Correction Voltage", "")))
        if row.get("firmware_pidPosOutLimitV"):
            row["Max Position Correction Voltage"] = row["firmware_pidPosOutLimitV"]
        for key, val in parsed.values.items():
            sval = str(val)
            if key == "durationS": row["duration_s"] = sval
            elif key == "effortV":
                row["effort_v"] = sval
                row.setdefault("requested_effort_v", sval)
            elif key == "qCmdV": row["q_cmd_v"] = sval
            elif key == "requested_q_v": row["requested_q_v"] = sval
            elif key == "requested_q_v_raw": row["requested_q_v_raw"] = sval
            elif key == "requested_q_v_limited": row["requested_q_v_limited"] = sval
            elif key == "pulse_max_q_v": row["pulse_max_q_v"] = sval
            elif key == "clamp_active": row["clamp_active"] = sval
            elif key == "applied_q_v":
                row["applied_q_v"] = sval
                row["q_cmd_v"] = sval
            elif key == "pulse_ms": row["pulse_ms"] = sval
            elif key == "repeat_index": row["repeat_index"] = sval
            elif key == "control_sign": row["control_sign"] = sval
            elif key == "start_angle_rad": row["start_angle_rad"] = sval
            elif key == "final_angle_rad": row["final_angle_rad"] = sval
            elif key == "delta_rad": row["delta_rad"] = sval
            elif key == "abs_delta_rad": row["abs_delta_rad"] = sval
            elif key == "motion_detected": row["motion_detected"] = sval
            elif key == "direction_correct": row["direction_correct"] = sval
            elif key == "excessive_jump": row["excessive_jump"] = sval
            elif key == "fault_latched": row["fault_latched"] = sval
            elif key == "verdict": row["firmware_verdict"] = sval
            elif key == "startAngleRad": row["start_angle_rad"] = sval
            elif key == "endAngleRad": row["final_angle_rad"] = sval
            elif key == "direction": row["direction"] = sval
            elif key == "deltaRad": row["delta_rad"] = sval
            elif key == "avgVelocityRadS": row["avg_velocity_rad_s"] = sval
            elif key == "maxAbsVelocityRadS": row["max_velocity_rad_s"] = sval
            elif key == "maxAbsQVolt": row["max_q_cmd_v"] = sval
            elif key == "finalErrorRad": row["final_error_rad"] = sval
            elif key == "achievedPct": row["achieved_pct"] = sval
            elif key == "cmdDeltaRad": row["target_rad"] = sval
            elif key == "pidPosOutLimitV":
                row["firmware_pidPosOutLimitV"] = sval
                row["Max Position Correction Voltage"] = sval
            else: row[key] = sval
        # Preserve v14.9 characterization context and optional force/tension fields.
        for context_key in ["load_condition", "load_condition_name", "load_notes", "drum_radius_mm", "motor_pole_pairs", "motor_phase_resistance_ohm", "motor_kv_rpm_per_v", "force_sensor_enabled", "force_zero_raw", "force_n_per_raw", "force_peak_abort_n"]:
            if context_key in ctx:
                row[context_key] = str(ctx[context_key])
        # Common force field aliases from firmware: forceRaw/forceN/forcePeakN.
        for source, dest in [("forceRaw", "force_raw"), ("forceN", "force_n"), ("forcePeakN", "force_peak_n"), ("forceStartN", "force_start_n"), ("forceFinalN", "force_final_n")]:
            if source in parsed.values:
                row[dest] = str(parsed.values[source])
        # Convert motor angle delta to estimated cable displacement when drum radius is configured.
        try:
            drum_radius = float(str(getattr(self, "drum_radius_mm_var", tk.StringVar(value="0")).get()).strip())
        except Exception:
            drum_radius = 0.0
        delta_for_cable = self._float_or_none(row.get("delta_rad"))
        if delta_for_cable is None:
            delta_for_cable = self._float_or_none(row.get("measured_delta_rad"))
        if drum_radius > 0 and delta_for_cable is not None:
            row["drum_radius_mm"] = f"{drum_radius:.6f}"
            row["estimated_cable_delta_mm"] = f"{delta_for_cable * drum_radius:.6f}"
            row["estimated_cable_abs_delta_mm"] = f"{abs(delta_for_cable) * drum_radius:.6f}"

        if parsed.tag == "PULSE_RESULT":
            row["test_type"] = row.get("test_type") or "Pulse Breakaway Sweep"
            row["sweep_name"] = row.get("sweep_name") or "Pulse Breakaway Sweep"
            if not row.get("requested_q_v_raw"):
                row["requested_q_v_raw"] = row.get("requested_q_v", "")
            if not row.get("requested_q_v_limited"):
                limited = self._float_or_none(row.get("applied_q_v"))
                row["requested_q_v_limited"] = f"{abs(limited):.4f}" if limited is not None else row.get("requested_q_v", "")
            row["first_motion_detected"] = row.get("motion_detected", "")
            row["first_motion_time_ms"] = row.get("pulse_ms", "") if row.get("motion_detected") == "1.0" or row.get("motion_detected") == "1" else ""
            row["fault_detected"] = "1" if row.get("fault") == "1" or row.get("fault_latched") in {"1", "1.0"} else "0"
            self._add_gui_pulse_verdict_fields(row)
        if parsed.tag == "SPEED_RESULT":
            self._add_speed_log_metrics(row)
        if parsed.tag == "MOVE_RESULT":
            self._add_move_log_metrics(row)
            final_err = self._float_or_none(row.get("final_error_rad"))
            if final_err is not None:
                row["final_error_abs_rad"] = f"{abs(final_err):.6f}"
            requested = self._float_or_none(row.get("requested_effort_limit_v")) or self._float_or_none(row.get("effort_v"))
            max_q = self._float_or_none(row.get("max_q_cmd_v"))
            if requested and requested > 0 and max_q is not None:
                row["excitation_ratio"] = f"{abs(max_q) / requested:.6f}"
        self._assign_verdict(row)
        self._score_metric_row(row)
        self.metrics_rows.append(row)
        self._append_metrics_summary()

    def _add_move_log_metrics(self, row: dict[str, str]) -> None:
        run_rows = [r for r in self.parsed_rows if r.tag == "MOVE_LOG" and int(float(r.values.get("_run_id", -1))) == self.active_run_id]
        if not run_rows: return
        target = abs(self._float_or_none(row.get("target_rad")) or 0.0)
        threshold = max(0.03, 0.10 * target) if target > 0 else 0.03
        progress_vals=[]; q_vals=[]; delta_vals=[]; time_vals=[]
        for r in run_rows:
            v=r.values
            if isinstance(v.get("progress_pct"),(float,int)): progress_vals.append(float(v["progress_pct"]))
            if isinstance(v.get("q_cmd_v"),(float,int)): q_vals.append(abs(float(v["q_cmd_v"])))
            if isinstance(v.get("measured_delta_rad"),(float,int)): delta_vals.append(float(v["measured_delta_rad"]))
            if isinstance(v.get("t_ms"),(float,int)): time_vals.append(float(v["t_ms"]))
        if progress_vals:
            row["peak_progress_pct"] = f"{max(progress_vals):.3f}"
            row["final_progress_pct"] = f"{progress_vals[-1]:.3f}"
            row["overshoot_pct"] = f"{max(0.0, max(progress_vals)-100.0):.3f}"
        if q_vals:
            effort=self._float_or_none(row.get("effort_v")) or self._float_or_none(row.get("max_q_cmd_v")) or max(q_vals)
            if effort and effort>0:
                saturated=sum(1 for q in q_vals if q>=0.98*effort)
                pct=100.0*saturated/max(1,len(q_vals))
                row["q_saturation_pct"]=f"{pct:.3f}"
                row["saturation_fraction_against_effective_limit"]=f"{pct/100.0:.6f}"
        if len(delta_vals)>=2:
            steps=[abs(b-a) for a,b in zip(delta_vals,delta_vals[1:])]
            max_step=max(steps)
            row["max_step_delta_rad_per_log"]=f"{max_step:.6f}"
            row["jump_score"]=f"{(max_step/max(target,1e-6)):.6f}"
        direction_expected=1.0 if (self._float_or_none(row.get("direction")) or 1.0)>=0 else -1.0
        first_idx=None
        for idx,delta in enumerate(delta_vals):
            if abs(delta)>threshold:
                first_idx=idx; break
        if first_idx is not None:
            row["time_to_first_motion_ms"]=f"{time_vals[first_idx] if first_idx<len(time_vals) else 0.0:.3f}"
            row["q_at_first_motion_v"]=f"{q_vals[first_idx] if first_idx<len(q_vals) else 0.0:.6f}"
            actual_dir=1.0 if delta_vals[first_idx]>=0 else -1.0
            row["first_motion_direction_correct"]="1" if actual_dir==direction_expected else "0"
        else:
            row["time_to_first_motion_ms"]=""; row["q_at_first_motion_v"]=""; row["first_motion_direction_correct"]="0"
        err_vals=[float(r.values["pos_error_rad"]) for r in run_rows if isinstance(r.values.get("pos_error_rad"),(float,int))]
        if err_vals:
            signs=[1 if e>0 else (-1 if e<0 else 0) for e in err_vals]
            signs=[x for x in signs if x!=0]
            row["oscillation_score"]=str(sum(1 for a,b in zip(signs,signs[1:]) if a!=b))

    def _rebuild_run_visibility_controls(self) -> None:
        if self.run_visibility_frame is None:
            return
        for child in self.run_visibility_frame.winfo_children():
            child.destroy()
        if not self.run_metadata:
            ttk.Label(self.run_visibility_frame, text="No motor runs yet.", foreground="#b7c7d9").grid(row=0, column=0, sticky="w", padx=4, pady=2)
            return
        max_cols = 3
        for idx, run_id in enumerate(sorted(self.run_metadata)):
            row = idx // max_cols
            col = idx % max_cols
            item = ttk.Frame(self.run_visibility_frame)
            item.grid(row=row, column=col, sticky="w", padx=8, pady=2)
            color = run_color(run_id)
            tk.Label(item, text="  ", bg=color, width=2).pack(side="left", padx=(0, 4))
            var = self.run_visible_vars.setdefault(run_id, tk.BooleanVar(value=True))
            meta = self.run_metadata[run_id]
            detail = meta.get("detail", "")
            cb = ttk.Checkbutton(
                item,
                text=f"run {run_id} | {detail}",
                variable=var,
                command=lambda: self._refresh_live_plots(force=True),
            )
            cb.pack(side="left")

    def _handle_line(self, line: str) -> None:
        if not line:
            return
        self._record_serial_event("RX", line)
        parsed = parse_key_value_line(line)
        if parsed is not None and parsed.tag in {"SPEED_BEGIN", "MOVE_BEGIN", "PULSE_BEGIN"}:
            self.motion_active = True
            self.current_run_id += 1
            self.active_run_id = self.current_run_id
            self._register_run_metadata(self.active_run_id, parsed)
            self._capture_firmware_begin_context(parsed)
            self._refresh_live_plots()
        if parsed is not None:
            self._update_applied_params_from_parsed(parsed)
            if parsed.tag == "INIT_BEGIN":
                self.init_attempted = True
                self.init_in_progress = True
                self._set_motor_init_indicator("checking")
                self._set_init_button_state(False)
            if parsed.tag in {"BOOT", "BEFORE_INIT", "AFTER_SENSOR_INIT", "AFTER_MOTOR_INIT", "AFTER_INIT_FOC", "STATUS"}:
                self._update_motor_init_from_flags(parsed)
            if parsed.tag == "FORCE_SAMPLE" and hasattr(self, "force_sample_note_var"):
                try:
                    self.force_sample_note_var.set(f"raw={parsed.values.get('raw', '?')} forceN={parsed.values.get('forceN', '?')}")
                except Exception:
                    pass
            if parsed.tag == "INIT_END":
                self.init_in_progress = False
                if self.init_verified:
                    self._set_motor_init_indicator("initialized")
                    self._set_init_button_state(False)
                else:
                    # Do not allow repeated init after a failed attempt; user should inspect status/hardware.
                    self._set_motor_init_indicator("failed")
                    self._set_init_button_state(False)
            self.parsed_rows.append(parsed)
            if parsed.tag in {"SPEED_RESULT", "MOVE_RESULT", "PULSE_RESULT", "PULSE_ABORT", "MOVE_ABORT", "MOVE_FAULT", "SPEED_ABORT", "SPEED_FAULT"}:
                self._update_run_result(self.active_run_id, parsed)
                self._record_metric(parsed)
                self.motion_active = False
                self._rebuild_run_visibility_controls()
            if parsed.tag in {"MOTOR_DISABLED", "PULSE_DONE"}:
                self.motion_active = False
            if parsed.tag in {"SPEED_RESULT", "MOVE_RESULT", "PULSE_RESULT", "PULSE_ABORT", "PULSE_DONE", "MOVE_ABORT", "MOVE_FAULT", "SPEED_ABORT", "SPEED_FAULT", "STATUS", "BOOT", "FAULT_STATUS"}:
                self._update_summary(parsed)
        if line.startswith("SPEED_LOG_HEADER,"):
            self.speed_header = line.split(",")[1:]
        elif line.startswith("MOVE_LOG_HEADER,"):
            self.move_header = line.split(",")[1:]
        elif line.startswith("SPEED_LOG,") and self.speed_header:
            self._parse_csv_log("SPEED_LOG", self.speed_header, line)
        elif line.startswith("MOVE_LOG,") and self.move_header:
            self._parse_csv_log("MOVE_LOG", self.move_header, line)

    def _parse_csv_log(self, tag: str, header: list[str], line: str) -> None:
        values = line.split(",")[1:]
        row: dict[str, float | str] = {}
        for key, val in zip(header, values):
            try:
                row[key] = float(val)
            except ValueError:
                row[key] = val
        row["_run_id"] = float(self.active_run_id)
        self.parsed_rows.append(ParsedLine(tag=tag, values=row, raw=line))
        self._schedule_plot_refresh()

    def _summary_set(self, text: str) -> None:
        self.summary.delete("1.0", tk.END)
        self._summary_write(text)

    def _update_summary(self, parsed: ParsedLine) -> None:
        self.last_result_line = parsed.raw
        lines = ["Latest important Arduino line:", parsed.raw, ""]

        if parsed.tag == "SPEED_RESULT":
            avg = self._float_or_none(parsed.values.get("avgVelocityRadS"))
            delta = self._float_or_none(parsed.values.get("deltaRad"))
            duration = self._float_or_none(parsed.values.get("durationS"))
            nft = parsed.values.get("nFT", "?")
            lines += ["Foundation V test interpretation:"]
            if avg is not None and delta is not None:
                abs_avg = abs(avg)
                abs_delta = abs(delta)
                expected_delta_low = 25.0 * duration if duration else None
                expected_delta_high = 35.0 * duration if duration else None
                if 25.0 <= abs_avg <= 35.0 and str(nft) in {"1.0", "1", "1.000000"}:
                    lines += [
                        "PASS: motor/driver/encoder/SimpleFOC voltage-torque path looks healthy.",
                        f"avgVelocity ≈ {avg:.2f} rad/s, delta ≈ {delta:.2f} rad, nFT={nft}",
                    ]
                else:
                    lines += [
                        "FAIL / SUSPECT: do not run M tuning yet.",
                        f"avgVelocity={avg:.2f} rad/s, delta={delta:.2f} rad, nFT={nft}",
                    ]
                if expected_delta_low is not None:
                    lines += [f"Expected rough delta for this duration: {expected_delta_low:.1f}–{expected_delta_high:.1f} rad."]
            lines += ["Next: run the opposite V direction. Only then use M diagnostics."]

        elif parsed.tag == "MOVE_RESULT":
            achieved = self._float_or_none(parsed.values.get("achievedPct"))
            err = self._float_or_none(parsed.values.get("finalErrorRad"))
            max_q = self._float_or_none(parsed.values.get("maxAbsQVolt"))
            nft = parsed.values.get("nFT", "?")
            lines += ["M diagnostic interpretation:"]
            if achieved is not None:
                lines += [f"achievedPct = {achieved:.1f}%, finalErrorRad = {err if err is not None else '?'}, maxAbsQVolt = {max_q if max_q is not None else '?'}, nFT = {nft}"]
                if achieved > 120:
                    lines += [
                        "FAIL: overshoot tendency.",
                        "Change first: lower Feedforward Voltage, lower Drive Floor Voltage, lower Position Kp.",
                        "Do not add Ki. Do not increase effort. Re-test gentle M only after reducing aggressiveness.",
                    ]
                elif achieved < 80:
                    lines += [
                        "FAIL: undershoot tendency.",
                        "Before tuning: verify ±V foundation. If V passes, increase Position Kp slightly or increase Max Position Correction Voltage.",
                    ]
                else:
                    lines += [
                        "TRACKING_PASS candidate: repeat opposite direction before trusting symmetry.",
                        "This is still motor-bench only. HUMAN_TEST_NOT_READY.",
                    ]
            else:
                lines += ["Could not parse achievedPct."]

        elif parsed.tag in {"MOVE_ABORT", "SPEED_ABORT", "MOVE_FAULT", "SPEED_FAULT"}:
            reason = parsed.values.get("reason", "unknown")
            lines += ["ABORT / FAULT interpretation:", f"reason = {reason}"]
            if reason == "overshoot":
                lines += ["Likely too aggressive: reduce feedforward, drive floor, and Position Kp."]
            elif reason == "saturation_timeout":
                lines += ["Controller requested unavailable voltage for too long. Lower target aggressiveness or review effort/output limits."]
            elif "nFT" in str(reason) or "fault" in str(reason).lower():
                lines += ["Driver fault path triggered. Stop. Re-check V foundation before tuning controller."]
            else:
                lines += ["Do not tune blindly. Inspect raw log and run V foundation if uncertain."]

        elif parsed.tag in {"STATUS", "BOOT", "FAULT_STATUS"}:
            lines += ["Status interpretation:"]
            ready = ["sensorReady", "driverReady", "motorReady", "focReady", "nFT"]
            for k in ready:
                if k in parsed.values:
                    lines.append(f"{k} = {parsed.values[k]}")
            lines += ["For valid motor testing after init: sensorReady=1, driverReady=1, motorReady=1, focReady=1, nFT=1."]

        self._summary_set("\n".join(lines) + "\n")

    @staticmethod
    def _float_or_none(value) -> float | None:
        try:
            return float(value)
        except Exception:
            return None

    def open_plots(self) -> None:
        try:
            import matplotlib
            matplotlib.use("TkAgg")
            import matplotlib.pyplot as plt
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        except Exception as exc:
            messagebox.showerror("Plot error", f"matplotlib is required: {exc}")
            return

        if self.plot_window is None or not tk.Toplevel.winfo_exists(self.plot_window):
            self.plot_window = tk.Toplevel(self)
            self.plot_window.title("Live motor plots — selected channels")
            self.plot_window.geometry("1350x780")
            self.plot_window.minsize(760, 420)
            self.plot_window.configure(bg="#050505")
            self.plot_window.rowconfigure(0, weight=1)
            self.plot_window.columnconfigure(0, weight=1)
            self.plot_window.protocol("WM_DELETE_WINDOW", self._close_plot_window)

            self.plot_figure = plt.Figure(figsize=(11.5, 7.6), dpi=90, facecolor="#050505")
            self.plot_canvas = FigureCanvasTkAgg(self.plot_figure, master=self.plot_window)
            widget = self.plot_canvas.get_tk_widget()
            widget.configure(bg="#050505", highlightthickness=0)
            widget.grid(row=0, column=0, sticky="nsew")
            self.plot_motion_cid = self.plot_canvas.mpl_connect("motion_notify_event", self._on_plot_hover)
            self.plot_toolbar = None
        else:
            self.plot_window.lift()

        self._rebuild_run_visibility_controls()
        self._refresh_live_plots(force=True)

    def _close_plot_window(self) -> None:
        if self.plot_window is not None:
            try:
                self.plot_window.destroy()
            except Exception:
                pass
        self.plot_window = None
        self.plot_figure = None
        self.plot_canvas = None
        self.plot_toolbar = None
        self.plot_controls_frame = None
        self.plot_line_metadata = []
        self.hover_annotation = None
        self.plot_motion_cid = None
        self.plot_update_pending = False
        self.last_plot_refresh_time = 0.0

    def _schedule_plot_refresh(self) -> None:
        if self.plot_window is None or self.plot_canvas is None:
            return
        if self.plot_update_pending:
            return
        self.plot_update_pending = True
        self.after(300, self._refresh_live_plots)

    def _style_dark_axis(self, ax) -> None:
        ax.set_facecolor("#050505")
        ax.title.set_color("#f2f2f2")
        ax.xaxis.label.set_color("#f2f2f2")
        ax.yaxis.label.set_color("#f2f2f2")
        ax.tick_params(colors="#dddddd")
        for spine in ax.spines.values():
            spine.set_color("#888888")
        ax.grid(True, color="#555555", alpha=0.45)

    def _run_x_offsets(self, rows_by_run: dict[int, list[ParsedLine]]) -> dict[int, float]:
        offsets: dict[int, float] = {}
        current_offset = 0.0
        gap_s = 0.15
        for run_id in sorted(rows_by_run):
            offsets[run_id] = current_offset
            local_times = []
            for row in rows_by_run[run_id]:
                t = row.values.get("t_ms")
                if isinstance(t, (int, float)):
                    local_times.append(float(t) / 1000.0)
            if local_times:
                current_offset += max(local_times) + gap_s
        return offsets

    def _refresh_live_plots(self, force: bool = False) -> None:
        self.plot_update_pending = False
        if self.plot_window is None or self.plot_figure is None or self.plot_canvas is None:
            return
        if not tk.Toplevel.winfo_exists(self.plot_window):
            self._close_plot_window()
            return

        selected = [name for name, var in self.plot_vars.items() if var.get()]
        self.plot_figure.clear()
        self.plot_figure.patch.set_facecolor("#050505")
        self.plot_line_metadata = []
        self.hover_annotation = None
        if not selected:
            ax = self.plot_figure.add_subplot(111)
            ax.text(0.5, 0.5, "No plot channels selected", ha="center", va="center", color="#f2f2f2")
            ax.axis("off")
            ax.set_facecolor("#050505")
            self.plot_canvas.draw_idle()
            return

        log_rows = [r for r in self.parsed_rows if r.tag in {"SPEED_LOG", "MOVE_LOG"}]
        # Keep every motor run since the last manual Reset live plot data.
        # If the session becomes very long, downsample for plotting only; raw log is still complete.
        if len(log_rows) > 5000:
            stride = max(1, len(log_rows) // 5000)
            log_rows = log_rows[::stride]

        if not log_rows:
            ax = self.plot_figure.add_subplot(111)
            ax.text(0.5, 0.5, "Waiting for live SPEED_LOG / MOVE_LOG data...", ha="center", va="center", color="#f2f2f2")
            ax.axis("off")
            ax.set_facecolor("#050505")
            self.plot_canvas.draw_idle()
            return

        rows_by_run: dict[int, list[ParsedLine]] = {}
        for row in log_rows:
            try:
                run_id = int(float(row.values.get("_run_id", 0)))
            except Exception:
                run_id = 0
            visible_var = self.run_visible_vars.get(run_id)
            if run_id and visible_var is not None and not visible_var.get():
                continue
            rows_by_run.setdefault(run_id, []).append(row)

        if not rows_by_run:
            ax = self.plot_figure.add_subplot(111)
            ax.text(0.5, 0.5, "No visible runs selected", ha="center", va="center", color="#f2f2f2")
            ax.axis("off")
            ax.set_facecolor("#050505")
            self.plot_canvas.draw_idle()
            return

        n = len(selected)
        label_by_key = {key: label for key, label, _ in PLOT_CHANNELS}
        x_offsets = self._run_x_offsets(rows_by_run) if self.plot_mode_var.get() == "timeline" else {rid: 0.0 for rid in rows_by_run}
        x_label = "timeline [s]" if self.plot_mode_var.get() == "timeline" else "time from command start [s]"

        for idx, channel in enumerate(selected, start=1):
            ax = self.plot_figure.add_subplot(n, 1, idx)
            title = label_by_key.get(channel, channel)
            plotted_any = False
            for run_id in sorted(rows_by_run):
                xs: list[float] = []
                ys: list[float] = []
                for row in rows_by_run[run_id]:
                    values = row.values
                    x = values.get("t_ms")
                    y = values.get(channel)
                    if isinstance(x, (int, float)) and isinstance(y, (int, float)):
                        xs.append(float(x) / 1000.0 + x_offsets.get(run_id, 0.0))
                        ys.append(float(y))
                if xs and ys:
                    meta = self.run_metadata.get(run_id, {})
                    line, = ax.plot(xs, ys, linewidth=1.5, label=f"run {run_id}", picker=6, color=run_color(run_id))
                    self.plot_line_metadata.append((line, f"run {run_id}"))
                    plotted_any = True
            if plotted_any:
                ax.set_ylabel(channel)
                ax.set_title(title)
                if idx == n:
                    ax.set_xlabel(x_label)
            else:
                ax.text(0.5, 0.5, f"No numeric data for {channel}", ha="center", va="center", color="#f2f2f2")
                ax.set_title(title)
            self._style_dark_axis(ax)
        self.plot_figure.tight_layout(rect=(0.0, 0.0, 1.0, 1.0))
        self.plot_canvas.draw_idle()

    def _on_plot_hover(self, event) -> None:
        if self.plot_canvas is None or self.plot_figure is None or event.inaxes is None:
            return
        for line, hover_text in self.plot_line_metadata:
            contains, info = line.contains(event)
            if not contains:
                continue
            xdata = line.get_xdata()
            ydata = line.get_ydata()
            indices = info.get("ind", []) if isinstance(info, dict) else []
            if len(indices) > 0:
                idx = int(indices[0])
                x = xdata[idx]
                y = ydata[idx]
            else:
                x = event.xdata
                y = event.ydata
            if self.hover_annotation is None or self.hover_annotation.axes is not event.inaxes:
                if self.hover_annotation is not None:
                    try:
                        self.hover_annotation.remove()
                    except Exception:
                        pass
                self.hover_annotation = event.inaxes.annotate(
                    "",
                    xy=(x, y),
                    xytext=(12, 12),
                    textcoords="offset points",
                    bbox=dict(boxstyle="round", fc="#1b1f24", ec="#aaaaaa", alpha=0.95),
                    color="#f2f2f2",
                    arrowprops=dict(arrowstyle="->", color="#aaaaaa"),
                )
            self.hover_annotation.xy = (x, y)
            self.hover_annotation.set_text(f"x={float(x):.3f}\ny={float(y):.3f}")
            self.hover_annotation.set_visible(True)
            self.plot_canvas.draw_idle()
            return
        if self.hover_annotation is not None and self.hover_annotation.get_visible():
            self.hover_annotation.set_visible(False)
            self.plot_canvas.draw_idle()

    def clear_parsed_data(self) -> None:
        self.parsed_rows.clear()
        self.speed_header = None
        self.move_header = None
        self.current_run_id = 0
        self.active_run_id = 0
        self.run_metadata.clear()
        self.run_visible_vars.clear()
        self.plot_line_metadata = []
        self.hover_annotation = None
        self._rebuild_run_visibility_controls()
        self._summary_write("Live plot data manually reset. Raw Arduino console kept.\n")
        self._refresh_live_plots(force=True)

    def clear_console(self) -> None:
        self.console.delete("1.0", tk.END)
        self._console_buffer = []

    def copy_full_log(self) -> None:
        log_text = self.console.get("1.0", tk.END)
        self.clipboard_clear()
        self.clipboard_append(log_text)
        self.update_idletasks()
        self._console_write("[GUI] Full Arduino log copied to clipboard.\n")

    def _flush_console_buffer(self) -> None:
        self._console_flush_after = None
        if not getattr(self, "_console_buffer", None):
            return
        try:
            chunk = "".join(self._console_buffer)
            self._console_buffer.clear()
            self.console.insert(tk.END, chunk)
            self.console.see(tk.END)
        except Exception:
            pass

    def _console_write(self, text: str) -> None:
        if not hasattr(self, "_console_buffer"):
            self._console_buffer = []
        self._console_buffer.append(text)
        if getattr(self, "_console_flush_after", None) is None:
            self._console_flush_after = self.after(35, self._flush_console_buffer)

    def _history_write(self, cmd: str) -> None:
        self.history_text.insert(tk.END, f"{time.strftime('%H:%M:%S')}  {cmd}\n")
        self.history_text.see(tk.END)

    def _summary_write(self, text: str) -> None:
        self.summary.insert(tk.END, text)
        self.summary.see(tk.END)

    @staticmethod
    def _is_float(x: str) -> bool:
        try:
            float(x)
            return True
        except Exception:
            return False

    def on_close(self) -> None:
        self._save_last_applied_parameters_state(source="gui_close")
        self.serial_client.disconnect()
        self.destroy()


def main() -> int:
    app = MotorGui()
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
