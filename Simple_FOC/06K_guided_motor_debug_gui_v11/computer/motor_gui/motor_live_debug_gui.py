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

import queue
import sys
import threading
import time
import tkinter as tk
from dataclasses import dataclass
from tkinter import messagebox, ttk

try:
    import serial  # type: ignore
    from serial.tools import list_ports  # type: ignore
except Exception:  # pragma: no cover
    serial = None
    list_ports = None


APP_TITLE = "Exoskeleton Motor Guided Debug GUI — 06K Quiet HB v11"
DEFAULT_BAUD = 115200

PLOT_CHANNELS: list[tuple[str, str, str]] = [
    ("angle_rad", "Encoder angle [rad]", "Absolute unwrapped AS5600 angle reported by firmware."),
    ("delta_rad", "Speed-test rotation Δθ [rad]", "Relative rotation during V speed characterization."),
    ("measured_delta_rad", "Move measured rotation Δθ [rad]", "Relative rotation achieved during M diagnostic move."),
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
    "Foundation V plots": {"delta_rad", "avg_velocity_rad_s", "q_cmd_v", "nFT"},
    "Tracking M plots": {"desired_angle_rad", "measured_delta_rad", "pos_error_rad", "q_cmd_v", "progress_pct", "nFT"},
    "Controller stress plots": {"pos_error_rad", "velocity_error_rad_s", "q_unsat_v", "q_cmd_v"},
}

GUIDANCE_TEXT = """Recommended workflow

1. Connection check
   Press Help (h), Sensor (s), Status (p). You should see CMD_RX and the matching Arduino response.

2. Motor init check
   Press Initialize Motor. Pass means sensorReady=1, driverReady=1, motorReady=1, focReady=1, nFT=1.

3. Foundation V test
   Run ±V sanity before any M test. This checks motor + driver + encoder + SimpleFOC voltage-torque path. If V fails, do not tune PID.

4. Gentle M diagnostic
   M is not a locked motion primitive. Use it only to inspect tracking, overshoot, saturation, and direction asymmetry.

What to change first

Overshoot: reduce Feedforward Voltage, Drive Floor Voltage, and/or Position Kp. Keep Ki/Kd at 0 initially.
Undershoot: first verify V foundation; then slightly increase Position Kp or Max Q-axis effort.
Oscillation: reduce Position Kp and feedforward. Do not add Ki. Derivative only after velocity/position signals are clean.
Saturation timeout: the request is too aggressive, the effort limit is too low, or the controller is asking for unavailable voltage.
nFT fault: stop. Check foundation and hardware state before tuning.

Safe tuning rule
For now, mostly use Position Kp, Max Position Correction Voltage, Feedforward Voltage, Drive Floor Voltage, and Q-command Slew Rate. Leave Ki, Kd, velocity PID, derivative filters, and control sign alone unless there is a specific reason.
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
        self.geometry("1700x950")
        self.minsize(950, 620)
        self.configure(bg="#111418")

        self.rx_queue: queue.Queue[bytes] = queue.Queue()
        self.status_queue: queue.Queue[str] = queue.Queue()
        self.serial_client = SerialClient(self.rx_queue.put, self.status_queue.put)
        self.decode_buffer = ""
        self.last_rx_total_when_command_sent = 0
        self.last_command_time = 0.0
        self.command_history: list[str] = []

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
        self.foundation_button = None
        self.controller_window = None
        self.plot_controls_frame = None
        self.run_visible_vars: dict[int, tk.BooleanVar] = {}
        self.run_metadata: dict[int, dict[str, str]] = {}
        self.plot_mode_var = tk.StringVar(value="overlay")
        self.plot_line_metadata = []
        self.hover_annotation = None
        self.plot_motion_cid = None

        # Controller parameter values are stored as StringVars so the main panel can stay compact
        # while the full editor lives in a separate window.
        self.p_kp_var = tk.StringVar(value="0.80")
        self.p_ki_var = tk.StringVar(value="0.00")
        self.p_kd_var = tk.StringVar(value="0.00")
        self.v_kp_var = tk.StringVar(value="0.00")
        self.v_ki_var = tk.StringVar(value="0.00")
        self.v_kd_var = tk.StringVar(value="0.00")
        self.pos_out_var = tk.StringVar(value="0.80")
        self.vel_out_var = tk.StringVar(value="0.00")
        self.pos_i_lim_var = tk.StringVar(value="0.00")
        self.vel_i_lim_var = tk.StringVar(value="0.00")
        self.pos_db_var = tk.StringVar(value="0.00")
        self.vel_db_var = tk.StringVar(value="0.00")
        self.pos_tau_var = tk.StringVar(value="0.00")
        self.vel_tau_var = tk.StringVar(value="0.00")
        self.ff_v_var = tk.StringVar(value="0.30")
        self.floor_v_var = tk.StringVar(value="0.12")
        self.slew_var = tk.StringVar(value="3.0")
        self.ctrl_sign_var = tk.StringVar(value="-1")

        self._build_style()
        self._build_layout()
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
        style.configure("TFrame", background="#111418")
        style.configure("TLabelframe", background="#111418", foreground="#ffffff")
        style.configure("TLabelframe.Label", background="#111418", foreground="#ffffff", font=("Segoe UI", 10, "bold"))
        style.configure("TLabel", background="#111418", foreground="#e9edf2")
        style.configure("TButton", padding=5)
        style.configure("Danger.TButton", foreground="#ffffff", background="#8b1e24")
        style.configure("Accent.TButton", foreground="#ffffff", background="#1e5f9f")
        style.configure("TCheckbutton", background="#111418", foreground="#e9edf2")
        style.configure("TNotebook", background="#111418")
        style.configure("TNotebook.Tab", padding=(8, 4))

    def _build_layout(self) -> None:
        self.columnconfigure(0, weight=1)
        self.rowconfigure(0, weight=1)

        # Main layout is intentionally resizable. The left control panel is scrollable,
        # so shrinking the application window no longer cuts off controls.
        main = ttk.PanedWindow(self, orient=tk.HORIZONTAL)
        main.grid(row=0, column=0, sticky="nsew", padx=8, pady=8)

        left_outer = ttk.Frame(main)
        right = ttk.Frame(main)
        main.add(left_outer, weight=0)
        main.add(right, weight=1)

        left_outer.rowconfigure(0, weight=1)
        left_outer.columnconfigure(0, weight=1)
        left_canvas = tk.Canvas(left_outer, bg="#111418", highlightthickness=0, width=620)
        left_scroll = ttk.Scrollbar(left_outer, orient="vertical", command=left_canvas.yview)
        left_canvas.grid(row=0, column=0, sticky="nsew")
        left_scroll.grid(row=0, column=1, sticky="ns")
        left_canvas.configure(yscrollcommand=left_scroll.set)

        left = ttk.Frame(left_canvas)
        left_window = left_canvas.create_window((0, 0), window=left, anchor="nw")

        def _update_left_scroll_region(_event=None):
            left_canvas.configure(scrollregion=left_canvas.bbox("all"))

        def _update_left_width(event):
            # Keep controls adapting to the available pane width instead of being clipped.
            left_canvas.itemconfigure(left_window, width=max(420, event.width))

        left.bind("<Configure>", _update_left_scroll_region)
        left_canvas.bind("<Configure>", _update_left_width)
        left_canvas.bind_all("<MouseWheel>", lambda e: left_canvas.yview_scroll(int(-1 * (e.delta / 120)), "units") if left_canvas.winfo_containing(e.x_root, e.y_root) in (left_canvas, left) or str(left_canvas.winfo_containing(e.x_root, e.y_root)).startswith(str(left_canvas)) else None)

        right.rowconfigure(1, weight=1)
        right.columnconfigure(0, weight=1)

        self._build_connection(left)
        self._build_guided_workflows(left)
        self._build_actions(left)
        self._build_parameters(left)
        self._build_console(right)

    def _entry(self, parent, default: str, width: int = 8) -> tk.Entry:
        e = tk.Entry(parent, width=width, bg="#f5f5f5", fg="#000000", insertbackground="#000000")
        e.insert(0, default)
        return e

    def _build_connection(self, parent) -> None:
        f = ttk.LabelFrame(parent, text="1. Serial connection")
        f.pack(fill="x", pady=(0, 6))
        for c in range(6):
            f.columnconfigure(c, weight=1)

        ttk.Label(f, text="Port").grid(row=0, column=0, sticky="w", padx=4, pady=2)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(f, textvariable=self.port_var, width=10)
        self.port_combo.grid(row=0, column=1, sticky="ew", padx=4, pady=2)
        ttk.Button(f, text="Refresh", command=self.refresh_ports).grid(row=0, column=2, sticky="ew", padx=4, pady=2)

        ttk.Label(f, text="Baud").grid(row=0, column=3, sticky="w", padx=4, pady=2)
        self.baud_entry = self._entry(f, str(DEFAULT_BAUD), 7)
        self.baud_entry.grid(row=0, column=4, sticky="w", padx=4, pady=2)

        ttk.Label(f, text="Line").grid(row=1, column=0, sticky="w", padx=4, pady=2)
        self.line_ending_var = tk.StringVar(value="LF")
        ttk.Combobox(f, textvariable=self.line_ending_var, values=["LF", "CRLF"], width=6, state="readonly").grid(row=1, column=1, sticky="w", padx=4, pady=2)

        ttk.Label(f, text="DTR").grid(row=1, column=2, sticky="w", padx=4, pady=2)
        self.dtr_var = tk.StringVar(value="Reset pulse")
        ttk.Combobox(f, textvariable=self.dtr_var, values=["Reset pulse", "DTR high", "DTR low", "Leave default"], width=13, state="readonly").grid(row=1, column=3, sticky="w", padx=4, pady=2)

        self.rts_low_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="RTS low", variable=self.rts_low_var).grid(row=1, column=4, columnspan=2, sticky="w", padx=4, pady=2)

        self.connect_btn = ttk.Button(f, text="Connect", style="Accent.TButton", command=self.toggle_connect)
        self.connect_btn.grid(row=2, column=0, columnspan=2, sticky="ew", padx=4, pady=4)
        ttk.Button(f, text="Clear console", command=self.clear_console).grid(row=2, column=2, columnspan=2, sticky="ew", padx=4, pady=4)
        ttk.Button(f, text="Copy full log", command=self.copy_full_log).grid(row=2, column=4, columnspan=2, sticky="ew", padx=4, pady=4)
        ttk.Button(f, text="Probe identity (q)", command=lambda: self.send_command("q")).grid(row=3, column=0, columnspan=6, sticky="ew", padx=4, pady=(0, 4))

        self.conn_status = ttk.Label(f, text="Disconnected. Connect, wait for GUI_READY, then h/s/p. Use B for one heartbeat.", wraplength=520)
        self.conn_status.grid(row=4, column=0, columnspan=6, sticky="w", padx=4, pady=2)
        self.byte_status = ttk.Label(f, text="RX 0 B / TX 0 B")
        self.byte_status.grid(row=5, column=0, columnspan=6, sticky="w", padx=4, pady=2)

    def _build_guided_workflows(self, parent) -> None:
        f = ttk.LabelFrame(parent, text="0. Guided workflows")
        f.pack(fill="x", pady=(0, 8))
        for c in range(2):
            f.columnconfigure(c, weight=1)
        ttk.Label(
            f,
            text="Use these in order. Plot data is kept until you manually press Reset live plot data.",
            foreground="#ffd166",
            wraplength=560,
        ).grid(row=0, column=0, columnspan=2, sticky="w", padx=6, pady=(4, 6))
        self.foundation_button = ttk.Button(f, text="1) Run Foundation Check: init once → ±V", style="Accent.TButton", command=self.run_foundation_check)
        self.foundation_button.grid(row=1, column=0, columnspan=2, sticky="ew", padx=6, pady=4)
        ttk.Button(f, text="2) Run Gentle M Check: +1 rad then -1 rad", command=self.run_gentle_m_check).grid(row=2, column=0, columnspan=2, sticky="ew", padx=6, pady=4)
        ttk.Button(f, text="Load Safe Defaults", command=self.apply_safe_defaults).grid(row=3, column=0, sticky="ew", padx=6, pady=4)
        ttk.Button(f, text="Load Previous Working Defaults", command=self.apply_working_defaults).grid(row=3, column=1, sticky="ew", padx=6, pady=4)
        ttk.Button(f, text="Show V foundation plots\nΔθ, avg velocity, q voltage, nFT", command=lambda: self.set_plot_preset("Foundation V plots", open_after=True)).grid(row=4, column=0, sticky="ew", padx=6, pady=4)
        ttk.Button(f, text="Show M tracking plots\ndesired/measured/error/q/progress", command=lambda: self.set_plot_preset("Tracking M plots", open_after=True)).grid(row=4, column=1, sticky="ew", padx=6, pady=4)

    def _build_actions(self, parent) -> None:
        f = ttk.LabelFrame(parent, text="2. Commands and motor actions")
        f.pack(fill="x", pady=(0, 8))
        for c in range(3):
            f.columnconfigure(c, weight=1)

        ttk.Button(f, text="Help (h)", command=lambda: self.send_command("h")).grid(row=0, column=0, sticky="ew", padx=6, pady=4)
        ttk.Button(f, text="Sensor (s)", command=lambda: self.send_command("s")).grid(row=0, column=1, sticky="ew", padx=6, pady=4)
        ttk.Button(f, text="Status (p)", command=lambda: self.send_command("p")).grid(row=0, column=2, sticky="ew", padx=6, pady=4)

        self.init_button = ttk.Button(f, text="Initialize Motor: s → i → p", style="Accent.TButton", command=self.run_init_sequence)
        self.init_button.grid(row=1, column=0, columnspan=2, sticky="ew", padx=6, pady=6)
        ttk.Button(f, text="STOP / Disable Output (0)", style="Danger.TButton", command=lambda: self.send_command("0")).grid(row=1, column=2, sticky="ew", padx=6, pady=6)

        ttk.Separator(f).grid(row=2, column=0, columnspan=3, sticky="ew", padx=6, pady=6)
        ttk.Label(f, text="V speed characterization — trusted foundation test", font=("Segoe UI", 9, "bold")).grid(row=3, column=0, columnspan=3, sticky="w", padx=6)
        self.v_dir = self._entry(f, "1", 7)
        self.v_sec = self._entry(f, "0.5", 7)
        self.v_effort = self._entry(f, "1.5", 7)
        self._field_row(f, 4, "Direction", self.v_dir, "1 or -1")
        self._field_row(f, 5, "Duration [s]", self.v_sec, "constant effort duration")
        self._field_row(f, 6, "Q-axis effort [V]", self.v_effort, "voltage effort, not current")
        ttk.Button(f, text="Run V", command=self.run_v).grid(row=7, column=0, sticky="ew", padx=6, pady=4)
        ttk.Button(f, text="Run ±V sanity", command=self.run_v_sanity).grid(row=7, column=1, columnspan=2, sticky="ew", padx=6, pady=4)

        ttk.Label(f, text="M timed move — diagnostic only, not locked primitive", font=("Segoe UI", 9, "bold")).grid(row=8, column=0, columnspan=3, sticky="w", padx=6, pady=(10, 0))
        self.m_rad = self._entry(f, "1", 7)
        self.m_sec = self._entry(f, "5", 7)
        self.m_effort = self._entry(f, "0.8", 7)
        self._field_row(f, 9, "Target rotation [rad]", self.m_rad, "relative angle command")
        self._field_row(f, 10, "Duration [s]", self.m_sec, "planned motion duration")
        self._field_row(f, 11, "Max Q-axis effort [V]", self.m_effort, "per-command voltage limit")
        ttk.Button(f, text="Run M diagnostic", command=self.run_m).grid(row=12, column=0, columnspan=3, sticky="ew", padx=6, pady=4)

    def _field_row(self, parent, row: int, label: str, entry: tk.Entry, help_text: str) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", padx=6, pady=2)
        entry.grid(row=row, column=1, sticky="w", padx=6, pady=2)
        ttk.Label(parent, text=help_text, foreground="#b7c7d9", wraplength=260).grid(row=row, column=2, sticky="w", padx=6, pady=2)

    def _build_parameters(self, parent) -> None:
        outer = ttk.LabelFrame(parent, text="3. Controller parameters")
        outer.pack(fill="x", pady=(0, 8))
        for c in range(2):
            outer.columnconfigure(c, weight=1)
        ttk.Label(
            outer,
            text="Controller tuning is opened in a separate window so the main debug panel stays readable.",
            foreground="#b7c7d9",
            wraplength=560,
        ).grid(row=0, column=0, columnspan=2, sticky="w", padx=6, pady=(4, 6))
        ttk.Button(outer, text="Open controller parameter editor", style="Accent.TButton", command=self.open_controller_parameter_window).grid(row=1, column=0, columnspan=2, sticky="ew", padx=6, pady=4)
        ttk.Button(outer, text="Load + Apply Safe Defaults", command=self.apply_safe_defaults).grid(row=2, column=0, sticky="ew", padx=6, pady=4)
        ttk.Button(outer, text="Load + Apply Previous Working Defaults", command=self.apply_working_defaults).grid(row=2, column=1, sticky="ew", padx=6, pady=4)
        ttk.Label(outer, text="Safe defaults are conservative for gentle M diagnostics. Previous working defaults are more aggressive.", foreground="#ffd166", wraplength=560).grid(row=3, column=0, columnspan=2, sticky="w", padx=6, pady=(2, 6))

    def _entry_var(self, parent, var: tk.StringVar, width: int = 8) -> tk.Entry:
        return tk.Entry(parent, textvariable=var, width=width, bg="#f5f5f5", fg="#000000", insertbackground="#000000")

    def open_controller_parameter_window(self) -> None:
        if self.controller_window is not None and tk.Toplevel.winfo_exists(self.controller_window):
            self.controller_window.lift()
            return
        self.controller_window = tk.Toplevel(self)
        self.controller_window.title("Controller parameter editor")
        self.controller_window.geometry("760x780")
        self.controller_window.configure(bg="#111418")
        self.controller_window.protocol("WM_DELETE_WINDOW", self._close_controller_parameter_window)

        outer = ttk.Frame(self.controller_window)
        outer.pack(fill="both", expand=True, padx=8, pady=8)
        canvas = tk.Canvas(outer, bg="#111418", highlightthickness=0)
        scrollbar = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
        body = ttk.Frame(canvas)
        body.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=body, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")
        for c in range(3):
            body.columnconfigure(c, weight=1)

        r = 0
        ttk.Label(body, text="Recommended starting profiles", font=("Segoe UI", 10, "bold")).grid(row=r, column=0, columnspan=3, sticky="w", padx=6, pady=(4, 6)); r += 1
        ttk.Label(body, text="Use profiles instead of randomly editing every field. They update the fields and send the matching serial commands.", foreground="#b7c7d9", wraplength=680).grid(row=r, column=0, columnspan=3, sticky="w", padx=6, pady=(0, 6)); r += 1
        ttk.Button(body, text="Load + Apply Safe Defaults", command=self.apply_safe_defaults).grid(row=r, column=0, columnspan=3, sticky="ew", padx=6, pady=3); r += 1
        ttk.Button(body, text="Load + Apply Previous Working Defaults", command=self.apply_working_defaults).grid(row=r, column=0, columnspan=3, sticky="ew", padx=6, pady=3); r += 1
        ttk.Separator(body).grid(row=r, column=0, columnspan=3, sticky="ew", padx=6, pady=(8, 8)); r += 1

        ttk.Label(body, text="Safe tuning — change these first", font=("Segoe UI", 10, "bold")).grid(row=r, column=0, columnspan=3, sticky="w", padx=6, pady=(4, 6)); r += 1
        ttk.Label(body, text="Primary knobs: Position Kp, Max Position Correction Voltage, Feedforward Voltage, Drive Floor Voltage, and Q-command Slew Rate. Leave Ki/Kd and velocity PID at 0 until there is a reason.", foreground="#ffd166", wraplength=680).grid(row=r, column=0, columnspan=3, sticky="w", padx=6, pady=(0, 8)); r += 1

        def field(row: int, label: str, var: tk.StringVar, help_text: str) -> None:
            ttk.Label(body, text=label).grid(row=row, column=0, sticky="w", padx=6, pady=2)
            self._entry_var(body, var).grid(row=row, column=1, sticky="w", padx=6, pady=2)
            ttk.Label(body, text=help_text, foreground="#b7c7d9", wraplength=410).grid(row=row, column=2, sticky="w", padx=6, pady=2)

        ttk.Label(body, text="PID gains", font=("Segoe UI", 10, "bold")).grid(row=r, column=0, columnspan=3, sticky="w", padx=6, pady=(4, 6)); r += 1
        for label, var, help_text in [
            ("Position Proportional Gain Kp", self.p_kp_var, "reacts to angle error"),
            ("Position Integral Gain Ki", self.p_ki_var, "accumulates persistent angle error; keep 0 initially"),
            ("Position Derivative Gain Kd", self.p_kd_var, "damping from error rate; sensitive to noise"),
            ("Velocity Proportional Gain Kp", self.v_kp_var, "velocity correction; diagnostic only for now"),
            ("Velocity Integral Gain Ki", self.v_ki_var, "keep 0 unless validated"),
            ("Velocity Derivative Gain Kd", self.v_kd_var, "usually 0 unless velocity is stable"),
        ]:
            field(r, label, var, help_text); r += 1
        ttk.Button(body, text="Apply PID Gains (J)", command=self.apply_pid_gains).grid(row=r, column=0, columnspan=3, sticky="ew", padx=6, pady=6); r += 1

        ttk.Label(body, text="PID voltage/integral limits", font=("Segoe UI", 10, "bold")).grid(row=r, column=0, columnspan=3, sticky="w", padx=6, pady=(10, 6)); r += 1
        for label, var, help_text in [
            ("Maximum Position Correction Voltage", self.pos_out_var, "max q-axis voltage from position PID"),
            ("Maximum Velocity Correction Voltage", self.vel_out_var, "max q-axis voltage from velocity PID"),
            ("Position Integral Limit", self.pos_i_lim_var, "anti-windup limit for angle integral"),
            ("Velocity Integral Limit", self.vel_i_lim_var, "anti-windup limit for velocity integral"),
        ]:
            field(r, label, var, help_text); r += 1
        ttk.Button(body, text="Apply PID Limits (L)", command=self.apply_pid_limits).grid(row=r, column=0, columnspan=3, sticky="ew", padx=6, pady=6); r += 1

        ttk.Label(body, text="Deadband / derivative filter", font=("Segoe UI", 10, "bold")).grid(row=r, column=0, columnspan=3, sticky="w", padx=6, pady=(10, 6)); r += 1
        for label, var, help_text in [
            ("Position Deadband [rad]", self.pos_db_var, "ignore very small angle error"),
            ("Velocity Deadband [rad/s]", self.vel_db_var, "ignore very small velocity error"),
            ("Position Derivative Filter Tau [s]", self.pos_tau_var, "low-pass for derivative term"),
            ("Velocity Derivative Filter Tau [s]", self.vel_tau_var, "low-pass for velocity derivative"),
        ]:
            field(r, label, var, help_text); r += 1
        ttk.Button(body, text="Apply Deadbands (D)", command=self.apply_deadbands).grid(row=r, column=0, columnspan=3, sticky="ew", padx=6, pady=4); r += 1
        ttk.Button(body, text="Apply Derivative Filters (T)", command=self.apply_taus).grid(row=r, column=0, columnspan=3, sticky="ew", padx=6, pady=4); r += 1

        ttk.Label(body, text="Motion shaping / advanced", font=("Segoe UI", 10, "bold")).grid(row=r, column=0, columnspan=3, sticky="w", padx=6, pady=(10, 6)); r += 1
        for label, var, help_text in [
            ("Feedforward Voltage", self.ff_v_var, "planned push in desired motion direction"),
            ("Drive Floor Voltage", self.floor_v_var, "minimum push to overcome static friction"),
            ("Q-command Slew Rate [V/s]", self.slew_var, "limits how fast q voltage changes"),
            ("Control Sign", self.ctrl_sign_var, "advanced; -1 is current known-good sign"),
        ]:
            field(r, label, var, help_text); r += 1
        ttk.Button(body, text="Apply Feedforward/Floor (F)", command=self.apply_feedforward).grid(row=r, column=0, columnspan=3, sticky="ew", padx=6, pady=4); r += 1
        ttk.Button(body, text="Apply Slew Rate (A)", command=self.apply_slew).grid(row=r, column=0, columnspan=3, sticky="ew", padx=6, pady=4); r += 1
        ttk.Button(body, text="Apply Control Sign (C)", command=self.apply_control_sign).grid(row=r, column=0, columnspan=3, sticky="ew", padx=6, pady=4); r += 1

    def _close_controller_parameter_window(self) -> None:
        if self.controller_window is not None:
            try:
                self.controller_window.destroy()
            except Exception:
                pass
        self.controller_window = None

    def _build_console(self, parent) -> None:
        top = ttk.Frame(parent)
        top.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        top.columnconfigure(0, weight=1)
        self.command_entry = tk.Entry(top, bg="#f7f7f7", fg="#000000", insertbackground="#000000")
        self.command_entry.grid(row=0, column=0, sticky="ew", padx=(0, 6))
        self.command_entry.bind("<Return>", lambda e: self.send_manual())
        ttk.Button(top, text="Send", command=self.send_manual).grid(row=0, column=1, padx=2)

        notebook = ttk.Notebook(parent)
        notebook.grid(row=1, column=0, sticky="nsew")
        parent.rowconfigure(1, weight=1)

        console_frame = ttk.Frame(notebook)
        notebook.add(console_frame, text="Full Arduino log")
        console_frame.rowconfigure(0, weight=1)
        console_frame.columnconfigure(0, weight=1)
        self.console = tk.Text(console_frame, bg="#000000", fg="#d8f3dc", insertbackground="#ffffff", wrap="word", undo=False)
        self.console.grid(row=0, column=0, sticky="nsew")
        yscroll = ttk.Scrollbar(console_frame, orient="vertical", command=self.console.yview)
        yscroll.grid(row=0, column=1, sticky="ns")
        self.console.configure(yscrollcommand=yscroll.set)

        summary_frame = ttk.Frame(notebook)
        notebook.add(summary_frame, text="Run summary / advisor")
        summary_frame.rowconfigure(0, weight=1)
        summary_frame.columnconfigure(0, weight=1)
        self.summary = tk.Text(summary_frame, bg="#050505", fg="#f5f5f5", wrap="word")
        self.summary.grid(row=0, column=0, sticky="nsew")
        self._summary_write("Run summary appears here after SPEED_RESULT / MOVE_RESULT / ABORT / FAULT.\n")

        plots_frame = ttk.Frame(notebook)
        notebook.add(plots_frame, text="Plot channels")
        plots_frame.columnconfigure(0, weight=1)
        plots_frame.columnconfigure(1, weight=1)
        self.plot_vars: dict[str, tk.BooleanVar] = {}
        ttk.Label(plots_frame, text="Use plot presets to choose meaningful channels. Plot data is never reset automatically; every motor run stays visible until you press Reset live plot data.", wraplength=760).grid(row=0, column=0, columnspan=2, sticky="w", padx=10, pady=(8, 10))
        preset_frame = ttk.Frame(plots_frame)
        preset_frame.grid(row=1, column=0, columnspan=2, sticky="ew", padx=10, pady=(0, 8))
        for c in range(3):
            preset_frame.columnconfigure(c, weight=1)
        ttk.Button(preset_frame, text="V foundation plots: Δθ / avg velocity / q voltage / nFT", command=lambda: self.set_plot_preset("Foundation V plots", open_after=True)).grid(row=0, column=0, sticky="ew", padx=3)
        ttk.Button(preset_frame, text="M tracking plots: desired / measured / error / q / progress", command=lambda: self.set_plot_preset("Tracking M plots", open_after=True)).grid(row=0, column=1, sticky="ew", padx=3)
        ttk.Button(preset_frame, text="Controller stress plots: errors / requested vs applied q", command=lambda: self.set_plot_preset("Controller stress plots", open_after=True)).grid(row=0, column=2, sticky="ew", padx=3)
        ttk.Separator(plots_frame).grid(row=2, column=0, columnspan=2, sticky="ew", padx=10, pady=(2, 8))
        r = 3
        for key, label, description in PLOT_CHANNELS:
            var = tk.BooleanVar(value=key in DEFAULT_PLOT_SELECTION)
            self.plot_vars[key] = var
            ttk.Checkbutton(plots_frame, text=label, variable=var).grid(row=r, column=0, sticky="w", padx=10, pady=3)
            ttk.Label(plots_frame, text=description, foreground="#b7c7d9", wraplength=620).grid(row=r, column=1, sticky="w", padx=10, pady=3)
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

        guidance_frame = ttk.Frame(notebook)
        notebook.add(guidance_frame, text="Guidance / what to change")
        guidance_frame.rowconfigure(0, weight=1)
        guidance_frame.columnconfigure(0, weight=1)
        self.guidance_text = tk.Text(guidance_frame, bg="#050505", fg="#f5f5f5", wrap="word")
        self.guidance_text.grid(row=0, column=0, sticky="nsew")
        self.guidance_text.insert(tk.END, GUIDANCE_TEXT)
        self.guidance_text.config(state="disabled")

        hist_frame = ttk.Frame(notebook)
        notebook.add(hist_frame, text="Command history")
        hist_frame.rowconfigure(0, weight=1)
        hist_frame.columnconfigure(0, weight=1)
        self.history_text = tk.Text(hist_frame, bg="#050505", fg="#f5f5f5")
        self.history_text.grid(row=0, column=0, sticky="nsew")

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
            self.connect_btn.config(text="Connect")
            self.conn_status.config(text="Disconnected")
            self._console_write("[GUI] Disconnected.\n")
            return
        try:
            port = self.port_var.get().strip()
            baud = int(self.baud_entry.get().strip())
            self._reset_session_state_on_connect()
            self.serial_client.connect(port, baud, self.dtr_var.get(), self.rts_low_var.get())
            self.connect_btn.config(text="Disconnect")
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
        if is_init and self.init_attempted and not allow_init_command:
            self._console_write("[GUI BLOCKED] Init was already attempted in this session. Do not re-run init; power-cycle/reconnect if a new init is needed.\n")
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

    def _set_init_button_state(self, enabled: bool) -> None:
        state = "normal" if enabled else "disabled"
        if self.init_button is not None:
            try:
                self.init_button.config(state=state)
            except Exception:
                pass

    def _reset_session_state_on_connect(self) -> None:
        self.init_attempted = False
        self.init_verified = False
        self.init_in_progress = False
        self.motion_active = False
        self.deferred_command_warned = False
        self._set_init_button_state(True)

    def run_init_sequence(self) -> None:
        if self.init_attempted:
            self._console_write("[GUI BLOCKED] Init already ran/was attempted in this session. Do not re-run init; use p/status or power-cycle/reconnect.\n")
            self._set_init_button_state(False)
            return
        self.init_attempted = True
        self.init_in_progress = True
        self._set_init_button_state(False)
        self._console_write("[GUI] Init sequence queued once: s -> i -> p\n")
        self.send_command("s")
        self.after(350, lambda: self.send_command("i", allow_init_command=True))
        # initFOC can take several seconds; wait for INIT_END instead of issuing false timeout warnings.
        self.after(5600, lambda: self.send_command("p"))

    def run_v(self) -> None:
        self.set_plot_preset("Foundation V plots", open_after=False)
        self.send_command(f"V {self.v_dir.get()} {self.v_sec.get()} {self.v_effort.get()}")

    def run_v_sanity(self) -> None:
        self.set_plot_preset("Foundation V plots", open_after=True)
        sec = self.v_sec.get()
        effort = self.v_effort.get()
        self.send_command(f"V 1 {sec} {effort}")
        delay_ms = int(max(1.5, float(sec) + 0.8) * 1000) if self._is_float(sec) else 1800
        self.after(delay_ms, lambda: self.send_command_when_idle(f"V -1 {sec} {effort}"))

    def run_foundation_check(self) -> None:
        """Guided acceptance test. Init is sent only once; later checks reuse the existing init state."""
        self.set_plot_preset("Foundation V plots", open_after=True)
        self._summary_set(
            "Foundation Check queued.\n\n"
            "Expected pass: ready flags after init; then both V directions should show about 25–35 rad/s average velocity with nFT=1.\n"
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

        self.init_attempted = True
        self.init_in_progress = True
        self._set_init_button_state(False)
        self.send_command("s")
        self.after(350, lambda: self.send_command("i", allow_init_command=True))
        self.after(5600, lambda: self.send_command("p"))
        self.after(6200, lambda: self.send_command_when_idle(f"V 1 {sec} {effort}"))
        self.after(6200 + delay_ms, lambda: self.send_command_when_idle(f"V -1 {sec} {effort}"))

    def run_gentle_m_check(self) -> None:
        """Guided M diagnostic: gentle move both directions."""
        self.set_plot_preset("Tracking M plots", open_after=True)
        self._summary_set(
            "Gentle M Check queued.\n\n"
            "This is a diagnostic, not a locked motion primitive. Watch desired angle, measured rotation, position error, q command, progress, and nFT.\n"
        )
        rad = self.m_rad.get() or "1"
        sec = self.m_sec.get() or "5"
        effort = self.m_effort.get() or "0.8"
        self.send_command(f"M {rad} {sec} {effort}")
        delay_ms = int(max(2.0, float(sec) + 1.0) * 1000) if self._is_float(sec) else 6500
        self.after(delay_ms, lambda: self.send_command_when_idle(f"M -{str(rad).lstrip('-')} {sec} {effort}"))

    def run_m(self) -> None:
        self.set_plot_preset("Tracking M plots", open_after=False)
        self.send_command(f"M {self.m_rad.get()} {self.m_sec.get()} {self.m_effort.get()}")

    def _set_entry(self, entry: tk.Entry, value: str) -> None:
        entry.delete(0, tk.END)
        entry.insert(0, value)

    def apply_safe_defaults(self) -> None:
        """Conservative defaults for first M diagnostic attempts."""
        values = {
            self.p_kp_var: "0.50", self.p_ki_var: "0.00", self.p_kd_var: "0.00",
            self.v_kp_var: "0.00", self.v_ki_var: "0.00", self.v_kd_var: "0.00",
            self.pos_out_var: "0.50", self.vel_out_var: "0.00", self.pos_i_lim_var: "0.00", self.vel_i_lim_var: "0.00",
            self.ff_v_var: "0.10", self.floor_v_var: "0.05", self.slew_var: "2.0",
        }
        for var, value in values.items():
            var.set(value)
        self._summary_set("Safe Defaults applied. Use these for gentle M diagnostics before increasing motion size.\n")
        self.send_command("J 0.50 0.00 0.00 0.00 0.00 0.00")
        self.after(120, lambda: self.send_command("L 0.50 0.00 0.00 0.00"))
        self.after(240, lambda: self.send_command("F 0.10 0.05"))
        self.after(360, lambda: self.send_command("A 2.0"))

    def apply_working_defaults(self) -> None:
        """Previous working but more aggressive defaults from the 06I tests."""
        values = {
            self.p_kp_var: "0.80", self.p_ki_var: "0.00", self.p_kd_var: "0.00",
            self.v_kp_var: "0.00", self.v_ki_var: "0.00", self.v_kd_var: "0.00",
            self.pos_out_var: "0.80", self.vel_out_var: "0.00", self.pos_i_lim_var: "0.00", self.vel_i_lim_var: "0.00",
            self.ff_v_var: "0.30", self.floor_v_var: "0.12", self.slew_var: "3.0",
        }
        for var, value in values.items():
            var.set(value)
        self._summary_set("Previous Working Defaults applied. These may overshoot; use only after foundation passes.\n")
        self.send_command("J 0.80 0.00 0.00 0.00 0.00 0.00")
        self.after(120, lambda: self.send_command("L 0.80 0.00 0.00 0.00"))
        self.after(240, lambda: self.send_command("F 0.30 0.12"))
        self.after(360, lambda: self.send_command("A 3.0"))

    def set_plot_preset(self, preset_name: str, open_after: bool = False) -> None:
        selected = PLOT_PRESETS.get(preset_name)
        if not selected:
            return
        for key, var in self.plot_vars.items():
            var.set(key in selected)
        self._summary_set(f"Plot preset selected: {preset_name}. Plot data was not reset. Use Reset live plot data manually if needed.\n")
        if open_after:
            self.open_plots()
        else:
            self._refresh_live_plots(force=True)

    def apply_pid_gains(self) -> None:
        self.send_command(f"J {self.p_kp_var.get()} {self.p_ki_var.get()} {self.p_kd_var.get()} {self.v_kp_var.get()} {self.v_ki_var.get()} {self.v_kd_var.get()}")

    def apply_pid_limits(self) -> None:
        self.send_command(f"L {self.pos_out_var.get()} {self.vel_out_var.get()} {self.pos_i_lim_var.get()} {self.vel_i_lim_var.get()}")

    def apply_deadbands(self) -> None:
        self.send_command(f"D {self.pos_db_var.get()} {self.vel_db_var.get()}")

    def apply_taus(self) -> None:
        self.send_command(f"T {self.pos_tau_var.get()} {self.vel_tau_var.get()}")

    def apply_feedforward(self) -> None:
        self.send_command(f"F {self.ff_v_var.get()} {self.floor_v_var.get()}")

    def apply_slew(self) -> None:
        self.send_command(f"A {self.slew_var.get()}")

    def apply_control_sign(self) -> None:
        self.send_command(f"C {self.ctrl_sign_var.get()}")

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

    def _handle_rx_bytes(self, data: bytes) -> None:
        text = data.decode("utf-8", errors="replace")
        self._console_write(text)
        self.decode_buffer += text
        while "\n" in self.decode_buffer:
            line, self.decode_buffer = self.decode_buffer.split("\n", 1)
            self._handle_line(line.rstrip("\r"))

    def _fmt_number(self, value, digits: int = 2) -> str:
        try:
            x = float(value)
            if abs(x - round(x)) < 1e-6:
                return str(int(round(x)))
            return f"{x:.{digits}f}".rstrip("0").rstrip(".")
        except Exception:
            return str(value)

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
        meta = self.run_metadata[run_id]
        meta["result"] = result
        meta["hover"] = f"run {run_id} | {meta['detail']} | {result}"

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
        parsed = parse_key_value_line(line)
        if parsed is not None and parsed.tag in {"SPEED_BEGIN", "MOVE_BEGIN"}:
            self.motion_active = True
            self.current_run_id += 1
            self.active_run_id = self.current_run_id
            self._register_run_metadata(self.active_run_id, parsed)
            self._refresh_live_plots()
        if parsed is not None:
            if parsed.tag == "INIT_BEGIN":
                self.init_attempted = True
                self.init_in_progress = True
                self._set_init_button_state(False)
            if parsed.tag == "AFTER_INIT_FOC":
                en = self._float_or_none(parsed.values.get("EN"))
                foc = self._float_or_none(parsed.values.get("focReady"))
                nft = self._float_or_none(parsed.values.get("nFT"))
                if en == 1 and foc == 1 and nft == 1:
                    self.init_verified = True
                    self._set_init_button_state(False)
            if parsed.tag == "INIT_END":
                self.init_in_progress = False
                self._set_init_button_state(False)
            if parsed.tag == "STATUS":
                sensor = self._float_or_none(parsed.values.get("sensorReady"))
                driver = self._float_or_none(parsed.values.get("driverReady"))
                motor = self._float_or_none(parsed.values.get("motorReady"))
                foc = self._float_or_none(parsed.values.get("focReady"))
                nft = self._float_or_none(parsed.values.get("nFT"))
                if sensor == 1 and driver == 1 and motor == 1 and foc == 1 and nft == 1:
                    self.init_verified = True
                    self._set_init_button_state(False)
            self.parsed_rows.append(parsed)
            if parsed.tag in {"SPEED_RESULT", "MOVE_RESULT", "MOVE_ABORT", "MOVE_FAULT", "SPEED_ABORT", "SPEED_FAULT"}:
                self._update_run_result(self.active_run_id, parsed)
                self.motion_active = False
                self._rebuild_run_visibility_controls()
            if parsed.tag == "MOTOR_DISABLED":
                self.motion_active = False
            if parsed.tag in {"SPEED_RESULT", "MOVE_RESULT", "MOVE_ABORT", "MOVE_FAULT", "SPEED_ABORT", "SPEED_FAULT", "STATUS", "BOOT", "FAULT_STATUS"}:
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
                        "BROAD PASS for diagnostic motion. Repeat opposite direction before trusting symmetry.",
                        "If both directions pass repeatedly, then increase target slowly.",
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

    def copy_full_log(self) -> None:
        log_text = self.console.get("1.0", tk.END)
        self.clipboard_clear()
        self.clipboard_append(log_text)
        self.update_idletasks()
        self._console_write("[GUI] Full Arduino log copied to clipboard.\n")

    def _console_write(self, text: str) -> None:
        self.console.insert(tk.END, text)
        self.console.see(tk.END)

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
        self.serial_client.disconnect()
        self.destroy()


def main() -> int:
    app = MotorGui()
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
