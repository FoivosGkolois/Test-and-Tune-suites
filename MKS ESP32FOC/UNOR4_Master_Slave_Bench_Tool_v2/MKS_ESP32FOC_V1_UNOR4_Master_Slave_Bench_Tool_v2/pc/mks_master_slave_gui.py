from __future__ import annotations

import math
import os
from pathlib import Path
import queue
import random
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from collections import deque
from typing import Any

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # demo mode remains usable
    serial = None
    list_ports = None

from protocol import Telemetry, format_command, parse_line
from session_logger import SessionLogger

ROOT = Path(__file__).resolve().parents[1]
LOGS_DIR = ROOT / "logs"
BAUD = 115200
BOARD_LABEL = "UNO R4"
BOARD_CODE = "UNOR4"


class SerialClient:
    def __init__(self, port: str) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed")
        self.serial = serial.Serial(port, BAUD, timeout=0.05, write_timeout=0.2)
        self.rx: queue.Queue[str] = queue.Queue()
        self.running = True
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self) -> None:
        while self.running:
            try:
                raw = self.serial.readline()
                if raw:
                    self.rx.put(raw.decode("utf-8", errors="replace").strip())
            except Exception as exc:
                self.rx.put(f"LOCAL_ERROR,{exc}")
                self.running = False

    def write(self, text: str) -> None:
        self.serial.write(text.encode("utf-8"))

    def close(self) -> None:
        self.running = False
        try:
            self.serial.close()
        except Exception:
            pass


class DemoClient:
    """Safe simulation of the complete GUI -> UNO R4 -> MKS chain."""

    def __init__(self) -> None:
        self.rx: queue.Queue[str] = queue.Queue()
        self.running = True
        self.calibrated = False
        self.slave_ready = False
        self.armed = False
        self.test_running = False
        self.estop = False
        self.mode = "TORQUE"
        self.profile = "HOLD"
        self.p1 = 0.0
        self.p2 = 0.0
        self.p3 = 0.0
        self.duration = 5.0
        self.test_start = time.monotonic()
        self.angle = 0.0
        self.velocity = 0.0
        self.iq = 0.0
        self.max_current = 0.5
        self.max_velocity = 12.0
        self.min_pos = -math.pi
        self.max_pos = math.pi
        self.kt = 0.05
        self.sample = 0
        self.command_seq = 0
        self.start = time.monotonic()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        self.rx.put(
            "HELLO,UNOR4_MKS_MASTER_BENCH,MASTER,4.0.0,115200,"
            "UNOR4_MASTER;MKS_SLAVE;ONE_TIME_CAL;TORQUE;VELOCITY;POSITION;DEMO"
        )

    def _ack(self, cid: str, verb: str, detail: str = "OK") -> None:
        self.rx.put(f"ACK,{cid},{verb},{detail}")

    def write(self, text: str) -> None:
        parts = text.strip().split(",")
        if len(parts) < 3:
            return
        cid, verb, args = parts[1], parts[2], parts[3:]
        if verb in {"CHECK_MKS", "INIT_FOC"}:
            self._ack(cid, verb, "NODE_READY" if self.slave_ready else "CALIBRATE_FIRST")
        elif verb == "CALIBRATE_MKS":
            self.calibrated = True
            self.slave_ready = True
            self.rx.put("EVENT,INFO,NODE_CALIBRATION_SAVED,NVS")
            self._ack(cid, verb, "CAL_SAVED_READY_DISABLED")
        elif verb == "ERASE_MKS_CAL":
            self.calibrated = False
            self.slave_ready = False
            self.armed = False
            self.test_running = False
            self._ack(cid, verb, "REBOOT_REQUIRED")
        elif verb == "SAVE_MKS_CONFIG":
            self._ack(cid, verb, "SAVED_TO_NVS")
        elif verb == "ARM":
            if self.calibrated and self.slave_ready and not self.estop:
                self.armed = True
                self._ack(cid, verb, "TARGET_ZERO")
            else:
                self.rx.put(f"NACK,{cid},CALIBRATE_MKS_FIRST")
        elif verb in {"DISARM", "DISABLE"}:
            self.test_running = False
            self.armed = False
            self.iq = 0.0
            self._ack(cid, verb)
        elif verb == "START_TEST":
            if self.armed:
                self.test_running = True
                self.test_start = time.monotonic()
                self._ack(cid, verb, "RUNNING")
            else:
                self.rx.put(f"NACK,{cid},ARM_FIRST")
        elif verb == "STOP_TEST":
            self.test_running = False
            self.iq = 0.0
            self._ack(cid, verb)
        elif verb == "ESTOP":
            self.estop = True
            self.test_running = False
            self.armed = False
            self._ack(cid, verb, "REBOOT_REQUIRED")
        elif verb == "CLEAR_FAULT":
            if self.estop:
                self.rx.put(f"NACK,{cid},ESTOP_REBOOT_REQUIRED")
            else:
                self._ack(cid, verb, "CLEARED")
        elif verb == "SET_MODE" and args:
            self.mode = args[0]
            self._ack(cid, verb, self.mode)
        elif verb == "SET_PROFILE" and len(args) >= 5:
            self.profile = args[0]
            self.p1, self.p2, self.p3, self.duration = map(float, args[1:5])
            self._ack(cid, verb, self.profile)
        elif verb == "SET_LIMITS" and len(args) >= 10:
            self.max_current = float(args[0])
            self.max_velocity = float(args[1])
            self.min_pos = float(args[2])
            self.max_pos = float(args[3])
            self._ack(cid, verb, "UPDATED_RAM")
        elif verb == "SET_HW_ENABLE" and len(args) >= 3:
            self._ack(cid, verb, "SAVED_REBOOT_REQUIRED")
        elif verb == "SET_UART_PINS" and len(args) >= 2:
            self._ack(cid, verb, "SAVED_REBOOT_AND_REWIRE_REQUIRED")
        elif verb == "GET_MKS_CONFIG":
            self.rx.put("CONFIG,MKS,24.0,3.0,1.5,0.5,4.0,12.0,23,5,-1,1,230400")
            self._ack(cid, verb)
        elif verb == "SET_MOTOR" and args:
            self.kt = float(args[0])
            self._ack(cid, verb, "UPDATED_RAM")
        elif verb == "SET_ZERO":
            self.angle = 0.0
            self._ack(cid, verb, "ANGLE_ZEROED")
        elif verb == "STATUS":
            state = self._state()
            slave_state = "ARMED" if self.armed else ("READY_DISABLED" if self.slave_ready else "NEEDS_CAL")
            fault = "ESTOP_LATCHED" if self.estop else "NONE"
            self.rx.put(
                f"STATUS,MASTER,{state},{int(self.armed)},{int(self.test_running)},"
                f"{int(self.slave_ready)},{int(self.calibrated)},{self.mode},{self.profile},"
                f"{fault},{fault},link_ms=5;node_state={slave_state}"
            )
            self._ack(cid, verb)
        else:
            self._ack(cid, verb)

    def _state(self) -> str:
        if self.estop:
            return "ESTOP"
        if not self.calibrated:
            return "NEEDS_CAL"
        if self.test_running:
            return "RUNNING"
        if self.armed:
            return "ARMED"
        return "READY_DISABLED"

    def _profile_target(self, elapsed: float) -> float:
        if self.profile == "RAMP":
            u = min(1.0, elapsed / max(0.01, self.p3))
            return self.p1 + (self.p2 - self.p1) * u
        if self.profile == "SINE":
            return self.p1 + self.p2 * math.sin(2 * math.pi * max(0.01, self.p3) * elapsed)
        return self.p1

    def _run(self) -> None:
        last = time.monotonic()
        while self.running:
            now = time.monotonic()
            dt = max(0.001, now - last)
            last = now
            elapsed = now - self.test_start if self.test_running else 0.0
            target = self._profile_target(elapsed) if self.test_running else 0.0
            if self.test_running and elapsed > self.duration:
                self.test_running = False
                target = 0.0
            if self.mode == "TORQUE":
                self.iq += (target - self.iq) * min(1.0, dt * 8)
                accel = self.iq * 6 - self.velocity * 0.7
            elif self.mode == "VELOCITY":
                self.iq = max(-self.max_current, min(self.max_current, 0.15 * (target - self.velocity)))
                accel = self.iq * 8 - self.velocity * 0.5
            else:
                self.iq = max(-self.max_current, min(self.max_current, 0.45 * (target - self.angle) - 0.03 * self.velocity))
                accel = self.iq * 8 - self.velocity * 0.5
            if not self.armed:
                self.iq = 0.0
                accel = -self.velocity * 1.2
            self.velocity += accel * dt
            self.angle += self.velocity * dt
            self.command_seq += 1
            state = self._state()
            slave_state = "ARMED" if self.armed else ("READY_DISABLED" if self.slave_ready else "NEEDS_CAL")
            fault = "ESTOP_LATCHED" if self.estop else "NONE"
            torque = self.iq * self.kt if self.kt > 0 else float("nan")
            line = (
                f"TEL,CHAIN,{self.sample},{int((now-self.start)*1000)},{state},{slave_state},"
                f"{self.mode},{self.profile},{int(self.armed)},{int(self.test_running)},"
                f"{int(self.slave_ready)},{int(self.calibrated)},{self.angle:.6f},"
                f"{math.degrees(self.angle):.6f},{self.velocity:.6f},{self.p1:.6f},{target:.6f},"
                f"{self.iq:.6f},{self.iq:.6f},0.000000,{self.iq:.6f},{-0.5*self.iq:.6f},"
                f"{-0.5*self.iq:.6f},{torque:.6f},{self.max_current:.6f},{self.max_velocity:.6f},"
                f"{self.min_pos:.6f},{self.max_pos:.6f},ENCODER_OK,{fault},{fault},5,120,{elapsed:.6f},"
                f"{self.command_seq}"
            )
            self.rx.put(line)
            self.sample += 1
            time.sleep(0.02)

    def close(self) -> None:
        self.running = False


class MiniPlot(tk.Canvas):
    def __init__(self, master: tk.Widget, title: str, **kwargs: Any) -> None:
        super().__init__(master, height=180, background="#11161c", highlightthickness=1, **kwargs)
        self.title = title
        self.series: dict[str, deque[float]] = {}

    def append(self, values: dict[str, float]) -> None:
        for name, value in values.items():
            self.series.setdefault(name, deque(maxlen=300)).append(value)

    def clear(self) -> None:
        self.series.clear()
        self.redraw()

    def redraw(self) -> None:
        self.delete("all")
        width = max(20, self.winfo_width())
        height = max(20, self.winfo_height())
        self.create_text(8, 8, text=self.title, anchor="nw", fill="#e5e9f0")
        finite = [v for data in self.series.values() for v in data if math.isfinite(v)]
        if not finite:
            self.create_text(width / 2, height / 2, text="No data", fill="#7f8995")
            return
        lo, hi = min(finite), max(finite)
        if abs(hi - lo) < 1e-9:
            lo -= 1.0
            hi += 1.0
        colors = ["#88c0d0", "#a3be8c", "#ebcb8b", "#bf616a"]
        margin = 24
        for index, (name, data) in enumerate(self.series.items()):
            values = list(data)
            points: list[float] = []
            for i, value in enumerate(values):
                if not math.isfinite(value):
                    continue
                x = margin + (width - 2 * margin) * i / max(1, len(values) - 1)
                y = height - margin - (height - 2 * margin) * (value - lo) / (hi - lo)
                points.extend((x, y))
            if len(points) >= 4:
                self.create_line(*points, fill=colors[index % len(colors)], width=1.5)
            self.create_text(width - 8, 8 + index * 16, text=name, anchor="ne", fill=colors[index % len(colors)])
        self.create_text(6, 25, text=f"{hi:.3g}", anchor="nw", fill="#7f8995")
        self.create_text(6, height - 6, text=f"{lo:.3g}", anchor="sw", fill="#7f8995")


class App:
    def __init__(self, root: tk.Tk, demo: bool = False, view: str = "full") -> None:
        self.root = root
        self.demo = demo
        self.view = view
        self.client: SerialClient | DemoClient | None = None
        self.logger: SessionLogger | None = None
        self.command_id = 1
        self.last_ping = 0.0
        self.last_frame: Telemetry | None = None
        self.hello_received = False

        root.title(f"{BOARD_LABEL} → MKS ESP32FOC V1 — {view.replace('_', ' ').title()}")
        root.geometry("1320x860")
        root.minsize(1120, 740)
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.port_var = tk.StringVar(value="DEMO" if demo else "")
        self.connection_var = tk.StringVar(value="DISCONNECTED")
        self.state_var = tk.StringVar(value="-")
        self.slave_state_var = tk.StringVar(value="-")
        self.mode_status_var = tk.StringVar(value="-")
        self.fault_var = tk.StringVar(value="-")
        self.encoder_var = tk.StringVar(value="-")
        self.calibration_var = tk.StringVar(value="-")
        self.link_var = tk.StringVar(value="-")

        # Basic tests
        self.torque_target_var = tk.DoubleVar(value=0.10)
        self.torque_unit_var = tk.StringVar(value="A")
        self.torque_duration_var = tk.DoubleVar(value=3.0)
        self.position_target_deg_var = tk.DoubleVar(value=15.0)
        self.position_duration_var = tk.DoubleVar(value=5.0)
        self.velocity_target_var = tk.DoubleVar(value=2.0)
        self.velocity_unit_var = tk.StringVar(value="rad/s")
        self.velocity_duration_var = tk.DoubleVar(value=5.0)

        # Motor and safety
        self.supply_var = tk.DoubleVar(value=24.0)
        self.voltage_limit_var = tk.DoubleVar(value=3.0)
        self.align_voltage_var = tk.DoubleVar(value=1.5)
        self.kt_var = tk.DoubleVar(value=0.0)
        self.direction_var = tk.IntVar(value=1)
        self.motor_current_rating_var = tk.DoubleVar(value=4.0)
        self.max_current_var = tk.DoubleVar(value=0.50)
        self.max_velocity_var = tk.DoubleVar(value=12.0)
        self.min_angle_deg_var = tk.DoubleVar(value=-180.0)
        self.max_angle_deg_var = tk.DoubleVar(value=180.0)
        self.max_duration_var = tk.DoubleVar(value=10.0)
        self.stall_current_var = tk.DoubleVar(value=0.25)
        self.stall_velocity_var = tk.DoubleVar(value=0.08)
        self.stall_time_var = tk.DoubleVar(value=0.60)
        self.current_slew_var = tk.DoubleVar(value=2.0)
        self.mks_uart_rx_var = tk.IntVar(value=23)
        self.mks_uart_tx_var = tk.IntVar(value=5)
        self.master_hw_enable_pin_var = tk.IntVar(value=-1)
        self.mks_hw_enable_pin_var = tk.IntVar(value=-1)
        self.hw_enable_active_var = tk.IntVar(value=1)

        # PID
        self.current_p_var = tk.DoubleVar(value=2.0)
        self.current_i_var = tk.DoubleVar(value=200.0)
        self.pos_pid_vars = [tk.DoubleVar(value=v) for v in (0.45, 0.0, 0.025, 0.0, 0.020, 0.010)]
        self.vel_pid_vars = [tk.DoubleVar(value=v) for v in (0.12, 0.02, 0.0, 2.0, 0.020, 0.020)]

        # Advanced profile
        self.profile_mode_var = tk.StringVar(value="TORQUE")
        self.profile_kind_var = tk.StringVar(value="RAMP")
        self.profile_p1_var = tk.DoubleVar(value=0.0)
        self.profile_p2_var = tk.DoubleVar(value=0.15)
        self.profile_p3_var = tk.DoubleVar(value=2.0)
        self.profile_duration_var = tk.DoubleVar(value=5.0)
        self.profile_help_var = tk.StringVar(value="RAMP: p1=start, p2=end, p3=ramp time [s]")

        self.value_vars = {name: tk.StringVar(value="-") for name in (
            "angle", "velocity", "target", "iq_cmd", "iq", "id", "torque", "elapsed", "loop", "link", "rows"
        )}

        self._build_ui()
        self.refresh_ports()
        root.after(50, self.poll)
        root.after(250, self.redraw_plots)
        if demo:
            self.connect()

    def _build_ui(self) -> None:
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")
        ttk.Label(top, text="Port").pack(side="left")
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=18, state="readonly")
        self.port_combo.pack(side="left", padx=5)
        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left")
        self.connect_button = ttk.Button(top, text="Connect", command=self.toggle_connection)
        self.connect_button.pack(side="left", padx=5)
        ttk.Label(top, textvariable=self.connection_var).pack(side="left", padx=12)
        ttk.Button(top, text="Open logs", command=self.open_logs).pack(side="right")
        ttk.Button(top, text="Open manual", command=self.open_manual).pack(side="right", padx=5)

        warning = tk.Label(
            self.root,
            text="BENCH ONLY — secure the motor, keep a physical power cut reachable, never wear the mechanism during these tests.",
            bg="#5a1f1f", fg="white", padx=8, pady=6,
        )
        warning.pack(fill="x", padx=8)

        sequence = ttk.Frame(self.root, padding=(8, 6))
        sequence.pack(fill="x")
        ttk.Button(sequence, text="1  Apply settings", command=self.apply_all_settings).pack(side="left", padx=3)
        ttk.Button(sequence, text="2  Check MKS", command=self.check_mks).pack(side="left", padx=3)
        ttk.Button(sequence, text="3  ARM (zero effort)", command=self.arm).pack(side="left", padx=3)
        ttk.Button(sequence, text="STOP TEST", command=lambda: self.send("STOP_TEST")).pack(side="left", padx=12)
        ttk.Button(sequence, text="DISARM", command=lambda: self.send("DISARM")).pack(side="left", padx=3)
        ttk.Button(sequence, text="Zero angle", command=lambda: self.send("SET_ZERO")).pack(side="left", padx=12)
        ttk.Button(sequence, text="Clear fault", command=lambda: self.send("CLEAR_FAULT")).pack(side="left", padx=3)
        tk.Button(sequence, text="EMERGENCY STOP", command=self.estop, bg="#b00020", fg="white", padx=18).pack(side="right")

        body = ttk.Panedwindow(self.root, orient="horizontal")
        body.pack(fill="both", expand=True, padx=8, pady=6)
        left = ttk.Frame(body, padding=4)
        right = ttk.Frame(body, padding=4)
        body.add(left, weight=2)
        body.add(right, weight=3)

        status = ttk.LabelFrame(left, text="Device status", padding=7)
        status.pack(fill="x")
        for row, (label, var) in enumerate((
            (f"{BOARD_LABEL} state", self.state_var), ("MKS state", self.slave_state_var),
            ("Mode", self.mode_status_var), ("Calibration", self.calibration_var),
            ("Link", self.link_var), ("Fault", self.fault_var),
            ("Encoder link", self.encoder_var),
        )):
            ttk.Label(status, text=label).grid(row=row, column=0, sticky="w")
            ttk.Label(status, textvariable=var).grid(row=row, column=1, sticky="w", padx=8)

        self.tabs = ttk.Notebook(left)
        self.tabs.pack(fill="both", expand=True, pady=6)
        self._build_quick_tab()
        self._build_safety_tab()
        self._build_pid_tab()
        self._build_profile_tab()
        self._apply_view()

        values = ttk.LabelFrame(right, text="Live measurements", padding=7)
        values.pack(fill="x")
        items = (
            ("Angle [deg]", "angle"), ("Speed [rad/s]", "velocity"),
            ("Profile target", "target"), ("Iq command [A]", "iq_cmd"),
            ("Iq measured [A]", "iq"), ("Id [A]", "id"),
            ("Est. torque [Nm]", "torque"), ("Test time [s]", "elapsed"),
            ("MKS FOC loop [us]", "loop"), (f"{BOARD_LABEL}↔MKS link [ms]", "link"),
            ("Logged rows", "rows"),
        )
        for index, (label, key) in enumerate(items):
            row, col = divmod(index, 6)
            cell = ttk.Frame(values, padding=4)
            cell.grid(row=row, column=col, sticky="nsew")
            ttk.Label(cell, text=label).pack()
            ttk.Label(cell, textvariable=self.value_vars[key], font=("TkDefaultFont", 11, "bold")).pack()
        for col in range(6):
            values.columnconfigure(col, weight=1)

        self.motion_plot = MiniPlot(right, "Motion: angle and speed")
        self.motion_plot.pack(fill="both", expand=True, pady=(6, 3))
        self.effort_plot = MiniPlot(right, "Effort: target, Iq command, Iq measured")
        self.effort_plot.pack(fill="both", expand=True, pady=3)

        events = ttk.LabelFrame(right, text="Events and command replies", padding=4)
        events.pack(fill="both", expand=True, pady=(3, 0))
        self.event_text = tk.Text(events, height=8, wrap="none", state="disabled")
        self.event_text.pack(fill="both", expand=True)

    def _apply_view(self) -> None:
        wanted = {
            "commissioning": {"Safety & motor"},
            "tests": {"Quick tests"},
            "pid": {"PID tuning"},
            "profiles": {"Advanced profiles"},
            "full": {"Quick tests", "Safety & motor", "PID tuning", "Advanced profiles"},
        }.get(self.view, {"Quick tests", "Safety & motor", "PID tuning", "Advanced profiles"})
        for tab_id in list(self.tabs.tabs()):
            if self.tabs.tab(tab_id, "text") not in wanted:
                self.tabs.hide(tab_id)

    def _build_quick_tab(self) -> None:
        tab = ttk.Frame(self.tabs, padding=8)
        self.tabs.add(tab, text="Quick tests")

        torque = ttk.LabelFrame(tab, text="Torque test", padding=7)
        torque.pack(fill="x", pady=4)
        ttk.Label(torque, text="Desired effort").grid(row=0, column=0, sticky="w")
        ttk.Entry(torque, textvariable=self.torque_target_var, width=10).grid(row=0, column=1, padx=5)
        ttk.Combobox(torque, textvariable=self.torque_unit_var, values=("A", "Nm"), width=6, state="readonly").grid(row=0, column=2)
        ttk.Label(torque, text="Duration [s]").grid(row=1, column=0, sticky="w")
        ttk.Entry(torque, textvariable=self.torque_duration_var, width=10).grid(row=1, column=1, padx=5)
        ttk.Button(torque, text="Start torque test", command=self.start_torque_test).grid(row=0, column=3, rowspan=2, padx=8, sticky="nsew")
        ttk.Label(torque, text="Nm is an estimate and needs a valid torque constant in Safety & motor.", wraplength=380).grid(row=2, column=0, columnspan=4, sticky="w")

        position = ttk.LabelFrame(tab, text="Position test", padding=7)
        position.pack(fill="x", pady=4)
        ttk.Label(position, text="Target angle [deg]").grid(row=0, column=0, sticky="w")
        ttk.Entry(position, textvariable=self.position_target_deg_var, width=10).grid(row=0, column=1, padx=5)
        ttk.Label(position, text="Duration [s]").grid(row=1, column=0, sticky="w")
        ttk.Entry(position, textvariable=self.position_duration_var, width=10).grid(row=1, column=1, padx=5)
        ttk.Button(position, text="Start position test", command=self.start_position_test).grid(row=0, column=3, rowspan=2, padx=8, sticky="nsew")

        velocity = ttk.LabelFrame(tab, text="Velocity test", padding=7)
        velocity.pack(fill="x", pady=4)
        ttk.Label(velocity, text="Target speed [rad/s]").grid(row=0, column=0, sticky="w")
        ttk.Entry(velocity, textvariable=self.velocity_target_var, width=10).grid(row=0, column=1, padx=5)
        ttk.Combobox(velocity, textvariable=self.velocity_unit_var, values=("rad/s", "rpm"), width=7, state="readonly").grid(row=0, column=2)
        ttk.Label(velocity, text="Duration [s]").grid(row=1, column=0, sticky="w")
        ttk.Entry(velocity, textvariable=self.velocity_duration_var, width=10).grid(row=1, column=1, padx=5)
        ttk.Button(velocity, text="Start velocity test", command=self.start_velocity_test).grid(row=0, column=3, rowspan=2, padx=8, sticky="nsew")

        ttk.Label(tab, text="Normal order after first calibration: Apply settings → Check MKS → ARM → start one test.", font=("TkDefaultFont", 10, "bold")).pack(anchor="w", pady=10)

    def _field_grid(self, parent: ttk.Frame, fields: list[tuple[str, tk.Variable]], columns: int = 2) -> None:
        for index, (label, variable) in enumerate(fields):
            row = index // columns
            col = (index % columns) * 2
            ttk.Label(parent, text=label).grid(row=row, column=col, sticky="w", padx=4, pady=3)
            ttk.Entry(parent, textvariable=variable, width=10).grid(row=row, column=col + 1, padx=4, pady=3)

    def _build_safety_tab(self) -> None:
        tab = ttk.Frame(self.tabs, padding=8)
        self.tabs.add(tab, text="Safety & motor")

        commissioning = ttk.LabelFrame(tab, text="MKS commissioning and persistent settings", padding=7)
        commissioning.pack(fill="x", pady=4)
        ttk.Button(commissioning, text="Check MKS (no movement)", command=self.check_mks).grid(row=0, column=0, padx=3, pady=3, sticky="ew")
        ttk.Button(commissioning, text="Calibrate MKS once", command=self.calibrate_mks).grid(row=0, column=1, padx=3, pady=3, sticky="ew")
        ttk.Button(commissioning, text="Save validated MKS settings", command=self.save_mks_config).grid(row=1, column=0, padx=3, pady=3, sticky="ew")
        ttk.Button(commissioning, text="Erase calibration (advanced)", command=self.erase_mks_calibration).grid(row=1, column=1, padx=3, pady=3, sticky="ew")
        commissioning.columnconfigure(0, weight=1)
        commissioning.columnconfigure(1, weight=1)
        ttk.Label(commissioning, text="Calibration moves the unloaded motor briefly and is normally required only once.", wraplength=410).grid(row=2, column=0, columnspan=2, sticky="w", pady=(4, 0))

        power = ttk.LabelFrame(tab, text="Power and motor", padding=7)
        power.pack(fill="x", pady=4)
        self._field_grid(power, [
            ("Supply [V] (12-24)", self.supply_var), ("Driver voltage limit [V]", self.voltage_limit_var),
            ("Alignment voltage [V]", self.align_voltage_var), ("Torque constant Kt [Nm/A]", self.kt_var),
        ])
        ttk.Label(power, text="Positive direction").grid(row=2, column=0, sticky="w", padx=4)
        ttk.Combobox(power, textvariable=self.direction_var, values=(1, -1), width=8, state="readonly").grid(row=2, column=1, padx=4)

        uart = ttk.LabelFrame(tab, text="UART wiring", padding=7)
        uart.pack(fill="x", pady=4)
        self._field_grid(uart, [("MKS RX GPIO", self.mks_uart_rx_var), ("MKS TX GPIO", self.mks_uart_tx_var)])
        ttk.Label(uart, text=f"{BOARD_LABEL} hardware UART is fixed: D0=RX, D1=TX. Only the MKS-side pins are remappable.", wraplength=410).grid(row=1, column=0, columnspan=4, sticky="w", padx=4, pady=3)
        ttk.Button(uart, text="Save MKS UART pins (reboot + rewire)", command=self.apply_uart_pins).grid(row=2, column=0, columnspan=4, sticky="ew", pady=5)

        hw = ttk.LabelFrame(tab, text="Optional physical hardware-enable wire", padding=7)
        hw.pack(fill="x", pady=4)
        self._field_grid(hw, [(f"{BOARD_LABEL} output pin (-1=off)", self.master_hw_enable_pin_var), ("MKS input GPIO (-1=off)", self.mks_hw_enable_pin_var), ("Active level (1/0)", self.hw_enable_active_var)])
        ttk.Button(hw, text="Apply hardware-enable configuration", command=self.apply_hardware_enable).grid(row=2, column=0, columnspan=4, sticky="ew", pady=5)
        ttk.Label(hw, text="Leave -1/-1 until you confirm a physically accessible free MKS GPIO. UART watchdog safety remains active.", wraplength=410).grid(row=3, column=0, columnspan=4, sticky="w", padx=4, pady=3)

        limits = ttk.LabelFrame(tab, text="Automatic safety limits", padding=7)
        limits.pack(fill="x", pady=4)
        self._field_grid(limits, [
            ("Motor current rating [A]", self.motor_current_rating_var), ("Max effort/current [A]", self.max_current_var),
            ("Max speed [rad/s]", self.max_velocity_var),
            ("Min angle [deg]", self.min_angle_deg_var), ("Max angle [deg]", self.max_angle_deg_var),
            ("Max test time [s]", self.max_duration_var), ("Stall current [A]", self.stall_current_var),
            ("Stall speed [rad/s]", self.stall_velocity_var), ("Stall time [s]", self.stall_time_var),
            ("Current slew [A/s]", self.current_slew_var),
        ])
        ttk.Button(tab, text="Apply motor and safety settings", command=self.apply_motor_safety).pack(fill="x", pady=8)
        ttk.Label(tab, text="Power/current-loop settings are sent through the Arduino master to MKS. Save them only after safe bench validation. All tests stop automatically at a limit.", wraplength=420).pack(anchor="w")

    def _pid_box(self, parent: ttk.Frame, title: str, variables: list[tk.DoubleVar], mode: str) -> None:
        box = ttk.LabelFrame(parent, text=title, padding=7)
        box.pack(fill="x", pady=4)
        labels = ("Kp", "Ki", "Kd", "Integral limit", "D filter [s]", "Deadband")
        self._field_grid(box, list(zip(labels, variables)))
        ttk.Button(box, text=f"Apply {title}", command=lambda: self.apply_outer_pid(mode, variables)).grid(row=4, column=0, columnspan=4, sticky="ew", pady=5)

    def _build_pid_tab(self) -> None:
        tab = ttk.Frame(self.tabs, padding=8)
        self.tabs.add(tab, text="PID tuning")
        current = ttk.LabelFrame(tab, text="Inner current-loop PI", padding=7)
        current.pack(fill="x", pady=4)
        self._field_grid(current, [("P", self.current_p_var), ("I", self.current_i_var)])
        ttk.Button(current, text="Apply current PI", command=self.apply_current_pi).grid(row=1, column=0, columnspan=4, sticky="ew", pady=5)
        self._pid_box(tab, "Position PID", self.pos_pid_vars, "POSITION")
        self._pid_box(tab, "Velocity PID", self.vel_pid_vars, "VELOCITY")
        ttk.Label(tab, text="Change PID only while the test is stopped. Start with small values.", wraplength=420).pack(anchor="w", pady=4)

    def _build_profile_tab(self) -> None:
        tab = ttk.Frame(self.tabs, padding=8)
        self.tabs.add(tab, text="Advanced profiles")
        config = ttk.LabelFrame(tab, text="Profile", padding=7)
        config.pack(fill="x", pady=4)
        ttk.Label(config, text="Mode").grid(row=0, column=0, sticky="w")
        ttk.Combobox(config, textvariable=self.profile_mode_var, values=("TORQUE", "VELOCITY", "POSITION"), width=12, state="readonly").grid(row=0, column=1, padx=4)
        ttk.Label(config, text="Shape").grid(row=0, column=2, sticky="w")
        shape = ttk.Combobox(config, textvariable=self.profile_kind_var, values=("HOLD", "RAMP", "SINE"), width=10, state="readonly")
        shape.grid(row=0, column=3, padx=4)
        shape.bind("<<ComboboxSelected>>", lambda _event: self.update_profile_help())
        self._field_grid(config, [
            ("p1", self.profile_p1_var), ("p2", self.profile_p2_var),
            ("p3", self.profile_p3_var), ("Duration [s]", self.profile_duration_var),
        ])
        ttk.Label(config, textvariable=self.profile_help_var, wraplength=410).grid(row=3, column=0, columnspan=4, sticky="w", pady=5)
        ttk.Button(tab, text="Start advanced profile", command=self.start_advanced_profile).pack(fill="x", pady=8)
        ttk.Label(tab, text="POSITION profile values p1/p2 are entered in degrees. Other modes use A or rad/s.", wraplength=420).pack(anchor="w")

    def refresh_ports(self) -> None:
        if self.demo:
            ports = ["DEMO"]
        elif list_ports is None:
            ports = []
        else:
            ports = [item.device for item in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def toggle_connection(self) -> None:
        if self.client is None:
            self.connect()
        else:
            self.disconnect()

    def connect(self) -> None:
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("No port", "Select the Arduino master USB COM port first.")
            return
        try:
            self.client = DemoClient() if self.demo or port == "DEMO" else SerialClient(port)
            self.logger = SessionLogger(LOGS_DIR, port, self.demo or port == "DEMO")
        except Exception as exc:
            messagebox.showerror("Connection failed", str(exc))
            self.client = None
            return
        self.connection_var.set(f"CONNECTED: {port}")
        self.connect_button.config(text="Disconnect")
        self.hello_received = False
        self.root.after(150, lambda: self.send("HELLO"))
        self.root.after(250, lambda: self.send("START_TELEM"))
        self.root.after(350, lambda: self.send("STATUS"))
        self.root.after(450, lambda: self.send("GET_MKS_CONFIG"))

    def disconnect(self) -> None:
        if self.client is not None:
            try:
                self.send("STOP_TEST")
                self.send("DISARM")
            except Exception:
                pass
            self.client.close()
        self.client = None
        if self.logger is not None:
            self.logger.close()
        self.logger = None
        self.connection_var.set("DISCONNECTED")
        self.connect_button.config(text="Connect")

    def send(self, verb: str, *args: object) -> None:
        if self.client is None:
            messagebox.showwarning("Not connected", "Connect to the Arduino master first.")
            return
        text = format_command(self.command_id, verb, *args)
        self.command_id += 1
        self.client.write(text)
        if self.logger is not None:
            self.logger.raw("TX", text)

    def safe_float(self, variable: tk.Variable, name: str) -> float:
        try:
            value = float(variable.get())
        except (TypeError, ValueError) as exc:
            raise ValueError(f"Invalid value: {name}") from exc
        if not math.isfinite(value):
            raise ValueError(f"Invalid value: {name}")
        return value

    def apply_motor_safety(self) -> None:
        try:
            supply = self.safe_float(self.supply_var, "supply")
            vlimit = self.safe_float(self.voltage_limit_var, "voltage limit")
            align = self.safe_float(self.align_voltage_var, "alignment voltage")
            kt = self.safe_float(self.kt_var, "torque constant")
            motor_imax = self.safe_float(self.motor_current_rating_var, "motor current rating")
            imax = self.safe_float(self.max_current_var, "max current")
            vmax = self.safe_float(self.max_velocity_var, "max speed")
            amin = math.radians(self.safe_float(self.min_angle_deg_var, "min angle"))
            amax = math.radians(self.safe_float(self.max_angle_deg_var, "max angle"))
            duration = self.safe_float(self.max_duration_var, "max duration")
            stall_i = self.safe_float(self.stall_current_var, "stall current")
            stall_v = self.safe_float(self.stall_velocity_var, "stall speed")
            stall_t = self.safe_float(self.stall_time_var, "stall time")
            current_slew = self.safe_float(self.current_slew_var, "current slew")
        except ValueError as exc:
            messagebox.showerror("Invalid settings", str(exc))
            return
        if not 12.0 <= supply <= 24.0:
            messagebox.showerror("Invalid supply", "MKS ESP32 FOC V1 supply must be between 12 V and 24 V.")
            return
        if not 0.05 <= motor_imax <= 6.0:
            messagebox.showerror("Invalid motor current rating", "Use 0.05-6.0 A. 6 A is an absolute board ceiling, not a continuous recommendation.")
            return
        if imax > motor_imax or imax > 6.0:
            messagebox.showerror("Invalid current limit", "Max effort must not exceed the motor rating or the 6 A board ceiling.")
            return
        if vlimit > supply or align > vlimit:
            messagebox.showerror("Invalid voltage settings", "Driver limit must be <= supply and alignment voltage must be <= driver limit.")
            return
        if amin >= amax:
            messagebox.showerror("Invalid angle range", "Min angle must be smaller than max angle.")
            return
        self.send("SET_POWER", supply, vlimit, align)
        self.send("SET_LIMITS", imax, vmax, amin, amax, duration, stall_i, stall_v, stall_t, current_slew, motor_imax)
        self.send("SET_MOTOR", kt, int(self.direction_var.get()))
        if self.logger is not None:
            self.logger.set_metadata(supply_V=supply, voltage_limit_V=vlimit, alignment_voltage_V=align,
                                     torque_constant_Nm_A=kt, motor_current_rating_A=motor_imax, max_current_A=imax, max_speed_rad_s=vmax,
                                     min_angle_deg=math.degrees(amin), max_angle_deg=math.degrees(amax))

    def apply_uart_pins(self) -> None:
        try:
            rx_pin = int(self.mks_uart_rx_var.get())
            tx_pin = int(self.mks_uart_tx_var.get())
        except (TypeError, ValueError):
            messagebox.showerror("Invalid UART pins", "Enter integer GPIO numbers.")
            return
        if rx_pin == tx_pin:
            messagebox.showerror("Invalid UART pins", "RX and TX must be different.")
            return
        if not messagebox.askokcancel(
            "Change MKS UART pins",
            f"Save MKS RX=GPIO{rx_pin}, TX=GPIO{tx_pin}?\n\nThe MKS must then be rebooted and the wires moved. {BOARD_LABEL} remains D0=RX, D1=TX.",
        ):
            return
        self.send("SET_UART_PINS", rx_pin, tx_pin)

    def apply_hardware_enable(self) -> None:
        try:
            master_pin = int(self.master_hw_enable_pin_var.get())
            node_pin = int(self.mks_hw_enable_pin_var.get())
            active_level = 1 if int(self.hw_enable_active_var.get()) else 0
        except (TypeError, ValueError):
            messagebox.showerror("Invalid hardware-enable settings", "Use integer pin numbers and active level 0 or 1.")
            return
        if (master_pin < 0) != (node_pin < 0):
            messagebox.showerror("Invalid hardware-enable settings", "Use -1 on both sides to disable, or provide both pins.")
            return
        if master_pin in (0, 1):
            messagebox.showerror("Pin conflict", "D0 and D1 are reserved for UART.")
            return
        self.send("SET_HW_ENABLE", master_pin, node_pin, active_level)

    def apply_current_pi(self) -> None:
        try:
            self.send("SET_CURRENT_PI", self.safe_float(self.current_p_var, "current P"), self.safe_float(self.current_i_var, "current I"))
        except ValueError as exc:
            messagebox.showerror("Invalid PI", str(exc))

    def apply_outer_pid(self, mode: str, variables: list[tk.DoubleVar]) -> None:
        try:
            values = [self.safe_float(var, f"{mode} PID") for var in variables]
        except ValueError as exc:
            messagebox.showerror("Invalid PID", str(exc))
            return
        self.send("SET_OUTER_PID", mode, *values)

    def apply_all_settings(self) -> None:
        self.apply_motor_safety()
        self.apply_current_pi()
        self.apply_outer_pid("POSITION", self.pos_pid_vars)
        self.apply_outer_pid("VELOCITY", self.vel_pid_vars)

    def check_mks(self) -> None:
        """Ask UNO R4 to report the MKS node state without moving the motor."""
        self.send("CHECK_MKS")
        self.root.after(120, lambda: self.send("STATUS"))

    def calibrate_mks(self) -> None:
        message = (
            "This is the one-time MKS calibration. The motor will move briefly.\n\n"
            "Use it only with the motor secured, unloaded and the physical power cut reachable.\n"
            "Run it again only after changing motor phases, encoder mounting, AS5600 direction or current-sense wiring."
        )
        if not messagebox.askokcancel("One-time MKS calibration", message):
            return
        self.apply_all_settings()
        self.root.after(300, lambda: self.send("CALIBRATE_MKS"))

    def save_mks_config(self) -> None:
        if not messagebox.askokcancel(
            "Save MKS settings",
            "Save the current validated MKS low-level settings to ESP32 flash? The motor must be stopped and disarmed.",
        ):
            return
        self.apply_motor_safety()
        self.apply_current_pi()
        self.root.after(200, lambda: self.send("SAVE_MKS_CONFIG"))

    def erase_mks_calibration(self) -> None:
        if not messagebox.askyesno(
            "Erase MKS calibration",
            "Erase the stored calibration? The MKS cannot arm again until it is recalibrated and rebooted.",
        ):
            return
        self.send("ERASE_MKS_CAL")

    def arm(self) -> None:
        if not messagebox.askokcancel("Arm motor", "Arm the motor at zero effort? Keep the power cut reachable."):
            return
        self.send("ARM")

    def estop(self) -> None:
        self.send("ESTOP")

    def _start_hold(self, mode: str, target: float, duration: float) -> None:
        self.send("SET_MODE", mode)
        self.send("SET_PROFILE", "HOLD", target, 0.0, 0.0, duration)
        self.root.after(80, lambda: self.send("START_TEST"))

    def start_torque_test(self) -> None:
        try:
            target = self.safe_float(self.torque_target_var, "torque target")
            duration = self.safe_float(self.torque_duration_var, "duration")
            if self.torque_unit_var.get() == "Nm":
                kt = self.safe_float(self.kt_var, "torque constant")
                if kt <= 0:
                    raise ValueError("Enter a valid torque constant Kt before using Nm.")
                target /= kt
        except ValueError as exc:
            messagebox.showerror("Cannot start", str(exc))
            return
        self._start_hold("TORQUE", target, duration)

    def start_position_test(self) -> None:
        try:
            target = math.radians(self.safe_float(self.position_target_deg_var, "target angle"))
            duration = self.safe_float(self.position_duration_var, "duration")
        except ValueError as exc:
            messagebox.showerror("Cannot start", str(exc))
            return
        self._start_hold("POSITION", target, duration)

    def start_velocity_test(self) -> None:
        try:
            target = self.safe_float(self.velocity_target_var, "target speed")
            if self.velocity_unit_var.get() == "rpm":
                target = target * 2.0 * math.pi / 60.0
            duration = self.safe_float(self.velocity_duration_var, "duration")
        except ValueError as exc:
            messagebox.showerror("Cannot start", str(exc))
            return
        self._start_hold("VELOCITY", target, duration)

    def update_profile_help(self) -> None:
        kind = self.profile_kind_var.get()
        text = {
            "HOLD": "HOLD: p1=constant target. p2 and p3 are ignored.",
            "RAMP": "RAMP: p1=start, p2=end, p3=ramp time [s].",
            "SINE": "SINE: p1=offset, p2=amplitude, p3=frequency [Hz].",
        }.get(kind, "")
        self.profile_help_var.set(text)

    def start_advanced_profile(self) -> None:
        try:
            p1 = self.safe_float(self.profile_p1_var, "p1")
            p2 = self.safe_float(self.profile_p2_var, "p2")
            p3 = self.safe_float(self.profile_p3_var, "p3")
            duration = self.safe_float(self.profile_duration_var, "duration")
        except ValueError as exc:
            messagebox.showerror("Cannot start", str(exc))
            return
        mode = self.profile_mode_var.get()
        if mode == "POSITION":
            p1, p2 = math.radians(p1), math.radians(p2)
        self.send("SET_MODE", mode)
        self.send("SET_PROFILE", self.profile_kind_var.get(), p1, p2, p3, duration)
        self.root.after(80, lambda: self.send("START_TEST"))

    def poll(self) -> None:
        if self.client is not None:
            for _ in range(250):
                try:
                    line = self.client.rx.get_nowait()
                except queue.Empty:
                    break
                if self.logger is not None:
                    self.logger.raw("RX", line)
                self.handle_line(line)
            now = time.monotonic()
            if now - self.last_ping >= 0.25:
                self.last_ping = now
                self.send("PING")
        self.root.after(50, self.poll)

    def handle_line(self, line: str) -> None:
        if line.startswith("LOCAL_ERROR"):
            self.append_event(line)
            return
        try:
            kind, payload = parse_line(line)
        except Exception as exc:
            self.append_event(f"PARSE ERROR: {exc}")
            return
        if kind == "TEL":
            frame: Telemetry = payload
            self.last_frame = frame
            if self.logger is not None:
                self.logger.telemetry(frame)
            self.update_frame(frame)
        elif kind == "HELLO":
            self.hello_received = True
            self.append_event(payload["raw"])
            if self.logger is not None:
                self.logger.set_metadata(firmware_version=payload["version"], capabilities=payload["capabilities"])
        elif kind == "STATUS":
            self.append_event(payload["raw"])
        elif kind == "CONFIG":
            self._apply_received_config(payload)
            self.append_event("CONFIG: " + ",".join(payload))
        elif kind in {"ACK", "NACK", "EVENT", "RAW"}:
            text = line if kind == "RAW" else f"{kind}: {','.join(payload)}"
            if kind != "ACK" or (len(payload) > 1 and payload[1] != "PING"):
                self.append_event(text)
            if self.logger is not None and kind in {"NACK", "EVENT"}:
                self.logger.event(text)

    def _apply_received_config(self, payload: list[str]) -> None:
        # CONFIG,MKS,supply,vlimit,valign,imax,motor_imax,vmax,rx,tx,hw_pin,hw_active,baud
        if len(payload) < 12 or payload[0] != "MKS":
            return
        try:
            self.supply_var.set(float(payload[1]))
            self.voltage_limit_var.set(float(payload[2]))
            self.align_voltage_var.set(float(payload[3]))
            self.max_current_var.set(float(payload[4]))
            self.motor_current_rating_var.set(float(payload[5]))
            self.max_velocity_var.set(float(payload[6]))
            self.mks_uart_rx_var.set(int(payload[7]))
            self.mks_uart_tx_var.set(int(payload[8]))
            self.mks_hw_enable_pin_var.set(int(payload[9]))
            self.hw_enable_active_var.set(int(payload[10]))
        except (TypeError, ValueError):
            self.append_event("CONFIG parse warning")

    def update_frame(self, frame: Telemetry) -> None:
        self.state_var.set(frame.master_state)
        self.slave_state_var.set(frame.slave_state)
        self.mode_status_var.set(f"{frame.mode} / {frame.profile}")
        self.calibration_var.set("CALIBRATED" if frame.calibrated else "NEEDS CALIBRATION")
        self.link_var.set(f"{frame.node_link_age_ms} ms")
        self.fault_var.set(frame.fault)
        self.encoder_var.set(frame.encoder_health)
        values = {
            "angle": frame.angle_deg, "velocity": frame.velocity_rad_s,
            "target": frame.generated_target, "iq_cmd": frame.iq_command_A,
            "iq": frame.iq_measured_A, "id": frame.id_A,
            "torque": frame.estimated_torque_Nm, "elapsed": frame.test_elapsed_s,
            "loop": float(frame.loop_us), "link": float(frame.node_link_age_ms),
            "rows": float(self.logger.rows if self.logger else 0),
        }
        for key, value in values.items():
            self.value_vars[key].set("-" if not math.isfinite(value) else f"{value:.4f}")
        self.motion_plot.append({"angle_deg": frame.angle_deg, "speed": frame.velocity_rad_s})
        self.effort_plot.append({"target": frame.generated_target, "Iq_cmd": frame.iq_command_A, "Iq": frame.iq_measured_A})

    def redraw_plots(self) -> None:
        self.motion_plot.redraw()
        self.effort_plot.redraw()
        self.root.after(250, self.redraw_plots)

    def append_event(self, text: str) -> None:
        self.event_text.config(state="normal")
        self.event_text.insert("end", f"{time.strftime('%H:%M:%S')}  {text}\n")
        self.event_text.see("end")
        self.event_text.config(state="disabled")

    def open_logs(self) -> None:
        LOGS_DIR.mkdir(parents=True, exist_ok=True)
        self._open_path(LOGS_DIR)

    def open_manual(self) -> None:
        self._open_path(ROOT / "manual.txt")

    @staticmethod
    def _open_path(path: Path) -> None:
        try:
            if os.name == "nt":
                os.startfile(path)  # type: ignore[attr-defined]
            elif sys.platform == "darwin":
                subprocess.Popen(["open", str(path)])
            else:
                subprocess.Popen(["xdg-open", str(path)])
        except Exception as exc:
            messagebox.showerror("Cannot open", str(exc))

    def on_close(self) -> None:
        self.disconnect()
        self.root.destroy()


def main() -> None:
    demo = "--demo" in sys.argv
    view = "full"
    if "--view" in sys.argv:
        try:
            view = sys.argv[sys.argv.index("--view") + 1].strip().lower()
        except (IndexError, ValueError):
            view = "full"
    LOGS_DIR.mkdir(parents=True, exist_ok=True)
    root = tk.Tk()
    App(root, demo=demo, view=view)
    root.mainloop()


if __name__ == "__main__":
    main()
