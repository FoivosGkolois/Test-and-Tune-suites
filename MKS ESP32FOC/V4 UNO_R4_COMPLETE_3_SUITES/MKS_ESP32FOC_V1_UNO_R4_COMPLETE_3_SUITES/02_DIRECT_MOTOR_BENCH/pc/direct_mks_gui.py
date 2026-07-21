from __future__ import annotations

import argparse
import csv
import math
import queue
import statistics
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "logs"
BAUD = 115200
VIEWS = {"encoder", "current_zero", "voltage_foc", "current_foc", "basic", "pid", "profiles", "full"}


class SerialClient:
    def __init__(self, port: str) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed")
        self.ser = serial.Serial(port, BAUD, timeout=0.03, write_timeout=0.2)
        self.rx: queue.Queue[str] = queue.Queue()
        self.running = True
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self) -> None:
        while self.running:
            try:
                raw = self.ser.readline()
                if raw:
                    self.rx.put(raw.decode("utf-8", errors="replace").strip())
            except Exception as exc:
                self.rx.put(f"LOCAL_ERROR,{exc}")
                self.running = False

    def write(self, text: str) -> None:
        self.ser.write(text.encode("utf-8"))

    def close(self) -> None:
        self.running = False
        try:
            self.ser.close()
        except Exception:
            pass


class SessionLogger:
    FIELDS = [
        "pc_time", "sample", "node_ms", "state", "foc_ready", "calibrated", "armed",
        "angle_rad", "velocity_rad_s", "command", "iq_A", "id_A", "ia_A", "ib_A", "ic_A",
        "encoder_health", "fault", "loop_us", "command_seq", "raw_angle", "adc_a", "adc_b",
        "runtime_mode", "owner", "supply_V", "voltage_target_V", "current_sense_ready",
    ]

    def __init__(self, port: str, view: str) -> None:
        LOGS.mkdir(exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.dir = LOGS / f"direct_mks_{view}_{port}_{stamp}"
        self.dir.mkdir()
        self.raw = (self.dir / "raw_serial.log").open("w", encoding="utf-8", buffering=1)
        self.csvf = (self.dir / "telemetry.csv").open("w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.csvf, fieldnames=self.FIELDS)
        self.writer.writeheader()
        self.rows = 0

    def write_raw(self, direction: str, line: str) -> None:
        self.raw.write(f"{datetime.now().isoformat(timespec='milliseconds')} {direction} {line}\n")

    def write_tel(self, frame: dict[str, object]) -> None:
        row = {name: frame.get(name, "") for name in self.FIELDS}
        row["pc_time"] = datetime.now().isoformat(timespec="milliseconds")
        self.writer.writerow(row)
        self.rows += 1
        if self.rows % 25 == 0:
            self.csvf.flush()

    def close(self) -> None:
        self.raw.close()
        self.csvf.close()


def fnum(text: str) -> float:
    try:
        return float(text)
    except Exception:
        return math.nan


def parse_tel(line: str) -> dict[str, object] | None:
    p = line.split(",")
    if len(p) < 27 or p[0] != "MKS_TEL":
        return None
    return {
        "sample": int(p[1]), "node_ms": int(p[2]), "state": p[3], "foc_ready": p[4] == "1",
        "calibrated": p[5] == "1", "armed": p[6] == "1", "angle_rad": fnum(p[7]),
        "velocity_rad_s": fnum(p[8]), "command": fnum(p[9]), "iq_A": fnum(p[10]),
        "id_A": fnum(p[11]), "ia_A": fnum(p[12]), "ib_A": fnum(p[13]), "ic_A": fnum(p[14]),
        "encoder_health": p[15], "fault": p[16], "loop_us": int(p[17]), "command_seq": int(p[18]),
        "raw_angle": int(p[19]), "adc_a": int(p[20]), "adc_b": int(p[21]), "runtime_mode": p[22],
        "owner": p[23], "supply_V": fnum(p[24]), "voltage_target_V": fnum(p[25]),
        "current_sense_ready": p[26] == "1",
    }


class DirectMksGui:
    def __init__(self, root: tk.Tk, view: str) -> None:
        self.root = root
        self.view = view
        self.client: SerialClient | None = None
        self.logger: SessionLogger | None = None
        self.cid = 1
        self.seq = 1
        self.frame: dict[str, object] = {}
        self.angle_hist = deque(maxlen=300)
        self.iq_hist = deque(maxlen=300)
        self.raw_check: list[int] = []
        self.ia_check: list[float] = []
        self.ib_check: list[float] = []
        self.check_end = 0.0
        self.running_test = False
        self.test_start = 0.0
        self.integral = 0.0
        self.prev_error = 0.0
        self.last_control = time.monotonic()
        self.connected = False

        titles = {
            "encoder": "Direct MKS — Encoder Check",
            "current_zero": "Direct MKS — Current-Zero Check",
            "voltage_foc": "Direct MKS — Voltage FOC Check",
            "current_foc": "Direct MKS — Current FOC / Calibration",
            "basic": "Direct MKS — Basic Motor Tests",
            "pid": "Direct MKS — PID Tuning",
            "profiles": "Direct MKS — Motion Profiles",
            "full": "Direct MKS — Full Motor Bench",
        }
        root.title(titles[view])
        root.geometry("1180x760")
        self._build()
        self._refresh_ports()
        self.root.after(20, self._tick)
        self.root.protocol("WM_DELETE_WINDOW", self._close)

    def _build(self) -> None:
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")
        ttk.Label(top, text="MKS USB port:").pack(side="left")
        self.port = ttk.Combobox(top, width=14, state="readonly")
        self.port.pack(side="left", padx=5)
        ttk.Button(top, text="Refresh", command=self._refresh_ports).pack(side="left")
        self.connect_btn = ttk.Button(top, text="Connect", command=self._toggle_connect)
        self.connect_btn.pack(side="left", padx=5)
        ttk.Button(top, text="Open logs", command=self._open_logs).pack(side="right")

        banner = tk.Label(self.root, text="DIRECT MKS BENCH — UNO disconnected — motor secured — physical power cut accessible",
                          bg="#5b2020", fg="white", pady=7)
        banner.pack(fill="x")

        main = ttk.Panedwindow(self.root, orient="horizontal")
        main.pack(fill="both", expand=True, padx=8, pady=8)
        left = ttk.Frame(main, padding=5)
        right = ttk.Frame(main, padding=5)
        main.add(left, weight=1)
        main.add(right, weight=2)

        status = ttk.LabelFrame(left, text="Live status", padding=8)
        status.pack(fill="x")
        self.vars = {k: tk.StringVar(value="-") for k in
                     ["state", "mode", "owner", "fault", "encoder", "angle", "velocity", "iq", "id", "raw", "supply"]}
        for row, (label, key) in enumerate([
            ("State", "state"), ("Runtime", "mode"), ("Owner", "owner"), ("Fault", "fault"),
            ("Encoder", "encoder"), ("Angle [deg]", "angle"), ("Velocity [rad/s]", "velocity"),
            ("Iq [A]", "iq"), ("Id [A]", "id"), ("Raw angle", "raw"), ("Supply [V]", "supply")]):
            ttk.Label(status, text=label).grid(row=row, column=0, sticky="w")
            ttk.Label(status, textvariable=self.vars[key], font=("Segoe UI", 10, "bold")).grid(row=row, column=1, sticky="e", padx=8)

        safety = ttk.LabelFrame(left, text="Safety", padding=8)
        safety.pack(fill="x", pady=8)
        ttk.Button(safety, text="DISARM", command=lambda: self._cmd("DISARM")).pack(fill="x")
        tk.Button(safety, text="EMERGENCY STOP", bg="#c40024", fg="white", command=lambda: self._cmd("ESTOP")).pack(fill="x", pady=5)
        ttk.Button(safety, text="Reboot MKS", command=lambda: self._cmd("REBOOT")).pack(fill="x")
        ttk.Button(safety, text="Erase saved calibration", command=self._erase_calibration).pack(fill="x", pady=4)

        self.action = ttk.LabelFrame(left, text="Controls", padding=8)
        self.action.pack(fill="both", expand=True)
        self._build_view_controls(self.action)

        self.canvas_angle = tk.Canvas(right, bg="#10161a", height=250, highlightthickness=0)
        self.canvas_angle.pack(fill="x")
        self.canvas_current = tk.Canvas(right, bg="#10161a", height=250, highlightthickness=0)
        self.canvas_current.pack(fill="x", pady=8)
        events_frame = ttk.LabelFrame(right, text="Events", padding=5)
        events_frame.pack(fill="both", expand=True)
        self.events = tk.Text(events_frame, height=12, wrap="word")
        self.events.pack(fill="both", expand=True)

    def _entry(self, parent: ttk.Frame, label: str, default: str, row: int, width: int = 10) -> tk.StringVar:
        var = tk.StringVar(value=default)
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=2)
        ttk.Entry(parent, textvariable=var, width=width).grid(row=row, column=1, sticky="ew", pady=2)
        return var

    def _build_view_controls(self, f: ttk.Frame) -> None:
        if self.view == "encoder":
            ttk.Label(f, text="Turn the shaft by hand. No motor output is enabled.", wraplength=320).pack(fill="x")
            ttk.Button(f, text="Run 5 s encoder check", command=self._start_encoder_check).pack(fill="x", pady=8)
            self.result = tk.StringVar(value="Not run")
            ttk.Label(f, textvariable=self.result, wraplength=320).pack(fill="x")
            return
        if self.view == "current_zero":
            ttk.Label(f, text="Motor remains disabled. This measures current-sensor zero/noise.", wraplength=320).pack(fill="x")
            ttk.Button(f, text="Initialize current measurement", command=lambda: self._cmd("CURRENT_ZERO")).pack(fill="x", pady=4)
            ttk.Button(f, text="Run 5 s zero/noise check", command=self._start_current_check).pack(fill="x", pady=4)
            self.result = tk.StringVar(value="Not run")
            ttk.Label(f, textvariable=self.result, wraplength=320).pack(fill="x")
            return

        power = ttk.LabelFrame(f, text="Power / limits", padding=6)
        power.pack(fill="x")
        self.supply = self._entry(power, "Supply voltage [12–24 V]", "24.0", 0)
        self.vlimit = self._entry(power, "Driver voltage limit [V]", "3.0", 1)
        self.valign = self._entry(power, "Alignment voltage [V]", "1.5", 2)
        self.imax = self._entry(power, "Max current [A]", "0.50", 3)
        self.motor_imax = self._entry(power, "Motor current rating [A]", "1.40", 4)
        self.vmax = self._entry(power, "Max speed [rad/s]", "12.0", 5)
        self.amin = self._entry(power, "Min relative angle [rad]", "-3.14", 6)
        self.amax = self._entry(power, "Max relative angle [rad]", "3.14", 7)
        self.slew = self._entry(power, "Current slew [A/s]", "2.0", 8)
        self.uart_rx = self._entry(power, "MKS UART RX GPIO", "23", 9)
        self.uart_tx = self._entry(power, "MKS UART TX GPIO", "5", 10)
        ttk.Button(power, text="Apply power / limits (RAM)", command=self._apply_config).grid(row=11, column=0, columnspan=2, sticky="ew", pady=4)
        ttk.Button(power, text="Save settings", command=lambda: self._cmd("SAVE_CONFIG")).grid(row=12, column=0, columnspan=2, sticky="ew")
        ttk.Button(power, text="Save UART pins (reboot required)", command=self._save_uart_pins).grid(row=13, column=0, columnspan=2, sticky="ew", pady=4)

        if self.view == "voltage_foc":
            ttk.Button(f, text="1. INIT VOLTAGE FOC / ALIGN", command=lambda: self._cmd("INIT_VOLTAGE_FOC")).pack(fill="x", pady=7)
            ttk.Button(f, text="2. ARM at target 0", command=lambda: self._cmd("ARM")).pack(fill="x")
            self.target = tk.DoubleVar(value=0.0)
            ttk.Scale(f, from_=-1.0, to=1.0, variable=self.target, orient="horizontal").pack(fill="x", pady=6)
            ttk.Button(f, text="Send voltage target", command=self._send_voltage).pack(fill="x")
            ttk.Label(f, text="After this stage, reboot before current calibration.", wraplength=320).pack(fill="x", pady=8)
            return

        current = ttk.LabelFrame(f, text="Current FOC", padding=6)
        current.pack(fill="x", pady=6)
        self.cur_p = self._entry(current, "Current P", "2.0", 0)
        self.cur_i = self._entry(current, "Current I", "200.0", 1)
        ttk.Button(current, text="Apply current PI", command=self._apply_current_pi).grid(row=2, column=0, columnspan=2, sticky="ew")
        ttk.Button(current, text="Calibrate once (motor moves)", command=lambda: self._cmd("CALIBRATE")).grid(row=3, column=0, columnspan=2, sticky="ew", pady=4)
        ttk.Button(current, text="Initialize saved calibration", command=lambda: self._cmd("INIT_SAVED")).grid(row=4, column=0, columnspan=2, sticky="ew")
        ttk.Button(current, text="ARM at target 0", command=lambda: self._cmd("ARM")).grid(row=5, column=0, columnspan=2, sticky="ew", pady=4)

        if self.view == "current_foc":
            self.target = tk.DoubleVar(value=0.0)
            ttk.Scale(f, from_=-0.5, to=0.5, variable=self.target, orient="horizontal").pack(fill="x", pady=6)
            ttk.Button(f, text="Send Iq target", command=self._send_iq).pack(fill="x")
            return

        bench = ttk.LabelFrame(f, text="Standalone outer control", padding=6)
        bench.pack(fill="x", pady=6)
        self.control_mode = tk.StringVar(value="TORQUE")
        ttk.Label(bench, text="Mode").grid(row=0, column=0, sticky="w")
        ttk.Combobox(bench, textvariable=self.control_mode, values=["TORQUE", "VELOCITY", "POSITION"], state="readonly", width=12).grid(row=0, column=1)
        self.profile = tk.StringVar(value="HOLD")
        ttk.Label(bench, text="Profile").grid(row=1, column=0, sticky="w")
        ttk.Combobox(bench, textvariable=self.profile, values=["HOLD", "RAMP", "SINE"], state="readonly", width=12).grid(row=1, column=1)
        self.p1 = self._entry(bench, "Target / start", "0.05", 2)
        self.p2 = self._entry(bench, "End / amplitude", "0.10", 3)
        self.p3 = self._entry(bench, "Ramp time / frequency", "2.0", 4)
        self.duration = self._entry(bench, "Duration [s]", "5.0", 5)
        self.pos_p = self._entry(bench, "Position P", "0.40", 6)
        self.pos_i = self._entry(bench, "Position I", "0.00", 7)
        self.pos_d = self._entry(bench, "Position D", "0.02", 8)
        self.vel_p = self._entry(bench, "Velocity P", "0.15", 9)
        self.vel_i = self._entry(bench, "Velocity I", "0.00", 10)
        self.vel_d = self._entry(bench, "Velocity D", "0.00", 11)
        ttk.Button(bench, text="START TEST", command=self._start_test).grid(row=12, column=0, sticky="ew", pady=5)
        ttk.Button(bench, text="STOP", command=self._stop_test).grid(row=12, column=1, sticky="ew", pady=5)

    def _refresh_ports(self) -> None:
        ports = [p.device for p in list_ports.comports()] if list_ports else []
        self.port["values"] = ports
        if ports and not self.port.get():
            self.port.set(ports[0])

    def _toggle_connect(self) -> None:
        if self.connected:
            self._disconnect()
            return
        port = self.port.get()
        if not port:
            messagebox.showerror("Port", "Select the MKS USB COM port.")
            return
        try:
            self.client = SerialClient(port)
            self.logger = SessionLogger(port, self.view)
            self.connected = True
            self.connect_btn.configure(text="Disconnect")
            time.sleep(0.15)
            self._cmd("CLAIM")
            self._cmd("HELLO")
            self._cmd("GET_STATE")
            self._cmd("GET_CONFIG")
            self._cmd("START_TELEM")
        except Exception as exc:
            messagebox.showerror("Connection", str(exc))

    def _disconnect(self) -> None:
        self.running_test = False
        if self.client:
            try:
                self._cmd("DISARM")
                self._cmd("STOP_TELEM")
                self._cmd("RELEASE")
            except Exception:
                pass
            self.client.close()
        if self.logger:
            self.logger.close()
        self.client = None
        self.logger = None
        self.connected = False
        self.connect_btn.configure(text="Connect")

    def _cmd(self, verb: str, *args: object, ack: bool = True) -> None:
        if not self.client:
            return
        cid = self.cid if ack else 0
        if ack:
            self.cid += 1
        line = ",".join(["MKS_CMD", str(cid), verb, *[str(a) for a in args]]) + "\n"
        self.client.write(line)
        if self.logger:
            self.logger.write_raw("TX", line.strip())

    def _erase_calibration(self) -> None:
        if messagebox.askyesno("Erase calibration", "Erase the saved FOC calibration? A reboot and full recalibration will be required."):
            self._cmd("DISARM")
            self._cmd("ERASE_CAL")

    def _apply_config(self) -> None:
        try:
            self._cmd("SET_POWER", float(self.supply.get()), float(self.vlimit.get()), float(self.valign.get()))
            self._cmd("SET_LIMITS", float(self.imax.get()), float(self.vmax.get()), float(self.amin.get()),
                      float(self.amax.get()), float(self.slew.get()), float(self.motor_imax.get()))
        except ValueError:
            messagebox.showerror("Values", "One configuration value is not a valid number.")

    def _save_uart_pins(self) -> None:
        try:
            self._cmd("SET_UART_PINS", int(self.uart_rx.get()), int(self.uart_tx.get()))
        except ValueError:
            messagebox.showerror("UART pins", "UART pins must be integer GPIO numbers.")

    def _apply_current_pi(self) -> None:
        try:
            self._cmd("SET_CURRENT_PI", float(self.cur_p.get()), float(self.cur_i.get()))
        except ValueError:
            messagebox.showerror("PI", "Invalid PI values.")

    def _send_iq_value(self, value: float) -> None:
        self.seq += 1
        self._cmd("SET_IQ", self.seq, value, ack=False)

    def _send_iq(self) -> None:
        self._send_iq_value(float(self.target.get()))

    def _send_voltage(self) -> None:
        self.seq += 1
        self._cmd("SET_VOLTAGE", self.seq, float(self.target.get()), ack=False)

    def _start_encoder_check(self) -> None:
        self.raw_check = []
        self.check_end = time.monotonic() + 5.0
        self.result.set("Running: turn the shaft by hand…")

    def _start_current_check(self) -> None:
        self.ia_check, self.ib_check = [], []
        self.check_end = time.monotonic() + 5.0
        self.result.set("Running: keep motor still and disabled…")

    def _start_test(self) -> None:
        self.running_test = True
        self.test_start = time.monotonic()
        self.integral = 0.0
        self.prev_error = 0.0
        self.last_control = time.monotonic()

    def _stop_test(self) -> None:
        self.running_test = False
        self._send_iq_value(0.0)

    def _profile_target(self, elapsed: float) -> float:
        p1, p2, p3 = float(self.p1.get()), float(self.p2.get()), float(self.p3.get())
        if self.profile.get() == "RAMP":
            u = min(1.0, elapsed / max(0.01, p3))
            return p1 + (p2 - p1) * u
        if self.profile.get() == "SINE":
            return p1 + p2 * math.sin(2 * math.pi * max(0.01, p3) * elapsed)
        return p1

    def _outer_control(self) -> None:
        if not self.running_test or not self.frame:
            return
        now = time.monotonic()
        dt = max(0.005, now - self.last_control)
        self.last_control = now
        elapsed = now - self.test_start
        if elapsed >= float(self.duration.get()):
            self._stop_test()
            return
        target = self._profile_target(elapsed)
        mode = self.control_mode.get()
        imax = abs(float(self.imax.get()))
        if mode == "TORQUE":
            out = target
        else:
            measured = float(self.frame.get("velocity_rad_s", 0.0) if mode == "VELOCITY" else self.frame.get("angle_rad", 0.0))
            error = target - measured
            if mode == "POSITION":
                kp, ki, kd = float(self.pos_p.get()), float(self.pos_i.get()), float(self.pos_d.get())
            else:
                kp, ki, kd = float(self.vel_p.get()), float(self.vel_i.get()), float(self.vel_d.get())
            self.integral = max(-imax, min(imax, self.integral + error * dt))
            derivative = (error - self.prev_error) / dt
            self.prev_error = error
            out = kp * error + ki * self.integral + kd * derivative
        self._send_iq_value(max(-imax, min(imax, out)))

    def _handle_line(self, line: str) -> None:
        if self.logger:
            self.logger.write_raw("RX", line)
        frame = parse_tel(line)
        if frame:
            self.frame = frame
            self.logger and self.logger.write_tel(frame)
            angle = float(frame["angle_rad"])
            iq = float(frame["iq_A"])
            if math.isfinite(angle): self.angle_hist.append(angle)
            if math.isfinite(iq): self.iq_hist.append(iq)
            if self.check_end > time.monotonic():
                if self.view == "encoder": self.raw_check.append(int(frame["raw_angle"]))
                if self.view == "current_zero":
                    ia, ib = float(frame["ia_A"]), float(frame["ib_A"])
                    if math.isfinite(ia): self.ia_check.append(ia)
                    if math.isfinite(ib): self.ib_check.append(ib)
            self._update_status()
            return
        if line.startswith(("MKS_ACK", "MKS_NACK", "MKS_EVENT", "MKS_STATE", "MKS_CONFIG", "MKS_HELLO", "LOCAL_ERROR")):
            self.events.insert("end", datetime.now().strftime("%H:%M:%S ") + line + "\n")
            self.events.see("end")

    def _update_status(self) -> None:
        f = self.frame
        self.vars["state"].set(str(f.get("state", "-")))
        self.vars["mode"].set(str(f.get("runtime_mode", "-")))
        self.vars["owner"].set(str(f.get("owner", "-")))
        self.vars["fault"].set(str(f.get("fault", "-")))
        self.vars["encoder"].set(str(f.get("encoder_health", "-")))
        self.vars["angle"].set(f"{math.degrees(float(f.get('angle_rad', math.nan))):.2f}")
        self.vars["velocity"].set(f"{float(f.get('velocity_rad_s', math.nan)):.3f}")
        self.vars["iq"].set(f"{float(f.get('iq_A', math.nan)):.3f}")
        self.vars["id"].set(f"{float(f.get('id_A', math.nan)):.3f}")
        self.vars["raw"].set(str(f.get("raw_angle", "-")))
        self.vars["supply"].set(f"{float(f.get('supply_V', math.nan)):.1f}")

    def _finish_checks(self) -> None:
        if self.check_end == 0 or time.monotonic() < self.check_end:
            return
        self.check_end = 0
        if self.view == "encoder":
            if not self.raw_check:
                self.result.set("FAIL: no telemetry samples")
            else:
                span = max(self.raw_check) - min(self.raw_check)
                health = self.frame.get("encoder_health")
                self.result.set(f"{'PASS' if span > 100 and health == 'ENCODER_OK' else 'REVIEW'}: raw span={span}, encoder={health}")
        elif self.view == "current_zero":
            if len(self.ia_check) < 10 or len(self.ib_check) < 10:
                self.result.set("FAIL: insufficient current samples")
            else:
                ma, mb = statistics.mean(self.ia_check), statistics.mean(self.ib_check)
                sa, sb = statistics.pstdev(self.ia_check), statistics.pstdev(self.ib_check)
                self.result.set(f"Review values: Ia mean={ma:.4f} A std={sa:.4f}; Ib mean={mb:.4f} A std={sb:.4f}")

    def _draw(self, canvas: tk.Canvas, values: deque[float], title: str) -> None:
        canvas.delete("all")
        w, h = max(10, canvas.winfo_width()), max(10, canvas.winfo_height())
        canvas.create_text(8, 8, anchor="nw", text=title, fill="white")
        if len(values) < 2:
            return
        vals = list(values)
        lo, hi = min(vals), max(vals)
        if abs(hi - lo) < 1e-9:
            lo -= 1.0; hi += 1.0
        pts = []
        for i, v in enumerate(vals):
            x = i * (w - 20) / max(1, len(vals) - 1) + 10
            y = h - 10 - (v - lo) * (h - 35) / (hi - lo)
            pts.extend([x, y])
        canvas.create_line(*pts, fill="#8bd450", width=2)
        canvas.create_text(w - 8, 8, anchor="ne", text=f"{lo:.3f} … {hi:.3f}", fill="#cdd7de")

    def _tick(self) -> None:
        if self.client:
            while True:
                try:
                    self._handle_line(self.client.rx.get_nowait())
                except queue.Empty:
                    break
            self._cmd("HEARTBEAT", ack=False)
        try:
            self._outer_control()
        except Exception as exc:
            self.running_test = False
            self.events.insert("end", f"Control stopped: {exc}\n")
        self._finish_checks()
        self._draw(self.canvas_angle, self.angle_hist, "Angle [rad]")
        self._draw(self.canvas_current, self.iq_hist, "Iq [A]")
        self.root.after(50, self._tick)

    def _open_logs(self) -> None:
        LOGS.mkdir(exist_ok=True)
        import os
        os.startfile(LOGS)

    def _close(self) -> None:
        self._disconnect()
        self.root.destroy()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--view", choices=sorted(VIEWS), default="full")
    args = ap.parse_args()
    root = tk.Tk()
    DirectMksGui(root, args.view)
    root.mainloop()


if __name__ == "__main__":
    main()
