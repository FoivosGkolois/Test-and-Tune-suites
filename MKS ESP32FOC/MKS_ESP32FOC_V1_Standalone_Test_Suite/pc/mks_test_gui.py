from __future__ import annotations

import argparse
from collections import deque
import math
import os
from pathlib import Path
import queue
import random
import statistics
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from typing import Any

from protocol import Telemetry, format_command, parse_line
from session_logger import SessionLogger

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

ROOT = Path(__file__).resolve().parents[1]
LOG_DIR = ROOT / "logs"


class SerialClient:
    def __init__(self, port: str, baud: int = 115200) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed. Run 00_INSTALL.bat first.")
        self.port = port
        self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.1, write_timeout=0.5)
        self.rx: queue.Queue[str] = queue.Queue()
        self.running = True
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self) -> None:
        while self.running:
            try:
                raw = self.ser.readline()
                if raw:
                    self.rx.put(raw.decode("utf-8", errors="replace").strip())
            except Exception as exc:
                self.rx.put(f"LOCAL_ERROR,{exc}")
                break

    def send(self, line: str) -> None:
        self.ser.write(line.encode("utf-8"))
        self.ser.flush()

    def close(self) -> None:
        self.running = False
        try:
            self.ser.close()
        except Exception:
            pass


class DemoClient:
    def __init__(self) -> None:
        self.port = "DEMO"
        self.rx: queue.Queue[str] = queue.Queue()
        self.running = True
        self.stage = "CURRENT_FOC"
        self.enabled = False
        self.foc_ready = False
        self.target = 0.0
        self.estop = False
        self.sample = 0
        self.start = time.monotonic()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        self.rx.put("HELLO,MKS_V1_SUITE,CURRENT_FOC,1.0.0,115200,ACTIVE;FOC_CURRENT;WATCHDOG;ESTOP")

    def send(self, line: str) -> None:
        fields = line.strip().split(",")
        if len(fields) < 3:
            return
        cid, verb, args = fields[1], fields[2], fields[3:]
        if verb == "INIT_FOC":
            self.foc_ready = True
            self.rx.put(f"ACK,{cid},{verb},READY_DISABLED")
        elif verb == "ENABLE" and self.foc_ready and not self.estop:
            self.enabled = True
            self.target = 0.0
            self.rx.put(f"ACK,{cid},{verb},TARGET_ZERO")
        elif verb == "SET_TARGET" and self.enabled and args:
            self.target = max(-0.3, min(0.3, float(args[0])))
            self.rx.put(f"ACK,{cid},{verb},OK")
        elif verb == "ESTOP":
            self.estop = True
            self.enabled = False
            self.target = 0.0
            self.rx.put(f"ACK,{cid},{verb},LATCHED_UNTIL_REBOOT")
        elif verb == "DISABLE":
            self.enabled = False
            self.target = 0.0
            self.rx.put(f"ACK,{cid},{verb}")
        elif verb == "HELLO":
            self.rx.put("HELLO,MKS_V1_SUITE,CURRENT_FOC,1.0.0,115200,ACTIVE;FOC_CURRENT;WATCHDOG;ESTOP")
            self.rx.put(f"ACK,{cid},{verb}")
        elif verb == "STATUS":
            state = "ESTOP" if self.estop else ("ENABLED" if self.enabled else ("FOC_READY" if self.foc_ready else "SAFE_IDLE"))
            self.rx.put(f"STATUS,CURRENT_FOC,{state},{int(self.enabled)},{int(self.foc_ready)},NONE,mode=foc_current_A;max_target=0.300;P=2;I=200")
            self.rx.put(f"ACK,{cid},{verb}")
        else:
            self.rx.put(f"ACK,{cid},{verb}")

    def _run(self) -> None:
        while self.running:
            t = time.monotonic() - self.start
            angle = (0.8 * math.sin(t * 0.7)) % (2 * math.pi)
            velocity = 0.56 * math.cos(t * 0.7)
            iq = self.target + random.uniform(-0.01, 0.01) if self.enabled else random.uniform(-0.005, 0.005)
            state = "ESTOP" if self.estop else ("ENABLED" if self.enabled else ("FOC_READY" if self.foc_ready else "SAFE_IDLE"))
            fault = "ESTOP_LATCHED" if self.estop else "NONE"
            line = (
                f"TEL,CURRENT_FOC,{self.sample},{int(t*1000)},{state},{int(self.enabled)},"
                f"{int(self.foc_ready)},{angle:.6f},{velocity:.6f},{int(angle/(2*math.pi)*4096)},OK,"
                f"2048,2049,{iq:.6f},{-iq:.6f},0.0,{iq:.6f},0.002,{self.target:.6f},{fault},120"
            )
            self.sample += 1
            self.rx.put(line)
            time.sleep(0.02)

    def close(self) -> None:
        self.running = False


class MiniPlot(tk.Canvas):
    def __init__(self, master: tk.Widget, title: str, **kwargs: Any) -> None:
        super().__init__(master, height=180, background="#101418", highlightthickness=1, **kwargs)
        self.title = title
        self.series: dict[str, deque[float]] = {}

    def append(self, values: dict[str, float]) -> None:
        for name, value in values.items():
            self.series.setdefault(name, deque(maxlen=250)).append(value)

    def clear(self) -> None:
        self.series.clear()
        self.redraw()

    def redraw(self) -> None:
        self.delete("all")
        w = max(20, self.winfo_width())
        h = max(20, self.winfo_height())
        self.create_text(8, 8, text=self.title, anchor="nw", fill="#d8dee9")
        finite = [v for data in self.series.values() for v in data if math.isfinite(v)]
        if not finite:
            self.create_text(w/2, h/2, text="No data", fill="#77808a")
            return
        lo, hi = min(finite), max(finite)
        if abs(hi - lo) < 1e-9:
            lo -= 1.0
            hi += 1.0
        margin = 24
        palette = ["#88c0d0", "#a3be8c", "#ebcb8b", "#bf616a"]
        for idx, (name, data) in enumerate(self.series.items()):
            points = []
            vals = list(data)
            for i, value in enumerate(vals):
                if not math.isfinite(value):
                    continue
                x = margin + (w - 2*margin) * i / max(1, len(vals)-1)
                y = h - margin - (h - 2*margin) * (value - lo) / (hi - lo)
                points.extend((x, y))
            if len(points) >= 4:
                self.create_line(*points, fill=palette[idx % len(palette)], width=1.5)
            self.create_text(w - 8, 8 + idx*16, text=name, anchor="ne", fill=palette[idx % len(palette)])
        self.create_text(6, h-6, text=f"{lo:.3g}", anchor="sw", fill="#77808a")
        self.create_text(6, 24, text=f"{hi:.3g}", anchor="nw", fill="#77808a")


class App:
    def __init__(self, root: tk.Tk, demo: bool = False) -> None:
        self.root = root
        self.demo = demo
        self.client: SerialClient | DemoClient | None = None
        self.logger: SessionLogger | None = None
        self.command_id = 1
        self.stage = "UNKNOWN"
        self.last_frame: Telemetry | None = None
        self.check_active = False
        self.check_end = 0.0
        self.check_frames: list[Telemetry] = []
        self.last_ping = 0.0

        root.title("MKS ESP32 FOC V1 Standalone Test Suite")
        root.geometry("1180x780")
        root.minsize(1000, 680)
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.port_var = tk.StringVar(value="DEMO" if demo else "")
        self.connection_var = tk.StringVar(value="DISCONNECTED")
        self.stage_var = tk.StringVar(value="UNKNOWN")
        self.state_var = tk.StringVar(value="-")
        self.fault_var = tk.StringVar(value="-")
        self.target_var = tk.DoubleVar(value=0.0)
        self.pid_p_var = tk.DoubleVar(value=2.0)
        self.pid_i_var = tk.DoubleVar(value=200.0)
        self.value_vars = {name: tk.StringVar(value="-") for name in [
            "angle", "velocity", "raw", "magnet", "ia", "ib", "iq", "id", "loop", "rows"
        ]}

        self._build_ui()
        self.refresh_ports()
        self.root.after(50, self.poll)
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

        warning = tk.Label(
            self.root,
            text="BENCH ONLY — motor mechanically secured, exosuit not worn, current-limited 12 V supply, physical power cut accessible.",
            bg="#5a1f1f", fg="white", padx=8, pady=6,
        )
        warning.pack(fill="x", padx=8)

        body = ttk.Panedwindow(self.root, orient="horizontal")
        body.pack(fill="both", expand=True, padx=8, pady=8)
        left = ttk.Frame(body, padding=6)
        right = ttk.Frame(body, padding=6)
        body.add(left, weight=1)
        body.add(right, weight=3)

        status = ttk.LabelFrame(left, text="Device status", padding=8)
        status.pack(fill="x")
        for row, (label, var) in enumerate([
            ("Stage", self.stage_var), ("State", self.state_var), ("Fault", self.fault_var)
        ]):
            ttk.Label(status, text=label).grid(row=row, column=0, sticky="w")
            ttk.Label(status, textvariable=var).grid(row=row, column=1, sticky="w", padx=8)

        controls = ttk.LabelFrame(left, text="Safe controls", padding=8)
        controls.pack(fill="x", pady=8)
        self.init_button = ttk.Button(controls, text="1. INIT FOC / ALIGN", command=lambda: self.send("INIT_FOC"))
        self.init_button.pack(fill="x", pady=2)
        self.enable_button = ttk.Button(controls, text="2. ENABLE (target = 0)", command=lambda: self.send("ENABLE"))
        self.enable_button.pack(fill="x", pady=2)
        ttk.Button(controls, text="DISABLE", command=lambda: self.send("DISABLE")).pack(fill="x", pady=2)
        estop = tk.Button(controls, text="EMERGENCY STOP", command=lambda: self.send("ESTOP"), bg="#b00020", fg="white", height=2)
        estop.pack(fill="x", pady=8)

        target_frame = ttk.LabelFrame(left, text="Target command", padding=8)
        target_frame.pack(fill="x", pady=8)
        self.target_scale = ttk.Scale(target_frame, from_=-1.0, to=1.0, variable=self.target_var)
        self.target_scale.pack(fill="x")
        ttk.Entry(target_frame, textvariable=self.target_var, width=12).pack(side="left", pady=5)
        self.target_button = ttk.Button(target_frame, text="Send target", command=self.send_target)
        self.target_button.pack(side="right", pady=5)
        ttk.Label(target_frame, text="Voltage stage: V | Current stage: A").pack(fill="x")

        pid = ttk.LabelFrame(left, text="Current-loop PI (motor disabled)", padding=8)
        pid.pack(fill="x", pady=8)
        ttk.Label(pid, text="P").grid(row=0, column=0)
        ttk.Entry(pid, textvariable=self.pid_p_var, width=8).grid(row=0, column=1)
        ttk.Label(pid, text="I").grid(row=0, column=2)
        ttk.Entry(pid, textvariable=self.pid_i_var, width=8).grid(row=0, column=3)
        self.pid_button = ttk.Button(pid, text="Apply", command=self.send_pid)
        self.pid_button.grid(row=1, column=0, columnspan=4, sticky="ew", pady=5)

        check = ttk.LabelFrame(left, text="Passive 5 s validation", padding=8)
        check.pack(fill="x", pady=8)
        self.check_button = ttk.Button(check, text="Run check", command=self.start_check)
        self.check_button.pack(fill="x")
        self.check_result = tk.Text(check, height=5, width=32, state="disabled", wrap="word")
        self.check_result.pack(fill="x", pady=5)

        values = ttk.LabelFrame(right, text="Live measurements", padding=8)
        values.pack(fill="x")
        items = [
            ("Angle [rad]", "angle"), ("Velocity [rad/s]", "velocity"),
            ("Raw angle", "raw"), ("Magnet", "magnet"),
            ("Ia [A]", "ia"), ("Ib [A]", "ib"),
            ("Iq [A]", "iq"), ("Id [A]", "id"),
            ("FOC loop [us]", "loop"), ("Logged rows", "rows"),
        ]
        for idx, (label, key) in enumerate(items):
            r, c = divmod(idx, 5)
            cell = ttk.Frame(values, padding=4)
            cell.grid(row=r, column=c, sticky="nsew")
            ttk.Label(cell, text=label).pack()
            ttk.Label(cell, textvariable=self.value_vars[key], font=("TkDefaultFont", 11, "bold")).pack()
        for c in range(5):
            values.columnconfigure(c, weight=1)

        self.motion_plot = MiniPlot(right, "Angle / velocity")
        self.motion_plot.pack(fill="both", expand=True, pady=(8, 4))
        self.current_plot = MiniPlot(right, "Current / target")
        self.current_plot.pack(fill="both", expand=True, pady=4)

        log_frame = ttk.LabelFrame(right, text="Events", padding=4)
        log_frame.pack(fill="both", expand=True, pady=(4, 0))
        self.event_text = tk.Text(log_frame, height=8, wrap="none", state="disabled")
        self.event_text.pack(fill="both", expand=True)

        self.update_capabilities()

    def refresh_ports(self) -> None:
        if self.demo:
            ports = ["DEMO"]
        elif list_ports is None:
            ports = []
        else:
            ports = [p.device for p in list_ports.comports()]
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
            messagebox.showerror("No port", "Select the MKS serial port first.")
            return
        try:
            self.client = DemoClient() if self.demo else SerialClient(port)
            self.logger = SessionLogger(LOG_DIR, port, demo=self.demo)
        except Exception as exc:
            self.client = None
            messagebox.showerror("Connection failed", str(exc))
            return
        self.connection_var.set(f"CONNECTED: {port}")
        self.connect_button.configure(text="Disconnect")
        self.log(f"Connected to {port}")
        time.sleep(0.15)
        self.send("HELLO")
        self.send("STATUS")
        self.send("START_TELEM")

    def disconnect(self) -> None:
        if self.client is not None:
            try:
                self.send("DISABLE")
                self.send("STOP_TELEM")
            except Exception:
                pass
            self.client.close()
        self.client = None
        if self.logger is not None:
            self.logger.close()
        self.logger = None
        self.connection_var.set("DISCONNECTED")
        self.connect_button.configure(text="Connect")
        self.stage = "UNKNOWN"
        self.stage_var.set("UNKNOWN")
        self.update_capabilities()

    def send(self, verb: str, *args: object) -> None:
        if self.client is None:
            return
        line = format_command(self.command_id, verb, *args)
        self.command_id += 1
        self.client.send(line)
        if self.logger:
            self.logger.raw("TX", line)

    def send_target(self) -> None:
        self.send("SET_TARGET", f"{self.target_var.get():.5f}")

    def send_pid(self) -> None:
        self.send("SET_PID", f"{self.pid_p_var.get():.5f}", f"{self.pid_i_var.get():.5f}")

    def update_capabilities(self) -> None:
        active = self.stage in {"VOLTAGE_FOC", "CURRENT_FOC"}
        current = self.stage == "CURRENT_FOC"
        passive_check = self.stage in {"ENCODER", "CURRENT_ZERO"}
        state_active = "normal" if active else "disabled"
        self.init_button.configure(state=state_active)
        self.enable_button.configure(state=state_active)
        self.target_button.configure(state=state_active)
        self.target_scale.configure(state=state_active)
        self.pid_button.configure(state="normal" if current else "disabled")
        self.check_button.configure(state="normal" if passive_check else "disabled")
        limit = 0.3 if current else 1.0
        self.target_scale.configure(from_=-limit, to=limit)
        if abs(self.target_var.get()) > limit:
            self.target_var.set(0.0)

    def start_check(self) -> None:
        if self.stage not in {"ENCODER", "CURRENT_ZERO"}:
            return
        self.check_frames.clear()
        self.check_active = True
        self.check_end = time.monotonic() + 5.0
        instruction = "Rotate the motor slowly by hand for 5 seconds." if self.stage == "ENCODER" else "Do not touch or energize the motor for 5 seconds."
        self.set_check_text(instruction)

    def finish_check(self) -> None:
        self.check_active = False
        frames = self.check_frames
        if len(frames) < 100:
            result = f"FAIL: only {len(frames)} frames received."
        elif self.stage == "ENCODER":
            raw = [f.raw_angle for f in frames if f.raw_angle >= 0]
            magnet_ok = sum(f.magnet == "OK" for f in frames) / len(frames)
            if len(raw) < 100:
                result = "FAIL: AS5600 data missing."
            else:
                span = max(raw) - min(raw)
                circular_steps = [min(abs(raw[i] - raw[i-1]), 4096 - abs(raw[i] - raw[i-1])) for i in range(1, len(raw))]
                jumps = sum(step > 1000 for step in circular_steps)
                passed = magnet_ok > 0.95 and span > 50 and jumps == 0
                result = f"{'PASS' if passed else 'REVIEW'}: magnet OK {magnet_ok*100:.1f}%, raw span {span}, wrap/jump flags {jumps}."
        else:
            ia = [f.ia_A for f in frames if math.isfinite(f.ia_A)]
            ib = [f.ib_A for f in frames if math.isfinite(f.ib_A)]
            if len(ia) < 100 or len(ib) < 100:
                result = "FAIL: current samples missing."
            else:
                mean_a, mean_b = statistics.fmean(ia), statistics.fmean(ib)
                std_a, std_b = statistics.pstdev(ia), statistics.pstdev(ib)
                peak = max(max(abs(v) for v in ia), max(abs(v) for v in ib))
                passed = max(abs(mean_a), abs(mean_b)) < 0.15 and max(std_a, std_b) < 0.08 and peak < 0.40
                result = (
                    f"{'PASS' if passed else 'REVIEW'}: mean Ia/Ib={mean_a:.4f}/{mean_b:.4f} A, "
                    f"std={std_a:.4f}/{std_b:.4f} A, peak={peak:.4f} A."
                )
        self.set_check_text(result)
        self.log(result)
        if self.logger:
            self.logger.event(f"PASSIVE_CHECK {result}")

    def set_check_text(self, text: str) -> None:
        self.check_result.configure(state="normal")
        self.check_result.delete("1.0", "end")
        self.check_result.insert("end", text)
        self.check_result.configure(state="disabled")

    def handle_frame(self, frame: Telemetry) -> None:
        self.last_frame = frame
        self.stage = frame.stage
        self.stage_var.set(frame.stage)
        self.state_var.set(frame.state)
        self.fault_var.set(frame.fault)
        self.value_vars["angle"].set(self.fmt(frame.angle_rad))
        self.value_vars["velocity"].set(self.fmt(frame.velocity_rad_s))
        self.value_vars["raw"].set(str(frame.raw_angle))
        self.value_vars["magnet"].set(frame.magnet)
        self.value_vars["ia"].set(self.fmt(frame.ia_A))
        self.value_vars["ib"].set(self.fmt(frame.ib_A))
        self.value_vars["iq"].set(self.fmt(frame.iq_A))
        self.value_vars["id"].set(self.fmt(frame.id_A))
        self.value_vars["loop"].set(str(frame.loop_us))
        if self.logger:
            self.logger.telemetry(frame)
            self.value_vars["rows"].set(str(self.logger.rows))
        self.motion_plot.append({"angle": frame.angle_rad, "velocity": frame.velocity_rad_s})
        self.current_plot.append({"Iq": frame.iq_A, "Id": frame.id_A, "target": frame.target})
        if self.check_active:
            self.check_frames.append(frame)
        self.update_capabilities()

    @staticmethod
    def fmt(value: float) -> str:
        return "-" if not math.isfinite(value) else f"{value:.5f}"

    def poll(self) -> None:
        plots_dirty = False
        if self.client is not None:
            while True:
                try:
                    line = self.client.rx.get_nowait()
                except queue.Empty:
                    break
                if self.logger:
                    self.logger.raw("RX", line)
                try:
                    kind, payload = parse_line(line)
                except Exception as exc:
                    self.log(f"PARSE ERROR: {exc}")
                    continue
                if kind == "TEL":
                    self.handle_frame(payload)
                    plots_dirty = True
                elif kind == "HELLO":
                    self.stage = payload["stage"]
                    self.stage_var.set(self.stage)
                    self.log(payload["raw"])
                    if self.logger:
                        self.logger.set_metadata(stage=self.stage, firmware_version=payload["version"], capabilities=payload["capabilities"])
                    self.update_capabilities()
                elif kind == "STATUS":
                    self.state_var.set(payload["state"])
                    self.fault_var.set(payload["fault"])
                    self.log(payload["raw"])
                elif kind not in {"EMPTY"}:
                    self.log(line)

            now = time.monotonic()
            if now - self.last_ping > 0.20:
                self.last_ping = now
                self.send("PING")
            if self.check_active and now >= self.check_end:
                self.finish_check()
        if plots_dirty:
            self.motion_plot.redraw()
            self.current_plot.redraw()
        self.root.after(50, self.poll)

    def log(self, text: str) -> None:
        self.event_text.configure(state="normal")
        self.event_text.insert("end", f"{time.strftime('%H:%M:%S')} {text}\n")
        self.event_text.see("end")
        self.event_text.configure(state="disabled")
        if self.logger:
            self.logger.event(text)

    def open_logs(self) -> None:
        LOG_DIR.mkdir(exist_ok=True)
        try:
            os.startfile(LOG_DIR)  # type: ignore[attr-defined]
        except Exception:
            messagebox.showinfo("Logs", str(LOG_DIR))

    def on_close(self) -> None:
        self.disconnect()
        self.root.destroy()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--demo", action="store_true", help="Run GUI with a simulated CURRENT_FOC device")
    args = parser.parse_args()
    root = tk.Tk()
    App(root, demo=args.demo)
    root.mainloop()


if __name__ == "__main__":
    main()
