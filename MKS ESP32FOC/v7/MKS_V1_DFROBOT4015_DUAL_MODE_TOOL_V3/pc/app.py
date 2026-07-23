from __future__ import annotations
import json
import queue
import time
from collections import deque
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

if __package__:
    from .protocol import build_command, parse_line
    from .serial_client import SerialClient
    from .config_model import ToolConfig, load_config, save_config, HARD_CURRENT_CEILING_A
    from .session_logger import SessionLogger
else:
    from protocol import build_command, parse_line
    from serial_client import SerialClient
    from config_model import ToolConfig, load_config, save_config, HARD_CURRENT_CEILING_A
    from session_logger import SessionLogger

ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = ROOT / "config" / "user_settings.json"
LOGS_ROOT = ROOT / "logs"

BG = "#10151b"
PANEL = "#18212a"
TEXT = "#e7edf3"
MUTED = "#9aa9b7"

class ScrollableFrame(ttk.Frame):
    def __init__(self, parent):
        super().__init__(parent)
        self.canvas = tk.Canvas(self, bg=BG, highlightthickness=0)
        self.scrollbar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas)
        self.window_id = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=self.scrollbar.set)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.scrollbar.grid(row=0, column=1, sticky="ns")
        self.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        self.inner.bind("<Configure>", self._on_inner)
        self.canvas.bind("<Configure>", self._on_canvas)
        self.canvas.bind_all("<MouseWheel>", self._on_wheel)

    def _on_inner(self, _event):
        self.canvas.configure(scrollregion=self.canvas.bbox("all"))

    def _on_canvas(self, event):
        self.canvas.itemconfigure(self.window_id, width=event.width)

    def _on_wheel(self, event):
        if self.winfo_ismapped():
            self.canvas.yview_scroll(int(-event.delta / 120), "units")

class DualModeApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("MKS V1 + DFRobot 4015 — Dual Mode Tool V3")
        self.configure(bg=BG)
        self._fit_to_screen()

        self.rx: queue.Queue[str] = queue.Queue()
        self.client = SerialClient(self.rx.put)
        self.cfg = load_config(CONFIG_PATH)
        self.logger = SessionLogger(LOGS_ROOT)

        self.pending_ack: dict[int, callable] = {}
        self.pending_done: dict[int, callable] = {}
        self.initialized = False
        self.running = False
        self.active_test_name = ""
        self.samples: list[dict] = []

        self.t = deque(maxlen=2500)
        self.command_requested = deque(maxlen=2500)
        self.command_applied = deque(maxlen=2500)
        self.motor_target = deque(maxlen=2500)
        self.current_sp = deque(maxlen=2500)
        self.iq_target = deque(maxlen=2500)
        self.iq = deque(maxlen=2500)
        self.id_current = deque(maxlen=2500)

        self.last_plot = 0.0
        self.vars: dict[str, tk.Variable] = {}

        self._build_style()
        self._build_ui()
        self._load_config()
        self.refresh_ports()
        self.after(20, self._pump_serial)
        self.after(75, self._periodic)
        self.protocol("WM_DELETE_WINDOW", self.close)

    def _fit_to_screen(self):
        self.update_idletasks()
        sw = self.winfo_screenwidth()
        sh = self.winfo_screenheight()
        width = max(980, min(int(sw * 0.94), sw - 30))
        height = max(650, min(int(sh * 0.90), sh - 60))
        self.geometry(f"{width}x{height}+{max(0,(sw-width)//2)}+{max(0,(sh-height)//3)}")
        self.minsize(min(980, sw - 30), min(650, sh - 60))

    def _build_style(self):
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure(".", background=BG, foreground=TEXT, fieldbackground=PANEL)
        style.configure("TFrame", background=BG)
        style.configure("TLabelframe", background=BG, foreground=TEXT)
        style.configure("TLabelframe.Label", background=BG, foreground=TEXT)
        style.configure("TLabel", background=BG, foreground=TEXT)
        style.configure("Muted.TLabel", background=BG, foreground=MUTED)
        style.configure("TButton", padding=7)
        style.configure("TEntry", fieldbackground=PANEL, foreground=TEXT)
        style.configure("TCombobox", fieldbackground=PANEL, foreground=TEXT)
        style.configure("TCheckbutton", background=BG, foreground=TEXT)

    def _build_ui(self):
        self.rowconfigure(1, weight=1)
        self.columnconfigure(0, weight=1)

        top = ttk.Frame(self)
        top.grid(row=0, column=0, sticky="ew", padx=10, pady=8)
        top.columnconfigure(8, weight=1)

        ttk.Label(top, text="MKS USB port").grid(row=0, column=0)
        self.port_combo = ttk.Combobox(top, width=16, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=5)
        ttk.Button(top, text="Refresh", command=self.refresh_ports).grid(row=0, column=2, padx=4)
        ttk.Button(top, text="Connect", command=self.connect).grid(row=0, column=3, padx=4)
        ttk.Button(top, text="Disconnect", command=self.disconnect).grid(row=0, column=4, padx=4)
        ttk.Button(top, text="STOP", command=self.stop).grid(row=0, column=5, padx=(14,4))
        self.status_var = tk.StringVar(value="DISCONNECTED")
        ttk.Label(top, textvariable=self.status_var).grid(row=0, column=9, sticky="e")

        main = ttk.Panedwindow(self, orient="horizontal")
        main.grid(row=1, column=0, sticky="nsew", padx=10, pady=(0,10))

        controls = ScrollableFrame(main)
        right = ttk.Frame(main)
        main.add(controls, weight=1)
        main.add(right, weight=3)

        self._build_controls(controls.inner)
        self._build_right(right)

    def _entry(self, parent, row, key, label):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", padx=6, pady=3)
        var = tk.StringVar()
        self.vars[key] = var
        entry = ttk.Entry(parent, textvariable=var)
        entry.grid(row=row, column=1, sticky="ew", padx=6, pady=3)
        return entry

    def _build_controls(self, parent):
        parent.columnconfigure(0, weight=1)

        init = ttk.Labelframe(parent, text="1. Exclusive initialization")
        init.grid(row=0, column=0, sticky="ew", pady=4)
        init.columnconfigure(1, weight=1)
        self._entry(init, 0, "voltage_limit_v", "Voltage limit [V]")
        self._entry(init, 1, "alignment_voltage_v", "Alignment voltage [V]")
        self._entry(init, 2, "foc_period_us", "Fast FOC period [µs]")
        ttk.Label(init, text="PWM modulation").grid(row=3, column=0, sticky="w", padx=6, pady=3)
        self.vars["modulation"] = tk.StringVar()
        ttk.Combobox(init, textvariable=self.vars["modulation"], state="readonly",
                     values=["SinePWM", "SpaceVectorPWM"]).grid(row=3, column=1, sticky="ew", padx=6, pady=3)
        self.init_button = ttk.Button(init, text="APPLY CONFIG + INITIALIZE FOC",
                                      command=self.initialize_foc)
        self.init_button.grid(row=4, column=0, columnspan=2, sticky="ew", padx=6, pady=7)
        ttk.Label(init, text="Runtime tasks start only after initialization completes.",
                  style="Muted.TLabel", wraplength=390).grid(
            row=5, column=0, columnspan=2, sticky="w", padx=6, pady=(0,7))

        pi = ttk.Labelframe(parent, text="2. Current-mode PI")
        pi.grid(row=1, column=0, sticky="ew", pady=4)
        pi.columnconfigure(1, weight=1)
        ttk.Label(pi, text="Preset").grid(row=0, column=0, sticky="w", padx=6, pady=3)
        self.preset_var = tk.StringVar(value="Observed V2 candidate")
        preset = ttk.Combobox(pi, textvariable=self.preset_var, state="readonly",
                             values=["Observed V2 candidate", "Gentle", "Very gentle", "Custom"])
        preset.grid(row=0, column=1, sticky="ew", padx=6, pady=3)
        preset.bind("<<ComboboxSelected>>", self._apply_preset)

        self.link_dq = tk.BooleanVar(value=True)
        self.vars["link_dq"] = self.link_dq
        ttk.Checkbutton(pi, text="Link d/q gains", variable=self.link_dq,
                        command=self._update_link).grid(row=1, column=0, columnspan=2, sticky="w", padx=6)
        self._entry(pi, 2, "p_q", "Q-axis P")
        self._entry(pi, 3, "i_q", "Q-axis I")
        self._entry(pi, 4, "tf_q_s", "Q current LPF Tf [s]")
        self.d_entries = [
            self._entry(pi, 5, "p_d", "D-axis P"),
            self._entry(pi, 6, "i_d", "D-axis I"),
            self._entry(pi, 7, "tf_d_s", "D current LPF Tf [s]"),
        ]
        for key in ("p_q", "i_q", "tf_q_s"):
            self.vars[key].trace_add("write", lambda *_: self._mirror_q_to_d())
        ttk.Button(pi, text="APPLY CURRENT PI", command=self.apply_pi).grid(
            row=8, column=0, columnspan=2, sticky="ew", padx=6, pady=7)

        voltage = ttk.Labelframe(parent, text="3. Voltage FOC commissioning")
        voltage.grid(row=2, column=0, sticky="ew", pady=4)
        voltage.columnconfigure(1, weight=1)
        self._entry(voltage, 0, "voltage_bench_uq_v", "± bench Uq [V]")
        self._entry(voltage, 1, "voltage_bench_hold_s", "± hold [s]")
        self._entry(voltage, 2, "voltage_bench_zero_s", "Zero interval [s]")
        ttk.Button(voltage, text="RUN +Uq → 0 → −Uq", command=self.start_voltage_bench).grid(
            row=3, column=0, columnspan=2, sticky="ew", padx=6, pady=5)
        self._entry(voltage, 4, "voltage_uq_v", "Timed Uq [V]")
        self._entry(voltage, 5, "voltage_duration_s", "Duration [s]")
        self._entry(voltage, 6, "voltage_slew_v_s", "Voltage slew [V/s]")
        ttk.Button(voltage, text="RUN TIMED VOLTAGE FOC", command=self.start_voltage).grid(
            row=7, column=0, columnspan=2, sticky="ew", padx=6, pady=7)
        ttk.Label(voltage, text="Encoder controls electrical angle; current sensing is measurement-only.",
                  style="Muted.TLabel", wraplength=390).grid(
            row=8, column=0, columnspan=2, sticky="w", padx=6, pady=(0,7))

        current = ttk.Labelframe(parent, text="4. Closed-loop current / effort")
        current.grid(row=3, column=0, sticky="ew", pady=4)
        current.columnconfigure(1, weight=1)
        self._entry(current, 0, "current_bench_a", "± bench Iq [A]")
        self._entry(current, 1, "current_bench_hold_s", "± hold [s]")
        self._entry(current, 2, "current_bench_zero_s", "Zero interval [s]")
        ttk.Button(current, text="RUN +Iq → 0 → −Iq", command=self.start_current_bench).grid(
            row=3, column=0, columnspan=2, sticky="ew", padx=6, pady=5)

        self.effort_var = tk.DoubleVar(value=0.2)
        self.vars["effort"] = self.effort_var
        tk.Scale(current, from_=-1.0, to=1.0, resolution=0.01, orient="horizontal",
                 variable=self.effort_var, bg=BG, fg=TEXT, troughcolor="#34414e",
                 highlightthickness=0).grid(row=4, column=0, columnspan=2, sticky="ew", padx=6)
        self.effort_label = ttk.Label(current, text="effort = +0.20")
        self.effort_label.grid(row=5, column=0, columnspan=2)
        self._entry(current, 6, "iq_limit_a", "User Iq limit [A]")
        self._entry(current, 7, "current_duration_s", "Duration [s]")
        self._entry(current, 8, "current_slew_a_s", "Iq slew [A/s]")
        ttk.Button(current, text="RUN TIMED CURRENT / EFFORT", command=self.start_current).grid(
            row=9, column=0, columnspan=2, sticky="ew", padx=6, pady=7)

        common = ttk.Labelframe(parent, text="5. Common settings")
        common.grid(row=4, column=0, sticky="ew", pady=4)
        common.columnconfigure(1, weight=1)
        self._entry(common, 0, "command_sign", "Command direction sign")
        self._entry(common, 1, "display_angle_sign", "Displayed angle sign")
        self._entry(common, 2, "telemetry_ms", "Slow telemetry period [ms]")
        self._entry(common, 3, "torque_constant_nm_per_a", "Optional Kt [Nm/A]")

    def _build_right(self, parent):
        parent.rowconfigure(1, weight=1)
        parent.columnconfigure(0, weight=1)

        live = ttk.Labelframe(parent, text="Live values")
        live.grid(row=0, column=0, sticky="ew", pady=(0,5))
        self.live_text = tk.Text(live, height=10, bg="#090d12", fg=TEXT,
                                 insertbackground=TEXT, relief="flat", wrap="word")
        self.live_text.pack(fill="both", expand=True, padx=5, pady=5)

        notebook = ttk.Notebook(parent)
        notebook.grid(row=1, column=0, sticky="nsew")
        current_tab = ttk.Frame(notebook)
        command_tab = ttk.Frame(notebook)
        events_tab = ttk.Frame(notebook)
        notebook.add(current_tab, text="DQ current")
        notebook.add(command_tab, text="Command chain")
        notebook.add(events_tab, text="Events")

        self.current_fig = Figure(figsize=(8,5), dpi=100)
        self.current_ax = self.current_fig.add_subplot(111)
        self.current_canvas = FigureCanvasTkAgg(self.current_fig, master=current_tab)
        self.current_canvas.get_tk_widget().pack(fill="both", expand=True)

        self.command_fig = Figure(figsize=(8,5), dpi=100)
        self.command_ax = self.command_fig.add_subplot(111)
        self.command_canvas = FigureCanvasTkAgg(self.command_fig, master=command_tab)
        self.command_canvas.get_tk_widget().pack(fill="both", expand=True)

        self.log_text = tk.Text(events_tab, bg="#090d12", fg=TEXT,
                                insertbackground=TEXT, relief="flat", wrap="none")
        self.log_text.pack(fill="both", expand=True)

    @staticmethod
    def _style_axis(fig, ax, xlabel, ylabel):
        fig.patch.set_facecolor(BG)
        ax.set_facecolor("#0b1016")
        ax.tick_params(colors=TEXT)
        ax.xaxis.label.set_color(TEXT)
        ax.yaxis.label.set_color(TEXT)
        for spine in ax.spines.values():
            spine.set_color(MUTED)
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.2)

    def _load_config(self):
        for key, value in self.cfg.to_dict().items():
            if key == "effort":
                self.effort_var.set(value)
            elif key == "link_dq":
                self.link_dq.set(value)
            elif key in self.vars:
                self.vars[key].set(str(value))
        self._update_link()

    def _read_config(self) -> ToolConfig:
        cfg = ToolConfig(
            voltage_limit_v=float(self.vars["voltage_limit_v"].get()),
            alignment_voltage_v=float(self.vars["alignment_voltage_v"].get()),
            foc_period_us=int(self.vars["foc_period_us"].get()),
            modulation=str(self.vars["modulation"].get()),
            link_dq=bool(self.link_dq.get()),
            p_q=float(self.vars["p_q"].get()),
            i_q=float(self.vars["i_q"].get()),
            tf_q_s=float(self.vars["tf_q_s"].get()),
            p_d=float(self.vars["p_d"].get()),
            i_d=float(self.vars["i_d"].get()),
            tf_d_s=float(self.vars["tf_d_s"].get()),
            voltage_uq_v=float(self.vars["voltage_uq_v"].get()),
            voltage_duration_s=float(self.vars["voltage_duration_s"].get()),
            voltage_slew_v_s=float(self.vars["voltage_slew_v_s"].get()),
            voltage_bench_uq_v=float(self.vars["voltage_bench_uq_v"].get()),
            voltage_bench_hold_s=float(self.vars["voltage_bench_hold_s"].get()),
            voltage_bench_zero_s=float(self.vars["voltage_bench_zero_s"].get()),
            effort=float(self.effort_var.get()),
            iq_limit_a=float(self.vars["iq_limit_a"].get()),
            current_duration_s=float(self.vars["current_duration_s"].get()),
            current_slew_a_s=float(self.vars["current_slew_a_s"].get()),
            current_bench_a=float(self.vars["current_bench_a"].get()),
            current_bench_hold_s=float(self.vars["current_bench_hold_s"].get()),
            current_bench_zero_s=float(self.vars["current_bench_zero_s"].get()),
            command_sign=int(self.vars["command_sign"].get()),
            display_angle_sign=int(self.vars["display_angle_sign"].get()),
            telemetry_ms=int(self.vars["telemetry_ms"].get()),
            torque_constant_nm_per_a=float(self.vars["torque_constant_nm_per_a"].get()),
        )
        cfg.validate()
        return cfg

    def _apply_preset(self, _event=None):
        preset = self.preset_var.get()
        values = {
            "Observed V2 candidate": (10.0, 2.0, 0.002),
            "Gentle": (0.8, 0.3, 0.002),
            "Very gentle": (0.8, 0.1, 0.002),
        }.get(preset)
        if values is None:
            return
        self.vars["p_q"].set(str(values[0]))
        self.vars["i_q"].set(str(values[1]))
        self.vars["tf_q_s"].set(str(values[2]))
        self._mirror_q_to_d()

    def _mirror_q_to_d(self):
        if not self.link_dq.get():
            return
        for source, target in (("p_q","p_d"),("i_q","i_d"),("tf_q_s","tf_d_s")):
            value = self.vars[source].get()
            if self.vars[target].get() != value:
                self.vars[target].set(value)

    def _update_link(self):
        self._mirror_q_to_d()
        state = "disabled" if self.link_dq.get() else "normal"
        for entry in self.d_entries:
            entry.configure(state=state)

    def refresh_ports(self):
        ports = self.client.available_ports()
        self.port_combo["values"] = ports
        if ports and not self.port_combo.get():
            self.port_combo.set(ports[0])

    def connect(self):
        try:
            self.client.connect(self.port_combo.get())
            self.status_var.set("CONNECTED — waiting for board")
            self.logger.event(f"CONNECTED {self.port_combo.get()}")
            self.send("HELLO")
            self.send("STATUS")
        except Exception as exc:
            messagebox.showerror("Connection failed", str(exc))

    def disconnect(self):
        self.running = False
        self.client.disconnect()
        self.status_var.set("DISCONNECTED")
        self.logger.event("DISCONNECTED")

    def send(self, name, on_ack=None, on_done=None, **values):
        cid = self.client.next_id()
        if on_ack:
            self.pending_ack[cid] = on_ack
        if on_done:
            self.pending_done[cid] = on_done
        self.client.send(build_command(cid, name, **values))
        return cid

    def initialize_foc(self):
        try:
            if not self.client.connected:
                raise RuntimeError("Connect first")
            if self.initialized:
                raise RuntimeError("Already initialized; power-cycle to initialize again")
            self.cfg = self._read_config()
            save_config(CONFIG_PATH, self.cfg)
            values = dict(
                voltage_limit_v=self.cfg.voltage_limit_v,
                alignment_voltage_v=self.cfg.alignment_voltage_v,
                foc_period_us=self.cfg.foc_period_us,
                modulation=self.cfg.modulation_code,
                **self.cfg.pi_values(),
            )
            self.send("CONFIG_INIT", on_ack=self._after_init_config, **values)
            self.status_var.set("CONFIGURING")
        except Exception as exc:
            messagebox.showerror("Cannot initialize", str(exc))

    def _after_init_config(self, ok, values):
        if not ok:
            return
        self.send("INIT_FOC", on_done=self._after_init_done)
        self.status_var.set("INITIALIZING — rotor may move")
        self.init_button.state(["disabled"])

    def _after_init_done(self, ok, values):
        self.initialized = ok
        self.status_var.set("READY" if ok else f"INIT FAILED: {values.get('reason')}")
        if not ok:
            self.init_button.state(["!disabled"])

    def apply_pi(self):
        try:
            if not self.initialized:
                raise RuntimeError("Initialize first")
            if self.running:
                raise RuntimeError("Stop the active test first")
            self.cfg = self._read_config()
            save_config(CONFIG_PATH, self.cfg)
            self.send("APPLY_PI", on_done=self._after_pi, **self.cfg.pi_values())
        except Exception as exc:
            messagebox.showerror("Cannot apply PI", str(exc))

    def _after_pi(self, ok, values):
        self.status_var.set("READY" if ok else f"PI APPLY FAILED: {values.get('reason')}")

    def _apply_pi_then(self, callback):
        self.send("APPLY_PI",
                  on_done=lambda ok, values: callback() if ok else self._command_failed(values),
                  **self.cfg.pi_values())

    def _prepare_start(self, test_name):
        if not self.initialized:
            raise RuntimeError("Initialize first")
        if self.running:
            raise RuntimeError("A test is already running")
        self.cfg = self._read_config()
        save_config(CONFIG_PATH, self.cfg)
        config = self.cfg.to_dict()
        config["test_type"] = test_name
        self._reset_series()
        self.samples = []
        self.active_test_name = test_name
        self.logger.start_test(config)

    def start_voltage(self):
        try:
            self._prepare_start("VOLTAGE_TIMED")
            self.send("RUN_VOLTAGE", on_done=self._after_run_done,
                      uq_v=self.cfg.voltage_uq_v,
                      duration_ms=int(round(self.cfg.voltage_duration_s*1000)),
                      slew_v_s=self.cfg.voltage_slew_v_s,
                      **self.cfg.common_values())
            self.running = True
        except Exception as exc:
            messagebox.showerror("Cannot start voltage test", str(exc))

    def start_voltage_bench(self):
        try:
            self._prepare_start("VOLTAGE_BENCH")
            self.send("RUN_VOLTAGE_BENCH", on_done=self._after_run_done,
                      uq_v=self.cfg.voltage_bench_uq_v,
                      hold_ms=int(round(self.cfg.voltage_bench_hold_s*1000)),
                      zero_ms=int(round(self.cfg.voltage_bench_zero_s*1000)),
                      slew_v_s=self.cfg.voltage_slew_v_s,
                      **self.cfg.common_values())
            self.running = True
        except Exception as exc:
            messagebox.showerror("Cannot start voltage bench", str(exc))

    def start_current(self):
        try:
            self._prepare_start("CURRENT_EFFORT")
            self._apply_pi_then(self._start_current_after_pi)
        except Exception as exc:
            messagebox.showerror("Cannot start current test", str(exc))

    def _start_current_after_pi(self):
        self.send("RUN_CURRENT", on_done=self._after_run_done,
                  effort=self.cfg.effort,
                  iq_limit_a=self.cfg.iq_limit_a,
                  duration_ms=int(round(self.cfg.current_duration_s*1000)),
                  slew_a_s=self.cfg.current_slew_a_s,
                  **self.cfg.common_values())
        self.running = True

    def start_current_bench(self):
        try:
            self._prepare_start("CURRENT_BENCH")
            self._apply_pi_then(self._start_current_bench_after_pi)
        except Exception as exc:
            messagebox.showerror("Cannot start current bench", str(exc))

    def _start_current_bench_after_pi(self):
        self.send("RUN_CURRENT_BENCH", on_done=self._after_run_done,
                  current_a=self.cfg.current_bench_a,
                  hold_ms=int(round(self.cfg.current_bench_hold_s*1000)),
                  zero_ms=int(round(self.cfg.current_bench_zero_s*1000)),
                  slew_a_s=self.cfg.current_slew_a_s,
                  **self.cfg.common_values())
        self.running = True

    def _command_failed(self, values):
        self.running = False
        self.status_var.set(f"COMMAND FAILED: {values.get('reason')}")

    def stop(self):
        if self.client.connected:
            try:
                self.send("STOP")
                self.status_var.set("STOP REQUESTED")
            except Exception:
                pass

    def _pump_serial(self):
        while True:
            try:
                line = self.rx.get_nowait()
            except queue.Empty:
                break
            self._handle_line(line)
        self.after(20, self._pump_serial)

    def _handle_line(self, line):
        stamp = time.strftime("%H:%M:%S")
        self.log_text.insert("end", f"{stamp} {line}\n")
        self.log_text.see("end")
        self.logger.event(line)

        parsed = parse_line(line)
        if parsed is None:
            return
        values = parsed.values

        if parsed.tag == "ACK":
            callback = self.pending_ack.pop(int(values.get("id",0)), None)
            if callback:
                callback(True, values)
        elif parsed.tag == "NACK":
            cid = int(values.get("id",0))
            callback = self.pending_ack.pop(cid, None)
            done = self.pending_done.pop(cid, None)
            if callback:
                callback(False, values)
            if done:
                done(False, values)
            self.running = False
            messagebox.showerror("Board rejected command",
                                 f"{values.get('name')}: {values.get('reason')}")
        elif parsed.tag == "HELLO":
            self.status_var.set("CONNECTED — PREINIT")
        elif parsed.tag == "STATUS":
            self.initialized = bool(int(values.get("initialized",0)))
            self.status_var.set(str(values.get("state","STATUS")))
        elif parsed.tag == "ALIGNMENT":
            self.live_text.delete("1.0","end")
            self.live_text.insert("end",
                f"Alignment complete\nSensor direction: {values.get('sensor_direction')}\n"
                f"Electrical zero: {values.get('zero_el_rad')} rad\n"
                f"Current pins: {values.get('pin_a')} / {values.get('pin_b')} / {values.get('pin_c')}\n"
                f"Current gains: {values.get('gain_a')} / {values.get('gain_b')} / {values.get('gain_c')}\n")
        elif parsed.tag == "SAMPLE":
            self._handle_sample(dict(values))
        elif parsed.tag == "DONE":
            callback = self.pending_done.pop(int(values.get("id",0)), None)
            ok = str(values.get("result")) in {"PASS","COMPLETE"}
            if callback:
                callback(ok, values)

    def _handle_sample(self, sample):
        kt = self.cfg.torque_constant_nm_per_a
        sample["estimated_torque_nm"] = kt*float(sample.get("iq_user_a",0.0)) if kt > 0 else 0.0
        self.samples.append(sample)
        self.logger.write_sample(sample)

        t = float(sample.get("elapsed_ms",0.0))/1000.0
        self.t.append(t)
        self.command_requested.append(float(sample.get("command_requested_user",0.0)))
        self.command_applied.append(float(sample.get("command_applied_user",0.0)))
        self.motor_target.append(float(sample.get("motor_target_user",0.0)))
        self.current_sp.append(float(sample.get("current_sp_user",0.0)))
        iq_target = sample.get("iq_target_user_a", float("nan"))
        try:
            iq_target = float(iq_target)
        except Exception:
            iq_target = float("nan")
        self.iq_target.append(iq_target)
        self.iq.append(float(sample.get("iq_user_a",0.0)))
        self.id_current.append(float(sample.get("id_a",0.0)))

        unit = sample.get("command_unit","-")
        text = (
            f"Mode / test / phase: {sample.get('mode')} / {sample.get('test')} / {sample.get('bench_phase')}\n"
            f"Command requested / applied: {float(sample.get('command_requested_user',0)):+.4f} / "
            f"{float(sample.get('command_applied_user',0)):+.4f} {unit}\n"
            f"motor.target / current_sp: {float(sample.get('motor_target_user',0)):+.4f} / "
            f"{float(sample.get('current_sp_user',0)):+.4f} {unit}\n"
            f"Iq target: {sample.get('iq_target_user_a')} A\n"
            f"Measured Iq / Id: {float(sample.get('iq_user_a',0)):+.4f} / "
            f"{float(sample.get('id_a',0)):+.4f} A\n"
            f"DQ magnitude: {float(sample.get('dq_mag_a',0)):.4f} A\n"
            f"Angle / velocity: {float(sample.get('angle_user_rad',0)):+.4f} rad / "
            f"{float(sample.get('velocity_user_rad_s',0)):+.4f} rad/s\n"
            f"Uq / Ud: {float(sample.get('uq_v',0)):+.3f} / {float(sample.get('ud_v',0)):+.3f} V\n"
            f"FOC task: {float(sample.get('actual_loop_hz',0)):.1f} Hz "
            f"({float(sample.get('actual_period_us',0)):.1f} µs)\n"
            f"SimpleFOC period: {float(sample.get('simplefoc_period_us',0)):.1f} µs\n"
            f"Missed ticks: {int(sample.get('missed_ticks',0))}\n"
        )
        self.live_text.delete("1.0","end")
        self.live_text.insert("end", text)

    def _after_run_done(self, ok, values):
        self.running = False
        summary = dict(values)
        summary["completed_normally"] = bool(ok)
        folder = self.logger.finish_test(summary)
        if folder:
            self._save_plots(folder)
        self.status_var.set(f"{self.active_test_name} {values.get('result')}: {values.get('reason')}")
        messagebox.showinfo("Test finished",
                            f"Result: {values.get('result')}\nReason: {values.get('reason')}\n"
                            f"Mean Iq / Id: {values.get('mean_iq_user_a')} / {values.get('mean_id_a')} A\n"
                            f"+ phase Iq / Id: {values.get('plus_mean_iq_a')} / {values.get('plus_mean_id_a')} A\n"
                            f"− phase Iq / Id: {values.get('minus_mean_iq_a')} / {values.get('minus_mean_id_a')} A\n"
                            f"Log folder: {folder}")

    def _periodic(self):
        self.effort_label.configure(text=f"effort = {self.effort_var.get():+.2f}")
        if self.link_dq.get():
            self._mirror_q_to_d()
        if time.time() - self.last_plot > 0.15:
            self._redraw()
            self.last_plot = time.time()
        self.after(75, self._periodic)

    def _redraw(self):
        if not self.t:
            return

        self.current_ax.clear()
        self._style_axis(self.current_fig, self.current_ax, "Time [s]", "Current [A]")
        if any(x == x for x in self.iq_target):
            self.current_ax.plot(self.t, self.iq_target, label="Iq target")
        self.current_ax.plot(self.t, self.iq, label="Iq measured")
        self.current_ax.plot(self.t, self.id_current, label="Id")
        self.current_ax.axhline(HARD_CURRENT_CEILING_A, linestyle="--", alpha=0.35)
        self.current_ax.axhline(-HARD_CURRENT_CEILING_A, linestyle="--", alpha=0.35)
        self.current_ax.legend(facecolor=PANEL, labelcolor=TEXT)
        self.current_fig.tight_layout()
        self.current_canvas.draw_idle()

        self.command_ax.clear()
        unit = "V or A"
        self._style_axis(self.command_fig, self.command_ax, "Time [s]", unit)
        self.command_ax.plot(self.t, self.command_requested, label="Requested")
        self.command_ax.plot(self.t, self.command_applied, label="After slew")
        self.command_ax.plot(self.t, self.motor_target, label="motor.target")
        self.command_ax.plot(self.t, self.current_sp, label="current_sp")
        self.command_ax.legend(facecolor=PANEL, labelcolor=TEXT)
        self.command_fig.tight_layout()
        self.command_canvas.draw_idle()

    def _save_plots(self, folder):
        try:
            self._redraw()
            self.current_fig.savefig(folder/"dq_current_plot.png", dpi=150)
            self.command_fig.savefig(folder/"command_chain_plot.png", dpi=150)
        except Exception as exc:
            self.logger.event(f"PLOT_SAVE_ERROR {exc}")

    def _reset_series(self):
        for series in (self.t, self.command_requested, self.command_applied,
                       self.motor_target, self.current_sp, self.iq_target,
                       self.iq, self.id_current):
            series.clear()

    def close(self):
        try:
            if self.client.connected:
                self.send("STOP")
                time.sleep(0.05)
        except Exception:
            pass
        self.logger.close_test()
        self.client.disconnect()
        self.destroy()

if __name__ == "__main__":
    DualModeApp().mainloop()
