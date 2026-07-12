#!/usr/bin/env python3
"""
BLDC Simple Bench GUI

Minimal serial GUI for Arduino UNO R4 + SimpleFOC Mini + DFRobot 4015 BLDC.
No autotuning. No hidden sweeps. No CSV dependency. Designed for oscilloscope bench work.

Required:
  pip install pyserial matplotlib
"""

from __future__ import annotations

import ctypes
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

APP_TITLE = "BLDC Simple Bench Test Suite v1.14 — Position PID M"
DEFAULT_BAUD = 115200
PLOT_BG = "#000000"
PLOT_FG = "#ffffff"
PLOT_MUTED = "#e6e6e6"
PLOT_COLORS = ["#4dabf7", "#ff922b", "#69db7c", "#f06595", "#b197fc", "#ffd43b", "#66d9e8"]

def run_color(run_id: int) -> str:
    if run_id <= 0:
        return PLOT_COLORS[0]
    return PLOT_COLORS[(run_id - 1) % len(PLOT_COLORS)]

PLOT_CHANNELS = [
    ("angle_rad", "angle [rad]"),
    ("delta_rad", "Δθ [rad]"),
    ("velocity_rad_s", "speed [rad/s]"),
    ("q_cmd_v", "q cmd [V]"),
    ("error_rad", "err [rad]"),
    ("progress_pct", "progress [%]"),
    ("nFT", "nFT [OK=1]"),
]
DEFAULT_PLOT_KEYS = {"delta_rad", "velocity_rad_s", "q_cmd_v", "nFT"}

# Human log is event-based by default. Continuous telemetry lines still feed plots/status,
# but they are hidden from the console unless Raw serial stream is enabled.
QUIET_TELEMETRY_TAGS = {"V_LOG", "M_LOG", "SPEED_LOG", "MOVE_LOG", "SPEED_LOG_HEADER", "MOVE_LOG_HEADER"}
EVENT_LOG_TAGS = {
    "READY", "SUPPLY_SET", "INIT_BEGIN", "AFTER_SENSOR_INIT", "AFTER_MOTOR_INIT", "AFTER_INIT_FOC",
    "INIT_DONE", "INIT_END", "INIT_BLOCKED", "STOPPED", "MOTOR_DISABLED", "MOTOR_IDLE", "FAULT", "RESET_DONE", "ABORT",
    "V_BEGIN", "V_RESULT", "V_ABORT", "VB_BEGIN", "VB_DONE",
    "SPEED_BEGIN", "SPEED_RESULT", "SPEED_ABORT", "SPEED_FAULT",
    "M_SETTINGS_SET", "M_BEGIN", "M_RESULT", "M_ABORT",
    "MOVE_BEGIN", "MOVE_RESULT", "MOVE_ABORT",
    "ERR", "HOST_STOP_RX", "SENSOR", "HEARTBEAT", "HEARTBEAT_SET", "HELP_BEGIN", "HELP_END",
    "EFFORT_LIMIT_SET", "GAINS_SET", "PID_GAINS_SET", "DEADBAND_SET", "SLEW_SET", "CONTROL_SIGN_SET",
}


@dataclass
class ParsedLine:
    tag: str
    values: dict[str, float | str]
    raw: str


def parse_line(line: str) -> ParsedLine | None:
    line = line.strip()
    if not line:
        return None
    parts = line.split(",")
    tag = parts[0].strip()
    values: dict[str, float | str] = {}
    for part in parts[1:]:
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        key = key.strip()
        value = value.strip()
        try:
            values[key] = float(value)
        except ValueError:
            values[key] = value
    return ParsedLine(tag=tag, values=values, raw=line)


class SerialClient:
    def __init__(self, rx_queue: queue.Queue[bytes], status_queue: queue.Queue[str]):
        self.rx_queue = rx_queue
        self.status_queue = status_queue
        self.ser = None
        self.thread: threading.Thread | None = None
        self.stop_event = threading.Event()
        self.rx_bytes = 0
        self.tx_bytes = 0

    def connected(self) -> bool:
        return self.ser is not None and getattr(self.ser, "is_open", False)

    def connect(self, port: str, baud: int) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed. Run: pip install pyserial")
        self.disconnect()
        self.rx_bytes = 0
        self.tx_bytes = 0
        self.stop_event.clear()
        self.ser = serial.Serial(port=port, baudrate=baud, timeout=0, write_timeout=1)
        try:
            # Most Arduino USB CDC stacks reset on DTR. Do it explicitly and then wait.
            self.ser.setDTR(False)
            time.sleep(0.10)
            self.ser.reset_input_buffer()
            self.ser.setDTR(True)
        except Exception:
            pass
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()
        self.status_queue.put(f"Connected to {port} @ {baud}")

    def disconnect(self) -> None:
        self.stop_event.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=0.4)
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
                    self.rx_queue.put(data)
                else:
                    time.sleep(0.01)
            except Exception as exc:
                self.status_queue.put(f"Serial read error: {exc}")
                break

    def send_line(self, line: str) -> None:
        if not self.connected():
            raise RuntimeError("Not connected")
        data = (line.strip() + "\n").encode("ascii", errors="replace")
        assert self.ser is not None
        self.ser.write(data)
        try:
            self.ser.flush()
        except Exception:
            pass
        self.tx_bytes += len(data)


class PlotWindow(tk.Toplevel):
    def __init__(self, app: "BenchGui"):
        super().__init__(app)
        self.app = app
        self.title("BLDC live plots")
        self.geometry("1000x760")
        self.minsize(780, 520)
        self.configure(bg=PLOT_BG)
        self.protocol("WM_DELETE_WINDOW", self.destroy)
        self.after(120, lambda: self._force_windows_dark_titlebar())

        try:
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk  # type: ignore
            from matplotlib.figure import Figure  # type: ignore
        except Exception as exc:
            messagebox.showerror("Matplotlib missing", f"Install matplotlib first:\n\npip install matplotlib\n\n{exc}")
            self.destroy()
            return

        class BenchNavigationToolbar(NavigationToolbar2Tk):
            # Keep only the tools that matter on the bench. Back/forward history and
            # subplot-configuration sliders are removed because they confuse the plot state.
            toolitems = tuple(
                item for item in NavigationToolbar2Tk.toolitems
                if item[0] in {"Home", "Pan", "Zoom", "Save"}
            )

        self.FigureCanvasTkAgg = FigureCanvasTkAgg
        self.NavigationToolbar2Tk = BenchNavigationToolbar
        self.grid_alpha_var = tk.DoubleVar(value=0.16)
        self.plot_mode_var = tk.StringVar(value="timeline")
        self.figure = Figure(figsize=(9, 6), dpi=100, facecolor=PLOT_BG)
        self.canvas = FigureCanvasTkAgg(self.figure, master=self)
        self.canvas.get_tk_widget().configure(bg=PLOT_BG, highlightbackground=PLOT_BG, highlightcolor=PLOT_BG, highlightthickness=0, bd=0)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self.toolbar = self.NavigationToolbar2Tk(self.canvas, self)
        self.toolbar.update()
        self._style_toolbar_dark()

        bar = tk.Frame(self, bg=PLOT_BG, bd=0, highlightthickness=0)
        bar.pack(fill="x", padx=8, pady=6)
        self._plot_bar_button(bar, "Update plots", self.redraw).pack(side="left", padx=4)
        self._plot_bar_button(bar, "Clear plot data", self.app.clear_plot_data).pack(side="left", padx=4)
        tk.Label(bar, text="Grid opacity", bg=PLOT_BG, fg=PLOT_FG, font=("Segoe UI", 8)).pack(side="left", padx=(16, 4))
        self.grid_alpha_scale = tk.Scale(
            bar, from_=0.00, to=0.40, resolution=0.02, orient="horizontal",
            variable=self.grid_alpha_var, command=lambda _value: self.redraw(),
            bg=PLOT_BG, fg=PLOT_FG, troughcolor="#1a1a1a", activebackground="#ffffff",
            highlightthickness=0, borderwidth=0, length=130, showvalue=True,
            sliderrelief="flat", font=("Segoe UI", 7),
        )
        self.grid_alpha_scale.pack(side="left", padx=(0, 10))
        tk.Label(bar, text="Time", bg=PLOT_BG, fg=PLOT_FG, font=("Segoe UI", 8)).pack(side="left", padx=(8, 3))
        for text, value in [("Timeline", "timeline"), ("Overlay", "overlay")]:
            rb = tk.Radiobutton(
                bar, text=text, value=value, variable=self.plot_mode_var,
                command=self.redraw, bg=PLOT_BG, fg=PLOT_FG,
                activebackground=PLOT_BG, activeforeground=PLOT_FG,
                selectcolor=PLOT_BG, highlightthickness=0,
                font=("Segoe UI", 8)
            )
            rb.pack(side="left", padx=2)
        tk.Label(bar, text="Channels are selected in the main GUI.", bg=PLOT_BG, fg=PLOT_FG, font=("Segoe UI", 8)).pack(side="left", padx=12)
        self.redraw()

    def _plot_bar_button(self, parent, text: str, command) -> tk.Button:
        return tk.Button(
            parent, text=text, command=command,
            bg=PLOT_BG, fg=PLOT_FG, activebackground="#111111", activeforeground=PLOT_FG,
            highlightbackground=PLOT_BG, highlightcolor=PLOT_BG,
            relief="solid", bd=1, padx=8, pady=4, font=("Segoe UI", 8), cursor="hand2",
        )

    def _force_windows_dark_titlebar(self) -> None:
        """Best-effort: make the Windows plot-window title bar black/white when DWM supports it."""
        if sys.platform != "win32":
            return
        try:
            hwnd = self.winfo_id()
            value = ctypes.c_int(1)
            # 20 is DWMWA_USE_IMMERSIVE_DARK_MODE on current Windows 10/11; 19 is older fallback.
            for attr in (20, 19):
                try:
                    ctypes.windll.dwmapi.DwmSetWindowAttribute(hwnd, attr, ctypes.byref(value), ctypes.sizeof(value))
                except Exception:
                    pass
            # Windows 11: DWMWA_CAPTION_COLOR=35, DWMWA_TEXT_COLOR=36. COLORREF is 0x00BBGGRR.
            black = ctypes.c_int(0x00000000)
            white = ctypes.c_int(0x00FFFFFF)
            for attr, color in ((35, black), (36, white)):
                try:
                    ctypes.windll.dwmapi.DwmSetWindowAttribute(hwnd, attr, ctypes.byref(color), ctypes.sizeof(color))
                except Exception:
                    pass
        except Exception:
            pass

    def _style_toolbar_dark(self) -> None:
        """Make the Matplotlib toolbar pure black with white foreground/icons."""
        try:
            self.toolbar.configure(background=PLOT_BG, borderwidth=0, highlightthickness=0)
            for child in self.toolbar.winfo_children():
                try:
                    child.configure(
                        background=PLOT_BG, foreground=PLOT_FG,
                        activebackground="#111111", activeforeground=PLOT_FG,
                        highlightbackground=PLOT_BG, highlightcolor=PLOT_BG,
                        borderwidth=0, relief="flat",
                    )
                except Exception:
                    try:
                        child.configure(background=PLOT_BG)
                    except Exception:
                        pass
                try:
                    child.configure(selectcolor=PLOT_BG)
                except Exception:
                    pass
                # Matplotlib creates alternate icon images based on button foreground/background.
                # Re-run image assignment after forcing black/white, otherwise Tk can keep black icons.
                try:
                    if getattr(child, "_image_file", None) is not None:
                        self.toolbar._set_image_for_button(child)
                except Exception:
                    pass
            try:
                self.toolbar._message_label.configure(background=PLOT_BG, foreground=PLOT_FG)
            except Exception:
                pass
        except Exception:
            pass

    def _style_axis_dark(self, ax, *, label_size: int = 7) -> None:
        ax.set_facecolor(PLOT_BG)
        ax.tick_params(axis="both", colors=PLOT_FG, labelsize=7, width=0.8, length=3)
        ax.xaxis.label.set_color(PLOT_FG)
        ax.yaxis.label.set_color(PLOT_FG)
        ax.xaxis.label.set_size(8)
        ax.yaxis.label.set_size(label_size)
        ax.yaxis.labelpad = 4
        ax.title.set_color(PLOT_FG)
        for spine in ax.spines.values():
            spine.set_color(PLOT_FG)
            spine.set_linewidth(0.8)
            spine.set_alpha(0.95)
        alpha = max(0.0, min(0.40, float(self.grid_alpha_var.get())))
        try:
            from matplotlib.ticker import AutoMinorLocator  # type: ignore
            ax.xaxis.set_minor_locator(AutoMinorLocator())
            ax.yaxis.set_minor_locator(AutoMinorLocator())
        except Exception:
            pass
        ax.grid(True, which="major", color=PLOT_FG, alpha=alpha, linewidth=0.55)
        ax.grid(True, which="minor", color=PLOT_FG, alpha=alpha * 0.45, linewidth=0.35)
        ax.tick_params(axis="both", which="minor", colors=PLOT_FG, width=0.5, length=2)

    def _rows_for_key(self, samples: list[dict[str, float]], key: str) -> list[dict[str, float]]:
        rows = [row for row in samples if key in row]
        rows.sort(key=lambda row: row.get("x_s", 0.0))
        return rows

    def _run_time_offsets(self, samples: list[dict[str, float]]) -> dict[int, float]:
        offsets: dict[int, float] = {}
        if self.plot_mode_var.get() == "overlay":
            return offsets
        runs = sorted({int(row.get("run", 0.0)) for row in samples if row.get("run", 0.0) > 0})
        cursor = 0.0
        gap_s = 0.20
        for run in runs:
            offsets[run] = cursor
            local_x = [float(row.get("x_s", 0.0)) for row in samples if int(row.get("run", 0.0)) == run]
            if local_x:
                cursor += max(local_x) + gap_s
        return offsets

    def _plot_key_segments(self, ax, samples: list[dict[str, float]], key: str, offsets: dict[int, float]) -> None:
        # Do not connect different firmware runs with a long diagonal line.
        # Use stable run colors across all subplots.
        segments: dict[int, list[dict[str, float]]] = {}
        for row in samples:
            if key not in row:
                continue
            run = int(row.get("run", 0.0))
            segments.setdefault(run, []).append(row)
        for run, rows in sorted(segments.items()):
            rows.sort(key=lambda row: row.get("x_s", 0.0))
            x = [float(row.get("x_s", 0.0)) + offsets.get(run, 0.0) for row in rows]
            y = [float(row[key]) for row in rows]
            if not x:
                continue
            color = run_color(run)
            if key == "nFT":
                ax.step(x, y, where="post", linewidth=1.25, color=color)
            else:
                ax.plot(x, y, linewidth=1.25, color=color)

    def redraw(self) -> None:
        samples = list(self.app.samples)
        selected_keys = [key for key, _label in PLOT_CHANNELS if self.app.plot_vars[key].get()]
        # Empty selected channels create dead plot area and visual noise. Show only
        # channels that actually have data in the current plot buffer.
        keys = [key for key in selected_keys if any(key in row for row in samples)]
        self.figure.clear()
        self.figure.set_facecolor(PLOT_BG)
        self.figure.patch.set_facecolor(PLOT_BG)
        self.figure.patch.set_alpha(1.0)

        if not selected_keys:
            ax = self.figure.add_subplot(111)
            self._style_axis_dark(ax)
            ax.text(0.5, 0.5, "No channels selected", ha="center", va="center", color=PLOT_FG)
            self.figure.subplots_adjust(left=0.08, right=0.985, top=0.96, bottom=0.10)
            self.canvas.draw_idle()
            return

        if not samples or not keys:
            ax = self.figure.add_subplot(111)
            self._style_axis_dark(ax)
            msg = "No plot data yet" if not samples else "No selected channels have data yet"
            ax.text(0.5, 0.5, msg, ha="center", va="center", color=PLOT_FG)
            self.figure.subplots_adjust(left=0.08, right=0.985, top=0.96, bottom=0.10)
            self.canvas.draw_idle()
            return

        n = len(keys)
        label_map = dict(PLOT_CHANNELS)
        label_size = 7 if n <= 5 else 6
        first_ax = None
        axes = []

        offsets = self._run_time_offsets(samples)
        x_label = "timeline [s]" if self.plot_mode_var.get() == "timeline" else "time from run start [s]"

        for idx, key in enumerate(keys, start=1):
            if first_ax is None:
                ax = self.figure.add_subplot(n, 1, idx)
                first_ax = ax
            else:
                ax = self.figure.add_subplot(n, 1, idx, sharex=first_ax)
            axes.append(ax)
            self._style_axis_dark(ax, label_size=label_size)
            self._plot_key_segments(ax, samples, key, offsets)
            ax.set_ylabel(label_map.get(key, key), rotation=90, fontsize=label_size)
            if idx < n:
                ax.set_xlabel("")
                ax.tick_params(labelbottom=False)
            else:
                ax.set_xlabel(x_label, fontsize=8)

        # Matplotlib shared-x links pan/zoom across all subplots. Keep manual spacing
        # so short y labels and tick labels do not collide on smaller screens.
        bottom = 0.09 if n <= 4 else 0.075
        top = 0.985
        hspace = 0.30 if n <= 4 else 0.42
        self.figure.subplots_adjust(left=0.075, right=0.985, top=top, bottom=bottom, hspace=hspace)
        self.canvas.draw_idle()


class BenchGui(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title(APP_TITLE)
        self.geometry("1180x760")
        self.minsize(980, 620)

        self.bg = "#0b1117"
        self.panel = "#111923"
        self.card = "#162231"
        self.field = "#0e1621"
        self.fg = "#edf2f7"
        self.muted = "#aeb9c6"
        self.green = "#2f9e44"
        self.red = "#c92a2a"
        self.blue = "#1c7ed6"
        self.orange = "#e67700"
        self.configure(bg=self.bg)

        self.rx_queue: queue.Queue[bytes] = queue.Queue()
        self.status_queue: queue.Queue[str] = queue.Queue()
        self.serial = SerialClient(self.rx_queue, self.status_queue)
        self.decode_buffer = ""
        self.raw_log_lines: list[str] = []
        self.parsed_lines: list[ParsedLine] = []
        self.samples: list[dict[str, float]] = []
        self.speed_header: list[str] | None = None
        self.move_header: list[str] | None = None
        self.current_motion_run_id = 0
        self.current_motion_kind = ""
        self.first_plot_t_ms: float | None = None
        self.last_plot_t_ms: float | None = None
        self.plot_window: PlotWindow | None = None
        self.fault_active = False
        self.init_sent = False
        self.init_done = False
        self.last_status_time = 0.0
        self.pending_status_log_count = 0
        self.in_help_block = False
        self.log_raw_stream = tk.BooleanVar(value=False)

        self._style()
        self._build()
        self.refresh_ports()
        self.after(30, self.poll_queues)
        self.after(500, self.refresh_buttons)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    def _style(self) -> None:
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure("TFrame", background=self.bg)
        style.configure("Panel.TFrame", background=self.panel)
        style.configure("Card.TFrame", background=self.card)
        style.configure("TLabel", background=self.bg, foreground=self.fg, font=("Segoe UI", 9))
        style.configure("Muted.TLabel", background=self.bg, foreground=self.muted, font=("Segoe UI", 8))
        style.configure("Panel.TLabel", background=self.panel, foreground=self.fg, font=("Segoe UI", 9))
        style.configure("Card.TLabel", background=self.card, foreground=self.fg, font=("Segoe UI", 9))
        style.configure("TButton", padding=(8, 5), background="#202a36", foreground=self.fg, font=("Segoe UI", 9))
        style.configure("TCheckbutton", background=self.bg, foreground=self.fg)
        style.configure("TLabelframe", background=self.bg, foreground=self.fg)
        style.configure("TLabelframe.Label", background=self.bg, foreground=self.fg, font=("Segoe UI", 10, "bold"))

    def colored_button(self, parent, text: str, command, color: str) -> tk.Button:
        return tk.Button(
            parent, text=text, command=command, bg=color, fg="white",
            activebackground=color, activeforeground="white", relief="flat",
            padx=10, pady=7, font=("Segoe UI", 9, "bold"), cursor="hand2"
        )

    def entry(self, parent, var: tk.StringVar, width: int = 8) -> tk.Entry:
        return tk.Entry(parent, textvariable=var, width=width, bg=self.field, fg=self.fg,
                        insertbackground=self.fg, relief="solid", bd=1, font=("Consolas", 10))

    def _build(self) -> None:
        self.columnconfigure(0, weight=1)
        self.rowconfigure(0, weight=1)
        root = ttk.Frame(self)
        root.grid(row=0, column=0, sticky="nsew", padx=8, pady=8)
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)

        self._build_top(root)

        paned = ttk.PanedWindow(root, orient=tk.HORIZONTAL)
        paned.grid(row=1, column=0, sticky="nsew", pady=(8, 0))

        left = ttk.Frame(paned)
        right = ttk.Frame(paned)
        paned.add(left, weight=0)
        paned.add(right, weight=1)
        left.columnconfigure(0, weight=1)
        right.columnconfigure(0, weight=1)
        right.rowconfigure(0, weight=1)
        self._build_controls(left)
        self._build_console(right)

    def _build_top(self, parent) -> None:
        bar = ttk.Frame(parent, style="Panel.TFrame")
        bar.grid(row=0, column=0, sticky="ew")
        bar.columnconfigure(10, weight=1)

        ttk.Label(bar, text="Port:", style="Panel.TLabel").grid(row=0, column=0, padx=(8, 4), pady=7)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(bar, textvariable=self.port_var, width=13, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=4, pady=7)
        ttk.Button(bar, text="Refresh", command=self.refresh_ports).grid(row=0, column=2, padx=4, pady=7)

        ttk.Label(bar, text="Baud:", style="Panel.TLabel").grid(row=0, column=3, padx=(12, 4), pady=7)
        self.baud_var = tk.StringVar(value=str(DEFAULT_BAUD))
        self.entry(bar, self.baud_var, 8).grid(row=0, column=4, padx=4, pady=7)

        self.connect_btn = self.colored_button(bar, "Connect", self.toggle_connect, self.green)
        self.connect_btn.grid(row=0, column=5, padx=5, pady=7)

        self.conn_dot = tk.Label(bar, text="●", bg=self.panel, fg=self.red, font=("Segoe UI", 13, "bold"))
        self.conn_dot.grid(row=0, column=6, padx=(12, 2), pady=7)
        self.conn_label = ttk.Label(bar, text="Disconnected", style="Panel.TLabel")
        self.conn_label.grid(row=0, column=7, padx=(2, 12), pady=7)

        self.nft_label = tk.Label(bar, text="nFT UNKNOWN", bg="#495057", fg="white", padx=12, pady=5, font=("Segoe UI", 9, "bold"))
        self.nft_label.grid(row=0, column=8, padx=5, pady=7)
        self.nrt_btn = self.colored_button(bar, "nRT OK", self.reset_fault, self.green)
        self.nrt_btn.grid(row=0, column=9, padx=5, pady=7)

        self.byte_label = ttk.Label(bar, text="RX 0 / TX 0", style="Panel.TLabel")
        self.byte_label.grid(row=0, column=11, sticky="e", padx=8, pady=7)

    def _build_controls(self, parent) -> None:
        body = ttk.Frame(parent)
        body.grid(row=0, column=0, sticky="nsew")
        body.columnconfigure(0, weight=1)

        self.supply_v = tk.StringVar(value="12.0")
        self.vbench_duration = tk.StringVar(value="0.50")
        self.vbench_q = tk.StringVar(value="0.60")
        self.v_dir = tk.StringVar(value="1")
        self.v_duration = tk.StringVar(value="0.50")
        self.v_q = tk.StringVar(value="0.60")
        self.m_target = tk.StringVar(value="2.0")
        self.m_duration = tk.StringVar(value="8.0")
        self.m_qmax = tk.StringVar(value="0.60")
        self.m_kp = tk.StringVar(value="0.30")
        self.m_ki = tk.StringVar(value="0.00")
        self.m_kd = tk.StringVar(value="0.00")
        self.m_ilimit = tk.StringVar(value="0.00")
        self.m_dtau = tk.StringVar(value="0.03")
        self.m_deadband = tk.StringVar(value="0.015")
        self.m_slew = tk.StringVar(value="6.0")
        self.control_sign = tk.StringVar(value="1")

        row = 0
        row = self._safety_card(body, row)
        row = self._vbench_card(body, row)
        row = self._manual_v_card(body, row)
        row = self._m_card(body, row)
        row = self._plot_card(body, row)

    def _section(self, parent, title: str, row: int) -> ttk.LabelFrame:
        box = ttk.LabelFrame(parent, text=title)
        box.grid(row=row, column=0, sticky="ew", padx=4, pady=6)
        for c in range(4):
            box.columnconfigure(c, weight=1)
        return box

    def _safety_card(self, parent, row: int) -> int:
        box = self._section(parent, "1. Connect / init / stop", row)
        ttk.Label(box, text="Supply V", style="Card.TLabel").grid(row=0, column=0, sticky="w", padx=6, pady=4)
        ttk.Combobox(box, textvariable=self.supply_v, values=["12.0", "24.0"], width=8).grid(row=0, column=1, sticky="ew", padx=6, pady=4)
        self.init_btn = self.colored_button(box, "Init motor", self.init_motor, self.blue)
        self.init_btn.grid(row=0, column=2, sticky="ew", padx=6, pady=4)
        self.stop_btn = self.colored_button(box, "STOP / output off", self.stop_motor, self.red)
        self.stop_btn.grid(row=0, column=3, sticky="ew", padx=6, pady=4)
        self.init_state = ttk.Label(box, text="Init: not confirmed", style="Muted.TLabel")
        self.init_state.grid(row=1, column=0, columnspan=4, sticky="w", padx=6, pady=(0, 4))
        return row + 1

    def _vbench_card(self, parent, row: int) -> int:
        box = self._section(parent, "2. V benchtest: automatic +V then -V", row)
        ttk.Label(box, text="Duration [s]").grid(row=0, column=0, sticky="w", padx=6, pady=4)
        self.entry(box, self.vbench_duration).grid(row=0, column=1, sticky="ew", padx=6, pady=4)
        ttk.Label(box, text="q voltage [V]").grid(row=1, column=0, sticky="w", padx=6, pady=4)
        self.entry(box, self.vbench_q).grid(row=1, column=1, sticky="ew", padx=6, pady=4)
        self.colored_button(box, "Run V benchtest", self.run_vbench, self.green).grid(row=0, column=2, rowspan=2, columnspan=2, sticky="nsew", padx=6, pady=4)
        return row + 1

    def _manual_v_card(self, parent, row: int) -> int:
        box = self._section(parent, "3. Manual V test", row)
        ttk.Label(box, text="Direction").grid(row=0, column=0, sticky="w", padx=6, pady=4)
        ttk.Combobox(box, textvariable=self.v_dir, values=["1", "-1"], width=6, state="readonly").grid(row=0, column=1, sticky="ew", padx=6, pady=4)
        ttk.Label(box, text="Duration [s]").grid(row=1, column=0, sticky="w", padx=6, pady=4)
        self.entry(box, self.v_duration).grid(row=1, column=1, sticky="ew", padx=6, pady=4)
        ttk.Label(box, text="q voltage [V]").grid(row=2, column=0, sticky="w", padx=6, pady=4)
        self.entry(box, self.v_q).grid(row=2, column=1, sticky="ew", padx=6, pady=4)
        self.colored_button(box, "Run manual V", self.run_v, self.blue).grid(row=0, column=2, rowspan=3, columnspan=2, sticky="nsew", padx=6, pady=4)
        return row + 1

    def _m_card(self, parent, row: int) -> int:
        box = self._section(parent, "4. M test: position PID angle move", row)
        labels = [
            ("Target Δθ [rad]", self.m_target),
            ("Duration [s]", self.m_duration),
            ("Max q / PID out [V]", self.m_qmax),
            ("Slew [V/s]", self.m_slew),
            ("Kp", self.m_kp),
            ("Ki", self.m_ki),
            ("Kd", self.m_kd),
            ("I limit", self.m_ilimit),
            ("D filter tau [s]", self.m_dtau),
            ("Deadband [rad]", self.m_deadband),
            ("Control sign", self.control_sign),
        ]
        for idx, (label, var) in enumerate(labels):
            r = idx // 2
            c = (idx % 2) * 2
            ttk.Label(box, text=label).grid(row=r, column=c, sticky="w", padx=6, pady=3)
            self.entry(box, var).grid(row=r, column=c + 1, sticky="ew", padx=6, pady=3)
        self.colored_button(box, "Apply M PID", self.apply_m_settings, self.orange).grid(row=6, column=0, columnspan=2, sticky="ew", padx=6, pady=6)
        self.colored_button(box, "Run M", self.run_m, self.green).grid(row=6, column=2, columnspan=2, sticky="ew", padx=6, pady=6)
        ttk.Button(box, text="Help: M PID", command=self.show_m_help).grid(row=7, column=0, columnspan=4, sticky="ew", padx=6, pady=(0, 6))
        return row + 1

    def _plot_card(self, parent, row: int) -> int:
        box = self._section(parent, "5. Plots / event log", row)
        self.plot_vars: dict[str, tk.BooleanVar] = {}
        for idx, (key, label) in enumerate(PLOT_CHANNELS):
            var = tk.BooleanVar(value=key in DEFAULT_PLOT_KEYS)
            self.plot_vars[key] = var
            ttk.Checkbutton(box, text=label, variable=var).grid(row=idx, column=0, columnspan=2, sticky="w", padx=6, pady=2)
        self.colored_button(box, "Open plots", self.open_plots, self.blue).grid(row=0, column=2, sticky="ew", padx=6, pady=4)
        self.colored_button(box, "Clear plots", self.clear_plot_data, self.orange).grid(row=0, column=3, sticky="ew", padx=6, pady=4)
        ttk.Button(box, text="Copy log", command=self.copy_log).grid(row=1, column=2, sticky="ew", padx=6, pady=4)
        ttk.Button(box, text="Clear log", command=self.clear_log).grid(row=1, column=3, sticky="ew", padx=6, pady=4)
        ttk.Button(box, text="Status P", command=lambda: self.send("P")).grid(row=2, column=2, sticky="ew", padx=6, pady=4)
        ttk.Button(box, text="Sensor S", command=lambda: self.send("S")).grid(row=2, column=3, sticky="ew", padx=6, pady=4)
        ttk.Checkbutton(box, text="Show raw serial stream", variable=self.log_raw_stream).grid(row=3, column=2, columnspan=2, sticky="w", padx=6, pady=(4, 2))
        ttk.Label(box, text="Default log hides V_LOG/M_LOG/heartbeat STATUS spam; plots still receive them.", style="Muted.TLabel", wraplength=250).grid(row=4, column=0, columnspan=4, sticky="w", padx=6, pady=(0, 4))
        return row + 1

    def _build_console(self, parent) -> None:
        frame = ttk.Frame(parent)
        frame.grid(row=0, column=0, sticky="nsew")
        frame.rowconfigure(0, weight=1)
        frame.columnconfigure(0, weight=1)
        self.console = tk.Text(frame, bg="#000000", fg="#d8f3dc", insertbackground="#ffffff", wrap="none", font=("Consolas", 9))
        self.console.grid(row=0, column=0, sticky="nsew")
        yscroll = ttk.Scrollbar(frame, orient="vertical", command=self.console.yview)
        xscroll = ttk.Scrollbar(frame, orient="horizontal", command=self.console.xview)
        yscroll.grid(row=0, column=1, sticky="ns")
        xscroll.grid(row=1, column=0, sticky="ew")
        self.console.configure(yscrollcommand=yscroll.set, xscrollcommand=xscroll.set)
        self.console.insert(tk.END, "BLDC Simple Bench GUI ready. Event log mode is active: continuous V/M telemetry goes to plots, not the log.\n")

    def refresh_ports(self) -> None:
        if list_ports is None:
            self.port_combo["values"] = []
            self.conn_label.config(text="pyserial missing")
            return
        ports = [p.device for p in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            # Bench setup normally appears as COM4 or COM3. Prefer those over COM1
            # so Connect works with lower cognitive load after a refresh/restart.
            preferred = None
            upper_to_port = {port.upper(): port for port in ports}
            for candidate in ("COM4", "COM3"):
                if candidate in upper_to_port:
                    preferred = upper_to_port[candidate]
                    break
            self.port_var.set(preferred or ports[0])

    def toggle_connect(self) -> None:
        if self.serial.connected():
            try:
                self.send("B 0")
            except Exception:
                pass
            self.serial.disconnect()
            self.connect_btn.config(text="Connect", bg=self.green, activebackground=self.green)
            self.conn_dot.config(fg=self.red)
            self.conn_label.config(text="Disconnected")
            self.init_sent = False
            self.init_done = False
            self.init_btn.config(state="normal")
            self.init_state.config(text="Init: not confirmed")
            self.set_fault_unknown()
            return
        try:
            port = self.port_var.get().strip()
            baud = int(self.baud_var.get().strip())
            if not port:
                raise RuntimeError("No serial port selected")
            self.serial.connect(port, baud)
            self.connect_btn.config(text="Disconnect", bg=self.red, activebackground=self.red)
            self.init_btn.config(state="normal")
            self.init_state.config(text="Init: not confirmed")
            self.conn_dot.config(fg=self.green)
            self.conn_label.config(text=f"Connected {port}")
            self.write_log(f"[GUI] Connected to {port} @ {baud}\n")
            self.after(1800, lambda: self.send("P"))
        except Exception as exc:
            messagebox.showerror("Connection error", str(exc))

    def send(self, command: str) -> bool:
        command = command.strip()
        if not command:
            return False
        try:
            normalized = command.upper().strip()
            if normalized == "P":
                self.pending_status_log_count += 1
            self.serial.send_line(command)
            self.write_log(f">>> {command}\n")
            return True
        except Exception as exc:
            self.write_log(f"[GUI ERROR] Could not send {command!r}: {exc}\n")
            return False

    def init_motor(self) -> None:
        if self.init_sent or self.init_done:
            self.write_log("[GUI BLOCKED] Init already sent/confirmed. Power-cycle or reconnect before another init.\n")
            return
        try:
            float(self.supply_v.get())
        except ValueError:
            messagebox.showerror("Invalid supply", "Supply voltage must be numeric: 12.0 or 24.0")
            return
        self.init_sent = True
        self.init_state.config(text="Init: requested")
        self.send(f"U {self.supply_v.get()}")
        self.after(250, lambda: self.send("I"))
        self.after(5200, lambda: self.send("P"))

    def stop_motor(self) -> None:
        self.send("0")

    def reset_fault(self) -> None:
        # Original working firmware uses X for the nRT reset pulse/debug reset path.
        self.send("X")

    def run_vbench(self) -> None:
        # Match the older working GUI behavior: two separate V commands with a host-side gap.
        # The firmware still supports VB, but the main button uses explicit +V then -V so the
        # driver has enough neutral/disabled time between directions.
        sec = self.vbench_duration.get().strip()
        q = self.vbench_q.get().strip()
        self.send(f"V 1 {sec} {q}")
        try:
            delay_ms = int(max(1.5, float(sec) + 0.8) * 1000)
        except Exception:
            delay_ms = 1800
        self.after(delay_ms, lambda: self.send(f"V -1 {sec} {q}"))
        self.open_plots()

    def run_v(self) -> None:
        self.send(f"V {self.v_dir.get()} {self.v_duration.get()} {self.v_q.get()}")
        self.open_plots()

    def show_m_help(self) -> None:
        text = (
            "M position PID help\n\n"
            "Safe start\n"
            "Use V bench first. Then try: Target 2 rad, Duration 8 s, Max q 0.6 V, "
            "Kp 0.30, Ki 0, Kd 0, I limit 0, Slew 6.\n\n"
            "Target Δθ [rad]\n"
            "Relative move. + moves same direction as V 1. - moves same direction as V -1. "
            "Keep within ±2 rad while tuning.\n\n"
            "Duration [s]\n"
            "Higher = slower/easier. Lower = more aggressive. If tracking aborts, increase duration.\n\n"
            "Max q / PID out [V]\n"
            "Hard voltage cap for M PID. If too low, M does not move even with high gains. "
            "For this setup, start 0.6 V; use 0.9–1.0 V only after V bench is clean.\n\n"
            "Kp\n"
            "Main stiffness. Higher = stronger pull to target. Too low = no motion / lag. "
            "Too high = overshoot or oscillation. Adjust this first.\n\n"
            "Ki\n"
            "Slow correction for remaining steady error. Leave 0 at first. Use tiny values only, "
            "for example 0.01–0.05, and set I limit above 0.\n\n"
            "Kd\n"
            "Damping. Can reduce overshoot. It is noise-sensitive. Start 0; try 0.01–0.05 only if Kp overshoots.\n\n"
            "I limit\n"
            "Integral clamp. If Ki=0, keep 0. If Ki>0, start 0.2–1.0. Too high can wind up and kick.\n\n"
            "D filter tau [s]\n"
            "Low-pass filter for D. If Kd=0 it does nothing. With D, use about 0.03–0.08 s.\n\n"
            "Deadband [rad]\n"
            "Small error ignored near target. Higher = quieter but less precise. Start 0.015.\n\n"
            "Slew [V/s]\n"
            "How fast q voltage may change. Higher = snappier, more current spikes. Lower = smoother/weaker.\n\n"
            "Tuning order\n"
            "1) Set Ki=0, Kd=0. Tune Max q and Kp.\n"
            "2) If it overshoots, reduce Kp or add small Kd.\n"
            "3) If it reaches close but stops short, add tiny Ki with low I limit."
        )
        messagebox.showinfo("M position PID help", text)

    def apply_m_settings(self) -> None:
        # Position-only PID for M. Velocity PID remains disabled on purpose.
        kp = self.m_kp.get()
        ki = self.m_ki.get()
        kd = self.m_kd.get()
        ilimit = self.m_ilimit.get()
        dtau = self.m_dtau.get()
        deadband = self.m_deadband.get()
        slew = self.m_slew.get()
        sign = self.control_sign.get()
        qmax = self.m_qmax.get()
        self.send(f"J {kp} {ki} {kd} 0 0 0")
        self.after(120, lambda: self.send(f"L {qmax} 0 {ilimit} 0"))
        self.after(240, lambda: self.send(f"T {dtau} 0"))
        self.after(360, lambda: self.send(f"D {deadband} 0"))
        self.after(480, lambda: self.send(f"A {slew}"))
        self.after(600, lambda: self.send(f"C {sign}"))

    def run_m(self) -> None:
        self.apply_m_settings()
        self.after(850, lambda: self.send(f"M {self.m_target.get()} {self.m_duration.get()} {self.m_qmax.get()}"))
        self.open_plots()

    def poll_queues(self) -> None:
        while True:
            try:
                data = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            self.decode_buffer += data.decode("utf-8", errors="replace")
            while "\n" in self.decode_buffer:
                line, self.decode_buffer = self.decode_buffer.split("\n", 1)
                line = line.rstrip("\r")
                if line:
                    self.handle_line(line)
        while True:
            try:
                status = self.status_queue.get_nowait()
            except queue.Empty:
                break
            self.write_log(f"[SERIAL] {status}\n")
        self.byte_label.config(text=f"RX {self.serial.rx_bytes} / TX {self.serial.tx_bytes}")
        self.after(30, self.poll_queues)

    def handle_line(self, line: str) -> None:
        parsed = self.parse_motion_or_kv_line(line)

        if self.should_show_in_human_log(line, parsed):
            self.write_log(line + "\n")

        if parsed is None:
            return
        self.parsed_lines.append(parsed)
        self.update_state_from_line(parsed)
        self.add_sample_from_line(parsed)
        if self.plot_window is not None and self.plot_window.winfo_exists():
            now = time.time()
            if now - self.last_status_time > 0.25:
                self.last_status_time = now
                self.plot_window.redraw()

    def parse_motion_or_kv_line(self, line: str) -> ParsedLine | None:
        """Parse both the new key=value syntax and the original ZIP CSV telemetry.

        The original working firmware emits:
          SPEED_LOG_HEADER,t_ms,nFT,...
          SPEED_LOG,<csv values...>
          MOVE_LOG_HEADER,t_ms,nFT,...
          MOVE_LOG,<csv values...>

        Those CSV rows are the only continuous samples that should feed plots.
        Everything else remains event/status text for the human log.
        """
        stripped = line.strip()
        if not stripped:
            return None
        if stripped.startswith("SPEED_LOG_HEADER,"):
            self.speed_header = [x.strip() for x in stripped.split(",")[1:]]
            return ParsedLine("SPEED_LOG_HEADER", {}, stripped)
        if stripped.startswith("MOVE_LOG_HEADER,"):
            self.move_header = [x.strip() for x in stripped.split(",")[1:]]
            return ParsedLine("MOVE_LOG_HEADER", {}, stripped)
        if stripped.startswith("SPEED_LOG,"):
            return self._parse_original_csv_motion_row("SPEED_LOG", self.speed_header, stripped)
        if stripped.startswith("MOVE_LOG,"):
            return self._parse_original_csv_motion_row("MOVE_LOG", self.move_header, stripped)
        parsed = parse_line(stripped)
        if parsed is not None:
            if parsed.tag in {"SPEED_BEGIN", "V_BEGIN"}:
                self.current_motion_run_id += 1
                self.current_motion_kind = "V"
            elif parsed.tag in {"MOVE_BEGIN", "M_BEGIN"}:
                self.current_motion_run_id += 1
                self.current_motion_kind = "M"
        return parsed

    def _parse_original_csv_motion_row(self, tag: str, header: list[str] | None, line: str) -> ParsedLine:
        parts = [x.strip() for x in line.split(",")]
        values: dict[str, float | str] = {}
        if header is None:
            # Defensive fallback for the original known headers.
            if tag == "SPEED_LOG":
                header = ["t_ms", "nFT", "direction", "duration_s", "effort_v", "q_cmd_v", "start_angle_rad", "angle_rad", "delta_rad", "raw_velocity_rad_s", "filtered_velocity_rad_s", "avg_velocity_rad_s"]
            else:
                header = ["t_ms", "nFT", "effort_limit_v", "cmd_delta_rad", "duration_s", "start_angle_rad", "target_final_rad", "u", "pos_profile", "vel_scale", "desired_angle_rad", "angle_rad", "measured_delta_rad", "pos_error_rad", "desired_velocity_rad_s", "filtered_velocity_rad_s", "velocity_error_rad_s", "drive_floor_v", "ff_cmd_v", "pos_cmd_v", "vel_cmd_v", "q_unsat_v", "q_cmd_v", "progress_pct"]
        for key, value in zip(header, parts[1:]):
            try:
                values[key] = float(value)
            except ValueError:
                values[key] = value
        # GUI plot compatibility aliases.
        if tag == "SPEED_LOG":
            if "filtered_velocity_rad_s" in values:
                values["velocity_rad_s"] = values["filtered_velocity_rad_s"]
        elif tag == "MOVE_LOG":
            if "measured_delta_rad" in values:
                values["delta_rad"] = values["measured_delta_rad"]
            if "pos_error_rad" in values:
                values["error_rad"] = values["pos_error_rad"]
            if "filtered_velocity_rad_s" in values:
                values["velocity_rad_s"] = values["filtered_velocity_rad_s"]
        values["run"] = float(self.current_motion_run_id if self.current_motion_run_id > 0 else 1)
        return ParsedLine(tag=tag, values=values, raw=line)

    def should_show_in_human_log(self, line: str, parsed: ParsedLine | None) -> bool:
        if self.log_raw_stream.get():
            return True

        stripped = line.strip()
        if not stripped:
            return False

        if stripped == "HELP_BEGIN":
            self.in_help_block = True
            return True
        if self.in_help_block:
            if stripped == "HELP_END":
                self.in_help_block = False
            return True

        if parsed is None:
            return stripped.startswith("ERR") or stripped.startswith("FAULT") or stripped.startswith("ABORT")

        tag = parsed.tag
        if tag in QUIET_TELEMETRY_TAGS:
            return False
        if tag == "STATUS":
            if self.pending_status_log_count > 0:
                self.pending_status_log_count -= 1
                return True
            return False
        if tag == "CMD_RX":
            return False
        if tag in EVENT_LOG_TAGS:
            return True
        if tag.startswith("ERR") or tag.startswith("FAULT") or tag.startswith("ABORT"):
            return True
        if tag.endswith("_RESULT") or tag.endswith("_ABORT") or tag.endswith("_DONE") or tag.endswith("_BEGIN"):
            return True
        return False

    def update_state_from_line(self, parsed: ParsedLine) -> None:
        n_ft = self.float_or_none(parsed.values.get("nFT"))
        fault_latched = self.float_or_none(parsed.values.get("faultLatched"))
        init = self.float_or_none(parsed.values.get("init"))
        foc_ready = self.float_or_none(parsed.values.get("focReady"))
        fault_value = self.float_or_none(parsed.values.get("fault"))

        if parsed.tag in {"INIT_DONE", "INIT_END", "AFTER_INIT_FOC"} or (parsed.tag == "STATUS" and (init == 1 or foc_ready == 1)):
            self.init_done = True
            self.init_sent = True
            self.init_state.config(text="Init: confirmed")
            self.init_btn.config(state="disabled")
        if parsed.tag.startswith("INIT_BLOCKED"):
            self.init_sent = True
            self.init_btn.config(state="disabled")
        if parsed.tag == "RESET_DONE":
            # Original X reset clears firmware ready flags. Require a clean re-init.
            self.init_sent = False
            self.init_done = False
            self.init_btn.config(state="normal")
            self.init_state.config(text="Init: reset; re-init required")

        # Avoid false nFT UI faults from post-disable or generic status lines.
        # Real fault evidence is an explicit FAULT/V_ABORT/M_ABORT line or a result line
        # reporting fault=1. A clean RESET_DONE/INIT_DONE/STATUS with nFT=1 clears it.
        if parsed.tag in {"FAULT", "SPEED_FAULT"}:
            self.set_fault(True)
            return
        if parsed.tag in {"V_ABORT", "M_ABORT", "ABORT", "SPEED_ABORT", "MOVE_ABORT"} and str(parsed.values.get("reason", "")).lower().find("fault") >= 0:
            self.set_fault(True)
            return
        if fault_latched is not None and fault_latched > 0.5:
            self.set_fault(True)
            return
        if fault_value is not None and fault_value > 0.5:
            self.set_fault(True)
            return
        if n_ft is not None and n_ft >= 0.5 and parsed.tag in {"STATUS", "INIT_DONE", "INIT_END", "AFTER_INIT_FOC", "RESET_DONE", "V_RESULT", "M_RESULT", "SPEED_RESULT", "MOVE_RESULT", "MOTOR_IDLE"}:
            self.set_fault(False)

    def add_sample_from_line(self, parsed: ParsedLine) -> None:
        # Plot only real motion telemetry. STATUS/SENSOR/RESULT lines are event data;
        # putting them into the plot buffer creates fake ramps, false time gaps and
        # misleading nFT diagonals. This matches the original working suite behavior,
        # which plotted only SPEED_LOG/MOVE_LOG samples.
        if parsed.tag not in {"V_LOG", "M_LOG", "SPEED_LOG", "MOVE_LOG"}:
            return
        if not any(k in parsed.values for k in ["angle_rad", "delta_rad", "velocity_rad_s", "q_cmd_v", "error_rad", "progress_pct", "nFT"]):
            return
        t_ms = self.float_or_none(parsed.values.get("t_ms"))
        if t_ms is None:
            t_ms = len(self.samples) * 100.0
        row: dict[str, float] = {"x_s": t_ms / 1000.0}
        run_id = self.float_or_none(parsed.values.get("run"))
        if run_id is not None:
            row["run"] = run_id
        for key, _label in PLOT_CHANNELS:
            val = self.float_or_none(parsed.values.get(key))
            if val is not None:
                row[key] = val
        self.samples.append(row)
        if len(self.samples) > 20000:
            del self.samples[:2000]

    @staticmethod
    def float_or_none(value: object) -> float | None:
        if isinstance(value, (float, int)):
            return float(value)
        try:
            return float(str(value))
        except Exception:
            return None

    def set_fault_unknown(self) -> None:
        self.fault_active = False
        self.nft_label.config(text="nFT UNKNOWN", bg="#495057")
        self.nrt_btn.config(text="nRT OK", bg=self.green, activebackground=self.green)

    def set_fault(self, active: bool) -> None:
        self.fault_active = active
        if active:
            self.nft_label.config(text="nFT FAULT", bg=self.red)
            self.nrt_btn.config(text="Reset nFT fault", bg=self.red, activebackground=self.red)
        else:
            self.nft_label.config(text="nFT OK", bg=self.green)
            self.nrt_btn.config(text="nRT OK", bg=self.green, activebackground=self.green)

    def refresh_buttons(self) -> None:
        if self.init_done:
            self.init_btn.config(state="disabled")
        self.after(500, self.refresh_buttons)

    def open_plots(self) -> None:
        if self.plot_window is not None and self.plot_window.winfo_exists():
            self.plot_window.lift()
            self.plot_window.redraw()
            return
        self.plot_window = PlotWindow(self)

    def clear_plot_data(self) -> None:
        self.samples.clear()
        self.first_plot_t_ms = None
        self.last_plot_t_ms = None
        if self.plot_window is not None and self.plot_window.winfo_exists():
            self.plot_window.redraw()
        self.write_log("[GUI] Plot data cleared.\n")

    def write_log(self, text: str) -> None:
        self.raw_log_lines.append(text.rstrip("\n"))
        self.console.insert(tk.END, text)
        self.console.see(tk.END)
        if len(self.raw_log_lines) > 50000:
            self.raw_log_lines = self.raw_log_lines[-40000:]

    def copy_log(self) -> None:
        self.clipboard_clear()
        self.clipboard_append("\n".join(self.raw_log_lines))
        self.update_idletasks()
        self.write_log("[GUI] Log copied to clipboard.\n")

    def clear_log(self) -> None:
        self.console.delete("1.0", tk.END)
        self.raw_log_lines.clear()
        self.write_log("[GUI] Log cleared.\n")

    def on_close(self) -> None:
        try:
            if self.serial.connected():
                self.serial.send_line("B 0")
                self.serial.send_line("0")
        except Exception:
            pass
        self.serial.disconnect()
        self.destroy()


if __name__ == "__main__":
    app = BenchGui()
    app.mainloop()
