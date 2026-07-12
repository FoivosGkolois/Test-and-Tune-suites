import argparse
import sys
import time
import math
from collections import deque
from dataclasses import dataclass

import numpy as np
import serial

from PyQt5 import QtCore, QtWidgets, QtGui
import pyqtgraph as pg


# =========================================================
# CONFIG
# =========================================================

DEFAULT_SERIAL_PORT = "COM3"
BAUD_RATE = 460800

ADC_BITS = 14
ADC_MAX = (1 << ADC_BITS) - 1
ADC_REF_VOLTAGE = 5.0

# Arduino:
# SAMPLE_INTERVAL_US = 2000  -> 500 Hz
EXPECTED_SAMPLE_RATE_HZ = 500.0

VISIBLE_TIME_WINDOW_S = 10.0
# 30 Hz GUI refresh gives visibly smoother scrolling than the old 10 Hz loop.
GUI_UPDATE_INTERVAL_MS = 33
# Render decimation keeps the GUI responsive on slower laptops while preserving all processing samples.
MAX_RENDER_POINTS_PER_CURVE = 1800
SERIAL_MAX_LINES_PER_UPDATE = 300

# Processing defaults
BASELINE_TIME_CONSTANT_S = 2.0
RMS_WINDOW_S = 0.200
ENVELOPE_TIME_CONSTANT_S = 0.150

DEFAULT_THRESHOLD_A0_ADC = 100.0
DEFAULT_THRESHOLD_A1_ADC = 100.0

# Axis scaling
Y_MARGIN = 1.15
MIN_RAW_Y_SPAN = 100.0
MIN_ENV_Y_RANGE = 100.0

STATUS_UPDATE_INTERVAL_S = 0.200
Y_AXIS_UPDATE_INTERVAL_S = 0.500

# Scaling policy:
# - Auto Y uses only the currently visible samples.
# - Any manual plot zoom/pan disables Auto Y so PyQtGraph zoom is not overwritten.
# - X remains live-scrolling while acquisition is running; pause to inspect freely.
ENV_Y_TOP_MARGIN = 1.20
RAW_Y_MARGIN_FRACTION = 0.10
ACTIVE_Y_BOTTOM = -0.04
ACTIVE_Y_TOP = 1.03

CHANNELS = (
    ("a0", "EMG A0", "A0"),
    ("a1", "EMG A1", "A1"),
)


# =========================================================
# DATA STRUCTURES
# =========================================================

@dataclass
class EMGSample:
    time_s: float
    raw_adc: float
    voltage_v: float

    baseline_adc: float
    centered_adc: float
    rectified_adc: float
    rms_adc: float
    envelope_adc: float

    threshold_adc: float
    active: int
    sample_rate_hz: float


@dataclass
class DualRawSample:
    time_s: float
    a0_adc: float
    a1_adc: float
    a0_voltage_v: float
    a1_voltage_v: float


@dataclass
class ChannelBuffers:
    raw: deque
    baseline: deque
    envelope: deque
    rms: deque
    threshold: deque
    active: deque


@dataclass
class AxisMemory:
    raw_min_seen: float | None = None
    raw_max_seen: float | None = None
    env_max_seen: float = MIN_ENV_Y_RANGE


# =========================================================
# SERIAL READER
# =========================================================

class SerialReader:
    """
    Strict parser for dual-channel Arduino format:

        sample_index,time_us,emg_a0_adc,emg_a1_adc
    """

    def __init__(self, port: str, baud_rate: int):
        self.port = port
        self.baud_rate = baud_rate
        self.ser = None

        self.last_sample_index = None
        self.dropped_or_skipped_samples = 0
        self.bad_lines = 0

    def open(self):
        self.ser = serial.Serial(self.port, self.baud_rate, timeout=0.001)
        time.sleep(2.0)
        self.ser.reset_input_buffer()

    def close(self):
        if self.ser is not None and self.ser.is_open:
            self.ser.close()

    def reset_counters(self):
        self.last_sample_index = None
        self.dropped_or_skipped_samples = 0
        self.bad_lines = 0

    def read_available_samples(self, max_lines_per_call=2000):
        samples = []

        if self.ser is None or not self.ser.is_open:
            return samples

        lines_read = 0

        while self.ser.in_waiting > 0 and lines_read < max_lines_per_call:
            lines_read += 1

            try:
                line = self.ser.readline().decode("utf-8", errors="ignore").strip()

                if not line:
                    continue

                if line.startswith("#"):
                    continue

                # Header or any non-data line.
                if any(ch.isalpha() for ch in line):
                    continue

                parts = line.split(",")

                if len(parts) != 4:
                    self.bad_lines += 1
                    continue

                sample_index = int(parts[0])
                time_us = int(parts[1])
                a0_adc = int(parts[2])
                a1_adc = int(parts[3])

                if a0_adc < 0 or a0_adc > ADC_MAX:
                    self.bad_lines += 1
                    continue

                if a1_adc < 0 or a1_adc > ADC_MAX:
                    self.bad_lines += 1
                    continue

                if time_us < 0:
                    self.bad_lines += 1
                    continue

                if self.last_sample_index is not None:
                    expected_next = self.last_sample_index + 1
                    if sample_index > expected_next:
                        self.dropped_or_skipped_samples += sample_index - expected_next

                self.last_sample_index = sample_index

                time_s = time_us / 1_000_000.0
                a0_voltage_v = (a0_adc * ADC_REF_VOLTAGE) / ADC_MAX
                a1_voltage_v = (a1_adc * ADC_REF_VOLTAGE) / ADC_MAX

                samples.append(
                    DualRawSample(
                        time_s=time_s,
                        a0_adc=float(a0_adc),
                        a1_adc=float(a1_adc),
                        a0_voltage_v=a0_voltage_v,
                        a1_voltage_v=a1_voltage_v,
                    )
                )

            except ValueError:
                self.bad_lines += 1
                continue
            except serial.SerialException:
                break

        return samples


# =========================================================
# EMG PROCESSOR
# =========================================================

class EMGProcessor:
    """
    Per-channel signal processing.

    Chain:
        raw_adc
        -> baseline estimate
        -> centered
        -> rectified
        -> RMS over fixed time window
        -> envelope
        -> threshold activation
    """

    def __init__(
        self,
        expected_sample_rate_hz=EXPECTED_SAMPLE_RATE_HZ,
        baseline_tau_s=BASELINE_TIME_CONSTANT_S,
        rms_window_s=RMS_WINDOW_S,
        envelope_tau_s=ENVELOPE_TIME_CONSTANT_S,
        threshold_adc=DEFAULT_THRESHOLD_A0_ADC,
    ):
        self.expected_sample_rate_hz = expected_sample_rate_hz
        self.baseline_tau_s = baseline_tau_s
        self.rms_window_s = rms_window_s
        self.envelope_tau_s = envelope_tau_s
        self.threshold_adc = threshold_adc

        self.baseline_adc = None
        self.envelope_adc = 0.0

        self.rms_window_size = max(1, int(round(rms_window_s * expected_sample_rate_hz)))
        self.rms_buffer = deque(maxlen=self.rms_window_size)
        self.rms_sum_squares = 0.0

        self.last_time_s = None
        self.sample_rate_hz = 0.0

    def reset(self):
        self.baseline_adc = None
        self.envelope_adc = 0.0
        self.rms_buffer.clear()
        self.rms_sum_squares = 0.0
        self.last_time_s = None
        self.sample_rate_hz = 0.0

    def set_threshold(self, threshold_adc: float):
        self.threshold_adc = threshold_adc

    def set_rms_window_s(self, rms_window_s: float):
        self.rms_window_s = max(0.001, rms_window_s)
        self.rms_window_size = max(
            1,
            int(round(self.rms_window_s * self.expected_sample_rate_hz))
        )

        old_values = list(self.rms_buffer)[-self.rms_window_size:]
        self.rms_buffer = deque(old_values, maxlen=self.rms_window_size)
        self.rms_sum_squares = float(sum(old_values))

    def set_envelope_tau_s(self, tau_s: float):
        self.envelope_tau_s = max(0.001, tau_s)

    def set_baseline_tau_s(self, tau_s: float):
        self.baseline_tau_s = max(0.001, tau_s)

    def process(self, time_s: float, raw_adc: float, voltage_v: float) -> EMGSample:
        expected_dt = 1.0 / self.expected_sample_rate_hz

        if self.last_time_s is None:
            dt = expected_dt
        else:
            raw_dt = time_s - self.last_time_s

            # Protect against corrupted, duplicated, or wrapped timestamps.
            if raw_dt <= 0 or raw_dt > 10.0 * expected_dt:
                dt = expected_dt
            else:
                dt = raw_dt

        self.last_time_s = time_s
        self.sample_rate_hz = 1.0 / dt

        # ---------- Baseline ----------
        if self.baseline_adc is None:
            self.baseline_adc = raw_adc

        baseline_alpha = dt / (self.baseline_tau_s + dt)
        self.baseline_adc = (
            (1.0 - baseline_alpha) * self.baseline_adc
            + baseline_alpha * raw_adc
        )

        centered_adc = raw_adc - self.baseline_adc
        rectified_adc = abs(centered_adc)

        # ---------- RMS ----------
        # Running sum avoids per-sample numpy/deque conversion. This matters when the GUI
        # is also refreshing continuously.
        squared = centered_adc * centered_adc
        if len(self.rms_buffer) == self.rms_buffer.maxlen:
            self.rms_sum_squares -= self.rms_buffer[0]
        self.rms_buffer.append(squared)
        self.rms_sum_squares += squared
        rms_adc = math.sqrt(self.rms_sum_squares / len(self.rms_buffer)) if self.rms_buffer else 0.0

        # ---------- Envelope ----------
        envelope_alpha = dt / (self.envelope_tau_s + dt)
        self.envelope_adc = (
            (1.0 - envelope_alpha) * self.envelope_adc
            + envelope_alpha * rectified_adc
        )

        active = 1 if self.envelope_adc >= self.threshold_adc else 0

        return EMGSample(
            time_s=time_s,
            raw_adc=raw_adc,
            voltage_v=voltage_v,
            baseline_adc=self.baseline_adc,
            centered_adc=centered_adc,
            rectified_adc=rectified_adc,
            rms_adc=rms_adc,
            envelope_adc=self.envelope_adc,
            threshold_adc=self.threshold_adc,
            active=active,
            sample_rate_hz=self.sample_rate_hz,
        )


# =========================================================
# GUI
# =========================================================

class EMGGui(QtWidgets.QMainWindow):
    def __init__(self, serial_port: str):
        super().__init__()

        self.serial_port = serial_port
        self.setWindowTitle("Olimex Dual EMG Monitor - A0 / A1")

        self.reader = SerialReader(self.serial_port, BAUD_RATE)
        self.processors = {
            "a0": EMGProcessor(threshold_adc=DEFAULT_THRESHOLD_A0_ADC),
            "a1": EMGProcessor(threshold_adc=DEFAULT_THRESHOLD_A1_ADC),
        }

        self.is_running = False

        # Common time buffer. The two channels are sampled synchronously.
        # We plot using Arduino time directly and scroll the view range.
        # This is smoother than recomputing relative x-values for every frame.
        self.t_display = deque()

        # Per-channel data buffers.
        self.data = {
            key: ChannelBuffers(
                raw=deque(),
                baseline=deque(),
                envelope=deque(),
                rms=deque(),
                threshold=deque(),
                active=deque(),
            )
            for key, _, _ in CHANNELS
        }

        self.latest_samples = {"a0": None, "a1": None}
        self.last_status_update_s = 0.0
        self.last_y_axis_update_s = 0.0

        # Plot scaling state. Auto Y is ON by default for live monitoring.
        # It is switched OFF when the user manually zooms/pans a plot.
        self.auto_y_scale_enabled = True
        self._programmatic_range_update = False

        self.axis_memory = {}
        self.reset_axis_memory()

        self._build_ui()

        self.timer = QtCore.QTimer()
        self.timer.setTimerType(QtCore.Qt.PreciseTimer)
        self.timer.timeout.connect(self.update_loop)
        self.timer.start(GUI_UPDATE_INTERVAL_MS)

        # Auto-connect after GUI starts.
        QtCore.QTimer.singleShot(200, self.connect_serial)

    # -----------------------------------------------------
    # UI helpers
    # -----------------------------------------------------

    def span(self, text, rgb):
        r, g, b = rgb
        return f'<span style="color: rgb({r},{g},{b});">{text}</span>'

    def make_spin_control(self, title, spinbox, explanation):
        """Compact control group for the bottom settings panel."""
        box = QtWidgets.QVBoxLayout()
        box.setContentsMargins(0, 0, 0, 0)
        box.setSpacing(2)

        title_label = QtWidgets.QLabel(title)
        title_label.setAlignment(QtCore.Qt.AlignCenter)
        title_label.setStyleSheet("font-size: 9px; color: #e6e6e6;")

        spinbox.setFixedHeight(22)
        spinbox.setMinimumWidth(110)

        explanation_label = QtWidgets.QLabel(explanation)
        explanation_label.setAlignment(QtCore.Qt.AlignCenter)
        explanation_label.setWordWrap(True)
        explanation_label.setStyleSheet("font-size: 8px; color: #d0d0d0;")

        box.addWidget(title_label)
        box.addWidget(spinbox)
        box.addWidget(explanation_label)

        wrapper = QtWidgets.QWidget()
        wrapper.setLayout(box)
        wrapper.setMinimumWidth(130)
        wrapper.setMaximumHeight(62)
        return wrapper

    def reset_axis_memory(self):
        # Kept for backward compatibility with older callbacks. Scaling now uses
        # visible-window auto ranges instead of historical peak memory.
        self.axis_memory = {key: AxisMemory() for key, _, _ in CHANNELS}

    def connect_manual_range_signals(self):
        for key, _, _ in CHANNELS:
            for plot_name in ("raw", "env", "active"):
                view_box = self.plots[key][plot_name].getViewBox()
                signal = getattr(view_box, "sigRangeChangedManually", None)
                if signal is not None:
                    signal.connect(self.on_manual_plot_range_changed)

    def on_manual_plot_range_changed(self, *args):
        if self._programmatic_range_update:
            return

        if self.auto_y_scale_enabled:
            self.auto_y_scale_enabled = False
            self.auto_y_checkbox.blockSignals(True)
            self.auto_y_checkbox.setChecked(False)
            self.auto_y_checkbox.blockSignals(False)
            self.status_label.setText("Manual plot scale active. Press Resume Auto Scale to re-enable live Y scaling.")

    # -----------------------------------------------------
    # UI construction
    # -----------------------------------------------------

    def _build_ui(self):
        central = QtWidgets.QWidget()
        central.setAutoFillBackground(True)
        central_palette = central.palette()
        central_palette.setColor(QtGui.QPalette.Window, QtGui.QColor(0, 0, 0))
        central.setPalette(central_palette)

        main_layout = QtWidgets.QVBoxLayout(central)
        main_layout.setContentsMargins(6, 6, 6, 6)
        main_layout.setSpacing(0)

        # ---------- Colors ----------
        self.color_raw = (255, 255, 255)
        self.color_baseline = (255, 180, 0)
        self.color_envelope = (0, 255, 100)
        self.color_rms = (255, 80, 80)
        self.color_threshold = (255, 255, 0)
        self.color_active = (0, 255, 255)

        self.pen_raw = pg.mkPen(color=self.color_raw, width=1.2)
        self.pen_baseline = pg.mkPen(color=self.color_baseline, width=2.0)
        self.pen_envelope = pg.mkPen(color=self.color_envelope, width=2.0)
        self.pen_rms = pg.mkPen(color=self.color_rms, width=2.0)
        self.pen_threshold = pg.mkPen(
            color=self.color_threshold,
            width=1.5,
            style=QtCore.Qt.DashLine
        )
        self.pen_active = pg.mkPen(color=self.color_active, width=2.0)

        raw_label = self.span("raw", self.color_raw)
        baseline_label = self.span("baseline", self.color_baseline)
        envelope_label = self.span("envelope", self.color_envelope)
        rms_label = self.span("RMS", self.color_rms)
        threshold_label = self.span("threshold", self.color_threshold)
        active_label = self.span("active", self.color_active)

        # ---------- Plots ----------
        self.graphics = pg.GraphicsLayoutWidget()
        self.graphics.setBackground("k")
        main_layout.addWidget(self.graphics, stretch=1)

        self.plots = {}
        self.curves = {}

        for col, (key, title, pin_name) in enumerate(CHANNELS):
            self.plots[key] = {}
            self.curves[key] = {}

            plot_raw = self.graphics.addPlot(
                row=0,
                col=col,
                title=f"{title} Raw ADC + Baseline | {raw_label}  {baseline_label}"
            )
            # Keep tick marks/numbers on the top row, but remove the repeated X-axis title.
            plot_raw.setLabel("bottom", "")
            plot_raw.setLabel("left", f"{pin_name} ADC")
            plot_raw.setXRange(-VISIBLE_TIME_WINDOW_S, 0.0, padding=0.0)
            curve_raw = plot_raw.plot(pen=self.pen_raw)
            curve_baseline = plot_raw.plot(pen=self.pen_baseline)

            plot_env = self.graphics.addPlot(
                row=1,
                col=col,
                title=f"{title} Envelope + RMS + Threshold | {envelope_label}  {rms_label}  {threshold_label}"
            )
            # Keep tick marks/numbers on the middle row, but remove the repeated X-axis title.
            plot_env.setLabel("bottom", "")
            plot_env.setLabel("left", f"{pin_name} ADC")
            plot_env.setXRange(-VISIBLE_TIME_WINDOW_S, 0.0, padding=0.0)
            curve_envelope = plot_env.plot(pen=self.pen_envelope)
            curve_rms = plot_env.plot(pen=self.pen_rms)
            curve_threshold = plot_env.plot(pen=self.pen_threshold)

            plot_active = self.graphics.addPlot(
                row=2,
                col=col,
                title=f"{title} Activation State | {active_label}"
            )
            plot_active.setLabel("bottom", "Time", units="s")
            plot_active.setLabel("left", "Active")
            plot_active.setXRange(-VISIBLE_TIME_WINDOW_S, 0.0, padding=0.0)
            plot_active.setYRange(ACTIVE_Y_BOTTOM, ACTIVE_Y_TOP, padding=0.0)
            curve_active = plot_active.plot(pen=self.pen_active)

            # Force equal left-axis width so all rows start at the same X position.
            # This prevents small label/tick differences from shifting plot areas.
            for plot in (plot_raw, plot_env, plot_active):
                try:
                    plot.getAxis("left").setWidth(54)
                except Exception:
                    pass

            for curve in (curve_raw, curve_baseline, curve_envelope, curve_rms, curve_threshold, curve_active):
                try:
                    curve.setClipToView(True)
                    curve.setDownsampling(auto=True, mode="peak")
                except Exception:
                    pass

            plot_env.setXLink(plot_raw)
            plot_active.setXLink(plot_raw)

            self.plots[key]["raw"] = plot_raw
            self.plots[key]["env"] = plot_env
            self.plots[key]["active"] = plot_active

            self.curves[key]["raw"] = curve_raw
            self.curves[key]["baseline"] = curve_baseline
            self.curves[key]["envelope"] = curve_envelope
            self.curves[key]["rms"] = curve_rms
            self.curves[key]["threshold"] = curve_threshold
            self.curves[key]["active"] = curve_active

        # Raw/envelope rows get more vertical space; activation is reduced to
        # roughly two-thirds of its previous equal-row footprint.
        try:
            self.graphics.ci.layout.setRowStretchFactor(0, 8)
            self.graphics.ci.layout.setRowStretchFactor(1, 8)
            self.graphics.ci.layout.setRowStretchFactor(2, 3)
        except Exception:
            pass

        # ---------- Bottom control/status panel ----------
        separator = QtWidgets.QFrame()
        separator.setFixedHeight(4)
        separator.setStyleSheet("background-color: white; border: none;")
        main_layout.addWidget(separator)

        bottom_panel = QtWidgets.QWidget()
        bottom_panel.setObjectName("bottomPanel")
        bottom_panel.setStyleSheet(
            "#bottomPanel { background-color: black; } "
            "#bottomPanel QLabel { color: #e6e6e6; } "
            "#bottomPanel QCheckBox { color: #e6e6e6; }"
        )
        bottom_panel.setMaximumHeight(78)

        bottom_layout = QtWidgets.QVBoxLayout(bottom_panel)
        bottom_layout.setContentsMargins(10, 5, 10, 6)
        bottom_layout.setSpacing(0)

        # Status text is intentionally hidden to maximize plot area. It is kept
        # as an object only so existing status/error code paths remain harmless.
        self.status_label = QtWidgets.QLabel("")
        self.status_label.hide()

        controls = QtWidgets.QGridLayout()
        controls.setContentsMargins(0, 0, 0, 0)
        controls.setHorizontalSpacing(18)
        controls.setVerticalSpacing(0)

        self.pause_button = QtWidgets.QPushButton("Pause")
        self.pause_button.clicked.connect(self.toggle_pause)
        self.pause_button.setEnabled(False)

        self.reset_processing_button = QtWidgets.QPushButton("Reset Processing")
        self.reset_processing_button.clicked.connect(self.reset_processing)

        self.reset_scale_button = QtWidgets.QPushButton("Resume Auto Scale")
        self.reset_scale_button.clicked.connect(self.reset_plot_scale)

        for button in (self.pause_button, self.reset_processing_button, self.reset_scale_button):
            button.setFixedHeight(22)
            button.setMinimumWidth(120)

        self.auto_y_checkbox = QtWidgets.QCheckBox("Auto Y Scale")
        self.auto_y_checkbox.setChecked(True)
        self.auto_y_checkbox.setToolTip("When enabled, Y ranges follow the visible EMG signal. Manual zoom disables this.")
        self.auto_y_checkbox.toggled.connect(self.on_auto_y_scale_toggled)

        self.threshold_a0_spin = QtWidgets.QDoubleSpinBox()
        self.threshold_a0_spin.setRange(0.0, 100000.0)
        self.threshold_a0_spin.setValue(DEFAULT_THRESHOLD_A0_ADC)
        self.threshold_a0_spin.setSingleStep(10.0)
        self.threshold_a0_spin.setSuffix(" ADC")
        self.threshold_a0_spin.valueChanged.connect(self.on_threshold_a0_changed)

        self.threshold_a1_spin = QtWidgets.QDoubleSpinBox()
        self.threshold_a1_spin.setRange(0.0, 100000.0)
        self.threshold_a1_spin.setValue(DEFAULT_THRESHOLD_A1_ADC)
        self.threshold_a1_spin.setSingleStep(10.0)
        self.threshold_a1_spin.setSuffix(" ADC")
        self.threshold_a1_spin.valueChanged.connect(self.on_threshold_a1_changed)

        self.rms_spin = QtWidgets.QDoubleSpinBox()
        self.rms_spin.setRange(0.0, 100.0)
        self.rms_spin.setValue(RMS_WINDOW_S)
        self.rms_spin.setSingleStep(0.02)
        self.rms_spin.setSuffix(" s")
        self.rms_spin.valueChanged.connect(self.on_rms_changed)

        self.envelope_spin = QtWidgets.QDoubleSpinBox()
        self.envelope_spin.setRange(0.0, 100.0)
        self.envelope_spin.setValue(ENVELOPE_TIME_CONSTANT_S)
        self.envelope_spin.setSingleStep(0.02)
        self.envelope_spin.setSuffix(" s")
        self.envelope_spin.valueChanged.connect(self.on_envelope_changed)

        self.baseline_spin = QtWidgets.QDoubleSpinBox()
        self.baseline_spin.setRange(0.0, 100.0)
        self.baseline_spin.setValue(BASELINE_TIME_CONSTANT_S)
        self.baseline_spin.setSingleStep(0.1)
        self.baseline_spin.setSuffix(" s")
        self.baseline_spin.valueChanged.connect(self.on_baseline_changed)

        # Spread the bottom controls across the full width instead of bunching
        # everything on the left. Buttons stay default-colored; only the panel
        # background is black.
        control_widgets = [
            self.pause_button,
            self.reset_processing_button,
            self.reset_scale_button,
            self.auto_y_checkbox,
            self.make_spin_control(
                "Threshold A0",
                self.threshold_a0_spin,
                "Activation threshold for EMG on A0"
            ),
            self.make_spin_control(
                "Threshold A1",
                self.threshold_a1_spin,
                "Activation threshold for EMG on A1"
            ),
            self.make_spin_control(
                "RMS window",
                self.rms_spin,
                "↑ smoother but slower\n↓ faster but noisier"
            ),
            self.make_spin_control(
                "Envelope τ",
                self.envelope_spin,
                "↑ smoother activation\n↓ faster response/jitter"
            ),
            self.make_spin_control(
                "Baseline τ",
                self.baseline_spin,
                "↑ slower drift correction\n↓ follows drift faster"
            ),
        ]

        for col, widget in enumerate(control_widgets):
            widget.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
            controls.addWidget(widget, 0, col, alignment=QtCore.Qt.AlignVCenter)

            # Give numeric controls a little more width than buttons without bunching
            # everything on the left. This uses the available right-side space.
            controls.setColumnStretch(col, 2 if col >= 4 else 1)

        bottom_layout.addLayout(controls)
        main_layout.addWidget(bottom_panel, stretch=0)

        self.connect_manual_range_signals()
        self.setCentralWidget(central)

    # -----------------------------------------------------
    # Control callbacks
    # -----------------------------------------------------

    def connect_serial(self):
        try:
            self.reader.open()
            self.is_running = True
            self.pause_button.setEnabled(True)
            self.status_label.setText(f"Connected to {self.serial_port} at {BAUD_RATE} baud")
        except serial.SerialException as e:
            self.is_running = False
            self.pause_button.setEnabled(False)
            self.status_label.setText(f"Serial connection failed: {e}")

    def toggle_pause(self):
        self.is_running = not self.is_running
        self.pause_button.setText("Resume" if not self.is_running else "Pause")

    def reset_processing(self):
        for processor in self.processors.values():
            processor.reset()

        self.reader.reset_counters()
        self.t_display.clear()
        for buffers in self.data.values():
            buffers.raw.clear()
            buffers.baseline.clear()
            buffers.envelope.clear()
            buffers.rms.clear()
            buffers.threshold.clear()
            buffers.active.clear()

        self.latest_samples = {"a0": None, "a1": None}
        self.reset_axis_memory()

        self.status_label.setText("Processing and plot buffers reset")

    def reset_plot_scale(self):
        self.auto_y_scale_enabled = True
        self.auto_y_checkbox.blockSignals(True)
        self.auto_y_checkbox.setChecked(True)
        self.auto_y_checkbox.blockSignals(False)
        self.apply_auto_y_ranges()
        self.status_label.setText("Auto Y scaling resumed using the current visible signal range")

    def on_auto_y_scale_toggled(self, checked):
        self.auto_y_scale_enabled = bool(checked)
        if self.auto_y_scale_enabled:
            self.apply_auto_y_ranges()
            self.status_label.setText("Auto Y scaling enabled")
        else:
            self.status_label.setText("Auto Y scaling disabled; manual Y zoom/pan is preserved")

    def on_threshold_a0_changed(self, value):
        self.processors["a0"].set_threshold(float(value))
        if self.auto_y_scale_enabled:
            self.apply_auto_y_ranges()

    def on_threshold_a1_changed(self, value):
        self.processors["a1"].set_threshold(float(value))
        if self.auto_y_scale_enabled:
            self.apply_auto_y_ranges()

    def on_rms_changed(self, value):
        for processor in self.processors.values():
            processor.set_rms_window_s(float(value))

    def on_envelope_changed(self, value):
        for processor in self.processors.values():
            processor.set_envelope_tau_s(float(value))

    def on_baseline_changed(self, value):
        for processor in self.processors.values():
            processor.set_baseline_tau_s(float(value))

    # -----------------------------------------------------
    # Main loop
    # -----------------------------------------------------

    def update_loop(self):
        if not self.is_running:
            return

        raw_samples = self.reader.read_available_samples(max_lines_per_call=SERIAL_MAX_LINES_PER_UPDATE)

        for raw_pair in raw_samples:
            sample_a0 = self.processors["a0"].process(
                raw_pair.time_s,
                raw_pair.a0_adc,
                raw_pair.a0_voltage_v,
            )
            sample_a1 = self.processors["a1"].process(
                raw_pair.time_s,
                raw_pair.a1_adc,
                raw_pair.a1_voltage_v,
            )
            self.append_sample(raw_pair.time_s, sample_a0, sample_a1)

        self.trim_old_samples()
        self.update_plots()

        now_s = time.perf_counter()

        if self.auto_y_scale_enabled and now_s - self.last_y_axis_update_s >= Y_AXIS_UPDATE_INTERVAL_S:
            self.apply_auto_y_ranges()
            self.last_y_axis_update_s = now_s

        if now_s - self.last_status_update_s >= STATUS_UPDATE_INTERVAL_S:
            self.update_status_label()
            self.last_status_update_s = now_s

    def append_sample(self, arduino_time_s: float, sample_a0: EMGSample, sample_a1: EMGSample):
        self.t_display.append(arduino_time_s)

        self.append_channel_sample("a0", sample_a0)
        self.append_channel_sample("a1", sample_a1)

        self.latest_samples["a0"] = sample_a0
        self.latest_samples["a1"] = sample_a1

    def append_channel_sample(self, key: str, s: EMGSample):
        buffers = self.data[key]
        buffers.raw.append(s.raw_adc)
        buffers.baseline.append(s.baseline_adc)
        buffers.envelope.append(s.envelope_adc)
        buffers.rms.append(s.rms_adc)
        buffers.threshold.append(s.threshold_adc)
        buffers.active.append(s.active)

    def trim_old_samples(self):
        if not self.t_display:
            return

        latest_time_s = self.t_display[-1]
        min_time_s = latest_time_s - VISIBLE_TIME_WINDOW_S

        while self.t_display and self.t_display[0] < min_time_s:
            self.t_display.popleft()
            for buffers in self.data.values():
                buffers.raw.popleft()
                buffers.baseline.popleft()
                buffers.envelope.popleft()
                buffers.rms.popleft()
                buffers.threshold.popleft()
                buffers.active.popleft()

    # -----------------------------------------------------
    # Axis management
    # -----------------------------------------------------

    def update_axis_memory(self):
        # Historical peak-memory scaling was intentionally retired because it made
        # envelope plots look locked after a single spike. This method remains as a
        # harmless compatibility shim.
        return

    def visible_array(self, values, n_points: int):
        if not values or n_points <= 0:
            return None
        return np.fromiter(values, dtype=float, count=n_points)

    def set_plot_y_range(self, plot, bottom: float, top: float):
        if top <= bottom:
            top = bottom + 1.0
        plot.setYRange(float(bottom), float(top), padding=0.0)

    def apply_auto_y_ranges(self):
        if not self.t_display:
            return

        n_points = len(self.t_display)
        self._programmatic_range_update = True

        try:
            for key, _, _ in CHANNELS:
                buffers = self.data[key]
                if not buffers.raw:
                    continue

                raw_arr = self.visible_array(buffers.raw, n_points)
                baseline_arr = self.visible_array(buffers.baseline, n_points)
                env_arr = self.visible_array(buffers.envelope, n_points)
                rms_arr = self.visible_array(buffers.rms, n_points)

                if raw_arr is None or baseline_arr is None or env_arr is None or rms_arr is None:
                    continue

                # Raw plot: visible-window min/max only. No historical lock.
                raw_bottom = float(min(np.min(raw_arr), np.min(baseline_arr)))
                raw_top = float(max(np.max(raw_arr), np.max(baseline_arr)))
                raw_span = max(MIN_RAW_Y_SPAN, raw_top - raw_bottom)
                raw_margin = RAW_Y_MARGIN_FRACTION * raw_span
                raw_mid = 0.5 * (raw_bottom + raw_top)

                if raw_top - raw_bottom < MIN_RAW_Y_SPAN:
                    raw_bottom = raw_mid - 0.5 * MIN_RAW_Y_SPAN
                    raw_top = raw_mid + 0.5 * MIN_RAW_Y_SPAN

                self.set_plot_y_range(
                    self.plots[key]["raw"],
                    raw_bottom - raw_margin,
                    raw_top + raw_margin,
                )

                # Envelope/RMS plot: visible-window max only. Include threshold so
                # the threshold line remains visible, but do not preserve old spikes.
                threshold_value = float(self.processors[key].threshold_adc)
                visible_env_max = float(max(np.max(env_arr), np.max(rms_arr), threshold_value))
                env_top = max(MIN_ENV_Y_RANGE, visible_env_max * ENV_Y_TOP_MARGIN)

                self.set_plot_y_range(self.plots[key]["env"], 0.0, env_top)
                self.set_plot_y_range(self.plots[key]["active"], ACTIVE_Y_BOTTOM, ACTIVE_Y_TOP)

        finally:
            self._programmatic_range_update = False

    def apply_fixed_y_ranges(self):
        # Compatibility wrapper for older callbacks/tests.
        self.apply_auto_y_ranges()

    # -----------------------------------------------------
    # Plot update
    # -----------------------------------------------------

    def render_indices(self, n_points: int):
        if n_points <= MAX_RENDER_POINTS_PER_CURVE:
            return slice(None)

        stride = max(1, int(math.ceil(n_points / MAX_RENDER_POINTS_PER_CURVE)))
        idx = np.arange(0, n_points, stride, dtype=np.int64)

        # Always include the newest point so the right edge remains responsive.
        if idx[-1] != n_points - 1:
            idx = np.append(idx, n_points - 1)

        return idx

    def update_plots(self):
        if not self.t_display:
            return

        n_points = len(self.t_display)
        idx = self.render_indices(n_points)
        t_full = np.fromiter(self.t_display, dtype=float, count=n_points)
        x = t_full[idx]

        latest_time_s = t_full[-1]
        view_left_s = latest_time_s - VISIBLE_TIME_WINDOW_S
        view_right_s = latest_time_s

        for key, _, _ in CHANNELS:
            buffers = self.data[key]

            raw = np.fromiter(buffers.raw, dtype=float, count=n_points)[idx]
            baseline = np.fromiter(buffers.baseline, dtype=float, count=n_points)[idx]
            envelope = np.fromiter(buffers.envelope, dtype=float, count=n_points)[idx]
            rms = np.fromiter(buffers.rms, dtype=float, count=n_points)[idx]
            active = np.fromiter(buffers.active, dtype=float, count=n_points)[idx]

            self.curves[key]["raw"].setData(x, raw)
            self.curves[key]["baseline"].setData(x, baseline)

            self.curves[key]["envelope"].setData(x, envelope)
            self.curves[key]["rms"].setData(x, rms)

            threshold_value = self.processors[key].threshold_adc
            self.curves[key]["threshold"].setData(
                [view_left_s, view_right_s],
                [threshold_value, threshold_value],
            )

            self.curves[key]["active"].setData(x, active)

            # Only the raw plot needs range updates; env/active are X-linked.
            self.plots[key]["raw"].setXRange(view_left_s, view_right_s, padding=0.0)

    # -----------------------------------------------------
    # Status
    # -----------------------------------------------------

    def update_status_label(self):
        s0 = self.latest_samples.get("a0")
        s1 = self.latest_samples.get("a1")

        if s0 is None or s1 is None:
            return

        self.status_label.setText(
            f"Connected | "
            f"A0 raw={s0.raw_adc:.0f} ADC V={s0.voltage_v:.3f} env={s0.envelope_adc:.1f} rms={s0.rms_adc:.1f} active={s0.active} | "
            f"A1 raw={s1.raw_adc:.0f} ADC V={s1.voltage_v:.3f} env={s1.envelope_adc:.1f} rms={s1.rms_adc:.1f} active={s1.active} | "
            f"fs≈{min(s0.sample_rate_hz, s1.sample_rate_hz):.1f} Hz | "
            f"skipped={self.reader.dropped_or_skipped_samples} | "
            f"bad_lines={self.reader.bad_lines}"
        )

    def closeEvent(self, event):
        self.reader.close()
        event.accept()


# =========================================================
# MAIN
# =========================================================

def parse_args():
    parser = argparse.ArgumentParser(description="Dual Olimex EMG A0/A1 serial plotter")
    parser.add_argument(
        "--port",
        default=DEFAULT_SERIAL_PORT,
        help=f"Serial port, default: {DEFAULT_SERIAL_PORT}"
    )
    return parser.parse_args()


def main():
    args = parse_args()

    app = QtWidgets.QApplication([sys.argv[0]])

    pg.setConfigOptions(antialias=False)

    window = EMGGui(serial_port=args.port)
    window.resize(1500, 900)
    window.show()

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
