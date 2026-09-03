import argparse
import sys
import time
import math
from collections import deque
from dataclasses import dataclass

import numpy as np
import serial

from PyQt5 import QtCore, QtWidgets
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
SERIAL_MAX_LINES_PER_UPDATE = 1000
SERIAL_MAX_BYTES_PER_UPDATE = 131072
BUFFER_GUARD_TIME_S = 2.0
MAX_BUFFER_SAMPLES = int(math.ceil((VISIBLE_TIME_WINDOW_S + BUFFER_GUARD_TIME_S) * EXPECTED_SAMPLE_RATE_HZ * 1.25))

# Processing defaults
BASELINE_TIME_CONSTANT_S = 2.0
RMS_WINDOW_S = 0.200
DEFAULT_THRESHOLD_A0_ADC = 250.0
DEFAULT_THRESHOLD_A1_ADC = 250.0

# Axis scaling
Y_MARGIN = 1.15
MIN_RAW_Y_SPAN = 100.0
MIN_RMS_Y_RANGE = 100.0

STATUS_UPDATE_INTERVAL_S = 0.200
Y_AXIS_UPDATE_INTERVAL_S = 0.500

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
    rms_adc: float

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
    rms: deque
    threshold: deque
    active: deque


@dataclass
class AxisMemory:
    raw_min_seen: float | None = None
    raw_max_seen: float | None = None
    rms_max_seen: float = MIN_RMS_Y_RANGE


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

        self._rx_buffer = bytearray()
        self._last_raw_time_us = None
        self._time_wrap_offset_us = 0

    def open(self):
        self.ser = serial.Serial(self.port, self.baud_rate, timeout=0.001)
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        self._rx_buffer.clear()
        self.reset_timestamp_state()

    def close(self):
        if self.ser is not None and self.ser.is_open:
            self.ser.close()

    def reset_timestamp_state(self):
        self._last_raw_time_us = None
        self._time_wrap_offset_us = 0

    def reset_counters(self):
        self.last_sample_index = None
        self.dropped_or_skipped_samples = 0
        self.bad_lines = 0
        self._rx_buffer.clear()
        self.reset_timestamp_state()

    def discard_pending_input(self):
        if self.ser is not None and self.ser.is_open:
            self.ser.reset_input_buffer()
        self._rx_buffer.clear()

    def _unwrap_time_us(self, raw_time_us: int) -> int:
        # Arduino micros() is uint32 and wraps about every 71.6 minutes.
        if self._last_raw_time_us is not None:
            if raw_time_us < self._last_raw_time_us and (self._last_raw_time_us - raw_time_us) > (1 << 31):
                self._time_wrap_offset_us += 1 << 32
        self._last_raw_time_us = raw_time_us
        return self._time_wrap_offset_us + raw_time_us

    def read_available_samples(self, max_lines_per_call=2000):
        samples = []
        if self.ser is None or not self.ser.is_open:
            return samples

        try:
            available = self.ser.in_waiting
            if available > 0:
                self._rx_buffer.extend(
                    self.ser.read(min(available, SERIAL_MAX_BYTES_PER_UPDATE))
                )
        except serial.SerialException:
            return samples

        lines_read = 0
        while lines_read < max_lines_per_call:
            newline_pos = self._rx_buffer.find(b"\n")
            if newline_pos < 0:
                break

            raw_line = bytes(self._rx_buffer[:newline_pos])
            del self._rx_buffer[:newline_pos + 1]
            lines_read += 1

            try:
                line = raw_line.decode("utf-8", errors="ignore").strip()
                if not line or line.startswith("#") or any(ch.isalpha() for ch in line):
                    continue

                parts = line.split(",")
                if len(parts) != 4:
                    self.bad_lines += 1
                    continue

                sample_index = int(parts[0])
                raw_time_us = int(parts[1])
                a0_adc = int(parts[2])
                a1_adc = int(parts[3])

                if not (0 <= a0_adc <= ADC_MAX and 0 <= a1_adc <= ADC_MAX and raw_time_us >= 0):
                    self.bad_lines += 1
                    continue

                if self.last_sample_index is not None:
                    expected_next = self.last_sample_index + 1
                    if sample_index > expected_next:
                        self.dropped_or_skipped_samples += sample_index - expected_next
                self.last_sample_index = sample_index

                time_s = self._unwrap_time_us(raw_time_us) / 1_000_000.0
                a0_voltage_v = (a0_adc * ADC_REF_VOLTAGE) / ADC_MAX
                a1_voltage_v = (a1_adc * ADC_REF_VOLTAGE) / ADC_MAX

                samples.append(DualRawSample(
                    time_s=time_s,
                    a0_adc=float(a0_adc),
                    a1_adc=float(a1_adc),
                    a0_voltage_v=a0_voltage_v,
                    a1_voltage_v=a1_voltage_v,
                ))
            except ValueError:
                self.bad_lines += 1

        if len(self._rx_buffer) > SERIAL_MAX_BYTES_PER_UPDATE:
            self._rx_buffer.clear()
            self.bad_lines += 1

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
        -> RMS over fixed time window
        -> RMS threshold activation
    """

    def __init__(
        self,
        expected_sample_rate_hz=EXPECTED_SAMPLE_RATE_HZ,
        baseline_tau_s=BASELINE_TIME_CONSTANT_S,
        rms_window_s=RMS_WINDOW_S,
        threshold_adc=DEFAULT_THRESHOLD_A0_ADC,
    ):
        self.expected_sample_rate_hz = expected_sample_rate_hz
        self.baseline_tau_s = baseline_tau_s
        self.rms_window_s = rms_window_s
        self.threshold_adc = threshold_adc

        self.baseline_adc = None

        self.rms_window_size = max(1, int(round(rms_window_s * expected_sample_rate_hz)))
        self.rms_buffer = deque(maxlen=self.rms_window_size)
        self.rms_sum_squares = 0.0

        self.last_time_s = None
        self.sample_rate_hz = 0.0

    def reset(self):
        self.baseline_adc = None
        self.rms_buffer.clear()
        self.rms_sum_squares = 0.0
        self.last_time_s = None
        self.sample_rate_hz = 0.0

    def set_threshold(self, threshold_adc: float):
        self.threshold_adc = threshold_adc

    def set_rms_window_s(self, rms_window_s: float):
        self.rms_window_s = max(0.02, rms_window_s)
        self.rms_window_size = max(
            1,
            int(round(self.rms_window_s * self.expected_sample_rate_hz))
        )

        old_values = list(self.rms_buffer)[-self.rms_window_size:]
        self.rms_buffer = deque(old_values, maxlen=self.rms_window_size)
        self.rms_sum_squares = float(sum(old_values))

    def set_baseline_tau_s(self, tau_s: float):
        self.baseline_tau_s = max(0.05, tau_s)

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
        # ---------- RMS ----------
        # Running sum avoids per-sample numpy/deque conversion. This matters when the GUI
        # is also refreshing continuously.
        squared = centered_adc * centered_adc
        if len(self.rms_buffer) == self.rms_buffer.maxlen:
            self.rms_sum_squares -= self.rms_buffer[0]
        self.rms_buffer.append(squared)
        self.rms_sum_squares += squared
        rms_adc = math.sqrt(self.rms_sum_squares / len(self.rms_buffer)) if self.rms_buffer else 0.0

        # Activation is based only on the RMS value.
        active = 1 if rms_adc >= self.threshold_adc else 0

        return EMGSample(
            time_s=time_s,
            raw_adc=raw_adc,
            voltage_v=voltage_v,
            baseline_adc=self.baseline_adc,
            centered_adc=centered_adc,
            rms_adc=rms_adc,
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
        self.t_display = deque(maxlen=MAX_BUFFER_SAMPLES)

        # Per-channel data buffers.
        self.data = {
            key: ChannelBuffers(
                raw=deque(maxlen=MAX_BUFFER_SAMPLES),
                baseline=deque(maxlen=MAX_BUFFER_SAMPLES),
                rms=deque(maxlen=MAX_BUFFER_SAMPLES),
                threshold=deque(maxlen=MAX_BUFFER_SAMPLES),
                active=deque(maxlen=MAX_BUFFER_SAMPLES),
            )
            for key, _, _ in CHANNELS
        }

        self.latest_samples = {"a0": None, "a1": None}
        self.last_status_update_s = 0.0
        self.last_y_axis_update_s = 0.0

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
        box = QtWidgets.QVBoxLayout()

        title_label = QtWidgets.QLabel(title)
        title_label.setAlignment(QtCore.Qt.AlignCenter)
        title_label.setStyleSheet("font-size: 11px; color: black;")

        explanation_label = QtWidgets.QLabel(explanation)
        explanation_label.setAlignment(QtCore.Qt.AlignCenter)
        explanation_label.setWordWrap(True)
        explanation_label.setStyleSheet("font-size: 10px; color: black;")

        box.addWidget(title_label)
        box.addWidget(spinbox)
        box.addWidget(explanation_label)

        wrapper = QtWidgets.QWidget()
        wrapper.setLayout(box)
        return wrapper

    def reset_axis_memory(self):
        self.axis_memory = {key: AxisMemory() for key, _, _ in CHANNELS}

    # -----------------------------------------------------
    # UI construction
    # -----------------------------------------------------

    def _build_ui(self):
        central = QtWidgets.QWidget()
        main_layout = QtWidgets.QVBoxLayout(central)

        controls = QtWidgets.QHBoxLayout()

        self.pause_button = QtWidgets.QPushButton("Pause")
        self.pause_button.clicked.connect(self.toggle_pause)
        self.pause_button.setEnabled(False)

        self.reset_processing_button = QtWidgets.QPushButton("Reset Processing")
        self.reset_processing_button.clicked.connect(self.reset_processing)

        self.reset_scale_button = QtWidgets.QPushButton("Reset Plot Scale")
        self.reset_scale_button.clicked.connect(self.reset_plot_scale)

        self.threshold_a0_spin = QtWidgets.QDoubleSpinBox()
        self.threshold_a0_spin.setRange(0.0, 10000.0)
        self.threshold_a0_spin.setValue(DEFAULT_THRESHOLD_A0_ADC)
        self.threshold_a0_spin.setSingleStep(10.0)
        self.threshold_a0_spin.setSuffix(" ADC")
        self.threshold_a0_spin.valueChanged.connect(self.on_threshold_a0_changed)

        self.threshold_a1_spin = QtWidgets.QDoubleSpinBox()
        self.threshold_a1_spin.setRange(0.0, 10000.0)
        self.threshold_a1_spin.setValue(DEFAULT_THRESHOLD_A1_ADC)
        self.threshold_a1_spin.setSingleStep(10.0)
        self.threshold_a1_spin.setSuffix(" ADC")
        self.threshold_a1_spin.valueChanged.connect(self.on_threshold_a1_changed)

        self.rms_spin = QtWidgets.QDoubleSpinBox()
        self.rms_spin.setRange(0.02, 2.0)
        self.rms_spin.setValue(RMS_WINDOW_S)
        self.rms_spin.setSingleStep(0.02)
        self.rms_spin.setSuffix(" s")
        self.rms_spin.valueChanged.connect(self.on_rms_changed)

        self.baseline_spin = QtWidgets.QDoubleSpinBox()
        self.baseline_spin.setRange(0.1, 10.0)
        self.baseline_spin.setValue(BASELINE_TIME_CONSTANT_S)
        self.baseline_spin.setSingleStep(0.1)
        self.baseline_spin.setSuffix(" s")
        self.baseline_spin.valueChanged.connect(self.on_baseline_changed)

        controls.addWidget(self.pause_button)
        controls.addWidget(self.reset_processing_button)
        controls.addWidget(self.reset_scale_button)

        controls.addWidget(
            self.make_spin_control(
                "Threshold A0",
                self.threshold_a0_spin,
                "RMS threshold for activation on A0"
            )
        )

        controls.addWidget(
            self.make_spin_control(
                "Threshold A1",
                self.threshold_a1_spin,
                "RMS threshold for activation on A1"
            )
        )

        controls.addWidget(
            self.make_spin_control(
                "RMS window",
                self.rms_spin,
                "↑ smoother but slower\n↓ faster but noisier"
            )
        )

        controls.addWidget(
            self.make_spin_control(
                "Baseline τ",
                self.baseline_spin,
                "↑ slower drift correction\n↓ follows drift faster"
            )
        )

        main_layout.addLayout(controls)

        self.status_label = QtWidgets.QLabel("Connecting...")
        main_layout.addWidget(self.status_label)

        # ---------- Colors ----------
        self.color_raw = (255, 255, 255)
        self.color_baseline = (255, 180, 0)
        self.color_rms = (255, 80, 80)
        self.color_threshold = (255, 255, 0)
        self.color_active = (0, 255, 255)

        self.pen_raw = pg.mkPen(color=self.color_raw, width=1.2)
        self.pen_baseline = pg.mkPen(color=self.color_baseline, width=2.0)
        self.pen_rms = pg.mkPen(color=self.color_rms, width=2.0)
        self.pen_threshold = pg.mkPen(
            color=self.color_threshold,
            width=1.5,
            style=QtCore.Qt.DashLine
        )
        self.pen_active = pg.mkPen(color=self.color_active, width=2.0)

        raw_label = self.span("raw", self.color_raw)
        baseline_label = self.span("baseline", self.color_baseline)
        rms_label = self.span("RMS", self.color_rms)
        threshold_label = self.span("threshold", self.color_threshold)
        active_label = self.span("active", self.color_active)

        # ---------- Plots ----------
        self.graphics = pg.GraphicsLayoutWidget()
        main_layout.addWidget(self.graphics)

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
            plot_raw.setLabel("bottom", "Time", units="s")
            plot_raw.setLabel("left", f"{pin_name} ADC")
            plot_raw.setXRange(-VISIBLE_TIME_WINDOW_S, 0.0, padding=0.0)
            curve_raw = plot_raw.plot(pen=self.pen_raw)
            curve_baseline = plot_raw.plot(pen=self.pen_baseline)

            plot_rms = self.graphics.addPlot(
                row=1,
                col=col,
                title=f"{title} RMS + Threshold | {rms_label}  {threshold_label}"
            )
            plot_rms.setLabel("bottom", "Time", units="s")
            plot_rms.setLabel("left", f"{pin_name} ADC")
            plot_rms.setXRange(-VISIBLE_TIME_WINDOW_S, 0.0, padding=0.0)
            curve_rms = plot_rms.plot(pen=self.pen_rms)
            curve_threshold = plot_rms.plot(pen=self.pen_threshold)

            plot_active = self.graphics.addPlot(
                row=2,
                col=col,
                title=f"{title} Activation State | {active_label}"
            )
            plot_active.setLabel("bottom", "Time", units="s")
            plot_active.setLabel("left", "Active")
            plot_active.setXRange(-VISIBLE_TIME_WINDOW_S, 0.0, padding=0.0)
            plot_active.setYRange(-0.2, 1.2, padding=0.0)
            curve_active = plot_active.plot(pen=self.pen_active)

            for curve in (curve_raw, curve_baseline, curve_rms, curve_threshold, curve_active):
                try:
                    curve.setClipToView(True)
                    curve.setDownsampling(auto=True, mode="peak")
                except Exception:
                    pass

            plot_rms.setXLink(plot_raw)
            plot_active.setXLink(plot_raw)

            self.plots[key]["raw"] = plot_raw
            self.plots[key]["rms_plot"] = plot_rms
            self.plots[key]["active"] = plot_active

            self.curves[key]["raw"] = curve_raw
            self.curves[key]["baseline"] = curve_baseline
            self.curves[key]["rms"] = curve_rms
            self.curves[key]["threshold"] = curve_threshold
            self.curves[key]["active"] = curve_active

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

        # Do not preserve a large serial backlog while paused. On resume, restart
        # the display and processing from fresh samples.
        if self.is_running:
            self.reader.discard_pending_input()
            self.reset_processing()
        else:
            self.reader.discard_pending_input()
            self.status_label.setText("Paused; incoming serial data is being discarded")

    def reset_processing(self):
        for processor in self.processors.values():
            processor.reset()

        self.reader.reset_counters()
        self.t_display.clear()
        for buffers in self.data.values():
            buffers.raw.clear()
            buffers.baseline.clear()
            buffers.rms.clear()
            buffers.threshold.clear()
            buffers.active.clear()

        self.latest_samples = {"a0": None, "a1": None}
        self.reset_axis_memory()

        self.status_label.setText("Processing and plot buffers reset")

    def reset_plot_scale(self):
        self.reset_axis_memory()
        self.update_axis_memory()
        self.apply_fixed_y_ranges()
        self.status_label.setText("Plot scale reset to current visible signal range")

    def on_threshold_a0_changed(self, value):
        self.processors["a0"].set_threshold(float(value))

    def on_threshold_a1_changed(self, value):
        self.processors["a1"].set_threshold(float(value))

    def on_rms_changed(self, value):
        for processor in self.processors.values():
            processor.set_rms_window_s(float(value))

    def on_baseline_changed(self, value):
        for processor in self.processors.values():
            processor.set_baseline_tau_s(float(value))

    # -----------------------------------------------------
    # Main loop
    # -----------------------------------------------------

    def update_loop(self):
        if not self.is_running:
            self.reader.discard_pending_input()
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

        if now_s - self.last_y_axis_update_s >= Y_AXIS_UPDATE_INTERVAL_S:
            self.update_axis_memory()
            self.apply_fixed_y_ranges()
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
                buffers.rms.popleft()
                buffers.threshold.popleft()
                buffers.active.popleft()

    # -----------------------------------------------------
    # Axis management
    # -----------------------------------------------------

    def update_axis_memory(self):
        for key, _, _ in CHANNELS:
            buffers = self.data[key]
            if not buffers.raw:
                continue

            raw_arr = np.array(buffers.raw)
            baseline_arr = np.array(buffers.baseline)
            rms_arr = np.array(buffers.rms)
            threshold_arr = np.array(buffers.threshold)

            current_raw_min = float(min(np.min(raw_arr), np.min(baseline_arr)))
            current_raw_max = float(max(np.max(raw_arr), np.max(baseline_arr)))

            memory = self.axis_memory[key]
            # Scale only from the currently retained display window. Old peaks are
            # deliberately forgotten together with old samples.
            memory.raw_min_seen = current_raw_min
            memory.raw_max_seen = current_raw_max
            memory.rms_max_seen = max(
                MIN_RMS_Y_RANGE,
                float(np.max(rms_arr)),
                float(np.max(threshold_arr)),
            )

    def apply_fixed_y_ranges(self):
        for key, _, _ in CHANNELS:
            memory = self.axis_memory[key]
            if memory.raw_min_seen is not None and memory.raw_max_seen is not None:
                raw_span = max(MIN_RAW_Y_SPAN, memory.raw_max_seen - memory.raw_min_seen)
                raw_margin = 0.10 * raw_span

                self.plots[key]["raw"].setYRange(
                    memory.raw_min_seen - raw_margin,
                    memory.raw_max_seen + raw_margin,
                    padding=0.0
                )

            rms_top = max(MIN_RMS_Y_RANGE, memory.rms_max_seen * Y_MARGIN)
            self.plots[key]["rms_plot"].setYRange(0.0, rms_top, padding=0.0)
            self.plots[key]["active"].setYRange(-0.2, 1.2, padding=0.0)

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
            rms = np.fromiter(buffers.rms, dtype=float, count=n_points)[idx]
            active = np.fromiter(buffers.active, dtype=float, count=n_points)[idx]

            self.curves[key]["raw"].setData(x, raw)
            self.curves[key]["baseline"].setData(x, baseline)

            self.curves[key]["rms"].setData(x, rms)

            threshold_value = self.processors[key].threshold_adc
            self.curves[key]["threshold"].setData(
                [view_left_s, view_right_s],
                [threshold_value, threshold_value],
            )

            self.curves[key]["active"].setData(x, active)

            # Only the raw plot needs range updates; RMS/active are X-linked.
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
            f"A0 raw={s0.raw_adc:.0f} ADC V={s0.voltage_v:.3f} rms={s0.rms_adc:.1f} active={s0.active} | "
            f"A1 raw={s1.raw_adc:.0f} ADC V={s1.voltage_v:.3f} rms={s1.rms_adc:.1f} active={s1.active} | "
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
