import sys
import time
from collections import deque
from dataclasses import dataclass

import numpy as np
import serial

from PyQt5 import QtCore, QtWidgets
import pyqtgraph as pg


# =========================================================
# CONFIG
# =========================================================

SERIAL_PORT = "COM3"
BAUD_RATE = 460800

ADC_BITS = 14
ADC_MAX = (1 << ADC_BITS) - 1
ADC_REF_VOLTAGE = 5.0

# Arduino:
# BAUD_RATE = 460800
# SAMPLE_INTERVAL_US = 2000  -> 500 Hz
EXPECTED_SAMPLE_RATE_HZ = 500.0

VISIBLE_TIME_WINDOW_S = 10.0

# 33 ms ≈ 30 FPS. Usually stable and natural.
GUI_UPDATE_INTERVAL_MS = 100

# Processing defaults
BASELINE_TIME_CONSTANT_S = 2.0
RMS_WINDOW_S = 0.200
ENVELOPE_TIME_CONSTANT_S = 0.150

DEFAULT_THRESHOLD_ADC = 250.0

# Axis scaling
Y_MARGIN = 1.15
MIN_RAW_Y_SPAN = 100.0
MIN_ENV_Y_RANGE = 100.0

STATUS_UPDATE_INTERVAL_S = 0.200
Y_AXIS_UPDATE_INTERVAL_S = 0.500


# =========================================================
# DATA STRUCTURE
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


# =========================================================
# SERIAL READER
# =========================================================

class SerialReader:
    """
    Strict parser for final Arduino format:

        sample_index,time_us,raw_adc
    """

    def __init__(self, port: str, baud_rate: int):
        self.port = port
        self.baud_rate = baud_rate
        self.ser = None

        self.last_sample_index = None
        self.dropped_or_skipped_samples = 0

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

                if any(ch.isalpha() for ch in line):
                    continue

                parts = line.split(",")

                if len(parts) != 3:
                    continue

                sample_index = int(parts[0])
                time_us = int(parts[1])
                raw_adc = int(parts[2])

                if raw_adc < 0 or raw_adc > ADC_MAX:
                    continue

                if time_us < 0:
                    continue

                if self.last_sample_index is not None:
                    expected_next = self.last_sample_index + 1
                    if sample_index > expected_next:
                        self.dropped_or_skipped_samples += sample_index - expected_next

                self.last_sample_index = sample_index

                time_s = time_us / 1_000_000.0
                voltage_v = (raw_adc * ADC_REF_VOLTAGE) / ADC_MAX

                samples.append((time_s, float(raw_adc), voltage_v))

            except ValueError:
                continue
            except serial.SerialException:
                break

        return samples


# =========================================================
# EMG PROCESSOR
# =========================================================

class EMGProcessor:
    """
    Signal processing remains in Python.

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
        threshold_adc=DEFAULT_THRESHOLD_ADC,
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

        self.last_time_s = None
        self.sample_rate_hz = 0.0

    def reset(self):
        self.baseline_adc = None
        self.envelope_adc = 0.0
        self.rms_buffer.clear()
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

    def set_envelope_tau_s(self, tau_s: float):
        self.envelope_tau_s = max(0.01, tau_s)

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
        rectified_adc = abs(centered_adc)

        # ---------- RMS ----------
        self.rms_buffer.append(centered_adc * centered_adc)
        rms_adc = float(np.sqrt(np.mean(self.rms_buffer))) if self.rms_buffer else 0.0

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
    def __init__(self):
        super().__init__()

        self.setWindowTitle("Olimex EMG Monitor - True Time Scrolling")

        self.reader = SerialReader(SERIAL_PORT, BAUD_RATE)
        self.processor = EMGProcessor()

        self.is_running = False

        # Arduino timestamp -> PC timestamp mapping.
        # Set once from first valid sample.
        self.display_time_offset = None

        # Data buffers
        self.t_display = deque()
        self.raw = deque()
        self.baseline = deque()
        self.envelope = deque()
        self.rms = deque()
        self.threshold = deque()
        self.active = deque()

        self.latest_sample = None
        self.last_status_update_s = 0.0
        self.last_y_axis_update_s = 0.0

        self.reset_axis_memory()

        self._build_ui()

        self.timer = QtCore.QTimer()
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
        self.raw_min_seen = None
        self.raw_max_seen = None
        self.env_max_seen = MIN_ENV_Y_RANGE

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

        self.threshold_spin = QtWidgets.QDoubleSpinBox()
        self.threshold_spin.setRange(0.0, 10000.0)
        self.threshold_spin.setValue(DEFAULT_THRESHOLD_ADC)
        self.threshold_spin.setSingleStep(10.0)
        self.threshold_spin.setSuffix(" ADC")
        self.threshold_spin.valueChanged.connect(self.on_threshold_changed)

        self.rms_spin = QtWidgets.QDoubleSpinBox()
        self.rms_spin.setRange(0.02, 2.0)
        self.rms_spin.setValue(RMS_WINDOW_S)
        self.rms_spin.setSingleStep(0.02)
        self.rms_spin.setSuffix(" s")
        self.rms_spin.valueChanged.connect(self.on_rms_changed)

        self.envelope_spin = QtWidgets.QDoubleSpinBox()
        self.envelope_spin.setRange(0.02, 2.0)
        self.envelope_spin.setValue(ENVELOPE_TIME_CONSTANT_S)
        self.envelope_spin.setSingleStep(0.02)
        self.envelope_spin.setSuffix(" s")
        self.envelope_spin.valueChanged.connect(self.on_envelope_changed)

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
                "Threshold",
                self.threshold_spin,
                "↑ needs stronger contraction\n↓ more sensitive/noisier"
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
                "Envelope τ",
                self.envelope_spin,
                "↑ smoother activation\n↓ faster response/jitter"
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
        main_layout.addWidget(self.graphics)

        self.plot_raw = self.graphics.addPlot(
            row=0,
            col=0,
            title=f"Raw ADC + Baseline | {raw_label}  {baseline_label}"
        )
        self.plot_raw.setLabel("bottom", "Time", units="s")
        self.plot_raw.setLabel("left", "ADC")
        self.plot_raw.setXRange(-VISIBLE_TIME_WINDOW_S, 0.0, padding=0.0)
        self.curve_raw = self.plot_raw.plot(pen=self.pen_raw)
        self.curve_baseline = self.plot_raw.plot(pen=self.pen_baseline)

        self.plot_env = self.graphics.addPlot(
            row=1,
            col=0,
            title=f"Envelope + RMS + Threshold | {envelope_label}  {rms_label}  {threshold_label}"
        )
        self.plot_env.setLabel("bottom", "Time", units="s")
        self.plot_env.setLabel("left", "ADC")
        self.plot_env.setXRange(-VISIBLE_TIME_WINDOW_S, 0.0, padding=0.0)
        self.curve_envelope = self.plot_env.plot(pen=self.pen_envelope)
        self.curve_rms = self.plot_env.plot(pen=self.pen_rms)
        self.curve_threshold = self.plot_env.plot(pen=self.pen_threshold)

        self.plot_active = self.graphics.addPlot(
            row=2,
            col=0,
            title=f"Muscle Activation State | {active_label}"
        )
        self.plot_active.setLabel("bottom", "Time", units="s")
        self.plot_active.setLabel("left", "Active")
        self.plot_active.setXRange(-VISIBLE_TIME_WINDOW_S, 0.0, padding=0.0)
        self.plot_active.setYRange(-0.2, 1.2, padding=0.0)
        self.curve_active = self.plot_active.plot(pen=self.pen_active)

        self.plot_env.setXLink(self.plot_raw)
        self.plot_active.setXLink(self.plot_raw)

        self.setCentralWidget(central)

    # -----------------------------------------------------
    # Control callbacks
    # -----------------------------------------------------

    def connect_serial(self):
        try:
            self.reader.open()
            self.is_running = True
            self.pause_button.setEnabled(True)
            self.status_label.setText(f"Connected to {SERIAL_PORT} at {BAUD_RATE} baud")
        except serial.SerialException as e:
            self.is_running = False
            self.pause_button.setEnabled(False)
            self.status_label.setText(f"Serial connection failed: {e}")

    def toggle_pause(self):
        self.is_running = not self.is_running
        self.pause_button.setText("Resume" if not self.is_running else "Pause")

    def reset_processing(self):
        self.processor.reset()
        self.reader.reset_counters()

        self.display_time_offset = None

        self.t_display.clear()
        self.raw.clear()
        self.baseline.clear()
        self.envelope.clear()
        self.rms.clear()
        self.threshold.clear()
        self.active.clear()

        self.latest_sample = None
        self.reset_axis_memory()

        self.status_label.setText("Processing and plot buffers reset")

    def reset_plot_scale(self):
        self.reset_axis_memory()
        self.update_axis_memory()
        self.apply_fixed_y_ranges()
        self.status_label.setText("Plot scale reset to current visible signal range")

    def on_threshold_changed(self, value):
        self.processor.set_threshold(float(value))

    def on_rms_changed(self, value):
        self.processor.set_rms_window_s(float(value))

    def on_envelope_changed(self, value):
        self.processor.set_envelope_tau_s(float(value))

    def on_baseline_changed(self, value):
        self.processor.set_baseline_tau_s(float(value))

    # -----------------------------------------------------
    # Main loop
    # -----------------------------------------------------

    def update_loop(self):
        if not self.is_running:
            return

        raw_samples = self.reader.read_available_samples()

        for time_s, raw_adc, voltage_v in raw_samples:
            sample = self.processor.process(time_s, raw_adc, voltage_v)
            self.append_sample(sample)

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

    def append_sample(self, s: EMGSample):
        # First valid sample defines mapping from Arduino time to PC time.
        if self.display_time_offset is None:
            self.display_time_offset = time.perf_counter() - s.time_s

        display_time_s = s.time_s + self.display_time_offset

        self.t_display.append(display_time_s)
        self.raw.append(s.raw_adc)
        self.baseline.append(s.baseline_adc)
        self.envelope.append(s.envelope_adc)
        self.rms.append(s.rms_adc)
        self.threshold.append(s.threshold_adc)
        self.active.append(s.active)

        self.latest_sample = s

    def trim_old_samples(self):
        if not self.t_display:
            return

        now_s = time.perf_counter()
        min_time_s = now_s - VISIBLE_TIME_WINDOW_S

        while self.t_display and self.t_display[0] < min_time_s:
            self.t_display.popleft()
            self.raw.popleft()
            self.baseline.popleft()
            self.envelope.popleft()
            self.rms.popleft()
            self.threshold.popleft()
            self.active.popleft()

    # -----------------------------------------------------
    # Axis management
    # -----------------------------------------------------

    def update_axis_memory(self):
        if not self.raw:
            return

        raw_arr = np.array(self.raw)
        baseline_arr = np.array(self.baseline)
        env_arr = np.array(self.envelope)
        rms_arr = np.array(self.rms)
        threshold_arr = np.array(self.threshold)

        current_raw_min = float(min(np.min(raw_arr), np.min(baseline_arr)))
        current_raw_max = float(max(np.max(raw_arr), np.max(baseline_arr)))

        if self.raw_min_seen is None:
            self.raw_min_seen = current_raw_min
        else:
            self.raw_min_seen = min(self.raw_min_seen, current_raw_min)

        if self.raw_max_seen is None:
            self.raw_max_seen = current_raw_max
        else:
            self.raw_max_seen = max(self.raw_max_seen, current_raw_max)

        self.env_max_seen = max(
            self.env_max_seen,
            float(np.max(env_arr)),
            float(np.max(rms_arr)),
            float(np.max(threshold_arr)),
        )

    def apply_fixed_y_ranges(self):
        if self.raw_min_seen is not None and self.raw_max_seen is not None:
            raw_span = max(MIN_RAW_Y_SPAN, self.raw_max_seen - self.raw_min_seen)
            raw_margin = 0.10 * raw_span

            self.plot_raw.setYRange(
                self.raw_min_seen - raw_margin,
                self.raw_max_seen + raw_margin,
                padding=0.0
            )

        env_top = max(MIN_ENV_Y_RANGE, self.env_max_seen * Y_MARGIN)
        self.plot_env.setYRange(0.0, env_top, padding=0.0)

        self.plot_active.setYRange(-0.2, 1.2, padding=0.0)

    # -----------------------------------------------------
    # Plot update
    # -----------------------------------------------------

    def update_plots(self):
        if not self.t_display:
            return

        now_s = time.perf_counter()

        t = np.array(self.t_display)
        x = t - now_s

        raw = np.array(self.raw)
        baseline = np.array(self.baseline)
        envelope = np.array(self.envelope)
        rms = np.array(self.rms)
        threshold = np.array(self.threshold)
        active = np.array(self.active)

        self.curve_raw.setData(x, raw)
        self.curve_baseline.setData(x, baseline)

        self.curve_envelope.setData(x, envelope)
        self.curve_rms.setData(x, rms)
        self.curve_threshold.setData(x, threshold)

        self.curve_active.setData(x, active)

        self.plot_raw.setXRange(-VISIBLE_TIME_WINDOW_S, 0.0, padding=0.0)

    # -----------------------------------------------------
    # Status
    # -----------------------------------------------------

    def update_status_label(self):
        if self.latest_sample is None:
            return

        s = self.latest_sample

        self.status_label.setText(
            f"Connected | "
            f"raw={s.raw_adc:.0f} ADC | "
            f"V={s.voltage_v:.3f} V | "
            f"envelope={s.envelope_adc:.1f} ADC | "
            f"rms={s.rms_adc:.1f} ADC | "
            f"active={s.active} | "
            f"fs≈{s.sample_rate_hz:.1f} Hz | "
            f"skipped={self.reader.dropped_or_skipped_samples}"
        )

    def closeEvent(self, event):
        self.reader.close()
        event.accept()


# =========================================================
# MAIN
# =========================================================

def main():
    app = QtWidgets.QApplication(sys.argv)

    pg.setConfigOptions(antialias=True)

    window = EMGGui()
    window.resize(1300, 850)
    window.show()

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()