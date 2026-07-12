import sys
import serial
from PyQt5 import QtWidgets, QtCore
import pyqtgraph as pg


# =========================================================
# CONFIG
# =========================================================
SERIAL_PORT = "COM3"
BAUD_RATE = 115200

UPDATE_INTERVAL_MS = 20
CALIB_SAMPLES = 50          # 0.5 sec @ 100 Hz
Y_MARGIN = 5

VISIBLE_TIME_WINDOW = 20.0  # seconds shown on screen
# =========================================================


class KneePhiViewer(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()

        self.ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
        self.ser.reset_input_buffer()

        # Data storage
        self.time_data = []
        self.thigh_pitch_data = []
        self.shank_pitch_data = []
        self.knee_phi_data = []

        # Time normalization
        self.start_time = None

        # State
        self.paused = False
        self.knee_phi_offset = 0.0
        self.calib_active = False
        self.calib_buffer = []

        # Y ranges: expand only
        self.y_ranges = {
            "thigh": {"min": None, "max": None},
            "shank": {"min": None, "max": None},
            "knee": {"min": None, "max": None},
        }

        # Window
        self.setWindowTitle("Knee Phi Viewer")
        self.resize(1200, 900)

        main_layout = QtWidgets.QVBoxLayout(self)

        # Buttons
        button_layout = QtWidgets.QHBoxLayout()
        main_layout.addLayout(button_layout)

        self.btn_reset = QtWidgets.QPushButton("Reset")
        self.btn_reset.clicked.connect(self.reset_data)
        button_layout.addWidget(self.btn_reset)

        self.btn_pause = QtWidgets.QPushButton("Pause")
        self.btn_pause.clicked.connect(self.toggle_pause)
        button_layout.addWidget(self.btn_pause)

        self.btn_calibrate = QtWidgets.QPushButton("Calibrate Straight Leg (0.5s)")
        self.btn_calibrate.clicked.connect(self.start_calibration)
        button_layout.addWidget(self.btn_calibrate)

        # Plots
        self.graphics = pg.GraphicsLayoutWidget()
        main_layout.addWidget(self.graphics)

        self.plot_thigh = self.graphics.addPlot(row=0, col=0, title="Thigh IMU Pitch Angle")
        self.setup_plot(self.plot_thigh)
        self.curve_thigh = self.plot_thigh.plot(pen="c")

        self.plot_shank = self.graphics.addPlot(row=1, col=0, title="Shank IMU Pitch Angle")
        self.setup_plot(self.plot_shank)
        self.curve_shank = self.plot_shank.plot(pen="m")

        self.plot_knee = self.graphics.addPlot(row=2, col=0, title="Knee Angle Phi - Paper Convention")
        self.setup_plot(self.plot_knee)
        self.curve_knee = self.plot_knee.plot(pen="y")

        # Timer
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_data)
        self.timer.start(UPDATE_INTERVAL_MS)

    # =====================================================
    # PLOT SETUP
    # =====================================================
    def setup_plot(self, plot):
        plot.showGrid(x=True, y=True)
        plot.setLabel("bottom", "Time (s)")
        plot.setLabel("left", "Angle (deg)")
        plot.disableAutoRange()

    # =====================================================
    # BUTTONS
    # =====================================================
    def reset_data(self):
        self.time_data.clear()
        self.thigh_pitch_data.clear()
        self.shank_pitch_data.clear()
        self.knee_phi_data.clear()

        self.start_time = None

        for key in self.y_ranges:
            self.y_ranges[key]["min"] = None
            self.y_ranges[key]["max"] = None

        self.calib_active = False
        self.calib_buffer.clear()

        self.curve_thigh.setData([], [])
        self.curve_shank.setData([], [])
        self.curve_knee.setData([], [])

        self.ser.reset_input_buffer()

    def toggle_pause(self):
        self.paused = not self.paused
        self.btn_pause.setText("Resume" if self.paused else "Pause")

        if not self.paused:
            self.ser.reset_input_buffer()

    def start_calibration(self):
        self.calib_active = True
        self.calib_buffer = []

    # =====================================================
    # SERIAL
    # =====================================================
    def parse_line(self, line):
        try:
            t_raw, thigh_pitch, shank_pitch, knee_phi_raw = map(float, line.split(","))
            return t_raw, thigh_pitch, shank_pitch, knee_phi_raw
        except Exception:
            return None

    # =====================================================
    # AXES
    # =====================================================
    def update_single_y_range(self, plot, key, data):
        if not data:
            return

        current_min = min(data)
        current_max = max(data)

        if self.y_ranges[key]["min"] is None or current_min < self.y_ranges[key]["min"]:
            self.y_ranges[key]["min"] = current_min

        if self.y_ranges[key]["max"] is None or current_max > self.y_ranges[key]["max"]:
            self.y_ranges[key]["max"] = current_max

        ymin = self.y_ranges[key]["min"]
        ymax = self.y_ranges[key]["max"]

        if ymin == ymax:
            ymin -= 1
            ymax += 1

        plot.setYRange(ymin - Y_MARGIN, ymax + Y_MARGIN, padding=0)

    def update_x_ranges(self):
        if not self.time_data:
            return

        latest_time = self.time_data[-1]
        x_min = max(0, latest_time - VISIBLE_TIME_WINDOW)
        x_max = max(VISIBLE_TIME_WINDOW, latest_time)

        self.plot_thigh.setXRange(x_min, x_max, padding=0)
        self.plot_shank.setXRange(x_min, x_max, padding=0)
        self.plot_knee.setXRange(x_min, x_max, padding=0)

    # =====================================================
    # MAIN UPDATE
    # =====================================================
    def update_data(self):
        if self.paused:
            return

        new_data_received = False

        while self.ser.in_waiting:
            line = self.ser.readline().decode(errors="ignore").strip()
            parsed = self.parse_line(line)

            if not parsed:
                continue

            t_raw, thigh_pitch, shank_pitch, knee_phi_raw = parsed

            # Make time start from 0 at first valid Python read
            if self.start_time is None:
                self.start_time = t_raw

            t = t_raw - self.start_time

            # Calibration: straight leg -> 180 deg
            if self.calib_active:
                self.calib_buffer.append(knee_phi_raw)

                if len(self.calib_buffer) >= CALIB_SAMPLES:
                    avg_phi = sum(self.calib_buffer) / len(self.calib_buffer)
                    self.knee_phi_offset = 180.0 - avg_phi
                    self.calib_active = False

            knee_phi = knee_phi_raw + self.knee_phi_offset

            self.time_data.append(t)
            self.thigh_pitch_data.append(thigh_pitch)
            self.shank_pitch_data.append(shank_pitch)
            self.knee_phi_data.append(knee_phi)

            new_data_received = True

        if not new_data_received:
            return

        # Show only recent data for speed, but keep all stored
        latest_time = self.time_data[-1]
        visible_start = max(0, latest_time - VISIBLE_TIME_WINDOW)

        start_index = 0
        for i, t in enumerate(self.time_data):
            if t >= visible_start:
                start_index = i
                break

        t_visible = self.time_data[start_index:]
        thigh_visible = self.thigh_pitch_data[start_index:]
        shank_visible = self.shank_pitch_data[start_index:]
        knee_visible = self.knee_phi_data[start_index:]

        self.curve_thigh.setData(t_visible, thigh_visible)
        self.curve_shank.setData(t_visible, shank_visible)
        self.curve_knee.setData(t_visible, knee_visible)

        self.update_x_ranges()

        # Y range still based on all stored data
        self.update_single_y_range(self.plot_thigh, "thigh", self.thigh_pitch_data)
        self.update_single_y_range(self.plot_shank, "shank", self.shank_pitch_data)
        self.update_single_y_range(self.plot_knee, "knee", self.knee_phi_data)
        # current values (last sample)
        thigh_cur = self.thigh_pitch_data[-1]
        shank_cur = self.shank_pitch_data[-1]
        knee_cur  = self.knee_phi_data[-1]

        # update titles with live values
        self.plot_thigh.setTitle(f"Thigh IMU Pitch Angle | {thigh_cur:.1f}°")
        self.plot_shank.setTitle(f"Shank IMU Pitch Angle | {shank_cur:.1f}°")
        self.plot_knee.setTitle(f"Knee Angle Phi | {knee_cur:.1f}°")

    # =====================================================
    # EXIT
    # =====================================================
    def closeEvent(self, event):
        if self.ser.is_open:
            self.ser.close()
        event.accept()


# =========================================================
# MAIN
# =========================================================
if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    window = KneePhiViewer()
    window.show()
    sys.exit(app.exec_())