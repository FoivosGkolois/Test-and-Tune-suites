"""
AS5600 Live Alignment GUI

Human-friendly live tool for mechanically centering an AS5600 magnet/sensor.
It consumes lines from firmware/as5600_live_alignment_tool.ino.

Usage:
    python tools/as5600_live_alignment_gui.py --port COM3
    python tools/as5600_live_alignment_gui.py --port COM3 --seconds 120

Requires:
    pip install pyserial
Tkinter is included with most Python installations.
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None

import tkinter as tk
from tkinter import ttk


@dataclass
class Sample:
    host_t: float
    ms: int
    ack: int
    md: int
    ml: int
    mh: int
    agc: int
    mag: int
    raw: int
    deg: float
    delta_raw: int
    quality: str


def parse_line(line: str) -> Optional[Sample]:
    line = line.strip()
    if not line.startswith("AS5600,"):
        return None
    parts = line.split(",")
    if len(parts) != 12:
        return None
    try:
        return Sample(
            host_t=time.time(),
            ms=int(parts[1]),
            ack=int(parts[2]),
            md=int(parts[3]),
            ml=int(parts[4]),
            mh=int(parts[5]),
            agc=int(parts[6]),
            mag=int(parts[7]),
            raw=int(parts[8]),
            deg=float(parts[9]),
            delta_raw=int(parts[10]),
            quality=parts[11],
        )
    except ValueError:
        return None


class AlignmentApp:
    def __init__(self, root: tk.Tk, port: str, baud: int, seconds: Optional[float], log_path: Optional[Path]):
        self.root = root
        self.port = port
        self.baud = baud
        self.seconds = seconds
        self.start_t = time.time()
        self.samples: deque[Sample] = deque(maxlen=120)  # 6 s at 20 Hz
        self.last_sample: Optional[Sample] = None
        self.last_good_beep_t = 0.0
        self.serial = None
        self.csv_file = None
        self.csv_writer = None

        if log_path:
            log_path.parent.mkdir(parents=True, exist_ok=True)
            self.csv_file = log_path.open("w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(["host_time", "ms", "ack", "MD", "ML", "MH", "AGC", "MAG", "RAW", "DEG", "DELTA_RAW", "QUALITY"])

        self.root.title("AS5600 Live Alignment")
        self.root.geometry("1100x720")
        self.root.configure(bg="#111111")
        self.root.minsize(900, 600)

        self._build_ui()
        self._connect_serial()
        self._poll_serial()
        self._refresh_ui()

    def _build_ui(self) -> None:
        self.status = tk.Label(
            self.root,
            text="CONNECTING",
            font=("Segoe UI", 54, "bold"),
            bg="#333333",
            fg="white",
            padx=20,
            pady=20,
        )
        self.status.pack(fill="x", padx=18, pady=(18, 10))

        self.instruction = tk.Label(
            self.root,
            text="Upload the standalone firmware, keep motor power disabled, then move the sensor mount slowly.",
            font=("Segoe UI", 24, "bold"),
            bg="#111111",
            fg="#eeeeee",
            wraplength=1000,
            justify="center",
            pady=10,
        )
        self.instruction.pack(fill="x", padx=20, pady=(0, 10))

        panel = tk.Frame(self.root, bg="#111111")
        panel.pack(fill="both", expand=True, padx=18, pady=10)

        left = tk.Frame(panel, bg="#1b1b1b")
        left.pack(side="left", fill="both", expand=True, padx=(0, 9))

        right = tk.Frame(panel, bg="#1b1b1b")
        right.pack(side="right", fill="both", expand=True, padx=(9, 0))

        self.angle_label = tk.Label(left, text="Angle: --.-°", font=("Consolas", 34, "bold"), bg="#1b1b1b", fg="white")
        self.angle_label.pack(anchor="w", padx=20, pady=(20, 10))

        self.raw_label = tk.Label(left, text="RAW: ----", font=("Consolas", 24), bg="#1b1b1b", fg="#dddddd")
        self.raw_label.pack(anchor="w", padx=20, pady=6)

        self.flags_label = tk.Label(left, text="MD -  ML -  MH -", font=("Consolas", 24), bg="#1b1b1b", fg="#dddddd")
        self.flags_label.pack(anchor="w", padx=20, pady=6)

        self.agc_label = tk.Label(left, text="AGC: ---", font=("Consolas", 24), bg="#1b1b1b", fg="#dddddd")
        self.agc_label.pack(anchor="w", padx=20, pady=6)

        self.mag_label = tk.Label(left, text="MAG: ----", font=("Consolas", 24), bg="#1b1b1b", fg="#dddddd")
        self.mag_label.pack(anchor="w", padx=20, pady=6)

        self.stability_label = tk.Label(left, text="Stability: --", font=("Consolas", 24), bg="#1b1b1b", fg="#dddddd")
        self.stability_label.pack(anchor="w", padx=20, pady=6)

        self.timer_label = tk.Label(left, text="Stable GOOD time: 0.0 s", font=("Consolas", 22), bg="#1b1b1b", fg="#dddddd")
        self.timer_label.pack(anchor="w", padx=20, pady=6)

        self.big_rule = tk.Label(
            right,
            text="Goal:\nMD=1\nML=0\nMH=0\nStable while tightening",
            font=("Segoe UI", 30, "bold"),
            bg="#1b1b1b",
            fg="#ffffff",
            justify="left",
        )
        self.big_rule.pack(anchor="w", padx=24, pady=(24, 18))

        self.action_label = tk.Label(
            right,
            text="Action: wait for data",
            font=("Segoe UI", 28, "bold"),
            bg="#1b1b1b",
            fg="#ffffff",
            wraplength=430,
            justify="left",
        )
        self.action_label.pack(anchor="w", padx=24, pady=(10, 18))

        self.limit_label = tk.Label(
            right,
            text="Note: AS5600 cannot tell left/right direction. It only tells magnetic strength and angle stability.",
            font=("Segoe UI", 18),
            bg="#1b1b1b",
            fg="#cccccc",
            wraplength=440,
            justify="left",
        )
        self.limit_label.pack(anchor="w", padx=24, pady=(10, 18))

        bottom = tk.Label(
            self.root,
            text="Practical rule: adjust X/Y until GOOD is stable, rotate shaft by hand, then tighten screws slowly while watching that GOOD stays green.",
            font=("Segoe UI", 18),
            bg="#111111",
            fg="#bbbbbb",
            wraplength=1050,
            justify="center",
        )
        bottom.pack(fill="x", padx=20, pady=(0, 18))

    def _connect_serial(self) -> None:
        if serial is None:
            self._set_status("PYSerial missing", "#7a1f1f", "Install: pip install pyserial")
            return
        try:
            self.serial = serial.Serial(self.port, self.baud, timeout=0.02)
            time.sleep(1.5)
            self.serial.reset_input_buffer()
        except Exception as exc:
            self.serial = None
            self._set_status("SERIAL ERROR", "#7a1f1f", f"Could not open {self.port}: {exc}")

    def _poll_serial(self) -> None:
        if self.serial is not None:
            try:
                for _ in range(50):
                    raw = self.serial.readline()
                    if not raw:
                        break
                    line = raw.decode("utf-8", errors="replace")
                    s = parse_line(line)
                    if s:
                        self.last_sample = s
                        self.samples.append(s)
                        if self.csv_writer:
                            self.csv_writer.writerow([s.host_t, s.ms, s.ack, s.md, s.ml, s.mh, s.agc, s.mag, s.raw, s.deg, s.delta_raw, s.quality])
            except Exception as exc:
                self._set_status("READ ERROR", "#7a1f1f", str(exc))

        if self.seconds is not None and (time.time() - self.start_t) >= self.seconds:
            self.close()
            return
        self.root.after(20, self._poll_serial)

    def _quality_stats(self) -> tuple[float, float, float]:
        recent = [s for s in self.samples if time.time() - s.host_t <= 3.0]
        if len(recent) < 5:
            return 0.0, math.inf, 0.0
        good = [s for s in recent if s.quality == "GOOD" and s.ack == 1 and s.md == 1 and s.ml == 0 and s.mh == 0]
        good_ratio = len(good) / len(recent)
        raw_deltas = [abs(s.delta_raw) for s in recent[1:]]
        jitter = statistics.median(raw_deltas) if raw_deltas else math.inf
        stable_good_time = 0.0
        for s in reversed(self.samples):
            if s.quality == "GOOD" and abs(s.delta_raw) <= 2:
                stable_good_time = time.time() - s.host_t + stable_good_time
            else:
                break
        # Better approximation: contiguous good samples / 20 Hz
        count = 0
        for s in reversed(self.samples):
            if s.quality == "GOOD" and abs(s.delta_raw) <= 2:
                count += 1
            else:
                break
        stable_good_time = count * 0.05
        return good_ratio, jitter, stable_good_time

    def _refresh_ui(self) -> None:
        s = self.last_sample
        if s is None:
            if self.serial is not None:
                self._set_status("WAITING FOR DATA", "#444444", "Check firmware upload, baud 115200, and port.")
            self.root.after(100, self._refresh_ui)
            return

        good_ratio, jitter, stable_good_time = self._quality_stats()

        self.angle_label.config(text=f"Angle: {s.deg:6.2f}°" if s.deg >= 0 else "Angle: --.-°")
        self.raw_label.config(text=f"RAW: {s.raw:4d}")
        self.flags_label.config(text=f"MD {s.md}   ML {s.ml}   MH {s.mh}")
        self.agc_label.config(text=f"AGC: {s.agc:3d}")
        self.mag_label.config(text=f"MAG: {s.mag:4d}")
        self.stability_label.config(text=f"Stability jitter: {jitter if jitter != math.inf else 0:.0f} raw counts")
        self.timer_label.config(text=f"Stable GOOD time: {stable_good_time:3.1f} s")

        if s.ack == 0:
            self._set_status("NO SENSOR", "#7a1f1f", "Action: check AS5600 wiring / power / SDA-SCL")
        elif s.md == 0:
            self._set_status("NO MAGNET", "#7a1f1f", "Action: bring magnet closer to sensor center")
        elif s.ml == 1:
            self._set_status("FIELD TOO LOW", "#8a5a00", "Action: reduce gap or improve centering")
        elif s.mh == 1:
            self._set_status("FIELD TOO HIGH", "#8a5a00", "Action: increase gap slightly")
        elif s.quality != "GOOD":
            self._set_status("MARGINAL", "#705000", "Action: adjust slowly; seek stable GOOD")
        elif good_ratio >= 0.9 and jitter <= 2 and stable_good_time >= 4.0:
            self._set_status("GOOD — TIGHTEN NOW", "#136b2c", "Action: tighten screws slowly; stop if it turns yellow/red")
            if time.time() - self.last_good_beep_t > 3.0:
                self.root.bell()
                self.last_good_beep_t = time.time()
        elif s.quality == "GOOD" and jitter <= 3:
            self._set_status("GOOD — HOLD STILL", "#1f6f3a", "Action: keep position stable for 4 s before tightening")
        else:
            self._set_status("GOOD BUT UNSTABLE", "#705000", "Action: reduce wobble / tighten gently / improve mount support")

        self.root.after(100, self._refresh_ui)

    def _set_status(self, text: str, color: str, action: str) -> None:
        self.status.config(text=text, bg=color)
        self.action_label.config(text=action)

    def close(self) -> None:
        try:
            if self.csv_file:
                self.csv_file.close()
            if self.serial:
                self.serial.close()
        finally:
            self.root.destroy()


def main() -> int:
    parser = argparse.ArgumentParser(description="AS5600 live mechanical alignment GUI")
    parser.add_argument("--port", required=True, help="Serial port, e.g. COM3")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=None, help="Optional auto-stop duration")
    parser.add_argument("--log", type=Path, default=None, help="Optional CSV log path")
    args = parser.parse_args()

    root = tk.Tk()
    app = AlignmentApp(root, args.port, args.baud, args.seconds, args.log)
    root.protocol("WM_DELETE_WINDOW", app.close)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
