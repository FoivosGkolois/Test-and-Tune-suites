Dual Olimex EMG A0/A1 test - RMS-only stable rolling build
===========================================================

Hardware wiring
---------------
Olimex EMG board 1 analog OUT -> Arduino A0
Olimex EMG board 2 analog OUT -> Arduino A1
Both Olimex boards and Arduino must share GND.

Arduino
-------
Upload:
  olimex_test.ino

Serial format:
  sample_index,time_us,emg_a0_adc,emg_a1_adc

Sampling:
  500 Hz, 14-bit ADC, 460800 baud

Python dependencies
-------------------
Install once:
  python -m pip install -r requirements.txt

Run
---
  python plotter.py --port COM3

Replace COM3 if Arduino uses another port.

Signal processing
-----------------
For each channel:
  raw ADC -> adaptive baseline subtraction -> centered EMG
  -> RMS over the selected time window
  -> activation comparison against the selected RMS threshold

Activation rule:
  active = 1 when RMS >= threshold
  active = 0 when RMS < threshold

There is no envelope calculation, envelope buffer, envelope plot, or envelope
parameter in this version. Threshold and activation depend only on RMS.

Stability behavior
------------------
- Retains only the visible 10-second window plus a small safety margin.
- Every plot buffer has a strict maximum size.
- Old samples and old scale peaks are discarded.
- Arduino micros() rollover is handled correctly.
- Serial reads and parsing per GUI update are bounded.
- Pause discards incoming serial data, preventing backlog.
- Rendering is decimated when needed, while RMS processing uses every sample.
