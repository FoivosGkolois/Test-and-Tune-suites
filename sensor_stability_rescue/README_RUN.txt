SENSOR STABILITY RESCUE DIAGNOSTIC
==================================

BASELINE
- Source: Thesis_master(8)
- Branch: rescue/sensor-stability-20260711
- Commit: 9ef96555904102aca72d3b0fa4654ead71c4e5ba
- Master repository is read-only for this diagnostic.

SAFETY
- Motor code is never initialized.
- D8 motor-enable is forced LOW.
- q_voltage_cmd_V remains zero.
- Do not open the GUI or Arduino Serial Monitor during a run.
- Do not copy this diagnostic folder into Thesis_master.

ONE SKETCH FOR ALL TESTS
Before EVERY Python command:
1. Perform a full board + sensor power cycle.
2. Upload exactly:

   sensor_stability_rescue.ino

3. Close Arduino Serial Monitor.
4. Run the matching Python command from this folder.

The Arduino sketch is the same for all modes. The Python runner selects the mode and requires a matching firmware ACK before acquisition begins.

OUTPUT LOCATION
Each run writes a new timestamped folder and ZIP under:
C:\Users\phevo\Desktop\Thesis_master\diagnostic_logs\

Each folder contains:
- raw_serial.txt
- samples.csv
- summary.txt

RUN 1 — IMU_NO_RECOVERY, 180 s
--------------------------------
Upload: sensor_stability_rescue.ino
Full power cycle first, then run:

python sensor_stability_rescue.py --port COM3 --mode IMU_NO_RECOVERY --duration 180

Purpose:
- Wire1 only
- Thigh LSM6DSOX 0x6A
- Shank LSM6DSOX 0x6B
- One initialization/configuration only
- No runtime rediscovery, reconfiguration, Wire1.end(), or Wire1.begin()

RUN 2 — AS5600_NO_RECOVERY, 180 s
-----------------------------------
Upload: sensor_stability_rescue.ino
Full power cycle first, then run:

python sensor_stability_rescue.py --port COM3 --mode AS5600_NO_RECOVERY --duration 180

Purpose:
- Wire only
- AS5600 0x36
- One bus initialization only
- No runtime recovery, Wire.end(), or Wire.begin()

RUN 3 — BOTH_NO_RECOVERY, 300 s
---------------------------------
Upload: sensor_stability_rescue.ino
Full power cycle first, then run:

python sensor_stability_rescue.py --port COM3 --mode BOTH_NO_RECOVERY --duration 300

Purpose:
- Wire1 IMUs and Wire AS5600 in the same ~100 Hz loop
- No runtime bus restart, rediscovery, or reconfiguration

RUN 4 — PRODUCTION_RECOVERY, 300 s
------------------------------------
Upload: sensor_stability_rescue.ino
Full power cycle first, then run:

python sensor_stability_rescue.py --port COM3 --mode PRODUCTION_RECOVERY --duration 300

Purpose:
- Copied snapshot of the current public production sensor interface
- exo::initializeSensorReadout()
- exo::readSensors(sample_index)
- No motor, control, safety, GUI, logger, or runtime modules

RESULT INTERPRETATION
- IMU_NO_RECOVERY fails:
  Wire1 / IMU / power / cabling / core transaction path is active suspect.

- AS5600_NO_RECOVERY fails:
  Wire / AS5600 / power / cabling / core transaction path is active suspect.

- Individual modes pass but BOTH_NO_RECOVERY fails:
  simultaneous dual-bus, timing, or shared-power interaction.

- BOTH_NO_RECOVERY passes but PRODUCTION_RECOVERY fails:
  current production acquisition/recovery implementation is the primary software suspect.

- All modes pass:
  repeat PRODUCTION_RECOVERY for 600 seconds:

  python sensor_stability_rescue.py --port COM3 --mode PRODUCTION_RECOVERY --duration 600

RETURN TO SLAVE CHAT
Upload the generated run ZIP files from diagnostic_logs.
Do not modify or rename their contents.
