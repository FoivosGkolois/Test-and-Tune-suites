# MotorSuite v14.9.2 — BLDC Winch Voltage-Effort Characterization

This version keeps the v14.8.0 codebase structure and adapts it for the knee-exoskeleton winch actuator workflow.

## Core role

The tool is not a motor PID tuner. It is a bench characterization tool for a BLDC + AS5600 + drum/cable actuator running SimpleFOC torque-voltage mode without current sensing.

The main output is a controller handoff file: `controller_limits.yaml` inside each troubleshooting export.

## Added / changed

- Added two explicit auto-test tabs:
  - `Auto Tests — No Force Sensor`
  - `Auto Tests — With Force Sensor`
- Added characterization context saved with every automated result:
  - `load_condition`
  - `load_notes`
  - `drum_radius_mm`
  - `cable_mm_per_motor_rad`
  - `max_speed_delta_abort_rad`
  - optional force calibration fields
- Renamed the old continuous voltage sweep into `Safe Max Voltage Search (Advanced)`.
- Reframed `M Baseline` as `Gentle Winch Motion Diagnostic`.
- Added optional Arduino force/tension sensor path on `A0`:
  - `FC <enabled> <zeroRaw> <N_per_raw> <peakAbortN>`
  - `FS`
- Added bounded speed command:
  - `VA <dir> <sec> <effortV> <max_delta_rad>`
- Added firmware-side aborts:
  - driver fault
  - excessive motor angle delta during `VA`
  - optional peak force abort when force sensor is enabled
- Added force fields to firmware results when enabled:
  - `forceStartN`
  - `forcePeakN`
  - `forceFinalN`
  - `forcePeakAbortN`
- Added estimated cable displacement in GUI metrics:
  - `estimated_cable_delta_mm = motor_delta_rad * drum_radius_mm`
- Export bundle now includes:
  - `controller_limits.yaml`

## Critical limitation

Without current sensing and without a calibrated tension sensor, q-voltage is only an effort command. It is not current, torque, thread tension, or knee torque.

All recommendations are bench-only. Human-attached readiness is always false.
