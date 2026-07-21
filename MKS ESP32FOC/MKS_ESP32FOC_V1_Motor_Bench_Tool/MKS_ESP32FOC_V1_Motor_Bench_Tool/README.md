# MKS ESP32FOC V1 Motor Bench Tool

Standalone motor-characterization and tuning environment for **MKS ESP32 FOC V1.0 + AS5600 + one BLDC motor on M0**.

It is intentionally separate from `Thesis_master`. Its purpose is to validate and characterize the future MKS motor node before integrating it behind the existing `motor_driver` interface.

## Main capabilities

- FOC current-based torque command (`Iq` in A).
- Estimated torque command/display in Nm when a calibrated `Kt [Nm/A]` is supplied.
- Position control in degrees with a custom outer PID producing a limited `Iq` request.
- Velocity control in rad/s or rpm with a custom outer PID producing a limited `Iq` request.
- HOLD, RAMP and SINE test profiles.
- User-configurable current, speed, angle, duration and stall limits.
- Current PI, position PID and velocity PID editing.
- Zero-angle command and user direction convention.
- Live telemetry, compact plots and per-session CSV/raw/event logging.
- Boot-disabled output, explicit FOC initialization, explicit arm, host watchdog, latched ESTOP and fault handling.
- Demo mode for learning the GUI without hardware.

## Normal use

Upload once:

```text
firmware/MKS_Motor_Bench/MKS_Motor_Bench.ino
```

Then run:

```text
01_RUN_GUI.bat
```

The intended sequence is:

```text
Apply settings -> INIT FOC -> ARM -> Start test -> STOP -> DISARM
```

Read `manual.txt` before hardware operation.

## MKS V1 M0 mapping

```text
PWM:          GPIO32 / GPIO33 / GPIO25
Enable:       GPIO22
AS5600 SDA:   GPIO19
AS5600 SCL:   GPIO18
Current ADC:  GPIO39 / GPIO36
Shunt:        0.01 ohm
Gain:         50
Pole pairs:   11
```

M1 remains disabled on GPIO12.

## Control architecture

The firmware always uses SimpleFOC `foc_current` as the inner motor-control layer. The bench tool adds its own outer loops:

```text
TORQUE:   requested Iq -> current FOC -> motor
VELOCITY: speed PID -> limited Iq -> current FOC -> motor
POSITION: angle PID -> limited Iq -> current FOC -> motor
```

This makes `max_current_A` the common effort ceiling for all modes.

## Important limitation

Torque in Nm is not directly measured. It is estimated as:

```text
torque_Nm = Kt_Nm_per_A * measured_Iq_A
```

Until `Kt` is experimentally validated, use current in A as the authoritative effort variable.

## Validation sketches

The original staged MKS validation sketches are retained under:

```text
firmware/validation/
```

Use them only when encoder, current sensing or FOC initialization needs isolated diagnosis. Normal bench operation uses the unified firmware.

## Software requirements

- Python 3.10+
- `pyserial`
- `pytest` only for the included host-side tests
- Arduino IDE with ESP32 board support
- SimpleFOC 2.4.0

## Safety scope

Bench-only engineering tool. Motor output is disabled at boot. It is not intended for a worn exosuit, clinical operation or unattended testing.
