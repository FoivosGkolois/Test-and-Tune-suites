# UNO Q + MKS ESP32FOC V1 Master–Slave Motor Bench Tool

Standalone bench environment for the final-like chain:

```text
Python GUI -> Arduino UNO Q -> UART -> MKS ESP32FOC V1 -> BLDC motor
```

Nothing in this package must be copied into `Thesis_master` during standalone testing.

## Purpose

- Commission the MKS once and retain its FOC/current-sense calibration in ESP32 NVS.
- Run torque, position and velocity tests through the UNO Q.
- Keep the UNO Q responsible for outer control, profiles and bench safety.
- Keep the MKS responsible for AS5600 acquisition, fast current FOC, final limits and watchdog shutdown.
- Validate the same UNO Q-to-MKS contract that can later replace the local SimpleFOC Mini backend.

## Firmware

- `firmware/MKS_Slave_Node/MKS_Slave_Node.ino`
- `firmware/UNO_Q_Master_Bench/UNO_Q_Master_Bench.ino`

The validation sketches under `firmware/validation/` remain available for isolated hardware diagnosis.

## PC application

- `01_RUN_GUI.bat`: hardware mode; select the UNO Q COM port.
- `02_RUN_DEMO.bat`: safe simulation without hardware.
- `03_RUN_TESTS.bat`: Python protocol/logger checks.

Read `manual.txt` before powered testing.

## Safety model

- MKS motor output disabled at boot.
- ARM always starts with zero current target.
- UNO Q host timeout and MKS UART timeout.
- Independent limits at UNO Q and MKS layers.
- Latched ESTOP requiring reboot.
- M1 motor channel remains disabled and unused.
