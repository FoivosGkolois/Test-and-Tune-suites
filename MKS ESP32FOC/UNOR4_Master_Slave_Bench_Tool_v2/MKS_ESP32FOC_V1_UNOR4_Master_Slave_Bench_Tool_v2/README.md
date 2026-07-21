# UNO R4 -> MKS ESP32FOC V1 Master-Slave Bench Tool v2

Standalone bench package. Do not copy it into `Thesis_master`.

## Architecture

PC GUI -> USB -> UNO R4 -> UART -> MKS ESP32FOC V1 -> BLDC motor

- UNO R4: high-level torque, position, velocity and profiles at 100 Hz.
- MKS: AS5600, current sensing and fast current-FOC loop.
- The MKS is calibrated once and stores the calibration in ESP32 flash.
- Both boards boot with motor output disabled and zero target.

## Permanent firmware

Only two sketches exist in this ZIP because two boards must be programmed:

- `firmware/MKS_Slave_Node/MKS_Slave_Node.ino`
- `firmware/UNO_R4_Master_Bench/UNO_R4_Master_Bench.ino`

You do not change sketches between tests. Progressive testing is done with separate GUI launchers.

## GUI launchers

1. `01_COMMISSIONING_GUI.bat` - power, current, speed, UART pins and one-time calibration.
2. `02_BASIC_TESTS_GUI.bat` - torque, relative position and velocity tests.
3. `03_PID_TUNING_GUI.bat` - current PI and outer position/velocity PID.
4. `04_PROFILES_GUI.bat` - hold, ramp and sine profiles.
5. `05_FULL_GUI.bat` - all functions.
6. `06_DEMO_FULL_GUI.bat` - PC-only simulation.

## Key changes in v2

- Default supply: 24 V; configurable from GUI within 12-24 V.
- All AS5600 magnet-strength checks removed. Encoder safety uses I2C availability and valid angle acquisition only.
- MKS UART RX/TX pins configurable from Commissioning GUI and stored in flash.
- UNO R4 hardware UART pins remain D0=RX and D1=TX; hardware Serial1 is used for reliability.
- Current limit configurable up to the smaller of motor rating and 6 A board ceiling.
- Optional independent hardware-enable wire is supported and GUI-configurable; it is disabled by default until a free exposed MKS GPIO is confirmed.
- Speed limit is GUI-configurable; use a realistic motor/mechanical limit.
- One permanent MKS firmware and one permanent UNO R4 firmware.

Read `manual.txt` before powered testing.
