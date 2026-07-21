# UNO R4 + MKS ESP32FOC V1 Unified Bench Tool v3

Standalone bench package. Keep it outside `Thesis_master`.

## Two supported paths

### Direct standalone testing

`PC GUI -> USB -> MKS -> motor`

Use this first. The UNO R4 is disconnected. The same permanent MKS firmware provides:

- encoder check,
- current-zero/noise check,
- voltage-FOC check,
- current-FOC calibration,
- direct torque, relative-position and velocity bench tests,
- PID and profile tests.

### Final-like master-slave testing

`PC GUI -> USB -> UNO R4 -> UART -> MKS -> motor`

Use this after direct tests pass. The UNO R4 generates the high-level commands and the MKS remains the fast current-FOC motor node.

## Permanent firmware

Only two sketches exist:

- `firmware/MKS_Slave_Node/MKS_Slave_Node.ino`
- `firmware/UNO_R4_Master_Bench/UNO_R4_Master_Bench.ino`

The MKS sketch is uploaded once. Test stages are selected by opening different GUIs, not by uploading another sketch.

## Direct GUI launchers

1. `DIRECT_01_ENCODER_GUI.bat`
2. `DIRECT_02_CURRENT_ZERO_GUI.bat`
3. `DIRECT_03_VOLTAGE_FOC_GUI.bat`
4. `DIRECT_04_CURRENT_FOC_GUI.bat`
5. `DIRECT_05_BASIC_TESTS_GUI.bat`
6. `DIRECT_06_PID_TUNING_GUI.bat`
7. `DIRECT_07_PROFILES_GUI.bat`
8. `DIRECT_08_FULL_GUI.bat`

## UNO R4 master-slave GUI launchers

1. `MASTER_01_COMMISSIONING_GUI.bat`
2. `MASTER_02_BASIC_TESTS_GUI.bat`
3. `MASTER_03_PID_TUNING_GUI.bat`
4. `MASTER_04_PROFILES_GUI.bat`
5. `MASTER_05_FULL_GUI.bat`
6. `MASTER_06_DEMO_FULL_GUI.bat`

## Locked decisions

- Default supply is 24 V and can be changed from the GUIs within 12-24 V.
- AS5600 magnet-strength flags are not read or used.
- Encoder health is based on I2C communication and angle acquisition only.
- Current and speed limits are configurable.
- Firmware caps requested current at the lower of the configured motor rating and the 6 A single-channel board ceiling.
- USB direct control and UART master control are mutually exclusive.
- Motor output is disabled at boot and ARM always starts at zero target.

Read `manual.txt` before powered testing.
