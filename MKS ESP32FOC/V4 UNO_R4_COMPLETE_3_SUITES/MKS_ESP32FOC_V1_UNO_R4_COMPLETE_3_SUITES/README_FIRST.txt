MKS ESP32FOC V1 + UNO R4 COMPLETE TOOL — 3 SUITES

Use the suites in this order:

1) 01_BASIC_STANDALONE_TESTS
   PC -> USB -> MKS -> motor
   One MKS sketch for encoder, current-zero, voltage-FOC and current-FOC checks.

2) 02_DIRECT_MOTOR_BENCH
   PC -> USB -> MKS -> motor
   One MKS sketch for calibration, basic motor control, PID tuning and profiles.

3) 03_UNO_R4_MASTER_SLAVE
   PC -> USB -> UNO R4 -> UART -> MKS -> motor
   One MKS slave sketch and one UNO R4 master sketch.

IMPORTANT
- Default supply is 24 V and can be changed from the GUI within the supported range.
- No AS5600 magnet-strength checks are used. TOO_WEAK and TOO_STRONG are ignored/not read.
- The AS5600 must still communicate and return a valid angle.
- Motor output starts disabled and target starts at zero.
- Keep the motor unloaded and secured during first powered tests.
- Do not copy this package into Thesis_master yet.
