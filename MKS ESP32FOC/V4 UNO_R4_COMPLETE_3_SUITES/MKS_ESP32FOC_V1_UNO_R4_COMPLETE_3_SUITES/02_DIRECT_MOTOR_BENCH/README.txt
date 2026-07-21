SUITE 2 — DIRECT MOTOR BENCH

Upload once:
  firmware\MKS_Direct_Motor_Bench\MKS_Direct_Motor_Bench.ino

Then use:
  01_BASIC_TESTS_GUI.bat
  02_PID_TUNING_GUI.bat
  03_PROFILES_GUI.bat
  04_FULL_BENCH_GUI.bat

Connection:
  PC -> USB -> MKS ESP32FOC V1 -> motor
  No UNO R4 is used.

Use this suite only after Suite 1 passes.
Default supply: 24 V, GUI-configurable.
No magnet-strength checks are present.
