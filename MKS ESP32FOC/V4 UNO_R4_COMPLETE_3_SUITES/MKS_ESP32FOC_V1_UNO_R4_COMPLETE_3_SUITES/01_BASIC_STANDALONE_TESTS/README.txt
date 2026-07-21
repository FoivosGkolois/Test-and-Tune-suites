SUITE 1 — BASIC STANDALONE TESTS

Upload once:
  firmware\MKS_Basic_Standalone\MKS_Basic_Standalone.ino

Then use the GUIs in order:
  01_ENCODER_GUI.bat
  02_CURRENT_ZERO_GUI.bat
  03_VOLTAGE_FOC_GUI.bat
  04_CURRENT_FOC_GUI.bat

Connection:
  PC -> USB -> MKS ESP32FOC V1 -> motor
  No UNO R4 is used.

Default supply: 24 V, GUI-configurable.
No magnet-strength checks are present.
