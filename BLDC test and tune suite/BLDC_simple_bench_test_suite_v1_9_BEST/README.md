# BLDC Simple Bench Test Suite v1.9

This version keeps the original known-good firmware core from the uploaded `BLDC-test-and-tune-suite.zip`, but changes only the pin constants to match the user's physical wiring:

`BLDC-test-and-tune-suite/simplified tool/06K_guided_motor_debug_gui_v14_9_0_winch_characterization/arduino/06K_serial_first_gui_ready_controller/`

The GUI remains simple. The firmware is not the stripped v1.x firmware anymore; the original V/SPEED and M/MOVE routines are used directly, because those were the routines that behaved correctly on the bench.

## Folder layout

```text
computer/
  bldc_simple_bench_gui.py
  requirements.txt
  run_gui.bat

arduino/
  06K_serial_first_gui_ready_controller/
    06K_serial_first_gui_ready_controller.ino
    MotorPidController.h
```

## Upload this Arduino sketch

Upload:

```text
arduino/06K_serial_first_gui_ready_controller/06K_serial_first_gui_ready_controller.ino
```

Keep `MotorPidController.h` in the same folder.

## User wiring pin map

```text
D11 -> SimpleFOC Mini IN1
D10 -> SimpleFOC Mini IN2
D9  -> SimpleFOC Mini IN3
D8  -> SimpleFOC Mini EN
D7  -> SimpleFOC Mini nFT / nFAULT
D6  -> SimpleFOC Mini nRT / nRESET
AS5600 -> default I2C
```

Only these constants differ from the original restored core:

```cpp
PIN_PWM_A = 11;
PIN_PWM_B = 10;
PIN_PWM_C = 9;
PIN_NFT   = 7;
PIN_NRT   = 6;
```

Do not use the v1.8 `.ino` with this wiring; v1.8 expected D9/D10/D11 and D6/D5.

## GUI commands exposed

The GUI exposes only:

```text
Connect / Disconnect
Init motor
STOP / output off
V benchtest: sends V 1 ... then V -1 ... with host-side delay
Manual V test
M test with simple GUI fields translated to original J/D/A/C + M commands
Open plots
Clear plots
nFT indicator
nRT reset button, implemented as original firmware command X
Event log with optional raw serial stream
```

## Important v1.9 correction

The GUI now parses the original firmware telemetry format:

```text
SPEED_LOG_HEADER,...
SPEED_LOG,<csv values>
MOVE_LOG_HEADER,...
MOVE_LOG,<csv values>
```

Only `SPEED_LOG` and `MOVE_LOG` feed plots. `STATUS`, `SENSOR`, `RESULT`, and other event lines do not enter the plot buffer.

## Run

Install dependencies once:

```bash
pip install -r computer/requirements.txt
```

Run:

```bash
python computer/bldc_simple_bench_gui.py
```

or double-click:

```text
computer/run_gui.bat
```


## v1.9 note

This is not a new motor-control rewrite. It is v1.8 original-core behavior plus the user's actual wiring map:

```text
D11 -> IN1
D10 -> IN2
D9  -> IN3
D7  -> nFT
D6  -> nRT
```

Upload this `.ino` before using the GUI. If `V 1` and `V -1` move with inverted sign, do not change pins again first; use the existing control-sign / direction diagnostics.
