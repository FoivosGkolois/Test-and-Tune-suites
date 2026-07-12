# BLDC Simple Bench Test Suite v1.12 — Keep Enabled V Bench

Minimal patch from v1.9.

## What changed

- `controlSign` default is `1`.
- GUI default supply is `12.0 V`.
- After a normal `V` test, firmware no longer hard-disables the driver.
- It holds neutral `q=0` with EN still high and prints:

```text
MOTOR_IDLE,reason=speed_test_complete,EN=1,nFT=1
```

Use **STOP / output off** when you actually want to disable output.

## Upload first

Upload this sketch:

```text
arduino/06K_serial_first_gui_ready_controller/06K_serial_first_gui_ready_controller.ino
```

Keep `MotorPidController.h` in the same folder.

## User wiring

```text
D11 -> IN1
D10 -> IN2
D9  -> IN3
D8  -> EN
D7  -> nFT
D6  -> nRT
AS5600 -> default I2C
```

## Test order

1. Upload `.ino`.
2. Run `computer/run_gui.bat`.
3. Connect.
4. Init motor.
5. Run automatic V benchtest once.
6. Try manual V buttons.

Expected after each normal V run: `MOTOR_IDLE`, not `MOTOR_DISABLED`.


## v1.12 clean-exit patch
- `run_gui.bat` no longer contains `pause`; the CMD window closes when the GUI exits.
- Added `run_gui_debug_keep_window.bat` if you want the CMD window to stay open for error review.
- GUI close now sends `B 0` then `0` before closing serial; previous close path sent `H 0`.
