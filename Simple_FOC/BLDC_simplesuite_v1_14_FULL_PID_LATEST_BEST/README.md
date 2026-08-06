# BLDC Simple Bench Test Suite v1.14 — Position PID for M

Small patch on top of the stable v1.13 GUI.

## What changed

- V bench / manual V / Arduino motor drive logic were not changed.
- M panel now exposes **position PID** fields:
  - `Kp`, `Ki`, `Kd`
  - `I limit`
  - `D filter tau [s]`
  - `Max q / PID out [V]`
  - `Deadband`, `Slew`, `Control sign`
- `Apply M PID` sends:

```text
J <Kp> <Ki> <Kd> 0 0 0
L <Max q> 0 <I limit> 0
T <D tau> 0
D <Deadband> 0
A <Slew>
C <Control sign>
```

Velocity PID remains disabled intentionally.

## Upload first

Upload this sketch:

```text
arduino/06K_serial_first_gui_ready_controller/06K_serial_first_gui_ready_controller.ino
```

Keep `MotorPidController.h` in the same Arduino folder.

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

## Safe M starting point

```text
Target Δθ: 2.0 rad
Duration: 8.0 s
Max q: 0.60 V
Kp: 0.30
Ki: 0.00
Kd: 0.00
I limit: 0.00
D tau: 0.03 s
Deadband: 0.015 rad
Slew: 6.0 V/s
Control sign: 1
```

Tuning order:

```text
1. Confirm V bench is stable.
2. Tune Max q and Kp first.
3. Add small Kd only if it overshoots.
4. Add tiny Ki only if it stops short near the target.
```
