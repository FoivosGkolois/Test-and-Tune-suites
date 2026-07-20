# AS5600 Live Alignment Tool

This is a human-facing live alignment tool for mechanically centering the AS5600 magnet/sensor mount.

It is standalone and diagnostic-only. It does not drive the motor.

## 1. Upload firmware

Upload:

```text
firmware/as5600_live_alignment_tool/as5600_live_alignment_tool.ino
```

Serial baud:

```text
115200
```

## 2. Run GUI

From the ZIP root:

```powershell
pip install pyserial
python tools\as5600_live_alignment_gui.py --port COM3
```

Optional CSV log:

```powershell
python tools\as5600_live_alignment_gui.py --port COM3 --log diagnostic_logs\as5600_alignment.csv
```

## 3. What the screen means

Goal:

```text
MD = 1
ML = 0
MH = 0
status = GOOD — TIGHTEN NOW
```

Meaning:

```text
NO SENSOR        -> AS5600 is not ACKing on I2C. Check wiring/power/bus.
NO MAGNET        -> AS5600 does not detect the magnet.
FIELD TOO LOW    -> magnet is too far, weak, or badly centered.
FIELD TOO HIGH   -> magnet is too close.
MARGINAL         -> sensor sees magnet but magnetic margin is not comfortable.
GOOD — HOLD STILL -> position is good; wait for stability.
GOOD — TIGHTEN NOW -> tighten screws slowly while watching the screen.
```

## 4. Mechanical procedure

1. Motor power off / driver disabled.
2. Upload the standalone firmware.
3. Open the GUI.
4. Loosen the mount screws just enough that the sensor/magnet plate can move.
5. Move the mount slowly in X/Y.
6. Stop when the GUI says `GOOD — HOLD STILL`.
7. Hold it until it says `GOOD — TIGHTEN NOW`.
8. Tighten one screw a little.
9. Recheck the GUI.
10. Tighten the second screw a little.
11. Repeat until fully tightened.
12. Rotate the shaft by hand through one full turn.
13. The angle should move smoothly. The only allowed discontinuity is the normal wrap from 359° to 0°.

## 5. Important limitation

The AS5600 cannot tell you whether to move left/right/up/down. It only reports magnetic field quality and angle stability.

So the correct method is manual search:

```text
move slowly -> watch quality -> hold stable -> tighten slowly -> rotate shaft -> verify smooth angle
```

## 6. Pass criteria

Accept the alignment only if:

```text
- Sensor ACKs continuously.
- MD=1, ML=0, MH=0 while stationary.
- GUI reaches GOOD — TIGHTEN NOW before tightening.
- Status remains GOOD after tightening.
- Angle changes smoothly during a full manual shaft rotation.
- No large jumps while the shaft is stationary.
```
