# MKS ESP32 FOC V1.0 — Standalone Test Suite

## Σκοπός

Το suite ελέγχει την MKS και τον κινητήρα **εκτός του Thesis_master**. Δεν συνδέεται με STM32, GUI διπλωματικής ή exosuit runtime.

Baseline που χρησιμοποιήθηκε μόνο ως reference:

- `Thesis_master(5)`
- branch: `simpleFOC_mini_driver`
- commit: `cd3060f`
- working tree: dirty
- motor: 11 pole pairs
- nominal test supply: 12 V
- existing master limits: q-voltage 3 V, alignment 2 V

Κανένα αρχείο του master δεν τροποποιήθηκε.

## Safety invariants

- M0 output disabled at boot.
- M1 output always disabled.
- Motor enable requires explicit `INIT_FOC` and explicit `ENABLE`.
- Every enable starts with target zero.
- Host heartbeat timeout: 750 ms, then motor disable.
- `ESTOP` is latched until board reboot.
- Targets are firmware-clamped; the GUI cannot bypass them.
- Current-controlled target is limited to ±0.30 A.
- Voltage target is limited to ±1.00 V.
- Motor current limit is 0.50 A in the current-control sketch.

## Required software

1. Arduino IDE 2.x.
2. Board package: **esp32 by Espressif Systems**, stable 3.x release.
3. Board selection: **ESP32 Dev Module**.
4. SimpleFOC **2.4.0**.
5. Python 3.10+.
6. Run `00_INSTALL.bat` once.

## Hardware mapping — MKS ESP32 FOC V1.0, channel M0

| Function | ESP32 pin |
|---|---:|
| PWM A/B/C | 32 / 33 / 25 |
| M0 enable | 22 |
| M0 AS5600 SDA/SCL | 19 / 18 |
| M0 current sense A/B | 39 / 36 |
| Current shunt / amplifier gain | 0.01 Ω / 50 |

M1 is not used. Its enable pin GPIO12 is forced LOW.

## Before every powered motor test

- Do not wear the exosuit.
- Remove cable/load from the motor shaft.
- Mechanically secure the motor body.
- Keep a physical power cut within reach.
- Use a current-limited 12 V bench supply; begin around 1 A supply limit.
- Confirm AS5600 magnet is mechanically secure.
- Use only M0.

# Test order

Do not skip stages.

## Stage 1 — AS5600 encoder

Upload:

```text
firmware/01_encoder_monitor/01_encoder_monitor.ino
```

Then run:

```text
01_RUN_GUI.bat
```

What it proves:

- M0 I2C pins are correct.
- AS5600 responds at address `0x36`.
- Raw angle changes continuously when the shaft is rotated manually.
- Magnet status is `OK`, rather than missing/weak/strong.
- Both driver enable pins remain LOW.

In the GUI press **Run check** and rotate the shaft slowly by hand for 5 seconds.

Stop condition: do not continue if there are I2C errors, discontinuities unrelated to the 0/4095 wrap, or unstable magnet status.

## Stage 2 — current-sense zero/noise

Upload:

```text
firmware/02_current_sense_zero/02_current_sense_zero.ino
```

Then run:

```text
01_RUN_GUI.bat
```

What it proves:

- ADC39/ADC36 are readable.
- The 0.01 Ω / gain 50 current-sense chain initializes.
- Automatic zero offset calibration is reasonably stable with motor output disabled.
- Current noise is quantified before it is allowed into a feedback loop.

Press **Run check** and do not touch or energize the shaft for 5 seconds.

The GUI uses conservative screening limits. `REVIEW` does not automatically mean damaged hardware; inspect mean, standard deviation and peaks before continuing.

## Stage 3 — closed-loop voltage FOC

Upload:

```text
firmware/03_voltage_foc/03_voltage_foc.ino
```

Then run:

```text
01_RUN_GUI.bat
```

Sequence:

1. Connect.
2. Confirm `SAFE_IDLE`, magnet `OK`, fault `NONE`.
3. Press **INIT FOC / ALIGN**. The motor will move during alignment.
4. Confirm `FOC_READY`.
5. Press **ENABLE**. Target remains exactly zero.
6. Send small commands first: `+0.10 V`, `-0.10 V`, then `±0.20 V`.
7. Press **DISABLE** before touching wiring or mechanics.

What it proves:

- Correct phase order and encoder direction can be aligned.
- Closed-loop rotor-angle FOC works.
- Direction is reversible.
- Communication watchdog and explicit enable lifecycle work.

This is real FOC, but voltage target is not yet precise torque control.

## Stage 4 — q-axis current / torque control

Upload:

```text
firmware/04_current_foc/04_current_foc.ino
```

Then run:

```text
01_RUN_GUI.bat
```

Sequence:

1. Confirm Stage 2 and Stage 3 passed first.
2. Connect and confirm `SAFE_IDLE`.
3. Keep default PI initially: P=2, I=200.
4. Press **INIT FOC / ALIGN**. This also performs automatic current-sense phase/polarity alignment.
5. Confirm `FOC_READY`, no fault, sensible current-sense alignment event.
6. Enable with target zero.
7. Start at `0.05 A`, then `0.10 A`; test both signs.
8. Watch `Iq`, `Id`, heat, noise and mechanical smoothness.
9. Stop immediately if `Id` is comparable to `Iq`, the motor oscillates, current jumps, or the board/motor heats rapidly.

What it proves:

- Phase current measurements are correctly associated with PWM phases.
- `Iq` follows the target while `Id` remains close to zero.
- The MKS can act as a local fast FOC torque node.

The default PI is only a conservative starting point. It is not claimed to be tuned for the 4015 motor.

## Passive command-line smoke test

First upload the `.ino` for the stage under test. Then, with the GUI closed:

```powershell
python pc\passive_smoke.py --port COM3 --seconds 10
```

It requests telemetry and sends heartbeat only. It never sends `INIT_FOC`, `ENABLE` or a non-zero target.

## Logs

Every GUI connection creates:

```text
logs/mks_v1_<port>_<timestamp>/
```

Contents:

- `telemetry.csv`
- `raw_serial.log`
- `events.log`
- `metadata.json`

These are suitable for returning for diagnosis and later thesis evidence.

## Why the suite is separated into four sketches

A single all-in-one sketch would initialize current sensing and active motor control even when only the encoder is being diagnosed. That creates ambiguous failures and unnecessary hardware risk.

The staged structure establishes one invariant at a time:

```text
encoder valid
→ current measurement credible
→ voltage FOC stable
→ current FOC stable
→ only then integrate with STM32/master
```

## What is deliberately not included

- No STM32/UART integration yet.
- No exosuit cable or human test.
- No automatic aggressive PID tuning.
- No velocity or position controller.
- No M1 motor support.
- No change to Thesis_master telemetry or safety logic.

These omissions are intentional. The suite answers the narrow question: **is the MKS V1 motor node electrically and algorithmically stable enough to replace the SimpleFOC Mini backend?**
