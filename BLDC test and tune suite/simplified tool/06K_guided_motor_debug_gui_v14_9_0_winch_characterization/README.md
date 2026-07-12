# MotorSuite v14.8.0 Voltage-Effort Characterization

MotorSuite v14.8.0 is a staged diagnostic and voltage-effort characterization assistant for bench-side BLDC motor characterization with AS5600 feedback and SimpleFOC Mini.

It is **not** a validated industrial autotuner. It does **not** provide human-attached safety readiness. It does not add current sensing and it does not convert voltage-mode commands into measured torque/current.

## Control context

- SimpleFOC runs voltage torque mode.
- `q_cmd_v` is q-axis voltage effort, not measured torque/current.
- No current sensing is available.
- Static friction, voltage deadband, stick-slip, cable slack, and mechanism asymmetry can dominate early motion.
- Current known-good `Control Sign` remains `-1` unless diagnostics prove otherwise.
- The tool must not change wiring, encoder sign, or `Control Sign` automatically.


## What changed in v14.8.0

- Reframed the GUI from generic “Smart Tuning Assistant” to voltage-effort characterization.
- Added supply-voltage setting before init: `U <supplyV>`, default 24.0 V, firmware range 8-35 V.
- Changed Pulse Breakaway from unrealistic 0.030-0.045 V defaults to useful low-energy 0.20-1.20 V defaults.
- Raised firmware pulse cap from 0.050 V to 1.50 V.
- Marked Gain Sweep and Feedforward/Floor/Slew as Advanced.
- Added “Copy controller limits” export focused on real exoskeleton handoff values, not PID obsession.
- Added `PARAMETER_RATIONALE.md` with literature- and hardware-backed reasoning.

## What changed in v14.7.5

- The Smart Tuning Assistant guidance tab now explains each test button:
  - purpose,
  - command family,
  - GUI parameters used,
  - what the result should reveal,
  - when to run it,
  - when not to run it,
  - risk/caution,
  - what result allows the next stage.
- Every automated test button now uses visible configurable parameters.
- Sweep-like inputs use uniform Start / Stop / Step rows. The GUI generates actual values internally and rounds Stop upward to the next reachable sweep value.
- Invalid parameter input blocks the test before any serial command is sent.
- Pulse Breakaway Sweep still uses the unambiguous `PB` command and no hidden `P` command.
- Risky pulse settings and Continuous Q Effort Sweep require explicit confirmation.
- The troubleshooting export includes the selected GUI test configuration.

- Pulse Breakaway Sweep now blocks GUI-generated q values above the firmware pulse cap (`0.050 V`; superseded by v14.8.0 cap `1.50 V`) instead of sending misleading clamped candidates.
- Firmware pulse output now reports raw and limited q values separately: `requested_q_v_raw`, `requested_q_v_limited`, `pulse_max_q_v`, and `clamp_active`.
- Pulse CSV/summary explicitly marks clamped candidates as `candidate_clamped` and excludes them from breakaway recommendations.
- Pulse verdicts are recomputed in the GUI from the visible Motion threshold and Max delta fields, while preserving the firmware verdict for audit.
- M Baseline now warns before running if Pulse Breakaway has not found a repeatable bidirectional controlled-step region.

## Recommended staged workflow

1. Apply the real PSU voltage with **Apply Supply (U)** before init.
2. Run **V Benchmark**.
3. Validate sign convention: `V 1` must produce positive measured delta and `V -1` must produce negative measured delta.
4. Run **Pulse Breakaway Sweep**. This is the default low-energy excitation characterization stage.
5. Continue to conservative M baseline only if the pulse sweep finds a repeatable bidirectional controlled-step region.
6. Use Deadband / Effort Sweep and later Gain Sweep only after excitation has been validated.
7. Run FF/Floor/Slew Sweep only after gentle M baseline passes.
8. Run Repeatability only after a validated candidate exists.

Default automated M characterization remains conservative:

```text
M ±0.30 rad | 8 s | candidate effort
```

Aggressive moves such as `M ±1 rad | 1 s | 0.8 V` are stress/repeatability tests only, not default tuning tests.

## Sweep input format

Sweep-like fields use this uniform row format:

```text
Parameter name | Start | Stop | Step
```

Generated values are computed as:

```text
value_n = start + n * step
continue until value_n >= stop
```

So Stop is rounded upward to the next reachable value. Example:

```text
Start 0.030 | Stop 0.044 | Step 0.005
Generated: 0.030, 0.035, 0.040, 0.045
```

Each sweep row shows a compact generated preview and count before the test runs.

## Configurable automated tests

### V Benchmark

Visible fields:

```text
V benchmark effort [V]
V benchmark duration [s]
V benchmark repeats
```

Uses `V` commands. It checks the direct voltage/encoder/sign path.

### Pulse Breakaway Sweep

Visible fields:

```text
Pulse q [V]: Start | Stop | Step
Pulse duration [ms]: Start | Stop | Step
Settle after pulse [ms]
Repeats per condition
Motion threshold [rad]
Max delta per pulse [rad]
```

Default matrix:

```text
Pulse q [V]: Start 0.030 | Stop 0.045 | Step 0.005
Pulse duration [ms]: Start 5 | Stop 20 | Step 5
settle_ms: 300
repeats: 5
motion_threshold_rad: 0.005
max_delta_per_pulse_rad: 0.15
```

It uses the firmware pulse command:

```text
PB <direction> <pulse_ms> <q_v> <settle_ms> <repeats>
```

Examples:

```text
PB 1 5 0.035 300 5
PB -1 10 0.040 300 5
```

The pulse command does **not** reuse the continuous `V` command minimum effort clamp. It can test low-energy direct q-voltage pulses without using the continuous `V` command clamp. The v14.8.0 firmware pulse cap is `1.50 V`; values above that cap are blocked by the GUI sweep runner and reported as clamped if entered manually over serial.

Plain `p` or `P` remains status. Pulse characterization uses the unambiguous `PB ...` command.

### Continuous Q Effort Sweep — Advanced

Visible fields:

```text
Q effort [V]: Start | Stop | Step
Duration per direction [s]
Repeats per condition
```

This sends continuous `V` commands and can produce large motion. It always requires confirmation.

### Deadband / Effort Sweep

Visible fields:

```text
Effort [V]: Start | Stop | Step
M target [rad]
M duration [s]
Repeats
Excitation ratio threshold
```

It sends matching `L <effort> ...` before each `M ±` candidate pair. It should only be used after Pulse Breakaway Sweep succeeds.

### M Baseline

Visible fields:

```text
M target [rad]
M duration [s]
Max q [V]
Repeats
```

### Gain Sweep

Visible fields:

```text
Position Kp: Start | Stop | Step
M target [rad]
M duration [s]
Max q [V]
Repeats
```

Gain Sweep remains blocked unless Pulse Breakaway Sweep has found a repeatable bidirectional controlled-step region and deadband characterization has passed.

### Feedforward / Floor / Slew Sweep

Visible fields:

```text
Feedforward [V]: Start | Stop | Step
Drive floor [V]: Start | Stop | Step
Q-command slew [V/s]: Start | Stop | Step
M target [rad]
M duration [s]
Max q [V]
Repeats
```

### Repeatability

Visible fields:

```text
Selected profile/source
M target [rad]
M duration [s]
Max q [V]
Repeats
```

## Parameter persistence and TXT profiles

Parameter persistence from v14.7 is preserved.

The GUI remembers the latest locally known applied parameter set. On startup it loads these values into the parameter fields for continuity, but it does **not** send them to the motor automatically. Firmware-confirmed parameter lines overwrite local values when they arrive.

The remembered state is stored under:

```text
computer/motor_gui/motor_tuning_state/last_applied_parameters.json
```

The Controller Parameter Editor supports manual TXT profiles:

- **Save Applied As TXT** exports the current applied GUI parameter set using the Bulk Input format.
- **Import TXT into Draft** loads a TXT profile into draft fields only. It does not apply anything until the user presses Apply.

Canonical TXT/profile/recommendation format:

```text
Position Kp: <float>
Position Ki: <float>
Position Kd: <float>
Velocity Kp: <float>
Velocity Ki: <float>
Velocity Kd: <float>
Max Position Correction Voltage: <float>
Max Velocity Correction Voltage: <float>
Position Integral Limit: <float>
Velocity Integral Limit: <float>
Position Deadband: <float>
Velocity Deadband: <float>
Position Derivative Filter Tau: <float>
Velocity Derivative Filter Tau: <float>
Feedforward Voltage: <float>
Drive Floor Voltage: <float>
Q-command Slew Rate: <float>
Control Sign: <1 or -1>
```

## Export bundle

Troubleshooting export preserves the existing bundle and includes the selected test configuration, both sweep definitions and generated values:

```text
metrics.csv
pulse_breakaway_results.csv
pulse_breakaway_summary.md
breakaway_sweep.csv
raw_serial_log.txt
move_timeseries.csv
parameter_history.csv
current_parameters.json
summary.md
```

`current_parameters.json` includes `selected_test_configuration` with Start/Stop/Step definitions and generated values.

`summary.md` includes a readable **Latest selected test configuration** section with Start/Stop/Step definitions and generated values.

`pulse_breakaway_results.csv` contains one row per pulse repeat and includes pulse configuration metadata.

`pulse_breakaway_summary.md` contains condition-level verdicts, the generated pulse sweep configuration, and the bidirectional pulse recommendation.

## Safety note

No GUI recommendation means the system is ready for human-attached testing. This remains a bench diagnostic tool only.

## Scientific / engineering basis summary

The implemented ranges are not claimed as universal biological assistance parameters. They are conservative bench ranges for voltage-mode BLDC characterization. SimpleFOC voltage torque mode commands q-axis voltage, not measured torque or current. AS5600 feedback gives rotor-angle feedback for FOC and diagnostics, not cable force. The original knee-exosuit paper used tension regulation around 5-5.5 N for transparency and reported 30-35 N thread force during assistance; therefore the final exoskeleton controller should eventually close a tension loop. Until then, this tool only identifies useful/safe/repeatable q-voltage behavior. See `PARAMETER_RATIONALE.md`.
