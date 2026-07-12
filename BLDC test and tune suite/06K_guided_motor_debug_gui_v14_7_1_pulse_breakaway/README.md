# MotorSuite v14.7.1 Pulse Breakaway Characterization

MotorSuite v14.7.1 is a staged diagnostic and tuning assistant for bench-side BLDC motor characterization with AS5600 feedback and SimpleFOC Mini.

It is **not** a validated industrial autotuner. It does **not** provide human-attached safety readiness. It does not add current sensing and it does not convert voltage-mode commands into measured torque/current.

## Control context

- SimpleFOC runs voltage torque mode.
- `q_cmd_v` is q-axis voltage effort, not measured torque/current.
- No current sensing is available.
- Static friction, voltage deadband, stick-slip, cable slack, and mechanism asymmetry can dominate early motion.
- Current known-good `Control Sign` remains `-1` unless diagnostics prove otherwise.
- The tool must not change wiring, encoder sign, or `Control Sign` automatically.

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

## Recommended staged workflow

1. Run **V Benchmark**.
2. Validate sign convention: `V 1` must produce positive measured delta and `V -1` must produce negative measured delta.
3. Run **Pulse Breakaway Sweep**. This is the default low-effort excitation characterization stage.
4. Continue to conservative M baseline only if the pulse sweep finds a repeatable bidirectional controlled-step region.
5. Use Deadband / Effort Sweep and later Gain Sweep only after excitation has been validated.
6. Run FF/Floor/Slew Sweep only after gentle M baseline passes.
7. Run Repeatability only after a validated candidate exists.

Default automated M characterization remains conservative:

```text
M ±0.30 rad | 8 s | candidate effort
```

Aggressive moves such as `M ±1 rad | 1 s | 0.8 V` are stress/repeatability tests only, not default tuning tests.

## Pulse Breakaway Sweep

Pulse Breakaway Sweep is the default low-effort characterization stage.

It uses the firmware pulse command:

```text
P <direction> <pulse_ms> <q_v> <settle_ms> <repeats>
```

Examples:

```text
P 1 5 0.035 300 5
P -1 10 0.040 300 5
```

Default matrix:

```text
directions: +1, -1
q_v candidates: 0.030, 0.035, 0.040, 0.045 V
pulse_ms candidates: 5, 10, 20 ms
settle_ms: 300
repeats: 5
```

The pulse command does **not** reuse the continuous `V` command minimum effort clamp. It can test below `0.05 V`.

Firmware pulse verdicts:

```text
no_motion
controlled_step
wrong_direction
excessive_jump
fault
```

A condition is considered repeatable controlled-step only if repeated pulses are small, direction-correct, non-faulting, and consistent.

A usable pulse region exists only if the **same pulse_ms and q_v** are repeatable controlled-step in both directions.

If Pulse Breakaway Sweep finds:

- bidirectional repeatable controlled-step: proceed to very conservative M baseline only.
- one-direction-only behavior: do not continue PID tuning; inspect asymmetry, slack, friction, or mechanics.
- no controlled motion: do not continue PID tuning.
- excessive jump: stop tuning and inspect mechanics/driver/control mode.

## Continuous Q Effort Sweep — Advanced

The previous continuous V-based Q Effort Sweep is preserved but renamed/treated as advanced.

It sends commands like:

```text
V 1 1.0 <effort>
V -1 1.0 <effort>
```

This can produce large motion and is no longer the default low-effort breakaway characterization method.

## Export bundle

Troubleshooting export preserves the existing bundle and adds pulse outputs:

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

`pulse_breakaway_results.csv` contains one row per pulse repeat.

`pulse_breakaway_summary.md` contains condition-level verdicts and the bidirectional pulse recommendation.

## Safety note

No GUI recommendation means the system is ready for human-attached testing. This remains a bench diagnostic tool only.
