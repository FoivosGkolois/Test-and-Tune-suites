# MotorSuite v14.8.0 Parameter Rationale

## Scope

This tool characterizes the BLDC + AS5600 + SimpleFOC Mini stack in SimpleFOC torque-voltage mode. It does not measure current, torque, cable tension, or knee torque.

Therefore the parameters are engineering-safe bench ranges, not biological assistance ranges.

## Source-backed constraints

### SimpleFOC mode

SimpleFOC voltage torque mode accepts q-axis voltage as the torque-mode command. The library then computes the three phase voltages. This means `q_cmd_v` is a voltage-effort command, not measured torque/current/force.

### AS5600 / sensor feedback

AS5600 feedback is used for rotor-angle feedback and diagnostic motor-angle measurements. It makes FOC commutation closed-loop with respect to rotor angle, but it still does not make the system closed-loop in cable force.

### Driver limits

SimpleFOC Mini documentation lists a DRV8313-based board, 8-35 V supply, max 2.5 A per phase, and warns that it is mainly intended for gimbal motors with internal resistance above 10 ohm. Our motor stack is therefore treated conservatively.

### Exosuit control reference

The original knee-exosuit paper regulates thread tension for transparency: slack starts near 5 N, transparency threshold is 5.5 N, sensor range is 100 N, and stability was judged experimentally by reducing the effective upper force value until marginal 2-3 Hz oscillations appeared. During powered stair trials, the paper reports thread force around 30-35 N during assistance.

This supports the design choice that real exoskeleton control should eventually close an outer tension loop. Until a tension sensor exists, this tool only bounds voltage-effort behavior.

### Cable-driven exosuit literature

Recent cable-driven exosuit work emphasizes test-bench/friction identification and tension control. Sensorless tension control is possible, but it still requires dedicated modeling and validation; it cannot be assumed from q-voltage alone.

## Implemented bench ranges

### Supply voltage

- GUI default: 24.0 V
- Firmware accepted range: 8.0-35.0 V
- Must be set before SimpleFOC init with `U <supplyV>`
- Locked after init; changing it requires power-cycle/reconnect

Reason: SimpleFOC Mini operates in this supply range, and the GUI must match the real PSU because SimpleFOC uses `voltage_power_supply` for modulation/scaling.

### Pulse Breakaway Sweep

- q sweep default: 0.20-1.20 V, step 0.20 V
- firmware pulse cap: 1.50 V
- duration default: 10-50 ms, step 10 ms
- repeats default: 5
- settle default: 300 ms
- motion threshold: 0.005 rad
- max accepted per-pulse delta: 0.20 rad

Reason: 0.050 V was too low to be a realistic breakaway sweep for this actuator. The new range remains low-energy compared with continuous V tests, but can actually expose static friction, stick-slip, sign errors, and small repeatable steps.

### Continuous Q Effort Sweep

- default: 0.30-1.50 V, step 0.30 V
- duration: 0.60 s
- advanced only

Reason: continuous q-voltage injects more energy than pulses. It is useful only as coarse direct-voltage characterization and should not be the default path.

### M diagnostic baseline

- target: 0.30 rad
- duration: 8.0 s
- max q: 1.00 V
- repeats: 1

Reason: M is a custom outer motor-angle diagnostic, not final exoskeleton control. It is kept gentle and slow to avoid confusing motor PID tuning with the real voltage-effort characterization goal.

### Gain Sweep

- marked advanced
- still P-first
- Ki/Kd remain 0 by default

Reason: we do not need perfect servo tracking for the exoskeleton stage. Gain sweep is only useful after voltage breakaway and deadband characterization pass.

### Controller limits export

The GUI now exports/copies a compact controller-limits proposal:

- control mode
- current-sensing flag
- supply voltage
- control sign
- q-voltage min effective region
- recommended bench q max
- slew rate
- M diagnostic bounds
- explicit human-test-ready=false

Reason: these are the values that matter for the real exoskeleton controller. Raw PID gains are secondary.

## Interpretation rule

If a q-voltage value works on the bench, it means only:

> this actuator moved repeatably under that voltage-effort command in that mechanical condition.

It does not mean:

- known cable tension,
- known motor torque,
- known current,
- safe human assistance,
- validated knee torque.

## Recommended workflow

1. Apply correct supply voltage.
2. Initialize once.
3. Run V Benchmark.
4. Run Pulse Breakaway Sweep.
5. Only if pulse breakaway is bidirectional/repeatable: run gentle M baseline.
6. Only if M baseline is stable: run deadband/effort and optional advanced gain/shaping sweeps.
7. Export controller limits and logs.

