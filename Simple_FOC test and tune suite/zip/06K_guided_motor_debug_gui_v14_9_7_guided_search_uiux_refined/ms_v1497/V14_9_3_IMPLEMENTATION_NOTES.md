# MotorSuite v14.9.3 — No-force unrestricted cleanup

## Core policy

No-force sensor auto tests are now fully unrestricted by motor-angle delta and force abort limits.

- No-force V Benchmark sends `V`, not `VA`.
- No-force Continuous Q Response Sweep sends `V`, not `VA`.
- No-force Pulse Breakaway sends `PB`; max delta is recorded/derived only, not used as an abort/reject criterion.
- Firmware ignores VA max-delta abort unless the force sensor path is enabled.

The remaining hard limits are electrical/firmware caps, driver faults, explicit STOP, and SimpleFOC/driver behavior.

## Removed from visible no-force workflow

These legacy servo-diagnostic controls were removed from the no-force auto-test surface:

- Deadband / Effort Sweep
- Gain Sweep
- Feedforward / Floor / Slew Sweep
- visible PID / M parameter editor button

Their code is left in place only for backward compatibility and older logs; they are not part of the recommended controller characterization workflow.

## Recommended no-force workflow

1. Apply supply voltage and motor config before init.
2. Sensor sample.
3. Init.
4. V Benchmark.
5. Pulse Breakaway Sweep.
6. Optional Continuous Q Response Sweep only on a mechanically safe bench setup.
7. Optional Gentle Winch Motion Diagnostic.
8. Repeatability.
9. Export `controller_limits.yaml`.

## Force sensor workflow

The force-sensor tab keeps the safety/characterization guards:

- `VA` with optional angle-delta abort.
- force peak abort.
- force logging fields.

This separation is intentional: unrestricted no-force bench characterization; guarded force/tension characterization.
