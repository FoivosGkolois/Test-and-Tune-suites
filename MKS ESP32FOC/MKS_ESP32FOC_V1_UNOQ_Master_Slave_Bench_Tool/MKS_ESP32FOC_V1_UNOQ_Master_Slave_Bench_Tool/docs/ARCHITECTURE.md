# Architecture

## Data flow

```text
PC GUI
  | USB serial: bench orchestration, configuration, logging
  v
Arduino UNO Q
  | 100 Hz outer control: profiles, position/velocity PID, stall/time checks
  | UART: current target, limits, arm/disarm, heartbeat
  v
MKS ESP32FOC V1
  | fast current FOC, AS5600, current sensing, local watchdog and hard limits
  v
BLDC motor
```

## Ownership

### Python GUI

- Test configuration and orchestration.
- Live plots and structured logs.
- No direct access to the MKS during normal use.

### UNO Q

- Stable master-side motor contract.
- Torque/position/velocity test modes.
- HOLD/RAMP/SINE profile generation.
- Position and velocity outer PID.
- 100 Hz target production.
- Host timeout, link timeout, duration, stall and test-level safety.

### MKS

- One-time FOC/current-sense commissioning.
- Persistent calibration storage.
- Fast `loopFOC()` and q-axis current control.
- AS5600 and phase-current ownership.
- Current slew, current/speed/angle hard limits.
- Master heartbeat timeout and local fault shutdown.

## Why it is final-like

The GUI is only a bench source of desired motion. The UNO Q-to-MKS protocol already has the same responsibilities required in the exoskeleton: initialize/status, arm, bounded effort target, heartbeat, telemetry, fault and safe disable. In final integration, the bench profile generator is replaced by the real assistance/tension controller; the MKS slave firmware and its low-level contract can remain unchanged.
