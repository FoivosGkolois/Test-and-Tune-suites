# Engineering rationale

## Architecture

The MKS ESP32 FOC V1 is treated as a local motor-control node, not as a passive three-PWM shield. Its ESP32 owns:

- AS5600 acquisition,
- phase PWM generation,
- fast `loopFOC()`,
- current sensing,
- local target clamping,
- communication watchdog,
- output-disable lifecycle.

The future STM32 integration should send only a validated low-level target and consume motor status. The existing STM32 remains responsible for sensors, outer tension control and system safety.

## Why voltage FOC precedes current FOC

Voltage FOC validates encoder direction, electrical alignment and phase actuation without placing noisy or incorrectly mapped current measurements inside the control loop. Current FOC is attempted only after the current-sense zero/noise path and voltage FOC have passed.

## Why current-sense gains are not manually inverted

Makerbase's old SimpleFOC 2.1.1 example manually multiplies gains by -1. This suite targets SimpleFOC 2.4.0 and allows `initFOC()` to perform the documented current-sense phase and polarity alignment. Hard-coding old gain inversions could double-invert a correctly aligned channel.

## Control rates

Telemetry is intentionally limited to 50 Hz. The FOC loop runs continuously and is not paced by telemetry or GUI rendering. This prevents serial output from degrading the current loop.

## Limits

The voltage and current command limits are intentionally lower than the final expected operating range. They are characterization limits, not final exosuit assistance limits.
