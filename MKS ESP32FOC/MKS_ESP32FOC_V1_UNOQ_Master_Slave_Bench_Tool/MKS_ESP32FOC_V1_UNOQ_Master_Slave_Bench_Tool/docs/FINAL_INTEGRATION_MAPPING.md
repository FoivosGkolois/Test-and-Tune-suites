# Mapping to the final exoskeleton motor driver

The intended final change remains limited to the existing motor-driver backend.

## Existing logical API

```text
initializeMotorDriver()
disableMotorOutput()
updateMotorDriverTarget(safe_effort_cmd, enable_request, runtime_parameters)
serviceMotorDriverFast()
```

## MKS-backed implementation

### `initializeMotorDriver()`

- Start the UNO Q UART.
- Request `MKS_HELLO` and `MKS_STATE`.
- Accept READY only when calibration is present, FOC is ready and no fault exists.
- Do not align the motor during normal boot.

### `updateMotorDriverTarget(...)`

- Preserve `safe_effort_cmd` in `[-1, +1]`.
- Map it on the UNO Q to a bounded current target:

```text
Iq_target_A = safe_effort_cmd * configured_max_current_A
```

- Send `SET_IQ` with a sequence number.
- The MKS applies its own independent hard clamp.

### `disableMotorOutput()`

- Send zero current.
- Send `DISARM`.
- Keep the MKS output disabled until an explicit new ARM.

### `serviceMotorDriverFast()`

- Non-blocking UART receive/transmit service.
- Update a local snapshot of angle, velocity, current, readiness and fault.
- Detect MKS communication timeout.

## What does not need redesign

- Assistance decision.
- Transparency/tension controller.
- Safety supervisor.
- Main PC protocol.
- GUI and experiment logger.
- Existing normalized effort convention.

The bench UNO Q firmware proves the same boundary now. Later, only the source of `safe_effort_cmd` changes from bench profiles to the real controller.
