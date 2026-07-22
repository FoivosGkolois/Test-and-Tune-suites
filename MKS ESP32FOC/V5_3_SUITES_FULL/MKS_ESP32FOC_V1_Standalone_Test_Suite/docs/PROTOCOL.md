# Serial protocol

Baud: 115200, ASCII, newline terminated.

Host command:

```text
CMD,<id>,<VERB>[,<arg>...]
```

Main verbs:

- `HELLO`
- `STATUS`
- `START_TELEM`
- `STOP_TELEM`
- `PING`
- `INIT_FOC`
- `ENABLE`
- `DISABLE`
- `ESTOP`
- `SET_TARGET,<float>`
- `SET_PID,<P>,<I>` (CURRENT_FOC only, motor disabled)

Telemetry schema:

```text
TEL,stage,sample_index,timestamp_ms,state,enabled,foc_ready,
angle_rad,velocity_rad_s,raw_angle,magnet,adc_a_raw,adc_b_raw,
ia_A,ib_A,ic_A,iq_A,id_A,target,fault,loop_us
```

`ESTOP` is intentionally not clearable by software. Reboot is required.
