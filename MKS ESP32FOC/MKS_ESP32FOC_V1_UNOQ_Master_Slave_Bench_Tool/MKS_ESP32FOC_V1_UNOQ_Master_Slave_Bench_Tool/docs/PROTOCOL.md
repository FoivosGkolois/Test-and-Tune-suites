# Protocol summary

Both links are newline-delimited CSV.

## PC to UNO Q

```text
CMD,<id>,HELLO
CMD,<id>,STATUS
CMD,<id>,START_TELEM
CMD,<id>,CHECK_MKS
CMD,<id>,CALIBRATE_MKS
CMD,<id>,SAVE_MKS_CONFIG
CMD,<id>,ERASE_MKS_CAL
CMD,<id>,ARM
CMD,<id>,DISARM
CMD,<id>,ESTOP
CMD,<id>,CLEAR_FAULT
CMD,<id>,SET_ZERO
CMD,<id>,SET_MODE,<TORQUE|VELOCITY|POSITION>
CMD,<id>,SET_PROFILE,<HOLD|RAMP|SINE>,<p1>,<p2>,<p3>,<duration_s>
CMD,<id>,START_TEST
CMD,<id>,STOP_TEST
```

The GUI also sends power, safety, current-PI, outer-PID and motor parameters.

## UNO Q to MKS

Stable slave-node contract:

```text
MKS_CMD,<id>,HELLO
MKS_CMD,<id>,GET_STATE
MKS_CMD,<id>,START_TELEM
MKS_CMD,<id>,CALIBRATE
MKS_CMD,<id>,SAVE_CONFIG
MKS_CMD,<id>,ERASE_CAL
MKS_CMD,<id>,ARM
MKS_CMD,<id>,DISARM
MKS_CMD,<id>,ESTOP
MKS_CMD,<id>,CLEAR_FAULT
MKS_CMD,<id>,SET_ZERO
MKS_CMD,0,SET_IQ,<sequence>,<Iq_A>
MKS_CMD,<id>,SET_POWER,<supply_V>,<voltage_limit_V>,<alignment_voltage_V>
MKS_CMD,<id>,SET_HARD_LIMITS,<max_current_A>,<max_speed_rad_s>,<min_angle_rad>,<max_angle_rad>,<slew_A_s>
MKS_CMD,<id>,SET_CURRENT_PI,<P>,<I>
MKS_CMD,<id>,SET_MOTOR,<Kt_Nm_A>,<direction_sign>
MKS_CMD,0,HEARTBEAT
```

## MKS replies

```text
MKS_ACK,<id>,<verb>,<detail>
MKS_NACK,<id>,<reason>
MKS_HELLO,...
MKS_STATE,...
MKS_EVENT,...
MKS_TEL,...
```

## Safety properties

- Commands are rejected unless the required state is satisfied.
- Current targets use a monotonic sequence number.
- MKS disables the motor when the master link stops updating.
- ESTOP is latched until reboot.
