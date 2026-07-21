# Serial protocol

115200 baud, newline-delimited CSV.

Commands:

```text
CMD,<id>,HELLO
CMD,<id>,STATUS
CMD,<id>,START_TELEM
CMD,<id>,STOP_TELEM
CMD,<id>,PING
CMD,<id>,SET_POWER,<supply_V>,<driver_limit_V>,<alignment_V>
CMD,<id>,SET_LIMITS,<max_A>,<max_rad_s>,<min_rad>,<max_rad>,<max_s>,<stall_A>,<stall_rad_s>,<stall_s>,<Iq_slew_A_s>
CMD,<id>,SET_MOTOR,<Kt_Nm_A>,<direction_sign>
CMD,<id>,SET_CURRENT_PI,<P>,<I>
CMD,<id>,SET_OUTER_PID,<POSITION|VELOCITY>,<Kp>,<Ki>,<Kd>,<I_limit>,<D_tau_s>,<deadband>
CMD,<id>,INIT_FOC
CMD,<id>,ARM
CMD,<id>,SET_ZERO
CMD,<id>,SET_MODE,<TORQUE|VELOCITY|POSITION>
CMD,<id>,SET_TARGET,<value>
CMD,<id>,SET_PROFILE,<HOLD|RAMP|SINE>,<p1>,<p2>,<p3>,<duration_s>
CMD,<id>,START_TEST
CMD,<id>,STOP_TEST
CMD,<id>,DISARM
CMD,<id>,CLEAR_FAULT
CMD,<id>,ESTOP
```

Profiles:

- HOLD: `p1=target`; p2/p3 ignored.
- RAMP: `p1=start`, `p2=end`, `p3=ramp duration`.
- SINE: `p1=offset`, `p2=amplitude`, `p3=frequency Hz`.

Telemetry schema is defined in `pc/protocol.py` and logged unchanged to CSV.
