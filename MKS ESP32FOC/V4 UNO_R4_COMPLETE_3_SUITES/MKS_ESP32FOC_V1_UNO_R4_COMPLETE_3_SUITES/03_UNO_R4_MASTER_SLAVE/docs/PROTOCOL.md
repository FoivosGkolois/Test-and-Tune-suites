PROTOCOL SUMMARY
================

MKS command format on both USB and UART:
MKS_CMD,<id>,<verb>,<args...>

Direct PC -> MKS:
- PC claims USB ownership with CLAIM.
- Progressive commands include CURRENT_ZERO, INIT_VOLTAGE_FOC, CALIBRATE, INIT_SAVED, ARM, SET_VOLTAGE and SET_IQ.

UNO R4 -> MKS:
- The Arduino master uses Serial1 at 230400 baud.
- It sends bounded SET_IQ commands and heartbeat frames.
- Position and velocity PID remain on the Arduino master.

MKS responses:
- MKS_ACK / MKS_NACK
- MKS_STATE / MKS_CONFIG
- MKS_EVENT
- MKS_TEL at 100 Hz

The first 18 MKS_TEL fields and the first 11 MKS_CONFIG fields remain compatible with the master parser. Extra direct-bench diagnostics are appended afterwards.

MKS UART pins are configurable. UNO R4 hardware Serial1 remains D0/D1.
