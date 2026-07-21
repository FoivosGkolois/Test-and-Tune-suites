PROTOCOL SUMMARY
================

PC -> Arduino master: CSV text commands over USB.
Arduino master -> MKS: MKS_CMD frames over Serial1 at 230400 baud.
MKS -> Arduino master: ACK/NACK, state, configuration and 100 Hz telemetry.

MKS receives bounded Iq commands only during normal operation.
Position and velocity PID run on the Arduino master, matching the intended final exoskeleton architecture.

MKS UART pins are configurable; Arduino Serial1 remains D0/D1.
All nodes boot disabled, target zero, and use communication timeouts.
