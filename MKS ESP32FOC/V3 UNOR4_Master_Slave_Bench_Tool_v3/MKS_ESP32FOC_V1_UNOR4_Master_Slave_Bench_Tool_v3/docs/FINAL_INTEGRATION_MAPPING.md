# Final integration mapping

Validated components to carry toward `Thesis_master` later:

- MKS current-FOC slave firmware,
- UART command/status protocol,
- heartbeat, timeout, ESTOP and hard local limits,
- angle/current/fault feedback,
- UNO R4 communication adapter as boilerplate.

The standalone USB GUIs, direct PC outer loops and bench profiles remain outside `Thesis_master`.

During final integration, the bench command generator in the UNO R4 firmware is replaced by the existing exoskeleton assistance, tension-controller and safety outputs. The MKS continues to receive bounded Iq commands only.
