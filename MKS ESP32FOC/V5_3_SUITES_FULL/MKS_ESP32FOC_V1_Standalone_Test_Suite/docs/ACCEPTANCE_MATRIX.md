# Acceptance matrix

| Stage | Required observation | Stop condition |
|---|---|---|
| Encoder | Stable I2C, magnet OK, smooth raw angle | Missing/weak magnet, random jumps, I2C fault |
| Current zero | Near-zero mean and bounded noise with outputs disabled | Large offset, spikes, drift, driver unexpectedly active |
| Voltage FOC | Alignment succeeds, smooth reversible low-voltage torque | Violent vibration, wrong/uncontrolled motion, rapid heating |
| Current FOC | Iq tracks small target; Id remains much smaller | Iq runaway, Id comparable to Iq, oscillation, heat |
| Watchdog | Unplug/stop host heartbeat disables motor < 0.75 s | Motor remains enabled |
| ESTOP | Target zero and output disabled; reboot required | Software can re-enable without reboot |
