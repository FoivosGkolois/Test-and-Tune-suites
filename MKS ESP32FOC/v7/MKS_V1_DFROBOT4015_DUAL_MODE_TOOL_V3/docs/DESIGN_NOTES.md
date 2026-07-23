# Design notes

## Source ideas retained

From `final tool.zip`:

- normalized effort to Iq mapping
- manually configurable current PI gains
- timed tests
- direct visibility of Iq/Id/Uq/Ud
- fresh SimpleFOC alignment

From `BLDC_simplesuite_v1_14_FULL_PID(3).zip`:

- explicit user-triggered initialization
- bench test before broader control tests
- manual duration and command settings
- user-controlled PID workflow
- clear separation between test configuration and execution

## Deliberate corrections

1. Initialization is exclusive.
2. FOC and telemetry are different runtime tasks.
3. FOC has a fixed periodic trigger and blocks between ticks.
4. Telemetry never calls motor, sensor or current-sense APIs.
5. No extra phase-current ADC read is performed.
6. P/I/Tf are manually adjustable after initialization.
7. Each run exposes the full current-command chain.
8. No R/L/KV model compensation is enabled in this version.
