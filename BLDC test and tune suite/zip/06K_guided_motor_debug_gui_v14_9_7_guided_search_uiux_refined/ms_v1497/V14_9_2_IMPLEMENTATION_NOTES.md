# V14.9.2 Implementation Notes

Changes from v14.9.1:

- Added editable motor model parameters in the GUI characterization context:
  - pole pairs
  - phase resistance [ohm]
  - KV [rpm/V]
- Added Arduino command `MC <pp> <R_ohm> <KV>` to apply motor model before init.
- Motor config is locked after driver/motor/FOC init.
- Made V/VA max-delta abort optional: `0` disables it.
- Kept pulse max-delta as a useful-step classification threshold; it still prevents a breakaway sweep from being interpreted as controlled when the actuator jumps.
- Renamed the parameter editor conceptually to Advanced M/Winch Diagnostic Parameter Editor.

Design decision:
The no-force-sensor path should not be over-constrained for pure no-load bench tests. For cable/dummy-load tests, displacement bounds still matter and should be enabled deliberately.
