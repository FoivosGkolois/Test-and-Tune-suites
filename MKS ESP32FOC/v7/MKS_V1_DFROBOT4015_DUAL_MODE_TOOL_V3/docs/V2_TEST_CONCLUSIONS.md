# Conclusions from the supplied V2 screenshot

Observed settings:

- FOC request: 250 us
- actual reported rate: about 3558.7 Hz
- PI: P=10, I=2, Tf=0.002 s
- current bench: ±4 A
- hold: 1.5 s
- zero interval: 3 s

Observed behaviour:

- requested/applied/target/current_sp reached ±4 A
- positive measured Iq was about 2.0–2.5 A
- positive Id was also about 1.7–2.2 A
- negative measured Iq was about -2.0 to -3.0 A
- negative Id was much closer to zero
- rotor speed became high, so the test was strongly affected by acceleration,
  back-EMF and available voltage

Interpretation:

1. The command mapping is no longer the main failure.
2. Fast and slow loops are separated successfully.
3. Current control is not yet symmetric or validated.
4. An unloaded 4 A step is a poor tuning experiment because the motor rapidly
   accelerates and the controller reaches voltage limitations.
5. Voltage FOC commissioning should remain available as the reference mode.
6. Current PI tuning should begin at 0.2 A and increase only after Iq/Id are
   consistent in both directions.
