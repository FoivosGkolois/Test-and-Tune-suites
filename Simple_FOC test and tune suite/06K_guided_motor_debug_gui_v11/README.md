# 06K Guided Motor Debug GUI v11

This package keeps the 06K GUI-ready Arduino firmware and updates only the Python GUI usability layer.

## What v11 adds

- Plot mode selector inside the plot window:
  - **Overlay from t=0**: default, best for comparing repeated V/M runs.
  - **Timeline sequence**: shows runs in execution order with small gaps.
- Tickable run visibility controls inside the plot window.
- Legends now show only `run 1`, `run 2`, etc. and are placed outside the axes so they do not cover plots.
- Hovering over a plotted trace shows the full run information, for example:
  - `run 1 | V+ | 0.5 s | 1.5 V | Δ=15.46 rad | avg=30.91 rad/s | nFT=1`
- Plot data reset remains fully manual.
- Previous v8 behavior is preserved:
  - dark plot window,
  - responsive main window,
  - controller parameters in separate window,
  - copy full log,
  - Arduino log word wrap,
  - no CSV/export controls.

## Recommended plot workflow

For V sanity checks and repeated diagnostic trials, use **Overlay from t=0**.

Use **Timeline sequence** only when you want to inspect the order in which a guided workflow ran.

Use the run visibility checkboxes to temporarily hide traces that overlap or distract.

## First verification

1. Connect to Arduino.
2. Run `s`, `i`, `p` or the Initialize Motor button.
3. Run Foundation Check.
4. Open V foundation plots.
5. Check that `run 1` and `run 2` are separate traces and can be toggled independently.


## v11 changes
- Init is one-shot in normal GUI workflow; repeated init is blocked because it can break actuation state.
- Foundation Check skips init after init has already been attempted.
- Plot controls and run visibility moved into the Plot channels tab; the plot window only shows graphs.
- Plot legends removed from axes; run visibility list contains run labels and colors.
- Hover now reports only x/y values near the cursor.
