# MotorSuite v14.9.5 — Guided Search-Based Winch Characterization

## Purpose

This version turns the Simple Workflow into a true guided search workflow. The user no longer provides start/stop/step values for the main auto-characterization path. The user declares the setup and chooses a search profile; the tool internally generates q-voltage/pulse candidates and searches for:

- minimum acceptable q-voltage,
- maximum tested acceptable q-voltage,
- optimal q-voltage / pulse duration,
- drive floor,
- cable displacement estimate,
- optional force/tension observations.

## Main changes

1. Added `Search profile` to Simple Workflow:
   - Conservative
   - Standard
   - Extended

2. Simple auto-tests now ignore Advanced sweep fields.
   - No hidden dependency on pulse start/stop/step fields.
   - Internal profile candidates are logged in metrics.

3. Suggested parameter export now includes:
   - `Min acceptable q voltage`
   - `Max q voltage`
   - `Optimal q voltage`
   - `Optimal pulse duration`
   - `Drive floor q voltage`
   - `Q slew rate`
   - `Control sign`

4. Plot tab reworked:
   - Test-oriented preset buttons.
   - Tickable channels grouped by physical meaning.
   - Presets filter unavailable live-data channels when possible.

5. Advanced tabs renamed as Expert Debug.
   - They are no longer the normal workflow.
   - They remain available for diagnosis when auto-search gives suspicious results.

## Scientific/engineering rationale

The controller under development uses SimpleFOC torque-voltage mode without current sensing. Therefore q-voltage is an effort command, not measured torque, current, or cable force. For a cable/winch exosuit actuator, the useful characterization target is not PID gain perfection but repeatable voltage-to-motion/cable response under a declared load condition.

The guided auto-test therefore searches a safe/useful command window rather than merely replaying user-specified sweep commands.
