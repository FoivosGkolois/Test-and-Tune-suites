# MotorSuite v14.9.4 — Guided Winch Characterization

Purpose: simplify the user-facing workflow while keeping advanced diagnostics available.

Main changes:
- First tab is now a minimum-input Simple Workflow.
- Core inputs: supply voltage, drum radius, load condition, motor pole pairs / resistance / KV.
- Main actions: Apply setup + init, Run no-force auto characterization, Run force-sensor auto characterization, Export suggested parameters.
- Export creates `suggested_parameters.txt` and `suggested_parameters.yaml` in `motor_suggested_parameters/suggested_<timestamp>/`.
- Suggested parameters are human-readable, for example: `Max q voltage: xx Volt`.
- Advanced no-force and force-sensor tabs remain available for detailed sweeps.

The tool remains a SimpleFOC torque-voltage bench characterization tool. It does not claim measured torque/current/force control or human-test readiness.
