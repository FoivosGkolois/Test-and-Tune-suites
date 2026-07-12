FULL RUNTIME OBSERVABILITY SUITE
Baseline: Thesis_master(8), branch rescue/sensor-stability-20260711, commit 9ef9655
Mode: Diagnostic test-branch instrumentation. Not a production patch.

PURPOSE
This suite runs the real Mode 1 System Control GUI and the real SystemRuntime while adding a second Observability window inside the same Python process.

It does NOT open COM3 twice.
The same serial transport used by the GUI is observed internally, so there is no serial-port competition.

WHAT THE WINDOWS SHOW
1. STM32 acquisition / recovery
   - loop timing and jitter
   - total sensor-read duration
   - thigh/shank/AS5600 raw health and failure reason
   - Wire1 restart/recheck/recovery counters
   - motor state and repeated FAULT cleanup

2. Serial boundary / protocol
   - raw RX/TX line rates
   - serial gaps and parser errors
   - command counts
   - firmware telemetry write duration
   - attempted versus completed telemetry frames

3. PC runtime / GUI / recorder
   - per-frame runtime processing duration
   - Tk GUI event-loop lag
   - RuntimeEvent queue depth
   - recorder queue depth and enqueue cost
   - packet rate and telemetry state

4. Evidence-based conflict detector
   - correlates every sensor drop with the previous/next 2 seconds of:
     firmware recovery, command traffic, serial gaps, GUI backlog, and recorder load
   - proposes code removal/refactoring only when a specific evidence rule is met

SAFETY / INVARIANTS
- Production TELEM field order and STATE schema remain unchanged.
- Active protocol and command semantics remain unchanged.
- I2C acquisition/recovery behavior remains unchanged apart from counters/timing reads.
- GUI behavior and trial logger behavior remain delegated to the current master source.
- Do not use this on a worn exoskeleton.
- Motor-enable testing is bench-only and mechanically unloaded.
- The suite does not intentionally force q_voltage_cmd_V to zero. Skip motor enable unless the bench hardware state is already safe and validated.

INSTALL / EXTRACT
Extract this ZIP to a standalone folder, for example:
D:\Downloads\full_runtime_observability_suite

Do not copy the suite into Thesis_master.

FIRMWARE TO UPLOAD
Before running the Python launcher, upload exactly:
firmware\full_runtime_observability\full_runtime_observability.ino

The sketch contains a private diagnostic copy of ExoStm32Core under its own src folder. It does not require replacing the production Arduino library.

Close Arduino Serial Monitor after uploading.
Do not run another serial script in parallel.

RUN COMMAND
From the extracted suite folder:

python host\run_observed_mode_1.py --master "C:\Users\phevo\Desktop\Thesis_master" --port COM3

Alternatively run:
RUN_OBSERVED_MODE_1.bat

The normal main GUI and the Observability window will open together.
Use the normal main GUI exactly as usual.

RECOMMENDED TEST PHASES
Press the matching phase button in the Observability window immediately before each action.

1. CONNECTED_IDLE
   - Connect COM3.
   - Do not start the system.
   - Observe for 30 s.

2. SYSTEM_RUNNING
   - Press Start System.
   - Do not record.
   - Observe for 30 s.

3. RECORDING
   - Start a normal trial from the main GUI.
   - Observe for 60 s.
   - Stop the trial.

4. LIVE_PLOTS
   - Open the plot windows normally used during experiments.
   - Observe for 60 s.

5. SETTINGS_PUSH
   - Push the current STM32 parameters once, without changing values.
   - Observe for 30 s.

6. MOTOR_ENABLE_BENCH — optional, only when physically safe
   - Never perform this phase while wearing the device.
   - Use a mechanically unloaded bench setup.
   - Press Motor Enable once and observe the real FAULT/enable behavior for 30–60 s.
   - If the bench state is not proven safe, skip this phase.

7. Continue until a sensor drop is reproduced or until at least 120 s of the suspected phase has elapsed.

FINALIZATION
Close the MAIN GUI normally.
The console prints the final path.

The suite creates exactly one new session folder under:
C:\Users\phevo\Desktop\Thesis_master\diagnostic_logs\

That session folder contains exactly one final ZIP and no loose log files.

ZIP CONTENT
- raw_serial.jsonl
- firmware_debug.jsonl
- pc_metrics.jsonl
- commands.jsonl
- events.jsonl
- sensor_transitions.jsonl
- summary.txt
- evidence_report.txt
- manifest.json

RETURN TO THE SLAVE CHAT
Upload the one generated ZIP.
Do not upload the normal trial folder unless specifically requested.
