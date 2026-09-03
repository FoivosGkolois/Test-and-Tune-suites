MKS 4015 FULL CHARACTERISATION v2
================================

Purpose
-------
One-shot, bench-only electrical characterisation of the DFRobot 4015 on the
MKS ESP32 FOC V1 using SimpleFOC's built-in characteriseMotor().

This v2 fixes the crash-prone ordering in v1. It follows the documented
SimpleFOC sequence:

  driver + current sense init
  -> motor.init()
  -> characteriseMotor()

It intentionally does NOT run initFOC() before characterisation.

Hardware setup
--------------
- NOT worn by a person.
- Cable unloaded / disconnected from the mechanical load if practical.
- Motor shaft free to move slightly.
- Normal 24 V MKS supply.
- Encoder and current-sense wiring left exactly as in the Master system.
- If using a bench PSU, a conservative current limit around 1.5-2 A is useful.

Run
---
1. Flash MKS_4015_FULL_CHARACTERISATION.ino to the MKS ESP32.
2. Open Serial Monitor at 115200 baud.
3. Wait for:
       MKS_4015_CHARACTERISATION_V2_READY
       TYPE=start
4. Send:
       start
   CR, LF, or CRLF are all accepted in v2.
5. Do not touch the motor during the test.
6. Wait for RESULT=OK or RESULT=FAILED.

What it does
------------
- Checks AS5600 presence and magnet status.
- Initialises the exact MKS 3PWM driver and inline current sense from the
  uploaded Master baseline.
- Measures zero-current phase-sense noise.
- Runs six SimpleFOC characterisations:
      2.0 V x2
      2.5 V x2
      3.0 V x2
- Prints each R/L result immediately.
- Calculates median R, Ld, Lq and run-to-run spread.
- Calculates Pq/Iq/Pd/Id/Tf candidates for 100/150/200/300 Hz current-loop BW.
- Disables motor output before the final report.

Terminal output
---------------
Only compact diagnostic markers and useful results are printed:
  STAGE=...
  CHAR_RUN=...
  RESULT=...

If the ESP32 ever crashes again, copy the LAST STAGE= line plus the complete
Guru Meditation backtrace.

IMPORTANT
---------
The tuning values printed by this tool are candidates only. Do NOT paste them
into the Master until the complete result block has been reviewed.

Keeping the compiled .ELF for ESP32 backtrace decoding
-------------------------------------------------------
The .ELF contains the compiled program plus symbol/address information. With
it, addresses such as 0x400d5c25 can be mapped back to the exact source line.

Arduino IDE 2 on Windows:
1. File -> Preferences -> enable "Show verbose output during compilation".
2. Click Verify once.
3. In the output, note the temporary build folder. It is commonly under:
     C:\Users\<you>\AppData\Local\Temp\arduino\sketches\<hash>\
4. Before compiling a different version, copy the file ending in:
     .ino.elf
   to a permanent folder next to your trial/logs.

Simple PowerShell search if you cannot find it:
  Get-ChildItem "$env:LOCALAPPDATA\Temp\arduino" -Recurse -Filter *.elf |
    Sort-Object LastWriteTime -Descending |
    Select-Object -First 10 FullName,LastWriteTime

Keep the .elf from the EXACT firmware build that produced the crash.
