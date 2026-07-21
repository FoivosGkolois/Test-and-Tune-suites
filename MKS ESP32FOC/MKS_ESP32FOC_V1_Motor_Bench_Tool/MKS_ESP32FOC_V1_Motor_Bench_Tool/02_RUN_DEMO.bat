@echo off
cd /d "%~dp0"
py pc\mks_motor_bench_gui.py --demo
if errorlevel 1 python pc\mks_motor_bench_gui.py --demo
pause
