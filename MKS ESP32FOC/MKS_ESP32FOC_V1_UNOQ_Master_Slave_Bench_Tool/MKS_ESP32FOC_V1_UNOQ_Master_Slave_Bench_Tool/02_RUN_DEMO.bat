@echo off
cd /d "%~dp0"
py pc\mks_unoq_bench_gui.py --demo
if errorlevel 1 python pc\mks_unoq_bench_gui.py --demo
