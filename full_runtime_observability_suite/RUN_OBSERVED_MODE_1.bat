@echo off
setlocal
cd /d "%~dp0"
python host\run_observed_mode_1.py --master "C:\Users\phevo\Desktop\Thesis_master" --port COM3
pause
