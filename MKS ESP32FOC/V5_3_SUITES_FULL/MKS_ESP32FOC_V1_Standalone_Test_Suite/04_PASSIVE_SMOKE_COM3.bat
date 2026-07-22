@echo off
cd /d "%~dp0"
py pc\passive_smoke.py --port COM3 --seconds 10
pause
