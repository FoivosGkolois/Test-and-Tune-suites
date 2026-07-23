@echo off
cd /d "%~dp0"
py -3 -m pc.app
if errorlevel 1 python -m pc.app
pause
