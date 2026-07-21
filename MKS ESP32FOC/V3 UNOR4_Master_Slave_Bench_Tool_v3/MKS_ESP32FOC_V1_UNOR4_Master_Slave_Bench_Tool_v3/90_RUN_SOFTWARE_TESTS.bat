@echo off
cd /d "%~dp0"
set PYTHONPATH=pc
py -m pytest pc\tests -q
if errorlevel 1 python -m pytest pc\tests -q
pause
