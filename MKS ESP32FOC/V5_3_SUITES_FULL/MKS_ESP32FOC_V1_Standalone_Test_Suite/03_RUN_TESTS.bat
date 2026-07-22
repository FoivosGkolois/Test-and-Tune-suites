@echo off
cd /d "%~dp0"
py -m pytest pc\tests -q
pause
