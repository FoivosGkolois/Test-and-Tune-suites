@echo off
cd /d "%~dp0"
py pc\direct_mks_gui.py --view basic
if errorlevel 1 python pc\direct_mks_gui.py --view basic
