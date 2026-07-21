@echo off
cd /d "%~dp0"
py pc\direct_mks_gui.py --view voltage_foc
if errorlevel 1 python pc\direct_mks_gui.py --view voltage_foc
