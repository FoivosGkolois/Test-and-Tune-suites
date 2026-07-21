@echo off
cd /d "%~dp0"
py pc\mks_master_slave_gui.py --view tests
if errorlevel 1 python pc\mks_master_slave_gui.py --view tests
