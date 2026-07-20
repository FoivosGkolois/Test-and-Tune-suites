@echo off
setlocal
cd /d "%~dp0"

set GUI_SCRIPT=bldc_simple_bench_gui_v1_9_1_port_default_SAFE.py

if not exist "%GUI_SCRIPT%" (
    echo ERROR: %GUI_SCRIPT% not found in this folder.
    echo Put this .bat in the same folder as the GUI .py file.
    pause
    exit /b 1
)

where py >nul 2>nul
if %errorlevel%==0 (
    py -3 "%GUI_SCRIPT%"
) else (
    python "%GUI_SCRIPT%"
)

if errorlevel 1 (
    echo.
    echo GUI exited with an error.
    pause
)
