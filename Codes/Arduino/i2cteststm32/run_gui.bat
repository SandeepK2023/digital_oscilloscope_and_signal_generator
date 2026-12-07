@echo off
title STM32 DSO ^& Signal Generator GUI
echo Starting STM32 DSO & Signal Generator GUI...
python "%~dp0dso_gui.py"
if %errorlevel% neq 0 (
    echo.
    echo [ERROR] Python GUI exited with code %errorlevel%.
    pause
)
