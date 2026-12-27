@echo off
REM Windows 11 1-click launcher (sets up venv + requirements.txt and starts Dual/Single ESP32 LoRa Monitor)
setlocal
set SCRIPT_DIR=%~dp0
if not exist "%SCRIPT_DIR%.venv_win\Scripts\python.exe" (
    where py >nul 2>nul && (py -3 -m venv "%SCRIPT_DIR%.venv_win") || (python -m venv "%SCRIPT_DIR%.venv_win")
)
"%SCRIPT_DIR%.venv_win\Scripts\python.exe" -c "import serial, esptool" >nul 2>nul
if errorlevel 1 (
    "%SCRIPT_DIR%.venv_win\Scripts\python.exe" -m pip install -r "%SCRIPT_DIR%requirements.txt"
)
"%SCRIPT_DIR%.venv_win\Scripts\python.exe" "%SCRIPT_DIR%dual_esp32_monitor.py" %*
