@echo off
setlocal
set "PY=%PUBLIC%\RobotTools\H743\python_env\Scripts\python.exe"
if not exist "%PY%" (
  powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup_tools.ps1"
)
"%PY%" "%~dp0tools\panel.py"
if errorlevel 1 pause
