@echo off
setlocal
set "PY=%PUBLIC%\RobotTools\H743\python_env\Scripts\python.exe"
"%PY%" "%~dp0tools\test.py" --with-live-profile
if errorlevel 1 goto failed
"%PY%" "%~dp0tools\check_wiring.py"
if errorlevel 1 goto failed
"%PY%" "%~dp0tools\panel.py" --self-test
if errorlevel 1 goto failed
echo TESTS PASSED
pause
exit /b 0
:failed
echo TEST FAILED - see the output above.
pause
exit /b 1
