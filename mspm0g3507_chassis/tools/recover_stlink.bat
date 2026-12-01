@echo off
setlocal
echo.
echo ST-LINK MSPM0G3507 recovery flash
echo.
echo Connect ST-LINK RST to the board NRST pin.
echo Keep the motor-enable switch OFF and lift the wheels.
echo.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0recover_stlink.ps1"
set RESULT=%ERRORLEVEL%
echo.
if not "%RESULT%"=="0" (
    echo Recovery failed. Check ST-LINK RST/NRST, GND, 3V3 reference, and target power.
) else (
    echo Recovery flash completed successfully.
)
pause
exit /b %RESULT%
