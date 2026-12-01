@echo off
setlocal
echo.
echo ST-LINK MSPM0G3507 flash
echo Keep the motor-enable switch OFF and lift the wheels.
echo.
echo Hold BSL, tap RESET, and keep BSL held until OpenOCD connects.
echo Press any key while still holding BSL to start flashing.
pause
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash_stlink.ps1"
set RESULT=%ERRORLEVEL%
echo.
if not "%RESULT%"=="0" (
    echo Flash failed. Check ST-LINK wiring, GND, 3V3 reference, and target power.
) else (
    echo Flash completed. You may start debugging or reset the board.
)
pause
exit /b %RESULT%
