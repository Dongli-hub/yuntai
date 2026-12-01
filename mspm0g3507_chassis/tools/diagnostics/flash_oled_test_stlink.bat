@echo off
setlocal
echo.
echo MSPM0G3507 OLED-only diagnostic flash
echo.
echo Hold BSL, tap RESET, and keep BSL held until OpenOCD connects.
echo Keep the motor-enable switch OFF.
pause
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0..\flash_stlink.ps1" -HexPath "%~dp0build\oled_test.hex"
set RESULT=%ERRORLEVEL%
echo.
if not "%RESULT%"=="0" (
    echo OLED diagnostic flash failed.
) else (
    echo OLED diagnostic flashed successfully.
    echo Release BSL and tap RESET to run it.
)
pause
exit /b %RESULT%
