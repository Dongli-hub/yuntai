@echo off
setlocal
echo.
echo MSPM0G3507 minimal SWD diagnostic flash
echo.
echo Set PA18/BSL to 3V3, then power-cycle or reset the board before continuing.
echo Keep the motor-enable switch OFF.
pause
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0..\flash_stlink.ps1" -HexPath "%~dp0build\minimal_swd_test.hex"
set RESULT=%ERRORLEVEL%
echo.
if not "%RESULT%"=="0" (
    echo Minimal diagnostic flash failed.
) else (
    echo Minimal diagnostic flashed successfully.
    echo Now restore BSL to its default low position and power-cycle the board.
)
pause
exit /b %RESULT%
