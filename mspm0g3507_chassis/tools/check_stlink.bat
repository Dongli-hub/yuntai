@echo off
setlocal
echo.
echo ST-LINK MSPM0G3507 connection check
echo This does not write Flash.
echo.
echo This board exposes SWD only in BSL mode.
echo Hold BSL, tap RESET, and keep BSL held until the connection completes.
pause
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0check_stlink.ps1"
set RESULT=%ERRORLEVEL%
echo.
if not "%RESULT%"=="0" (
    echo Connection check failed.
) else (
    echo Connection check passed.
)
pause
exit /b %RESULT%
