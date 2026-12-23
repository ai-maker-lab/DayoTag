@echo off
setlocal
cd /d "%~dp0"
pwsh -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\build_firmware.ps1" build %*
set "EXITCODE=%ERRORLEVEL%"
echo.
if "%EXITCODE%"=="0" (
  echo Build finished.
) else (
  echo Build failed with exit code %EXITCODE%.
)
pause
exit /b %EXITCODE%
