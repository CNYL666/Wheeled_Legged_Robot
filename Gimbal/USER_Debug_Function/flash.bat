@echo off
REM STM32H723 flash-only wrapper (build + flash + reset, no debugger)
REM Usage:
REM   flash.bat              build + flash
REM   flash.bat -NoBuild     flash existing ELF only

powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash.ps1" %*
if errorlevel 1 (
    echo.
    echo [FAILED] Flash script exited with error.
    pause
    exit /b 1
)
echo.
echo [SUCCESS] Done.
pause
