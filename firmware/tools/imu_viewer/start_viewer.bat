@echo off
rem Double-click launcher: bypasses PowerShell execution policy for this one script.
rem Usage: start_viewer.bat            -> asks for COM port
rem        start_viewer.bat COM10      -> uses COM10
rem        start_viewer.bat mock       -> demo without hardware
if /I "%~1"=="mock" (
  powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_viewer.ps1" -Mock
) else if "%~1"=="" (
  powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_viewer.ps1"
) else (
  powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_viewer.ps1" -Port %~1
)
pause
