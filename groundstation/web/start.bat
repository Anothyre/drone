@echo off
rem  TOP/GND groundstation - one command.
rem     start.bat          real drone  (192.168.4.1:14550)
rem     start.bat mock     local test  (mock drone on 127.0.0.1:14550)
setlocal
cd /d "%~dp0"
if not exist "dist\index.html" (
  echo [gs] building UI ...
  call npm install || goto :err
  call npm run build || goto :err
)
if /i "%~1"=="mock" (
  start "mock drone" cmd /k py -3.12 ..\mock_drone.py
  py -3.12 public\bridge\bridge.py --open --local
) else (
  py -3.12 public\bridge\bridge.py --open %*
)
goto :eof
:err
echo [gs] UI build failed
pause
