@echo off
chcp 65001 >nul
cd /d "%~dp0"
title hexapod remote - UDP pad

echo ============================================================
echo   hexapod remote control (PC side)
echo   press Enter  = auto discover the robot on WiFi (recommended)
echo   type an IP   = use that IP directly
echo   type test    = self test on 127.0.0.1:9999 (no robot needed)
echo ============================================================
echo.
set /p IP=input ESP32 IP or Enter for auto-discover: 
if "%IP%"=="" set IP=auto
set PORT=8888
if /I "%IP%"=="test" (
  set IP=127.0.0.1
  set PORT=9999
)
if not "%PORT%"=="9999" (
  set /p PORT="port (Enter = 8888): "
  if "%PORT%"=="" set PORT=8888
)

echo.
echo ------------------------------------------------------------
echo   stick map
echo     left stick Y   forward / back
echo     left stick X   strafe left / right
echo     right stick X  rotate
echo     right stick Y  body height
echo     D-pad          speed adjust
echo     hold A         emergency stop
echo     LB / RB        gait style
echo     Back           body height reset
echo   Ctrl+C to quit
echo ------------------------------------------------------------
echo.

if "%IP%"=="127.0.0.1" (
  echo [self test] starting receiver: test_receiver.py --port %PORT%
  echo.
  start "no-ESP32" python test_receiver.py --port %PORT% --seconds 900
  timeout /t 2 >nul
)

python pc_pad_bridge.py --host %IP% --port %PORT%
pause
