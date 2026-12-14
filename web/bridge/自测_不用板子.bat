@echo off
chcp 65001 >nul
cd /d "%~dp0"
title 自测 - 不接板子只验 UDP 链路
echo  模拟 ESP32 接收端 + 本地桥接，全程不需要硬件
echo.
start "ESP32模拟" python test_receiver.py --port 9999 --seconds 12
timeout /t 2 >nul
start "桥接直连" python pc_pad_bridge.py --host 127.0.0.1 --port 9999
timeout /t 8 >nul
taskkill /FI "WINDOWTITLE eq 桥接直连*" /F >nul 2>&1
echo.
echo  ESP32侧没报错 = 链路有效
pause
