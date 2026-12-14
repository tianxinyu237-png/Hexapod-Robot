@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo 正在启动六足拆解台 ……
echo 浏览器会自动打开 http://127.0.0.1:8123/index.html
echo 关掉这个黑窗口 = 停止服务
start "" "http://127.0.0.1:8123/index.html"
python -m http.server 8123 --bind 127.0.0.1
