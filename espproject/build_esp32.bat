@echo off
REM ESP32 build wrapper - must run outside MSYS
REM Clear MSYS markers so ESP-IDF does not refuse to run
set MSYSTEM=
set MSYS2_PATH_TYPE=
set MSYS=
set MINGW_PREFIX=

set IDF_PATH=D:\esp\Espressif3.1.0\frameworks\esp-idf-v5.3.1
set IDF_TOOLS_PATH=D:\esp\Espressif3.1.0
set IDF_PYTHON_ENV_PATH=D:\esp\Espressif3.1.0\python_env\idf5.3_py3.11_env
set PY=D:\esp\Espressif3.1.0\python_env\idf5.3_py3.11_env\Scripts\python.exe

REM Tools go first on PATH
set PATH=D:\esp\Espressif3.1.0\tools\cmake\3.24.0\bin;D:\esp\Espressif3.1.0\tools\ninja\1.11.1;D:\esp\Espressif3.1.0\tools\xtensa-esp-elf\esp-13.2.0_20240530\xtensa-esp-elf\bin;D:\esp\Espressif3.1.0\tools\idf-exe\1.0.3;D:\esp\Espressif3.1.0\tools\ccache\4.8\ccache-4.8-windows-x86_64;%PATH%

cd /d D:\project\hexapod_robot\espproject
"%PY%" "%IDF_PATH%\tools\idf.py" %* 
