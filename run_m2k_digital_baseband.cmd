@echo off
setlocal

set "SCRIPT_DIR=%~dp0"
set "PY311=C:\Users\saran\AppData\Local\Programs\Python\Python311\python.exe"

if exist "%PY311%" (
    "%PY311%" "%SCRIPT_DIR%m2k_digital_baseband.py" %*
    exit /b %errorlevel%
)

py -3.11 "%SCRIPT_DIR%m2k_digital_baseband.py" %*
exit /b %errorlevel%
