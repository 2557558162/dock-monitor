@echo off
chcp 65001 >nul
cd /d "%~dp0"
if not exist "logs" mkdir "logs"
set "PY="
if exist "_py.txt" set /p PY=<"_py.txt"
if not defined PY set "PY=python"
set "PYTHONIOENCODING=utf-8"
echo [start] web %date% %time% >"logs\web.log"
"%PY%" web_dashboard.py >>"logs\web.log" 2>&1
echo [exit] web code=%errorlevel% %date% %time% >>"logs\web.log"
