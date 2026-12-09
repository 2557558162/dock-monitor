@echo off
chcp 65001 >nul
cd /d "%~dp0"
if not exist "logs" mkdir "logs"
set "PY="
if exist "_py.txt" set /p PY=<"_py.txt"
if not defined PY set "PY=python"
set "PYTHONIOENCODING=utf-8"
echo [start] broker %date% %time% >"logs\broker.log"
"%PY%" mini_broker.py >>"logs\broker.log" 2>&1
echo [exit] broker code=%errorlevel% %date% %time% >>"logs\broker.log"
