@echo off
chcp 65001 >nul
setlocal enabledelayedexpansion
cd /d "%~dp0"
if not exist "logs" mkdir "logs"

set "PY=x"
if exist "_py.txt" set /p PY=<"_py.txt"
if "%PY%"=="x" goto TRYPY
goto RUN

:TRYPY
call :trypy py
if defined PY goto RUN
call :trypy python
if defined PY goto RUN
call :trypy "C:\Users\Administrator\AppData\Local\Programs\Python\Python312\python.exe"
if defined PY goto RUN
call :trypy "C:\Users\Administrator\.workbuddy\binaries\python\versions\3.13.12\python.exe"
if not defined PY exit /b 1

:RUN
netstat -ano | findstr ":1883" | findstr LISTENING >nul
if errorlevel 1 (
  start "Dock-Broker" /min cmd /c "%~dp0_run_broker.bat"
  ping -n 4 127.0.0.1 >nul
)

tasklist /FI "WINDOWTITLE eq Dock-Hub" 2>nul | findstr /i "cmd.exe" >nul
if errorlevel 1 (
  netstat -ano | findstr ":1883" | findstr LISTENING >nul
  if not errorlevel 1 (
    start "Dock-Hub" /min cmd /c "%~dp0_run_hub.bat"
    ping -n 2 127.0.0.1 >nul
  )
)

netstat -ano | findstr ":8765" | findstr LISTENING >nul
if errorlevel 1 (
  start "Dock-Web" /min cmd /c "%~dp0_run_web.bat"
  ping -n 3 127.0.0.1 >nul
)
exit /b 0

:trypy
"%~1" -c "import paho.mqtt.client,sys;print(sys.executable)" >"%TEMP%\_dockpy2.txt" 2>nul
if errorlevel 1 exit /b
set /p PY=<"%TEMP%\_dockpy2.txt"
echo %PY%>"_py.txt"
exit /b
