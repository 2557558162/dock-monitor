@echo off
chcp 65001 >nul
setlocal enabledelayedexpansion
title Dock Monitor - Start All
cd /d "%~dp0"
if not exist "logs" mkdir "logs"

echo ==========================================
echo   Dock Monitor - Start All
echo   Dir: %~dp0
echo ==========================================
echo.

set "PY="
call :trypy py
if not defined PY call :trypy python
if not defined PY call :trypy "C:\Users\Administrator\AppData\Local\Programs\Python\Python312\python.exe"
if not defined PY call :trypy "C:\Users\Administrator\.workbuddy\binaries\python\versions\3.13.12\python.exe"

if not defined PY goto NOPY
echo [0/3] Python: %PY%
echo %PY%>"_py.txt"
echo.

echo [1/3] MQTT Broker port 1883
netstat -ano | findstr ":1883" | findstr LISTENING >nul
if not errorlevel 1 (
  echo       already listening, skip
  goto STEP2
)
start "Dock-Broker" /min cmd /c "%~dp0_run_broker.bat"
call :waitport 1883 20

:STEP2
echo [2/3] Hub subscribe + archive CSV
tasklist /FI "WINDOWTITLE eq Dock-Hub" 2>nul | findstr /i "cmd.exe" >nul
if not errorlevel 1 (
  echo       already running, skip
  goto STEP3
)
netstat -ano | findstr ":1883" | findstr LISTENING >nul
if errorlevel 1 (
  echo       [skip] broker not up
  goto STEP3
)
start "Dock-Hub" /min cmd /c "%~dp0_run_hub.bat"
ping -n 2 127.0.0.1 >nul

:STEP3
echo [3/3] Web dashboard port 8765
netstat -ano | findstr ":8765" | findstr LISTENING >nul
if not errorlevel 1 (
  echo       already listening, skip
  goto REPORT
)
start "Dock-Web" /min cmd /c "%~dp0_run_web.bat"
call :waitport 8765 20

:REPORT
echo.
echo ---------- RESULT ----------
call :check 1883 "MQTT Broker"
call :check 8765 "Web dashboard"
echo.

netstat -ano | findstr ":8765" | findstr LISTENING >nul
if errorlevel 1 (
  echo [FAIL] dashboard did not start. Last log:
  echo ------------------------------------------
  if exist "logs\web.log" powershell -NoProfile -Command "Get-Content -Tail 25 'logs\web.log'"
  echo ------------------------------------------
  echo Send the log above to WorkBuddy.
  echo.
  pause
  exit /b 1
)

start "" http://127.0.0.1:8765
echo Browser opened: http://127.0.0.1:8765
echo Keep the minimized windows: Dock-Broker / Dock-Hub / Dock-Web
echo Logs: .\logs
echo.
echo This window closes in 10 seconds.
ping -n 11 127.0.0.1 >nul
exit /b 0

:NOPY
echo [FAIL] No Python with paho-mqtt found.
echo.
echo   Run this once in CMD to install the dependency:
echo       python -m pip install paho-mqtt
echo.
pause
exit /b 1

:trypy
"%~1" -c "import paho.mqtt.client,sys;print(sys.executable)" >"%TEMP%\_dockpy.txt" 2>nul
if errorlevel 1 exit /b
set /p PY=<"%TEMP%\_dockpy.txt"
exit /b

:waitport
set "P=%~1"
set "N=%~2"
:wp_loop
netstat -ano | findstr ":%P%" | findstr LISTENING >nul
if not errorlevel 1 exit /b 0
set /a N-=1
if !N! leq 0 (
  echo       [WARN] port %P% not up in time
  exit /b 1
)
ping -n 2 127.0.0.1 >nul
goto :wp_loop

:check
netstat -ano | findstr ":%~1" | findstr LISTENING >nul
if not errorlevel 1 (
  echo   [OK]   %~2   port %~1
) else (
  echo   [FAIL] %~2   port %~1 not listening
)
exit /b
