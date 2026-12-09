@echo off
chcp 65001 >nul
title Dock Monitor - Dashboard
cd /d "%~dp0"

netstat -ano | findstr ":8765" | findstr LISTENING >nul
if errorlevel 1 (
  call "%~dp0Æô¶¯È«²¿.bat"
  exit /b 0
)
start "" http://127.0.0.1:8765
echo Dashboard opened: http://127.0.0.1:8765
timeout /t 4
