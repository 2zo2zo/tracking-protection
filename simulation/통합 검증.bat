@echo off
chcp 65001 >nul
title road-safety-robot
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo 처음 한 번은 "설치.bat"을 먼저 실행하세요.
  pause
  exit /b 1
)
".venv\Scripts\python.exe" tools\integration.py %*
if errorlevel 1 pause
