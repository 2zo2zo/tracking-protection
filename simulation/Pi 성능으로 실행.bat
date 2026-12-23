@echo off
chcp 65001 >nul
title road-safety-robot
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo .venv folder not found. See requirements.txt
  pause
  exit /b 1
)
".venv\Scripts\python.exe" tools\launch.py --pi
if errorlevel 1 pause
