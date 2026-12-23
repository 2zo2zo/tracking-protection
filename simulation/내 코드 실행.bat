@echo off
chcp 65001 >nul
title road-safety-robot
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo .venv folder not found. See requirements.txt
  pause
  exit /b 1
)
if "%~1"=="" (
  echo 실행할 파이썬 파일을 이 아이콘 위로 끌어다 놓으세요.
  pause
  exit /b 1
)
".venv\Scripts\python.exe" tools\launch.py --code "%~1"
if errorlevel 1 pause
