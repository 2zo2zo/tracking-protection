@echo off
chcp 65001 >nul
title robot web demo
cd /d "%~dp0.."
if not exist "web\.venv\Scripts\python.exe" (
  echo 처음 한 번은 "web\설치.bat"을 먼저 실행하세요.
  pause
  exit /b 1
)
"web\.venv\Scripts\python.exe" -u -m web.tools.demo %*
if errorlevel 1 pause
