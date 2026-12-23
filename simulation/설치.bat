@echo off
chcp 65001 >nul
title road-safety-robot setup
cd /d "%~dp0"

if exist ".venv\Scripts\python.exe" goto install

set "PY="
py -3.11 -c "" >nul 2>nul
if not errorlevel 1 set "PY=py -3.11"
if defined PY goto create
python -c "import sys; sys.exit(sys.version_info[:2] != (3, 11))" >nul 2>nul
if not errorlevel 1 set "PY=python"
if defined PY goto create

echo.
echo 파이썬 3.11이 없습니다.
echo https://www.python.org/downloads/release/python-3119/ 에서
echo "Windows installer (64-bit)"를 받아 설치한 뒤 이 파일을 다시 실행하세요.
echo.
pause
exit /b 1

:create
echo [1/2] 파이썬 환경을 만듭니다...
%PY% -m venv .venv
if errorlevel 1 goto failed

:install
echo [2/2] 필요한 패키지를 설치합니다. 인터넷이 필요하고 몇 분 걸릴 수 있습니다...
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -r requirements.txt
if errorlevel 1 goto failed
".venv\Scripts\python.exe" -c "import zmq, yaml, numpy, pygame, cv2, onnxruntime, panda3d.core"
if errorlevel 1 goto failed

echo.
echo 설치가 끝났습니다. "시뮬레이터 실행.bat"을 두 번 클릭하세요.
echo.
pause
exit /b 0

:failed
echo.
echo 설치하지 못했습니다. 위의 오류 메시지를 확인하고 다시 실행하세요.
echo.
pause
exit /b 1