@echo off
chcp 65001 >nul
title robot web setup
cd /d "%~dp0"
set "OK=import sys; sys.exit(sys.version_info[:2] < (3, 11))"
".venv\Scripts\python.exe" -c "%OK%" >nul 2>nul
if not errorlevel 1 goto install
set "PY="
py -3 -c "%OK%" >nul 2>nul
if not errorlevel 1 set "PY=py -3"
if defined PY goto create
python -c "%OK%" >nul 2>nul
if not errorlevel 1 set "PY=python"
if defined PY goto create
echo 파이썬 3.11 이상이 없습니다. 설치한 뒤 다시 실행하세요.
pause
exit /b 1

:create
echo [1/2] 파이썬 환경을 만듭니다...
%PY% -m venv --clear .venv
if errorlevel 1 goto failed

:install
echo [2/2] 필요한 패키지를 설치합니다. 인터넷이 필요합니다...
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -r requirements-dev.txt
if errorlevel 1 goto failed
".venv\Scripts\python.exe" -c "import aiohttp, zmq, yaml, cv2, numpy"
if errorlevel 1 goto failed
echo.
echo 설치가 끝났습니다. "웹 실행.bat"이나 "웹 화면 시험.bat"을 두 번 클릭하세요.
pause
exit /b 0

:failed
echo.
echo 설치하지 못했습니다. 위의 오류 메시지를 확인하세요.
pause
exit /b 1
