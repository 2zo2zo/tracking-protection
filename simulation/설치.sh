#!/usr/bin/env bash
# 우분투 24.04용 설치. 처음 한 번만: bash 설치.sh
cd "$(dirname "$0")" || exit 1

need=()
command -v python3.12 >/dev/null || need+=(python3.12)
python3.12 -c "import ensurepip" 2>/dev/null || need+=(python3.12-venv)
ldconfig -p | grep -q "libGL\.so\.1" || need+=(libgl1)
ldconfig -p | grep -q "libgthread-2\.0\.so\.0" || need+=(libglib2.0-0t64)
[ -n "$(fc-list :lang=ko 2>/dev/null)" ] || need+=(fonts-nanum)
command -v paplay >/dev/null || command -v pw-play >/dev/null || command -v aplay >/dev/null || need+=(alsa-utils)
if [ ${#need[@]} -gt 0 ]; then
  echo "우분투 패키지가 더 필요합니다. 아래 명령을 실행한 뒤 이 파일을 다시 실행하세요."
  echo
  echo "  sudo apt update && sudo apt install -y ${need[*]}"
  echo
  exit 1
fi

failed() {
  echo
  echo "설치하지 못했습니다. 위의 오류 메시지를 확인하고 다시 실행하세요."
  exit 1
}

if ! .venv/bin/python -c "import sys; sys.exit(sys.version_info[:2] != (3, 12))" 2>/dev/null; then
  echo "[1/2] 파이썬 환경을 만듭니다..."
  [ -e .venv ] && echo "다른 버전이나 윈도우에서 만든 .venv 폴더를 비우고 다시 만듭니다."
  python3.12 -m venv --clear .venv || failed
fi
echo "[2/2] 필요한 패키지를 설치합니다. 인터넷이 필요하고 몇 분 걸릴 수 있습니다..."
.venv/bin/python -m pip install --disable-pip-version-check -r requirements.txt || failed
.venv/bin/python -c "import zmq, yaml, numpy, pygame, cv2, onnxruntime, panda3d.core" || failed

echo
echo '설치가 끝났습니다. 이렇게 실행하세요: bash "시뮬레이터 실행.sh"'
