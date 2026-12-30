#!/usr/bin/env bash
# 로봇용 설치. 처음 한 번만: bash web/설치.sh    인터넷이 필요하다
# 웹만 쓰는 web/.venv에 설치하므로 main이 쓰는 파이썬 환경은 바뀌지 않는다
cd "$(dirname "$0")" || exit 1
py="${PYTHON:-python3}"

failed() {
  echo "설치하지 못했습니다. 위의 오류 메시지를 확인하세요."
  exit 1
}

if ! "$py" -c "import sys; sys.exit(sys.version_info[:2] < (3, 11))"; then
  echo "파이썬 3.11 이상이 필요합니다. 다른 파이썬을 쓰려면: PYTHON=/경로/python bash web/설치.sh"
  exit 1
fi
if ! .venv/bin/python -c "import pip" 2>/dev/null; then
  echo "[1/2] 파이썬 환경을 만듭니다..."
  "$py" -m venv --clear .venv || { echo "sudo apt install python3-venv 를 먼저 실행해 보세요."; failed; }
fi
echo "[2/2] 필요한 패키지를 설치합니다..."
.venv/bin/python -m pip install --disable-pip-version-check -r requirements.txt || failed
.venv/bin/python -c "import aiohttp, zmq, yaml" || failed
echo
echo '설치가 끝났습니다. 이렇게 실행하세요: bash "web/웹 실행.sh"'
