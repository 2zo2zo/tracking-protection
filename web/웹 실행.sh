#!/usr/bin/env bash
# 로봇용: bash "web/웹 실행.sh"    끄기: Ctrl+C
# main보다 먼저 켜도 되고 나중에 켜도 된다. 하드웨어는 main만 다룬다
cd "$(dirname "$0")/.." || exit 1
py=web/.venv/bin/python
if [ ! -x "$py" ]; then
  echo "처음 한 번은 먼저 설치하세요: bash web/설치.sh"
  exit 1
fi
exec "$py" -u -m web "$@"
