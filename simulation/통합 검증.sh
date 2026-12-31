#!/usr/bin/env bash
# 모드1, 2 통합 검증: bash "통합 검증.sh" [--no-temp]    끄기: 시뮬레이터 창 닫기 또는 Ctrl+C
# --no-temp = 모드2 방호에 시험용 임시값을 넣지 않고 팀 설정 그대로 켜기
cd "$(dirname "$0")" || exit 1
if [ ! -x .venv/bin/python ]; then
  echo '처음 한 번은 "설치.sh"를 먼저 실행하세요: bash 설치.sh'
  exit 1
fi
exec .venv/bin/python tools/integration.py "$@"
