#!/usr/bin/env bash
# 우분투용: bash "내 코드 실행.sh" 파일.py [옵션]
if [ $# -eq 0 ]; then
  echo '실행할 파이썬 파일을 뒤에 적으세요. 예: bash "내 코드 실행.sh" examples/parts_demo.py'
  exit 1
fi
code="$(realpath -- "$1")" || exit 1      # 명령을 실행한 폴더 기준
shift
cd "$(dirname "$0")" || exit 1
if [ ! -x .venv/bin/python ]; then
  echo "처음 한 번은 먼저 설치하세요: bash 설치.sh"
  exit 1
fi
exec .venv/bin/python tools/launch.py --ask --code "$code" "$@"
