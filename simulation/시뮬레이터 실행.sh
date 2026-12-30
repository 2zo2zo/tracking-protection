#!/usr/bin/env bash
# 우분투용 실행: bash "시뮬레이터 실행.sh"
cd "$(dirname "$0")" || exit 1
if [ ! -x .venv/bin/python ]; then
  echo "처음 한 번은 먼저 설치하세요: bash 설치.sh"
  exit 1
fi
exec .venv/bin/python tools/launch.py
