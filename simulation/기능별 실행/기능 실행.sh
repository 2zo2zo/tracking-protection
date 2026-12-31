#!/usr/bin/env bash
# 우분투용: bash "기능별 실행/기능 실행.sh" [이름]    이름을 안 적으면 번호로 고른다
cd "$(dirname "$0")/.." || exit 1
if [ ! -x .venv/bin/python ]; then
  echo "처음 한 번은 먼저 설치하세요: bash 설치.sh"
  exit 1
fi
name="$1"
if [ -z "$name" ]; then
  names=(follow cutin line guard worker_tracker vehicle_risk)
  echo "1. 모드1 작업자 추종
2. 모드1 작업자 방호
3. 모드2 라인추종
4. 모드2 작업자 방호
5. 모드1,2 공통 작업자 행동 예측
6. 모드1,2 공통 후방 차량 감지"
  read -r -p "번호: " n
  [[ "$n" =~ ^[1-6]$ ]] || { echo "1부터 6까지의 번호를 적으세요."; exit 1; }
  name="${names[$((n - 1))]}"
fi
exec .venv/bin/python tools/launch.py --feature "$name"
