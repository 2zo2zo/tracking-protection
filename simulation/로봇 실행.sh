#!/usr/bin/env bash
# 로봇용: bash "로봇 실행.sh" [--config 다른_설정.yaml]    끄기: Ctrl+C
# !!! main/main.py와 함께 켜지 않는다. main이 아래 세 프로그램을 직접 켜므로 포트가 겹친다. 로봇에서는 main만 켜면 된다.
# main 없이 team_input, vehicle_risk, worker_tracker만 켜서 볼 때 쓴다. 하나가 꺼지면 어느 것인지 알리고 나머지는 계속 돈다.
# 파이썬은 .venv, 없으면 python3를 쓴다. 다른 것을 쓰려면: PYTHON=/경로/python bash "로봇 실행.sh"
cd "$(dirname "$0")" || exit 1
unset VIRTUAL_CAMERA        # 있으면 team_input이 가상 카메라의 보정값을 쓴다
py="$PYTHON"
if [ -z "$py" ]; then
  if [ -x .venv/bin/python ]; then py=.venv/bin/python; else py=python3; fi
fi
if ! "$py" -c "import team_input.__main__, vehicle_risk.node, worker_tracker.node"; then
  echo "[로봇 실행] $py 로는 켤 수 없습니다. 위의 오류에 나온 패키지가 있는 파이썬을 PYTHON=에 적으세요."
  exit 1
fi

declare -A running          # 프로세스 번호 -> 프로그램 이름

stop() {
  trap '' INT TERM HUP
  if [ ${#running[@]} -gt 0 ]; then
    echo "[로봇 실행] 모두 끕니다"
    kill -TERM "${!running[@]}" 2>/dev/null
    for _ in {1..50}; do    # 5초까지 기다린다
      kill -0 "${!running[@]}" 2>/dev/null || break
      sleep 0.1
    done
    kill -KILL "${!running[@]}" 2>/dev/null
    wait
  fi
  exit "$1"
}
trap 'stop 0' INT TERM HUP      # Ctrl+C, kill, 터미널 창 닫기

for module in team_input vehicle_risk.node worker_tracker; do
  "$py" -u -m "$module" "$@" &
  running[$!]=${module%.node}
done
echo "[로봇 실행] 켰습니다: ${running[*]}"

while [ ${#running[@]} -gt 0 ]; do
  pid=
  wait -n -p pid "${!running[@]}"
  code=$?
  [ -n "$pid" ] || continue
  name=${running[$pid]}
  unset "running[$pid]"
  echo "[로봇 실행] !!! $name 이(가) 꺼졌습니다 (종료 코드 $code). 남은 프로그램: ${running[*]:-없음}"
  [ "$name" = team_input ] && [ ${#running[@]} -gt 0 ] && echo "[로봇 실행] !!! team_input이 없으면 나머지도 값을 받지 못합니다. 끄고 다시 실행하세요"
done
exit 1
