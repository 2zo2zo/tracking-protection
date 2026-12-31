# 김주형 : 최소 PWM(데드밴드) 측정 — 라즈봇 V2 실차용

# test_pwm.py — PWM 을 조금씩 올리며 로봇이 움직이기 시작하는 값을 찾는다.
#
# 엔코더가 없어서 움직였는지는 사람이 보고 답한다 (y / n).
#
# 준비
#   - 실제 주행할 바닥(우드락) 위에 로봇을 내려놓고, 사방 50 cm 이상 비운다
#     (바퀴를 띄우면 마찰이 작아 값이 너무 낮게 나옴)
#   - 배터리는 평소 주행할 때 정도로 충전
# 실행 (로봇에서)
#     python3 auto/driving/test_pwm.py
#   y = 확실히 움직임,  n 또는 Enter = 안 움직임·움찔만 함,  q = 그만두기.  Ctrl+C 로도 언제든 정지
# 결과
#   마지막에 나오는 추천값을 driving.py 의 PWM_MIN 에 적는다. 이 파일은 driving.py 를 고치지 않는다.

import time

START, STEP, LIMIT = 10, 5, 120      # 시작 PWM, 올리는 간격, 상한 (여기까지 안 움직이면 중단)
PULSE = 0.5                          # 한 번에 움직이는 시간 [s]
MARGIN = 5                           # 배터리 전압이 떨어질 때를 위한 여유

# 축 하나씩만 움직이므로 네 바퀴의 |PWM| 이 모두 같다 → 바퀴 기준 PWM_MIN 으로 바로 쓸 수 있음
MOTIONS = [("전진", (1, 0, 0)), ("후진", (-1, 0, 0)),
           ("왼쪽 횡이동", (0, 1, 0)), ("오른쪽 횡이동", (0, -1, 0)),
           ("반시계 회전", (0, 0, 1)), ("시계 회전", (0, 0, -1))]


def find_min(name, axis, drive, stop):
    """한 동작의 최소 PWM. LIMIT 까지 안 움직이면 None."""
    print(f"\n== {name}")
    for pwm in range(START, LIMIT + 1, STEP):
        try:
            drive(*(a * pwm for a in axis))
            time.sleep(PULSE)
        finally:
            stop()
        ans = input(f"  PWM {pwm:3d}  움직였나요? [y/n/q] ").strip().lower()
        if ans == "q":
            raise KeyboardInterrupt
        if ans == "y":
            return pwm
    return None


def main():
    from mecanum import drive, stop          # 로봇에만 있음 (raspbot_setup 의 공용 모듈)

    results = {}
    try:
        input("로봇을 바닥에 놓고 주변을 비운 뒤 Enter ")
        for name, axis in MOTIONS:
            results[name] = find_min(name, axis, drive, stop)
    except (KeyboardInterrupt, EOFError):
        print("\n중단했습니다.")
    finally:
        stop()

    print("\n== 결과")
    for name, _ in MOTIONS:
        v = results.get(name, "측정 안 함")
        print(f"  {name}: {'상한까지 안 움직임' if v is None else v}")

    if len(results) < len(MOTIONS) or None in results.values():
        print("\n여섯 동작을 모두 재지 못해 추천값을 내지 않습니다.")
        return
    print(f"\ndriving.py 에 입력:  PWM_MIN = {max(results.values()) + MARGIN}"
          f"   (가장 큰 값 {max(results.values())} + 여유 {MARGIN})")


if __name__ == "__main__":
    main()
