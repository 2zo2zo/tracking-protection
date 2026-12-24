# 김주형 : 속도 계수(PWM_PER_MPS_X / _Y, PWM_PER_RADPS) 측정 — 라즈봇 V2 실차용

# test_speed.py — 정해진 시간만큼 움직인 거리를 사람이 재서 입력하면 속도 계수를 계산한다.
#
# 먼저 test_pwm.py 로 PWM_MIN 을 재서 driving.py 에 넣어야 한다.
# 실행 (로봇에서)
#     python3 auto/driving/test_speed.py
#   거리는 cm, 회전은 도(°)로 입력.  q 또는 Ctrl+C = 정지하고 끝내기
#
# 계산
#   같은 PWM 으로 T1 초, T2 초를 각각 움직여 차이를 쓴다 → 출발 가속과 멈출 때 밀림이 상쇄됨
#       속도 = (T2 이동량 - T1 이동량) / (T2 - T1)
#       계수 = (PWM - PWM_MIN) / 속도          (driving.to_pwm 의 식을 거꾸로 푼 것)
#   실제로 쓸 속도(목표)와 차이가 크면 계수를 고쳐 다시 잰다.

import math
import time

import driving

T1, T2 = 2.0, 4.0                    # 움직이는 시간 [s]
TOL = 0.2                            # 측정 속도가 목표의 ±20 % 안이면 완료
MAX_TRY = 4                          # 한 동작에서 다시 재는 최대 횟수

# (이름, driving.py 상수, 방향, 목표 속도 [m/s, rad/s], 입력 단위, 입력값 → m·rad)
MOTIONS = [("전진", "PWM_PER_MPS_X", (1, 0, 0), driving.SPEED, "cm", 0.01),
           ("왼쪽 횡이동", "PWM_PER_MPS_Y", (0, 1, 0), driving.V_LAT_MAX, "cm", 0.01),
           ("반시계 회전", "PWM_PER_RADPS", (0, 0, 1), 0.3, "도", math.radians(1))]


def ask_number(prompt):
    while True:
        s = input(prompt).strip().lower()
        if s == "q":
            raise KeyboardInterrupt
        try:
            v = float(s)
        except ValueError:
            v = -1.0
        if v >= 0 and math.isfinite(v):
            return v
        print("    0 이상의 숫자로 입력하세요.")


def run_once(axis, pwm, sec, unit, scale, drive, stop):
    """sec 초 움직이고, 사람이 잰 이동량을 m 또는 rad 로 돌려준다."""
    if input(f"  출발 위치를 표시하고 Enter → PWM {pwm} 로 {sec:.0f}초 ").strip().lower() == "q":
        raise KeyboardInterrupt
    try:
        drive(*(a * pwm for a in axis))
        time.sleep(sec)
    finally:
        stop()
    return ask_number(f"    이동량 [{unit}]: ") * scale


def measure(name, const, axis, target, unit, scale, drive, stop):
    """(계수, 완료 여부). 완료 여부 False = 목표 속도 근처에서 재지 못함."""
    si = "m/s" if unit == "cm" else "rad/s"
    print(f"\n== {name}  (목표 {target:.2f} {si})")
    pwm_min, k, result = driving.PWM_MIN, getattr(driving, const), None
    for _ in range(MAX_TRY):
        pwm = min(255, round(pwm_min + max(1.0, k * target)))
        d1 = run_once(axis, pwm, T1, unit, scale, drive, stop)
        if d1 / T1 > 2 * target:                     # 너무 빠르면 더 길게 움직이지 않고 낮춰서 다시
            k = (pwm - pwm_min) / (d1 / T1)
            print("  너무 빨라서 PWM 을 낮춰 다시 잽니다.")
            continue
        d2 = run_once(axis, pwm, T2, unit, scale, drive, stop)
        speed = (d2 - d1) / (T2 - T1)
        if speed < 0.1 * target:                     # 거의 안 움직임 (또는 입력 실수)
            print(f"  속도가 {speed:.3f} {si} 로 너무 작아 PWM 을 올려 다시 잽니다. 입력값도 확인하세요.")
            k *= 2
            continue
        k = result = (pwm - pwm_min) / speed
        print(f"  속도 {speed:.3f} {si} → 계수 {k:.0f}")
        if abs(speed - target) <= TOL * target:
            return result, True
        print("  목표 속도와 차이가 커서 새 계수로 다시 잽니다.")
    return result, False


def main():
    if driving.PWM_MIN <= 0:
        print("driving.py 의 PWM_MIN 이 아직 0 입니다. test_pwm.py 로 먼저 재서 넣어 주세요.")
        return
    from mecanum import drive, stop          # 로봇에만 있음 (raspbot_setup 의 공용 모듈)

    results = {}
    print(f"PWM_MIN = {driving.PWM_MIN}.  앞과 왼쪽을 2 m 정도 비우세요.")
    try:
        for name, const, *rest in MOTIONS:
            results[const] = measure(name, const, *rest, drive, stop)
    except (KeyboardInterrupt, EOFError):
        print("\n중단했습니다.")
    finally:
        stop()

    print("\n== driving.py 에 입력")
    for name, const, *_ in MOTIONS:
        k, done = results.get(const, (None, False))
        if k is None:
            print(f"  {const}: 측정하지 못함 ({name})")
        else:
            print(f"  {const} = {k:.0f}" + ("" if done else "    # 목표 속도 근처에서 재지 못함, 다시 측정 권장"))


if __name__ == "__main__":
    main()
