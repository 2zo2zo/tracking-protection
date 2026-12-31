# 라즈봇 V2 정속 속도 테스트: 같은 속도로 1.0초, 3.0초 두 번 주행하고 줄자로 잰 거리로 속도 계산
#   실행(라즈봇에서): python3 speed_test.py [속도 -255~255, 기본 255]
#   방법: 출발선에 로봇 앞 끝을 맞추고, 매 주행 뒤 앞 끝까지의 거리를 cm로 입력
#   원리: (d2 - d1) / (t2 - t1) → 두 회차의 가속·정지 구간이 같아서 빼면 상쇄됨
#   주의: 바닥에 3m 이상 빈 공간을 확보하고 실행

import sys
import time

MAX_SPEED = 255    # Ctrl_Muto 속도 범위 -255 ~ 255
RUN_TIMES = (1.0, 3.0)  # 1회차, 2회차 주행 시간 [s]
MOTORS = range(4)  # 0: 왼쪽 앞, 1: 왼쪽 뒤, 2: 오른쪽 앞, 3: 오른쪽 뒤


def drive(bot, speed, seconds):
    """네 바퀴를 speed로 seconds 동안 돌리고 정지. 실제 주행 시간[s] 반환."""
    start = time.monotonic()
    try:
        for m in MOTORS:
            bot.Ctrl_Muto(m, speed)
        time.sleep(seconds)
    finally:                       # 오류·Ctrl+C에도 반드시 정지
        for m in MOTORS:
            bot.Ctrl_Muto(m, 0)
    return time.monotonic() - start


def constant_speed(d1_cm, t1_s, d2_cm, t2_s):
    """두 회차의 거리[cm]·시간[s]으로 정속 속도[m/s] 계산."""
    if d2_cm <= d1_cm or t2_s <= t1_s:
        raise ValueError("2회차의 거리와 시간이 1회차보다 커야 합니다")
    return (d2_cm - d1_cm) / 100 / (t2_s - t1_s)


def parse_speed(argv):
    """명령줄 인자에서 속도를 읽어 -255 ~ 255로 제한. 없으면 최고속도."""
    if len(argv) < 2:
        return MAX_SPEED
    return max(-MAX_SPEED, min(MAX_SPEED, int(argv[1])))


def ask_distance(prompt, input_fn=input):
    """숫자가 입력될 때까지 거리[cm]를 다시 묻는다."""
    while True:
        try:
            return float(input_fn(prompt))
        except ValueError:
            print("숫자로 입력하세요 (cm)")


def main():
    from Raspbot_Lib import Raspbot   # Yahboom 라즈봇 V2 제공 라이브러리

    speed = parse_speed(sys.argv)
    bot = Raspbot()
    results = []
    for i, run_time in enumerate(RUN_TIMES, 1):
        input(f"[{i}회차] 로봇을 출발선에 놓고 Enter (속도 {speed}, {run_time}초 주행)")
        t = drive(bot, speed, run_time)
        d = ask_distance(f"[{i}회차] 실제 주행 {t:.2f}s, 이동 거리(cm): ")
        results.append((d, t))

    (d1, t1), (d2, t2) = results
    try:
        v = constant_speed(d1, t1, d2, t2)
    except ValueError as e:
        print(f"측정값을 확인하세요: {e}")
        return
    print(f"속도 {speed}: 정속 속도 {v:.3f} m/s")


if __name__ == "__main__":
    main()
