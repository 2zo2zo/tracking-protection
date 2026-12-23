# 라즈봇 V2 정지 테스트: 최고속도(255)로 1.5초 주행 후 정지, 정지 명령 순간 LED 빨강 + 비프
#   실행(라즈봇에서): python3 deceleration_test.py
#   측정: 진행 방향 옆에 줄자를 깔고 휴대폰(가능하면 슬로모션)으로 촬영
#         정지 거리 = LED가 켜진 프레임의 위치 → 멈춘 위치
#         정지 시간 = 그 사이 프레임 수 / 초당 프레임 수
#   주의: 바닥에 2m 이상 빈 공간을 확보하고 실행

import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from speed_test import MAX_SPEED, MOTORS  # noqa: E402

RUN_TIME = 1.5     # 최고속도 도달까지 주행 시간 [s]
HOLD_TIME = 1.0    # 정지 후 LED·비프 유지 시간 [s]
RED = 0            # Ctrl_WQ2812_ALL 색 번호 (0: 빨강)


def brake_run(bot, run_s=RUN_TIME, hold_s=HOLD_TIME):
    """최고속도로 run_s 주행 → LED·비프 켜고 즉시 정지 → hold_s 뒤 모두 끔."""
    try:
        for m in MOTORS:
            bot.Ctrl_Muto(m, MAX_SPEED)
        time.sleep(run_s)
        bot.Ctrl_WQ2812_ALL(1, RED)    # 정지 명령 직전에 켜서 영상 표시가 늦지 않게
        bot.Ctrl_BEEP_Switch(1)
        for m in MOTORS:
            bot.Ctrl_Muto(m, 0)
        time.sleep(hold_s)
    finally:                           # 오류·Ctrl+C에도 반드시 정지하고 LED·비프 끔
        for m in MOTORS:
            bot.Ctrl_Muto(m, 0)
        bot.Ctrl_WQ2812_ALL(0, RED)
        bot.Ctrl_BEEP_Switch(0)


def main():
    from Raspbot_Lib import Raspbot   # Yahboom 라즈봇 V2 제공 라이브러리

    bot = Raspbot()
    for n in (3, 2, 1):                # 촬영 시작할 시간
        print(f"{n}...")
        time.sleep(1)
    brake_run(bot)
    print("완료: 영상에서 LED가 켜진 위치와 멈춘 위치의 차이(정지 거리), 그 사이 프레임 수(정지 시간)를 확인하세요")


if __name__ == "__main__":
    main()
