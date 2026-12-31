# 라즈봇 V2 최고속도 주행 테스트: 네 바퀴 모두 최고속도(255)로 2.0초 전진 후 정지
#   실행(라즈봇에서): python3 test/runtime_test.py
#   주의: 바닥에 2m 이상 빈 공간을 확보하고 실행

import time

from Raspbot_Lib import Raspbot   # Yahboom 라즈봇 V2 제공 라이브러리

MAX_SPEED = 255    # Ctrl_Muto 속도 범위 -255 ~ 255
RUN_TIME = 2.0     # 주행 시간 [s]
MOTORS = range(4)  # 0: 왼쪽 앞, 1: 왼쪽 뒤, 2: 오른쪽 앞, 3: 오른쪽 뒤

bot = Raspbot()
try:
    start = time.monotonic()
    for m in MOTORS:
        bot.Ctrl_Muto(m, MAX_SPEED)
    time.sleep(RUN_TIME)
finally:                           # 오류·Ctrl+C에도 반드시 정지
    for m in MOTORS:
        bot.Ctrl_Muto(m, 0)
    print(f"주행 시간: {time.monotonic() - start:.2f} s")
