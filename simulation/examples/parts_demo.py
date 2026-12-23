"""부품 시험 예제: LED -> 부저 -> 앞 초음파 -> 모터 순서로 하나씩 움직인다.

시뮬레이터: 이 파일을 "내 코드 실행.bat" 위로 끌어다 놓는다. 우분투: bash "내 코드 실행.sh" examples/parts_demo.py
실물 로봇: python parts_demo.py  (처음에는 바퀴가 바닥에 닿지 않게 들고 할 것)
"""
import time

from Raspbot_Lib import Raspbot

BUZZER_ON = 1       # 실물에서 반대로 동작하면 0으로 바꾼다 (config.yaml의 BOARD: BUZZER_ON도 함께)
SPEED = 100
MOVES = {           # 바퀴 방향: 왼쪽 앞, 왼쪽 뒤, 오른쪽 앞, 오른쪽 뒤
    "앞으로": (1, 1, 1, 1),
    "뒤로": (-1, -1, -1, -1),
    "왼쪽으로": (-1, 1, 1, -1),
    "오른쪽으로": (1, -1, -1, 1),
    "제자리 왼쪽 회전": (-1, -1, 1, 1),
    "제자리 오른쪽 회전": (1, 1, -1, -1),
}

bot = Raspbot()
try:
    for name, color in (("빨강", 0), ("초록", 1), ("파랑", 2), ("노랑", 3)):
        print("LED", name, flush=True)
        bot.Ctrl_WQ2812_ALL(1, color)
        time.sleep(0.7)
    bot.Ctrl_WQ2812_ALL(0, 0)

    print("부저 두 번", flush=True)
    for _ in range(2):
        bot.Ctrl_BEEP_Switch(BUZZER_ON)
        time.sleep(0.2)
        bot.Ctrl_BEEP_Switch(1 - BUZZER_ON)
        time.sleep(0.2)

    bot.Ctrl_Ulatist_Switch(1)
    time.sleep(0.2)
    mm = bot.read_data_array(0x1B, 1)[0] << 8 | bot.read_data_array(0x1A, 1)[0]
    print("앞 초음파", f"{mm} mm" if mm else "걸린 물체 없음", flush=True)

    for name, wheels in MOVES.items():
        print(name, flush=True)
        for i, way in enumerate(wheels):
            bot.Ctrl_Muto(i, way * SPEED)
        time.sleep(1.0)
        for i in range(4):
            bot.Ctrl_Muto(i, 0)
        time.sleep(0.4)
    print("끝", flush=True)
finally:
    for i in range(4):
        bot.Ctrl_Muto(i, 0)
    bot.Ctrl_WQ2812_ALL(0, 0)
    bot.Ctrl_BEEP_Switch(1 - BUZZER_ON)
    bot.Ctrl_Ulatist_Switch(0)
