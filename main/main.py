# 김예은 : 통합

# 12.17 최초 생성
# 12.24 코드 작성

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # 어디서 실행해도 communication을 찾게

# from communication import broker


import time
from Raspbot_Lib import Raspbot


if __name__ == "__main__":
    # broker.start()
    try:
        bot = Raspbot()
        bot.Ctrl_Servo(1, 90)   # 팬
        bot.Ctrl_Servo(2, 100)  # 틸트


        time.sleep(365 * 24 * 3600)   # 반복 없이 대기. join()은 윈도우에서 Ctrl+C를 못 받는다
    except KeyboardInterrupt:
        pass
    finally:
        # 다른 정리 코드는 브로커를 끄기 전에 추가 : broker.stop()이 마지막
        # broker.stop()
        pass
