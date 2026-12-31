# 김예은 : 통합

# 12.17 최초 생성
# 12.24 코드 작성

import signal
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # 어디서 실행해도 communication을 찾게

from Raspbot_Lib import Raspbot

from communication import broker
from control import Control                 # coordinate 폴더도 찾게 해 줌 (아래 camera_pose)
from camera_pose import initialize_camera_pose
from button import Button
import programs

if __name__ == "__main__":
    for name in ("SIGTERM", "SIGHUP"):      # 터미널 창을 닫아도 바퀴가 멈추게
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: sys.exit(1))
    broker.start()
    try:
        programs.start(virtual="sim.board" in sys.modules)      # team_input, vehicle_risk, worker_tracker
        bot = Raspbot()
        if "sim.board" in sys.modules:      # 시뮬레이터에는 smbus가 없어 가상 서보로 맞춤
            bot.Ctrl_Servo(1, 90)
            bot.Ctrl_Servo(2, 10)
        else:
            initialize_camera_pose()    # 팬 90, 틸트 10 (coordinate/calib_front.npz를 만든 각도). 카메라를 열기 전에 한 번. 실패하면 여기서 끝남
        Button(Control(bot)).run()   # 창을 닫거나 q를 누르면 종료
    except KeyboardInterrupt:
        pass
    finally:
        programs.stop()
        # 다른 정리 코드는 브로커를 끄기 전에 추가 : broker.stop()이 마지막
        broker.stop()
