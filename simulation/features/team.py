"""모드2 기능 실행 파일이 함께 쓰는 것: 팀원 모듈 부르기, 카메라, 바퀴, 화면.

팀원 파일은 부르기만 하고 고치지 않는다. 여기에는 판단이 없다.
"""
import importlib
import sys
import threading
import time

import cv2
from Raspbot_Lib import Raspbot

from config import DEFAULT_PATH, load_config

CFG = load_config()
ROOT = DEFAULT_PATH.parent.parent       # 팀 저장소의 맨 위 폴더
WHEELS = ("FL", "RL", "FR", "RR")       # Ctrl_Muto의 모터 번호 순서


def load(folder, *names):
    """팀 저장소의 folder에 있는 모듈들. 같은 이름의 simulation 파일(config.py)과 섞이지 않게 부른다."""
    path, ours = str(ROOT / folder), sys.modules.pop("config", None)
    sys.path.insert(0, path)
    try:
        return [importlib.import_module(n) for n in names]
    finally:
        sys.path.remove(path)
        sys.modules.pop("config", None)
        if ours is not None:
            sys.modules["config"] = ours


def processor(coordinate, name):
    """팀의 좌표 계산기. 보정값은 sim/calib.py가 가상 카메라의 것으로 바꿔 준다."""
    return coordinate.CoordinateProcessor(str(ROOT / "coordinate" / CFG["FEATURES"]["CALIB"][name]))


class FrontCamera:
    def __init__(self):
        c = CFG["CAMERA"]
        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, c["WIDTH"])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c["HEIGHT"])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    def read(self):
        return self.cap.read()[1]

    def close(self):
        self.cap.release()


class RearCamera:
    def __init__(self):
        from picamera2 import Picamera2
        self.cam = Picamera2()
        self.cam.configure(self.cam.create_video_configuration(
            main={"size": tuple(CFG["CAMERA"]["REAR_SIZE"]), "format": "RGB888"}))
        self.cam.start()

    def read(self):
        frame = self.cam.capture_array()
        return cv2.rotate(frame, cv2.ROTATE_180) if CFG["CAMERA"]["REAR_ROTATE_180"] else frame

    def close(self):
        self.cam.close()


class Robot:
    """바퀴 4개, LED, 부저."""

    def __init__(self):
        self.bot, self.timer = Raspbot(), None

    def wheels(self, pwm, seconds=None):
        """pwm = {"FL", "RL", "FR", "RR"}. seconds가 있으면 그 시간 뒤에 멈춘다."""
        if self.timer:
            self.timer.cancel()
            self.timer.join()
            self.timer = None
        for i, name in enumerate(WHEELS):
            self.bot.Ctrl_Muto(i, int(pwm[name]))
        if seconds is not None:
            self.timer = threading.Timer(seconds, self._zero)
            self.timer.start()

    def _zero(self):
        for i in range(len(WHEELS)):
            self.bot.Ctrl_Muto(i, 0)

    def stop(self):
        self.wheels(dict.fromkeys(WHEELS, 0))

    def led(self, on):
        self.bot.Ctrl_WQ2812_ALL(int(on), 0)

    def buzzer(self, on):
        self.bot.Ctrl_BEEP_Switch(int(on))

    def close(self):
        self.stop()
        self.led(False)
        self.buzzer(False)


class Window:
    """카메라 화면과 상태 글자. 터미널에는 상태가 바뀔 때와 LOG_PERIOD마다 한글로 적는다."""

    def __init__(self, title):
        self.title, self.last, self.due = title, None, 0.0

    def show(self, image, text):
        """누른 키의 글자. q나 창 닫기는 "q"."""
        cv2.rectangle(image, (0, 0), (image.shape[1], 28), (0, 0, 0), -1)
        cv2.putText(image, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 255), 1)
        cv2.imshow(self.title, image)
        key = cv2.waitKey(1) & 255
        closed = cv2.getWindowProperty(self.title, cv2.WND_PROP_VISIBLE) < 1
        return "q" if closed or key == 27 else chr(key) if key < 128 else ""

    def log(self, state, text):
        now = time.monotonic()
        if state != self.last or now >= self.due:
            print(text, flush=True)
            self.last, self.due = state, now + CFG["FEATURES"]["LOG_PERIOD"]
