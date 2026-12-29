"""진짜 OpenCV를 그대로 쓰되, 카메라를 여는 VideoCapture만 시뮬레이터의 카메라로 바꾼다.

VideoCapture(0)이나 "/dev/video0"은 가상 전방 카메라가 되고 (후방 번호는 config.yaml의 REAR_VIDEO), 동영상 파일은 원래대로 열린다.
"""
import importlib
import os
import sys
import time
from pathlib import Path

_here = Path(__file__).resolve().parent
_path = list(sys.path)
sys.modules.pop("cv2", None)
sys.path[:] = [p for p in sys.path if Path(p or ".").resolve() != _here]
try:
    _real = importlib.import_module("cv2")
finally:
    sys.path[:] = _path
_RealCapture = _real.VideoCapture


class VideoCapture:
    def __new__(cls, source=None, *args):
        if isinstance(source, int) or str(source).startswith("/dev/video"):
            return super().__new__(cls)
        return _RealCapture() if source is None else _RealCapture(source, *args)

    def __init__(self, source=None, *args):
        from sim.board import Camera, load_config
        cfg, number = load_config(), str(source).removeprefix("/dev/video")
        rear = number in map(str, cfg["SIM"]["PARTS"]["REAR_VIDEO"])
        self._camera, self._frame = Camera("rear" if rear else "front"), None
        w, h = cfg["CAMERA"]["REAR_SIZE"] if rear else (640, 480)
        self._props = {_real.CAP_PROP_FRAME_WIDTH: float(w), _real.CAP_PROP_FRAME_HEIGHT: float(h),
                       _real.CAP_PROP_FPS: 30.0}
        self._open = self._camera.read(5.0) is not None

    def isOpened(self):
        return self._open

    def set(self, prop, value):
        self._props[prop] = float(value)
        return True

    def get(self, prop):
        return self._props.get(prop, 0.0)

    def grab(self):
        self._frame = self._camera.read(1.0) if self._open else None
        return self._frame is not None

    def retrieve(self, image=None, flag=0):
        if self._frame is None:
            return False, None
        from sim.board import fit
        return True, fit(self._frame, (int(self._props[_real.CAP_PROP_FRAME_WIDTH]), int(self._props[_real.CAP_PROP_FRAME_HEIGHT])))

    def read(self, image=None):
        return self.retrieve() if self.grab() else (False, None)

    def release(self):
        self._open = False
        time.sleep(0)


def _press_once(key, after):
    """창을 처음 확인하고 after초 뒤에 key를 한 번 대신 누르는 waitKey."""
    wait, start, done = _real.waitKey, None, False

    def wait_key(*args):
        nonlocal start, done
        pressed, now = wait(*args), time.monotonic()
        start = start or now
        if done or pressed & 255 != 255 or now - start < after:
            return pressed
        done = True
        return ord(key)
    return wait_key


if os.environ.get("START_KEY"):     # tools/launch.py --feature가 정한다 (config.yaml의 START_KEY)
    _real.waitKey = _press_once(os.environ["START_KEY"], 2.0)
_real.VideoCapture = VideoCapture
sys.modules["cv2"] = _real
