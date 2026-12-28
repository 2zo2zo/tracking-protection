"""PC용 가상 picamera2: 시뮬레이터의 후방 카메라(Camera Module 3). 자주 쓰는 함수만 있다.

실물처럼 거꾸로 달린 16:9 영상을 준다. 바로 보려면 로봇 코드가 180도 돌려야 한다 (config.yaml의 CAMERA: REAR_ROTATE_180).
"""
import numpy as np

from sim.board import Camera, fit, load_config

# picamera2는 형식 이름과 배열의 색 순서가 반대다: "RGB888"로 찍으면 OpenCV와 같은 B, G, R 순서
_ORDER = {"RGB888": (0, 1, 2), "BGR888": (2, 1, 0), "XRGB8888": (0, 1, 2, 3), "XBGR8888": (2, 1, 0, 3)}


class Picamera2:
    def __init__(self, camera_num=0, tuning=None):
        self._camera, self._main, self._on = Camera("rear"), {"size": (640, 480), "format": "XBGR8888"}, False
        self._turned = load_config()["CAMERA"]["REAR_ROTATE_180"]

    @staticmethod
    def global_camera_info():
        return [{"Model": "imx708", "Location": 2, "Rotation": 180, "Id": "simulator", "Num": 0}]

    def create_video_configuration(self, main=None, **_):
        return {"main": {"size": (1280, 720), "format": "XBGR8888", **(main or {})}}

    def create_preview_configuration(self, main=None, **_):
        return {"main": {"size": (640, 480), "format": "XBGR8888", **(main or {})}}

    create_still_configuration = create_video_configuration

    def configure(self, config=None):
        main = config["main"] if isinstance(config, dict) else self._main
        if main["format"] not in _ORDER:
            raise ValueError(f"가상 카메라에 없는 형식: {main['format']} (있는 것: {', '.join(_ORDER)})")
        self._main = main

    def set_controls(self, controls):
        """초점, 노출 등은 시뮬레이터에 없다."""

    def start(self, *_, **__):
        self._on = True

    def stop(self):
        self._on = False

    def close(self):
        self._on = False

    def capture_array(self, name="main"):
        if not self._on:
            raise RuntimeError("start()를 먼저 부르세요")
        frame = self._camera.read(2.0)
        if frame is None:
            raise RuntimeError("시뮬레이터에서 카메라 영상이 오지 않습니다. 3D 화면으로 켜져 있는지 확인하세요.")
        frame = fit(frame, self._main["size"])
        if self._turned:
            frame = frame[::-1, ::-1]
        order = _ORDER[self._main["format"]]
        if len(order) == 4:
            frame = np.dstack([frame, np.full(frame.shape[:2], 255, np.uint8)])
        return np.ascontiguousarray(frame[:, :, order])

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
