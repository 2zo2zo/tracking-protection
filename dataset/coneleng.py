# 라바콘 인식 (AI HAT) + 카메라와 라바콘 사이 거리 → ZeroMQ로 보냄 (perception.cone)

# 12.24 최초 생성

# 쓰는 법 : cone = ConeLength()  →  화면마다 cone.find(mq, frame, t)  →  끝낼 때 cone.close()
#     t = 화면을 찍은 시각 time.monotonic()
# 거리 : 카메라 바로 아래 바닥에서 라바콘 아래쪽 가운데까지 [m]. 팬 90, 틸트 10, 640x480 화면일 때만 맞음
import math
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))                        # communication
sys.path.append(str(Path.home() / "raspbot_examples"))      # 키트의 hailo_yolo.py
from hailo_yolo import HailoYolo

from communication.interface import send
from communication.topics import CONE

HEF = HERE / "best_cone.hef"
CALIB = HERE.parent / "manual" / "mode1_team" / "calib_pan90_tilt10.npz"
SCORE = 0.5     # 이보다 확신이 낮으면 무시
PAD = 80        # 640x480 화면 위아래를 채워 640x640으로 만듦 (학습 때처럼 비율 유지) [px]


class ConeLength:
    def __init__(self):
        self.H = np.load(CALIB)["H"]                        # 화면 위치 → 바닥 위치
        self.yolo = HailoYolo(hef_path=str(HEF), score_th=SCORE, labels=["cone"])
        self.close = self.yolo.close

    def boxes(self, frame):
        """화면 하나 → 라바콘 네모칸만 [(이름, 점수, (x1, y1, x2, y2))]. 거리 없음, 보내지 않음 (후방 카메라용)."""
        square = cv2.copyMakeBorder(frame, PAD, PAD, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114))
        return [(label, score, (x1, y1 - PAD, x2, y2 - PAD)) for label, score, (x1, y1, x2, y2) in self.yolo.detect(square)]

    def find(self, mq, frame, t):
        """전방 화면에서 찾아 보내고 돌려줌. 가까운 순서, 거리를 모르는 것(distance None)이 맨 앞."""
        cones = []
        for _, score, (x1, y1, x2, y2) in self.boxes(frame):
            right, ahead, k = self.H @ ((x1 + x2) / 2, y2, 1)
            x = y = distance = None
            if y2 < 477 and ahead / k > 0:                  # 바닥에 닿은 곳이 화면 안에 보일 때만
                x, y = float(ahead / k), float(-right / k)
                distance = math.hypot(x, y)
            cones.append(dict(distance=distance, x=x, y=y, bbox=[x1, y1, x2, y2], score=score))
        cones.sort(key=lambda c: c["distance"] or 0)
        send(mq, CONE, detected=bool(cones), count=len(cones), t=t, cones=cones)      # 없을 때도 빈 목록을 보냄
        return cones
