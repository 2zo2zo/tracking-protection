# 라바콘 인식 (AI HAT) + 카메라와 라바콘 사이 거리 → ZeroMQ로 보냄 (perception.cones)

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
from communication.topics import CONES

HEF = HERE / "yolov8n_cone81_640.hef"
NAMES = {0: "person", 2: "car", 3: "motorcycle", 5: "bus", 7: "truck", 80: "cone"}      # 쓰는 종류 (모델은 81개: 0~79 = COCO, 80 = 라바콘)
LABELS = [NAMES.get(i, str(i)) for i in range(81)]
CALIB = HERE.parent / "coordinate" / "calib_front.npz"
SCORE = 0.5     # 이보다 확신이 낮으면 무시 (사람, 라바콘)
CAR_SCORE = 0.3 # ★ 차량의 기준. 어두우면 정면 점수가 0.5 아래로 떨어져 낮춤 (임시값). 차가 아닌 것을 차로 보면 올리고, 놓치면 내림
EDGE = 0.015    # 사람, 차량의 아래쪽이 화면 끝에서 이만큼(화면 높이의 비율) 안이면 화면 밖으로 잘린 것으로 봄


class ConeLength:
    def __init__(self):
        self.H = np.load(CALIB)["H"]                        # 화면 위치 → 바닥 위치
        self.yolo = HailoYolo(hef_path=str(HEF), score_th=min(SCORE, CAR_SCORE), labels=LABELS)
        self.close = self.yolo.close
        self.seen = []                                      # 마지막 화면에서 찾은 것 모두

    def detect(self, frame):
        """화면 하나 → 사람, 차량, 라바콘 네모칸 [(이름, 점수, (x1, y1, x2, y2))]. 한 번에 모두 찾음."""
        h, w = frame.shape[:2]
        pad = (w - h) // 2                                  # 위아래를 채워 정사각형으로 만듦 (학습 때처럼 비율 유지) [px]
        square = cv2.copyMakeBorder(frame, pad, pad, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114))
        self.seen = []
        for label, score, (x1, y1, x2, y2) in self.yolo.detect(square):
            if label in NAMES.values() and score >= (SCORE if label in ("person", "cone") else CAR_SCORE):
                top, foot = max(0, y1 - pad), min(h, y2 - pad)
                if label != "cone" and foot > h * (1 - EDGE):       # 채운 회색 때문에 몇 px 짧게 나옴 → 끝에 붙여야 좌표 계산이 발이 잘린 것을 앎
                    foot = h
                self.seen.append((label, score, (x1, top, x2, foot)))
        return self.seen

    def boxes(self, frame):
        """화면 하나 → 라바콘 네모칸만. 거리 없음, 보내지 않음 (후방 카메라용)."""
        return [d for d in self.detect(frame) if d[0] == "cone"]

    def find(self, mq, frame, t):
        """전방 화면에서 찾아 보내고 돌려줌. 가까운 순서, 거리를 모르는 것(d None)이 맨 앞."""
        cones = []
        for _, score, (x1, y1, x2, y2) in self.boxes(frame):
            right, ahead, k = self.H @ ((x1 + x2) / 2, y2, 1)
            x = y = d = None
            if y2 < 477 and ahead / k > 0:                  # 바닥에 닿은 곳이 화면 안에 보일 때만
                x, y = float(ahead / k), float(-right / k)
                d = math.hypot(x, y)
            cones.append(dict(x=x, y=y, d=d, bbox=[x1, y1, x2, y2], score=score))
        cones.sort(key=lambda c: c["d"] or 0)
        send(mq, CONES, t=t, cones=cones)      # 없을 때도 빈 목록을 보냄
        return cones
