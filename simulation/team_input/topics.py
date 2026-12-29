"""team_input이 받는 팀 토픽. 이름과 형식은 communication/topics.py에 있는 것을 그대로 쓴다.

t는 모두 time.monotonic()이다. 영상은 찍은 순간, 모터값은 명령을 정한 순간.
박스의 bbox는 main 영상의 픽셀이다 (전방 640x480, 후방 1280x720).
"""
import sys
from pathlib import Path

ROOT = str(Path(__file__).resolve().parents[2])
if ROOT not in sys.path:
    sys.path.append(ROOT)       # simulation 폴더에서 실행해도 communication을 찾게. 이름이 겹치면 simulation이 먼저다

from communication.topics import DETECTIONS, LANE_POSE, ULTRASONICS, WHEELS, check  # noqa: E402, F401

TOPICS = (DETECTIONS, LANE_POSE, WHEELS, ULTRASONICS)
