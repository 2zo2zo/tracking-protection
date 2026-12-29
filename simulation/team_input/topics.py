"""main이 보낼 새 토픽 3개의 형식 초안. communication/topics.py에 아직 없으면 실행 중에만 등록한다.

같은 토픽이 communication/topics.py에 생기면 그쪽 형식을 쓴다. 그때 이 파일의 FIELDS는 지워도 된다.
t는 모두 time.monotonic()이다. 영상은 찍은 순간, 모터값은 명령을 보낸 순간.
"""
import math
import sys
from pathlib import Path

ROOT = str(Path(__file__).resolve().parents[2])
if ROOT not in sys.path:
    sys.path.append(ROOT)       # simulation 폴더에서 실행해도 communication을 찾게. 이름이 겹치면 simulation이 먼저다

from communication import topics as team  # noqa: E402
from communication.topics import ULTRASONICS  # noqa: E402

DETECTIONS = "perception.detections"
LANE_POSE = "perception.lane_pose"
WHEELS = "control.wheels"
TOPICS = (DETECTIONS, LANE_POSE, WHEELS, ULTRASONICS)

_TIME, _CAMERA, _PWM = (0, math.inf), {"front", "rear"}, (-255, 255)
FIELDS = {
    # bbox는 main 영상의 픽셀 (전방 640x480, 후방 1280x720). 물체가 없어도 빈 목록을 보낸다
    DETECTIONS: {"t": _TIME, "camera": _CAMERA, "boxes": [{"cls": str, "score": team.SCORE, "bbox": team.BBOX}]},
    # 그 카메라의 coordinate.py 결과 res.robot의 값 그대로. ok가 False면 y, psi_deg는 None
    LANE_POSE: {"t": _TIME, "camera": _CAMERA, "ok": bool, "y": team.SEEN, "psi_deg": team.SEEN},
    WHEELS: {"t": _TIME, "fl": _PWM, "rl": _PWM, "fr": _PWM, "rr": _PWM},
}
for _topic, _fields in FIELDS.items():
    team.FIELDS.setdefault(_topic, _fields)
