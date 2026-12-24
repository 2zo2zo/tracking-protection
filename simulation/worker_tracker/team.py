"""workers 메시지를 팀 통신(저장소 맨 위의 communication)의 TRACKING과 PREDICTION 토픽으로도 보낸다.

recv는 토픽마다 마지막 메시지 하나만 남기므로 작업자를 한 메시지에 목록으로 묶는다.
브로커(python -m communication.broker)가 꺼져 있으면 전달되지 않을 뿐, 추적은 계속된다.
"""
import sys
from pathlib import Path

ROOT = str(Path(__file__).resolve().parents[2])
if ROOT not in sys.path:
    sys.path.append(ROOT)       # simulation 폴더에서 실행해도 communication을 찾게. 이름이 겹치면 simulation이 먼저다

from communication.MQ import MQ  # noqa: E402
from communication.interface import send  # noqa: E402
from communication.topics import PREDICTION, TRACKING  # noqa: E402


def tracking(msg):
    """TRACKING의 내용. workers 메시지와 같고, 작업자 번호의 이름만 팀 토픽에 맞춘 worker_id다."""
    return {"t": msg["t"], "cones": msg.get("cones", []),
            "workers": [{"worker_id": w["id"], **{k: v for k, v in w.items() if k != "id"}} for w in msg["workers"]]}


def prediction(msg, after):
    """PREDICTION의 내용: 지금 속도로 after초 동안 걸은 위치. 원점은 지금의 전방 카메라 렌즈 아래다."""
    return {"t": msg["t"], "after": after,
            "workers": [{"worker_id": w["id"], "predicted_x": w["x"] + w["vx"] * after,
                         "predicted_y": w["y"] + w["vy"] * after} for w in msg["workers"]]}


class TeamSender:
    def __init__(self, cfg):
        self.after = cfg["WORKER_TRACKER"]["FORECAST_TIME"]
        self.mq = MQ()

    def send(self, msg):
        send(self.mq, TRACKING, **tracking(msg))
        send(self.mq, PREDICTION, **prediction(msg, self.after))

    def close(self):
        self.mq.close()
