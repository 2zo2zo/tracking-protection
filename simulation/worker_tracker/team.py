"""추적 중인 작업자를 팀 통신(저장소 맨 위의 communication)의 WORKERS 토픽으로도 보낸다.

WORKERS의 형식은 communication/topics.py의 FIELDS에 있다. 거기에 없는 값(속도, 예측, 라바콘 등)은 보낼 수 없다.
브로커(main/main.py 또는 python -m communication.broker)가 꺼져 있으면 전달되지 않을 뿐, 추적은 계속된다.
"""
import sys
from pathlib import Path

ROOT = str(Path(__file__).resolve().parents[2])
if ROOT not in sys.path:
    sys.path.append(ROOT)       # simulation 폴더에서 실행해도 communication을 찾게. 이름이 겹치면 simulation이 먼저다

from communication.MQ import MQ  # noqa: E402
from communication.interface import send  # noqa: E402
from communication.topics import WORKERS  # noqa: E402


def lane_center(cfg):
    """로봇이 작업하는 차로(WORK_LANE) 가운데의 트랙 좌표 y. 팀 통신의 y는 여기가 0이다."""
    y = cfg["LINE_INSET"] + cfg["LINE_WIDTH"] + cfg["LANE_WIDTH"] / 2
    return y if cfg["WORK_LANE"] == 1 else -y


def visible_workers(msg, tracks, center):
    """WORKERS의 내용: 지금 보이는 작업자 전원.

    x는 workers 메시지와 같다 (전방 카메라 렌즈 아래에서 로봇 앞쪽으로 잰 거리. 뒤에 있으면 음수).
    y는 차선 가운데에서 왼쪽으로 잰 거리다. tracks = 같은 시각의 core.tracks_at(t).
    예측 중인 작업자는 받는 쪽이 구별할 방법이 없어 보내지 않는다.
    """
    y = {track["id"]: track["y"] - center for track in tracks}
    return [{"id": w["id"], "x": w["x"], "y": y[w["id"]]} for w in msg["workers"] if w["visible"]]


class TeamSender:
    def __init__(self, cfg):
        self.center = lane_center(cfg)
        self.mq = MQ()

    def send(self, msg, tracks):
        send(self.mq, WORKERS, workers=visible_workers(msg, tracks, self.center))

    def close(self):
        self.mq.close()
