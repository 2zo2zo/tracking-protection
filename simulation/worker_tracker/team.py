"""추적 중인 작업자를 팀 통신(저장소 맨 위의 communication)으로도 보낸다. 토픽 하나에 정보 하나만 담는다.

형식은 communication/topics.py의 FIELDS에 있다. 거기에 없는 값(속도, 예측, 라바콘 등)은 보낼 수 없다.
WORKERS 토픽은 팀의 coordinate.py가 보내므로 여기서는 보내지 않는다. 둘이 보내면 번호와 좌표가 섞인다.
브로커(main/main.py 또는 python -m communication.broker)가 꺼져 있으면 전달되지 않을 뿐, 추적은 계속된다.
"""
import sys
from pathlib import Path

ROOT = str(Path(__file__).resolve().parents[2])
if ROOT not in sys.path:
    sys.path.append(ROOT)       # simulation 폴더에서 실행해도 communication을 찾게. 이름이 겹치면 simulation이 먼저다

from communication.MQ import MQ  # noqa: E402
from communication.interface import send  # noqa: E402
from communication.topics import WORKER_LINE_DISTANCE, WORKER_LINE_TIME, WORKER_POSITION, WORKER_VISIBLE  # noqa: E402


def lane_center(cfg):
    """로봇이 작업하는 차로(WORK_LANE) 가운데의 트랙 좌표 y. 팀 통신의 y는 여기가 0이다."""
    y = cfg["LINE_INSET"] + cfg["LINE_WIDTH"] + cfg["LANE_WIDTH"] / 2
    return y if cfg["WORK_LANE"] == 1 else -y


def worker_topics(msg, tracks, center):
    """{토픽: workers 목록}. 네 토픽 모두 추적 중인 작업자 전원이 같은 순서로 들어 있다.

    x는 workers 메시지와 같다 (전방 카메라 렌즈 아래에서 로봇 앞쪽으로 잰 거리. 뒤에 있으면 음수).
    y는 차선 가운데에서 왼쪽으로 잰 거리다. tracks = 같은 시각의 core.tracks_at(t).
    """
    y, workers = {track["id"]: track["y"] - center for track in tracks}, msg["workers"]
    return {
        WORKER_POSITION: [{"id": w["id"], "x": w["x"], "y": y[w["id"]]} for w in workers],
        WORKER_VISIBLE: [{"id": w["id"], "visible": w["visible"]} for w in workers],
        WORKER_LINE_DISTANCE: [{"id": w["id"], "dist_to_line": w["dist_to_line"]} for w in workers],
        WORKER_LINE_TIME: [{"id": w["id"], "time_to_line": w["time_to_line"]} for w in workers],
    }


class TeamSender:
    def __init__(self, cfg):
        self.center = lane_center(cfg)
        self.mq = MQ()

    def send(self, msg, tracks):
        for topic, workers in worker_topics(msg, tracks, self.center).items():
            send(self.mq, topic, t=msg["t"], workers=workers)

    def close(self):
        self.mq.close()
