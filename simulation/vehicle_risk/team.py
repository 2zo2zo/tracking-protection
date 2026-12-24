"""vehicle_risk 메시지를 팀 통신(저장소 맨 위의 communication)의 VEHICLE_RISK 토픽으로도 보낸다.

브로커(python -m communication.broker)가 꺼져 있으면 전달되지 않을 뿐, 경고 판단은 계속된다.
"""
import sys
from pathlib import Path

ROOT = str(Path(__file__).resolve().parents[2])
if ROOT not in sys.path:
    sys.path.append(ROOT)       # simulation 폴더에서 실행해도 communication을 찾게. 이름이 겹치면 simulation이 먼저다

from communication.MQ import MQ  # noqa: E402
from communication.interface import send  # noqa: E402
from communication.topics import VEHICLE_RISK  # noqa: E402


class TeamSender:
    def __init__(self):
        self.mq = MQ()

    def send(self, msg):
        send(self.mq, VEHICLE_RISK, **msg)

    def close(self):
        self.mq.close()
