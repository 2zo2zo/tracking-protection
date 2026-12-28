# coordinate 값(WORKERS, LANE)을 받아 가장 위험한 작업자를 cutin에 보내기(TARGET)
# 쓰는 법 : link = RiskLink(MQ(TOPICS))  →  매 프레임 link.update()
import time

from communication.interface import recv
from communication.topics import LANE, WORKERS
from manual.cutin.config import LANE_MARGIN, LANE_OUT, PERSON_FAR
from .risk_selector import RiskSelector
from .target_sender import send_none, send_target

TOPICS = (WORKERS, LANE)


class RiskLink:
    def __init__(self, mq):
        self.mq, self.cache = mq, {}
        self.selector = RiskSelector(half_width=0, camera_x=0)      # 좌표가 이미 차선 기준이라 보정값 0

    def update(self):
        """왼쪽 차선 20cm 이내의 작업자를 cutin에 보냄 (차선 밖 25cm, 앞 2.5m를 넘는 사람은 뺌). 보냈으면 True."""
        workers, lane = recv(self.mq, self.cache, WORKERS), recv(self.mq, self.cache, LANE)
        if workers is None or lane is None or not lane["lane_detected"]:
            return False
        robot_y, line_y = lane["robot_y"], lane["robot_y"] + lane["robot_d"]
        people = [dict(w, y=w["y"] - robot_y, dist_to_line=abs(line_y - w["y"]), visible=True, enter_prob=None,
                       zone="block" if line_y - w["y"] <= LANE_MARGIN else "observe") for w in workers["workers"]
                  if w["x"] <= PERSON_FAR and w["y"] - line_y < LANE_OUT]
        best = self.selector.update(dict(t=self.cache[WORKERS]["timestamp"], workers=people),
                                    dict(t=self.cache[LANE]["timestamp"], valid=True, angle=0.0, offset=lane["robot_d"]),
                                    now=time.monotonic())
        if best is None and self.selector.status in ("OBSERVE", "NO VISIBLE"):      # 새 화면에 위험한 작업자가 없음 → 바로 알림 (옛 값이 0.3초 남아 옆 초음파를 무시하지 않게)
            send_none(self.mq)
        return send_target(self.mq, best)
