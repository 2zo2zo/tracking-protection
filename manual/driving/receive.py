# coordinate 값(WORKERS, LANE)을 받아 가장 위험한 작업자를 cutin에 보내기(TARGET)
# 쓰는 법 : link = RiskLink(MQ(TOPICS))  →  매 프레임 link.update()
#     끼어드는 중에도 계속 부를 것 (0.3초 넘게 끊기면 cutin은 위험한 작업자가 없는 것으로 봄)
import time

from communication.interface import recv, send
from communication.topics import LANE, TARGET, WORKERS
from manual.cutin.config import LANE_MARGIN, LANE_OUT, PERSON_FAR
from .risk_selector import RiskSelector

TOPICS = (WORKERS, LANE)
LEFT_LINE = 0.295     # 차선 가운데에서 왼쪽 테이프까지 [m]. coordinate.py의 LANE_WIDTH / 2와 같아야 함


def send_target(mq, best):
    """best = RiskSelector.update()의 결과. 차선 20cm 이내(block)일 때만 보냄. 보냈으면 True."""
    if best is None or best.zone != "block":          # approach(20cm 밖에서 다가오는 중)를 보내면 너무 일찍 끼어듦
        return False
    return send(mq, TARGET, target_id=best.id, target_x=best.x,
                target_y=LEFT_LINE + best.worker_y,   # 왼쪽 테이프 기준 → 차선 가운데 기준
                target_vx=None, target_vy=None, target_src="meas")


def send_none(mq):
    """지금 막을 작업자가 없다고 보냄 (모든 값 None)."""
    return send(mq, TARGET, target_id=None, target_x=None, target_y=None, target_vx=None, target_vy=None, target_src=None)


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
