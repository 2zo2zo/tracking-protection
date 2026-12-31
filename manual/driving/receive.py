# simulation의 worker_tracker, vehicle_risk 값을 받아 cutin에 전달
#     TARGET = 막을 작업자 (가장 위험한 한 명), CUTIN_WORKERS = 앞뒤 작업자 전원 + 뒤차 위험 단계 (경고는 main의 alarm()이 켬)
#     추적 값이 안 오면 (worker_tracker가 꺼짐. 평소에는 main.py가 켬) coordinate 값(WORKERS, REAR_WORKERS)을 대신 씀
# 쓰는 법 : link = RiskLink(MQ(TOPICS))  →  매 프레임 link.update(hidden=끼어드는 중이 아닌지)
#     끼어드는 중에도 계속 부를 것 (0.3초 넘게 끊기면 cutin은 위험한 작업자가 없는 것으로 봄)
import time

from communication.interface import recv, send
from communication.topics import (CUTIN_WORKERS, LANE, REAR_WORKERS, TARGET, VEHICLE_RISK, WORKER_LINE_DISTANCE, WORKER_POSITION,
                                  WORKER_VISIBLE, WORKERS)
from manual.cutin.config import LANE_MARGIN, LANE_OUT, PERSON_FAR
from .risk_selector import RiskSelector

TOPICS = (WORKER_POSITION, WORKER_VISIBLE, WORKER_LINE_DISTANCE, VEHICLE_RISK, LANE, WORKERS, REAR_WORKERS)
LEFT_LINE = 0.295     # 차선 가운데에서 왼쪽 테이프까지 [m]. coordinate.py의 LANE_WIDTH / 2와 같아야 함
CONFIRM = 0.4         # 위험한 자리에 이 시간 동안 계속 보여야 끼어들기를 시작함 [s]. 추적기가 한 번 본 사람을 0.3초 동안 보인다고 하므로 그보다 길어야 함
HIDDEN_EDGE = 0.01    # 추적기는 차선으로 오던 사람이 가려지면 20cm 선에 세워 둠. 그 값은 위험으로 안 보게 이만큼 더 안쪽만 [m]


def send_target(mq, best, visible=True):
    """best = RiskSelector.update()의 결과. 차선 20cm 이내(block)일 때만 보냄. 보냈으면 True. visible = False면 예측 위치."""
    if best is None or best.zone != "block":          # approach(20cm 밖에서 다가오는 중)를 보내면 너무 일찍 끼어듦
        return False
    return send(mq, TARGET, target_id=best.id, target_x=best.x,
                target_y=LEFT_LINE + best.worker_y,   # 왼쪽 테이프 기준 → 차선 가운데 기준
                target_vx=None, target_vy=None, target_src="meas" if visible else "pred")


def send_none(mq):
    """지금 막을 작업자가 없다고 보냄 (모든 값 None)."""
    return send(mq, TARGET, target_id=None, target_x=None, target_y=None, target_vx=None, target_vy=None, target_src=None)


class RiskLink:
    def __init__(self, mq):
        self.mq, self.cache = mq, {}
        self.selector = RiskSelector(half_width=0, camera_x=0)      # 좌표가 이미 차선 기준이라 보정값 0
        self.vehicle_risk = None                                    # 뒤차 위험 단계 (None = 끊김). 추종은 이 값으로 바뀌지 않음
        self.target_id = None                                       # 마지막으로 막으라고 보낸 작업자 (차선을 놓친 동안 이 사람만 계속 보냄)
        self.since = {}                                             # 위험한 자리에 보인 작업자: {id: (처음 본 시간, 마지막으로 본 시간)}
        self.sent = None                                            # 마지막으로 전달한 값의 시간들 (같은 값을 두 번 보내지 않게)

    def tracked(self):
        """추적 중인 작업자 전원 [{id, x, y, visible}]. y는 차선 가운데가 0. 추적기가 꺼져 있으면 None."""
        got = [recv(self.mq, self.cache, topic) for topic in (WORKER_POSITION, WORKER_VISIBLE, WORKER_LINE_DISTANCE)]
        if None in got:
            return None
        position, visible, line = got
        seen = {w["id"]: w["visible"] for w in visible["workers"]}
        dist = {w["id"]: w["dist_to_line"] for w in line["workers"]}
        # 추적기의 차선은 coordinate와 5mm쯤 다름 → y 대신 추적기가 잰 차선까지 거리로 맞춤 (차선을 넘어도 양수라 부호는 y로)
        return [dict(id=w["id"], x=w["x"], y=LEFT_LINE - (d if w["y"] < LEFT_LINE else -d), visible=seen[w["id"]])
                for w in position["workers"]
                if None not in (d := dist.get(w["id"]), seen.get(w["id"]), w["x"], w["y"])]

    def cameras(self):
        """추적기가 꺼졌을 때: coordinate가 보낸, 지금 카메라에 보이는 사람. 둘 다 안 오면 None."""
        got = [recv(self.mq, self.cache, topic) for topic in (WORKERS, REAR_WORKERS)]
        if got == [None, None]:
            return None
        return [dict(w, visible=True) for m in got if m for w in m["workers"]]

    def confirmed(self, w, danger, t):
        """위험한 자리에 CONFIRM 동안 계속 보였는지. 확인한 뒤에는 가려져도 True."""
        first, last = self.since.get(w["id"], (t, t))
        if w["visible"]:
            last = t
        if not danger or not w["visible"] and last - first < CONFIRM:      # 안전해졌거나 확인 전에 안 보임 → 처음부터
            self.since.pop(w["id"], None)
            return False
        self.since[w["id"]] = first, last
        return last - first >= CONFIRM

    def update(self, hidden=False):
        """새 값이 오면 작업자 전원과 막을 작업자(왼쪽 차선 20cm 이내. 차선 밖 25cm, 앞 2.5m를 넘는 사람은 뺌)를 cutin에 보냄. 막을 작업자를 보냈으면 True.
        hidden = 끼어들기 전인지. True면 가려진 작업자도 막고, 새로 막을 사람은 CONFIRM 동안 확인함. 끼어드는 중에는 False (안 보이면 cutin이 초음파에 잡힐 때까지 직진하는 규칙대로).
        끼어드는 중에는 차선을 놓쳐도 막던 작업자를 추적기 값으로 계속 보냄."""
        self.vehicle_risk = recv(self.mq, self.cache, VEHICLE_RISK)
        people, topics, rear_ok = self.tracked(), (WORKER_POSITION,), True      # 추적기는 두 카메라 값이 모두 와야 보냄
        if people is None:
            people, topics, rear_ok = self.cameras(), (WORKERS, REAR_WORKERS), recv(self.mq, self.cache, REAR_WORKERS) is not None
        stamps = [self.cache[t]["timestamp"] if t in self.cache else None for t in topics]
        if people is None or stamps == self.sent:
            return False
        self.sent = stamps
        send(self.mq, CUTIN_WORKERS, workers=people, rear_ok=rear_ok, risk_level=self.vehicle_risk and self.vehicle_risk["level"])
        lane = recv(self.mq, self.cache, LANE)
        if stamps[0] is None or lane is None:
            return False
        lane_t = self.cache[LANE]["timestamp"]
        if not lane["lane_detected"]:                # 차선을 놓침: 새로 정하지 않고, 끼어드는 중이면 막던 작업자만 이어서 보냄
            if hidden or topics != (WORKER_POSITION,):
                return False
            people = [w for w in people if w["id"] == self.target_id]
            lane, lane_t = dict(robot_y=0.0, robot_d=LEFT_LINE), stamps[0]      # 추적기 y는 이미 차선 기준이라 로봇 y는 결과에 영향 없음
        front = {}
        if not hidden:
            self.since.clear()
        for w in people:                             # 막을 작업자는 앞에서만 고름
            d = LEFT_LINE - w["y"]
            if 0 <= w["x"] <= PERSON_FAR and -d < LANE_OUT and (w["visible"] or hidden):
                danger = d <= LANE_MARGIN if w["visible"] else d < LANE_MARGIN - HIDDEN_EDGE
                if hidden:
                    danger = self.confirmed(w, danger, stamps[0])
                front[w["id"]] = dict(w, y=w["y"] - lane["robot_y"], dist_to_line=abs(d), enter_prob=None, zone="block" if danger else "observe")
        best = self.selector.update(dict(t=stamps[0], workers=[dict(w, visible=True) for w in front.values()]),
                                    dict(t=lane_t, valid=True, angle=0.0, offset=lane["robot_d"]),
                                    now=time.monotonic())
        if best is not None:
            self.target_id = best.id
        if best is None and self.selector.status in ("OBSERVE", "NO VISIBLE"):      # 새 화면에 위험한 작업자가 없음 → 바로 알림 (옛 값이 0.3초 남아 옆 초음파를 무시하지 않게)
            send_none(self.mq)
        return send_target(self.mq, best, best is None or front[best.id]["visible"])
