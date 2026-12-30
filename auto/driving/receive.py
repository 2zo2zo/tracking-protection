# simulation의 vehicle_risk(뒤차)와 worker_tracker(작업자 추적) 값을 받아 avoidance_side(방호)에 전달
# 작업자는 추적기 값, 차선은 카메라(coordinate) 값을 씀. 추적기가 꺼져 있으면 작업자도 카메라 값을 그대로 씀
# 뒤차 위험은 전달만 함: 라인 추적도 방호도 이 값으로 바뀌지 않음. 경고는 main의 alarm()이 켬
# 쓰는 법 : link = SimLink(MQ(TOPICS))  →  매 프레임 link.update()  →  guard.step(*link.views(전방 좌표, 후방 좌표), ...)
from communication.interface import recv
from communication.topics import VEHICLE_RISK, WORKER_LINE_DISTANCE, WORKER_LINE_TIME, WORKER_POSITION, WORKER_VISIBLE

TOPICS = (VEHICLE_RISK, WORKER_POSITION, WORKER_VISIBLE, WORKER_LINE_DISTANCE, WORKER_LINE_TIME)
LEFT_LINE = 0.295     # 차선 가운데에서 왼쪽 테이프까지 [m]. coordinate.py의 LANE_WIDTH / 2와 같아야 함
LANE_OUT = 0.25       # 차선 밖으로 이보다 멀리 나간 사람은 작업자로 안 봄 [m] (coordinate.py의 lane_margin)
REAR_X = 0.191        # 전방 카메라에서 후방 카메라까지 [m] (simulation/config.yaml의 FRONT_CAM_X - REAR_CAM_X)


class SimLink:
    def __init__(self, mq):
        self.mq, self.cache = mq, {}
        self.vehicle_risk = self.worker_position = self.worker_visible = self.worker_line_distance = self.worker_line_time = None

    def update(self):
        """최신 값으로 바꿈. 안 들어오거나 오래됐으면 None (vehicle_risk의 None은 차 없음이 아니라 끊김)."""
        self.vehicle_risk = recv(self.mq, self.cache, VEHICLE_RISK)
        self.worker_position = recv(self.mq, self.cache, WORKER_POSITION)
        self.worker_visible = recv(self.mq, self.cache, WORKER_VISIBLE)
        self.worker_line_distance = recv(self.mq, self.cache, WORKER_LINE_DISTANCE)
        self.worker_line_time = recv(self.mq, self.cache, WORKER_LINE_TIME)

    @property
    def risk_level(self):
        """뒤차 위험 단계. None = 끊김."""
        return self.vehicle_risk and self.vehicle_risk["level"]

    def tracked(self):
        """추적 중인 작업자 전원 (x 전방 카메라 기준, y 차선 가운데가 0, 왼쪽 +). 추적기가 꺼져 있으면 None."""
        if None in (self.worker_position, self.worker_visible, self.worker_line_distance, self.worker_line_time):
            return None
        seen = {w["id"]: w["visible"] for w in self.worker_visible["workers"]}
        dist = {w["id"]: w["dist_to_line"] for w in self.worker_line_distance["workers"]}
        time = {w["id"]: w["time_to_line"] for w in self.worker_line_time["workers"]}
        people = []
        for w in self.worker_position["workers"]:
            i, d = w["id"], dist.get(w["id"])
            if None in (d, seen.get(i), w["x"], w["y"]):
                continue
            y = LEFT_LINE - (d if w["y"] < LEFT_LINE else -d)      # 추적기의 차선은 coordinate와 5mm쯤 다름 → 차선까지 거리로 맞춤
            people.append(dict(id=i, x=w["x"], y=y, vx=0.0, vy=d / time[i] if time.get(i) else 0.0,      # 차선으로 다가오는 속도
                               src="meas" if seen[i] else "pred", in_lane=abs(y) < LEFT_LINE + LANE_OUT))
        return people

    def views(self, front, rear):
        """카메라별 좌표 결과의 작업자를 추적기 값으로 바꿈. 차선·시간은 그대로. 후방은 카메라 기준이라 앞뒤와 좌우가 반대."""
        people = self.tracked()
        if people is None:
            return front, rear
        ahead = [w for w in people if w["x"] > 0]
        behind = [dict(w, x=-w["x"] - REAR_X, y=-w["y"], vy=-w["vy"]) for w in people if w["x"] < -REAR_X]
        return front and {**front, "workers": ahead}, rear and {**rear, "workers": behind}
