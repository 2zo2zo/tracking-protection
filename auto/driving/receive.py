# simulation의 vehicle_risk(뒤차)와 worker_tracker(작업자 추적) 값 받기
# 받기만 함: 라인 추적은 이 값으로 바뀌지 않음. 경고는 main의 alarm()이, 작업자 방호는 avoidance_side가 함
# 쓰는 법 : link = SimLink(MQ(TOPICS))  →  매 프레임 link.update()  →  link.vehicle_risk, link.worker_position ...
from communication.interface import recv
from communication.topics import VEHICLE_RISK, WORKER_LINE_DISTANCE, WORKER_LINE_TIME, WORKER_POSITION, WORKER_VISIBLE

TOPICS = (VEHICLE_RISK, WORKER_POSITION, WORKER_VISIBLE, WORKER_LINE_DISTANCE, WORKER_LINE_TIME)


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
