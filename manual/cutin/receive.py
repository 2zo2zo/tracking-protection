# ZeroMQ로 cutin에 필요한 값 받기

from communication.interface import recv
from communication.topics import (CONES, LANE, MODE, REAR_WORKERS, TARGET, ULTRASONICS, WORKER_LINE_DISTANCE, WORKER_LINE_TIME,
                                  WORKER_POSITION, WORKER_VISIBLE, WORKERS)
from .config import LANE_MARGIN, LANE_OUT, PERSON_FAR

TOPICS = (WORKERS, REAR_WORKERS, LANE, CONES, ULTRASONICS, TARGET, MODE,      # MQ를 만들 때 넘길 토픽
          WORKER_POSITION, WORKER_VISIBLE, WORKER_LINE_DISTANCE, WORKER_LINE_TIME)


class Receiver:
    def __init__(self, mq):
        self._mq, self._cache = mq, {}
        self._stamp = None        # 마지막으로 넘긴 차선 메시지의 시간
        self.manual = False       # MANUAL 모드인지 (모드를 모르면 False)
        self.new = False          # 새로 판단할 차례인지. 같은 차선 값을 두 번 세지 않음 (3프레임 연속 조건)
        self.target_id = self.target_x = self.target_y = None      # 막을 작업자 (앞 x, 차선 기준 y). None = 작업자 없음
        self.robot_y = self.lane_y = None      # 로봇 y, 왼쪽 테이프 y (None = 차선 유실)
        self.lane_ok = False      # 차선 메시지가 들어오는지 (들어오는데 차선을 못 찾은 것은 True)
        self.side_ok = False      # 초음파 메시지가 들어오는지
        self.side_d = None        # 오른쪽 초음파 거리 [m]
        self.cones = None         # 새로 받은 라바콘 [(앞 x, 로봇 기준 y)] (None = 새 값 없음)
        self._cone_stamp = None
        self.rear = None          # 새로 받은 뒤쪽 사람 [(x 로봇 기준, y 차선 기준)] (None = 새 값 없음)
        self._rear_stamp = None
        self.safe = False         # 전방에 작업자가 보이는데 모두 차선에서 20cm 넘게 떨어졌는지

    def read(self):
        """매 프레임 호출. 최신 값으로 바꿈."""
        mode = recv(self._mq, self._cache, MODE)
        target = recv(self._mq, self._cache, TARGET)
        if target is not None and target["target_id"] is None:      # 막을 작업자 없음
            target = None
        lane = recv(self._mq, self._cache, LANE)
        ultrasonics = recv(self._mq, self._cache, ULTRASONICS)
        cones = recv(self._mq, self._cache, CONES)
        rear = recv(self._mq, self._cache, REAR_WORKERS)
        workers = recv(self._mq, self._cache, WORKERS)      # 모두 안전한지만 봄. 막을 작업자는 TARGET으로 받음
        # 추적 중인 작업자 전원 (가려진 사람 포함). 아직 안 씀. 번호(id)가 TARGET의 target_id와 다르므로 그대로 비교하면 안 됨
        # position = recv(self._mq, self._cache, WORKER_POSITION)            # 위치 (x 로봇 기준, y 차선 기준)
        # visible = recv(self._mq, self._cache, WORKER_VISIBLE)              # 보이는지 (False = 가려져서 예측 중)
        # line_distance = recv(self._mq, self._cache, WORKER_LINE_DISTANCE)  # 차선까지 거리 [m]
        # line_time = recv(self._mq, self._cache, WORKER_LINE_TIME)          # 차선에 닿기까지 시간 [s]

        self.manual = mode is not None and mode["mode"] == "MANUAL"
        stamp = self._cache[LANE]["timestamp"] if self.manual and lane is not None else None
        self.new, self._stamp = stamp is None or stamp != self._stamp, stamp
        self.target_id, self.target_x, self.target_y = (target[k] if target else None for k in ("target_id", "target_x", "target_y"))
        self.lane_ok = lane is not None
        ok = self.lane_ok and lane["lane_detected"]
        self.robot_y = lane["robot_y"] if ok else None
        self.lane_y = lane["robot_y"] + lane["robot_d"] if ok else None      # robot_d = 왼쪽 테이프 y - 로봇 y
        people = [w for w in workers["workers"] if w["x"] <= PERSON_FAR and w["y"] - self.lane_y < LANE_OUT] if ok and workers else []      # 구경하는 사람은 뺌
        self.safe = target is None and bool(people) and all(self.lane_y - w["y"] > LANE_MARGIN for w in people)
        self.cones = None
        if self.new and cones is not None and self._cache[CONES]["timestamp"] != self._cone_stamp:
            self._cone_stamp = self._cache[CONES]["timestamp"]
            self.cones = [(c["x"], c["y"]) for c in cones["cones"] if c["x"] is not None]
        self.rear = None
        if self.new and rear is not None and self._cache[REAR_WORKERS]["timestamp"] != self._rear_stamp:
            self._rear_stamp = self._cache[REAR_WORKERS]["timestamp"]
            self.rear = [(w["x"], w["y"]) for w in rear["workers"]]
        self.side_ok = ultrasonics is not None
        self.side_d = ultrasonics["side_d"] if self.side_ok else None
