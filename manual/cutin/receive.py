# ZeroMQ로 cutin에 필요한 값 받기

from communication.interface import recv
from communication.topics import CONES, LANE, MODE, REAR_WORKERS, TARGET, ULTRASONICS, WORKERS

TOPICS = (WORKERS, REAR_WORKERS, LANE, CONES, ULTRASONICS, TARGET, MODE)      # MQ를 만들 때 넘길 토픽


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

    def read(self):
        """매 프레임 호출. 최신 값으로 바꿈."""
        mode = recv(self._mq, self._cache, MODE)
        target = recv(self._mq, self._cache, TARGET)
        lane = recv(self._mq, self._cache, LANE)
        ultrasonics = recv(self._mq, self._cache, ULTRASONICS)
        cones = recv(self._mq, self._cache, CONES)
        rear = recv(self._mq, self._cache, REAR_WORKERS)
        # workers = recv(self._mq, self._cache, WORKERS)   # 아직 안 씀. 막을 작업자는 TARGET으로 받음

        self.manual = mode is not None and mode["mode"] == "MANUAL"
        stamp = self._cache[LANE]["timestamp"] if self.manual and lane is not None else None
        self.new, self._stamp = stamp is None or stamp != self._stamp, stamp
        self.target_id, self.target_x, self.target_y = (target[k] if target else None for k in ("target_id", "target_x", "target_y"))
        self.lane_ok = lane is not None
        ok = self.lane_ok and lane["lane_detected"]
        self.robot_y = lane["robot_y"] if ok else None
        self.lane_y = lane["robot_y"] + lane["robot_d"] if ok else None      # robot_d = 왼쪽 테이프 y - 로봇 y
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
