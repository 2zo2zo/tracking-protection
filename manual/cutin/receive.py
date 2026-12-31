# ZeroMQ로 cutin에 필요한 값 받기
# 작업자는 모두 manual/driving/receive.py가 worker_tracker에서 받아 전달함 (TARGET, CUTIN_WORKERS). 차선(LANE)은 coordinate에서 직접 받음

from communication.interface import recv
from communication.topics import CONES, CUTIN_WORKERS, LANE, MODE, TARGET, ULTRASONICS
from .config import LANE_MARGIN, LANE_OUT, PERSON_FAR

TOPICS = (CUTIN_WORKERS, LANE, CONES, ULTRASONICS, TARGET, MODE)      # MQ를 만들 때 넘길 토픽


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
        self.rear = None          # 새로 받은 뒤쪽 사람, 지금 보이는 사람만 [(x 로봇 기준, y 차선 기준)] (None = 새 값 없음)
        self._rear_stamp = None
        self.risk_level = None    # 뒤차 위험 단계 (None = 끊김). 받기만 함: 끼어들기는 이 값으로 바뀌지 않음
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
        got = recv(self._mq, self._cache, CUTIN_WORKERS)      # 작업자 전원: 앞은 모두 안전한지, 뒤는 후진해도 되는지 봄. 막을 작업자는 TARGET으로 받음
        workers = got["workers"] if got else []
        self.risk_level = got["risk_level"] if got else None

        self.manual = mode is not None and mode["mode"] == "MANUAL"
        stamp = self._cache[LANE]["timestamp"] if self.manual and lane is not None else None
        self.new, self._stamp = stamp is None or stamp != self._stamp, stamp
        self.target_id, self.target_x, self.target_y = (target[k] if target else None for k in ("target_id", "target_x", "target_y"))
        self.lane_ok = lane is not None
        ok = self.lane_ok and lane["lane_detected"]
        self.robot_y = lane["robot_y"] if ok else None
        self.lane_y = lane["robot_y"] + lane["robot_d"] if ok else None      # robot_d = 왼쪽 테이프 y - 로봇 y
        people = [w for w in workers if w["visible"] and 0 <= w["x"] <= PERSON_FAR and w["y"] - self.lane_y < LANE_OUT] if ok else []      # 구경하는 사람은 뺌
        self.safe = target is None and bool(people) and all(self.lane_y - w["y"] > LANE_MARGIN for w in people)
        self.cones = None
        if self.new and cones is not None and self._cache[CONES]["timestamp"] != self._cone_stamp:
            self._cone_stamp = self._cache[CONES]["timestamp"]
            self.cones = [(c["x"], c["y"]) for c in cones["cones"] if c["x"] is not None]
        self.rear = None
        if self.new and got is not None and got["rear_ok"] and self._cache[CUTIN_WORKERS]["timestamp"] != self._rear_stamp:
            self._rear_stamp = self._cache[CUTIN_WORKERS]["timestamp"]
            self.rear = [(w["x"], w["y"]) for w in workers if w["x"] < 0 and w["visible"]]
        self.side_ok = ultrasonics is not None
        self.side_d = ultrasonics["side_d"] if self.side_ok else None
