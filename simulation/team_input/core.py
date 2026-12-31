"""팀 토픽 하나를 simulation 채널의 메시지로 바꾼다. ZeroMQ와 시계를 쓰지 않는다.

여기에는 판단이 없다. 바닥 좌표는 detector, 라인은 line_follow, 위치 추정은 worker_tracker의 계산을 그대로 쓴다.
"""
import messages
from config import blank_rows
from detector.ground import make_ground
from line_follow.core import Chooser, LineFollowCore
from team_input.topics import DETECTIONS, LANE_POSE, ULTRASONICS, WHEELS, check
from worker_tracker.wheel_odom import WheelOdom


class TeamInputCore:
    def __init__(self, cfg, virtual=False):
        """virtual = 시뮬레이터의 가상 카메라. 실물 보정값 대신 config.yaml의 카메라 값으로 계산한다."""
        c = cfg["CAMERA"]
        self.max_age = cfg["MSG_MAX_AGE"]
        self.grounds = {name: make_ground(cfg, name, c["WIDTH"], c["HEIGHT"], virtual) for name in messages.CAMERAS}
        # main의 픽셀 -> 640x480 형식의 픽셀: (배율, 아래로 옮길 px). 후방은 16:9라 아래쪽에 붙인다 (camera의 upright)
        self.fit = {"front": (1.0, 0), "rear": (c["WIDTH"] / c["REAR_SIZE"][0], blank_rows(c, "rear"))}
        self.line, self.chooser = LineFollowCore(cfg, virtual), Chooser(self.max_age)
        self.odom = WheelOdom(cfg)

    def convert(self, topic, message, now):
        """팀 메시지 {"timestamp", "data"}를 [(채널, 메시지)]로 바꾼다. 보낼 것이 없으면 빈 목록.

        쓸 수 없는 값이면 ValueError. 전혀 예상하지 못한 값이면 다른 예외도 날 수 있으므로 부르는 쪽이 모두 받는다.
        """
        data = message.get("data") if isinstance(message, dict) else None
        if not isinstance(data, dict):
            raise ValueError("data가 없음")
        bad = check(topic, data)
        # check는 None을 모두 통과시킨다. 정말 모를 수 있는 값은 초음파 거리와, 라인을 못 찾았을 때의 y, psi_deg뿐이다
        unknown = topic == ULTRASONICS or topic == LANE_POSE and data.get("ok") is False
        bad += [f"{k}: 값이 없음" for k, v in data.items() if v is None and not (unknown and k not in ("t", "camera", "ok"))]
        if bad:
            raise ValueError(", ".join(bad))
        t = message.get("timestamp") if topic == ULTRASONICS else data["t"]
        if isinstance(t, bool) or not isinstance(t, (int, float)):
            raise ValueError("보낸 시각이 없음")
        # 미래 시각을 한 번이라도 받으면 라인 선택과 위치 추정이 그 뒤의 값을 모두 옛것으로 본다
        if not abs(now - t) <= self.max_age:
            raise ValueError(f"시각이 {now - t:+.1f}초 어긋남 (time.monotonic()이어야 함)")
        if topic == DETECTIONS:
            return self._checked("detections", self._detections(data))
        if topic == LANE_POSE:
            msg = self.line.line_state(data["camera"], data, t)
            out = self._checked("line_state", msg)
            return out if self.chooser.use(msg) else []
        if topic == ULTRASONICS:
            return self._checked("ultrasonic", messages.make_ultrasonic(data["side_f"], data["side_d"], t))
        self.odom.set_wheels((data["fl"], data["rl"], data["fr"], data["rr"]), t)
        return []

    def odom_message(self, now):
        """시각 now의 odom. 모터값이 온 적 없거나 끊겼으면 None."""
        return self.odom.message(now)

    @staticmethod
    def _checked(channel, msg):
        """계산한 결과가 보낼 수 있는 형식인지 본다. 너무 큰 값은 계산하면서 무한대가 될 수 있다."""
        errors = messages.validate(channel, msg)
        if errors:
            raise ValueError(", ".join(errors))
        return [(channel, msg)]

    def _detections(self, data):
        camera, objects = data["camera"], []
        k, down = self.fit[camera]
        for box in data["boxes"]:
            if None in box.values():
                raise ValueError(f"boxes: 값이 없음 {box}")
            x1, y1, x2, y2 = (v * k for v in box["bbox"])
            if x2 <= x1 or y2 <= y1:        # 크기가 없으면 vehicle_risk가 화면에서 잘린 차인지 알 수 없다
                raise ValueError(f"boxes: 크기가 없는 bbox {box['bbox']}")
            cls = box["label"]                  # 팀 토픽은 label, detections는 cls다
            if cls not in messages.CLASSES:     # detector처럼 쓰지 않는 종류는 뺀다
                continue
            y1, y2 = y1 + down, y2 + down
            spot = self.grounds[camera].locate((x1 + x2) / 2, y2, cls)
            if spot:                        # 바닥에 닿는 곳을 알 수 없는 박스는 보내지 않는다
                objects.append(messages.make_object(cls, box["score"], [round(v) for v in (x1, y1, x2, y2)], spot))
        return messages.make_detections(camera, objects, data["t"])
