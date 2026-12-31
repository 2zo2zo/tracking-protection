"""후방 접근 차량의 위험 단계 (설계서 "② 후방 차량 경고" 1~5번).

ZeroMQ와 시계를 쓰지 않는다. 메시지 dict와 현재 시각 t를 받는다.
위치는 모두 로봇 좌표이므로 거리의 변화율은 로봇과 차량의 상대 속도다.

로봇이 작업하는 차로(WORK_LANE)의 옆 차로에서 오는 차를 본다. 1차로에서 작업하면 차가 로봇 오른쪽(2차로)으로 온다.
이때는 입력의 좌우를 뒤집어 받아서, 아래 계산은 언제나 차가 왼쪽 차로로 온다고 보고 한다.
"""
import math
from collections import deque
from dataclasses import dataclass, field

import messages


@dataclass
class VehicleTrack:
    id: int
    x: float                # 차량 앞면 중앙 (로봇 좌표)
    y: float                # 잘리지 않은 박스로 마지막에 잰 값. 잘린 박스의 y는 라인 쪽으로 치우친다
    last_seen: float
    last_expected: float    # 마지막으로 탐지됐거나 화각 밖에 있던 시각
    history: deque = field(default_factory=deque)       # 최근 (t, 로봇 뒤 끝까지 거리)
    by_tail: bool = False   # 앞차와 한 박스로 묶이거나 옆이 잘려 꼬리로 위치를 재는 차인지


class VehicleRiskCore:
    def __init__(self, cfg):
        self.p = cfg["VEHICLE_RISK"]
        if cfg["WORK_LANE"] not in (1, 2):
            raise RuntimeError(f"config.yaml의 WORK_LANE은 1이나 2여야 합니다: {cfg['WORK_LANE']!r}")
        self.mirrored = cfg["WORK_LANE"] == 1
        self.max_age = cfg["MSG_MAX_AGE"]
        self.lane_width = cfg["LANE_WIDTH"]
        self.half_width, self.half_length = cfg["ROBOT_WIDTH"] / 2, cfg["ROBOT_LENGTH"] / 2
        self.ttc_limits = cfg["TTC_CAUTION"], cfg["TTC_WARN"], cfg["TTC_DANGER"]
        self.cam_x = cfg["REAR_CAM_X"]
        half, self.cam_yaw = math.radians(cfg["REAR_FOV_DEG"] / 2), math.radians(cfg["REAR_CAM_YAW_DEG"])
        if self.mirrored:
            self.cam_yaw = -self.cam_yaw
        self.cam_tan = math.tan(half)
        self.lane_tan = math.tan(half - self.cam_yaw)       # 차가 오는 차로 쪽 화면 끝 방향의 y / 거리
        self.width = cfg["CAMERA"]["WIDTH"]
        self.center_column = self.width / 2
        self.last_row = cfg["CAMERA"]["HEIGHT"] - 1
        self.edges = (1, self.width) if self.mirrored else (0, self.width - 1)      # 화면 양 끝에 닿은 박스의 열
        self.line = None            # 마지막으로 본 라인의 (offset, angle)
        self.rear_t = -math.inf     # 마지막 후방 촬영 시각
        self.tracks = []
        self.next_id = 1
        self.sent = messages.make_vehicle_risk(0, t=0.0)    # 지금 유지하는 단계와 그때의 값
        self.level_t = -math.inf    # 그 단계 이상이었던 마지막 시각

    # ---------- 입력 ----------
    def on_line_state(self, msg, t):
        """라인을 못 보면 마지막으로 본 위치를 계속 쓴다."""
        if not self._stale(msg, t) and msg["valid"]:
            offset, angle = msg["offset"], msg["angle"]
            if self.mirrored:       # 로봇 오른쪽 끝에서 라인까지, 오른쪽 +
                offset, angle = -offset - 2 * self.half_width * math.cos(angle), -angle
            self.line = offset, angle

    def on_detections(self, msg, t):
        if msg["camera"] != "rear" or self._stale(msg, t) or msg["t"] <= self.rear_t:
            return
        self.rear_t = msg["t"]
        if self.line is None:
            return
        objects = map(self._mirror, msg["objects"]) if self.mirrored else msg["objects"]
        cars = self._one_per_car([obj for obj in objects if self._accept(obj)])
        left = min((obj["bbox"][0] for obj in cars), default=None)
        self._match([p for obj in cars for p in self._points(obj, obj["bbox"][0] == left, msg["t"])], msg["t"])

    # ---------- 출력 ----------
    def update(self, t):
        """시각 t의 vehicle_risk 메시지. 후방 탐지가 끊기거나 라인을 한 번도 못 봤으면 None."""
        if self.line is None or t - self.rear_t > self.max_age:
            return None
        self._prune(t)
        near = []
        for track in self.tracks:
            distance, ttc = self._approach(track, t)
            if ttc is not None:
                near.append((ttc, distance, track.id))
        ttc, distance, track_id = min(near, default=(math.inf, None, None))
        level = self._level(ttc)
        return self._hold(messages.make_vehicle_risk(level, ttc if level else None, distance, track_id, t=t), t)

    # ---------- 판단 ----------
    def _mirror(self, obj):
        """좌우를 뒤집은 탐지. 시뮬레이터가 영상 없이 보내는 빈 박스([0, 0, 0, 0])는 뒤집을 것이 없어 그대로 둔다."""
        (x1, y1, x2, y2), (x, y) = obj["bbox"], obj["ground"]
        bbox = [self.width - x2, y1, self.width - x1, y2] if x2 > x1 else obj["bbox"]
        return {**obj, "bbox": bbox, "ground": [x, -y]}

    def _stale(self, msg, t):
        return t - msg["t"] > self.max_age

    def _line_y_at(self, x):
        """로봇 좌표 x에서 라인의 y."""
        offset, angle = self.line
        return (offset + self.half_width * math.cos(angle) - x * math.sin(angle)) / math.cos(angle)

    def _lane_center(self, x):
        """로봇 좌표 x에서 옆 차로 가운데의 y."""
        return self._line_y_at(x) + self.lane_width / 2

    def _accept(self, obj):
        """로봇 뒤쪽 옆 차로에 있는 차량인지."""
        x, y = obj["ground"]
        line_y = self._line_y_at(x)
        return obj["cls"] in messages.VEHICLE_CLASSES and x < 0 and line_y < y < line_y + self.lane_width

    def _cut(self, obj):
        """박스가 화면 옆이나 아래에서 잘렸는지. 차 앞면이 화면 밖이면 박스의 바닥 위치가 실제보다 멀게 나온다."""
        x1, _, x2, y2 = obj["bbox"]
        return x1 <= self.edges[0] or x2 >= self.edges[1] or y2 >= self.last_row

    def _points(self, obj, last, t):
        """박스 하나가 가리키는 차들의 [(x, y, 잘렸는지, 꼬리로 쟀는지)]. last = 가장 왼쪽, 곧 줄의 맨 뒤 박스인지.

        YOLO는 이어서 오는 차들을 한 박스로 묶기도 한다. 아랫변은 맨 앞 차를, 왼쪽 끝은 맨 뒤 차의 꼬리를 가리킨다.
        뒤차를 일부만 담은 박스의 꼬리는 앞차와 겹치는 곳을 가리키므로, 앞차보다 차 길이 이상 뒤일 때만 쓴다.
        앞차가 지나간 뒤에도 꼬리로 잡은 차는 꼬리로 계속 잰다. 앞면이 화면을 벗어나 옆이 잘린 차도 꼬리로 잰다.
        """
        front, x = (*obj["ground"], self._cut(obj), False), self._x_from_tail(obj)
        if x is None:
            return [front]
        rear = x, self._lane_center(x), False, True
        ahead = [self._x_at(track, t) for track in self.tracks if not track.by_tail]
        if max([front[0], *ahead]) - x >= self.p["CAR_LENGTH"]:
            return [front, rear]
        tails = [self._x_at(track, t) for track in self.tracks if track.by_tail]
        alone = front[0] - x <= self.p["MATCH_DIST"]        # 박스에 한 대만 있다
        # 앞면이 화면을 벗어난 맨 뒤 차는 아랫변으로 잴 수 없으므로 꼬리로 잰다
        known = (any(abs(a - x) <= self.p["MATCH_DIST"] for a in tails)
                 or (tails or front[2]) and last and alone and self._out_of_view(x, rear[1]))
        # 차 앞부분만 담은 박스의 왼쪽 끝은 꼬리가 아니라서 앞면이 실제보다 앞으로 나온다. 따라가던 차들보다 앞으로 튀거나,
        # 박스의 바닥 위치보다 차 길이 넘게 앞이면 그런 박스로 본다
        others = ahead + tails
        partial = (x - front[0] > self.p["CAR_LENGTH"]
                   or others and x - max(others) > self.p["MATCH_DIST"])
        # 앞차가 아직 화면에 있으면 왼쪽 끝이 어느 차의 것인지 알 수 없다. 이미 벗어난 앞차는 박스에 없으므로 따지지 않는다
        mixed = any(a - x > self.p["MATCH_DIST"] and not self._out_of_view(a, self._lane_center(a)) for a in ahead)
        if not known or partial or mixed:
            return [front]
        return [rear] if alone else [front, rear]

    def _x_from_tail(self, obj):
        """박스 왼쪽 끝을 옆 차로 가운데로 오는 차의 꼬리로 보고, 차 길이를 더해 구한 앞면의 x."""
        column = (obj["bbox"][0] - self.center_column) / self.center_column * self.cam_tan
        slope = math.tan(math.atan(column) - self.cam_yaw) - math.tan(self.line[1])     # 라인에서 본 왼쪽 끝 방향의 y / 거리
        side = self._line_y_at(self.cam_x) + (self.lane_width - self.p["CAR_WIDTH"]) / 2    # 카메라 옆에서 차 옆면의 y
        return self.cam_x - side / slope + self.p["CAR_LENGTH"] if slope > 0 else None

    @staticmethod
    def _one_per_car(objects):
        """YOLO는 차 일부만 담은 박스를 더 주기도 한다. 겹친 박스는 가장 가까운 것 하나로 합치고, 왼쪽 끝(꼬리)은 넓은 쪽을 쓴다.

        아랫변 가운데가 더 가까운 박스 안이거나, 더 가까운 박스의 한가운데가 이 박스 안이면 겹친 것이다.
        이어서 오는 두 대가 합쳐져도 왼쪽 끝이 뒤차의 꼬리라서 _points가 뒤차를 따로 잰다.
        """
        def inside(u, v, box):
            return box[0] <= u <= box[2] and box[1] <= v <= box[3]

        out = []
        for obj in sorted(objects, key=lambda o: -o["ground"][0]):      # 가까운 것부터
            x1, y1, x2, y2 = box = list(obj["bbox"])
            same = next((o["bbox"] for o in out if inside((x1 + x2) / 2, y2, o["bbox"])
                         or inside((o["bbox"][0] + o["bbox"][2]) / 2, (o["bbox"][1] + o["bbox"][3]) / 2, box)), None)
            if same is None:
                out.append({**obj, "bbox": box})
            else:
                same[0] = min(same[0], x1)
        return out

    def _speed(self, track):
        """최근 AVG_FRAMES 프레임의 평균 접근 속도. 프레임이 모자라거나 다가오지 않으면 0.

        탐지가 느리면 AVG_FRAMES를 모으는 사이에 차가 다 오므로, MIN_FRAMES 이상이 MIN_TIME 넘게 모이면 구한다.
        """
        (t0, d0), (t1, d1) = track.history[0], track.history[-1]
        n = len(track.history)
        if n < self.p["AVG_FRAMES"] and (n < self.p["MIN_FRAMES"] or t1 - t0 < self.p["MIN_TIME"]):
            return 0.0
        speed = (d0 - d1) / (t1 - t0)
        return speed if speed >= self.p["CLOSING_SPEED_MIN"] else 0.0

    def _x_at(self, track, t):
        """시각 t의 예상 x. 탐지는 늦게 오고 화각 밖에서는 오지 않으므로 같은 속도로 계속 온다고 본다."""
        return track.x + self._speed(track) * (t - track.last_seen)

    def _approach(self, track, t):
        """시각 t의 (로봇 뒤 끝까지 거리, TTC). 다가오지 않으면 TTC는 None."""
        distance, speed = max(0.0, -self._x_at(track, t) - self.half_length), self._speed(track)
        return distance, distance / speed if speed else None

    def _level(self, ttc):
        caution, warn, danger = self.ttc_limits
        return 3 if ttc < danger else 2 if ttc < warn else 1 if ttc <= caution else 0

    def _hold(self, risk, t):
        """단계는 바로 올리고, 내릴 때는 HOLD초 동안 이전 단계와 값을 유지한다."""
        if risk["level"] < self.sent["level"] and t - self.level_t < self.p["HOLD"]:
            return {**self.sent, "t": t}
        self.sent, self.level_t = risk, t
        return risk

    # ---------- 추적 목록 ----------
    def _match(self, points, t):
        """points = [(x, y, 잘렸는지, 꼬리로 쟀는지)]. MATCH_DIST 안에서 가까운 순서로 이어 붙이고, 짝이 없으면 새 track_id를 준다.

        앞면이 화각을 벗어났을 차량의 박스가 예상보다 멀리 나오면 옆면을 본 것이므로, 위치를 쓰지 않고 예측을 이어 간다.
        짝이 없는 잘린 박스도 그런 차량의 옆면이면 새 차량으로 세지 않는다.
        """
        near = []
        for i, track in enumerate(self.tracks):
            for j, (x, y, cut, tail) in enumerate(points):
                d = math.hypot(self._x_at(track, t) - x, 0.0 if cut else track.y - y)
                if d <= self.p["MATCH_DIST"]:
                    near.append((d, i, j))
        used_i, used_j = set(), set()
        for _, i, j in sorted(near):
            if i not in used_i and j not in used_j:
                used_i.add(i)
                used_j.add(j)
                x, y, cut, tail = points[j]
                self.tracks[i].by_tail |= tail
                if not tail and self._is_side_of(self.tracks[i], x, t):
                    self.tracks[i].last_expected = t
                else:
                    self._see(self.tracks[i], (x, self.tracks[i].y if cut else y), t)
        for i, track in enumerate(self.tracks):     # 한 박스로 묶인 뒤차를 못 재는 동안은 앞차가 보이면 예측을 이어 간다
            if track.by_tail and i not in used_i and any(x > self._x_at(track, t) for x, _, _, _ in points):
                track.last_expected = t
        for j, (x, y, cut, tail) in enumerate(points):
            if j not in used_j and not (cut and any(track.by_tail or self._is_side_of(track, x, t)
                                                    for track in self.tracks)):
                track = VehicleTrack(self.next_id, x, y, t, t, deque(maxlen=self.p["AVG_FRAMES"]), by_tail=tail)
                self._see(track, (x, y), t)
                self.tracks.append(track)
                self.next_id += 1

    def _is_side_of(self, track, x, t):
        """박스의 위치 x가, 앞면 가운데가 화각을 벗어난 차량의 옆면을 가리킨 것인지.

        뒤차와 한 박스로 묶이면 박스 가운데로 잰 y가 라인 쪽으로 치우쳐, 화각을 벗어난 앞차가 아직 보이는 것이 된다.
        그래서 꼬리로 잰 뒤차가 있으면 앞차가 적어도 옆 차로 가운데만큼은 떨어져 있다고 본다.
        """
        front, y = self._x_at(track, t), track.y
        if any(other.by_tail and other.x < track.x for other in self.tracks):
            y = max(y, self._lane_center(front))
        return self._speed(track) > 0 and x < front and self._out_of_view(front, y)

    def _out_of_view(self, x, y, margin=0.0):
        """로봇 좌표 (x, y)가 후방 화각 밖인지. margin만큼 화각을 좁게 본다."""
        return abs(y) > (self.cam_x - x - margin) * self.lane_tan

    def _see(self, track, point, t):
        track.x, track.y = point
        track.last_seen = track.last_expected = t
        track.history.append((t, -track.x - self.half_length))

    def _prune(self, t):
        """화각 밖에서는 PREDICT_MAX, 보여야 하는 곳에서는 LOST_MAX까지, 로봇 옆을 지나기 전까지만 남긴다."""
        keep = []
        for track in self.tracks:
            x = self._x_at(track, t)
            if self._out_of_view(x, track.y, self.p["MATCH_DIST"]):     # 예측 오차만큼 좁게
                track.last_expected = max(track.last_expected, t)
            if (x < 0 and t - track.last_seen <= self.p["PREDICT_MAX"]
                    and t - track.last_expected <= self.p["LOST_MAX"]):
                keep.append(track)
        self.tracks = keep
