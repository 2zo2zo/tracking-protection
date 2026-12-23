"""후방 접근 차량의 위험 단계 (설계서 "② 후방 차량 경고" 1~5번).

ZeroMQ와 시계를 쓰지 않는다. 메시지 dict와 현재 시각 t를 받는다.
위치는 모두 로봇 좌표이므로 거리의 변화율은 로봇과 차량의 상대 속도다.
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
    behind: bool = False    # 더 가까운 차의 잘린 박스와 함께 본 적이 있는지. 그 차에 가려져 y가 라인 쪽으로 치우친다


class VehicleRiskCore:
    def __init__(self, cfg):
        self.p = cfg["VEHICLE_RISK"]
        self.max_age = cfg["MSG_MAX_AGE"]
        self.lane_width = cfg["LANE_WIDTH"]
        self.half_width, self.half_length = cfg["ROBOT_WIDTH"] / 2, cfg["ROBOT_LENGTH"] / 2
        self.ttc_limits = cfg["TTC_CAUTION"], cfg["TTC_WARN"], cfg["TTC_DANGER"]
        self.cam_x = cfg["REAR_CAM_X"]
        self.cam_tan = math.tan(math.radians(cfg["REAR_FOV_DEG"] / 2))
        self.last_column = cfg["CAMERA"]["WIDTH"] - 1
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
            self.line = msg["offset"], msg["angle"]

    def on_detections(self, msg, t):
        if msg["camera"] != "rear" or self._stale(msg, t) or msg["t"] <= self.rear_t:
            return
        self.rear_t = msg["t"]
        if self.line is None:
            return
        cars = self._one_per_car([obj for obj in msg["objects"] if self._accept(obj)])
        self._match([(*obj["ground"], self._cut(obj)) for obj in cars], msg["t"])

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
    def _stale(self, msg, t):
        return t - msg["t"] > self.max_age

    def _line_y_at(self, x):
        """로봇 좌표 x에서 라인의 y."""
        offset, angle = self.line
        return (offset + self.half_width * math.cos(angle) - x * math.sin(angle)) / math.cos(angle)

    def _accept(self, obj):
        """로봇 뒤쪽 1차로에 있는 차량인지."""
        x, y = obj["ground"]
        line_y = self._line_y_at(x)
        return obj["cls"] in messages.VEHICLE_CLASSES and x < 0 and line_y < y < line_y + self.lane_width

    def _cut(self, obj):
        """박스가 화면 옆에서 잘렸는지. 차 앞면이 화면 밖이면 박스가 옆면을 가리켜 실제보다 멀게 나온다."""
        return obj["bbox"][0] <= 0 or obj["bbox"][2] >= self.last_column

    @staticmethod
    def _one_per_car(objects):
        """YOLO는 차 일부만 담은 박스를 더 주기도 한다. 아랫변 가운데가 더 가까운 차의 박스 안이면 같은 차로 본다."""
        out = []
        for obj in sorted(objects, key=lambda o: -o["ground"][0]):      # 가까운 것부터
            u, v = (obj["bbox"][0] + obj["bbox"][2]) / 2, obj["bbox"][3]
            if not any(o["bbox"][0] <= u <= o["bbox"][2] and o["bbox"][1] <= v <= o["bbox"][3] for o in out):
                out.append(obj)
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
        """points = [(x, y, 잘렸는지)]. MATCH_DIST 안에서 가까운 순서로 이어 붙이고, 짝이 없으면 새 track_id를 준다.

        앞면이 화각을 벗어났을 차량의 박스가 예상보다 멀리 나오면 옆면을 본 것이므로, 위치를 쓰지 않고 예측을 이어 간다.
        짝이 없는 잘린 박스도 그런 차량의 옆면이면 새 차량으로 세지 않는다.
        앞차에 가려진 차량도 예측을 이어 간다. 다만 예측이 틀릴 수 있어, 다시 보이는 박스를 새 차량으로 세는 것은 막지 않는다.
        """
        near = []
        for i, track in enumerate(self.tracks):
            if self._is_hidden(track, points, t):
                track.behind, track.last_expected = True, t
                continue
            for j, (x, y, cut) in enumerate(points):
                d = math.hypot(self._x_at(track, t) - x, 0.0 if cut else track.y - y)
                if d <= self.p["MATCH_DIST"]:
                    near.append((d, i, j))
        used_i, used_j = set(), set()
        for _, i, j in sorted(near):
            if i not in used_i and j not in used_j:
                used_i.add(i)
                used_j.add(j)
                x, y, cut = points[j]
                if self._is_side_of(self.tracks[i], x, t):
                    self.tracks[i].last_expected = t
                else:
                    self.tracks[i].behind |= not cut and any(c and px > x for px, _, c in points)
                    self._see(self.tracks[i], (x, self.tracks[i].y if cut else y), t)
        for j, (x, y, cut) in enumerate(points):
            if j not in used_j and not (cut and any(not track.behind and self._is_side_of(track, x, t)
                                                    for track in self.tracks)):
                track = VehicleTrack(self.next_id, x, y, t, t, deque(maxlen=self.p["AVG_FRAMES"]),
                                     behind=cut and any(track.behind for track in self.tracks))
                self._see(track, (x, y), t)
                self.tracks.append(track)
                self.next_id += 1

    def _is_side_of(self, track, x, t):
        """박스의 위치 x가, 앞면 가운데가 화각을 벗어난 차량의 옆면을 가리킨 것인지."""
        front = self._x_at(track, t)
        return self._speed(track) > 0 and x < front and self._out_of_view(front, self._y_of(track))

    def _is_hidden(self, track, points, t):
        """앞차에 가려졌는지: 예상 위치에는 박스가 없고, 그보다 가까이에 옆이 잘린 박스가 있다.

        YOLO는 옆을 지나는 앞차와 바로 뒤차를 한 박스로 묶기도 한다. 그 박스의 위치는 앞차의 옆면이다.
        """
        front = self._x_at(track, t)
        return (self._speed(track) > 0 and any(cut and x > front for x, _, cut in points)
                and all(abs(x - front) > self.p["MATCH_DIST"] for x, _, _ in points))

    def _y_of(self, track):
        """화각 판단에 쓸 y. 앞차에 가려졌던 차량은 1차로 가운데보다 라인에 가깝게 보지 않는다."""
        return max(track.y, self._line_y_at(track.x) + self.lane_width / 2) if track.behind else track.y

    def _out_of_view(self, x, y, margin=0.0):
        """로봇 좌표 (x, y)가 후방 화각 밖인지. margin만큼 화각을 좁게 본다."""
        return abs(y) > (self.cam_x - x - margin) * self.cam_tan

    def _see(self, track, point, t):
        track.x, track.y = point
        track.last_seen = track.last_expected = t
        track.history.append((t, -track.x - self.half_length))

    def _prune(self, t):
        """화각 밖에서는 PREDICT_MAX, 보여야 하는 곳에서는 LOST_MAX까지, 로봇 옆을 지나기 전까지만 남긴다."""
        keep = []
        for track in self.tracks:
            x = self._x_at(track, t)
            if self._out_of_view(x, self._y_of(track), self.p["MATCH_DIST"]):     # 예측 오차만큼 좁게
                track.last_expected = max(track.last_expected, t)
            if (x < 0 and t - track.last_seen <= self.p["PREDICT_MAX"]
                    and t - track.last_expected <= self.p["LOST_MAX"]):
                keep.append(track)
        self.tracks = keep
