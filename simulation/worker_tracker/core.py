"""작업자 추적과 차단 대상 판단 (설계서 "③ 작업자 추적·차단").

ZeroMQ와 시계를 쓰지 않는다. 메시지 dict와 현재 시각 t를 받는다.
추적은 모두 트랙 좌표에서 하므로 전방·후방 카메라가 같은 추적 목록을 쓴다.
"""
import math
from collections import deque
from dataclasses import dataclass

import messages
from worker_tracker.kalman import ConstantVelocityKalman


@dataclass
class Track:
    id: int
    kf: ConstantVelocityKalman
    last_seen: float                # 마지막으로 탐지된 시각
    last_expected: float            # 마지막으로 탐지됐거나 사각지대에 있던 시각
    last_held: float = -math.inf    # 마지막으로 우측 초음파가 옆에 있다고 확인한 시각
    zone: str = "observe"
    seen_y: float = -math.inf       # 카메라나 초음파로 마지막으로 확인한 y
    seen_zone: str = "observe"      # 그때의 구간


class WorkerTrackerCore:
    def __init__(self, cfg):
        self.p = cfg["WORKER_TRACKER"]
        self.max_age = cfg["MSG_MAX_AGE"]
        self.lane_width = cfg["LANE_WIDTH"]
        self.zone_approach, self.zone_block = cfg["ZONE_APPROACH"], cfg["ZONE_BLOCK"]
        self.half_length = cfg["ROBOT_LENGTH"] / 2
        self.sensor_x, self.sensor_y = cfg["RIGHT_US_X"], cfg["RIGHT_US_Y"]
        # 카메라별 (x 위치, 보는 방향, 화각 절반의 tan)
        self.cameras = {
            "front": (cfg["FRONT_CAM_X"], 1, math.tan(math.radians(cfg["FRONT_FOV_DEG"] / 2))),
            "rear": (cfg["REAR_CAM_X"], -1, math.tan(math.radians(cfg["REAR_FOV_DEG"] / 2))),
        }
        self.tracks = []
        self.next_id = 1
        self.target_id = None
        self.half_width = cfg["ROBOT_WIDTH"] / 2
        self.odom = deque()     # (t, x, y, yaw), 최근 max_age초
        self.line_fix = (0.0, 0.0)      # 라인으로 구한 odom의 (y, yaw) 보정량
        self.ultrasonic = None
        self.camera_t = {camera: -math.inf for camera in self.cameras}      # 카메라별 마지막 촬영 시각

    # ---------- 입력 ----------
    def on_odom(self, msg, t):
        if self._stale(msg, t) or (self.odom and msg["t"] <= self.odom[-1][0]):
            return
        self.odom.append((msg["t"], msg["x"], msg["y"], msg["yaw"]))
        while msg["t"] - self.odom[0][0] > self.max_age:
            self.odom.popleft()

    def on_line_state(self, msg, t):
        """라인까지의 거리와 각도로 odom의 y와 yaw를 바로잡는다. 라인을 못 보면 마지막 보정량을 계속 쓴다."""
        odom = self._odom_at(msg["t"])
        if self._stale(msg, t) or not msg["valid"] or odom is None:
            return
        yaw = msg["angle"]
        y = -msg["offset"] - self.half_width * math.cos(yaw)
        self.line_fix = (y - odom[1], math.remainder(yaw - odom[2], math.tau))

    def on_ultrasonic(self, msg, t):
        self.ultrasonic = msg

    def on_detections(self, msg, t):
        pose = self._pose_at(msg["t"])
        if self._stale(msg, t) or pose is None:
            return
        self.camera_t[msg["camera"]] = max(self.camera_t[msg["camera"]], msg["t"])
        points = []
        for obj in msg["objects"]:
            if obj["cls"] != "person" or self._too_tall(obj, msg["camera"]):
                continue
            x, y = self._to_track(obj["ground"], pose)
            if y >= -self.lane_width:       # 라인을 넘은 쪽(y > 0)은 아래에서 기존 추적에만 쓴다
                points.append((x, y))
        for track in self.tracks:
            track.kf.predict(msg["t"])
            _, track.kf.x[1], _, track.kf.x[3] = self._state_at(track, msg["t"])
        pairs, rest = self._match(points)
        for track, point in pairs:
            track.kf.update(*point)
            track.last_seen = track.last_expected = max(track.last_seen, msg["t"])
            self._confirm(track)
        for x, y in rest:
            if y <= 0:
                self._add(x, y, msg["t"])
        self._prune(t)

    # ---------- 출력 ----------
    def update(self, t):
        """시각 t의 workers 메시지. 모드와 상관없이 추적 중인 작업자를 모두 담는다.

        odom이나 한쪽 카메라의 탐지가 끊기면 None. 빈 목록은 "작업자 없음"으로 읽히므로 보내지 않는다.
        """
        pose = self._pose_at(t)
        if pose is None or t - min(self.camera_t.values()) > self.max_age:
            return None
        self._prune(t)
        for track in self.tracks:
            _, y, _, vy = self._state_at(track, t)
            # 안 보이는 동안에는 예측으로 block이 되지 않는다. 확인된 block만 이어 간다
            before = track.zone if self._visible(track, t) or track.zone != "block" else track.seen_zone
            track.zone = self._zone(before, y, vy, track.kf.vy_std())
        target = self._select_target(t)
        self.target_id = target.id if target else None
        if target and self._beside_robot(target, pose, t):
            target.zone = "block"
            target.last_held = t
            if not self._visible(target, t):
                # 막혀 서 있는 사람의 위치를 초음파로 계속 고친다
                target.kf.hold(t, self._to_track((self.sensor_x, self.sensor_y - self.ultrasonic["right"]), pose))
                self._confirm(target)
        workers = []
        c, s = math.cos(pose[2]), math.sin(pose[2])
        for track in self.tracks:
            x, y, vx, vy = self._state_at(track, t)
            workers.append(messages.make_worker(
                track.id, *self._to_robot((x, y), pose), c * vx + s * vy, -s * vx + c * vy,
                abs(y), track.zone, self._visible(track, t)))
        return messages.make_workers(workers, self.target_id, t=t)

    def tracks_at(self, t):
        """시각 t의 추적 목록. 위치·속도는 트랙 좌표 (속도는 바닥 기준)."""
        self._prune(t)
        out = []
        for track in self.tracks:
            x, y, vx, vy = self._state_at(track, t)
            out.append({"id": track.id, "x": x, "y": y, "vx": vx, "vy": vy, "last_seen": track.last_seen})
        return out

    # ---------- 좌표 ----------
    def _stale(self, msg, t):
        return t - msg["t"] > self.max_age

    def _pose_at(self, t):
        """시각 t의 로봇 (x, y, yaw). 라인으로 보정한 값. 가까운 odom이 없으면 None."""
        odom = self._odom_at(t)
        return odom and (odom[0], odom[1] + self.line_fix[0], odom[2] + self.line_fix[1])

    def _odom_at(self, t):
        """시각 t의 odom (x, y, yaw). 앞뒤 값 사이를 보간한다."""
        if not self.odom:
            return None
        after = next((o for o in self.odom if o[0] >= t), None)
        if after is None or after is self.odom[0]:
            near = self.odom[-1] if after is None else after
            return near[1:] if abs(near[0] - t) <= self.max_age else None
        before = self.odom[self.odom.index(after) - 1]
        k = (t - before[0]) / (after[0] - before[0])
        turn = math.remainder(after[3] - before[3], math.tau)
        return (before[1] + k * (after[1] - before[1]), before[2] + k * (after[2] - before[2]),
                before[3] + k * turn)

    @staticmethod
    def _to_track(point, pose):
        (x, y), (rx, ry, yaw) = point, pose
        c, s = math.cos(yaw), math.sin(yaw)
        return rx + c * x - s * y, ry + s * x + c * y

    @staticmethod
    def _to_robot(point, pose):
        (x, y), (rx, ry, yaw) = point, pose
        c, s, dx, dy = math.cos(yaw), math.sin(yaw), x - rx, y - ry
        return c * dx + s * dy, -s * dx + c * dy

    # ---------- 거르기 ----------
    def _too_tall(self, obj, camera):
        """박스 높이와 거리로 구한 실제 키가 축소 작업자보다 크게 크면 True.

        화면에 잘린 박스는 키가 작게 나오므로 아주 가까운 실제 사람은 거르지 못할 수 있다.
        """
        cam_x, side, tan = self.cameras[camera]
        focal = self.p["IMAGE_WIDTH"] / 2 / tan
        depth = (obj["ground"][0] - cam_x) * side
        return (obj["bbox"][3] - obj["bbox"][1]) * depth / focal > self.p["PERSON_MAX_HEIGHT"]

    def _in_blind_spot(self, x, y):
        """로봇 좌표 (x, y)가 두 카메라에 안 보일 수 있는 곳인지. 예측 오차만큼 넓게 본다."""
        return not any(abs(y) <= ((x - cam_x) * side - self.p["MATCH_DIST"]) * tan
                       for cam_x, side, tan in self.cameras.values())

    # ---------- 판단 ----------
    def _confirm(self, track):
        """카메라나 초음파로 확인한 위치와 구간을 적어 둔다."""
        _, y, _, vy = track.kf.x
        track.seen_y = float(y)
        track.seen_zone = self._zone(track.seen_zone, y, vy, track.kf.vy_std())

    def _state_at(self, track, t):
        """시각 t의 예상 (x, y, vx, vy).

        안 보이는 사람은 멈췄는지 알 수 없으므로, 라인 쪽 예측을 차단 구간 앞(이미 넘었으면 확인한 곳)에서 멈춘다.
        """
        x, y, vx, vy = track.kf.state_at(t)
        limit = max(track.seen_y, -self.zone_block)
        if y > limit and not self._visible(track, t):
            y, vy = limit, min(vy, 0.0)
        return x, y, vx, vy

    def _visible(self, track, t):
        return t - track.last_seen <= self.p["VISIBLE_AGE"]

    def _zone(self, zone, y, vy, vy_std):
        """이전 구간과 트랙 좌표 y, 라인 쪽 속도 vy로 정한 새 구간.

        vy가 추정 오차(vy_std)에 비해 뚜렷할 때만 다가오는 것으로 본다. 막 발견한 사람은 속도가 부정확하다.
        """
        dist, extra = -y, self.p["ZONE_HYSTERESIS"]     # 라인을 넘으면 dist < 0이라 block
        if dist < self.zone_block + (extra if zone == "block" else 0):
            return "block"
        if zone != "observe":
            return "approach" if dist < self.zone_approach + extra else "observe"
        closing = vy >= max(self.p["APPROACH_SPEED_MIN"], self.p["APPROACH_SPEED_SIGMA"] * vy_std)
        return "approach" if dist < self.zone_approach and closing else "observe"

    def _select_target(self, t):
        """막아야 할 작업자. 한 번 정하면 observe로 돌아가거나 사라질 때까지 바꾸지 않는다.

        예외: 대상이 아직 approach인데 다른 사람이 block이면 그 사람으로 바꾼다.
        """
        near = [k for k in self.tracks if k.zone != "observe"]
        # 초음파로 확인하며 막고 있는 사람은 거리와 상관없이 block으로 친다
        blocking = [k for k in near if k.zone == "block" or t - k.last_held <= self.max_age]
        candidates = blocking or near
        for track in candidates:
            if track.id == self.target_id:
                return track
        return min(candidates, key=lambda k: self._time_to_line(*self._state_at(k, t)[1::2]), default=None)

    def _time_to_line(self, y, vy):
        return max(0.0, -y) / max(vy, self.p["APPROACH_SPEED_MIN"])

    def _beside_robot(self, track, pose, t):
        """우측 초음파가 물체를 재고, 대상의 예상 위치도 로봇 오른쪽 옆인지."""
        us, limit = self.ultrasonic, self.p["ULTRASONIC_BLOCK"]
        if us is None or us["right"] is None or self._stale(us, t):
            return False
        if t - track.last_held <= self.max_age:     # 이미 확인한 대상은 조금 멀어져도 유지
            limit += self.p["ZONE_HYSTERESIS"]
        x, y = self._to_robot(self._state_at(track, t)[:2], pose)
        return (us["right"] <= limit and abs(x) <= self.half_length
                and 0 < -y <= -self.sensor_y + limit + self.p["MATCH_DIST"])

    # ---------- 추적 목록 ----------
    def _match(self, points):
        """MATCH_DIST 안에서 가까운 순서로 짝짓는다. [(track, 위치)], 짝이 없는 위치 목록."""
        near = []
        for i, track in enumerate(self.tracks):
            for j, (x, y) in enumerate(points):
                d = math.hypot(track.kf.x[0] - x, track.kf.x[1] - y)
                if d <= self.p["MATCH_DIST"]:
                    near.append((d, i, j))
        pairs, used_i, used_j = [], set(), set()
        for _, i, j in sorted(near):
            if i not in used_i and j not in used_j:
                used_i.add(i)
                used_j.add(j)
                pairs.append((self.tracks[i], points[j]))
        return pairs, [p for j, p in enumerate(points) if j not in used_j]

    def _add(self, x, y, t):
        kf = ConstantVelocityKalman(x, y, t, self.p["POS_NOISE"], self.p["ACCEL_NOISE"], self.p["INIT_SPEED_STD"])
        self.tracks.append(Track(self.next_id, kf, t, t))
        self.next_id += 1

    def _prune(self, t):
        """사각지대에서는 PREDICT_MAX, 보여야 하는 곳에서는 LOST_MAX까지만 남긴다.

        우측 초음파로 확인된 동안은 탐지된 것과 같이 센다.
        """
        pose = self._pose_at(t)
        keep = []
        for track in self.tracks:
            if pose and self._in_blind_spot(*self._to_robot(self._state_at(track, t)[:2], pose)):
                track.last_expected = max(track.last_expected, t)
            if (t - max(track.last_seen, track.last_held) <= self.p["PREDICT_MAX"]
                    and t - max(track.last_expected, track.last_held) <= self.p["LOST_MAX"]):
                keep.append(track)
        self.tracks = keep
