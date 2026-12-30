"""작업자 추적: 번호, 위치, 라인까지 거리, 다음 움직임 (설계서 "③ 작업자 추적·차단"의 1~5번).

라바콘은 cones.py가 추적하고, 같은 메시지의 cones로 보낸다.

보내는 작업자와 라바콘 x의 원점은 전방 카메라 렌즈를 바닥에 투영한 점이다 (실제 로봇의 coordinate.py와 같다).
축은 로봇 정면 방향이고, 안에서 계산할 때는 로봇 중심을 원점으로 쓴다.

로봇이 작업하는 차로(WORK_LANE)의 작업자를 추적한다. 1차로에서 작업하면 라인이 로봇 오른쪽에 있다.
이때는 입력의 좌우를 뒤집어 받고 보낼 때 되돌려서, 아래 계산은 언제나 라인이 왼쪽(y = 0)에 있다고 보고 한다.
우측 초음파는 1차로에서 작업자가 아니라 차가 오는 쪽을 보므로 쓰지 않는다.

막을 대상(가장 위험한 작업자)은 고르지 않는다. 모든 작업자를 똑같이 보내고 target_id는 항상 None이다.

ZeroMQ와 시계를 쓰지 않는다. 메시지 dict와 현재 시각 t를 받는다.
추적은 모두 (1차로면 좌우를 뒤집은) 트랙 좌표에서 하므로 전방·후방 카메라가 같은 추적 목록을 쓴다.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

import messages
from worker_tracker.cones import ConeTracker
from worker_tracker.kalman import ConstantVelocityKalman

DIRECTIONS = 24         # 걷는 방향을 나누는 수


@dataclass
class Camera:
    x: float            # 로봇 좌표 x
    yaw: float          # 보는 방향 rad (전방 0, 후방 pi, 왼쪽으로 틀어지면 +)
    tan: float          # 화각 절반의 tan
    near: float         # 화면 맨 아래에 보이는 바닥까지의 거리. 이보다 가까우면 발이 안 보인다

    def view(self, x, y):
        """로봇 좌표 (x, y)를 카메라가 보는 방향의 거리와 왼쪽 거리로 바꾼다."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c * (x - self.x) + s * y, -s * (x - self.x) + c * y


@dataclass
class Track:
    id: int
    kf: ConstantVelocityKalman
    quick: ConstantVelocityKalman   # 걸음의 변화를 빨리 따라가는 필터. 다음 움직임에만 쓴다
    last_seen: float                # 마지막으로 탐지된 시각
    last_expected: float            # 마지막으로 탐지됐거나, 사각지대나 다른 것 뒤에 있던 시각
    hits: int = 1                   # 탐지된 횟수
    last_held: float = -math.inf    # 마지막으로 우측 초음파가 옆에 있다고 확인한 시각
    zone: str = "observe"
    seen_y: float = -math.inf       # 카메라나 초음파로 마지막으로 확인한 y
    seen_zone: str = "observe"      # 그때의 구간


class WorkerTrackerCore:
    def __init__(self, cfg):
        self.p = cfg["WORKER_TRACKER"]
        if cfg["WORK_LANE"] not in (1, 2):
            raise RuntimeError(f"config.yaml의 WORK_LANE은 1이나 2여야 합니다: {cfg['WORK_LANE']!r}")
        self.flip = 1 if cfg["WORK_LANE"] == 2 else -1      # 입력과 출력의 왼쪽 방향 값에 곱하는 부호
        self.max_age = cfg["MSG_MAX_AGE"]
        self.lane_width = cfg["LANE_WIDTH"]
        self.zone_approach, self.zone_block = cfg["ZONE_APPROACH"], cfg["ZONE_BLOCK"]
        self.half_length = cfg["ROBOT_LENGTH"] / 2
        self.sensor_x, self.sensor_y = cfg["RIGHT_US_X"], cfg["RIGHT_US_Y"]
        self.feet_row = cfg["CAMERA"]["HEIGHT"] - 1 - self.p["FEET_EDGE"]
        self.cameras = {"front": self._camera(cfg, "FRONT", 0.0), "rear": self._camera(cfg, "REAR", math.pi)}
        self.walks = self._walks()
        self.tracks = []
        self.next_id = 1
        self.cones = ConeTracker(self.p, self.lane_width)
        self.half_width = cfg["ROBOT_WIDTH"] / 2
        self.odom = deque()     # (t, x, y, yaw), 최근 max_age초
        self.line_fix = (0.0, 0.0)      # 라인으로 구한 odom의 (y, yaw) 보정량
        self.ultrasonic = None
        self.camera_t = {camera: -math.inf for camera in self.cameras}      # 카메라별 마지막 촬영 시각

    def _camera(self, cfg, name, direction):
        tan = math.tan(math.radians(cfg[name + "_FOV_DEG"] / 2))
        down = math.atan(tan * cfg["CAMERA"]["HEIGHT"] / cfg["CAMERA"]["WIDTH"]) - math.radians(cfg[name + "_CAM_PITCH_DEG"])
        return Camera(cfg[name + "_CAM_X"], direction + self.flip * math.radians(cfg.get(name + "_CAM_YAW_DEG", 0)), tan,
                      cfg[name + "_CAM_Z"] / math.tan(down) if down > 0 else math.inf)

    def _walks(self):
        """가정하는 걸음 [(vx, vy, 움직임)]. 모든 방향을 고르게 본다."""
        out, slow = [], self.p["APPROACH_SPEED_MIN"]
        for speed in self.p["MOVE_SPEEDS"]:
            for i in range(DIRECTIONS):
                angle = math.tau * i / DIRECTIONS
                vx, vy = speed * math.cos(angle), speed * math.sin(angle)
                out.append((vx, vy, "to_line" if vy > slow else "away" if vy < -slow else "along"))
        return out

    # ---------- 입력 ----------
    def on_odom(self, msg, t):
        if self._stale(msg, t) or (self.odom and msg["t"] <= self.odom[-1][0]):
            return
        self.odom.append((msg["t"], msg["x"], self.flip * msg["y"], self.flip * msg["yaw"]))
        while msg["t"] - self.odom[0][0] > self.max_age:
            self.odom.popleft()

    def on_line_state(self, msg, t):
        """라인까지의 거리와 각도로 odom의 y와 yaw를 바로잡는다. 라인을 못 보면 마지막 보정량을 계속 쓴다."""
        odom = self._odom_at(msg["t"])
        if self._stale(msg, t) or not msg["valid"] or odom is None:
            return
        yaw = self.flip * msg["angle"]
        y = self.flip * (-msg["offset"] - self.half_width * math.cos(yaw))      # offset은 어느 차로든 로봇 왼쪽 끝에서 잰다
        self.line_fix = (y - odom[1], math.remainder(yaw - odom[2], math.tau))

    def on_ultrasonic(self, msg, t):
        if self.flip == 1:
            self.ultrasonic = msg

    def on_detections(self, msg, t):
        pose = self._pose_at(msg["t"])
        if self._stale(msg, t) or pose is None:
            return
        self.camera_t[msg["camera"]] = max(self.camera_t[msg["camera"]], msg["t"])
        camera, points = self.cameras[msg["camera"]], []        # points = [(x, y, 오차 공분산)], 트랙 좌표
        objects = [{**obj, "ground": [obj["ground"][0], self.flip * obj["ground"][1]]} for obj in msg["objects"]]
        for obj in objects:
            if obj["cls"] != "person" or self._too_tall(obj, camera):
                continue
            ground, noise = self._measure(obj, camera, pose[2])
            x, y = self._to_track(ground, pose)
            if y >= -self.lane_width:       # 라인을 넘은 쪽(y > 0)은 아래에서 기존 추적에만 쓴다
                points.append((x, y, noise))
        self.cones.add([self._cone_point(obj, camera, pose) for obj in objects
                        if self._clear_cone(obj, camera, self.p["CONE_RANGE"][msg["camera"]])], msg["t"])
        for track in self.tracks:
            track.kf.predict(msg["t"])
            track.quick.predict(msg["t"])
            _, track.kf.x[1], _, track.kf.x[3] = self._state_at(track, msg["t"])
            if not self._visible(track, msg["t"]):
                track.quick.x = track.kf.x.copy()       # 안 보이는 동안 따로 멀어지지 않게 한다
        pairs, rest = self._match(points)
        for track, point in pairs:
            track.kf.update(*point)
            track.quick.update(*point)
            track.last_seen = track.last_expected = max(track.last_seen, msg["t"])
            track.hits += 1
            self._confirm(track)
        for x, y, noise in rest:
            if y <= 0:
                self._add(x, y, noise, msg["t"])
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
        self._hold_beside(pose, t)
        for track in self.tracks:
            _, y, _, vy = self._state_at(track, t)
            # 안 보이는 동안에는 예측으로 block이 되지 않는다. 확인된 block만 이어 간다
            before = track.zone if self._visible(track, t) or track.zone != "block" else track.seen_zone
            track.zone = self._zone(before, y, vy, track.kf.vy_std())
        workers = []
        c, s = math.cos(pose[2]), math.sin(pose[2])
        for track in self.tracks:
            x, y, vx, vy = self._state_at(track, t)
            ahead, left = self._to_robot((x, y), pose)
            probs = self._move_probs(track)
            workers.append(messages.make_worker(
                track.id, ahead - self.cameras["front"].x, self.flip * left, c * vx + s * vy, self.flip * (-s * vx + c * vy),
                abs(y), track.zone, self._visible(track, t),
                move=max(probs, key=probs.get), enter_prob=self._enter_prob(track, y, vy, t), move_probs=probs,
                time_to_line=self._time_to_line(y, vy, track.kf.vy_std())))
        self.cones.prune(t, lambda cone: self._cone_in_view(cone, pose, t))
        cones = []
        for cone in self.cones.numbered():
            ahead, left = self._to_robot(cone.pos, pose)
            cones.append(messages.make_cone(cone.id, ahead - self.cameras["front"].x, self.flip * left,
                                            t - cone.last_seen <= self.p["VISIBLE_AGE"]))
        return messages.make_workers(workers, None, t=t, cones=cones)

    def tracks_at(self, t):
        """시각 t의 추적 목록. 위치·속도는 트랙 좌표 (속도는 바닥 기준)."""
        self._prune(t)
        out = []
        for track in self.tracks:
            x, y, vx, vy = self._state_at(track, t)
            out.append({"id": track.id, "x": x, "y": self.flip * y, "vx": vx, "vy": self.flip * vy, "last_seen": track.last_seen})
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
        return self._height(obj, camera) > self.p["PERSON_MAX_HEIGHT"]

    def _height(self, obj, camera):
        """박스 높이와 거리로 구한 물체의 높이 (m)."""
        focal = self.p["IMAGE_WIDTH"] / 2 / camera.tan
        depth, _ = camera.view(*obj["ground"])
        return (obj["bbox"][3] - obj["bbox"][1]) * depth / focal

    def _in_blind_spot(self, x, y):
        """로봇 좌표 (x, y)에 선 사람의 발이 두 카메라에 안 보일 수 있는지. 예측 오차만큼 넓게 본다."""
        for camera in self.cameras.values():
            depth, side = camera.view(x, y)
            depth -= self.p["MATCH_DIST"]
            if depth >= camera.near and abs(side) <= depth * camera.tan:
                return False
        return True

    def _occluded(self, track, pose, t):
        """이 사람을 볼 수 있는 카메라마다, 그 앞을 지금 보이는 다른 작업자나 라바콘이 가리는지."""
        spot = self._to_robot(self._state_at(track, t)[:2], pose)
        others = [self._state_at(k, t)[:2] for k in self.tracks if k is not track and self._visible(k, t)]
        others += [c.pos for c in self.cones.numbered() if t - c.last_seen <= self.p["VISIBLE_AGE"]]
        others = [self._to_robot(p, pose) for p in others]
        hidden = False
        for camera in self.cameras.values():
            depth, side = camera.view(*spot)
            if depth < camera.near or abs(side) > depth * camera.tan:
                continue
            seen = [camera.view(*p) for p in others]
            if not any(0 < d < depth and abs(s * depth / d - side) < self.p["OCCLUDE_WIDTH"] for d, s in seen):
                return False
            hidden = True
        return hidden

    # ---------- 측정 오차 ----------
    def _measure(self, obj, camera, robot_yaw):
        """탐지 하나의 (로봇 좌표 위치, 트랙 좌표 오차 공분산). 카메라에서 멀수록 오차가 크다.

        박스 아래가 화면 끝에 닿으면 발이 잘린 것이다. 그때 ground는 실제보다 멀리 나온다.
        사람은 카메라와 ground 사이 어딘가에 있으므로, 그 가운데에 있고 오차가 그 절반만큼 크다고 본다.
        """
        x, y = obj["ground"]
        (a, b), (c, d) = self.p["POS_NOISE_FORWARD"], self.p["POS_NOISE_SIDE"]
        depth, side = camera.view(x, y)
        extra = 0.0, 0.0
        if obj["bbox"][3] >= self.feet_row:
            x, y, depth, side = (x + camera.x) / 2, y / 2, depth / 2, side / 2
            extra = depth, side
        forward, sideways = math.hypot(a + b * depth ** 2, extra[0]), math.hypot(c + d * depth, extra[1])
        turn = robot_yaw + camera.yaw
        R = np.array([[math.cos(turn), -math.sin(turn)], [math.sin(turn), math.cos(turn)]])
        return (x, y), R @ np.diag([forward ** 2, sideways ** 2]) @ R.T

    # ---------- 라바콘 ----------
    def _clear_cone(self, obj, camera, limit):
        """위치를 믿을 수 있는 라바콘 탐지인지. 아래가 잘렸거나, limit보다 멀거나, 라바콘보다 크면 아니다.

        작업자의 주황색 조끼를 라바콘으로 찾으면 박스의 높이가 라바콘의 2배를 넘는다.
        """
        if obj["cls"] != "cone":
            return False
        return (obj["bbox"][3] < self.feet_row and camera.view(*obj["ground"])[0] <= limit
                and self._height(obj, camera) <= self.p["CONE_MAX_HEIGHT"])

    def _cone_point(self, obj, camera, pose):
        """탐지한 라바콘 가운데의 (x, y, 오차 공분산, 옆이 잘리지 않았는지), 트랙 좌표. ground는 판의 앞쪽 끝이라 판의 절반만큼 뒤로 옮긴다."""
        (x, y), noise = self._measure(obj, camera, pose[2])
        edge = self.p["FEET_EDGE"]
        whole = obj["bbox"][0] > edge and obj["bbox"][2] < self.p["IMAGE_WIDTH"] - 1 - edge
        k = 1 + self.p["CONE_BASE"] / 2 / math.hypot(x - camera.x, y)
        return (*self._to_track((camera.x + k * (x - camera.x), k * y), pose), noise, whole)

    def _cone_in_view(self, cone, pose, t):
        """지금 어느 카메라에든 보여야 하는 곳인지. 화면 끝, 탐지가 안 되는 먼 곳, 다른 것에 가려진 곳은 아니다."""
        margin, unsure = self.p["CONE_BASE"], self.p["CONE_MATCH_MAX"]      # unsure = 찾다 말다 하는 먼 쪽 구간
        others = [self._state_at(k, t)[:2] for k in self.tracks] + [c.pos for c in self.cones.numbered() if c is not cone]
        for name, camera in self.cameras.items():
            depth, side = camera.view(*self._to_robot(cone.pos, pose))
            if not (camera.near + margin <= depth <= self.p["CONE_RANGE"][name] - unsure
                    and abs(side) <= depth * camera.tan - margin):
                continue
            seen = [camera.view(*self._to_robot(p, pose)) for p in others]
            if not any(0 < d < depth and abs(s - side * d / depth) < margin for d, s in seen):
                return True
        return False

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
        return "approach" if dist < self.zone_approach and self._closing(vy, vy_std) else "observe"

    def _closing(self, vy, vy_std):
        """라인 쪽으로 걷는 것이 뚜렷한지."""
        return vy >= max(self.p["APPROACH_SPEED_MIN"], self.p["APPROACH_SPEED_SIGMA"] * vy_std)

    def _time_to_line(self, y, vy, vy_std):
        """지금 속도로 계속 걸을 때 라인에 닿기까지 남은 시간 (초). 이미 넘었으면 0, 라인 쪽으로 걷는 것이 뚜렷하지 않으면 None."""
        if y >= 0:
            return 0.0
        return -y / vy if self._closing(vy, vy_std) else None

    def _move_probs(self, track):
        """다음 1초의 움직임별 가능성 {움직임: 0~1}, 합은 1.

        서 있을 때와 여러 방향으로 걸을 때의 속도 중 무엇이 추정 속도에 가까운지 비교한다.
        """
        _, _, vx, vy = map(float, track.quick.x)
        var_x, var_y = float(track.quick.P[2, 2]), float(track.quick.P[3, 3])
        still = self.p["MOVE_STILL"]
        share = (1 - still) / len(self.walks)
        cases = [(0.0, 0.0, "still", still)] + [(*walk, share) for walk in self.walks]
        errors = [((vx - a) ** 2 / var_x + (vy - b) ** 2 / var_y) / 2 for a, b, _, _ in cases]
        best = min(errors)          # 아주 빠른 사람도 0으로 나누지 않게 가장 가까운 것을 기준으로 한다
        fits = [prior * math.exp(best - e) for (_, _, _, prior), e in zip(cases, errors)]
        total, out = sum(fits), dict.fromkeys(messages.MOVES, 0.0)
        for (_, _, move, _), fit in zip(cases, fits):
            out[move] += fit / total
        return {move: min(1.0, p) for move, p in out.items()}      # 계산 오차로 1을 넘지 않게

    def _enter_prob(self, track, y, vy, t):
        """지금처럼 걸을 때 FORECAST_TIME 뒤에 차단 구간 안에 있을 가능성 (0~1).

        순서를 비교하는 값이다. 멈추거나 돌아서는 사람을 모르므로 실제 비율보다 크게 나온다.
        """
        if track.zone == "block":
            return 1.0
        later = self.p["FORECAST_TIME"]
        z = (y + vy * later + self.zone_block) / track.kf.y_std_at(t + later)
        return 0.5 * (1 + math.erf(z / math.sqrt(2)))

    def _hold_beside(self, pose, t):
        """우측 초음파가 잰 사람의 위치를 고친다. 예상 위치가 센서에 가장 가까운 한 명으로 본다."""
        beside = [k for k in self.tracks if self._beside_robot(k, pose, t)]
        if not beside:
            return
        spot = self._to_track((self.sensor_x, self.sensor_y - self.ultrasonic["right"]), pose)
        track = min(beside, key=lambda k: math.dist(self._state_at(k, t)[:2], spot))
        track.last_held = t
        if not self._visible(track, t):
            track.kf.hold(t, spot)
            track.quick.hold(t, spot)
            self._confirm(track)

    def _beside_robot(self, track, pose, t):
        """우측 초음파가 물체를 재고, 작업자의 예상 위치도 로봇 오른쪽 옆인지."""
        us, limit = self.ultrasonic, self.p["ULTRASONIC_BLOCK"]
        if us is None or us["right"] is None or self._stale(us, t):
            return False
        if t - track.last_held <= self.max_age:     # 이미 확인한 사람은 조금 멀어져도 유지
            limit += self.p["ZONE_HYSTERESIS"]
        x, y = self._to_robot(self._state_at(track, t)[:2], pose)
        return (us["right"] <= limit and abs(x) <= self.half_length
                and 0 < -y <= -self.sensor_y + limit + self.p["MATCH_DIST"])

    # ---------- 추적 목록 ----------
    def _match(self, points):
        """가까운 순서로 짝짓는다. [(track, 측정)], 짝이 없는 측정 목록.

        MATCH_DIST보다 멀어도, 예측과 측정의 오차로 설명되는 거리면 MATCH_MAX까지 같은 사람으로 본다.
        오래 안 보인 추적은 넓게 잡히므로, 지금 보이는 추적이 먼저 고른다.
        """
        near = []
        for i, track in enumerate(self.tracks):
            hidden = not self._visible(track, track.kf.t)
            for j, (x, y, noise) in enumerate(points):
                d = math.hypot(track.kf.x[0] - x, track.kf.x[1] - y)
                if d <= self.p["MATCH_DIST"] or (
                        d <= self.p["MATCH_MAX"] and track.kf.gate(x, y, noise) <= self.p["GATE_CHI2"]):
                    near.append((hidden, d, i, j))
        pairs, used_i, used_j = [], set(), set()
        for _, _, i, j in sorted(near):
            if i not in used_i and j not in used_j:
                used_i.add(i)
                used_j.add(j)
                pairs.append((self.tracks[i], points[j]))
        return pairs, [p for j, p in enumerate(points) if j not in used_j]

    def _add(self, x, y, noise, t):
        kf = ConstantVelocityKalman(x, y, t, self.p["POS_NOISE"], self.p["ACCEL_NOISE"], self.p["INIT_SPEED_STD"], noise)
        quick = ConstantVelocityKalman(x, y, t, self.p["POS_NOISE"], self.p["MOVE_ACCEL_NOISE"],
                                       self.p["INIT_SPEED_STD"], noise)
        self.tracks.append(Track(self.next_id, kf, quick, t, t))
        self.next_id += 1

    def _prune(self, t):
        """사각지대나 다른 것 뒤에서는 PREDICT_MAX, 보여야 하는 곳에서는 LOST_KEEP까지만 남긴다.

        몇 번 탐지되지 않은 것은 잘못 찾은 것일 수 있어, 가려져도 기다리지 않고 LOST_MAX까지만 남긴다.

        보여야 하는 곳에서 안 보인 시간은 두 카메라가 모두 찍은 때까지만 센다. 탐지가 느려 새 사진이 없는 동안은
        사라졌는지 알 수 없다.

        우측 초음파로 확인된 동안은 탐지된 것과 같이 센다.
        """
        pose, looked = self._pose_at(t), min(t, *self.camera_t.values())
        keep = []
        for track in self.tracks:
            sure = track.hits >= self.p["KEEP_HITS"]
            if pose and (self._in_blind_spot(*self._to_robot(self._state_at(track, t)[:2], pose))
                         or sure and self._occluded(track, pose, t)):
                track.last_expected = max(track.last_expected, t)
            if (t - max(track.last_seen, track.last_held) <= self.p["PREDICT_MAX"]
                    and looked - max(track.last_expected, track.last_held) <= self.p["LOST_KEEP" if sure else "LOST_MAX"]):
                keep.append(track)
        self.tracks = keep
