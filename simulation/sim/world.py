"""시뮬레이터의 세계: 로봇·작업자·차량의 참 위치와 센서 계산. 통신과 화면은 모른다.

위치는 트랙 좌표(원점 = 차량 진입쪽 끝, 가운데 라인의 중앙, x = 차량 진행방향, y = 1차로 쪽)이다.
"""
import math
from dataclasses import dataclass

import messages


@dataclass
class Worker:
    x: float
    y: float
    heading: float = 0.0    # 바라보는 방향 (화면용)
    walked: float = 0.0     # 걸은 거리 (화면의 걸음걸이용)
    held: bool = False      # 마우스로 끄는 중
    look: int = 0           # 몇 번째 사진인가 (화면용)


@dataclass
class Vehicle:
    x: float                # 앞 범퍼
    y: float                # 폭의 가운데
    length: float
    width: float
    speed: float
    on: bool = False        # 트랙에 나와 있는가
    moving: bool = False
    held: bool = False      # 마우스로 끄는 중

    @property
    def box(self):
        """(x 최소, x 최대, y 최소, y 최대)."""
        return self.x - self.length, self.x, self.y - self.width / 2, self.y + self.width / 2


def line_strips(cfg):
    """바닥에 붙은 라인들의 (y 최소, y 최대). 폼보드마다 긴 변 양쪽에 하나씩 있다."""
    a, w, board = cfg["LINE_INSET"], cfg["LINE_WIDTH"], cfg["BOARD_WIDTH"]
    strips = []
    for low in (-board, 0.0):
        strips += [(low + a, low + a + w), (low + board - a - w, low + board - a)]
    return strips


def ray_circle(ox, oy, dx, dy, cx, cy, r):
    """광선이 원에 처음 닿는 거리. 안 닿으면 None, 안에서 시작하면 0."""
    fx, fy = ox - cx, oy - cy
    c = fx * fx + fy * fy - r * r
    if c <= 0:
        return 0.0
    b = fx * dx + fy * dy
    disc = b * b - c
    if b >= 0 or disc < 0:
        return None
    return -b - math.sqrt(disc)


def ray_box(o, d, box):
    """광선이 축에 나란한 상자에 처음 닿는 거리. box = (축 1 최소, 최대, 축 2 최소, 최대, ...). 안 닿으면 None."""
    near, far = 0.0, math.inf
    for p, v, low, high in zip(o, d, box[::2], box[1::2]):
        if abs(v) < 1e-12:
            if not low <= p <= high:
                return None
            continue
        a, b = sorted(((low - p) / v, (high - p) / v))
        near, far = max(near, a), min(far, b)
    return near if near <= far else None


def visible_fractions(things):
    """things = [(방향, 방향 폭의 절반, 거리)]. 각각 더 가까운 것들에 가려지지 않고 남은 폭의 비율(0~1).

    카메라가 사람보다 낮아 앞사람이 위아래로는 모두 가리므로 좌우 폭만 본다.
    """
    out = []
    for i, (a, half, d) in enumerate(things):
        low, high = a - half, a + half
        covers = sorted((max(low, b - h), min(high, b + h)) for j, (b, h, e) in enumerate(things)
                        if (e, j) < (d, i) and b - h < high and b + h > low)
        shown, at = 0.0, low
        for c1, c2 in covers:
            shown += max(0.0, c1 - at)
            at = max(at, c2)
        out.append((shown + max(0.0, high - at)) / (high - low))
    return out


class World:
    BEAM_RAYS = 9   # 초음파 빔을 나눠 쏘는 광선 수

    def __init__(self, cfg):
        self.cfg = cfg
        s = cfg["SIM"]
        self.home_robot()
        self.workers = [Worker(*p, look=i) for i, p in enumerate(s["WORKERS"])]
        v = s["VEHICLE"]
        self.vehicle = Vehicle(v["START_X"], v["LANE_Y"], v["LENGTH"], v["WIDTH"], v["SPEED"])
        self.cameras = {   # 이름: (로봇 좌표 x, 보는 방향, 화각 절반)
            "front": (cfg["FRONT_CAM_X"], 1, math.radians(cfg["FRONT_FOV_DEG"]) / 2),
            "rear": (cfg["REAR_CAM_X"], -1, math.radians(cfg["REAR_FOV_DEG"]) / 2),
        }

    # ---- 좌표 변환 ----
    def to_robot(self, x, y):
        dx, dy = x - self.x, y - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return dx * c + dy * s, -dx * s + dy * c

    def to_track(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + x * c - y * s, self.y + x * s + y * c

    # ---- 이동 ----
    def home_robot(self):
        """로봇을 시작 위치에 놓는다."""
        self.place_robot(float(self.cfg["START_X"]), -(self.cfg["LINE_MARGIN"] + self.cfg["ROBOT_WIDTH"] / 2), 0.0)

    def place_robot(self, x, y, yaw):
        """로봇을 이 자리에 놓는다. 이동량(moved)은 여기부터 다시 잰다."""
        self.x, self.y, self.yaw, self.turned = x, y, yaw, 0.0
        self.home = x, y, yaw

    def moved(self):
        """놓은 자리에서 움직인 (앞 m, 왼쪽 m, 반시계 rad). 한 바퀴를 넘겨도 계속 더한다."""
        dx, dy, c, s = self.x - self.home[0], self.y - self.home[1], math.cos(self.home[2]), math.sin(self.home[2])
        return dx * c + dy * s, dy * c - dx * s, self.turned

    def move_robot(self, vx, vy, wz, dt):
        mid = self.yaw + wz * dt / 2
        c, s = math.cos(mid), math.sin(mid)
        self.x += (vx * c - vy * s) * dt
        self.y += (vx * s + vy * c) * dt
        yaw = self.yaw + wz * dt
        self.turned += wz * dt
        self.yaw = math.atan2(math.sin(yaw), math.cos(yaw))

    def drive_vehicle(self):
        """차량 출발. 달리는 중이면 멈추고, 멈춰 있으면 다시 달린다."""
        v, s = self.vehicle, self.cfg["SIM"]["VEHICLE"]
        if not v.on:
            v.on, v.x, v.y = True, s["START_X"], s["LANE_Y"]
        v.moving = not v.moving

    def move_vehicle(self, dt):
        v = self.vehicle
        if v.on and v.moving and not v.held:
            v.x += v.speed * dt
            if v.box[0] > self.cfg["TRACK_LENGTH"]:     # 다 지나가면 치운다
                v.on = v.moving = False

    def vehicle_ttc(self):
        """차량 앞 범퍼가 로봇 뒤 끝에 닿기까지의 참 시간. 다가오지 않거나 이미 지났으면 None."""
        v = self.vehicle
        gap = self.x - self.cfg["ROBOT_LENGTH"] / 2 - v.x
        return gap / v.speed if v.on and v.moving and not v.held and v.speed > 0 and gap >= 0 else None

    # ---- 센서 ----
    def in_view(self, camera, rx, ry):
        """로봇 좌표 (rx, ry)가 카메라 화각 안인가."""
        cam_x, sign, half = self.cameras[camera]
        ahead = (rx - cam_x) * sign
        return ahead > 0 and math.atan2(abs(ry), ahead) <= half

    def visible_workers(self, camera):
        """카메라에 보이는(화각 안이고 가려지지 않은) 작업자의 로봇 좌표 [(x, y), ...]."""
        least = self.cfg["SIM"]["MIN_VISIBLE"]
        return [self.to_robot(w.x, w.y) for w, f in zip(self.workers, self.sight(camera))
                if f is not None and f >= least]

    def vehicle_face(self, camera):
        """카메라에 가까운 쪽 면의 가운데가 보이면 그 로봇 좌표, 아니면 None."""
        v = self.vehicle
        if not v.on:
            return None
        shown = self._shown(camera)[-1]
        p = self.to_robot(v.box[1 if camera == "rear" else 0], v.y)
        return p if self.in_view(camera, *p) and shown >= self.cfg["SIM"]["MIN_VISIBLE"] else None

    def sight(self, camera):
        """작업자마다 카메라에 보이는 폭의 비율. 화각 밖이면 None."""
        return [f if self.in_view(camera, *self.to_robot(w.x, w.y)) else None
                for w, f in zip(self.workers, self._shown(camera))]

    def _shown(self, camera):
        """작업자들과 (나와 있으면) 차량이 서로 가려지고 남은 폭의 비율. 차량이 마지막이다."""
        cam_x, sign, _ = self.cameras[camera]
        r = self.cfg["SIM"]["WORKER_RADIUS"]
        spots = [self.to_robot(w.x, w.y) for w in self.workers]
        if self.cfg["SIM"]["OCCLUSION"]:
            things = []     # 화각 밖에 선 사람도 몸 일부가 화각 안을 가릴 수 있어 모두 넣는다
            for x, y in spots:
                ahead = (x - cam_x) * sign
                d = math.hypot(ahead, y)
                things.append((math.atan2(y, ahead), math.asin(min(1.0, r / max(d, 1e-9))), d))
            if self.vehicle.on:
                things.append(self._vehicle_span(cam_x, sign))
            return visible_fractions(things)
        return [1.0] * (len(spots) + self.vehicle.on)

    def _vehicle_span(self, cam_x, sign):
        """카메라에서 본 차량의 (방향, 방향 폭의 절반, 가장 가까운 곳까지의 거리)."""
        x1, x2, y1, y2 = self.vehicle.box
        corners = [self.to_robot(x, y) for x in (x1, x2) for y in (y1, y2)]
        angles = [math.atan2(y, (x - cam_x) * sign) for x, y in corners]
        if max(angles) - min(angles) > math.pi:     # 카메라 바로 뒤에 걸쳐 있으면 화각 밖이다
            angles = [a % math.tau for a in angles]
        cx, cy = self.to_track(cam_x, 0)
        d = math.hypot(cx - min(x2, max(x1, cx)), cy - min(y2, max(y1, cy)))
        return (max(angles) + min(angles)) / 2, max(1e-6, (max(angles) - min(angles)) / 2), d

    def worker_marks(self):
        """화면 표시용: 작업자마다 "seen"(보임), "hidden"(화각 안이지만 가려짐), "out"(화각 밖)."""
        least, marks = self.cfg["SIM"]["MIN_VISIBLE"], []
        for shown in zip(*(self.sight(c) for c in self.cameras)):
            inside = [f for f in shown if f is not None]
            marks.append("out" if not inside else "seen" if max(inside) >= least else "hidden")
        return marks

    def detections(self, camera, t):
        conf = self.cfg["SIM"]["DETECT_CONF"]
        found = [("person", p) for p in self.visible_workers(camera)]
        car = self.vehicle_face(camera)
        if car:
            found.append(("car", car))
        return messages.make_detections(
            camera, [messages.make_object(cls, conf, [0, 0, 0, 0], p) for cls, p in found], t)

    def line_state(self, direction, t):
        camera = "front" if direction == "forward" else "rear"
        cam_x, sign, _ = self.cameras[camera]
        rx = cam_x + sign * self.cfg["SIM"]["LINE_LOOKAHEAD"]
        c = math.cos(self.yaw)
        if c > 1e-6:
            # 라인(트랙 y = 0) 위에서 로봇 좌표 x가 rx인 점
            ry = (-self.y - rx * math.sin(self.yaw)) / c
            if self.in_view(camera, rx, ry):
                offset = -(self.y + self.cfg["ROBOT_WIDTH"] / 2 * c)
                return messages.make_line_state(True, camera, offset, self.yaw, t)
        return messages.make_line_state(False, camera, None, None, t)

    def _range(self, rx, ry, angle):
        """로봇 좌표 (rx, ry)에서 angle 방향 빔에 걸린 가장 가까운 물체 거리."""
        s = self.cfg["SIM"]
        ox, oy = self.to_track(rx, ry)
        half = math.radians(s["ULTRASONIC_BEAM_DEG"]) / 2
        hits = []
        for i in range(self.BEAM_RAYS):
            a = self.yaw + angle - half + 2 * half * i / (self.BEAM_RAYS - 1)
            dx, dy = math.cos(a), math.sin(a)
            hits += [ray_circle(ox, oy, dx, dy, w.x, w.y, s["WORKER_RADIUS"]) for w in self.workers]
            if self.vehicle.on:
                hits.append(ray_box((ox, oy), (dx, dy), self.vehicle.box))
        d = min((h for h in hits if h is not None), default=None)
        if d is None or not s["ULTRASONIC_MIN"] <= d <= s["ULTRASONIC_MAX"]:
            return None
        return d

    def ultrasonic(self, t):
        return messages.make_ultrasonic(
            self._range(self.cfg["FRONT_US_X"], 0, 0),
            self._range(self.cfg["RIGHT_US_X"], self.cfg["RIGHT_US_Y"], -math.pi / 2), t)

    def odom(self, t):
        return messages.make_odom(self.x, self.y, self.yaw, t)
