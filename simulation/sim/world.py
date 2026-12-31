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
    speed: float            # 앞이 비었을 때 달리는 속도
    now: float = 0.0        # 지금 속도
    held: bool = False      # 마우스로 끄는 중

    @property
    def box(self):
        """(x 최소, x 최대, y 최소, y 최대)."""
        return self.x - self.length, self.x, self.y - self.width / 2, self.y + self.width / 2


@dataclass
class Cone:
    x: float
    y: float
    held: bool = False      # 마우스로 끄는 중


def cone_radius(cfg, z):
    """높이 z에서 라바콘의 반지름. 꼭대기보다 높으면 0."""
    c = cfg["SIM"]["CONE"]
    if z > c["HEIGHT"]:
        return 0.0
    if z <= c["BASE_THICKNESS"]:
        return c["BASE"] / 2
    k = (z - c["BASE_THICKNESS"]) / (c["HEIGHT"] - c["BASE_THICKNESS"])
    return (c["BOTTOM_DIAMETER"] + (c["TOP_DIAMETER"] - c["BOTTOM_DIAMETER"]) * k) / 2


def line_strips(cfg):
    """바닥에 붙은 라인들의 (y 최소, y 최대). 폼보드마다 긴 변 양쪽에 하나씩 있다."""
    a, w, board = cfg["LINE_INSET"], cfg["LINE_WIDTH"], cfg["BOARD_WIDTH"]
    strips = []
    for low in (-board, 0.0):
        strips += [(low + a, low + a + w), (low + board - a - w, low + board - a)]
    return strips


def lane_flip(cfg):
    """2차로에서 작업할 때의 트랙 y에 곱하는 부호. 1차로에서 작업하면 추적 라인(y = 0)을 기준으로 좌우를 뒤집는다."""
    if cfg["WORK_LANE"] not in (1, 2):
        raise RuntimeError(f"config.yaml의 WORK_LANE은 1이나 2여야 합니다: {cfg['WORK_LANE']!r}")
    return 1 if cfg["WORK_LANE"] == 2 else -1


def work_strip(cfg):
    """로봇이 작업하는 차로의 라인 안쪽 (y 최소, y 최대)."""
    strips = line_strips(cfg)
    low, high = strips[0][1], strips[1][0]
    return (low, high) if lane_flip(cfg) == 1 else (-high, -low)


def worker_box(cfg, w):
    """작업자 모형(종이 상자)이 바닥을 차지하는 범위 (x 최소, x 최대, y 최소, y 최대). 사진 면이 늘 도로 방향을 본다."""
    b = cfg["SIM"]["WORKER_BOX"]
    return w.x - b["DEPTH"] / 2, w.x + b["DEPTH"] / 2, w.y - b["WIDTH"] / 2, w.y + b["WIDTH"] / 2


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
        self.cfg, self.flip = cfg, lane_flip(cfg)
        s = cfg["SIM"]
        self.home_robot()
        self.workers = self.first_workers()
        self.vehicles = []      # 트랙에 나와 있는 차량. sim/traffic.py가 움직인다
        self.cones = []         # 바닥에 놓은 라바콘. sim/cones.py가 놓고 뺀다
        self.cameras = {   # 이름: (로봇 좌표 x, 보는 방향, 화각 절반)
            "front": (cfg["FRONT_CAM_X"], 1, math.radians(cfg["FRONT_FOV_DEG"]) / 2),
            "rear": (cfg["REAR_CAM_X"], -1, math.radians(cfg["REAR_FOV_DEG"]) / 2),
        }

        self.mount = s["CAMERA_MOUNT"]
        self.home_pan, self.home_tilt = math.radians(cfg["FRONT_CAM_YAW_DEG"]), math.radians(cfg["FRONT_CAM_PITCH_DEG"])
        roll = math.radians(cfg.get("FRONT_CAM_ROLL_DEG", 0))
        self.roll = math.cos(roll), math.sin(roll)      # 전방 카메라가 옆으로 기운 각도
        self.pan, self.tilt = self.goal = self.home_pan, self.home_tilt     # 전방 카메라가 보는 각도 (rad). 왼쪽 +, 위 +

    def first_workers(self):
        """config.yaml의 WORKERS 자리에 선 작업자들."""
        return [Worker(x, self.flip * y, look=i) for i, (x, y) in enumerate(self.cfg["SIM"]["WORKERS"])]

    # ---- 전방 카메라 받침 ----
    def turn_camera(self, pan=None, tilt=None):
        """돌릴 목표 각도(rad). None이면 그대로 둔다. 받침이 도는 범위를 넘지 않는다."""
        limits = [[math.radians(v) for v in self.mount[k]] for k in ("PAN_DEG", "TILT_DEG")]
        limits[0] = [self.home_pan + v for v in limits[0]]
        self.goal = tuple(old if new is None else min(hi, max(lo, new))
                          for new, old, (lo, hi) in zip((pan, tilt), self.goal, limits))

    def home_camera(self):
        self.goal = self.home_pan, self.home_tilt

    def set_servo(self, number, angle):
        """Ctrl_Servo의 각도(0~180). PAN_HOME, TILT_HOME이 처음 각도다. 다른 번호는 카메라와 관계없다."""
        m = self.mount
        if number == m["PAN_SERVO"]:
            self.turn_camera(pan=self.home_pan + math.radians(angle - m["PAN_HOME"]) * m["PAN_SIGN"])
        elif number == m["TILT_SERVO"]:
            self.turn_camera(tilt=self.home_tilt + math.radians(angle - m["TILT_HOME"]) * m["TILT_SIGN"])

    def move_camera(self, dt):
        most = math.radians(self.mount["SPEED_DEG"]) * dt
        self.pan, self.tilt = (now + min(most, max(-most, to - now)) for now, to in zip((self.pan, self.tilt), self.goal))

    @property
    def camera_turned(self):
        """거리 계산에 쓰는 config.yaml의 각도에서 벗어났는가."""
        return max(abs(self.pan - self.home_pan), abs(self.tilt - self.home_tilt)) > math.radians(0.5)

    def camera_pose(self, name):
        """카메라의 로봇 좌표 (x, y, z), 보는 방향, 위로 든 각도."""
        c = self.cfg
        x, z = c[name.upper() + "_CAM_X"], c[name.upper() + "_CAM_Z"]
        if name == "rear":
            return x, 0.0, z, math.pi + math.radians(c.get("REAR_CAM_YAW_DEG", 0)), math.radians(c["REAR_CAM_PITCH_DEG"])
        # 처음 각도일 때 렌즈가 도면의 위치(x, 0)에 오게, 처음 각도에서 돈 만큼만 렌즈가 움직인다
        arm, side, up = x - self.mount["PIVOT_X"], self.pan - self.home_pan, self.tilt - self.home_tilt
        out = arm * math.cos(up)
        return (self.mount["PIVOT_X"] + out * math.cos(side), out * math.sin(side),
                z + arm * math.sin(up), self.pan, self.tilt)

    def _from_camera(self, name, rx, ry):
        """로봇 좌표를 카메라에서 본 (앞, 왼쪽)으로. 기울기는 넣지 않는다."""
        x, y, _, heading, _ = self.camera_pose(name)
        c, s = math.cos(heading), math.sin(heading)
        return (rx - x) * c + (ry - y) * s, (ry - y) * c - (rx - x) * s

    def camera_footprint(self, far):
        """전방 카메라 영상에 보이는 바닥의 꼭짓점들 (로봇 좌표). 먼 쪽은 far m에서 자른다. 바닥이 안 보이면 빈 목록."""
        x, y, z, heading, tilt = self.camera_pose("front")
        c, s = math.cos(tilt), math.sin(tilt)
        wide = math.tan(self.cameras["front"][2])
        rc, rs = self.roll
        # 영상 네 귀퉁이의 (오른쪽, 위)를 기울지 않은 카메라 기준으로. 왼쪽 아래부터 시계 반대 방향
        corners = [(a * rc - b * rs, a * rs + b * rc) for a, b in
                   ((-wide, -wide * 3 / 4), (wide, -wide * 3 / 4), (wide, wide * 3 / 4), (-wide, wide * 3 / 4))]
        high = (-z / far - s) / c if c > 1e-6 else math.inf        # 이보다 위는 far보다 멀거나 하늘이다
        shape = []
        for (a1, b1), (a2, b2) in zip(corners, corners[1:] + corners[:1]):
            if b1 <= high:
                shape.append((a1, b1))
            if (b1 <= high) != (b2 <= high):
                shape.append((a1 + (a2 - a1) * (high - b1) / (b2 - b1), high))
        out = []
        for a, v in shape:
            k = z / -(s + v * c)
            ahead, left = k * (c - v * s), -k * a
            out.append((x + ahead * math.cos(heading) - left * math.sin(heading),
                        y + ahead * math.sin(heading) + left * math.cos(heading)))
        return out

    # ---- 좌표 변환 ----
    def to_robot(self, x, y):
        dx, dy = x - self.x, y - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return dx * c + dy * s, -dx * s + dy * c

    def to_track(self, x, y, pose=None):
        """로봇 좌표를 트랙 좌표로. pose = 그때의 로봇 (x, y, yaw). 없으면 지금 위치."""
        px, py, yaw = pose or (self.x, self.y, self.yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        return px + x * c - y * s, py + x * s + y * c

    # ---- 이동 ----
    def home_robot(self):
        """로봇을 시작 위치에 놓는다."""
        y = -(self.cfg["LINE_MARGIN"] + self.cfg["ROBOT_WIDTH"] / 2)
        self.place_robot(float(self.cfg["START_X"]), self.flip * y, 0.0)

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

    def vehicle_ttc(self):
        """가장 먼저 닿을 차량의 앞 범퍼가 로봇 뒤 끝에 오기까지의 참 시간. 다가오는 차가 없으면 None."""
        rear = self.x - self.cfg["ROBOT_LENGTH"] / 2
        return min(((rear - v.x) / v.now for v in self.vehicles if v.now > 0 and v.x <= rear), default=None)

    # ---- 센서 ----
    def in_view(self, camera, rx, ry):
        """로봇 좌표 (rx, ry)의 바닥이 카메라 화각 안인가. 고정된 후방 카메라는 좌우만 본다."""
        half = self.cameras[camera][2]
        ahead, left = self._from_camera(camera, rx, ry)
        if camera == "front":
            _, _, z, _, tilt = self.camera_pose(camera)
            c, s = math.cos(tilt), math.sin(tilt)
            ahead, up = ahead * c - z * s, -ahead * s - z * c
            c, s = self.roll
            left, up = left * c - up * s, up * c + left * s      # 옆으로 기운 영상의 왼쪽과 위
            if abs(up) > ahead * math.tan(half) * 3 / 4:
                return False
        return ahead > 0 and math.atan2(abs(left), ahead) <= half

    def visible_workers(self, camera):
        """카메라에 보이는(화각 안이고 가려지지 않은) 작업자의 로봇 좌표 [(x, y), ...]. 카메라 쪽 사진 면의 가운데다."""
        least, cx = self.cfg["SIM"]["MIN_VISIBLE"], self.to_track(*self.camera_pose(camera)[:2])[0]
        boxes = [worker_box(self.cfg, w) for w in self.workers]
        return [self.to_robot(min(b[1], max(b[0], cx)), w.y) for w, b, f in zip(self.workers, boxes, self.sight(camera))
                if f is not None and f >= least]

    def vehicle_faces(self, camera):
        """차량마다 카메라에 가까운 쪽 면의 가운데(로봇 좌표). 화각 밖이거나 가려진 차는 뺀다."""
        shown = self._shown(camera)[len(self.workers):]
        faces = [self.to_robot(v.box[1 if camera == "rear" else 0], v.y) for v in self.vehicles]
        return [p for p, f in zip(faces, shown) if self.in_view(camera, *p) and f >= self.cfg["SIM"]["MIN_VISIBLE"]]

    def sight(self, camera):
        """작업자마다 카메라에 보이는 폭의 비율. 화각 밖이면 None."""
        return [f if self.in_view(camera, *self.to_robot(w.x, w.y)) else None
                for w, f in zip(self.workers, self._shown(camera))]

    def _shown(self, camera):
        """작업자들, 그다음 차량들이 서로 가려지고 남은 폭의 비율."""
        # 화각 밖에 선 사람도 몸 일부가 화각 안을 가릴 수 있어 모두 넣는다
        boxes = [worker_box(self.cfg, w) for w in self.workers] + [v.box for v in self.vehicles]
        if self.cfg["SIM"]["OCCLUSION"]:
            return visible_fractions([self._span(camera, b) for b in boxes])
        return [1.0] * len(boxes)

    def _span(self, camera, box):
        """카메라에서 본 상자(작업자, 차량)의 (방향, 방향 폭의 절반, 가장 가까운 곳까지의 거리)."""
        x1, x2, y1, y2 = box
        corners = [self.to_robot(x, y) for x in (x1, x2) for y in (y1, y2)]
        angles = [math.atan2(*self._from_camera(camera, x, y)[::-1]) for x, y in corners]
        if max(angles) - min(angles) > math.pi:     # 카메라 바로 뒤에 걸쳐 있으면 화각 밖이다
            angles = [a % math.tau for a in angles]
        cx, cy = self.to_track(*self.camera_pose(camera)[:2])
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
        found += [("car", p) for p in self.vehicle_faces(camera)]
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

    def _range(self, rx, ry, angle, z):
        """로봇 좌표 (rx, ry), 높이 z에서 angle 방향 빔에 걸린 가장 가까운 물체 거리."""
        s = self.cfg["SIM"]
        ox, oy = self.to_track(rx, ry)
        half = math.radians(s["ULTRASONIC_BEAM_DEG"]) / 2
        hits, thick = [], cone_radius(self.cfg, z)
        for i in range(self.BEAM_RAYS):
            a = self.yaw + angle - half + 2 * half * i / (self.BEAM_RAYS - 1)
            dx, dy = math.cos(a), math.sin(a)
            hits += [ray_box((ox, oy), (dx, dy), worker_box(self.cfg, w)) for w in self.workers]
            hits += [ray_box((ox, oy), (dx, dy), v.box) for v in self.vehicles]
            if thick:
                hits += [ray_circle(ox, oy, dx, dy, o.x, o.y, thick) for o in self.cones]
        d = min((h for h in hits if h is not None), default=None)
        if d is None or not s["ULTRASONIC_MIN"] <= d <= s["ULTRASONIC_MAX"]:
            return None
        return d

    def ultrasonic(self, t):
        return messages.make_ultrasonic(
            self._range(self.cfg["FRONT_US_X"], 0, 0, self.cfg["FRONT_US_Z"]),
            self._range(self.cfg["RIGHT_US_X"], self.cfg["RIGHT_US_Y"], -math.pi / 2, self.cfg["RIGHT_US_Z"]), t)

    def odom(self, t):
        return messages.make_odom(self.x, self.y, self.yaw, t)
