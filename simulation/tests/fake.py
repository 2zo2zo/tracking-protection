"""시뮬레이터 없이 core를 시험하기 위한 가짜 메시지.

경로는 시각(초)을 받아 트랙 좌표 (x, y)를 돌려주는 함수다.
"""
import functools
import math
import random

import messages
from config import load_config
from detector.ground import Ground

IMAGE_W, IMAGE_H = 640, 480
WORKER_HEIGHT = 0.294       # 축소 작업자 (남)
VEHICLE_HEIGHT = 0.25       # 축소 승용차
VEHICLE_WIDTH, VEHICLE_LENGTH = 0.30, 0.76
CAMERA_HZ, ODOM_HZ, ULTRASONIC_HZ, STATE_HZ = 15, 30, 20, 10

WORKER_TRACKER = {"HZ": 15, "MATCH_DIST": 0.15, "PREDICT_MAX": 5.0, "LOST_MAX": 0.5, "VISIBLE_AGE": 0.3,
                  "PERSON_MAX_HEIGHT": 0.45, "POS_NOISE": 0.02, "ACCEL_NOISE": 0.2, "INIT_SPEED_STD": 0.3,
                  "IMAGE_WIDTH": 640, "ZONE_HYSTERESIS": 0.03, "APPROACH_SPEED_MIN": 0.05,
                  "APPROACH_SPEED_SIGMA": 2.0, "ULTRASONIC_BLOCK": 0.15,
                  "POS_NOISE_FORWARD": [0.05, 0.06], "POS_NOISE_SIDE": [0.03, 0.02], "GATE_CHI2": 13.8,
                  "MATCH_MAX": 0.45, "FEET_EDGE": 2, "FORECAST_TIME": 1.0,
    "MOVE_ACCEL_NOISE": 0.5, "MOVE_SPEEDS": [0.08, 0.14, 0.20], "MOVE_STILL": 0.2}
# 판단만 보는 시험은 카메라 값이 바뀌어도 장면이 그대로 보이게, 넓고 똑바른 전방 카메라를 쓴다
WIDE_CAMERA = {"FRONT_FOV_DEG": 120, "FRONT_CAM_Z": 0.1025, "FRONT_CAM_PITCH_DEG": 0, "FRONT_CAM_YAW_DEG": 0,
               "FRONT_CAM_ROLL_DEG": 0}


VEHICLE_RISK = {"HZ": 15, "AVG_FRAMES": 10, "HOLD": 0.5, "MATCH_DIST": 0.20, "LOST_MAX": 0.5, "PREDICT_MAX": 3.0,
                "CLOSING_SPEED_MIN": 0.03}


def vehicle_config(**changes):
    """config.yaml에 VEHICLE_RISK가 추가되면 그 값이 위 값보다 우선한다."""
    cfg = load_config()
    cfg["VEHICLE_RISK"] = {**VEHICLE_RISK, **cfg.get("VEHICLE_RISK", {}), **changes}
    return cfg


def tracker_config(real_camera=False, **changes):
    """config.yaml에 WORKER_TRACKER가 추가되면 그 값이 위 값보다 우선한다. real_camera면 카메라도 config.yaml대로."""
    cfg = load_config()
    cfg["WORK_LANE"] = 2        # 장면이 모두 2차로 기준이다. 1차로는 mirrored로 뒤집어 시험한다
    if not real_camera:
        cfg.update(WIDE_CAMERA)
    cfg["WORKER_TRACKER"] = {**WORKER_TRACKER, **cfg.get("WORKER_TRACKER", {}), **changes}
    return cfg


def mirrored(cfg):
    """같은 장면을 라인을 기준으로 좌우를 뒤집어 1차로에서 보는 설정. 카메라가 틀어진 방향도 뒤집는다."""
    return {**cfg, "WORK_LANE": 1, **{k: -cfg.get(k, 0) for k in (
        "FRONT_CAM_YAW_DEG", "REAR_CAM_YAW_DEG", "FRONT_CAM_ROLL_DEG", "REAR_CAM_ROLL_DEG")}}


def mirror(channel, msg, cfg):
    """2차로 장면의 메시지를 1차로에서 받을 메시지로 바꾼다. 초음파는 센서가 오른쪽에만 있어 그대로 둔다."""
    if channel == "odom":
        return {**msg, "y": -msg["y"], "yaw": -msg["yaw"]}
    if channel == "line_state" and msg["valid"]:
        width = cfg["ROBOT_WIDTH"] * math.cos(msg["angle"])
        return {**msg, "offset": -msg["offset"] - width, "angle": -msg["angle"]}
    if channel == "detections":
        return {**msg, "objects": [{**o, "ground": [o["ground"][0], -o["ground"][1]],
                                    "bbox": [IMAGE_W - o["bbox"][2], o["bbox"][1], IMAGE_W - o["bbox"][0], o["bbox"][3]]}
                                   for o in msg["objects"]]}
    return msg


def line(start, velocity):
    """start에서 일정한 속도로 걷는 경로."""
    return lambda t: (start[0] + velocity[0] * t, start[1] + velocity[1] * t)


def walk_then_stop(start, end, speed):
    """start에서 end까지 걸어가 멈추는 경로."""
    length = math.dist(start, end)

    def path(t):
        k = min(1.0, speed * t / length)
        return start[0] + k * (end[0] - start[0]), start[1] + k * (end[1] - start[1])
    return path


def _at(x):
    return lambda t: (x, -0.123)        # 라인과 LINE_MARGIN(0.04m)만큼 떨어진 로봇


# 이름: (설명, events에 넘길 값)
SCENARIOS = {
    "approach": ("한 명이 라인으로 걸어와 0.15m 앞에 멈춘다", dict(
        paths=[walk_then_stop((1.4, -0.55), (1.4, -0.15), 0.08)], duration=7, robot=_at(0.9))),
    "crossing": ("두 명이 0.2m 간격으로 엇갈려 지나간다", dict(
        paths=[line((0.7, -0.2), (0.2, 0)), line((1.7, -0.4), (-0.2, 0))], duration=5, robot=_at(0.3))),
    "blind_zone": ("한 명이 로봇 옆 사각지대를 전방에서 후방으로 지나간다", dict(
        paths=[line((1.7, -0.323), (-0.3, 0))], duration=5, robot=_at(0.9))),
    "ultrasonic": ("한 명이 로봇 옆까지 와서 막혀 선다", dict(
        paths=[walk_then_stop((1.5, -0.54), (0.9, -0.32), 0.3)], duration=10, robot=_at(0.9),
        right=lambda t: 0.10 if t > 2 else None)),
    "vehicle_approach": ("차량이 1차로 뒤에서 0.3m/s로 다가와 로봇 옆을 지나간다", dict(
        paths=[], vehicles=[("car", line((0.3, 0.29), (0.3, 0)))], duration=6, robot=_at(1.6),
        mode=lambda t: "patrol")),
}


def detection(camera, ground, height, cfg, conf=0.8, cls="person"):
    """로봇 좌표 ground에 있는 높이 height의 사람이나 차량. 화각 밖이면 None. 화면 밖으로 나간 부분은 잘린다."""
    name, side = camera.upper(), 1 if camera == "front" else -1
    tan, yaw = math.tan(math.radians(cfg[name + "_FOV_DEG"] / 2)), math.radians(cfg.get(name + "_CAM_YAW_DEG", 0))
    dx, dy = (ground[0] - cfg[name + "_CAM_X"]) * side, ground[1] * side
    depth, left = dx * math.cos(yaw) + dy * math.sin(yaw), dy * math.cos(yaw) - dx * math.sin(yaw)
    if depth <= 0:
        return None
    focal, pitch = IMAGE_W / 2 / tan, math.radians(cfg[name + "_CAM_PITCH_DEG"])
    z, along = cfg[name + "_CAM_Z"], depth * math.cos(pitch) - cfg[name + "_CAM_Z"] * math.sin(pitch)     # along = 광축 방향 거리
    if along <= 0:
        return None
    right, down = -left * focal / along, (depth * math.sin(pitch) + z * math.cos(pitch)) * focal / along
    roll = math.radians(cfg.get(name + "_CAM_ROLL_DEG", 0))     # 영상의 오른쪽이 위로 가면 +
    u = IMAGE_W / 2 + right * math.cos(roll) - down * math.sin(roll)
    feet = IMAGE_H / 2 + right * math.sin(roll) + down * math.cos(roll)
    if not 0 <= u <= IMAGE_W:
        return None
    h = height * focal / depth
    if feet >= IMAGE_H:         # 발이 화면 아래로 잘리면 detector는 화면 끝의 바닥을 가리킨다
        ground = Ground(cfg, camera, IMAGE_W, IMAGE_H).locate(u, IMAGE_H)
    return messages.make_object(cls, conf, [u - h / 6, max(0, feet - h), u + h / 6, min(feet, IMAGE_H)], ground)


def _grid(low, high, n):
    return [low + (high - low) * i / n for i in range(n + 1)]


def car_detection(front, cfg, cls="car", conf=0.8):
    """앞면 중앙이 로봇 좌표 front인 상자 모양 차량을 후방 카메라로 본 탐지.

    detector처럼 화면에 보이는 부분의 박스에서 아랫변 가운데로 ground를 구한다.
    그래서 앞면이 화면 밖으로 나가면 옆면을 가리킨다.
    """
    box = _car_box(*front, *(cfg["REAR_" + k] for k in ("CAM_X", "CAM_Z", "CAM_PITCH_DEG", "FOV_DEG", "CAM_YAW_DEG")))
    spot = box and Ground(cfg, "rear", IMAGE_W, IMAGE_H).locate((box[0] + box[2]) / 2, box[3])
    return spot and messages.make_object(cls, conf, list(box), spot)


@functools.lru_cache(maxsize=None)
def _car_box(x0, y0, cam_x, cam_z, pitch_deg, fov_deg, yaw_deg):
    """차량 표면의 점들 중 화면에 보이는 것을 감싸는 박스"""
    pitch, yaw, half = math.radians(pitch_deg), math.radians(yaw_deg), VEHICLE_WIDTH / 2
    focal = IMAGE_W / 2 / math.tan(math.radians(fov_deg / 2))
    near = y0 - math.copysign(half, y0)         # 로봇 쪽 옆면
    surface = [(x0, y, z) for y in _grid(y0 - half, y0 + half, 60) for z in _grid(0, VEHICLE_HEIGHT, 10)]
    surface += [(x, near, z) for x in _grid(x0 - VEHICLE_LENGTH, x0, 300) for z in _grid(0, VEHICLE_HEIGHT, 10)]
    seen = []
    for x, y, z in surface:
        d, h = (cam_x - x) * math.cos(yaw) - y * math.sin(yaw), z - cam_z
        right = y * math.cos(yaw) + (cam_x - x) * math.sin(yaw)
        depth = d * math.cos(pitch) + h * math.sin(pitch)
        if depth <= 0:
            continue
        u = IMAGE_W / 2 + focal * right / depth
        v = IMAGE_H / 2 - focal * (h * math.cos(pitch) - d * math.sin(pitch)) / depth
        if 0 <= u <= IMAGE_W and 0 <= v <= IMAGE_H:
            seen.append((u, v))
    if not seen:
        return None
    box = [round(f(p[i] for p in seen)) for f in (min, max) for i in (0, 1)]
    if box[2] >= IMAGE_W - 5:       # 점 사이 간격 때문에 조금 못 미친 것
        box[2] = IMAGE_W
    return tuple(box)


def events(paths, duration, cfg, robot=lambda t: (0.3, -0.123), heights=None,
           noise=0.0, miss=0.0, latency=0.0, seed=0, right=None, odom_error=lambda t: (0.0, 0.0, 0.0),
           vehicles=(), mode=None):
    """[(받는 시각, 채널, 메시지), ...]를 시간 순서로 만든다.

    mode = 시각을 받아 behavior_manager의 mode를 돌려주는 함수. 없으면 state를 만들지 않는다.
    vehicles = [(종류, 차량 앞면 중앙의 경로), ...].
    right = 시각을 받아 우측 초음파 값을 돌려주는 함수. 없으면 ultrasonic을 만들지 않는다.
    odom_error = 시각을 받아 odom에 더할 (x, y, yaw) 오차를 돌려주는 함수. line_state는 항상 참값이다.
    noise = ground 잡음 표준편차 m. "distance"면 실물처럼 멀수록 커진다 (POS_NOISE_FORWARD, POS_NOISE_SIDE).
    miss = 탐지 누락 확률, latency = 촬영부터 받기까지 초.
    두 카메라는 반 프레임씩 엇갈려 찍는다.
    """
    rng = random.Random(seed)
    heights = heights or [WORKER_HEIGHT] * len(paths)
    out = []
    for i in range(round(duration * ODOM_HZ) + 1):
        t = i / ODOM_HZ
        (x, y), (ex, ey, eyaw) = robot(t), odom_error(t)
        out.append((t, "odom", messages.make_odom(x + ex, y + ey, eyaw, t=t)))
        out.append((t, "line_state", messages.make_line_state(True, "front", -y - cfg["ROBOT_WIDTH"] / 2, 0.0, t=t)))
    for i in range(round(duration * ULTRASONIC_HZ) if right else 0):
        t = i / ULTRASONIC_HZ
        out.append((t, "ultrasonic", messages.make_ultrasonic(None, right(t), t=t)))
    for i in range(round(duration * STATE_HZ) if mode else 0):
        t = i / STATE_HZ
        out.append((t, "state", messages.make_state(mode(t), "forward", t=t)))
    for i in range(round(duration * CAMERA_HZ)):
        for camera, shift in (("front", 0.0), ("rear", 0.5)):
            t = (i + shift) / CAMERA_HZ
            rx, ry = robot(t)
            objects = []
            for cls, path, height in [*(("person", p, h) for p, h in zip(paths, heights)),
                                      *((c, p, VEHICLE_HEIGHT) for c, p in vehicles)]:
                x, y = path(t)
                obj = detection(camera, (x - rx, y - ry), height, cfg, cls=cls)
                if obj and rng.random() >= miss:
                    std = noise, noise
                    if noise == "distance":
                        (a, b), (c, d) = (cfg["WORKER_TRACKER"]["POS_NOISE_" + k] for k in ("FORWARD", "SIDE"))
                        depth = abs(obj["ground"][0] - cfg[camera.upper() + "_CAM_X"])
                        std = a + b * depth ** 2, c + d * depth
                    obj["ground"] = [v + rng.gauss(0, s) for v, s in zip(obj["ground"], std)]
                    objects.append(obj)
            out.append((t + latency, "detections", messages.make_detections(camera, objects, t=t)))
    first = {"odom": 0, "line_state": 1}        # 같은 시각이면 위치를 먼저 보낸다
    return sorted(out, key=lambda e: (e[0], first.get(e[1], 2)))
