"""채널 메시지를 만드는 함수 모음 (팀 공용).

만들 때는 make_*, 받은 메시지를 검사할 때는 validate를 쓴다.
형식의 기준은 docs/design.md의 "메시지 형식"이다. 키 이름을 바꾸지 말 것.
t를 생략하면 현재 시각을 넣는다. 측정 시각을 알면 그 값을 t로 넘긴다.
영상(frame_front, frame_rear)의 헤더는 설계서에 모든 메시지 공통인 t만 정해져 있다.
"""
import math
import time

CAMERAS = ("front", "rear")
VEHICLE_CLASSES = ("car", "truck", "bus", "motorcycle")
CLASSES = ("person", *VEHICLE_CLASSES, "cone")     # cone = 라바콘 (설계서에 추가한 종류)
ZONES = ("observe", "approach", "block")
MOVES = ("to_line", "away", "along", "still")     # 라인 쪽, 멀어짐, 라인을 따라, 멈춤 (설계서에 없음)
DIRECTIONS = ("forward", "backward")
MODES = ("idle", "patrol", "intercept", "block", "stop",      # 2모드
         "follow_target", "follow_nearest", "wait")           # 1모드
GOAL_REASONS = ("nearest", "approach")


def _t(t):
    return time.monotonic() if t is None else float(t)


def _num(v):
    return None if v is None else float(v)


def _one_of(value, allowed, name):
    if value not in allowed:
        raise ValueError(f"{name}={value!r}: {allowed} 중 하나여야 합니다")
    return value


def make_frame_header(t=None):
    """영상의 헤더. t = 찍은 시각."""
    return {"t": _t(t)}


def make_object(cls, conf, bbox, ground):
    """detections의 objects 항목. bbox=[x1,y1,x2,y2] px, ground=[x,y] 로봇 좌표 m."""
    return {"cls": _one_of(cls, CLASSES, "cls"), "conf": float(conf),
            "bbox": [int(v) for v in bbox], "ground": [float(v) for v in ground]}


def make_detections(camera, objects, t=None):
    return {"t": _t(t), "camera": _one_of(camera, CAMERAS, "camera"),
            "objects": list(objects)}


def make_line_state(valid, camera, offset, angle, t=None):
    """offset = 로봇 왼쪽 끝~라인 m. angle은 docs/interface_notes.md의 부호 설명 참고."""
    return {"t": _t(t), "valid": bool(valid), "camera": _one_of(camera, CAMERAS, "camera"),
            "offset": _num(offset), "angle": _num(angle)}


def make_worker(id, x, y, vx, vy, dist_to_line, zone, visible, move=None, enter_prob=None,
                move_probs=None, time_to_line=...):
    """workers의 workers 항목. 축은 로봇 좌표와 같다 (앞 +, 왼쪽 +).

    x의 원점은 로봇 중심이 아니라 전방 카메라 렌즈를 바닥에 투영한 점이다 (설계서와 다름).
    로봇 중심 기준 x = x + FRONT_CAM_X. y의 원점은 로봇 중심선 그대로다.

    설계서에 없는 선택 키 (주지 않으면 메시지에 넣지 않는다):
    move = 움직이는 방향(MOVES), enter_prob = 곧 라인의 차단 구간 안에 있을 가능성 0~1,
    move_probs = 네 움직임의 가능성 {MOVES의 키: 0~1}, 합은 1,
    time_to_line = 지금 속도로 걸을 때 라인에 닿기까지 남은 초(0 이상, 이미 넘었으면 0).
    None도 "라인 쪽으로 걷는 것이 뚜렷하지 않다"는 뜻이라 null로 넣는다.
    """
    out = {"id": int(id), "x": float(x), "y": float(y), "vx": float(vx), "vy": float(vy),
            "dist_to_line": float(dist_to_line), "zone": _one_of(zone, ZONES, "zone"),
            "visible": bool(visible)}
    if move is not None:
        out["move"] = _one_of(move, MOVES, "move")
    if enter_prob is not None:
        if not 0 <= enter_prob <= 1:
            raise ValueError(f"enter_prob={enter_prob!r}: 0~1이어야 합니다")
        out["enter_prob"] = float(enter_prob)
    if move_probs is not None:
        probs = {k: float(v) for k, v in move_probs.items()}
        if not _is_probs(probs):
            raise ValueError(f"move_probs={move_probs!r}: {_PROBS}이어야 합니다")
        out["move_probs"] = probs
    if time_to_line is not ...:
        if not _is_wait(time_to_line):
            raise ValueError(f"time_to_line={time_to_line!r}: {_WAIT}이어야 합니다")
        out["time_to_line"] = _num(time_to_line)
    return out


def make_cone(id, x, y, visible):
    """workers의 cones 항목(라바콘). x, y의 원점은 make_worker와 같다. id는 작업자와 따로 센다.

    visible=False는 지금 보이지 않아 기억한 위치라는 뜻이다.
    """
    return {"id": int(id), "x": float(x), "y": float(y), "visible": bool(visible)}


def make_workers(workers, target_id, t=None, cones=None):
    """cones = 라바콘 목록(make_cone). 설계서에 추가한 선택 키라 주지 않으면 메시지에 넣지 않는다."""
    out = {"t": _t(t), "workers": list(workers), "target_id": target_id}
    if cones is not None:
        out["cones"] = list(cones)
    return out


def make_vehicle_risk(level, ttc=None, distance=None, track_id=None, t=None):
    """level 0이면 나머지는 항상 null."""
    _one_of(level, (0, 1, 2, 3), "level")
    if level == 0:
        ttc = distance = track_id = None
    return {"t": _t(t), "level": int(level), "ttc": _num(ttc),
            "distance": _num(distance), "track_id": track_id}


def make_ultrasonic(front, right, t=None):
    """측정 실패나 범위 밖이면 None."""
    return {"t": _t(t), "front": _num(front), "right": _num(right)}


def make_odom(x, y, yaw, t=None):
    """트랙 좌표."""
    return {"t": _t(t), "x": float(x), "y": float(y), "yaw": float(yaw)}


def make_state(mode, direction, target_id=None, t=None):
    return {"t": _t(t), "mode": _one_of(mode, MODES, "mode"),
            "direction": _one_of(direction, DIRECTIONS, "direction"), "target_id": target_id}


def make_cmd(vx, vy, wz, t=None):
    return {"t": _t(t), "vx": float(vx), "vy": float(vy), "wz": float(wz)}


def make_follow_goal(target_id, reason, goal, dist, t=None):
    """1모드. 대상이 없으면 target_id=None."""
    if reason is not None:
        _one_of(reason, GOAL_REASONS, "reason")
    return {"t": _t(t), "target_id": target_id, "reason": reason,
            "goal": None if goal is None else [float(v) for v in goal], "dist": _num(dist)}


# ---------- 검사 ----------
def _is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _is_int(v):
    return isinstance(v, int) and not isinstance(v, bool)


def _nullable(check):
    return lambda v: v is None or check(v)


def _vec(n):
    return lambda v: isinstance(v, list) and len(v) == n and all(map(_is_num, v))


def _is_probs(v):
    """MOVES의 네 키가 모두 있고 각각 0~1, 합이 1(오차 0.01)인가."""
    return (isinstance(v, dict) and set(v) == set(MOVES) and all(_is_num(p) and 0 <= p <= 1 for p in v.values())
            and abs(sum(v.values()) - 1) <= 0.01 + 1e-9)


_PROBS = f"{list(MOVES)}의 값이 0~1이고 합이 1"
NUM = (_is_num, "숫자")
NUM_NULL = (_nullable(_is_num), "숫자 또는 null")
INT = (_is_int, "정수")
INT_NULL = (_nullable(_is_int), "정수 또는 null")
BOOL = (lambda v: isinstance(v, bool), "true/false")


def _enum(*allowed):
    return lambda v: any(v is a or (type(v) is type(a) and v == a) for a in allowed), f"{list(allowed)} 중 하나"


_OBJECT = {"cls": _enum(*CLASSES), "conf": NUM, "bbox": (_vec(4), "숫자 4개"), "ground": (_vec(2), "숫자 2개")}
_WORKER = {"id": INT, "x": NUM, "y": NUM, "vx": NUM, "vy": NUM, "dist_to_line": NUM,
           "zone": _enum(*ZONES), "visible": BOOL}
_WAIT = "0 이상 숫자 또는 null"


def _is_wait(v):
    return v is None or _is_num(v) and v >= 0


_WORKER_EXTRA = {"move": _enum(*MOVES), "enter_prob": (lambda v: _is_num(v) and 0 <= v <= 1, "0~1 숫자"),
                 "move_probs": (_is_probs, _PROBS), "time_to_line": (_is_wait, _WAIT)}
_CONE = {"id": INT, "x": NUM, "y": NUM, "visible": BOOL}
_OPTIONAL = {*_WORKER_EXTRA, "cones"}       # 없어도 되는 키

# 채널 -> {키: (검사 함수, 설명) 또는 목록 항목의 스키마}
SCHEMAS = {
    "detections": {"t": NUM, "camera": _enum(*CAMERAS), "objects": _OBJECT},
    "line_state": {"t": NUM, "valid": BOOL, "camera": _enum(*CAMERAS), "offset": NUM_NULL, "angle": NUM_NULL},
    "workers": {"t": NUM, "workers": {**_WORKER, **_WORKER_EXTRA}, "target_id": INT_NULL, "cones": _CONE},
    "vehicle_risk": {"t": NUM, "level": _enum(0, 1, 2, 3), "ttc": NUM_NULL, "distance": NUM_NULL,
                     "track_id": INT_NULL},
    "ultrasonic": {"t": NUM, "front": NUM_NULL, "right": NUM_NULL},
    "odom": {"t": NUM, "x": NUM, "y": NUM, "yaw": NUM},
    "state": {"t": NUM, "mode": _enum(*MODES), "direction": _enum(*DIRECTIONS), "target_id": INT_NULL},
    "cmd": {"t": NUM, "vx": NUM, "vy": NUM, "wz": NUM},
    "follow_goal": {"t": NUM, "target_id": INT_NULL, "reason": _enum(*GOAL_REASONS, None),
                    "goal": (_nullable(_vec(2)), "숫자 2개 또는 null"), "dist": NUM_NULL},
}
FRAME_HEADER = {"t": NUM}    # 영상 헤더는 설계서에 t만 정해져 있어 다른 키를 허용한다


def _check(schema, msg, where="", extra_ok=False):
    if not isinstance(msg, dict):
        return [f"{where or '메시지'}: 객체가 아님"]
    errors = [f"{where}{k}: 키 없음" for k in schema if k not in msg and k not in _OPTIONAL]
    if not extra_ok:
        errors += [f"{where}{k}: 설계서에 없는 키" for k in msg if k not in schema]
    for k, rule in schema.items():
        if k not in msg:
            continue
        v = msg[k]
        if isinstance(rule, dict):
            if not isinstance(v, list):
                errors.append(f"{where}{k}: 목록이 아님")
                continue
            for i, item in enumerate(v):
                errors += _check(rule, item, f"{where}{k}[{i}].")
        elif not rule[0](v):
            errors.append(f"{where}{k}={v!r}: {rule[1]}여야 함")
    return errors


def validate(channel, msg):
    """메시지가 설계서 형식과 맞는지 검사해 문제 목록을 돌려준다. 정상이면 빈 목록."""
    if channel in ("frame_front", "frame_rear"):
        return _check(FRAME_HEADER, msg, extra_ok=True)
    if channel not in SCHEMAS:
        return [f"알 수 없는 채널: {channel}"]
    errors = _check(SCHEMAS[channel], msg)
    if errors:
        return errors
    if channel == "vehicle_risk":
        values = [msg[k] for k in ("ttc", "distance", "track_id")]
        if msg["level"] == 0 and any(v is not None for v in values):
            errors.append("level이 0이면 ttc, distance, track_id는 null이어야 함")
        if msg["level"] > 0 and any(v is None for v in values):
            errors.append("level이 1 이상이면 ttc, distance, track_id가 있어야 함")
    if channel == "line_state" and msg["valid"] and None in (msg["offset"], msg["angle"]):
        errors.append("valid가 true면 offset, angle이 있어야 함")
    return errors
