import math

# 공통: 거리 [m], 속도 [m/s]. x = 로봇 앞쪽 +, y = 왼쪽 +. 모르는 값은 None

# 인식 및 센서 데이터
WORKERS = "perception.workers"
REAR_WORKERS = "perception.rear_workers"
LANE = "perception.lane"
CAR = "perception.car"
CONES = "perception.cones"
DETECTIONS = "perception.detections"
LANE_POSE = "perception.lane_pose"
ULTRASONICS = "sensor.ultrasonics"

# 작업자 추적 및 예측
TARGET = "tracking.target"
WORKER_POSITION = "tracking.worker_position"
WORKER_VISIBLE = "tracking.worker_visible"
WORKER_LINE_DISTANCE = "tracking.worker_line_distance"
WORKER_LINE_TIME = "tracking.worker_line_time"
CUTIN_WORKERS = "tracking.cutin_workers"

# 판단 데이터
MODE = "decision.mode"
VEHICLE_RISK = "decision.vehicle_risk"
REQUEST_MODE = "request.mode"
STATUS_MAIN = "status.main"
REQUEST_ESTOP = "request.estop"
STATUS_ESTOP = "status.estop"

# 제어 데이터
WHEELS = "control.wheels"

# 값의 종류: (최소, 최대) = 그 범위의 숫자, {..} = 그중 하나, [{..}] = 목록, 나머지 = 타입
POS = (-10, 10)         # 위치 [m]
SEEN = (-math.inf, math.inf)      # 화면에서 계산한 위치 [m]. 멀리 있는 하나 때문에 목록 전체가 버려지지 않게 범위 없음
DIST = (0, math.inf)    # 화면에서 계산한 거리 [m]
SPEED = (-5, 5)         # 속도 [m/s]
SCORE = (0, 1)          # 확신
CAMERA = {"front", "rear"}      # 전방 / 후방 카메라
MOTOR = (-255, 255)     # 바퀴 모터값. + 앞으로
BBOX = "bbox"           # 화면 속 네모칸 [x1, y1, x2, y2] [px]

# 토픽별 변수
FIELDS = {
    WORKERS: {"workers": [{"id": int, "x": SEEN, "y": SEEN}]},    # 보이는 작업자 전원. x 로봇 기준, y 차선 가운데가 0
    REAR_WORKERS: {                 # 후면 카메라에 보이는 작업자. 번호는 WORKERS와 따로 매김
        "workers": [{"id": int, "x": SEEN, "y": SEEN}],         # x 로봇 기준 (뒤라서 음수), y 차선 가운데가 0, 왼쪽 +
        "lane_detected": bool,      # 후면 화면에서 차선을 찾았는지. False면 y가 부정확함
    },
    LANE: {
        "robot_y": POS,             # 로봇 위치. 차선 가운데가 0
        "robot_d": POS,             # 왼쪽 테이프 y - robot_y (테이프를 넘으면 음수)
        "lane_detected": bool,
    },
    CAR: {"car_x": SEEN, "car_y": SEEN, "car_d": DIST, "car_bbox": BBOX, "car_score": SCORE},
    CONES: {
        "t": (0, math.inf),         # 화면을 찍은 시간 [s]
        "cones": [{"x": SEEN, "y": SEEN, "d": DIST, "bbox": BBOX, "score": SCORE}],    # x, y 모두 로봇 기준
    },
    DETECTIONS: {                   # 카메라 화면 하나에서 찾은 물체 전부. 없으면 빈 목록
        "t": (0, math.inf),         # 화면을 찍은 시각 [s]
        "camera": CAMERA,
        "boxes": [{"label": str, "score": SCORE, "bbox": BBOX}],      # label 물체 종류 ("person" 등)
    },
    LANE_POSE: {                    # 카메라별 차선 기준 로봇 자세
        "t": (0, math.inf),         # 화면을 찍은 시각 [s]
        "camera": CAMERA,
        "ok": bool,                 # 차선을 찾았는지
        "y": POS,                   # 로봇 위치. 차선 가운데가 0
        "psi_deg": (-180, 180),     # 로봇이 차선에서 틀어진 각도 [도]. 왼쪽 +
    },
    ULTRASONICS: {"side_f": (0, 4), "side_d": (0, 4)},          # side_d 로봇 오른쪽 면에서 물체까지. 센서 한계 4m
    TARGET: {
        "target_id": int,
        "target_x": POS,            # 로봇 기준
        "target_y": POS,            # 차선 가운데가 0
        "target_vx": SPEED,
        "target_vy": SPEED,
        "target_src": {"meas", "pred"},      # 측정 / 예측
    },
    # 추적 중인 작업자 전원 (가려진 작업자 포함). 토픽마다 정보 하나. t와 id가 같으면 같은 순간의 같은 작업자
    # t = 추적 결과의 시간 [s]. id는 WORKERS의 id와 다른 번호
    WORKER_POSITION: {"t": (0, math.inf), "workers": [{"id": int, "x": SEEN, "y": SEEN}]},      # x 로봇 기준, y 차선 가운데가 0
    WORKER_VISIBLE: {"t": (0, math.inf), "workers": [{"id": int, "visible": bool}]},            # False = 가려져서 위치를 예측 중
    WORKER_LINE_DISTANCE: {"t": (0, math.inf), "workers": [{"id": int, "dist_to_line": DIST}]},     # 1, 2차로 사이 라인까지 [m]
    WORKER_LINE_TIME: {             # 라인에 닿기까지 [s]. 0 이미 넘음, None 라인으로 다가오지 않음
        "t": (0, math.inf),
        "workers": [{"id": int, "time_to_line": (0, math.inf)}],
    },
    CUTIN_WORKERS: {                # manual/driving → manual/cutin. 추적 중인 작업자 전원과 뒤차 위험. x 로봇 기준 (뒤는 음수), y 차선 가운데가 0
        "workers": [{"id": int, "x": SEEN, "y": SEEN, "visible": bool}],
        "rear_ok": bool,            # 뒤쪽을 보고 있는지. False면 뒤에 사람이 없다는 뜻이 아님
        "risk_level": int,          # VEHICLE_RISK의 level. None = 끊김
    },
    MODE: {"mode": {"STOP", "MANUAL", "AUTO"}},
    REQUEST_MODE: {                 # 웹이 보내는 모드 요청. 같은 요청을 10 Hz로 반복해서 보냄
        "seq": int,                 # 요청 번호. 버튼을 누를 때마다 바뀜
        "mode": {"STOP", "MANUAL", "AUTO"},
        "t": (0, math.inf),         # 버튼을 누른 시각 [s]. 반복해서 보낼 때도 바꾸지 않음
    },
    STATUS_MAIN: {                  # main의 상태. 웹 화면에 보여 줌
        "t": (0, math.inf),
        "mode": {"STOP", "MANUAL", "AUTO"},      # 보정 중에도 고른 모드 그대로
        "ready": bool,              # 전방 각도 보정이 끝났는지
        "web_on": bool,             # 지금 모드를 웹에서 켰는지
        "web_seq": int,             # 마지막으로 처리한 요청 번호
        "cutin": str,               # 모드 1 끼어들기 상태
        "follow": str,              # 모드 1 추종 이유
        "auto": str,                # 모드 2 라인추종 상태
        "direction": int,           # 모드 2 진행 방향. 1 앞, -1 뒤
        "guard": str,               # 모드 2 방호 이유
        "led": {"OFF", "RED", "YELLOW"},
        "beep": bool,
        "front_error": str,         # 오류가 없으면 ""
        "rear_error": str,
        "ai_error": str,
    },
    REQUEST_ESTOP: {                # 웹이 보내는 긴급 정지 요청. 처리됐다는 답(STATUS_ESTOP의 seq)이 올 때까지 10 Hz로 반복
        "seq": int,                 # 요청 번호. 버튼을 누를 때마다 바뀜
        "on": bool,                 # True 긴급 정지, False 해제
        "t": (0, math.inf),         # 버튼을 누른 시각 [s]. 반복해서 보낼 때도 바꾸지 않음
    },
    STATUS_ESTOP: {                 # main/stop.py의 상태. main이 멈춰 있어도 옴
        "t": (0, math.inf),
        "on": bool,                 # 긴급 정지 중인지
        "seq": int,                 # 마지막으로 처리한 요청 번호
    },
    VEHICLE_RISK: {                 # 1차로 뒤에서 오는 차량. level 0이면 나머지는 None
        "t": (0, math.inf),         # 보낸 시간 [s]
        "level": int,               # 0 없음, 1 주의, 2 경고, 3 위험
        "ttc": (0, math.inf),       # 닿기까지 남은 시간 [s]
        "distance": DIST,           # 로봇 뒤 끝에서 차까지
        "track_id": int,
    },
    WHEELS: {                       # 바퀴 모터값
        "t": (0, math.inf),         # 모터값을 정한 시각 [s]
        "fl": MOTOR,                # 좌전
        "rl": MOTOR,                # 좌후
        "fr": MOTOR,                # 우전
        "rr": MOTOR,                # 우후
    },
}


def _number(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _ok(kind, v):
    if kind is BBOX:
        return isinstance(v, (list, tuple)) and len(v) == 4 and all(map(_number, v))
    if isinstance(kind, tuple):
        return _number(v) and kind[0] <= v <= kind[1]
    if isinstance(kind, set):
        return isinstance(v, str) and v in kind
    return type(v) is kind


def _check(fields, data, where):
    bad = [f"{where}{k}: 빠짐" for k in fields if k not in data]
    for k, v in data.items():
        kind = fields.get(k)
        if kind is None:
            bad.append(f"{where}{k}: 없는 변수")
        elif isinstance(kind, list):
            if not isinstance(v, list) or not all(isinstance(e, dict) for e in v):
                bad.append(f"{where}{k}: 목록이 아님")
                continue
            for i, e in enumerate(v):
                bad += _check(kind[0], e, f"{where}{k}[{i}].")
        elif v is not None and not _ok(kind, v):
            bad.append(f"{where}{k}: 잘못된 값 {v!r}")
    return bad


def check(topic, data):
    """보내거나 받은 값이 FIELDS와 맞는지 확인. 문제 목록을 돌려줌 (맞으면 빈 목록)."""
    return _check(FIELDS[topic], data, "")
