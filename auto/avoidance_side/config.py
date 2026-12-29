"""Raspbot V2 측면 방호 프로젝트 설정.
실물 축소모형 기준: 위치 m, 속도 m/s, 시간 s, 각도 rad.
None은 미측정/미확정이며 0이 아니다.
이 파일은 모터를 구동하지 않는다.
"""


# 1. 로봇 제원
SCALE = 5.95

# 제공된 제조사 치수 도면 기준
ROBOT_LENGTH = 0.20874
ROBOT_WIDTH = 0.16583
ROBOT_HEIGHT = 0.12705

ROBOT_HALF_LENGTH = ROBOT_LENGTH / 2
ROBOT_HALF_WIDTH = ROBOT_WIDTH / 2

WHEELBASE = 0.11720  # 제조사 제원
TRACK_WIDTH = 0.1270  # 사용자 제공 5인치
LX = WHEELBASE / 2
LY = TRACK_WIDTH / 2

WHEEL_DIAMETER = None
WHEEL_THICKNESS = 0.030
WHEEL_RADIUS = (
    WHEEL_DIAMETER / 2
    if WHEEL_DIAMETER is not None else None
)

# 2. 실험 구역 / 고정 도로 좌표계
# X: 도로 진행 방향, Y: 왼쪽 방향 (+)
# 원점: 기준 차선 중심의 지정된 고정점
AREA_WIDTH_MIN = 0.60
AREA_WIDTH_MAX = 0.60
AREA_WIDTH = AREA_WIDTH_MIN
STRAIGHT_TEST_LENGTH = 1.80

LKAS_REFERENCE = 0.0
# coordinate.py conventions: tape-center width differs from outer-edge width.
BOARD_WIDTH = 0.60
TAPE_WIDTH = 0.010  # red tape, user-confirmed 1 cm each
LANE_INNER_WIDTH = BOARD_WIDTH - 2*TAPE_WIDTH  # 0.58 m, between inner edges
LANE_WIDTH = BOARD_WIDTH - TAPE_WIDTH  # 0.59 m, tape centres (coordinate.py convention)
REFERENCE_LANE_WIDTH = BOARD_WIDTH
LEFT_TAPE_OUTER_Y = BOARD_WIDTH / 2
RIGHT_TAPE_OUTER_Y = -BOARD_WIDTH / 2
LEFT_TAPE_CENTER_Y = LANE_WIDTH / 2
RIGHT_TAPE_CENTER_Y = -LANE_WIDTH / 2

# Select both only after the actual traffic/work-side layout is confirmed.
# (outer edge Y, sign towards traffic)
# left edge: +0.30, right edge: -0.30
# ROAD_SIDE=+1: traffic towards +Y; ROAD_SIDE=-1: traffic towards -Y.
ROAD_LINE = None
ROAD_SIDE = None

# Offline scenarios preserve the previous layout (work below left edge).
SIM_ROAD_LINE = LEFT_TAPE_OUTER_Y
SIM_ROAD_SIDE = 1
WORKER_RADIUS = None  # 작업자 모형 바닥 점유 반경
MIN_MARGIN = None
PATH_ALLOWANCE = None  # 위치 오차 및 추가 이동 여유

# 기존 모듈 호환용 (새 20cm 판단에서는 사용하지 않음)
RISK_LINE = None
GUARD_OFFSET = None

# 3. 모터 명령값 및 2026-12-23 실측 보정
MOTOR_MIN = -255
MOTOR_MAX = 255

# (PWM 크기, 2초 이동거리 기반 평균 속도 m/s)
FORWARD_SPEED_CALIBRATION = (
    (3, 0.0),
    (5, 0.128),
    (7, 0.150),
    (10, 0.190),
    (14, 0.225),
    (20, 0.265),
)

LEFT_SPEED_CALIBRATION = (
    (3, 0.0),
    (5, 0.0),
    (7, 0.0),
    (10, 0.130),
    (14, 0.177),
    (20, 0.220),
)

RIGHT_SPEED_CALIBRATION = (
    (8, 0.0),
    (10, 0.0),
    (12, 0.148),
    (14, 0.158),
)

BACKWARD_SPEED_CALIBRATION = (
    (10, 0.19),
)  # 사용자 제공 종방향 후진 측정값
# 기존 실측(다른 시험 조건), 새 제어에서는 미사용
LEGACY_FORWARD_SPEED_CALIBRATION = (
    (50, 0.335 / 1.004),
    (100, 0.520 / 1.004),
    (150, 0.635 / 1.004),
)

# 참고용 반시계 회전 측정값 (PWM, rad/s). 제어에는 사용하지 않음.
ROTATION_SPEED_CALIBRATION = (
    (5, 1.24), (6, 1.22), (7, 1.34),
    (8, 1.41), (10, 1.47), (14, 1.80),
)

# 측정한 PWM을 넘지 않는 명령 범위. 실제 운용 검증값 아님.
MOTOR_COMMAND_LIMIT = 20
GUARD_SPEED_REFERENCE = 0.30  # m/s, 최고 속도 기준. 위 표에서 이보다 느린 것 중 가장 빠른 모터값을 씀 (지금은 20: 앞 0.265, 왼쪽 0.22)
# 검증된 최대 주행 속도/정지 성능은 아직 미확정
VX_MAX = None
VY_MAX = None
STOP_DELAY = None
STOP_DISTANCE = None

# 4. External coordinate interface (no calibration/vision here).
# Active front calibration, re-measured at the pan90/tilt10 setting.
# Values below denote servo settings from filename, not physical mount angles.
FRONT_CALIBRATION = "calib_front.npz"
FRONT_PAN_SETTING = 90
FRONT_TILT_SETTING = 10
# Old files remain optional comparison references, never automatic fallbacks.
FRONT_LEGACY_CALIBRATIONS = ("calib.npz", "calib_board.npz")
FRONT_BOARD_CALIBRATION = "calib_board.npz"
REAR_CALIBRATION = "calib_rear.npz"
COORDINATE_IMAGE_SIZE = (640, 480)  # front, kept for existing modules
FRONT_COORDINATE_IMAGE_SIZE = COORDINATE_IMAGE_SIZE
REAR_COORDINATE_IMAGE_SIZE = (1280, 720)

# Rear H and H_worker are retained in their original calibration-local frame.
# Do not use rear coordinates in front guard selection before verified
# camera-to-chassis extrinsics, orientation and synchronized tracking.
REAR_CAMERA_MODEL = "Raspberry Pi Camera Module 3 Standard"
REAR_CAMERA_HEIGHT = 0.101
REAR_CAMERA_LED_INSET = 0.015
REAR_CAMERA_OFFSET_Y = 0.0
# User confirmed LED bar end is NOT the robot rear outer edge.
REAR_CAMERA_OFFSET_X = None  # signed chassis X; measure (negative for a rear camera)
REAR_CAMERA_PITCH_DEG = -8.0  # downward, approximate
REAR_CAMERA_YAW_DEG = 180.0
REAR_CAMERA_ROLL_DEG = 0.0  # approximate after upright-image correction
REAR_IMAGE_ROTATION_DEG = 180
# The current rear camera pipeline rotates frames by 180 degrees before
# CoordinateProcessor. Confirm the NPZ was calibrated in that same orientation.
# None blocks rear guard use until this is verified.
REAR_CALIBRATION_USES_ROTATED_IMAGE = None
REAR_GROUND_EDGE_PX = 4  # GroundH.box cutoff
REAR_ORIGIN_OFFSET_LANE = None
REAR_COORDINATE_FRAME_VERIFIED = False
# Camera origin relative to chassis centre in lane axes, measured in metres.
# Keep None until verified. No guessed robot-centre offset in physical drive.
FRONT_ORIGIN_OFFSET_LANE = None
COORDINATE_ORIGIN_VERIFIED = False
COORDINATE_FRAME_VERIFIED = False
COORDINATE_MAX_ALIGNMENT_DEG = None
COORDINATE_LANE_WIDTH_TOL = 0.12
COORDINATE_REQUIRE_BOTH_LANES = True

# 5. 측면 추가 초음파 센서
ULTRASONIC_MODEL = None
ULTRASONIC_SIDE = "right"
ULTRASONIC_TRIG_GPIO = 23  # BCM
ULTRASONIC_ECHO_GPIO = 24  # BCM
ULTRASONIC_ALERT_DISTANCE_CM = 5.0  # Stop threshold; missing/invalid echoes are not clear.
ULTRASONIC_STOP_DISTANCE = None
ULTRASONIC_TIMEOUT = None

# 6. 알고리즘 설정
# CUTIN_DISTANCE = 0.20은 prediction_side.py에서만 정의한다.
# 아래 값은 오프라인 초기 설정이며 실물 검증 필요.
DT = 0.1
GUARD_TRIGGER_DISTANCE = 0.30  # m, 방호 시작 거리; 정지 작업자도 이 안이면 방호
GUARD_CLEAR_DISTANCE = 0.35  # m, 방호 해제 및 작업자 경고 LED 해제 거리
GUARD_LONGITUDINAL_CLEARANCE = 0.10  # m, 작업자와 로봇 외곽 사이 최소 안전 간격
GUARD_WORKER_LOSS_GRACE = 0.15  # s, 선택된 작업자 감지의 짧은 끊김만 허용
GUARD_WORKER_LOSS_MAX_TRAVEL = 0.02  # m, 감지 없이 허용할 최대 누적 이동거리
GUARD_WORKER_REACQUIRE_RADIUS = 0.05  # m, 새 ID를 기존 대상으로 볼 최대 위치 오차
# 막던 작업자가 가까워져 카메라에서 사라지면, 오른쪽 초음파에 잡힐 때까지 전진해서 옆에 섬 (SideGuard만 씀. 로봇에서 조정)
GUARD_LINE_GAP = 0.10  # m, 작업자가 차선에 가까워 옆에 틈이 없을 때 로봇 중심과 차선 사이 거리 (로봇 절반 8.3 + 여유 1.7cm). 작업자가 비켜서야 함. 몸이 차선을 넘으면 올림
GUARD_BLIND_PASS = 0.20  # m, 작업자가 있던 곳을 이만큼 지나도 초음파에 안 잡히면 정지
GUARD_SLIDE = 0.04  # m, 옆걸음을 목표보다 이만큼 앞에서 멈춤 (멈춘 뒤 미끄러지는 거리). 목표를 지나치면 올리고, 못 미치면 내림
GUARD_TURN = 0.6  # 전진 중 로봇이 1도 틀어졌을 때 한쪽 바퀴를 늦추는 모터값. 늦게 바로잡으면 올리고, 좌우로 흔들리면 내림
GUARD_TURN_MAX = 4  # 한쪽 바퀴를 늦추는 최대 모터값
GUARD_STEER = 200.0  # 도/m, 전진 중 자리에서 옆으로 벗어난 만큼 방향을 트는 정도 (1cm에 2도). 좌우로 흔들리면 내림
GUARD_STEER_MAX = 6.0  # 도, 자리를 맞추려고 트는 최대 각도
GUARD_RESTEP = 0.03  # m, 자리에서 이보다 많이 벗어나면 멈춰서 옆걸음으로 다시 맞춤. 그 안이면 전진하면서 맞춤
GUARD_SIDE_DETECT = 0.30  # m, 오른쪽 초음파가 이 거리 이내면 작업자가 옆에 있음
APPROACH_DISTANCE = 0.45
APPROACH_MIN_SPEED = 0.01  # provisional fallback m/s; validate on camera
CLEAR_DISTANCE = 0.25
CLEAR_HOLD = 0.5
MAX_AGE = 0.25
MAX_TRACKING_ERROR = 0.005
# 방호 중 선택된 작업자 ID를 유지하고 작업자-차선 사이 안전 위치로 횡이동 후 접근.
# 목표 횡위치에서 10 mm를 초과해 벗어나면 정지.
GUARD_Y_TOLERANCE = 0.010  # m, 목표 횡위치 허용 오차. 실물 적용 전 검증 필요
# 오프라인 소형 작업자 모형 시험에서만 사용할 초기 차선 깊이.
SIM_GUARD_DEPTH = 0.095  # m; 실물 위치 자동 설정 아님

# 7. Team MQ schema supplied in communication/topics.py (FIELDS).
# x is robot-relative forward; worker y and robot_y are lane-centred.
MQ_WORKER_TOPIC_NAME = "WORKERS"
MQ_FRONT_WORKER_TOPIC_NAME = None
MQ_REAR_WORKER_TOPIC_NAME = None
MQ_ROBOT_TOPIC_NAME = "LANE"
MQ_ULTRASONIC_TOPIC_NAME = "ULTRASONICS"
MQ_TARGET_TOPIC_NAME = "TARGET"  # legacy selected target; not the new tracking ID
MQ_TRACKING_TOPIC_NAMES = (
    "WORKER_POSITION", "WORKER_VISIBLE",
    "WORKER_LINE_DISTANCE", "WORKER_LINE_TIME",
)
MQ_TRACKING_FORECAST_HORIZON = 1.0  # s, constant approach approximation
MQ_TRACKING_LINE_TOLERANCE = 0.01  # m, provisional diagnostic consistency check
# Confirm the tracker line is the tape OUTER edge and t uses monotonic time
# before permitting physical control. Neither is verified by a schema alone.
MQ_TRACKING_FRAME_VERIFIED = False
# TARGET is upstream tracking data, not a drive/cutin output.
MQ_GUARD_OUTPUT_TOPIC_NAME = None
MQ_MONITOR_TOPIC_NAMES = (
    "WORKERS", "REAR_WORKERS", "LANE", "CAR", "CONES", "ULTRASONICS", "TARGET", "MODE",
    *MQ_TRACKING_TOPIC_NAMES,
)
MQ_TRANSPORT_TIMEOUT = 0.3  # publication age; not acquisition time
MQ_SIDE_D_UNIT = "m"  # confirmed right-side sensor distance (0..4 m)
# robot_d = left tape Y - robot_y; do not substitute for worker distance.
# The schema does not carry pose heading or acquisition time for WORKERS/LANE.
MQ_MAX_AGE = MAX_AGE
MQ_ULTRASONIC_MAX_AGE = MAX_AGE
MQ_REAR_COMMON_FRAME_VERIFIED = False  # upstream rear/fused coordinates registered
MQ_PUBLISH_ENABLED = False  # team output schema and receiver must be verified

# 8. 기존 시뮬레이션 기준값 (실물에 자동 적용하지 않음)
SIMULATION_BASELINE = {
    "robot_length": 2.0,
    "robot_width": 0.4,
    "risk_line": 2.0,
    "road_line": 3.0,
    "min_margin": 0.15,
    "max_tracking_error": 0.12,
    "vmax": 0.5,
    "prediction_horizon": 2.0,
}

# 8. 하드웨어 제어 여부
# 실제 구동 경로는 별도 검증 및 연동이 필요하다.
HARDWARE_CONTROL_ENABLED = False

if __name__ == "__main__":
    print(
        f"Robot: {ROBOT_LENGTH:.5f} x "
        f"{ROBOT_WIDTH:.5f} m"
    )
    print(f"Scale: 1:{SCALE}")
    print(f"Lane width: {LANE_WIDTH:.2f} m")
    print(f"Motor range: {MOTOR_MIN} ~ {MOTOR_MAX}")

    for command, speed in FORWARD_SPEED_CALIBRATION:
        print(f"Forward command {command}: {speed:.3f} m/s")

    print("Pending configuration:")

    for name, value in list(globals().items()):
        if name.isupper() and value is None:
            print(f"  {name}")
