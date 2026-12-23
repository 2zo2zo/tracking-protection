# 끼어들기 상수 (실측으로 조정하는 값은 이 파일만 고치면 됨)

# 변수
LANE_MARGIN = 0.15    # 위협거리 기준 [m]
FAST_SPEED = 0.5      # 끼어들 때 과속 속도 [m/s]
NORMAL_SPEED = 0.2    # 방호 때 평소 속도 [m/s]
LANE_OK_FRAMES = 3    # 차선 유실 후 정지를 풀기 위한 연속 정상 인식 프레임 수
RETURN_GAP = 0.15     # 복귀 조건: 작업자가 로봇 오른쪽(차선 반대쪽)으로 이 거리 초과 [m]
RETURN_FRAMES = 3     # 복귀 조건이 이만큼 연속이어야 복귀
EPS = 1e-9            # 계산 오차 무시용 : 부동소수점을 15cm 초과로 보지 않게
RETURN_MARGIN = 0.03  # 복귀 목표 여유 : 차선 15cm를 확실히 넘도록 [m]
RETURN_Y = -(LANE_MARGIN + RETURN_MARGIN)   # 복귀 목표 y (-0.18)
WORKER_LOST_FRAMES = 30  # 끼어들기·방호 중 작업자를 이만큼 연속 놓치면 복귀 (15 fps면 약 2 s)

# 옆 방호 변수 (임시값 — 실제 로봇 폭·센서 위치에 맞춰 조정)
SIDE_OFFSET = 0.15    # 작업자 중심 → 로봇 중심 왼쪽 간격 [m]
SIDE_DETECT = 0.30    # 오른쪽 초음파가 이 거리 이내면 작업자가 옆에 있음 [m]
GUARD_SIDE_D = 0.05   # 방호 중 유지할 초음파 거리 (로봇 오른쪽 면 ↔ 작업자) [m]
HANDOFF_X = 0.50      # 카메라가 마지막으로 본 작업자 x가 이 이내면 바로 앞까지 다가온 것 [m]

# 작업자 추적 (칼만 필터, 축별) — 카메라 잡음·가속 잡음은 coordinate.py TRACK 값
KF_Q_ACC = 1.0               # 가속도 잡음 [m/s^2] (TRACK q_acc)
KF_CAM_R_LAT = (0.03, 0.02)  # 카메라 옆(y) 잡음 표준편차 = a + b·d, d = 작업자 x [m] (TRACK r_x)
KF_CAM_R_FWD = (0.05, 0.06)  # 카메라 앞(x) 잡음 표준편차 = a + b·d² [m] (TRACK r_y)
SIDE_NOISE = 0.02            # 초음파 잡음 표준편차 [m] (임시값 — 실측 필요)
GATE_CAM = 13.8              # 카메라 걸러내기 기준 (마할라노비스², 2축 99.9%, TRACK gate_chi2)
GATE_SIDE = 10.83            # 초음파 걸러내기 기준 (마할라노비스², 1축 99.9%)
KF_MAX_DT = 1.5              # 프레임 사이가 이보다 길면 추적 필터를 지움 [s] (TRACK max_lost)
