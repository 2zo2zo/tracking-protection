# 인식 및 센서 데이터
WORKERS = "perception.workers"        # workers [{id, x, y}]
LANE = "perception.lane"            # robot_y, robot_d, lane_detected
CAR = "perception.car"              # car_x, car_y, car_d, car_bbox, car_score
CONES = "perception.cones"            # cones [{x, y, d, bbox, score}]
ULTRASONICS = "sensor.ultrasonics"    # side_f, side_d

# 작업자 추적 및 예측
TARGET = "tracking.target"        # target_id, target_x, target_y, target_vx, target_vy, target_src

# 판단 데이터
MODE = "decision.mode"              # mode(STOP, MANUAL, AUTO)
