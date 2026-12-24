# 인식 및 센서 데이터
WORKER = "perception.worker"        # worker_id, worker_x, worker_y
LANE = "perception.lane"            # robot_d, lane_detected
OBSTACLE = "perception.obstacle"    # obstacle_x, obstacle_y, distance
CONE = "perception.cone"            # detected, count, t, cones [{distance, x, y [m], bbox, score}]
ULTRASONIC = "sensor.ultrasonic"    # side_d

# 작업자 추적 및 예측
TRACKING = "tracking.worker"        # worker_id, x, y, vx, vy
PREDICTION = "prediction.worker"    # predicted_x, predicted_y
REIDENT = "reident.worker"          # worker_id, confidence

# 판단 데이터
CUTIN = "decision.cutin"            # active, target_x, target_y, speed
AVOIDANCE = "decision.avoidance"    # active, target_x, target_y, speed
MODE = "decision.mode"              # mode

# 제어 데이터
DRIVE = "control.drive"             # target_x, target_y, speed
STOP = "control.stop"               # stop, reason
