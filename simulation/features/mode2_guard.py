"""모드2 작업자 방호만 실행: 팀의 avoidance_side를 가상 카메라와 가상 모터에 잇는다.

"기능별 실행/모드2 작업자 방호.bat"이 켠다. 위험한 작업자 고르기, 끼어들 자리와 길, 정지는 모두
avoidance_side(coordinate_transform, prediction_side, cutin_side)가 정한다. 라인추종으로 돌아가는 것은 없다.
avoidance_side는 한 번 정지하면 사람이 풀 때까지 멈춰 있다. 여기서는 RESET_AFTER초 뒤에 풀어 다시 시험한다.
화면을 누르고 q = 끝내기, r = 정지 바로 풀기
"""
import time

import cv2
from hailo_yolo import HailoYolo
from Raspbot_Lib import Raspbot  # noqa: F401  launch.py가 부품을 직접 다루는 코드로 알아보게

from features.team import CFG, FrontCamera, Robot, Window, load, processor

SET = CFG["FEATURES"]["GUARD"]
MODES = {"NORMAL": "위험한 작업자 없음", "CUT_IN": "끼어드는 중", "HOLD": "막는 자리에 도착해 방호 중",
         "RELEASE": "방호 끝", "STOP": "정지"}
REASONS = {
    "insufficient_guard_space": "작업자와 라인 사이에 로봇이 들어갈 자리가 없음",
    "backward_speed_unmeasured": "뒤로 가야 하는데 후진 속도를 아직 재지 않음 (avoidance_side/config.py)",
    "no_calibrated_clear_path": "부딪히지 않고 갈 길이 없음",
    "current_clearance_violation": "작업자와 너무 가까움",
    "predicted_clearance_violation": "막는 자리가 작업자와 너무 가까움",
    "other_worker_clearance_violation": "다른 작업자와 너무 가까움",
    "road_boundary_clearance": "로봇이 라인에 너무 가까움",
    "both_lane_edges_required": "양쪽 라인이 모두 보여야 함",
    "robot_not_aligned_with_lane": "로봇이 라인과 나란하지 않음",
    "id_change_or_gap": "보던 작업자가 바뀌었거나 잠깐 놓침",
    "stale_or_unsynchronized_snapshot": "영상 처리가 너무 늦음",
    "line_crossed": "작업자가 라인을 넘음",
}


def make_bridge(cfg, transform, prediction, cutin):
    """팀의 판단 묶음. 팀 설정에 아직 비어 있는 값(작업자 반경, 여유)은 config.yaml의 값을 쓴다."""
    line, side = cfg.LEFT_TAPE_OUTER_Y, 1           # 왼쪽 라인 너머가 차가 다니는 쪽
    judge = prediction.PredictionSide(line, side, cfg.CLEAR_DISTANCE, cfg.CLEAR_HOLD, SET["MAX_AGE"])
    guard = cutin.CutinSide(line_y=line, road_side=side, robot_length=cfg.ROBOT_LENGTH, robot_width=cfg.ROBOT_WIDTH,
                            worker_radius=SET["WORKER_RADIUS"], margin=SET["MARGIN"], allowance=SET["ALLOWANCE"])
    return transform.CoordinateResultBridge(judge, guard, max_alignment_deg=SET["MAX_ALIGNMENT_DEG"], frame_verified=True)


def move_time(out, step):
    """이번 명령으로 움직일 시간. 지금 가는 방향으로 남은 거리만큼이고, 적어도 팀 계산의 한 걸음(step)이다."""
    axis = 0 if out.control.cmd[0] else 1
    left = abs(out.control.target[axis] - out.robot_position[axis]) / out.control.nominal_speed
    return min(max(left, step), SET["MOVE_MAX"])


def main():
    cfg, transform, prediction, cutin = load("avoidance_side", "config", "coordinate_transform", "prediction_side", "cutin_side")
    coordinate = load("coordinate", "coordinate")[0]
    bridge = make_bridge(cfg, transform, prediction, cutin)
    guard, line = bridge.controller, bridge.controller.line
    robot, window, camera = Robot(), Window("mode2 guard"), FrontCamera()
    sonar, yolo, proc = cutin.RightUltrasonicSensor(), HailoYolo(score_th=SET["PERSON_CONF"]), processor(coordinate, "front")
    stopped_at = None

    def reset():
        guard.reset()
        bridge.prediction.reset()

    try:
        while True:
            frame, t = camera.read(), time.monotonic()
            if frame is None:
                robot.stop()
                continue
            right = sonar.read_cm()
            guard.update_right_warning(right, now_ts=t, set_buzzer=robot.buzzer, set_red_led=robot.led)
            boxes = [(*box, score) for label, score, box in yolo.detect(frame) if label == "person"]
            res = proc.process(frame, boxes, t)
            mode, reason, chosen, cmd = "NORMAL", "", None, (0, 0, 0)
            try:
                people, pose = transform.adapt_coordinate_result(
                    res, line_y=line, road_side=guard.side, camera_origin_offset=(CFG["FRONT_CAM_X"], 0.0))
                people = [p for p in people if p["valid"]]          # 이번 영상에 실제로 보인 사람만
            except ValueError as e:                                 # 라인을 못 봐 좌표를 만들 수 없음
                people, mode, reason = [], "STOP", str(e)
            if people and stopped_at is None:
                out = bridge.update(people, pose, now_ts=time.monotonic(), area_clear=True)
                mode, reason, cmd = out.control.mode, out.control.reason, out.control.cmd
                if mode == "STOP" and not out.valid:
                    reason = out.reason
                chosen = out.selected
            elif not people and stopped_at is None:                 # 볼 사람이 없으면 처음부터 다시 지켜본다
                reset()
            if stopped_at is None and guard.fault:
                stopped_at, stop_reason = time.monotonic(), reason
            if stopped_at is not None:
                mode, reason = "STOP", stop_reason

            x, y, _ = cmd
            if any(cmd):
                seconds = move_time(out, cfg.DT)
                robot.wheels({"FL": x - y, "FR": x + y, "RL": x + y, "RR": x - y}, seconds)
                if seconds < SET["MOVE_MAX"]:       # 거의 다 왔으면 멈춘 뒤의 영상으로 다시 판단한다
                    time.sleep(seconds + SET["SETTLE"])
            else:
                robot.stop()

            view = coordinate.draw_on_image(frame.copy(), res.lane, proc.H)
            for x1, y1, x2, y2, _ in boxes:
                cv2.rectangle(view, (x1, y1), (x2, y2), (0, 220, 0), 2)
            near = "" if chosen is None else f" worker {chosen.distance * 100:.0f}cm"
            key = window.show(view, f"right {'--' if right is None else f'{right:.1f}cm'} | {mode} {reason}{near}")
            if key == "q":
                break
            if stopped_at is not None and (key == "r" or time.monotonic() - stopped_at >= SET["RESET_AFTER"]):
                stopped_at = None
                reset()
            window.log((mode, reason), MODES.get(mode, mode)
                       + (f": {REASONS.get(reason, reason)}" if mode == "STOP" else "")
                       + ("" if chosen is None else f" | 작업자 {chosen.id}번 라인까지 {chosen.distance * 100:.0f}cm, 앞으로 {chosen.x * 100:.0f}cm")
                       + f" | 우측 초음파 {'없음' if right is None else f'{right:.1f}cm'}"
                       + (f" | 모터 앞 {x:+d} 옆 {y:+d}" if any(cmd) else ""))
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()
        sonar.close()
        camera.close()
        yolo.close()


if __name__ == "__main__":
    main()
