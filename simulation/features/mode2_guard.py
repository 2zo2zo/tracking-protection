"""모드2 작업자 방호만 실행: 팀의 auto/avoidance_side/guard.py를 가상 카메라와 가상 모터에 잇는다.

"기능별 실행/모드2 작업자 방호.bat"이 켠다. 연결하는 팀 파일은 auto/avoidance_side의 5개다.
  guard(판단 묶음), prediction_side(위험한 작업자), cutin_side(막는 길, 우측 초음파), coordinate_transform(좌표 연결), config(설정)
cutin_side는 같은 폴더의 target_position을, coordinate_transform은 coordinate/coordinate.py를 스스로 부른다.
위험한 작업자 고르기, 막는 자리로 가기, 정지는 모두 SideGuard가 한다. 방호하지 않을 때는 제자리에 서 있다.
SideGuard는 한 번 정지하면 사람이 풀 때까지 멈춰 있다. 여기서는 RESET_AFTER초 뒤에 풀어 다시 시험한다.
화면을 누르고 q = 끝내기, r = 정지 바로 풀기
"""
import time

import cv2
from hailo_yolo import HailoYolo
from Raspbot_Lib import Raspbot  # noqa: F401  launch.py가 부품을 직접 다루는 코드로 알아보게

from features.team import CFG, FrontCamera, Robot, Window, load, on_virtual_robot

SET = CFG["FEATURES"]["GUARD"]
MODES = {"NORMAL": "위험한 작업자 없음", "CUT_IN": "작업자 옆을 막으러 가는 중", "HOLD": "막는 자리에 도착해 방호 중",
         "RELEASE": "방호 끝", "STOP": "정지"}
REASONS = {
    "right_5cm": "오른쪽 5 cm 안에 물체가 있음",
    "already_in_20cm_stop": "작업자가 이미 라인 20 cm 안에 있어 안전하게 접근할 수 없음",
    "no_person_data": "사람 찾기 결과가 끊김",
    "no_lane": "라인이 안 보임",
    "worker_lost": "막던 작업자가 안 보임",
    "outside_work_lane": "로봇이 라인에 너무 가까움",
    "physical_guard_not_verified": "팀 설정(auto/avoidance_side/config.py)의 실물 확인이 끝나지 않아 움직이지 않음",
    "insufficient_guard_space": "횡방향 공간과 종방향 10 cm 안전 간격을 모두 확보할 수 없음",
    "backward_speed_unmeasured": "뒤로 가야 하는데 후진 속도를 아직 재지 않음",
    "no_calibrated_clear_path": "부딪히지 않고 갈 길이 없음",
    "current_clearance_violation": "작업자와 너무 가까움",
    "predicted_clearance_violation": "막는 자리가 작업자와 너무 가까움",
    "other_worker_clearance_violation": "다른 작업자와 너무 가까움",
    "road_boundary_clearance": "로봇이 라인에 너무 가까움",
    "lateral_drift_stop": "로봇이 옆으로 밀려남",
    "invalid_or_blocked_input": "작업자가 라인을 넘었거나 다른 작업자로 바뀜",
}


def make_guard(module, **outputs):
    """팀의 SideGuard. 팀 설정에서 실물을 재고 확인해야 채우는 칸은 가상 로봇일 때만 config.yaml의 값으로 채운다.

    팀 파일은 그대로이고 이 프로그램이 켜져 있는 동안만 바뀐다. 실물 로봇에서는 채우지 않으므로 팀의 잠금이 그대로 걸린다.
    """
    if on_virtual_robot():
        for name, value in SET["TEAM_CONFIG"].items():
            if not hasattr(module.cfg, name):
                raise SystemExit(f"auto/avoidance_side/config.py에 {name}이(가) 없습니다. config.yaml의 FEATURES: GUARD를 확인하세요.")
            setattr(module.cfg, name, value)
        print("가상 로봇이라 팀 설정의 실물 확인 칸을 시험용 값으로 채웠습니다 (config.yaml의 FEATURES: GUARD).", flush=True)
    return module.SideGuard(**outputs)


def main():
    module = load(".", "auto.avoidance_side.guard")[0]
    cutin, transform = load("auto/avoidance_side", "cutin_side", "coordinate_transform")
    coordinate = transform.load_coordinate_provider()
    H, size = transform.load_front_calibration()
    robot, window, camera = Robot(), Window("mode2 guard"), FrontCamera()
    guard = make_guard(module, set_led=robot.led, set_buzzer=robot.buzzer)
    sonar = cutin.RightUltrasonicSensor()
    yolo = HailoYolo(SET["PERSON_MODEL"], score_th=SET["PERSON_CONF"], labels=["person"] + [str(i) for i in range(1, 81)])     # 합친 모델: 0 = 사람
    proc = coordinate.CoordinateProcessor(H=H, img_size=size)
    stopped_at, stop_reason = None, ""
    try:
        while True:
            frame = camera.read()
            if frame is None:
                robot.stop()
                continue
            boxes = [(*box, score) for label, score, box in yolo.detect(frame) if label == "person"]
            res = proc.process(frame, boxes, time.monotonic())
            right = sonar.read_cm()
            out = guard.step({**res.to_dict(), "t": res.t}, None, 1, None if right is None else right / 100)
            values = out[0] if out else [0] * 4         # None = 방호할 일이 없음
            if guard.mode == "STOP":
                robot.stop()
                values = [0] * 4
            else:
                robot.wheels(values)

            mode, reason, now = guard.mode, guard.why, time.monotonic()
            if reason != "latched_stop":
                stop_reason = reason
            reason = stop_reason                        # 멈춰 있는 동안에도 처음 멈춘 이유를 보여 준다
            view = coordinate.draw_on_image(frame.copy(), res.lane, proc.H)
            for x1, y1, x2, y2, _ in boxes:
                cv2.rectangle(view, (x1, y1), (x2, y2), (0, 220, 0), 2)
            key = window.show(view, f"right {'--' if right is None else f'{right:.1f}cm'} | {mode} {reason}")
            if key == "q":
                break
            stopped_at = (stopped_at or now) if guard.cut.fault else None
            if stopped_at and (key == "r" or now - stopped_at >= SET["RESET_AFTER"]):
                stopped_at = None
                guard.reset()
            seen = [w for w in res.workers if w.src == "meas" and w.in_lane]
            near = max(seen, key=lambda w: w.y, default=None)       # 화면 표시용: 왼쪽 라인에 가장 가까운 사람
            window.log((mode, reason), MODES.get(mode, mode)
                       + (f": {REASONS.get(reason, reason)}" if mode == "STOP" else "")
                       + ("" if near is None else f" | 작업자 {near.id}번 라인까지 {(module.cfg.LEFT_TAPE_OUTER_Y - near.y) * 100:.0f}cm, 앞으로 {near.x * 100:.0f}cm")
                       + f" | 우측 초음파 {'없음' if right is None else f'{right:.1f}cm'}"
                       + (f" | 모터 {values}" if any(values) or mode == "STOP" else ""))
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()
        sonar.close()
        camera.close()
        yolo.close()


if __name__ == "__main__":
    main()
