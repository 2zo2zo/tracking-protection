"""모드2 라인추종만 실행: 팀의 auto/driving/driving.py를 가상 카메라와 가상 모터에 잇는다.

"기능별 실행/모드2 라인추종.bat"이 켠다. 판단은 모두 driving.py(LineTracker)와 cone.py가 한다.
화면을 누르고 q = 끝내기
"""
import threading
import time

import cv2
from hailo_yolo import HailoYolo
from Raspbot_Lib import Raspbot  # noqa: F401  launch.py가 부품을 직접 다루는 코드로 알아보게

from features.team import CFG, FrontCamera, RearCamera, Robot, Window, load, processor

SET = CFG["FEATURES"]["LINE"]
STATES = {"DRIVE": "라인을 따라 주행", "ALIGN_LAT": "라인과의 간격 맞추기", "ALIGN_YAW": "방향 맞추기",
          "AVOID": "라바콘 옆으로 비키기", "PASS": "라바콘 옆을 지나가기", "HOLD": "정지", "RETURN": "라인으로 복귀"}


class ConeFinder(threading.Thread):
    """가장 새 화면에서 라바콘을 찾는다. 주행 계산이 기다리지 않게 따로 돈다."""

    def __init__(self):
        super().__init__(daemon=True)
        self.yolo = HailoYolo(SET["CONE_MODEL"], score_th=CFG["DETECTOR"]["CONE_CONF"], labels=["cone"])
        self.lock, self.job, self.result, self.stopped = threading.Lock(), None, (None, 0, []), threading.Event()

    def ask(self, side, frame):
        with self.lock:
            self.job = side, frame

    def run(self):
        n = 0
        while not self.stopped.is_set():
            with self.lock:
                job, self.job = self.job, None
            if job is None:
                self.stopped.wait(0.005)
                continue
            found, n = self.yolo.detect(job[1]), n + 1
            self.result = job[0], n, found

    def close(self):
        self.stopped.set()
        self.join(3.0)


def lane_robot(res, rear, cone):
    """좌표 계산 결과 -> driving.py의 입력. x_far = 따라가는 왼쪽 라인이 보이는 가장 먼 거리."""
    points = res.lane.pts_right if rear else res.lane.pts_left      # 뒤를 보면 왼쪽 라인이 오른쪽에 보인다
    return {**res.robot, "cone": cone, "x_far": float(points[:, 1].max()) if points is not None and len(points) else None}


def main():
    driving, cone = load("auto/driving", "driving", "cone")
    coordinate = load("coordinate", "coordinate")[0]
    for name, value in SET["DRIVING"].items():      # 파일은 그대로 두고 실행하는 동안만 바꾼다
        print(f"driving.py의 {name}: {getattr(driving, name)} 대신 {value}을(를) 씁니다 (config.yaml의 FEATURES: LINE).")
        setattr(driving, name, value)
    tracker, robot, window = driving.LineTracker(), Robot(), Window("mode2 line")
    cameras = {1: FrontCamera(), -1: RearCamera()}
    procs = {1: processor(coordinate, "front"), -1: processor(coordinate, "rear")}
    finder, seen, last = ConeFinder(), 0, time.monotonic()
    finder.start()
    try:
        while True:
            side = tracker.direction                    # 진행 방향의 카메라만 본다
            frame = cameras[side].read()
            if frame is None:
                robot.stop()
                continue
            finder.ask(side, frame)
            where, n, boxes = finder.result
            boxes = boxes if where == side else []
            res = procs[side].process(cone.hide_cones(frame, boxes), None, time.monotonic())
            # 예전 거리를 다시 넣지 않도록 새로 찾았을 때만 넘긴다 (cone.py의 쓰는 법)
            near = cone.find_cone(boxes, procs[side].H, res.lane, frame.shape, procs[side].img_size) if n != seen else None
            seen = n
            data = lane_robot(res, side < 0, near)
            now = time.monotonic()
            cmd, status = tracker.update(*((data, None) if side > 0 else (None, data)), dt=now - last)
            last = now
            robot.wheels(driving.to_pwm(cmd))

            y, psi = res.robot["y"], res.robot["psi_deg"]
            where = f"y {y * 100:+.1f}cm psi {psi:+.1f}" if status.lane_ok else "NO LANE"
            view = coordinate.draw_on_image(frame.copy(), res.lane, procs[side].H)
            for _, _, (x1, y1, x2, y2) in boxes:
                cv2.rectangle(view, (x1, y1), (x2, y2), (0, 140, 255), 2)
            if window.show(view, f"{status.state} {'FRONT' if side > 0 else 'REAR'} {where}") == "q":
                break
            what = STATES.get(status.state, status.state)
            if status.state == "HOLD":
                what += " (라바콘을 비킬 자리가 없음)" if status.alarm and status.lane_ok else " (라인이 안 보임)"
            window.log((status.state, side), f"{'앞으로' if side > 0 else '뒤로'} | {what} | "
                       + (f"차로 가운데에서 {y * 100:+.1f}cm, 각도 {psi:+.1f}도" if status.lane_ok else "라인 없음")
                       + f" | 속도 앞 {cmd.vx:+.2f} 옆 {cmd.vy:+.2f} m/s")
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()
        finder.close()
        for c in cameras.values():
            c.close()


if __name__ == "__main__":
    main()
