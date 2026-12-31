"""모드2 라인추종만 실행: 팀의 auto/driving/auto_drive.py를 가상 카메라와 가상 모터에 잇는다.

"기능별 실행/모드2 라인추종.bat"이 켠다. main/control.py의 AUTO에서 방호를 뺀 것과 같다.
판단은 모두 auto/driving(auto_drive, driving, cone)이 한다.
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
        self.yolo = HailoYolo(SET["CONE_MODEL"], score_th=CFG["DETECTOR"]["CONE_CONF"],
                              labels=[str(i) for i in range(80)] + ["cone"])      # 합친 모델: 0~79 = COCO, 80 = 라바콘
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
            found, n = [d for d in self.yolo.detect(job[1]) if d[0] == "cone"], n + 1
            self.result = job[0], n, found

    def close(self):
        self.stopped.set()
        self.join(3.0)


def main():
    auto_drive, cone = load(".", "auto.driving.auto_drive", "auto.driving.cone")
    coordinate = load("coordinate", "coordinate")[0]
    drive, robot, window = auto_drive.AutoDrive(), Robot(), Window("mode2 line")
    cameras = {1: FrontCamera(), -1: RearCamera()}
    procs = {1: processor(coordinate, "front"), -1: processor(coordinate, "rear")}
    finder, seen = ConeFinder(), 0
    finder.start()
    try:
        while True:
            side = drive.tracker.direction              # 1 = 앞으로, -1 = 뒤로
            frames = {s: c.read() for s, c in cameras.items()}
            if any(f is None for f in frames.values()):
                robot.stop()
                continue
            frame = frames[side]
            finder.ask(side, frame)                     # 라바콘은 진행 방향만 찾는다
            where, n, boxes = finder.result
            boxes = boxes if where == side else []
            results = {s: procs[s].process(cone.hide_cones(f, boxes) if s == side else f, None, time.monotonic())
                       for s, f in frames.items()}
            res = results[side]
            # 예전 거리를 다시 넣지 않도록 새로 찾았을 때만 넘긴다 (cone.py의 쓰는 법)
            near = cone.find_cone(boxes, procs[side].H, res.lane, frame.shape, procs[side].img_size) if n != seen else None
            seen = n
            front, rear = (auto_drive.lane_robot(results[s], s < 0, near if s == side else None) for s in (1, -1))
            values = drive.step(front, rear)
            robot.wheels(values)
            state, alarm = drive.tracker.state, drive.tracker.alarm

            y, psi = res.robot["y"], res.robot["psi_deg"]
            where = f"y {y * 100:+.1f}cm psi {psi:+.1f}" if res.lane.ok else "NO LANE"
            view = coordinate.draw_on_image(frame.copy(), res.lane, procs[side].H)
            for _, _, (x1, y1, x2, y2) in boxes:
                cv2.rectangle(view, (x1, y1), (x2, y2), (0, 140, 255), 2)
            if window.show(view, f"{state} {'FRONT' if side > 0 else 'REAR'} {where}") == "q":
                break
            what = STATES.get(state, state)
            if state == "HOLD":
                what += " (라바콘을 비킬 자리가 없음)" if alarm and res.lane.ok else " (라인이 안 보임)"
            window.log((state, side), f"{'앞으로' if side > 0 else '뒤로'} | {what} | "
                       + (f"차로 가운데에서 {y * 100:+.1f}cm, 각도 {psi:+.1f}도" if res.lane.ok
                          else "라인이 안 보임" if state == "HOLD" else "라인 끝 근처라 반대쪽 카메라로 확인")
                       + f" | 모터 {values}")
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()
        finder.close()
        for c in cameras.values():
            c.close()


if __name__ == "__main__":
    main()
