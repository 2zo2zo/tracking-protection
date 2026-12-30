# 모드 2 방호(auto/avoidance_side) 후진 테스트 — main 없이 후방 카메라 좌표와 guard.py만 연결해서 실행 (전진은 avoidance_side_test.py)
#
# 동작: 가만히 서 있다가, 뒤에 왼쪽 테이프에 가까운 작업자가 있으면 처음 있던 줄로 곧장 후진해서 그 옆에 섬 (라인 추적은 안 함)
#
# 실행: 이 파일을 열고 F5 (또는 python3 test_code/avoidance_side_rear_test.py)
#   로봇(Raspbot_Lib 있음)이면 실제로 후진하고, PC면 가상 로봇과 가상 작업자로 실행함
#   옵션 (안 써도 됨)
#     --sim        로봇에서도 가상 실행만 (바퀴 안 움직임)
#     --no-window  화면 없이 실행 (터미널에만 나옴)
#
# 화면: 오른쪽 = 후방 카메라 (방호 판단에 씀), 아래 = 상태와 이유. 화면을 누르고 q = 종료, r = 멈춘 것 풀기
# 주의: 임시값은 정지 거리를 0으로 침. 처음엔 바퀴를 띄우고, 다음엔 사람 대신 모형으로 확인. Ctrl+C를 누르면 정지.
import argparse
import importlib.util
import math
import os
import signal
import sys
import time

import cv2

import avoidance_side_test as base      # 화면, 실행 순서, 가상 로봇을 같이 씀
import cutin_test

cfg, LINE_Y = base.cfg, base.LINE_Y
# 후방 카메라에 필요한 임시값. 카메라 위치는 simulation/config.yaml의 REAR_CAM_X (로봇 중심에서 뒤로 8.65cm)
base.TEMP.update(REAR_CAMERA_OFFSET_X=-0.0865, REAR_CALIBRATION_USES_ROTATED_IMAGE=True, REAR_COORDINATE_FRAME_VERIFIED=True)


class Robot(base.Robot):
    """실제 로봇. 후방 카메라로만 봄."""

    def __init__(self):
        super().__init__()
        if not self.rear:
            self.close()
            raise SystemExit("후방 카메라가 없어서 후진 테스트를 할 수 없음")

    def open_rear(self):
        cutin_test.Robot.open_rear(self)

    def data(self):
        self.shot = cv2.rotate(self.rear_cam.capture_array(), cv2.ROTATE_180)      # 카메라가 거꾸로 달려 있음
        t = time.monotonic() - self.t0
        self.boxes = self.detect(self.shot)
        self.res = self.rear_proc.process(self.shot, self.boxes, t)
        return {**self.res.to_dict(), "t": self.t0 + t}      # 시간은 guard와 같은 time.monotonic()으로

    def front_image(self):
        return None

    def rear_image(self):
        img = self.shot.copy()
        self.coord.draw_on_image(img, self.res.lane, self.rear_proc.H)
        for b in self.boxes:
            cv2.rectangle(img, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 220, 0), 3)
        for w in self.res.workers:
            if w.src == "meas" and w.u is not None and self.res.lane.ok:      # 뒤를 보므로 y의 좌우가 반대
                cv2.putText(img, f"{(LINE_Y + w.y) * 100:.0f}cm", (max(0, int(w.u) - 50), min(int(w.v) + 45, 710)), base.FONT, 1.5, (0, 0, 255), 3)
        return img


class Virtual(base.Virtual):
    """PC 가상 로봇. 전진용과 같은 장면을 앞뒤만 뒤집음: 작업자가 뒤 1.2 m에 있음."""

    def __init__(self):
        super().__init__()
        self.wx = -self.wx

    def data(self):
        self.x, self.wx = -self.x, -self.wx              # 부모는 작업자가 앞에 있다고 보고 계산함 → 잠깐 앞뒤를 뒤집어 맡김
        self.psi, self.values = -self.psi, [-v for v in (self.values[1], self.values[0], self.values[3], self.values[2])]
        try:
            d = super().data()
        finally:
            self.x, self.wx, self.psi = -self.x, -self.wx, -self.psi
        for w in d["workers"]:                           # 후방 카메라 기준으로 (거리는 카메라부터, 좌우는 반대)
            w.update(x=cfg.REAR_CAMERA_OFFSET_X - (self.wx - self.x), y=-w["y"], vy=-w["vy"])
        d["robot"].update(y=-self.y, psi_deg=math.degrees(self.psi))
        return d


def main():
    ap = argparse.ArgumentParser(description="모드 2 방호(auto/avoidance_side) 후진 테스트")
    ap.add_argument("--sim", action="store_true", help="로봇에서도 가상 실행만")
    ap.add_argument("--no-window", action="store_true", help="화면 없이 실행")
    a = ap.parse_args()
    window = not a.no_window and (os.name == "nt" or bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")))
    if a.sim or importlib.util.find_spec("Raspbot_Lib") is None:
        print("가상 실행 (바퀴 안 움직임)")
        print("상태 순서:", " → ".join(base.run(Virtual(), window, -1)))
        return 0
    for name in ("SIGTERM", "SIGHUP"):                    # 터미널 창을 닫아도 정지하게
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: sys.exit(1))
    try:
        dev = Robot()
        print("실제 로봇: 3초 뒤 시작. 뒤로 움직임 (정지: Ctrl+C)", flush=True)
        time.sleep(3)
        base.run(dev, window, -1)
    except KeyboardInterrupt:
        print("정지")
    return 0


if __name__ == "__main__":
    sys.exit(main())
