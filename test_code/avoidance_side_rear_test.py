# 모드 2 방호(auto/avoidance_side) 후진 테스트 — main 없이 후방 카메라 좌표와 guard.py만 연결해서 실행 (전진은 avoidance_side_test.py)
#
# 동작: 시작하면 처음 있던 줄로 곧장 후진하다가, 뒤에 왼쪽 테이프에 가까운 작업자가 있으면 그 옆에 섬. 그 뒤로는 작업자가 떠나도 계속 정지 (r = 다시 출발)
#   후방 카메라로 테이프를 보며 방향을 바로잡고, 테이프가 안 보이면 멈춤
#
# 실행: 이 파일을 열고 F5 (또는 python3 test_code/avoidance_side_rear_test.py)
#   로봇(Raspbot_Lib 있음)이면 3초 뒤 실제로 후진하고, PC면 가상 로봇과 가상 작업자로 실행함
#   옵션 (안 써도 됨)
#     --preview    로봇에서 바퀴를 멈춘 채 후방 차선 피팅만 점검
#     --sim        로봇에서도 가상 실행만 (바퀴 안 움직임)
#     --no-window  화면 없이 실행 (터미널에만 나옴)
#
# 화면: 오른쪽 = 후방 카메라 및 피팅 진단, 아래 = 상태와 이유. 화면을 누르고 q = 종료, r = 멈춘 것 풀기 (다시 후진함)
#   --preview 화면에서는 s = 오버레이 없는 후방 프레임 저장, q = 종료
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
        lane = self.res.lane
        self.coord.draw_on_image(img, lane, self.rear_proc.H, lane_debug=True)
        robot = self.res.robot
        diagnostics = (
            self.coord.lane_debug_text(lane),
            f"points L/R: {lane.n_left}/{lane.n_right}; raw fits L/R: "
            f"{int(lane.raw_left is not None)}/{int(lane.raw_right is not None)}",
            f"robot ok={robot['ok']} y={robot['y']} psi={robot['psi_deg']} "
            f"frame={img.shape[1]}x{img.shape[0]} calib={self.rear_proc.img_size}",
        )
        for i, text in enumerate(diagnostics):
            y = 35 + 34 * i
            cv2.putText(img, text, (16, y), base.FONT, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, text, (16, y), base.FONT, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        for b in self.boxes:
            cv2.rectangle(img, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 220, 0), 3)
        for w in self.res.workers:
            if w.src == "meas" and w.u is not None and self.res.lane.ok:      # 뒤를 보므로 y의 좌우가 반대
                cv2.putText(img, f"{(LINE_Y + w.y) * 100:.0f}cm", (max(0, int(w.u) - 50), min(int(w.v) + 45, 710)), base.FONT, 1.5, (0, 0, 255), 3)
        return img


def back_up():
    """막을 작업자가 없을 때의 후진 명령. 처음 본 줄(차선에서의 y)을 따라 곧장 뒤로 감. 테이프가 안 보이면 None (서 있기)."""
    pwm, speed = cfg.BACKWARD_SPEED_CALIBRATION[0]
    line = None

    def step(data):
        nonlocal line
        if not data or data["robot"]["ok"] is not True:
            return None
        if line is None:
            line = -data["robot"]["y"]                   # 뒤를 보므로 y의 좌우가 반대
        return base.side_guard.SideGuard._straighten(([-pwm] * 4, (-speed, 0.0)), data, line, -1)
    return step


def fit_preview(dev, window=True):
    """Show rear lane-fit diagnostics without invoking the guard or driving."""
    last_print = 0.0
    dev.wheels([0] * 4)
    try:
        while True:
            dev.data()
            lane, robot = dev.res.lane, dev.res.robot
            points = f"points L/R={lane.n_left}/{lane.n_right}"
            fits = f"raw fits L/R={int(lane.raw_left is not None)}/{int(lane.raw_right is not None)}"
            pose = f"robot ok={robot['ok']} y={robot['y']} psi={robot['psi_deg']}"
            if window:
                lines = (
                    "FIT PREVIEW ONLY - WHEELS HELD STOPPED",
                    dev.coord.lane_debug_text(lane),
                    f"{points}; {fits}",
                    pose,
                )
                cv2.imshow("avoidance_side_rear_fit", base.render(dev, lines, (0, 255, 255)))
                key = cv2.waitKey(1) & 0xFF
                if key == ord("s"):
                    timestamp = time.strftime("%Y%m%d_%H%M%S")
                    filename = f"rear_raw_{timestamp}_{time.time_ns() % 1_000_000_000:09d}.png"
                    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), filename)
                    if not cv2.imwrite(path, dev.shot):
                        raise OSError(f"후방 원본 프레임 저장 실패: {path}")
                    print(f"오버레이 없는 후방 프레임 저장: {path}", flush=True)
                elif key == ord("q"):
                    break
            elif time.monotonic() >= last_print:
                print(dev.coord.lane_debug_text(lane), points, fits, pose, flush=True)
                last_print = time.monotonic() + 1.0
    finally:
        dev.wheels([0] * 4)
        dev.close()
        if window:
            cv2.destroyAllWindows()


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
    ap.add_argument("--preview", action="store_true", help="바퀴를 멈춘 채 후방 차선 피팅만 점검")
    ap.add_argument("--sim", action="store_true", help="로봇에서도 가상 실행만")
    ap.add_argument("--no-window", action="store_true", help="화면 없이 실행")
    a = ap.parse_args()
    window = not a.no_window and (os.name == "nt" or bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")))
    if a.sim or importlib.util.find_spec("Raspbot_Lib") is None:
        print("가상 실행 (바퀴 안 움직임)")
        print("상태 순서:", " → ".join(base.run(Virtual(), window, -1, back_up(), stay=True)))
        return 0
    for name in ("SIGTERM", "SIGHUP"):                    # 터미널 창을 닫아도 정지하게
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: sys.exit(1))
    try:
        dev = Robot()
        if a.preview:
            print("실물 후방 피팅 미리보기 (바퀴 정지 유지, 종료: q)", flush=True)
            fit_preview(dev, window)
        else:
            print("실제 로봇: 3초 뒤 시작. 뒤로 움직임 (정지: Ctrl+C)", flush=True)
            time.sleep(3)
            base.run(dev, window, -1, back_up(), stay=True)
    except KeyboardInterrupt:
        print("정지")
    return 0


if __name__ == "__main__":
    sys.exit(main())
