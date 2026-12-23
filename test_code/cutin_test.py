# 끼어들기(cutin.py) 테스트 — main·PPC 없이 cutin.py만 연결해서 실행
#
# 차선 = 위험한 쪽인 왼쪽 빨간 테이프 (로봇·작업자는 그 오른쪽)
# 동작: 저속 직진 → 작업자가 차선 20cm 이내면 cutin.py가 주행 명령을 냄 → 해제되면 다시 저속 직진
#
# 실행: 이 파일을 열고 F5 (또는 python3 test_code/cutin_test.py)
#   로봇(Raspbot_Lib 있음)이면 실제로 주행하고, PC면 가상으로 실행함
#   옵션 (안 써도 됨)
#     --sim      로봇에서도 가상 실행만 (바퀴 안 움직임)
#     --walk     (PC만) 작업자가 앞으로 걷는 속도 [m/s], 기본 0.05
#     --tracing  "모듈:함수" (frame → 사람 박스 리스트). 없으면 키트의 hailo_yolo로 "person"을 찾음
#
# 로봇 실행 전 준비
#   - 카메라 보정은 필요 없음 (아래 CAM_ 값 사용, coordinate/calib.npz가 있으면 그 파일을 씀)
#   - 카메라 방향은 camera1~3.png를 찍을 때(pan 0, tilt 21)와 같아야 함
#   - 키트 설치가 끝난 로봇의 터미널에서 실행 (~/venv가 Raspbot_Lib, hailo_yolo를 찾아 줌)
#   - 초음파가 로봇 오른쪽을 보고 있어야 함
# 주의: 처음엔 바퀴를 띄우고 확인. Ctrl+C를 누르면 정지.
import argparse
import importlib.util
import math
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # 레포 최상위
from manual.cutin.config import NORMAL_SPEED, SIDE_BODY
from manual.cutin.cutin import CutIn

LOOKAHEAD = 0.30     # 목표 x가 없을 때 앞쪽 목표 거리 [m]
PSI_GAIN = 0.30      # 차선과 나란하게 맞추는 회전 세기 [바퀴 m/s per rad]
PSI_MAX = 0.10       # 회전에 쓰는 바퀴 속도 한계 [m/s]
# 차선 색: 빨간 테이프 (coordinate.py의 노란색 조건 대신 씀). OpenCV HSV, 빨간색은 색상 0 근처와 179 근처 두 곳
RED_H = 8            # 색상 0~8, 171~179를 빨간색으로 봄. 피부가 차선으로 잡히면 줄임
RED_S, RED_V = 110, 55   # 이보다 흐리거나 어두우면 빨간색으로 안 봄. 테이프를 못 찾으면 낮춤
WHITE_FLOOR = True   # True = 흰 판 바로 옆의 빨간색만 차선으로 봄. 바닥이 흰색이 아니면 False
# 카메라 기본 보정값: camera1~3.png의 노란 테이프로 추정 (640x480). 옆 거리는 잘 맞고, 앞 거리는 대략값
CAM_F = 600          # 초점 거리 [px]. 앞 거리가 실제보다 멀게 나오면 줄이고, 가깝게 나오면 키움
CAM_H = 0.11         # 카메라 높이 [m]
CAM_HORIZON = 235    # 지평선이 보이는 화면 세로 위치 [px]
LOW_PWM = 80         # 저속(NORMAL_SPEED)일 때 모터값 (0~255). 너무 느리거나 안 움직이면 올림. 과속은 같은 비율로 200


def wheel_speeds(tx, dy, speed, psi):
    """차선 기준 목표 방향(앞 tx, 왼쪽 dy)과 속도 → 바퀴 속도 [m/s] (좌전, 좌후, 우전, 우후)."""
    dist = math.hypot(tx, dy)
    if speed == 0 or dist < 1e-6:
        return [0.0] * 4
    lx, ly = speed * tx / dist, speed * dy / dist
    vx = math.cos(psi) * lx + math.sin(psi) * ly          # 차선 기준 → 로봇 기준
    vy = -math.sin(psi) * lx + math.cos(psi) * ly
    w = max(-PSI_MAX, min(PSI_MAX, -PSI_GAIN * psi))
    return [vx - vy - w, vx + vy - w, vx + vy + w, vx - vy + w]


def red_mask(bgr):
    """빨간 테이프인 픽셀만 255."""
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, (0, RED_S, RED_V), (RED_H, 255, 255)) | \
        cv2.inRange(hsv, (179 - RED_H, RED_S, RED_V), (179, 255, 255))


def default_calib(yaw_deg):
    """calib.npz 없이 쓰는 변환 행렬 (화면 px → 바닥 m). yaw_deg = 카메라가 왼쪽으로 틀어져 달린 각도."""
    import numpy as np
    p, a = math.atan((240 - CAM_HORIZON) / CAM_F), math.radians(yaw_deg)
    ray = np.array([[1 / CAM_F, 0, -320 / CAM_F], [0, 1 / CAM_F, -240 / CAM_F], [0, 0, 1]])
    floor = np.array([[CAM_H, 0, 0], [0, -CAM_H * math.sin(p), CAM_H * math.cos(p)], [0, math.cos(p), math.sin(p)]])
    turn = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    return turn @ floor @ ray


class Robot:
    """실제 로봇: 카메라 + coordinate.py + 모터 (초음파는 cutin이 직접 읽음)."""
    side = None

    def __init__(self, source, tracing):
        import cv2
        import coordinate.coordinate as coord
        from coordinate.coordinate import CALIB_FILE, CAMERA, Camera, CoordinateProcessor
        from Raspbot_Lib import Raspbot
        self.yolo = None
        if tracing:
            mod, fn = tracing.split(":")
            self.detect = getattr(importlib.import_module(mod), fn)
        else:
            from hailo_yolo import HailoYolo
            yolo = self.yolo = HailoYolo(score_th=0.5)     # 사람을 학습한 YOLOv8 (키트 기본 모델)
            self.detect = lambda f: [(*box, score) for label, score, box in yolo.detect(f) if label == "person"]
        self.lane_y = coord.LANE_WIDTH / 2                # 왼쪽 테이프 y (가운데가 0)
        coord.tape_mask_hsv = red_mask                    # 이 테스트에서만 차선 색을 빨간색으로
        coord.TAPE_COLOR["near_board"] = WHITE_FLOOR
        self.t0 = time.monotonic()
        if Path(CALIB_FILE).exists():
            self.proc = CoordinateProcessor()
        else:
            print("calib.npz 없음 → 기본 보정값 사용 (앞 거리는 대략값)")
            self.proc = CoordinateProcessor(H=default_calib(CAMERA["mount_yaw_deg"]), img_size=(640, 480))
        self.cam = Camera(source, *self.proc.img_size)
        if self.cam.cap is not None:
            self.cam.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # 밀린 옛날 프레임을 쓰지 않게
        self.bot = Raspbot()

    def read(self):
        """(시간, 로봇 y, 로봇 각도, 작업자들 {id: (x, y)}, 대표 작업자 id). 영상이 끝나면 None."""
        frame = self.cam.read()
        if frame is None:
            return None
        t = time.monotonic() - self.t0
        res = self.proc.process(frame, self.detect(frame), t)
        ok = res.robot["ok"]
        return (t, res.robot["y"] if ok else None, math.radians(res.robot["psi_deg"]) if ok else 0.0,
                {w.id: (w.x, w.y) for w in res.workers}, res.primary.id if res.primary else None)

    def wheels(self, speeds):
        pwm = [v / NORMAL_SPEED * LOW_PWM for v in speeds]
        k = min(1.0, 255 / max(1.0, *map(abs, pwm)))      # 255를 넘으면 네 바퀴를 같은 비율로 줄임 (방향 유지)
        for m, v in enumerate(pwm):
            self.bot.Ctrl_Muto(m, int(v * k))

    def close(self):
        self.wheels([0] * 4)
        self.cam.release()
        if self.yolo is not None:
            self.yolo.close()


class Sim:
    """PC 가상 로봇: 작업자가 차선으로 다가왔다가(2초~) 다시 멀어짐(9초~)."""
    DT = 1 / 15
    lane_y = 0.29                                         # 왼쪽 테이프 y

    def __init__(self, walk, seconds=20):
        self.t, self.end, self.walk, self.seen = 0.0, seconds, walk, 0.0
        self.x, self.y, self.psi = 0.0, self.lane_y - 0.35, math.radians(3)
        self.wx, self.wy = 1.2, self.lane_y - 0.40

    def read(self):
        if self.t >= self.end:
            return None
        dx = self.wx - self.x
        if dx > 0.35:                                     # 카메라는 앞 0.35 m부터 보임
            self.seen = self.t
        cam = dx >= 0 and self.t - self.seen <= 1.5       # 안 보여도 coordinate.py가 1.5초 예측
        return (self.t, self.y, self.psi, {1: (dx, self.wy)} if cam else {}, 1 if cam else None)

    def side(self):
        """가짜 오른쪽 초음파: 로봇 오른쪽 면 ↔ 작업자."""
        d = self.y - self.wy - SIDE_BODY
        return d if abs(self.wx - self.x) < 0.15 and d >= 0 else None

    def wheels(self, speeds):
        fl, rl, fr, rr = speeds
        vx, vy, w = (fl + rl + fr + rr) / 4, (-fl + rl + fr - rr) / 4, (-fl - rl + fr + rr) / 4
        self.x += (math.cos(self.psi) * vx - math.sin(self.psi) * vy) * self.DT
        self.y += (math.sin(self.psi) * vx + math.cos(self.psi) * vy) * self.DT
        self.psi += w / 0.15 * self.DT
        goal = self.lane_y - (0.18 if 2 < self.t < 9 else 0.55)         # 작업자 옆 이동 0.15 m/s
        self.wy += max(-0.15 * self.DT, min(0.15 * self.DT, goal - self.wy)) if self.t > 2 else 0
        self.wx += self.walk * self.DT
        self.t += self.DT

    def close(self):
        pass


def run(dev):
    """매 프레임: 측정 → cutin 판단 → 주행. 지나간 상태 목록을 돌려줌."""
    home_y, states, shown, next_log, cut = None, [], None, 0.0, None
    try:
        cut = CutIn(dev.side)
        while (m := dev.read()) is not None:
            t, y, psi, workers, primary = m
            wid = cut.target_id if cut.active and cut.target_id is not None else primary
            wx, wy = workers.get(wid, (None, None))
            robot_d = None if y is None else dev.lane_y - y   # 화면 표시용 (차선을 넘으면 음수)
            worker_d = None if wy is None else dev.lane_y - wy
            cmd = cut.update(wx, wy, worker_d, y, t, wid if wx is not None else None)

            if home_y is None:
                home_y = y                                # 저속 직진 때 유지할 위치 = 출발 위치
            if cmd is None:                               # cutin 꺼짐 → 저속 직진
                tx, ty, speed = LOOKAHEAD, home_y, NORMAL_SPEED
            else:                                         # cutin 켜짐(또는 차선 유실 정지)
                tx, ty, speed = cmd.target_x, cmd.target_y, cmd.speed
                tx = LOOKAHEAD if tx is None else tx
            stop = speed == 0 or ty is None or y is None
            dev.wheels([0.0] * 4 if stop else wheel_speeds(tx, ty - y, speed, psi))

            if not states or states[-1] != cut.state:
                states.append(cut.state)
            if shown != cut.state or t >= next_log:       # 상태가 바뀔 때 + 0.5초마다
                cm = lambda v: "  -- " if v is None else f"{v * 100:5.1f}"
                print(f"{t:8.2f}s {cut.state:6} 로봇-차선 {cm(robot_d)} 작업자-차선 {cm(worker_d)} "
                      f"작업자 앞 {cm(wx)} 초음파 {cm(cut.side_d)} cm | {'정지' if stop else f'{speed:.1f} m/s'}", flush=True)
                shown, next_log = cut.state, t + 0.5
    finally:
        dev.close()                                       # 오류·Ctrl+C에도 반드시 정지
        if cut is not None:
            cut.close()                                   # 초음파 끄기
    return states


def main():
    ap = argparse.ArgumentParser(description="cutin.py 테스트")
    ap.add_argument("--sim", action="store_true", help="로봇에서도 가상 실행만")
    ap.add_argument("--walk", type=float, default=0.05, help="PC 가상 작업자가 앞으로 걷는 속도 [m/s]")
    ap.add_argument("--source", default="0", help='카메라 번호 또는 "picam"')
    ap.add_argument("--tracing", help='"모듈:함수" (frame → 사람 박스 리스트)')
    a = ap.parse_args()
    if a.sim or importlib.util.find_spec("Raspbot_Lib") is None:
        print("가상 실행 (바퀴 안 움직임)")
        states = run(Sim(a.walk))
        print("상태 순서:", " → ".join(states))
        ok = states == ["IDLE", "CUTIN", "GUARD", "RETURN", "IDLE"]
        print("결과:", "정상" if ok else "예상과 다름 (IDLE → CUTIN → GUARD → RETURN → IDLE 이어야 함)")
        return 0 if ok else 1
    for name in ("SIGTERM", "SIGHUP"):                      # 터미널 창을 닫아도 정지하게
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: sys.exit(1))
    try:
        dev = Robot(a.source, a.tracing)
        print("실제 로봇: 3초 뒤 출발 (정지: Ctrl+C)", flush=True)
        time.sleep(3)
        run(dev)
    except KeyboardInterrupt:
        print("정지")
    return 0


if __name__ == "__main__":
    sys.exit(main())
