# 끼어들기(cutin.py) 테스트 — main·PPC 없이 coordinate.py와 cutin.py만 연결해서 실행
#
# 차선 = 위험한 쪽인 왼쪽 빨간 테이프 (로봇·작업자는 그 오른쪽)
# 동작: ① 가만히 서서 coordinate.py가 주는 작업자 좌표를 지켜봄
#       ② 앞이나 뒤에 차선 20cm 이내인 작업자가 있으면 그 사람에게 끼어듦 (여기부터 cutin.py가 주행 명령을 냄). 뒤에 있으면 후진해서 막음
#       ③ 작업자가 차선에서 멀어지면 끼어들기 전에 서 있던 줄로 돌아가 다시 가만히 있음
#       뒤에 사람이 있거나 후면 카메라가 안 켜지면 후진하지 않음
#
# 실행: 이 파일을 열고 F5 (또는 python3 test_code/cutin_test.py)
#   로봇(Raspbot_Lib 있음)이면 실제로 주행하고, PC면 가상으로 실행함 (작업자가 앞에 있을 때와 뒤에 있을 때)
#   카메라 두 대를 직접 엶 → 카메라를 쓰는 다른 프로그램은 먼저 끌 것
#   속도는 manual/cutin/config.py의 LOW_PWM, SIDE_PWM
#   옵션 (안 써도 됨)
#     --sim      로봇에서도 가상 실행만 (바퀴 안 움직임)
#     --walk     (PC만) 작업자가 앞으로 걷는 속도 [m/s], 기본 0.05
#     --tracing  "모듈:함수" (frame → 사람 박스 리스트). 없으면 키트의 hailo_yolo로 "person"을 찾음
#
# 로봇 실행 전 준비
#   - 카메라는 시작할 때 팬 90, 틸트 10으로 맞춰짐 (이 각도의 보정 파일을 씀). 손으로 돌리면 거리가 틀림
#   - 키트 설치가 끝난 로봇의 터미널에서 실행 (~/venv가 Raspbot_Lib, hailo_yolo를 찾아 줌)
#   - 오른쪽 초음파는 라즈베리파이 핀 23/24에 연결. 5cm 이하면 빨간 LED가 깜빡이고 바퀴가 멈춤
# 카메라 화면 (로봇): 진한 분홍 칠 = 빨간색으로 본 곳, 선 = 찾은 테이프와 가운데 선, 노란 박스 = 지금 보는 작업자, 초록 = 다른 사람
#   하늘색 선과 큰 숫자 = 작업자와 왼쪽 테이프 사이 거리 (20cm 이하면 빨간색)
#   맨 윗줄 = 하는 일, 둘째 줄 = 움직이거나 안 움직이는 이유 (터미널에는 한글로 나옴)
#   화면을 누르고 q = 종료, r = 끼어들기 바로 풀기, m = 모터 확인 (가만히 서 있을 때만, 저속으로 0.5초 전진)
#   후면 화면(rear): 초록 박스 = 사람, 숫자 = 그 사람과 왼쪽 테이프 사이 거리 (뒤를 보므로 왼쪽 테이프는 화면 오른쪽)
# 주의: 처음엔 바퀴를 띄우고 확인. Ctrl+C를 누르면 정지.
import argparse
import importlib.util
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # 레포 최상위
from manual.cutin.config import (ARRIVE_TOL, LANE_MARGIN, LOOKAHEAD, LOW_PWM, NORMAL_SPEED, RETURN_GAP, RETURN_MARGIN,
                                 SIDE_BODY, WARN_DIST)
from manual.cutin.cutin import CutIn
from manual.cutin.ultrasonic import Ultrasonic
from manual.cutin.wheels import wheel_pwm, wheel_speeds

PERSON_FAR = 2.5     # 이보다 먼 사람은 무시 [m]
# 차선 색: 빨간 테이프 (coordinate.py의 노란색 조건 대신 씀). OpenCV HSV, 빨간색은 색상 0 근처와 179 근처 두 곳
RED_H = 8            # 색상 0~8, 171~179를 빨간색으로 봄. 피부가 차선으로 잡히면 줄임
RED_S, RED_V = 110, 55   # 이보다 흐리거나 어두우면 빨간색으로 안 봄. 테이프를 못 찾으면 낮춤
WHITE_FLOOR = True   # True = 흰 판 바로 옆의 빨간색만 차선으로 봄. 바닥이 흰색이 아니면 False
WHITE_S, WHITE_V = 100, 80   # 흰 바닥으로 보는 범위: 색 진하기 100 이하, 밝기 80 이상 (0~255). 그래도 못 찾으면 WHITE_S를 올리고 WHITE_V를 낮춤
PAN, TILT = 90, 10   # 카메라 받침 각도 (고정). 아래 보정 파일은 이 각도에서만 맞음
CALIB = Path(__file__).resolve().parent.parent / "manual" / "mode1_team" / "calib_pan90_tilt10.npz"      # 화면 위치 → 바닥 위치

REAR_CALIB = Path(__file__).resolve().parent.parent / "coordinate" / "calib_rear.npz"      # 후면 카메라 보정 파일
REAR_EVERY = 3       # 전방 화면 이만큼마다 후면을 한 번 봄 (사람 찾기를 앞뒤가 번갈아 씀)
REAR_FRESH = 0.5     # 후면에서 본 작업자 위치를 이 시간까지만 씀 [s]


def red_mask(bgr):
    """빨간 테이프인 픽셀만 255."""
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, (0, RED_S, RED_V), (RED_H, 255, 255)) | \
        cv2.inRange(hsv, (179 - RED_H, RED_S, RED_V), (179, 255, 255))


def load_calib():
    """카메라 보정값 (화면 px → 바닥 m)."""
    import numpy as np
    return np.load(CALIB)["H"]


def aim(bot):
    """카메라를 보정한 각도로 맞춤."""
    bot.Ctrl_Servo(1, PAN)
    bot.Ctrl_Servo(2, TILT)


class Robot:
    """실제 로봇: 카메라 + coordinate.py + 모터 + 초음파 (LED는 cutin이 씀)."""
    led = None                                            # 로봇의 LED
    pwm = 0
    rear = False                                          # 후면 카메라를 쓰는지

    def __init__(self, source, tracing):
        import cv2
        # 로봇에 이름이 같은 다른 coordinate.py가 있어도 레포의 파일을 쓰게, 그 폴더를 맨 앞에 넣고 불러옴
        sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "coordinate"))
        import coordinate as coord
        from coordinate import Camera, CoordinateProcessor
        from Raspbot_Lib import Raspbot
        self.yolo = None
        if tracing:
            mod, fn = tracing.split(":")
            self.detect = getattr(importlib.import_module(mod), fn)
        else:
            from hailo_yolo import HailoYolo
            yolo = self.yolo = HailoYolo(score_th=0.5)     # 사람을 학습한 YOLOv8 (키트 기본 모델)
            self.detect = lambda f: [(*box, score) for label, score, box in yolo.detect(f) if label == "person"]
        self.coord = coord
        self.lane_y = coord.LANE_WIDTH / 2                # 왼쪽 테이프 y (가운데가 0)
        print(f"coordinate.py: {coord.__file__} (테이프 폭 {coord.TAPE_WIDTH * 100:.1f}cm, 차선 폭 {coord.LANE_WIDTH * 100:.0f}cm)")
        if coord.TAPE_WIDTH > 0.015:
            print("★ 예전 coordinate.py임: 1cm 테이프를 못 찾음 → 테이프 폭 1.0cm인 새 파일로 바꿔야 함")
        coord.tape_mask_hsv = red_mask                    # 이 테스트에서만 차선 색을 빨간색으로
        coord.TAPE_COLOR["near_board"] = WHITE_FLOOR
        coord.BOARD_COLOR.update(s_max=WHITE_S, v_min=WHITE_V)      # 어둡거나 색이 낀 흰 바닥도 인정
        self.window = os.name == "nt" or bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
        if not self.window:
            print("연결된 모니터(데스크톱)가 없음 → 카메라 화면 없이 실행")
        self.t0 = time.monotonic()
        self.proc = CoordinateProcessor(H=load_calib(), img_size=(640, 480))
        self.cam = Camera(source, *self.proc.img_size)
        if self.cam.cap is not None:
            self.cam.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # 밀린 옛날 프레임을 쓰지 않게
        self.bot = Raspbot()
        self.sonar = Ultrasonic()
        aim(self.bot)

    def side(self):
        """오른쪽 초음파 거리 [m]."""
        return self.sonar.read()

    def read(self):
        """(시간, 로봇 y, 로봇 각도, 작업자들 {번호: (x, y)}). 영상이 끊기면 None."""
        import cv2
        frame = self.cam.read()
        if frame is None:
            return None
        if frame.shape[1::-1] != self.proc.img_size:      # 박스와 화면을 같은 크기로
            frame = cv2.resize(frame, self.proc.img_size)
        t = time.monotonic() - self.t0
        self.frame, self.boxes = frame, self.detect(frame)
        self.res = res = self.proc.process(frame, self.boxes, t)
        ok = res.robot["ok"]
        return (t, res.robot["y"] if ok else None, math.radians(res.robot["psi_deg"]) if ok else 0.0,
                {w.id: (w.x, w.y) for w in res.workers if w.in_lane and w.x <= PERSON_FAR} if ok else {})

    def why_none(self):
        """차선-작업자 거리를 못 재는 이유 (화면용 영어, 터미널용 한글)."""
        import cv2
        lane = self.res.lane
        if not lane.ok:
            if cv2.countNonZero(red_mask(lane.bev)) < 100:
                return "NO TAPE: no red on floor", "테이프 못 찾음: 바닥에 빨간색이 안 보임 (RED_S, RED_V를 낮춰 보기)"
            if cv2.countNonZero(lane.mask) < 100:
                return "NO TAPE: red not beside white floor", "테이프 못 찾음: 빨간색 옆이 흰 바닥으로 안 보이거나 테이프가 너무 가늘게 보임 (WHITE_V를 낮추거나 WHITE_FLOOR = False로)"
            return "NO TAPE: red line too short", "테이프 못 찾음: 빨간 줄이 짧게 보임 (카메라 방향 확인)"
        if not self.boxes:
            return "NO PERSON: YOLO sees nobody", "사람 못 찾음: YOLO가 사람을 못 봄"
        if all(self.feet_cut(b) for b in self.boxes):
            return "FEET CUT OFF: step back", "발이 화면 아래로 잘림: 뒤로 물러나야 거리를 잴 수 있음"
        return "PERSON TOO FAR OR OUTSIDE LANES", "사람이 너무 멀거나 두 차선 밖에 있음"

    def feet_cut(self, box):
        return box[3] >= self.frame.shape[0] - 1 - self.coord.INPUT["edge_margin"]      # coordinate.py와 같은 기준

    def show(self, text, why, wid, worker_d):
        """카메라 화면 띄우기. wid = 지금 보는 작업자 번호, worker_d = 그 작업자와 차선 거리. 누른 키를 돌려줌."""
        if not self.window:
            return ""
        import cv2
        font, img = cv2.FONT_HERSHEY_SIMPLEX, self.frame.copy()
        img[red_mask(img) > 0] = (255, 0, 255)
        lane, H = self.res.lane, self.proc.H
        self.coord.draw_on_image(img, lane, H)
        feet = {((b[0] + b[2]) / 2, b[3]): b for b in self.boxes}      # 발 위치로 박스와 작업자를 짝지음
        for b in self.boxes:
            cv2.rectangle(img, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 220, 0), 2)
            if self.feet_cut(b):
                cv2.putText(img, "feet cut off", (max(0, int(b[0])), int(b[3]) - 10), font, 0.6, (0, 140, 255), 2)
        for w in self.res.workers:
            b, d = feet.get((w.u, w.v)), self.lane_y - w.y
            if b is None or not lane.ok:                  # 이번 프레임에 안 보임 (coordinate.py가 예상한 위치)
                continue
            color = (0, 255, 255) if w.id == wid else (0, 220, 0)
            cv2.rectangle(img, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), color, 2)
            tape = self.coord.vehicle_to_img(H, *self.coord.lane_to_vehicle(-self.lane_y, w.x, lane))      # 작업자 옆 테이프 위치
            foot, tape = (int(w.u), int(w.v)), tuple(int(max(-2000, min(2000, v))) for v in tape)
            cv2.line(img, foot, tape, (255, 255, 0), 2)
            cv2.putText(img, f"{d * 100:.0f}cm", (max(0, min(foot[0] - 30, 540)), min(foot[1] + 28, 470)), font, 0.9,
                        (0, 0, 255) if d <= LANE_MARGIN else (200, 120, 0), 3)
        cv2.rectangle(img, (0, 0), (img.shape[1], 90), (0, 0, 0), -1)
        cv2.putText(img, f"{text} | people {len(self.boxes)}", (8, 20), font, 0.55, (255, 255, 255), 1)
        cv2.putText(img, why, (8, 44), font, 0.6, (0, 200, 255), 2)
        dist = "--" if worker_d is None else f"{worker_d * 100:.0f} cm"
        danger = worker_d is not None and worker_d <= LANE_MARGIN
        cv2.putText(img, f"LANE-WORKER {dist}", (8, 80), font, 1.0, (0, 0, 255) if danger else (0, 255, 0), 2)
        try:
            cv2.imshow("cutin_test", img)
            key = cv2.waitKey(1) & 0xFF
            return chr(key) if key < 128 else ""
        except cv2.error:
            print("화면 창을 띄울 수 없음 → 화면 없이 계속")
            self.window = False
            return ""

    def wheels(self, speeds):
        values = wheel_pwm(speeds)                        # wheels.py와 같은 계산 (속도 조절은 manual/cutin/config.py)
        self.pwm = max(map(abs, values))                  # 화면 표시용
        for m, v in enumerate(values):
            self.bot.Ctrl_Muto(m, v)

    def close(self):
        self.wheels([0] * 4)
        self.cam.release()
        self.sonar.close()
        if self.yolo is not None:
            self.yolo.close()


class RearRobot(Robot):
    """실제 로봇 + 후면 카메라 (calib_rear.npz)."""
    rear = True

    def __init__(self, source, tracing):
        super().__init__(source, tracing)
        import cv2
        from coordinate import CoordinateProcessor
        self.back_proc = CoordinateProcessor(str(REAR_CALIB))
        self.count, self.seen_t = 0, -9.0
        self.vx = self.went = 0.0                         # 앞으로 가는 속도 [m/s], 후면을 마지막으로 본 뒤 앞으로 간 거리 [m] (명령으로 추정)
        self.last_t = None
        self.behind, self.targets = None, {}              # 이번에 새로 본 뒤쪽 사람 (None = 새 값 없음), 뒤쪽에서 막을 수 있는 작업자
        self.back_frame = self.back_view = self.picam = self.thread = None
        self.stop = threading.Event()

        def shoot():
            try:
                while not self.stop.is_set():
                    self.back_frame = cv2.rotate(self.picam.capture_array(), cv2.ROTATE_180)      # 거꾸로 달려 있어 180도 돌림
            except Exception as e:
                print(f"후면 카메라가 끊김 → 후진은 하지 않음 ({e})", flush=True)

        try:
            from picamera2 import Picamera2               # 로봇에만 있음
            self.picam = Picamera2(0)
            self.picam.configure(self.picam.create_video_configuration(main={"size": self.back_proc.img_size, "format": "RGB888"}))
            self.picam.start()
            self.thread = threading.Thread(target=shoot, daemon=True)
            self.thread.start()
        except Exception as e:
            print(f"후면 카메라를 못 켬 → 앞쪽만 막고 후진은 하지 않음 ({e})", flush=True)

    def read(self):
        """Robot.read()와 같음. 작업자들에 뒤쪽 사람도 넣음 (x가 음수, 번호는 REAR_ID를 더함)."""
        m = super().read()
        if m is None:
            return None
        t, y, psi, people = m
        people = {i: p for i, p in people.items() if p[0] >= 0}
        self.went += 0.0 if self.last_t is None else self.vx * min(t - self.last_t, 0.5)
        self.last_t = t
        self.behind, self.count = None, self.count + 1
        if self.count % REAR_EVERY == 0:
            self.look_back(t)
        if y is not None and t - self.seen_t <= REAR_FRESH:
            people.update({i: (x - self.went, wy) for i, (x, wy) in self.targets.items() if x - self.went < 0})      # 새로 보기 전까지는 로봇이 움직인 만큼 고침
        return t, y, psi, people

    def look_back(self, t):
        """후면 화면에서 사람을 찾아 로봇 기준 위치로 바꿈 (뒤를 보므로 앞뒤와 좌우가 모두 반대)."""
        frame, self.back_frame = self.back_frame, None    # 같은 화면을 두 번 쓰지 않음
        if frame is None:
            return
        boxes = self.detect(frame)
        res = self.back_proc.process(frame, boxes, t)
        seen = [(w, -w.x - self.back_proc.REAR_X, -w.y) for w in res.workers if w.src == "meas"]
        self.went, self.seen_t, self.behind = 0.0, t, [(x, y) for _, x, y in seen]
        self.targets = {REAR_ID + w.id: (x, y) for w, x, y in seen if w.in_lane and -x <= PERSON_FAR} if res.lane.ok else {}
        if self.window:
            self.back_view = self.draw_back(frame, boxes, res, seen)

    def draw_back(self, img, boxes, res, seen):
        import cv2
        font, img = cv2.FONT_HERSHEY_SIMPLEX, img.copy()
        self.coord.draw_on_image(img, res.lane, self.back_proc.H)
        for b in boxes:
            cv2.rectangle(img, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 220, 0), 3)
        for w, _, y in seen:
            d = self.lane_y - y
            cv2.putText(img, f"{d * 100:.0f}cm" if res.lane.ok else "?", (int(w.u) - 40, min(int(w.v) + 45, 700)), font, 1.6,
                        (0, 0, 255) if res.lane.ok and d <= LANE_MARGIN else (255, 255, 0), 4)
        cv2.putText(img, "REAR" if res.lane.ok else "REAR: NO TAPE", (16, 50), font, 1.6, (0, 200, 255), 4)
        return cv2.resize(img, (640, 360))

    def wheels(self, speeds):
        super().wheels(speeds)
        self.vx = sum(speeds) / 4

    def rear_people(self):
        return self.behind

    def show(self, *args):
        if self.window and self.back_view is not None:
            import cv2
            try:
                cv2.imshow("rear", self.back_view)
            except cv2.error:                             # 창을 못 띄우는 것은 Robot.show()가 알려 줌
                pass
        return super().show(*args)

    def close(self):
        try:
            super().close()                               # 바퀴부터 정지
        finally:
            self.stop.set()
            if self.thread is not None:
                self.thread.join(2)
            if self.picam is not None:
                self.picam.close()


class Sim:
    """PC 가상 로봇: 작업자 2명. rear = True면 1번이 로봇 뒤에 있고 후면 카메라도 씀. 2번은 더 가깝지만 안전, 1번이 차선으로 다가왔다가(2초~) 다시 멀어짐(13초~)."""
    DT = 1 / 15
    lane_y = 0.29                                         # 왼쪽 테이프 y
    led = staticmethod(lambda on: None)
    pwm = 0

    def __init__(self, walk, seconds=26, rear=False):
        self.rear = rear
        self.t, self.end, self.walk, self.seen = 0.0, seconds, walk, 0.0
        self.x, self.y, self.psi = 0.0, self.lane_y - 0.35, math.radians(3)
        self.wx, self.wy = -1.0 if rear else 1.2, self.lane_y - 0.40
        self.other = 0.9, self.lane_y - 0.55              # 2번 작업자

    def read(self):
        if self.t >= self.end:
            return None
        dx = self.wx - self.x
        if dx > 0.35:                                     # 카메라는 앞 0.35 m부터 보임
            self.seen = self.t
        people = {}
        if dx >= 0 and self.t - self.seen <= 1.5:         # 안 보여도 1.5초는 coordinate.py가 예상함
            people[1] = dx, self.wy
        self.behind = {1 + REAR_ID: (dx, self.wy)} if self.rear and dx < -0.35 else {}      # 후면 카메라는 뒤 0.35 m부터 보임
        people.update(self.behind)
        if self.other[0] - self.x > 0.35:
            people[2] = self.other[0] - self.x, self.other[1]
        return self.t, self.y, self.psi, people

    def rear_people(self):
        return list(self.behind.values())

    def side(self):
        """가짜 오른쪽 초음파: 로봇 오른쪽 면 ↔ 작업자."""
        near = [self.y - y - SIDE_BODY for x, y in ((self.wx, self.wy), self.other) if abs(x - self.x) < 0.15]
        return min((d for d in near if d >= 0), default=None)

    def wheels(self, speeds):
        fl, rl, fr, rr = speeds
        vx, vy, w = (fl + rl + fr + rr) / 4, (-fl + rl + fr - rr) / 4, (-fl - rl + fr + rr) / 4
        self.x += (math.cos(self.psi) * vx - math.sin(self.psi) * vy) * self.DT
        self.y += (math.sin(self.psi) * vx + math.cos(self.psi) * vy) * self.DT
        self.psi += w / 0.15 * self.DT
        goal = self.lane_y - (0.18 if 2 < self.t < 13 else 0.55)         # 작업자 옆 이동 0.15 m/s
        self.wy += max(-0.15 * self.DT, min(0.15 * self.DT, goal - self.wy)) if self.t > 2 else 0
        self.wx += self.walk * self.DT
        self.t += self.DT

    def why_none(self):
        return "", "작업자가 카메라에 안 보임"

    def show(self, text, why, wid, worker_d):
        return ""

    def close(self):
        pass


REAR_ID = 1000000    # 후면 카메라가 본 사람은 번호에 이만큼 더함 (coordinate.py가 1000번부터 매기므로 훨씬 크게)
SAME_X = 0.70        # 막던 사람이 한쪽 카메라에서 사라지고 다른 쪽 이 거리 안에 나타나면 같은 사람으로 봄 [m]


def same_person(people, lane_y, target_id):
    """막던 사람이 옆을 지나 반대쪽 카메라에 나타났으면 그 번호, 아니면 target_id 그대로."""
    if target_id is None or target_id in people:
        return target_id
    other = [i for i, (x, y) in people.items() if (i >= REAR_ID) != (target_id >= REAR_ID) and abs(x) <= SAME_X and lane_y - y <= LANE_MARGIN]
    return min(other, key=lambda i: abs(people[i][0]), default=target_id)


def pick(people, lane_y, robot_y, target_id, rear=False):
    """TARGET을 보내는 쪽 대신, 막을 사람의 번호를 고름: 끼어드는 중인 사람 → 위험한 사람 → 가장 가까운 사람."""
    if target_id is not None:
        return target_id
    ahead = {i: math.hypot(x, y - robot_y) for i, (x, y) in people.items() if x >= 0 or rear}
    danger = [i for i in ahead if lane_y - people[i][1] <= LANE_MARGIN]
    return min(danger or ahead, key=ahead.get, default=None)


def run(dev):
    """매 프레임: 측정 → cutin 판단 → 주행. 지나간 상태 목록을 돌려줌."""
    home_y, states, shown, next_log, cut = None, [], None, 0.0, None      # home_y: 끼어든 뒤 돌아갈 줄 (None = 가만히)
    last_psi = 0.0
    limit = dev.lane_y - LANE_MARGIN - RETURN_MARGIN
    try:
        cut = CutIn(set_led=dev.led, use_rear=dev.rear)
        while (m := dev.read()) is not None:
            t, y, psi, workers = m
            wid = None if y is None else pick(workers, dev.lane_y, y, cut.target_id, dev.rear)      # TARGET 대신: 막을 사람 고르기
            wx, wy = workers.get(same_person(workers, dev.lane_y, wid) if dev.rear else wid, (None, None))
            robot_d = None if y is None else dev.lane_y - y   # 화면 표시용 (차선을 넘으면 음수)
            worker_d = None if wy is None else dev.lane_y - wy
            was_active = cut.active
            danger = worker_d is not None and worker_d <= LANE_MARGIN      # PPC 대신: 위험한 사람만 cutin에 넘김
            cmd = cut.update(wx if danger else None, wy if danger else None, dev.lane_y, y, t, wid if danger else None, dev.side(),
                             rear=dev.rear_people() if dev.rear else None)

            seen, last_psi = y is not None, last_psi if y is None else psi
            if cut.active:                                # 끼어들기: cutin 명령대로
                y, psi = cut.robot_y, 0.0 if cut.straight else last_psi      # 테이프를 놓친 동안은 추정 위치 (직진 중에는 각도를 모름)
                if not was_active and home_y is None:
                    home_y = min(y, limit)                # 끼어들기 직전에 서 있던 줄 (차선에서 23cm 이상)
                tx, ty, speed, doing = cmd.target_x, cmd.target_y, cmd.speed, cut.state
                tx = LOOKAHEAD if tx is None else tx
            else:                                         # 가만히 서 있기 (끼어들기가 끝났으면 서 있던 줄까지만 옆으로 감)
                if home_y is not None and y is not None and abs(home_y - y) <= ARRIVE_TOL:
                    home_y = None
                blocked = home_y is not None and y is not None and home_y < y and \
                    cut.side_d is not None and cut.side_d <= RETURN_GAP      # 오른쪽 바로 옆에 사람
                go = home_y is not None and y is not None and not blocked and not cut.near
                tx, ty, speed, doing = 0.0, home_y, NORMAL_SPEED if go else 0.0, "GO BACK" if go else "WAIT"
            stop = speed == 0 or ty is None or y is None
            dev.wheels([0.0] * 4 if stop else wheel_speeds(tx, ty - y, speed, psi))

            tape = "NO TAPE" if not seen else f"tape {robot_d * 100:.0f}cm"
            if cut.near:
                why = f"TOO CLOSE: {WARN_DIST * 100:.0f}cm or less on the right, LED on"
                why_ko = f"오른쪽 {WARN_DIST * 100:.0f}cm 이내에 무언가 있음: 빨간 LED 깜빡임, 바퀴 정지"
            elif cut.rear_why:
                why, why_ko = "BACKING STOPPED", f"{cut.rear_why}: 후진 멈춤"
            elif not seen and y is not None:
                why, why_ko = "TAPE LOST: short, keep going", "테이프를 잠깐 놓침: 추정 위치로 이어 감"
            elif not seen or (wx is None and not cut.active):
                why, why_ko = dev.why_none()
            elif cut.lane_stop:
                why, why_ko = "TAPE JUST FOUND: checking", "테이프를 막 찾음: 3프레임 확인 중"
            elif cut.state == "SEARCH":
                why, why_ko = "SEARCH: waiting for worker (r = release)", "작업자가 전면 카메라에 보이길 기다림 (통틀어 5초, 화면에서 r = 바로 풀기)"
            elif cut.state == "BACK":
                why, why_ko = "BACK: looking for worker", "작업자가 멀어짐: 오른쪽 뒤로 물러나 다시 찾는 중"
            elif cut.active:
                why, why_ko = ("BLOCKING" if stop else "MOVING: motor power on"), ("멈춰서 막거나 기다리는 중" if stop else "주행 명령 보냄 (안 움직이면 모터 문제)")
            elif worker_d > LANE_MARGIN:
                why = f"SAFE: moves at {LANE_MARGIN * 100:.0f}cm or less"
                why_ko = f"안전: 차선까지 {LANE_MARGIN * 100:.0f}cm 이하가 되면 움직임"
            else:
                why, why_ko = "", ""
            key = dev.show(f"{doing} {'stop' if stop else f'motor {dev.pwm}'} | robot {tape}", why, wid, worker_d)
            if key == "q":
                break
            if key == "r" and cut.active:                 # 기다리지 않고 바로 풀기
                cut.release()
            if key == "m" and not cut.active and stop and not cut.near:    # 모터 확인
                print(f"모터 확인: 모터값 {LOW_PWM}으로 0.5초 전진 (바퀴가 안 돌면 LOW_PWM을 올리거나 모터 전원 확인)", flush=True)
                dev.wheels([NORMAL_SPEED] * 4)
                time.sleep(0.5)
                dev.wheels([0.0] * 4)
            if not states or states[-1] != cut.state:
                states.append(cut.state)
            if shown != doing or t >= next_log:           # 하는 일이 바뀔 때 + 0.5초마다
                cm = lambda v: "  -- " if v is None else f"{v * 100:5.1f}"
                who = "-" if wx is None else wid
                print(f"{t:8.2f}s {doing:7} 작업자 {who:>4} 로봇-차선 {cm(robot_d)} 작업자-차선 {cm(worker_d)} "
                      f"작업자 앞 {cm(wx)} 초음파 {cm(cut.side_d)} cm | {'정지' if stop else f'모터 {dev.pwm}'} | {why_ko}", flush=True)
                shown, next_log = doing, t + 0.5
    finally:
        dev.close()                                       # 오류·Ctrl+C에도 반드시 정지
        if cut is not None:
            cut.close()                                   # 초음파와 LED 끄기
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
        ok = True
        for rear in (False, True):
            states = run(Sim(a.walk, rear=rear))
            print("작업자가 뒤에 있을 때:" if rear else "작업자가 앞에 있을 때:", " → ".join(states), flush=True)
            ok &= states[:3] == ["IDLE", "CUTIN", "GUARD"] and states[-1] == "IDLE"      # 중간 순서는 속도와 작업자 움직임에 따라 다름
        print("결과:", "정상" if ok else "예상과 다름 (IDLE → CUTIN → GUARD로 시작해 IDLE로 끝나야 함)")
        return 0 if ok else 1
    for name in ("SIGTERM", "SIGHUP"):                      # 터미널 창을 닫아도 정지하게
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: sys.exit(1))
    try:
        try:
            dev = (Robot if "sim.board" in sys.modules else RearRobot)(a.source, a.tracing)      # 시뮬레이터(cutin_sim.py)는 전방만
        except RuntimeError as e:
            print(f"시작 못 함: {e}\n카메라를 쓰는 다른 프로그램이 켜져 있으면 끄고 다시 실행", flush=True)
            return 2
        print("실제 로봇: 3초 뒤 출발 (정지: Ctrl+C)", flush=True)
        time.sleep(3)
        run(dev)
    except KeyboardInterrupt:
        print("정지")
    return 0


if __name__ == "__main__":
    sys.exit(main())