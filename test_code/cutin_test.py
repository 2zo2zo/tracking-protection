# 끼어들기(cutin.py) 테스트 — main·PPC 없이 coordinate.py와 cutin.py만 연결해서 실행
#
# 차선 = 위험한 쪽인 왼쪽 빨간 테이프 (로봇·작업자는 그 오른쪽)
# 동작: ① 가만히 서서 coordinate.py가 주는 작업자 좌표를 지켜봄
#       ② 여러 명 중 차선 20cm 이내인 작업자가 있으면 (둘 이상이면 차선에 가장 붙은) 그 사람에게 끼어듦 (여기부터 cutin.py가 주행 명령을 냄)
#       ③ 작업자가 차선에서 멀어지면 차선에서 20cm 떨어진 뒤, 후면 카메라로 테이프를 따라 끝까지 후진하고 다시 가만히 있음
#          후진하는 길에 라바콘이 있으면 오른쪽 → 뒤로 → 왼쪽으로 한 번씩 움직여 비켜 감
#
# 실행: 이 파일을 열고 F5 (또는 python3 test_code/cutin_test.py)
#   로봇(Raspbot_Lib 있음)이면 실제로 주행하고, PC면 가상으로 실행함
#   옵션 (안 써도 됨)
#     --sim      로봇에서도 가상 실행만 (바퀴 안 움직임)
#     --rear     (PC만) 작업자를 로봇 뒤에 둠
#     --cone     (PC만) --rear에 더해 후진하는 길에 라바콘을 둠
#     --walk     (PC만) 작업자가 앞으로 걷는 속도 [m/s], 기본 0.05
#     --tracing  "모듈:함수" (frame → 사람 박스 리스트). 없으면 dataset/coneleng.py의 모델로 "person"을 찾음
#
# 로봇 실행 전 준비
#   - 카메라는 시작할 때 팬 90, 틸트 10으로 맞춰짐 (이 각도의 보정 파일을 씀). 손으로 돌리면 거리가 틀림
#   - 키트 설치가 끝난 로봇의 터미널에서 실행 (~/venv가 Raspbot_Lib, hailo_yolo를 찾아 줌)
#   - 오른쪽 초음파는 라즈베리파이 핀 23/24에 연결. 5cm 이하면 빨간 LED가 깜빡임 (바퀴는 안 멈춤)
# 카메라 화면 (로봇): 분홍 선 = 계산으로 찾은 테이프 (양쪽 하나씩), 빨간 선 = 가운데, 노란 박스 = 지금 보는 작업자, 초록 = 다른 사람
#   하늘색 선과 큰 숫자 = 작업자와 왼쪽 테이프 사이 거리 (20cm 이하면 빨간색)
#   맨 윗줄 = 하는 일, 둘째 줄 = 움직이거나 안 움직이는 이유 (터미널에는 한글로 나옴)
#   화면을 누르고 q = 종료, r = 끼어들기 바로 풀기, m = 모터 확인 (가만히 서 있을 때만, 저속으로 0.5초 전진)
# 주의: 처음엔 바퀴를 띄우고 확인. Ctrl+C를 누르면 정지.
import argparse
import importlib.util
import math
import os
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # 레포 최상위
from manual.cutin.config import (LANE_MARGIN, LOOKAHEAD, LOW_PWM, NORMAL_SPEED, SIDE_BEHIND, SIDE_BODY)
from manual.cutin.cutin import CutIn
from manual.cutin.ultrasonic import Ultrasonic
from manual.cutin.wheels import wheel_pwm, wheel_speeds

PERSON_FAR = 2.5     # 이보다 먼 사람은 무시 [m]
PITCH_WAIT = 5.0     # 시작할 때 카메라 각도 보정을 기다리는 시간 [s]. 넘으면 매 화면 보정하며 바로 거리를 잼 (그만큼 거리가 덜 정확할 수 있음)
# 차선 색: 빨간 테이프 (coordinate.py의 노란색 조건 대신 씀). OpenCV HSV, 빨간색은 색상 0 근처와 179 근처 두 곳
RED_H = 8            # 색상 0~8, 171~179를 빨간색으로 봄. 피부가 차선으로 잡히면 줄임
RED_S, RED_V = 110, 55   # 이보다 흐리거나 어두우면 빨간색으로 안 봄. 테이프를 못 찾으면 낮춤
WHITE_FLOOR = True   # True = 흰 판 바로 옆의 빨간색만 차선으로 봄. 바닥이 흰색이 아니면 False
WHITE_S, WHITE_V = 100, 80   # 흰 바닥으로 보는 범위: 색 진하기 100 이하, 밝기 80 이상 (0~255). 그래도 못 찾으면 WHITE_S를 올리고 WHITE_V를 낮춤
# 카메라 받침 각도는 팬 90, 틸트 10 (coordinate/camera_pose.py). 아래 보정 파일은 이 각도에서만 맞음
CALIB = Path(__file__).resolve().parent.parent / "coordinate" / "calib_front.npz"      # 화면 위치 → 바닥 위치
REAR_CALIB = CALIB.with_name("calib_rear.npz")
# 후면 카메라 (main/control.py와 같은 값). 보정할 때와 같아야 거리가 맞음
REAR_SIZE, REAR_SENSOR = (1280, 720), (2304, 1296)
REAR_FOCUS = {"AfMode": 0, "LensPosition": 1.0}
LOOK_BACK = ("SEARCH", "BACK", "RETURN", "LINE")     # 후면 카메라를 계산하는 상태 (다른 때는 느려지지 않게 쉼)
CONE_SIZE = 0.08     # 라바콘 바닥판의 길이 [m]


def red_mask(bgr):
    """빨간 테이프인 픽셀만 255."""
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, (0, RED_S, RED_V), (RED_H, 255, 255)) | \
        cv2.inRange(hsv, (179 - RED_H, RED_S, RED_V), (179, 255, 255))


def cone_spots(dets, proc, lane):
    """후면 화면의 라바콘 네모칸 → [(앞 x (뒤라서 음수), 로봇 기준 y (왼쪽 +))]. 차선과 나란한 방향으로 잼."""
    from coordinate import image_to_lane
    spots = []
    for _, _, (x1, _, x2, y2) in dets:
        if y2 >= proc.img_size[1] - 3:                    # 바닥에 닿은 곳이 화면 아래로 잘림 → 거리를 모름
            continue
        m = image_to_lane(proc.H, (x1 + x2) / 2, y2, lane)
        if m["yv"] > 0:                                   # 뒤를 보므로 화면 오른쪽 = 로봇 왼쪽. 네모칸 아래는 판의 앞 끝 → 가운데로
            spots.append((-(m["y"] if lane.ok else m["yv"]) - CONE_SIZE / 2 - proc.REAR_X, m["x"] - lane.e if lane.ok else m["xv"]))
    return spots


def load_calib():
    """카메라 보정값 (화면 px → 바닥 m)."""
    import numpy as np
    return np.load(CALIB)["H"]


def aim(bot):
    """카메라를 보정한 각도(팬 90, 틸트 10)로 맞춤. 실패하면 끝남."""
    if "sim.board" in sys.modules:                        # 시뮬레이터에는 smbus가 없음 → 시뮬레이터 카메라를 같은 각도로
        bot.Ctrl_Servo(1, 90)
        bot.Ctrl_Servo(2, 10)
        return
    from camera_pose import initialize_camera_pose
    initialize_camera_pose()


class Robot:
    """실제 로봇: 카메라 + coordinate.py + 모터 + 초음파 (LED는 cutin이 씀)."""
    led = None                                            # 로봇의 LED
    pwm = 0
    rear = False                                          # 후면 카메라를 쓰는지 (열리면 True)
    state = "IDLE"                                        # cutin 상태 (run이 넣어 줌)

    def __init__(self, source, tracing):
        import cv2
        # 로봇에 이름이 같은 다른 coordinate.py가 있어도 레포의 파일을 쓰게, 그 폴더를 맨 앞에 넣고 불러옴
        sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "coordinate"))
        import coordinate as coord
        from coordinate import Camera, CoordinateProcessor
        from pitch_calibration import StartupProbe        # 아래에서 차선 색을 바꾸기 전에 불러와야 함
        from Raspbot_Lib import Raspbot
        self.yolo = None
        if tracing:
            mod, fn = tracing.split(":")
            self.detect = getattr(importlib.import_module(mod), fn)
        else:
            from dataset.coneleng import ConeLength
            yolo = self.yolo = ConeLength()               # 사람, 차량, 라바콘을 한 번에 찾는 모델 (AI HAT)
            self.detect = lambda f: [(*box, score) for label, score, box in yolo.detect(f) if label == "person"]
        self.coord = coord
        self.lane_y = coord.LANE_WIDTH / 2                # 왼쪽 테이프 y (가운데가 0)
        self.y = 0.0                                      # 마지막으로 잰 로봇 y (처음에는 두 테이프 사이에 있다고 봄)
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
        self.t_first = None                               # 첫 화면의 시간 (각도 보정을 얼마나 기다렸는지 셈)
        self.probe, self.t_probe = None, None             # 시작할 때 전방 카메라의 위아래 각도(Pitch) 보정. 가상 카메라에는 안 씀
        if "sim.board" not in sys.modules:
            self.probe = self.proc.lane_det = StartupProbe(self.proc.lane_det.H0, self.proc.img_size)
        self.bot = Raspbot()
        aim(self.bot)                                     # 카메라를 열기 전에
        self.cam = Camera(source, *self.proc.img_size)
        if self.cam.cap is not None:
            self.cam.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # 밀린 옛날 프레임을 쓰지 않게
        self.sonar = Ultrasonic()
        self.rear_cam = self.cones = self.back = None     # back = 이번 후면 화면에서 (차선, 사람들, 라바콘들). 이번에 안 찾은 것은 None
        self.front_cones, self.back_cones, self.turn = [], [], False
        try:
            self.open_rear()
        except Exception as e:
            print(f"★ 후면 카메라를 못 엶 ({e}) → 테이프 끝까지 후진하지 않고, 차선에서 20cm 떨어지면 끝냄", flush=True)
            return
        try:
            from dataset.coneleng import ConeLength
            self.cones = self.yolo or ConeLength()        # 사람을 찾는 모델과 같은 것
        except Exception as e:
            print(f"★ 라바콘 찾기를 못 켬 ({e}) → 후진할 때 라바콘을 못 피함", flush=True)

    def open_rear(self):
        from picamera2 import Picamera2
        self.rear_proc = self.coord.CoordinateProcessor(str(REAR_CALIB), rear=True)
        cam = Picamera2(0)
        cam.configure(cam.create_video_configuration(main={"size": REAR_SIZE, "format": "RGB888"}, raw={"size": REAR_SENSOR}))
        cam.set_controls(REAR_FOCUS)
        cam.start()
        self.rear_cam, self.rear = cam, True

    def find_cones(self, frame):
        """후면 화면(1280x720)의 라바콘. 모델에는 640x480으로 줄여서 (위아래를 60줄씩 채움) 넣음."""
        import cv2
        if self.cones is None:
            return []
        small = cv2.copyMakeBorder(cv2.resize(frame, (640, 360)), 60, 60, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114))
        return [(name, score, (2 * x1, 2 * (y1 - 60), 2 * x2, 2 * (y2 - 60))) for name, score, (x1, y1, x2, y2) in self.cones.boxes(small)]

    def hide(self, frame, cones):
        """라바콘을 회색으로 가린 화면 (차선을 찾을 때 씀)."""
        from auto.driving.cone import hide_cones
        return hide_cones(frame, cones) if cones else frame

    def look_back(self, front):
        """후면 화면 하나를 계산. 막는 동안에는 안 씀. 느려지지 않게 라바콘과 뒤쪽 사람은 번갈아 찾음."""
        import cv2
        from auto.driving.auto_drive import lane_robot
        self.back = None
        if not self.rear or self.state not in LOOK_BACK:
            self.front_cones, self.back_cones = [], []
            return
        frame = cv2.rotate(self.rear_cam.capture_array(), cv2.ROTATE_180)      # 카메라가 거꾸로 달려 있음
        t = time.monotonic() - self.t0
        self.turn = not self.turn
        people = None if self.turn else self.detect(frame)
        if self.turn:
            self.back_cones = self.find_cones(frame)
        elif self.cones is not None and self.state == "LINE":
            self.front_cones = self.cones.boxes(front)
        res = self.rear_proc.process(self.hide(frame, self.back_cones), people, t)
        if people is not None:
            people = [(-w.x - self.rear_proc.REAR_X, -w.y) for w in res.workers if w.src == "meas"]
        self.back = lane_robot(res, True), people, cone_spots(self.back_cones, self.rear_proc, res.lane) if self.turn else None

    def rear_line(self):
        return self.back and self.back[0]

    def rear_people(self):
        return self.back and self.back[1]

    def rear_cones(self):
        return self.back and self.back[2]

    def side(self):
        """오른쪽 초음파 거리 [m]."""
        return self.sonar.read()

    def find_lane(self, frame):
        """차선을 새로 찾을 때 옆 차로로 잡혔으면 원래 차로로 옮김 (가운데 테이프를 오른쪽 테이프로 착각하는 것)."""
        det, width = self.proc.lane_det, self.coord.LANE_WIDTH
        if det.prev is not None:                          # 이어서 찾는 중이면 차로가 안 바뀜
            return
        lane = det.detect(frame)
        if lane.ok:
            move = width * round((self.y + lane.e) / width)      # 로봇 y = -e. 마지막 위치와 가장 가까운 차로로
            for line in (lane.left, lane.right, lane.center):
                line[-1] += move                          # det.prev와 같은 값 → 다음 탐색이 여기서 시작함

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
        self.look_back(frame)
        if self.t_first is None:
            self.t_first = t
        if self.probe is not None and not self.probe.locked and t - self.t_first > PITCH_WAIT:
            print(f"전방 각도 보정이 {PITCH_WAIT:.0f}초 안에 안 끝남 ({self.probe.progress}) → 매 화면 보정하며 거리를 잼", flush=True)
            from pitch_calibration import TapeProbe
            self.probe, self.proc.lane_det = None, TapeProbe(self.probe.H0, self.proc.img_size)
        if self.probe is not None and not self.probe.locked:      # 각도 보정 중: 차선을 모르는 것으로 넘겨 정지
            self.t_probe, self.res = t, self.proc.process(frame, None, t)
            if self.probe.locked:
                self.probe.prev = None                    # 차선을 새로 찾게 (find_lane이 차로를 확인함)
            return t, None, 0.0, {}
        lane_frame = self.hide(frame, self.front_cones)   # 피해서 지나온 빨간 라바콘을 테이프로 착각하지 않게
        self.find_lane(lane_frame)
        self.res = res = self.proc.process(lane_frame, self.boxes, t)
        ok = res.robot["ok"]
        if ok:
            self.y = res.robot["y"]
        return (t, res.robot["y"] if ok else None, math.radians(res.robot["psi_deg"]) if ok else 0.0,
                {w.id: (w.x, w.y) for w in res.workers if w.src == "meas" and w.in_lane and w.x <= PERSON_FAR} if ok else {})      # 이번에 본 사람만 (main과 같음)

    def why_none(self):
        """차선-작업자 거리를 못 재는 이유 (화면용 영어, 터미널용 한글)."""
        import cv2
        if self.probe is not None and self.res.t == self.t_probe:
            return f"PITCH {self.probe.progress}", f"전방 각도 보정 중 ({self.probe.progress}): 정지 상태로 양쪽 빨간 테이프가 보여야 함"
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
        if self.rear_cam is not None:
            self.rear_cam.close()
        if self.cones is not None and self.cones is not self.yolo:
            self.cones.close()
        if self.yolo is not None:
            self.yolo.close()


class Sim:
    """PC 가상 로봇: 작업자 2명. rear = True면 1번이 로봇 뒤에 있고 후면 카메라도 씀. 2번은 더 가깝지만 안전, 1번이 차선으로 다가왔다가(2초~) 다시 멀어짐(13초~)."""
    DT = 1 / 15
    LINE_START = -3.0                                     # 뒤쪽 테이프 끝의 x [m]
    state = "IDLE"
    lane_y = 0.29                                         # 왼쪽 테이프 y
    led = staticmethod(lambda on: None)
    pwm = 0

    def __init__(self, walk, seconds=26, rear=False, cone=False):
        self.rear = rear
        seconds += 20 if rear else 0                      # 테이프 끝까지 후진할 시간
        self.t, self.end, self.walk = 0.0, seconds, walk
        self.x, self.y, self.psi = 0.0, self.lane_y - 0.35, math.radians(3)
        self.wx, self.wy = -1.0 if rear else 1.2, self.lane_y - 0.40
        self.cone = (-2.0, self.lane_y - 0.21) if cone else None      # 후진하는 길 위
        self.other = 0.9, self.lane_y - 0.55              # 2번 작업자

    def read(self):
        if self.t >= self.end:
            return None
        dx = self.wx - self.x
        people = {}
        if dx > 0.35:                                     # 카메라는 앞 0.35 m부터 보임
            people[1] = dx, self.wy
        self.behind = {1 + REAR_ID: (dx, self.wy)} if self.rear and dx < -0.35 else {}      # 후면 카메라는 뒤 0.35 m부터 보임
        people.update(self.behind)
        if self.other[0] - self.x > 0.35:
            people[2] = self.other[0] - self.x, self.other[1]
        return self.t, self.y, self.psi, people

    def rear_line(self):
        """가짜 후면 차선 (auto/driving의 lane_robot()과 같은 모양). 후면 카메라는 전방 카메라보다 16cm 뒤."""
        far = min(1.8, self.x - 0.16 - self.LINE_START)
        return dict(ok=far >= 0.65, y=-self.y, psi_deg=math.degrees(self.psi), lane_mode="both", x_far=far, t=self.t)

    def rear_people(self):
        return list(self.behind.values())

    def rear_cones(self):
        if self.cone is None or not -1.2 < self.cone[0] - self.x < -0.45:      # 가까우면 후면 카메라 아래로 사라짐
            return []
        return [(self.cone[0] - self.x, self.cone[1] - self.y)]

    def side(self):
        """가짜 오른쪽 초음파: 로봇 오른쪽 면 ↔ 작업자."""
        near = [self.y - y - SIDE_BODY for x, y in ((self.wx, self.wy), self.other) if abs(x - self.x + SIDE_BEHIND) < 0.15]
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
    """TARGET을 보내는 쪽 대신, 막을 사람의 번호를 고름: 위험한 사람 중 차선에 가장 붙은 사람 (끼어드는 중에도. main과 같음) → 끼어드는 중인 사람 → 가장 가까운 사람."""
    ahead = {i: math.hypot(x, y - robot_y) for i, (x, y) in people.items() if x >= 0 or rear}
    danger = [i for i in ahead if lane_y - people[i][1] <= LANE_MARGIN]
    if danger:
        return max(danger, key=lambda i: (people[i][1], -i))      # 차선을 넘었으면 더 많이 넘은 사람
    if target_id is not None:
        return target_id
    return min(ahead, key=ahead.get, default=None)


def run(dev):
    """매 프레임: 측정 → cutin 판단 → 주행. 지나간 상태 목록을 돌려줌."""
    states, shown, next_log, cut = [], None, 0.0, None
    last_psi = 0.0
    frames, log_t = 0, None                               # 지난 로그 뒤로 판단한 횟수, 지난 로그 시간
    try:
        cut = CutIn(set_led=dev.led, use_rear=dev.rear)
        while (m := dev.read()) is not None:
            t, y, psi, workers = m
            frames += 1
            wid = None if y is None else pick(workers, dev.lane_y, y, cut.target_id, dev.rear)      # TARGET 대신: 막을 사람 고르기
            if dev.rear and wid != cut.target_id and wid == same_person(workers, dev.lane_y, cut.target_id):
                wid = cut.target_id                       # 막던 사람이 반대쪽 카메라로 넘어간 것 → 같은 번호로
            wx, wy = workers.get(same_person(workers, dev.lane_y, wid) if dev.rear else wid, (None, None))
            robot_d = None if y is None else dev.lane_y - y   # 화면 표시용 (차선을 넘으면 음수)
            worker_d = None if wy is None else dev.lane_y - wy
            danger = worker_d is not None and worker_d <= LANE_MARGIN      # PPC 대신: 위험한 사람만 cutin에 넘김
            cmd = cut.update(wx if danger else None, wy if danger else None, dev.lane_y, y, t, wid if danger else None, dev.side(),
                             cones=dev.rear_cones() if dev.rear else None, rear=dev.rear_people() if dev.rear else None,
                             safe=y is not None and bool(workers) and all(dev.lane_y - p[1] > LANE_MARGIN for p in workers.values()),
                             rear_line=dev.rear_line() if dev.rear else None)
            dev.state = cut.state

            seen, last_psi = y is not None, last_psi if y is None else psi
            if cut.active:                                # 끼어들기: cutin 명령대로
                y, psi = cut.robot_y, 0.0 if cut.straight else last_psi if cut.psi is None else cut.psi      # 테이프를 놓친 동안은 추정 위치 (직진 중에는 각도를 모름)
                tx, ty, speed, doing = cmd.target_x, cmd.target_y, cmd.speed, cut.state
                tx = LOOKAHEAD if tx is None else tx
            else:                                         # 가만히 서 있기 (복귀는 cutin이 끝냄)
                tx, ty, speed, doing = 0.0, None, 0.0, "WAIT"
            stop = speed == 0 or ty is None or y is None
            dev.wheels([0.0] * 4 if stop else wheel_speeds(tx, ty - y, speed, psi, cut.psi_gain))

            tape = "NO TAPE" if not seen else f"tape {robot_d * 100:.0f}cm"
            if cut.rear_why:
                why, why_ko = "BACKING STOPPED", f"{cut.rear_why}: 후진 멈춤"
            elif not seen and y is not None:
                why, why_ko = "TAPE LOST: short, keep going", "테이프를 잠깐 놓침: 추정 위치로 이어 감"
            elif not seen or (wx is None and not cut.active):
                why, why_ko = dev.why_none()
            elif cut.lane_stop:
                why, why_ko = "TAPE JUST FOUND: checking", "테이프를 막 찾음: 3프레임 확인 중"
            elif cut.state == "SEARCH":
                why, why_ko = "SEARCH: worker lost, waiting (r = release)", "작업자를 놓침: 멈춰서 기다린 뒤 뒤로 물러나 복귀 (화면에서 r = 바로 풀기)"
            elif cut.state == "BACK":
                why, why_ko = "BACK: backing up before return", "복귀하기 전에 뒤로 물러나는 중"
            elif cut.dodging:
                why, why_ko = "CONE: going around", f"라바콘 피하는 중: {cut.dodging}{' 가야 하는데 막혀서 기다림' if stop else ''}"
            elif cut.state == "LINE":
                why, why_ko = "LINE: backing to the end of the tape", "테이프를 따라 끝까지 후진하는 중"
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
            if key == "m" and not cut.active and stop:    # 모터 확인
                print(f"모터 확인: 모터값 {LOW_PWM}으로 0.5초 전진 (바퀴가 안 돌면 LOW_PWM을 올리거나 모터 전원 확인)", flush=True)
                dev.wheels([NORMAL_SPEED] * 4)
                time.sleep(0.5)
                dev.wheels([0.0] * 4)
            if not states or states[-1] != cut.state:
                states.append(cut.state)
            if shown != doing or t >= next_log:           # 하는 일이 바뀔 때 + 0.5초마다
                cm = lambda v: "  -- " if v is None else f"{v * 100:5.1f}"
                who = "-" if wx is None else wid
                side = "" if cut.gap is None else "(오른쪽)" if cut.gap >= 0 else "(왼쪽)"
                period = "  -- " if log_t is None else f"{(t - log_t) / frames:5.3f}"      # 판단 한 번에 걸린 시간 (평균)
                frames, log_t = 0, t
                print(f"{t:8.2f}s 주기 {period}s {doing:7} 작업자 {who:>4} 로봇-차선 {cm(robot_d)} 작업자-차선 {cm(worker_d)} "
                      f"작업자 앞 {cm(wx)} 초음파 {cm(cut.side_d)} 간격 {cm(None if cut.gap is None else abs(cut.gap))}{side} cm | {'정지' if stop else f'모터 {dev.pwm}'} | {why_ko}", flush=True)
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
    ap.add_argument("--rear", action="store_true", help="가상 실행에서 작업자를 로봇 뒤에 둠 (후면 카메라 사용)")
    ap.add_argument("--cone", action="store_true", help="--rear에 더해 후진하는 길에 라바콘을 둠")
    ap.add_argument("--source", default="0", help='카메라 번호 또는 "picam"')
    ap.add_argument("--tracing", help='"모듈:함수" (frame → 사람 박스 리스트)')
    a = ap.parse_args()
    if a.sim or importlib.util.find_spec("Raspbot_Lib") is None:
        print("가상 실행 (바퀴 안 움직임)")
        states = run(Sim(a.walk, rear=a.rear or a.cone, cone=a.cone))
        print("상태 순서:", " → ".join(states))
        ok = states[:3] == ["IDLE", "CUTIN", "GUARD"] and states[-1] == "IDLE"      # 중간 순서는 속도와 작업자 움직임에 따라 다름
        print("결과:", "정상" if ok else "예상과 다름 (IDLE → CUTIN → GUARD로 시작해 IDLE로 끝나야 함)")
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