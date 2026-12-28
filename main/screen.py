# 김예은 : 통합 화면 (전방·후방 카메라, 오른쪽 초음파, 모드 버튼)

# 12.24 최초 생성

# main.py가 부름. 창에서 버튼을 누르거나 1 = STOP, 2 = MODE 1 (MANUAL), 3 = MODE 2 (AUTO), q = 종료
# 화면 표시: 초록 네모 = 사람 (위 숫자 = 카메라까지 바닥 거리), 주황 네모 = 라바콘
#   보정 파일이 있는 카메라: 분홍 선 = 찾은 테이프, 빨간 선 = 차선 가운데 (coordinate.py), 사람 아래 숫자 = 위험한 차선(로봇 왼쪽 테이프)까지 거리
#   보정 파일이 없는 카메라: 빨간 테이프로 보이는 곳만 분홍색으로 칠함 (거리 없음)
# 받는 값 (recv): topics.py의 모든 토픽. 아래 칸에 표시하고, 라바콘은 전방 화면에도 그림
# AUTO이면 라인 추적(auto/driving)이 왼쪽 테이프를 따라 왕복하고, 작업자가 위험하면 방호(auto/avoidance_side)가 끼어들거나 정지
# MANUAL이면 작업자 추종(PPC) → 위험하면 끼어들기(cutin) → 끝나면 다시 추종. STOP을 누르거나 끝내면 바로 정지
# 보내는 값: decision.mode (mode), sensor.ultrasonics (side_d [m], 못 재면 None)
import math
import os
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "coordinate")]
import coordinate as coord
from auto.avoidance_side.guard import SideGuard
from auto.driving.auto_drive import AutoDrive, lane_robot
from auto.driving.cone import find_cone, hide_cones
from communication.interface import recv, send
from communication.MQ import MQ
from communication.topics import CAR, CONES, LANE, MODE, REAR_WORKERS, TARGET, ULTRASONICS, WORKERS
from manual.cutin.cutin import CutIn
from manual.cutin.ultrasonic import Ultrasonic
from manual.cutin.wheels import motor_values
from manual.driving import receive
from manual.driving.follow import Follow

FRONT_SOURCE = 0     # 전방 USB 카메라 번호
REAR_NUM = 0         # 후방 파이 카메라 번호
CALIB = {"front": ROOT / "coordinate" / "calib_front.npz", "rear": ROOT / "coordinate" / "calib_rear.npz"}   # 카메라 보정 파일
coord.BOARD_COLOR.update(s_max=100, v_min=80)      # 어두운 흰 바닥에서도 테이프를 찾게 (cutin_test.py와 같은 값)
PERSON_SCORE = 0.5   # 이보다 확신이 낮은 사람은 무시
BOX_TIME = 1.0       # 이보다 오래된 네모칸은 지움 [s]
SEND_HZ = 10         # 모드·초음파 값을 읽고 보내는 횟수 [Hz]
VIEW_W, VIEW_H, PANEL_H = 560, 420, 110      # 카메라 한 칸 크기, 아래 칸 높이 [px]
MODES = ("STOP", "MANUAL", "AUTO")           # 버튼 순서. AUTO = auto 폴더 기능, MANUAL = manual 폴더 기능
LABEL = {"STOP": "STOP", "MANUAL": "MODE 1", "AUTO": "MODE 2"}      # 화면에 보이는 이름 (보내는 값은 그대로 MANUAL, AUTO)
FONT = cv2.FONT_HERSHEY_SIMPLEX
SIZE = {"front": (640, 480), "rear": (1280, 720)}      # 찍는 크기. 보정 파일을 만든 크기와 같아야 거리가 맞음


def open_front():
    cap = cv2.VideoCapture(FRONT_SOURCE)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, SIZE["front"][0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, SIZE["front"][1])
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)              # 밀린 옛날 화면을 쓰지 않게
    return lambda: cap.read()[1], cap.release


def open_rear():
    from picamera2 import Picamera2                  # 로봇에만 있음
    cam = Picamera2(REAR_NUM)
    # picamera2의 "RGB888"이 OpenCV가 쓰는 B, G, R 순서
    cam.configure(cam.create_video_configuration(main={"size": SIZE["rear"], "format": "RGB888"}))
    cam.start()
    return lambda: cv2.rotate(cam.capture_array(), cv2.ROTATE_180), cam.close      # 카메라가 거꾸로 달려 있어 180도 돌림


class Worker(threading.Thread):
    """뒤에서 계속 도는 일. 실패하면 이유를 error에 남기고 1초 뒤 다시 시작."""

    def __init__(self):
        super().__init__(daemon=True)
        self.stopped, self.error = threading.Event(), ""

    def run(self):
        while not self.stopped.is_set():
            try:
                self.work()
            except Exception as e:                   # 하나가 고장 나도 화면은 계속 나와야 함
                if str(e) != self.error:
                    print(f"[screen] {self.label}: {e}", flush=True)
                self.error = str(e) or type(e).__name__
                self.stopped.wait(1.0)

    def stop(self):
        self.stopped.set()
        if self.is_alive():
            self.join(3.0)


class Cam(Worker):
    """카메라 하나를 계속 읽어 가장 새 화면만 남김."""

    def __init__(self, label, opener, size):
        super().__init__()
        self.label, self.opener, self.size, self.latest = label, opener, size, (0, 0.0, None)     # (번호, 찍은 시간, 화면)

    def work(self):
        shoot, close = self.opener()
        try:
            while not self.stopped.is_set():
                frame = shoot()
                if frame is None:
                    raise RuntimeError("카메라 영상이 없음")
                if frame.shape[1::-1] != self.size:
                    frame = cv2.resize(frame, self.size)
                self.latest, self.error = (self.latest[0] + 1, time.monotonic(), frame), ""
        finally:
            close()

    def read(self):
        """(번호, 화면). 1초 넘게 새 화면이 없으면 (번호, None)."""
        n, t, frame = self.latest
        return n, frame if time.monotonic() - t < 1.0 else None


class Finder(Worker):
    """두 카메라를 번갈아 보며 물체를 찾음. load() → (화면 → [(이름, 점수, (x1, y1, x2, y2))], 닫기 함수)."""

    def __init__(self, label, load, cams, wait=0.0):
        super().__init__()
        self.label, self.load, self.cams, self.wait = label, load, cams, wait
        self.found = {name: (0, 0.0, []) for name in cams}      # 카메라: (화면 번호, 찾은 시간, 네모들)

    def work(self):
        detect, close = self.load()
        try:
            while not self.stopped.is_set():
                new = False
                for name, cam in self.cams.items():
                    n, frame = cam.read()
                    if frame is not None and n != self.found[name][0]:
                        boxes, new = detect(frame), True
                        self.found[name] = (n, time.monotonic(), boxes)
                self.error = ""
                self.stopped.wait(self.wait if new else 0.01)
        finally:
            close()

    def boxes(self, name):
        """(화면 번호, 네모들). 오래됐으면 빈 목록."""
        n, t, boxes = self.found[name]
        return n, boxes if time.monotonic() - t < BOX_TIME else []


def load_person():
    from hailo_yolo import HailoYolo                 # 키트의 YOLOv8 (AI 칩)
    yolo = HailoYolo(score_th=PERSON_SCORE)
    return lambda f: [d for d in yolo.detect(f) if d[0] == "person"], yolo.close


class View:
    """카메라 한 칸: 차선과 네모칸 그리기."""

    def __init__(self, name, mq=None):
        self.name, self.proc, self.seen, self.feet, self.dist = name, None, 0, {}, {}     # feet = 차선까지, dist = 카메라까지 (발 위치별)
        self.robot, self.cone_t = None, 0            # AUTO에 넘길 차선 값, 마지막으로 쓴 라바콘 값의 시간
        self.data = None                             # 사람을 새로 찾은 화면의 좌표 결과 (PPC에 넘김)
        self.psi = 0.0                               # 로봇이 차선에서 왼쪽으로 틀어진 각도 [rad] (차선을 놓치면 마지막 값)
        if CALIB[name].exists():
            self.proc = coord.CoordinateProcessor(str(CALIB[name]), mq=mq, rear=name == "rear")
        else:
            print(f"[screen] {CALIB[name].name} 없음 → {name} 화면은 빨간 테이프만 칠함 (거리 없음)", flush=True)

    def draw(self, frame, n, persons, cones, cone_t=0):
        """frame에 그려서 돌려줌. n = 사람을 찾은 화면 번호 (새 결과일 때만 거리를 다시 계산)."""
        img = frame.copy()
        k = frame.shape[1] / 640                     # 큰 화면은 줄여서 보여 주므로 글자와 선을 그만큼 크게
        thick = round(2 * k)
        boxes = [b for _, _, b in persons]
        if self.proc is None:
            img[self.red_tape(frame, boxes + [b for _, _, b in cones])] = (255, 0, 255)
        else:
            res = self.proc.process(hide_cones(frame, cones), [(*b, s) for _, s, b in persons] if n != self.seen else None, time.monotonic())
            cone = find_cone(cones, self.proc.H, res.lane, frame.shape, self.proc.img_size) if cone_t != self.cone_t else None
            self.robot, self.cone_t = lane_robot(res, self.name == "rear", cone), cone_t
            coord.draw_on_image(img, res.lane, self.proc.H)
            if res.lane.ok:
                self.psi = math.radians(res.robot["psi_deg"] or 0.0)
            if n != self.seen:                       # 발 위치로 네모칸과 작업자를 짝지음
                self.seen, self.feet = n, {}
                self.dist = {(round(w.u), round(w.v)): math.hypot(w.x_robot, w.y_robot) for w in res.workers if w.u is not None}
                self.data = {**res.to_dict(), "t": res.t}      # to_dict()는 시간을 반올림하므로 원래 값으로
                if res.lane.ok:
                    side = 1 if self.name == "front" else -1     # 위험한 차선(로봇 왼쪽)이 후방 화면에서는 오른쪽
                    self.feet = {(round(w.u), round(w.v)): coord.LANE_WIDTH / 2 - side * w.y for w in res.workers if w.u is not None}
            if not res.lane.ok:
                cv2.putText(img, "NO LANE", (round(10 * k), round(60 * k)), FONT, 0.8 * k, (0, 140, 255), thick)
        for found, color in ((persons, (0, 220, 0)), (cones, (0, 140, 255))):
            for label, score, b in found:
                x1, y1, x2, y2 = map(int, b)
                cv2.rectangle(img, (x1, y1), (x2, y2), color, thick)
                d = self.dist.get((round((b[0] + b[2]) / 2), round(b[3]))) if found is persons else None
                far = "" if d is None else f" {d * 100:.0f}cm"
                cv2.putText(img, f"{label} {score:.2f}{far}", (x1, max(round(18 * k), y1 - 6)), FONT, 0.6 * k, color, thick)
        for b in boxes:
            d = self.feet.get((round((b[0] + b[2]) / 2), round(b[3])))
            if d is not None:
                cv2.putText(img, f"{d * 100:.0f}cm", (int(b[0]), min(int(b[3] + 24 * k), img.shape[0] - 8)), FONT, 0.8 * k, (0, 0, 255), thick)
        return img

    @staticmethod
    def red_tape(frame, boxes):
        """흰 바닥 바로 옆의 빨간색 (사람·라바콘 네모 안은 뺌)."""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        floor = cv2.inRange(hsv, (0, 0, coord.BOARD_COLOR["v_min"]), (179, coord.BOARD_COLOR["s_max"], 255))
        mask = cv2.bitwise_and(coord.tape_mask_hsv(frame), cv2.dilate(floor, np.ones((15, 15), np.uint8)))
        for b in boxes:
            x1, y1, x2, y2 = (max(0, int(v)) for v in b)
            mask[y1:y2, x1:x2] = 0
        return mask > 0


class Screen:
    def __init__(self, bot):
        self.bot, self.mode, self.side_d = bot, MODES[0], None
        try:
            self.side = Ultrasonic()                 # 오른쪽 옆 초음파 (GPIO 23/24)
        except Exception as e:                       # 센서가 안 켜져도 화면은 나와야 함
            print(f"[screen] 옆 초음파: {e}", flush=True)
            self.side = None
        self.cams = {"front": Cam("전방 카메라", open_front, SIZE["front"]), "rear": Cam("후방 카메라", open_rear, SIZE["rear"])}
        self.person = Finder("사람 찾기", load_person, self.cams)
        self.mq, self.cache = MQ((WORKERS, REAR_WORKERS, LANE, CAR, CONES, ULTRASONICS, TARGET, MODE)), {}
        self.workers = self.rear_workers = self.lane = self.car = self.cones = None     # 받은 값 (None = 안 들어옴)
        self.ultrasonics = self.target = self.got_mode = None
        self.link = receive.RiskLink(MQ(receive.TOPICS))             # 위험한 작업자 고르기 → TARGET
        self.cut_mq = MQ(CutIn.TOPICS)
        self.cut = CutIn(self.cut_mq, use_rear=True)                 # 끼어들기
        self.follow = Follow()                                       # 작업자 추종
        self.auto = AutoDrive()                                      # 라인 추적
        self.guard = SideGuard(lambda on: bot.Ctrl_WQ2812_ALL(int(on), 0),      # AUTO 방호 (빨간 LED, 부저)
                               lambda on: bot.Ctrl_BEEP_Switch(int(on)))
        self.views = {name: View(name, self.mq) for name in self.cams}      # 좌표는 coordinate가 보냄 → receive()로 받음
        self.drawn = {name: (None, None) for name in self.cams}      # 카메라: (그린 재료의 번호, 그린 화면)
        w = 2 * VIEW_W
        self.buttons = {m: (w - 480 + i * 160, VIEW_H + 20, w - 340 + i * 160, VIEW_H + 90) for i, m in enumerate(MODES)}

    def set_mode(self, mode):
        self.mode = mode
        print(f"[screen] 모드: {mode}", flush=True)
        self.wheels([0] * 4)                         # 모드가 바뀌면 일단 정지

    def wheels(self, values):
        for m, v in enumerate(values):
            self.bot.Ctrl_Muto(m, v)

    def drive(self):
        """AUTO: 라인 추적, 위험하면 방호. MANUAL: PPC 추종 → cutin 끼어들기 → PPC 추종. STOP이면 바퀴를 움직이지 않음."""
        self.link.update()
        cmd, front = self.cut.step(), self.views["front"]
        if self.mode != "MANUAL" or self.cut.active:
            self.follow.reset()
        if self.mode != "AUTO":
            self.auto.reset()
            self.guard.reset()
        if self.mode == "STOP":
            return
        if self.mode == "AUTO":
            rear = self.views["rear"]
            guard = self.guard.step(front.data, rear.data, self.auto.tracker.direction, self.side_d)
            self.wheels(self.auto.step(front.robot, rear.robot, guard))
        elif cmd is None:                              # cutin이 할 일이 없음 → 추종
            self.wheels(self.follow.step(front.data, self.cut.side_d))
        else:
            self.wheels(motor_values(cmd, self.cut.robot_y, 0.0 if self.cut.straight else front.psi))

    def click(self, event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN:
            for m, (x1, y1, x2, y2) in self.buttons.items():
                if x1 <= x <= x2 and y1 <= y <= y2:
                    self.set_mode(m)

    def read_side(self):
        """오른쪽 옆 초음파 거리 [m]. 못 읽으면 None."""
        return None if self.side is None else self.side.read()

    def receive(self):
        """ZeroMQ로 최신 값을 받음. 안 들어오거나 오래됐으면 None."""
        self.workers = recv(self.mq, self.cache, WORKERS)
        self.rear_workers = recv(self.mq, self.cache, REAR_WORKERS)
        self.lane = recv(self.mq, self.cache, LANE)
        self.car = recv(self.mq, self.cache, CAR)
        self.cones = recv(self.mq, self.cache, CONES)
        self.ultrasonics = recv(self.mq, self.cache, ULTRASONICS)
        self.target = recv(self.mq, self.cache, TARGET)
        self.got_mode = recv(self.mq, self.cache, MODE)

    def cone_boxes(self, name):
        """받은 라바콘을 (받은 시간, [(이름, 점수, 네모)])로. 전방 카메라 값만 들어옴."""
        if name != "front" or self.cones is None:
            return 0, []
        return self.cache[CONES]["timestamp"], [
            ("cone" if c["d"] is None else f"cone {c['d'] * 100:.0f}cm", c["score"], c["bbox"]) for c in self.cones["cones"]]

    def received_text(self):
        """받은 값 두 줄. 위치는 앞쪽/옆 [cm], LANE = 로봇에서 왼쪽 테이프까지. 안 들어온 값은 --."""
        cm = lambda v: "--" if v is None else f"{v * 100:.0f}"
        lane, car, target = self.lane or {}, self.car or {}, self.target or {}
        people, behind = ("--" if m is None else " ".join(
            [str(len(m["workers"]))] + [f"#{w['id']} {cm(w['x'])}/{cm(w['y'])}" for w in m["workers"][:3]]) for m in (self.workers, self.rear_workers))
        cones = "--" if self.cones is None else len(self.cones["cones"])
        who = "--" if target.get("target_id") is None else \
            f"#{target['target_id']} {cm(target.get('target_x'))}/{cm(target.get('target_y'))}"
        mode = "MODE --" if self.got_mode is None else LABEL.get(self.got_mode["mode"], self.got_mode["mode"])
        return (f"LANE {cm(lane.get('robot_d') if lane.get('lane_detected') else None)}  WORKERS {people}  REAR {behind}",
                f"CAR {cm(car.get('car_d'))}  CONES {cones}  TARGET {who}  {mode}  CUTIN {self.cut.state}  PPC {self.follow.why or '--'}  AUTO {self.auto.tracker.state} {self.guard.why}")

    @staticmethod
    def fit(img):
        """비율을 지켜 한 칸에 맞춤 (남는 곳은 검은색)."""
        view = np.zeros((VIEW_H, VIEW_W, 3), np.uint8)
        k = min(VIEW_W / img.shape[1], VIEW_H / img.shape[0])
        w, h = round(img.shape[1] * k), round(img.shape[0] * k)
        x, y = (VIEW_W - w) // 2, (VIEW_H - h) // 2
        view[y:y + h, x:x + w] = cv2.resize(img, (w, h))
        return view

    def render(self):
        img = np.full((VIEW_H + PANEL_H, 2 * VIEW_W, 3), 40, np.uint8)
        for i, (name, cam) in enumerate(self.cams.items()):
            n, frame = cam.read()
            if frame is None:
                view = np.zeros((VIEW_H, VIEW_W, 3), np.uint8)
                cv2.putText(view, "NO CAMERA", (VIEW_W // 2 - 110, VIEW_H // 2), FONT, 1.2, (0, 0, 255), 2)
            else:
                (pn, persons), (cn, cones) = self.person.boxes(name), self.cone_boxes(name)
                key = (n, pn, cn, len(persons), len(cones))
                if key != self.drawn[name][0]:       # 카메라 화면이나 네모칸이 바뀐 때만 다시 계산
                    self.drawn[name] = key, self.fit(self.views[name].draw(frame, pn, persons, cones, cn))
                view = self.drawn[name][1].copy()
            cv2.putText(view, name.upper(), (10, 26), FONT, 0.8, (0, 0, 0), 4)
            cv2.putText(view, name.upper(), (10, 26), FONT, 0.8, (0, 255, 255), 2)
            img[:VIEW_H, i * VIEW_W:(i + 1) * VIEW_W] = view
        side_d = (self.ultrasonics or {}).get("side_d")
        side = "--" if side_d is None else f"{side_d * 100:.1f} cm"
        cv2.putText(img, f"SIDE {side}", (16, VIEW_H + 34), FONT, 1.0, (255, 255, 255), 2)
        for i, line in enumerate(self.received_text()):
            cv2.putText(img, line, (16, VIEW_H + 58 + 20 * i), FONT, 0.5, (255, 255, 255), 1)
        off = [text for bad, text in ((self.person.error, "PERSON AI OFF"), (self.cones is None, "NO CONE DATA")) if bad]
        cv2.putText(img, "  ".join(off), (16, VIEW_H + 102), FONT, 0.6, (0, 0, 255), 2)
        for m, (x1, y1, x2, y2) in self.buttons.items():
            on = (0, 0, 200) if m == "STOP" else (0, 150, 0)
            cv2.rectangle(img, (x1, y1), (x2, y2), on if m == self.mode else (110, 110, 110), -1)
            tw = cv2.getTextSize(LABEL[m], FONT, 0.9, 2)[0][0]
            cv2.putText(img, LABEL[m], ((x1 + x2 - tw) // 2, y1 + 45), FONT, 0.9, (255, 255, 255), 2)
        return img

    def run(self):
        """창을 닫거나 q를 누를 때까지 돌음."""
        window = os.name == "nt" or bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
        if not window:
            print("[screen] 연결된 모니터(데스크톱)가 없음 → 화면 없이 초음파·모드만 보냄 (Ctrl+C로 종료)", flush=True)
        threads = (*self.cams.values(), self.person) if window else ()
        title, next_send = "main", 0.0
        try:
            self.set_mode("STOP")
            for w in threads:
                w.start()
            if window:
                cv2.namedWindow(title)
                cv2.setMouseCallback(title, self.click)
            while True:
                self.receive()
                now = time.monotonic()
                if now >= next_send:
                    next_send, self.side_d = now + 1 / SEND_HZ, self.read_side()
                    send(self.mq, ULTRASONICS, side_f=None, side_d=self.side_d)
                    send(self.mq, MODE, mode=self.mode)
                self.drive()
                if not window:
                    time.sleep(0.02)
                    continue
                cv2.imshow(title, self.render())
                key = cv2.waitKey(15) & 0xFF
                if key == ord("q") or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                    break
                if chr(key) in "123":
                    self.set_mode(MODES[int(chr(key)) - 1])
        finally:
            self.set_mode("STOP")                    # 바퀴부터 정지
            for w in reversed(threads):              # 물체 찾기를 먼저 끄고 카메라를 닫음
                w.stop()
            self.cut.close()
            self.guard.reset()                       # LED, 부저 끄기
            if self.side is not None:
                self.side.close()
            for mq in (self.mq, self.link.mq, self.cut_mq):
                mq.close()
            if window:
                cv2.destroyAllWindows()
