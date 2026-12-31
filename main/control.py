# 김예은 : 통합 기능 (카메라 읽기, 사람 찾기, 좌표 계산, 모드별 주행, ZeroMQ)

# 12.28 screen.py에서 분리

# main.py가 만들어 button.py에 넘김. 그리기는 screen.py, 버튼은 button.py
# 받는 값 (recv): topics.py의 모든 토픽
# AUTO이면 라인 추적(auto/driving)이 왼쪽 테이프를 따라 왕복하며 라바콘을 피하고(전방·후방 화면에서 직접 찾음), 작업자가 위험하면 방호(auto/avoidance_side)가 끼어들거나 정지
# MANUAL이면 작업자 추종(PPC) → 위험하면 끼어들기(cutin) → 끝나면 다시 추종. STOP을 누르거나 끝내면 바로 정지
# 보내는 값: decision.mode (mode), sensor.ultrasonics (side_d [m], 못 재면 None)
#     simulation/team_input이 받는 값 (simulation/docs/main_requests.md): perception.detections (사람·차량·라바콘 네모칸),
#     perception.lane_pose (카메라별 차선 기준 자세), control.wheels (바퀴 모터값)
import json
import math
import sys
import threading
import time
from pathlib import Path

import cv2
import zmq

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "coordinate")]
import coordinate as coord
from auto.avoidance_side.guard import SideGuard
from auto.driving import receive as auto_receive
from auto.driving.auto_drive import AutoDrive, lane_robot
from auto.driving.cone import find_cone, hide_cones
from communication.interface import recv, send
from communication.MQ import MQ
from communication.topics import (CAR, CONES, DETECTIONS, LANE, LANE_POSE, MODE, REAR_WORKERS, REQUEST_MODE, STATUS_MAIN, TARGET, ULTRASONICS, VEHICLE_RISK, WHEELS,
                                  WORKER_LINE_DISTANCE, WORKER_LINE_TIME, WORKER_POSITION, WORKER_VISIBLE, WORKERS)
from manual.cutin.cutin import CutIn
from manual.cutin.ultrasonic import Ultrasonic
from manual.cutin.wheels import motor_values
from manual.driving import receive
from manual.driving.follow import Follow
from pitch_calibration import StartupProbe, TapeProbe
from stop import EStop

FRONT_SOURCE = 0     # 전방 USB 카메라 번호
REAR_NUM = 0         # 후방 파이 카메라 번호
CALIB = {"front": ROOT / "coordinate" / "calib_front.npz", "rear": ROOT / "coordinate" / "calib_rear.npz"}   # 카메라 보정 파일
coord.BOARD_COLOR.update(s_max=100, v_min=80)      # 어두운 흰 바닥에서도 테이프를 찾게 (cutin_test.py와 같은 값)
KINDS = ("person", "car", "motorcycle", "bus", "truck")      # YOLO 결과에서 남기는 물체. 추종·방호에는 사람만 넘김
BOX_TIME = 1.0       # 이보다 오래된 네모칸은 지움 [s]
OPEN_TIME, OPEN_SIDE = 0.5, 3.9      # AUTO 방호가 5cm 정지한 뒤 초음파가 이 시간[s] 동안 못 재면 옆이 비었다고(3.9 m) 알려 줌. 너무 일찍 출발하면 시간을 올림
PITCH_WAIT = 5.0     # 시작할 때 전방 각도 보정을 기다리는 시간 [s]. 넘으면 매 화면 보정하며 바로 움직임 (그만큼 거리가 덜 정확할 수 있음)
SEND_HZ = 10         # 모드·초음파 값을 읽고 보내는 횟수 [Hz]
RED, YELLOW = 0, 3   # Raspbot_Lib의 LED 색 번호
WARN_HZ, DANGER_HZ = 2, 5            # 차량 경고 LED가 1초에 깜빡이는 횟수: 2단계, 3단계 (simulation/alarm과 같은 값)
RISK_KEEP = 1.0      # 차량 경고가 끊겨도 마지막 단계를 유지하는 시간 [s]. 넘으면 끊김 = 빨강 계속 (simulation/vehicle_risk/README.md)
BEEP_EVERY, BEEP_TIME = 0.5, 0.12    # 차량 경고 2단계 부저: 이 간격으로, 이만큼 울림 [s]
WEB_KEEP = 1.0       # 웹에서 켠 모드는 웹 요청이 이 시간 동안 끊기면 정지 [s]
VIDEO_ADDR = "tcp://127.0.0.1:5572"   # 웹에 카메라 영상을 보내는 주소
VIDEO_HZ, VIDEO_W, VIDEO_Q = 10, 640, 70      # 카메라당 초당 장수, 폭 [px], JPEG 품질
WEB_FRESH = 0.5      # 버튼을 누른 지 이보다 오래된 모드 시작 요청은 무시 [s]
MODES = ("STOP", "MANUAL", "AUTO")           # AUTO = auto 폴더 기능, MANUAL = manual 폴더 기능
SIZE = {"front": (640, 480), "rear": (1280, 720)}      # 찍는 크기. 보정 파일을 만든 크기와 같아야 거리가 맞음
REAR_SENSOR = (2304, 1296)      # 후방 센서를 읽는 방식. 화각 전체를 씀 (안 정하면 가운데만 읽어 확대될 수 있고, 그러면 calib_rear.npz와 안 맞아 거리가 틀림)
REAR_FOCUS = {"AfMode": 0, "LensPosition": 1.0}      # 후방 초점 고정 (AfMode 0 = 수동). 보정할 때와 같아야 거리가 맞음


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
    cam.configure(cam.create_video_configuration(main={"size": SIZE["rear"], "format": "RGB888"},
                                                 raw={"size": REAR_SENSOR}))
    cam.set_controls(REAR_FOCUS)
    cam.start()
    return lambda: cv2.rotate(cam.capture_array(), cv2.ROTATE_180), cam.close      # 카메라가 거꾸로 달려 있어 180도 돌림


class Worker(threading.Thread): # 카메라 읽기와 사람 찾기를 화면·주행과 동시에 실행

    def __init__(self):
        super().__init__(daemon=True)
        self.stopped, self.error = threading.Event(), ""

    def run(self):
        while not self.stopped.is_set():
            try:
                self.work()
            except Exception as e:                   # 하나가 고장 나도 나머지는 계속 돌아야 함
                if str(e) != self.error:
                    print(f"[control] {self.label}: {e}", flush=True)
                self.error = str(e) or type(e).__name__
                self.stopped.wait(1.0)

    def stop(self):
        self.stopped.set()
        if self.is_alive():
            self.join(3.0)


class Cam(Worker): # 카메라 하나를 계속 읽어 가장 새 화면만 남김

    def __init__(self, label, opener, size):
        super().__init__()
        self.label, self.opener, self.size, self.latest = label, opener, size, (0, 0.0, None)     # (번호, 찍은 시간, 화면)
        self.times = [0.0] * 64                      # 최근 화면들의 찍은 시간. when()으로 봄

    def work(self):
        shoot, close = self.opener()
        try:
            while not self.stopped.is_set():
                frame = shoot()
                if frame is None:
                    raise RuntimeError("카메라 영상이 없음")
                if frame.shape[1::-1] != self.size:
                    frame = cv2.resize(frame, self.size)
                n, t = self.latest[0] + 1, time.monotonic()
                self.times[n % 64] = t
                self.latest, self.error = (n, t, frame), ""
        finally:
            close()

    def read(self):
        """(번호, 화면). 1초 넘게 새 화면이 없으면 (번호, None)."""
        n, t, frame = self.latest
        return n, frame if time.monotonic() - t < 1.0 else None

    def when(self, n):
        """n번 화면을 찍은 시간. 최근 64장까지만 앎."""
        return self.times[n % 64]


class Finder(Worker):
    """두 카메라를 번갈아 보며 물체를 찾음. load() → (화면 → [(이름, 점수, (x1, y1, x2, y2))], 닫기 함수)."""

    def __init__(self, label, load, cams):
        super().__init__()
        self.label, self.load, self.cams = label, load, cams
        self.found = {name: (0, 0.0, [], 0.0) for name in cams}      # 카메라: (화면 번호, 찾은 시간, 네모들, 찍은 시간)

    def work(self):
        detect, close = self.load()
        try:
            while not self.stopped.is_set():
                new = False
                for name, cam in self.cams.items():
                    n, frame = cam.read()
                    if frame is not None and n != self.found[name][0]:
                        shot = cam.when(n)           # 찾는 동안 새 화면이 와도 이 화면의 시간을 씀
                        boxes, new = detect(frame), True
                        self.found[name] = (n, time.monotonic(), boxes, shot)
                self.error = ""
                self.stopped.wait(0 if new else 0.01)
        finally:
            close()

    def boxes(self, name):
        """(화면 번호, 사람 네모들). 오래됐으면 빈 목록. 차량은 뺌 (작업자로 보지 않게)."""
        n, t, boxes, _ = self.found[name]
        return n, [b for b in boxes if b[0] == "person"] if time.monotonic() - t < BOX_TIME else []

    def cars(self, name):
        """차량 네모들. 화면에 그리기만 함. 오래됐으면 빈 목록."""
        n, t, boxes, _ = self.found[name]
        return [b for b in boxes if b[0] in KINDS and b[0] != "person"] if time.monotonic() - t < BOX_TIME else []

    def cones(self, name):
        """(화면 번호, 라바콘 네모들). 오래됐으면 (0, 빈 목록)."""
        n, t, boxes, _ = self.found[name]
        return (n, [b for b in boxes if b[0] == "cone"]) if time.monotonic() - t < BOX_TIME else (0, [])

    def stamp(self, robot, name, shot):
        """AUTO에 넘길 값에 찍은 시각을 넣음. 늦게 보이는 만큼 더 간 것을 driving.py가 계산에 넣게."""
        robot["shot"] = shot
        if robot["cone"]:
            robot["cone"]["shot"] = self.found[name][3]


def find_cones(yolo, frame):
    """화면 하나의 라바콘 [("cone", 점수, 네모)]. 모델은 640x480을 받으므로 후방(1280x720)은 줄이고 위아래를 60줄씩 채움."""
    h, w = frame.shape[:2]
    if (w, h) == SIZE["front"]:
        return yolo.boxes(frame)
    k = w / 640
    small = cv2.copyMakeBorder(cv2.resize(frame, (640, 360)), 60, 60, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return [(name, p, (x1 * k, max(0, y1 - 60) * k, x2 * k, min(360, y2 - 60) * k)) for name, p, (x1, y1, x2, y2) in yolo.boxes(small)]


class Video(Worker):
    """웹에 카메라 영상을 보냄. [카메라 이름, {"t": 찍은 시간}, JPEG]. 웹이 받고 있는 카메라만 압축하므로 안 볼 때는 부담이 없음."""

    def __init__(self, cams):
        super().__init__()
        self.label, self.cams = "웹 영상", cams

    def work(self):
        sock = zmq.Context.instance().socket(zmq.XPUB)       # XPUB = 누가 받고 있는지 알 수 있음
        sock.setsockopt(zmq.LINGER, 0)
        sock.setsockopt(zmq.SNDHWM, 2)                       # 밀리면 쌓지 않고 버림
        want, sent = set(), {}
        try:
            sock.bind(VIDEO_ADDR)
            while not self.stopped.wait(1 / VIDEO_HZ):
                while sock.poll(0):
                    m = sock.recv()
                    (want.add if m[:1] == b"\x01" else want.discard)(m[1:].decode())
                for name in want & self.cams.keys():
                    n, t, frame = self.cams[name].latest
                    if frame is None or sent.get(name) == n:
                        continue
                    sent[name], h = n, round(frame.shape[0] * VIDEO_W / frame.shape[1])
                    small = frame if frame.shape[1] == VIDEO_W else cv2.resize(frame, (VIDEO_W, h))
                    ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, VIDEO_Q])
                    if ok:
                        sock.send_multipart([name.encode(), json.dumps({"t": t}).encode(), jpg.tobytes()])
        finally:
            sock.close()


class View:
    """카메라 하나의 좌표 계산: 차선, 사람 거리, 주행에 넘길 값."""

    def __init__(self, name, mq=None):
        self.name, self.seen, self.feet, self.dist = name, 0, {}, {}     # feet = 차선까지, dist = 카메라까지 (발 위치별)
        self.lane = None                             # 찾은 차선 (화면에 그릴 때 씀)
        self.robot, self.cone_t = None, 0            # AUTO에 넘길 차선 값, 마지막으로 쓴 라바콘 화면의 번호
        self.hidden, self.missed = [], 0             # 차선을 찾을 때 가릴 라바콘, 라바콘을 연속으로 못 찾은 횟수
        self.data = None                             # 사람을 새로 찾은 화면의 좌표 결과 (PPC에 넘김)
        self.pose = dict(ok=False, y=None, psi_deg=None)      # 마지막 화면의 로봇 자세 (LANE_POSE로 보냄)
        self.psi = 0.0                               # 로봇이 차선에서 왼쪽으로 틀어진 각도 [rad] (차선을 놓치면 마지막 값)
        self.proc = coord.CoordinateProcessor(str(CALIB[name]), mq=mq, rear=name == "rear")
        self.probe, self.shown = None, ("", 0.0)      # 전방만: 시작할 때 위아래 각도(Pitch) 보정, 마지막으로 출력한 상태와 시간
        self.t_first = None                          # 첫 화면을 받은 시간 (보정을 얼마나 기다렸는지 셈)
        if name == "front":
            self.probe = self.proc.lane_det = StartupProbe(self.proc.lane_det.H0, self.proc.img_size)

    @property
    def ready(self):
        """Pitch 보정이 끝났는지. 끝나기 전에는 거리를 믿을 수 없어 바퀴를 움직이지 않음."""
        return self.probe is None or self.probe.locked

    def show_progress(self):
        """보정 상태를 바뀔 때만, 0.5초에 한 번까지 출력."""
        now, text = time.monotonic(), self.probe.progress
        if text != self.shown[0] and (self.ready or now - self.shown[1] >= 0.5):
            self.shown = text, now
            print(f"[control] 전방 각도 보정: {text}" + ("" if self.ready else " (정지 상태로 양쪽 빨간 테이프가 보여야 함)"), flush=True)

    def update(self, frame, n, persons, cones, cone_t=0):
        """새 화면으로 다시 계산. n = 사람을 찾은 화면 번호 (새 결과일 때만 거리를 다시 계산), cone_t = 라바콘을 찾은 화면 번호 (0 = 안 찾음)."""
        if cone_t != self.cone_t:                    # 잠깐 놓치면 직전 자리를 가림. 안 가리면 빨간 라바콘을 테이프로 착각함
            self.missed = 0 if cones else self.missed + 1
            if cones or self.missed > 3 or not cone_t:
                self.hidden = cones
        now = time.monotonic()
        if self.t_first is None:
            self.t_first = now
        if not self.ready and now - self.t_first > PITCH_WAIT:
            print(f"[control] 전방 각도 보정이 {PITCH_WAIT:.0f}초 안에 안 끝남 ({self.probe.progress}) → 매 화면 보정하며 움직임", flush=True)
            self.probe, self.proc.lane_det = None, TapeProbe(self.probe.H0, self.proc.img_size)
        waiting = not self.ready
        res = self.proc.process(hide_cones(frame, self.hidden), [(*b, s) for _, s, b in persons] if n != self.seen else None, time.monotonic())
        if waiting:
            self.show_progress()
        cone = find_cone(cones, self.proc.H, res.lane, frame.shape, self.proc.img_size) if cone_t != self.cone_t else None
        self.robot, self.cone_t = lane_robot(res, self.name == "rear", cone), cone_t
        self.lane = res.lane
        ok, y, psi = (res.robot[k] for k in ("ok", "y", "psi_deg"))
        self.pose = dict(ok=True, y=float(y), psi_deg=float(psi)) if ok and None not in (y, psi) else dict(ok=False, y=None, psi_deg=None)
        if res.lane.ok:
            self.psi = math.radians(res.robot["psi_deg"] or 0.0)
        if n != self.seen:                       # 발 위치로 네모칸과 작업자를 짝지음
            self.seen, self.feet = n, {}
            self.dist = {(round(w.u), round(w.v)): math.hypot(w.x_robot, w.y_robot) for w in res.workers if w.u is not None}
            self.data = {**res.to_dict(), "t": res.t}      # to_dict()는 시간을 반올림하므로 원래 값으로
            if res.lane.ok:
                side = 1 if self.name == "front" else -1     # 위험한 차선(로봇 왼쪽)이 후방 화면에서는 오른쪽
                self.feet = {(round(w.u), round(w.v)): coord.LANE_WIDTH / 2 - side * w.y for w in res.workers if w.u is not None}


class Control:
    def __init__(self, bot):
        self.bot, self.mode, self.side_d = EStop(bot), MODES[0], None      # 바퀴는 긴급 정지(stop.py)를 거쳐야만 움직임
        self.open_since = None                       # AUTO 방호: 5cm 정지 뒤 초음파가 못 재기 시작한 시간
        self.bot.start()
        try:
            self.side = Ultrasonic()                 # 오른쪽 옆 초음파 (GPIO 23/24)
        except Exception as e:                       # 센서가 안 켜져도 나머지는 돌아야 함
            print(f"[control] 옆 초음파: {e}", flush=True)
            self.side = None
        self.cams = {"front": Cam("전방 카메라", open_front, SIZE["front"]), "rear": Cam("후방 카메라", open_rear, SIZE["rear"])}
        self.person, self.cone_off = Finder("사람·라바콘 찾기", self.load_yolo, self.cams), False
        self.video = Video(self.cams)                # 웹에 보내는 카메라 영상
        self.mq, self.cache = MQ((WORKERS, REAR_WORKERS, LANE, CAR, CONES, ULTRASONICS, TARGET, MODE, VEHICLE_RISK,
                                  WORKER_POSITION, WORKER_VISIBLE, WORKER_LINE_DISTANCE, WORKER_LINE_TIME, REQUEST_MODE)), {}
        self.link = receive.RiskLink(MQ(receive.TOPICS))             # 위험한 작업자 고르기 → TARGET
        self.auto_link = auto_receive.SimLink(MQ(auto_receive.TOPICS))      # 뒤차 위험, 추적 중인 작업자 → 방호(guard)에 전달
        self.cut_mq = MQ(CutIn.TOPICS)
        self.motor, self.sent = [0] * 4, dict.fromkeys(self.cams, 0)      # 지금 바퀴 모터값, DETECTIONS로 보낸 마지막 화면 번호
        self.want = {"cutin": False, "guard": False, "beep": False}  # LED·부저를 켜 달라는 요청. 실제로 켜는 것은 alarm()
        self.lit = (None, False)                                     # 지금 켜져 있는 (LED 색, 부저)
        self.cut = CutIn(self.cut_mq, set_led=lambda on: self.want.update(cutin=on), use_rear=True)      # 끼어들기
        self.follow = Follow()                                       # 작업자 추종
        self.auto = AutoDrive()                                      # 라인 추적
        self.guard = SideGuard(lambda on: self.want.update(guard=on), lambda on: self.want.update(beep=on))      # AUTO 방호
        self.views = {name: View(name, self.mq) for name in self.cams}      # 좌표는 coordinate가 보냄 → receive()로 받음
        self.scenes = {name: None for name in self.cams}     # 카메라: (번호, 화면, 사람, 라바콘, 차량). 화면이 없으면 None
        self.next_send = 0.0
        self.web_on, self.web_seq = False, None      # 지금 모드를 웹에서 켰는지, 마지막으로 처리한 요청 번호

    def load_yolo(self):
        """사람, 차량, 라바콘을 한 번에 찾는 AI 칩 모델 하나. 모든 모드에서 셋 다 인식함. 켜지 못하면 키트의 기본 모델로 사람과 차량만 찾음."""
        try:
            from dataset.coneleng import ConeLength
            yolo, self.cone_off = ConeLength(), False
        except Exception as e:
            print(f"[control] 합친 모델을 못 켬 → AUTO에서 라바콘을 피하지 못함: {e}", flush=True)
            from hailo_yolo import HailoYolo         # 키트의 YOLOv8 (AI 칩)
            yolo, self.cone_off = HailoYolo(), True

        def detect(frame):
            return [d for d in yolo.detect(frame) if d[0] in KINDS or d[0] == "cone"]
        return detect, yolo.close

    def set_mode(self, mode):
        if mode != "STOP" and (self.bot.on or self.bot.pressed):
            print("[control] 긴급 정지 중이라 모드를 시작하지 않음", flush=True)
            return
        self.mode, self.web_on = mode, False         # 웹에서 켠 것이면 web()이 다시 True로 바꿈
        coord.config.LANE_FIT["psi_max_deg"] = 35.0 if mode == "MANUAL" else 10.0      # 모드 1은 많이 틀어져도 각도를 잼. 모드 2는 라바콘을 테이프로 착각하지 않게 10도
        print(f"[control] 모드: {mode}", flush=True)
        self.wheels([0] * 4)                         # 모드가 바뀌면 일단 정지

    def wheels(self, values):
        self.motor = values
        for m, v in enumerate(values):
            self.bot.Ctrl_Muto(m, v)

    def drive(self):
        """AUTO: 라인 추적, 위험하면 방호. MANUAL: PPC 추종 → cutin 끼어들기 → PPC 추종. STOP이면 바퀴를 움직이지 않음."""
        self.link.update(hidden=not self.cut.active)      # 가려진 작업자는 끼어들기를 시작할 때만 봄
        self.auto_link.update()
        cmd, front = self.cut.step(self.views["rear"].robot), self.views["front"]      # 후면 차선 값은 복귀할 때 테이프 끝까지 후진하는 데 씀
        if self.mode != "MANUAL" or self.cut.active:
            self.follow.watch(front.data)            # 추종은 멈추고 최근 화면만 기억 (시작할 때 바로 출발하게)
        if self.mode != "AUTO":
            self.auto.reset()
            self.guard.reset()
        back = self.cut.back_wheels(front.robot, self.views["rear"].robot)      # 막은 뒤 후진하는 모터값 (후진 중이 아니면 None)
        if self.mode == "STOP" or not front.ready:      # 전방 각도 보정 중에도 정지
            return
        if self.mode == "AUTO":
            rear = self.views["rear"]
            self.guard.risk_level = self.auto_link.risk_level
            side = self.side_d
            if self.guard.why != "waiting_for_right_clear" or side is not None:
                self.open_since = None
            else:                                    # 5cm 정지 뒤 초음파가 못 잼 (옆이 트이면 못 잼) → 계속되면 떠난 것으로 봄
                self.open_since = self.open_since or time.monotonic()
                if time.monotonic() - self.open_since >= OPEN_TIME:
                    side = OPEN_SIDE
            guard = self.guard.step(*self.auto_link.views(front.data, rear.data), self.auto.tracker.direction, side)
            if self.guard.why == "worker_not_beside":      # 작업자 자리를 지나쳤는데 옆에 없음 → 방호를 끝내고 라인 추적으로
                self.guard.reset()
            if self.guard.why == "no_lane" and not self.guard._held:      # 막는 중이 아니면 라인을 놓친 처리는 driving.py에 맡김 (라인 끝: 반대쪽 카메라로 이어 가서 돌아섬)
                guard = None
            self.wheels(self.auto.step(front.robot, rear.robot, guard))
        elif back is not None:
            self.wheels(back)
        elif not self.cut.active:      # 끼어드는 중이 아님 → 추종
            self.wheels(self.follow.step(front.data, self.cut.side_d))
        else:
            self.wheels(motor_values(cmd, self.cut.robot_y, 0.0 if self.cut.straight else front.psi if self.cut.psi is None else self.cut.psi))

    def alarm(self):
        """LED와 부저를 켜고 끄는 유일한 곳. 차량 경고(VEHICLE_RISK)가 먼저이고, 없으면 끼어들기·방호의 요청대로 (빨강, 부저)."""
        now, lost = time.monotonic(), self.vehicle_risk is None
        level = 0 if lost else self.vehicle_risk["level"]
        if lost:                                     # 끊김: 후방을 못 봄. 0단계(차 없음)와 다름. 빨강 계속, 부저는 방호의 요청대로
            led, beep = RED, self.want["beep"]
        elif level >= 3:                             # 위험: 빨강 빠르게 깜빡임, 부저 계속
            led, beep = RED if now * DANGER_HZ % 1 < 0.5 else None, True
        elif level == 2:                             # 경고: 노랑 깜빡임, 부저 짧게 반복
            led, beep = YELLOW if now * WARN_HZ % 1 < 0.5 else None, now % BEEP_EVERY < BEEP_TIME
        elif level == 1:                             # 주의: 노랑 켜짐
            led, beep = YELLOW, False
        else:
            led, beep = RED if self.want["cutin"] or self.want["guard"] else None, self.want["beep"]
        if led != self.lit[0]:                       # 바뀔 때만 보냄
            self.bot.Ctrl_WQ2812_ALL(int(led is not None), led or 0)
        if beep != self.lit[1]:
            self.bot.Ctrl_BEEP_Switch(int(beep))
        self.lit = led, beep

    def read_side(self):
        """오른쪽 옆 초음파 거리 [m]. 못 읽으면 None."""
        return None if self.side is None else self.side.read()

    def receive(self):
        """ZeroMQ로 최신 값을 받음. 안 들어오거나 오래됐으면 None."""
        self.workers = recv(self.mq, self.cache, WORKERS)
        self.rear_workers = recv(self.mq, self.cache, REAR_WORKERS)
        self.lane = recv(self.mq, self.cache, LANE)
        self.car = recv(self.mq, self.cache, CAR)
        self.ultrasonics = recv(self.mq, self.cache, ULTRASONICS)
        self.target = recv(self.mq, self.cache, TARGET)
        self.got_mode = recv(self.mq, self.cache, MODE)
        # 임시: simulation의 vehicle_risk, worker_tracker가 보내는 값. 화면에 보여 주고, vehicle_risk는 alarm()도 씀 (작업자 번호는 WORKERS와 다름)
        self.vehicle_risk = recv(self.mq, self.cache, VEHICLE_RISK, timeout=RISK_KEEP)
        self.worker_position = recv(self.mq, self.cache, WORKER_POSITION)
        self.worker_visible = recv(self.mq, self.cache, WORKER_VISIBLE)
        self.worker_line_distance = recv(self.mq, self.cache, WORKER_LINE_DISTANCE)
        self.worker_line_time = recv(self.mq, self.cache, WORKER_LINE_TIME)
        self.cones = recv(self.mq, self.cache, CONES)                # 다른 프로그램이 보낸 라바콘 (AUTO가 아닐 때 씀)

    def web(self):
        """웹 요청 처리. STOP은 항상, 모드 시작은 방금 누른 새 요청만 받음. 웹에서 켠 모드는 웹이 끊기면 정지."""
        r = recv(self.mq, self.cache, REQUEST_MODE, timeout=WEB_KEEP)
        if r is None or None in r.values():
            if self.web_on:
                print("[control] 웹 연결이 끊겨 정지", flush=True)
                self.set_mode("STOP")
            return
        if r["seq"] == self.web_seq:                 # 이미 처리한 요청이 반복해서 온 것
            return
        self.web_seq = r["seq"]
        if r["mode"] == "STOP":
            self.set_mode("STOP")
        elif self.views["front"].ready and not self.bot.on and 0 <= time.monotonic() - r["t"] <= WEB_FRESH:
            self.set_mode(r["mode"])
            self.web_on = True

    def status(self):
        """STATUS_MAIN으로 보낼 값."""
        return dict(t=time.monotonic(), mode=self.mode, ready=bool(self.views["front"].ready), web_on=self.web_on, web_seq=self.web_seq,
                    cutin=str(self.cut.state), follow=str(self.follow.why or ""), auto=str(self.auto.tracker.state),
                    direction=int(self.auto.tracker.direction), guard=str(self.guard.why or ""),
                    led={None: "OFF", RED: "RED", YELLOW: "YELLOW"}[self.lit[0]], beep=bool(self.lit[1]),
                    front_error=self.cams["front"].error, rear_error=self.cams["rear"].error, ai_error=self.person.error)

    def cone_boxes(self, name):
        """받은 라바콘을 (받은 시간, [(이름, 점수, 네모)])로. 전방 카메라 값만 들어옴."""
        if name != "front" or self.cones is None:
            return 0, []
        return self.cache[CONES]["timestamp"], [
            ("cone" if c["d"] is None else f"cone {c['d'] * 100:.0f}cm", c["score"], c["bbox"]) for c in self.cones["cones"]]

    def look(self):
        """카메라 화면이나 네모칸이 바뀐 때만 좌표를 다시 계산."""
        for name, cam in self.cams.items():
            n, frame = cam.read()
            if frame is None:
                self.scenes[name] = None
                continue
            (pn, persons), (cn, cones) = self.person.boxes(name), self.person.cones(name) if self.mode == "AUTO" or not self.cone_off else self.cone_boxes(name)
            if not self.views[name].ready and self.scenes[name] is not None and n == self.scenes[name][0][0]:
                continue                             # 각도 보정 중에는 같은 화면을 두 번 세지 않음
            key = (n, pn, len(persons))              # 라바콘만 새로 찾은 것은 다음 화면에서 함께 (같은 화면을 두 번 계산하면 그만큼 늦어짐)
            if self.scenes[name] is None or key != self.scenes[name][0]:
                self.views[name].update(frame, pn, persons, cones, cn)
                self.person.stamp(self.views[name].robot, name, cam.when(n))
                if self.scenes[name] is None or n != self.scenes[name][0][0]:      # 새 화면일 때만
                    send(self.mq, LANE_POSE, t=cam.when(n), camera=name, **self.views[name].pose)
                self.scenes[name] = key, frame, persons, cones, self.person.cars(name)

    def report(self):
        """team_input에 보냄. 바퀴는 매 바퀴(STOP이어도), 물체는 YOLO가 새 화면을 끝냈을 때 한 번 (없으면 빈 목록, 멈추면 안 보냄)."""
        fl, rl, fr, rr = (float(max(-255, min(255, v))) for v in self.motor)
        send(self.mq, WHEELS, t=time.monotonic(), fl=fl, rl=rl, fr=fr, rr=rr)
        for name, (n, _, boxes, shot) in list(self.person.found.items()):
            if n != self.sent[name]:
                self.sent[name] = n
                send(self.mq, DETECTIONS, t=shot, camera=name,
                     boxes=[dict(label=k, score=float(p), bbox=[float(v) for v in b]) for k, p, b in boxes])

    def start(self):
        """카메라 읽기와 사람 찾기를 시작."""
        for w in (*self.cams.values(), self.person, self.video):
            w.start()

    def step(self):
        """한 바퀴: 값 받기 → 초음파·모드 보내기 → 바퀴 → LED·부저 → 물체·바퀴 값 보내기 → 좌표 계산."""
        if self.bot.pressed:                         # 긴급 정지를 누름 → 모드도 STOP으로 (해제해도 저절로 다시 움직이지 않게)
            self.set_mode("STOP")
            self.bot.pressed = False
        self.receive()
        self.web()
        now = time.monotonic()
        if now >= self.next_send:
            self.next_send, self.side_d = now + 1 / SEND_HZ, self.read_side()
            send(self.mq, ULTRASONICS, side_f=None, side_d=self.side_d)
            send(self.mq, MODE, mode=self.mode if self.views["front"].ready else "STOP")      # 각도 보정 중에는 모두 정지
            send(self.mq, STATUS_MAIN, **self.status())
        self.drive()
        self.alarm()
        self.report()
        self.look()

    def close(self):
        self.set_mode("STOP")                        # 바퀴부터 정지
        for w in (self.video, self.person, *reversed(self.cams.values())):       # 물체 찾기를 먼저 끄고 카메라를 닫음
            w.stop()
        self.cut.close()
        self.guard.reset()
        self.vehicle_risk = {"level": 0}             # None이면 끊김으로 보고 빨강을 켬
        self.bot.close()
        self.alarm()                                 # 요청이 모두 꺼졌으므로 LED, 부저도 꺼짐
        if self.side is not None:
            self.side.close()
        for mq in (self.mq, self.link.mq, self.auto_link.mq, self.cut_mq):
            mq.close()
