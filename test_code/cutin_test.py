# 끼어들기(cutin.py) 테스트 — main·PPC·coordinate 없이 cutin.py만 연결해서 실행
#
# 카메라 화면에서 직접: YOLOv8로 사람을 찾아 따라가고, 빨간 테이프를 찾아 거리를 잼
#
# 차선 = 위험한 쪽인 왼쪽 빨간 테이프 (로봇·작업자는 그 오른쪽)
# 동작: ① 카메라에서 가장 가까운 작업자를 저속으로 따라다님. 테이프가 안 보여도 따라감 (아무도 없으면 정지)
#       ② 여러 명 중 차선 20cm 이내인 작업자가 있으면 그 사람에게 끼어듦 (여기부터 cutin.py가 주행 명령을 냄)
#       ③ 막는 동안 그 작업자가 앞으로 가면 따라감
#       ④ 작업자가 차선에서 멀어지면 제자리로 돌아가고 ①부터 다시
#
# 실행: 이 파일을 열고 F5 (또는 python3 test_code/cutin_test.py)
#   로봇(Raspbot_Lib 있음)이면 실제로 주행하고, PC면 가상으로 실행함
#   옵션 (안 써도 됨)
#     --sim      로봇에서도 가상 실행만 (바퀴 안 움직임)
#     --walk     (PC만) 작업자가 앞으로 걷는 속도 [m/s], 기본 0.05
#     --tracing  "모듈:함수" (frame → 사람 박스 리스트). 없으면 키트의 hailo_yolo로 "person"을 찾음
#
# 로봇 실행 전 준비
#   - 카메라 보정은 필요 없음 (아래 CAM_ 값 사용)
#   - 카메라 방향은 camera1~3.png를 찍을 때(pan 0, tilt 21)와 같아야 함
#   - 키트 설치가 끝난 로봇의 터미널에서 실행 (~/venv가 Raspbot_Lib, hailo_yolo를 찾아 줌)
#   - 초음파가 로봇 오른쪽을 보고 있어야 함
# 카메라 화면 (로봇): 분홍 = 빨간색으로 본 곳, 파란 선 = 찾은 테이프, 노란 박스 = 따라가거나 막는 작업자, 초록 = 다른 사람
#   맨 윗줄에 하는 일이나 멈춘 이유가 나옴. 화면을 누르고 q = 종료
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
from manual.cutin.config import ARRIVE_TOL, LANE_MARGIN, NORMAL_SPEED, RETURN_GAP, RETURN_MARGIN, SIDE_BODY
from manual.cutin.cutin import CutIn

LOOKAHEAD = 0.30     # 목표 x가 없을 때 앞쪽 목표 거리 [m]
FOLLOW_DIST = 0.60   # 따라다닐 때 작업자와의 앞뒤 거리 [m]
TOO_CLOSE = 0.35     # 따라다니다 작업자가 이보다 가까우면 정지 [m]
PSI_GAIN = 0.30      # 차선과 나란하게 맞추는 회전 세기 [바퀴 m/s per rad]
PSI_MAX = 0.10       # 회전에 쓰는 바퀴 속도 한계 [m/s]
# 차선 색: 빨간 테이프. OpenCV HSV, 빨간색은 색상 0 근처와 179 근처 두 곳
RED_H = 8            # 색상 0~8, 171~179를 빨간색으로 봄. 피부가 차선으로 잡히면 줄임
RED_S, RED_V = 110, 55   # 이보다 흐리거나 어두우면 빨간색으로 안 봄. 테이프를 못 찾으면 낮춤
WHITE_FLOOR = True   # True = 흰 판 바로 옆의 빨간색만 차선으로 봄. 바닥이 흰색이 아니면 False
# 카메라 기본 보정값: camera1~3.png의 노란 테이프로 추정 (640x480). 옆 거리는 잘 맞고, 앞 거리는 대략값
CAM_F = 600          # 초점 거리 [px]. 앞 거리가 실제보다 멀게 나오면 줄이고, 가깝게 나오면 키움
CAM_H = 0.11         # 카메라 높이 [m]
CAM_HORIZON = 235    # 지평선이 보이는 화면 세로 위치 [px]
CAM_YAW = 8.35       # 카메라가 로봇 정면에서 왼쪽으로 틀어져 달린 각도 [도]
LANE_W = 0.58        # 두 테이프 중심 사이 거리 [m] (바깥쪽 끝 사이 60cm - 테이프 폭 2cm)
VIEW = (-0.60, 0.60, 0.35, 1.80)   # 테이프를 찾는 바닥 범위 [m]: 왼쪽, 오른쪽, 가까운 쪽, 먼 쪽
PERSON_FAR = 2.5     # 이보다 먼 사람은 무시 [m]
PERSON_SIDE = 0.25   # 두 테이프 밖으로 이보다 벗어난 사람은 무시 (구경하는 사람) [m]
PERSON_W = 0.40      # 발이 안 보일 때 박스 폭으로 거리를 어림하는 데 쓰는 사람 폭 [m]
NEAR_KEEP = 0.5      # 따라가던 사람을 YOLO가 놓쳐도 이 시간까지는 계속 따라감 [s]
TRACK_DIST = 0.5     # 직전 위치에서 이 거리 이내면 같은 사람 [m]
TRACK_KEEP = 1.5     # 안 보여도 이 시간까지는 위치를 예상하며 기억 [s]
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


def floor_matrix():
    """화면 px → 바닥 m (오른쪽 +, 앞 +) 변환 행렬."""
    import numpy as np
    p, a = math.atan((240 - CAM_HORIZON) / CAM_F), math.radians(CAM_YAW)
    ray = np.array([[1 / CAM_F, 0, -320 / CAM_F], [0, 1 / CAM_F, -240 / CAM_F], [0, 0, 1]])
    floor = np.array([[CAM_H, 0, 0], [0, -CAM_H * math.sin(p), CAM_H * math.cos(p)], [0, math.cos(p), math.sin(p)]])
    turn = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    return turn @ floor @ ray


class Lane:
    """빨간 테이프 두 줄 찾기. 한 줄만 보여도 됨. 두 줄의 가운데 선: 오른쪽 거리 = k·앞 거리 + c."""
    RES = 0.005                                           # 위에서 본 화면의 1칸 [m]

    def __init__(self, H):
        import numpy as np
        left, right, near, far = VIEW
        self.size = round((right - left) / self.RES), round((far - near) / self.RES)
        self.M = np.array([[1 / self.RES, 0, -left / self.RES], [0, -1 / self.RES, far / self.RES], [0, 0, 1]]) @ H
        self.k, self.c = 0.0, 0.05                        # 처음에 한 줄만 보이면 왼쪽 테이프로 보게 살짝 치우침
        self.tracking = False                             # 직전 프레임에 찾았는지
        self.why = ""                                     # 못 찾은 이유 (화면 표시용)

    def find(self, frame):
        """찾으면 (k, c), 못 찾으면 None."""
        import cv2
        import numpy as np
        top = cv2.warpPerspective(frame, self.M, self.size)      # 위에서 내려다본 바닥
        mask = red_mask(top)
        red = cv2.countNonZero(mask)
        if WHITE_FLOOR:                                   # 흰 판에서 4cm 안쪽만
            hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
            white = cv2.morphologyEx(cv2.inRange(hsv, (0, 0, 150), (179, 55, 255)), cv2.MORPH_OPEN, np.ones((5, 5)))
            mask &= cv2.dilate(white, np.ones((17, 17)))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3)))
        row, col = np.nonzero(mask)
        self.why = ("no red color" if red < 100 else "red is not next to white floor" if len(row) < 100
                    else "red line too short")
        x, y = VIEW[0] + col * self.RES, VIEW[3] - row * self.RES
        # 1) 기울기·위치를 바꿔 가며 두 줄에 빨간 점이 가장 많이 겹치는 곳 (찾던 중이면 직전 위치 근처만)
        best = None
        for k in np.arange(-0.24, 0.241, 0.02):
            off = np.concatenate([x - k * y + LANE_W / 2, x - k * y - LANE_W / 2])      # 각 점이 왼쪽/오른쪽 줄일 때의 c
            hist = np.bincount(np.clip(np.round((off + 1) * 100), 0, 200).astype(int), minlength=201)
            hist = np.convolve(hist, np.ones(3), "same")
            cs = np.arange(201) / 100 - 1
            hist[np.abs(cs - self.c) > (0.12 if self.tracking else 0.45)] = 0
            score = hist * (1 - 0.3 * np.abs(cs - self.c))      # 한 줄만 보이면 직전(처음엔 가운데)에 가까운 쪽
            i = int(score.argmax())
            if best is None or score[i] > best[0]:
                best = score[i], k, cs[i]
        k, c = best[1:]
        # 2) 그 줄에서 가까운 점만 골라 정밀하게 맞춤
        for tol in (0.04, 0.02):
            side = np.where(x - k * y - c < 0, -LANE_W / 2, LANE_W / 2)
            on = np.abs(x - side - k * y - c) < tol
            if len(np.unique(row[on])) < 40 or np.ptp(y[on]) < 0.3:      # 20cm 이상 길이로 보여야 테이프
                self.tracking = False
                return None
            k, c = np.polyfit(y[on], (x - side)[on], 1)
        if self.tracking:                                 # 떨림 줄이기
            k, c = 0.4 * self.k + 0.6 * k, 0.4 * self.c + 0.6 * c
        self.k, self.c, self.tracking = float(k), float(c), True
        return self.k, self.c


class People:
    """사람 따라가기: 예상 위치에서 가장 가까운 사람에게 같은 번호를 줌. 잠깐 안 보이면 움직이던 속도로 위치를 이어 감."""
    def __init__(self):
        self.seen, self.next_id, self.t = {}, 1, None     # 번호 → [x, y, x 속도, y 속도, 마지막으로 본 시간]

    def update(self, spots, t):
        """이번 프레임 사람 위치 [(x, y)] → {번호: (x, y)} (잠깐 안 보이는 사람 포함)"""
        dt = 0.0 if self.t is None else t - self.t
        self.t = t
        self.seen = {i: [x + vx * dt, y + vy * dt, vx, vy, last]
                     for i, (x, y, vx, vy, last) in self.seen.items() if t - last <= TRACK_KEEP}
        pairs = sorted((math.dist(s[:2], p), i, n) for i, s in self.seen.items() for n, p in enumerate(spots))
        ids = {}
        for d, i, n in pairs:                             # 가까운 짝부터
            if d <= TRACK_DIST and n not in ids and i not in ids.values():
                ids[n] = i
        for n, (px, py) in enumerate(spots):
            if n not in ids:                              # 새 사람
                self.seen[self.next_id] = [px, py, 0.0, 0.0, t]
                self.next_id += 1
                continue
            x, y, vx, vy, last = self.seen[ids[n]]
            ex, ey, g = px - x, py - y, 0.15 / max(dt, 0.03)      # 예상과의 차이로 위치·속도를 조금씩 고침
            self.seen[ids[n]] = [x + 0.6 * ex, y + 0.6 * ey, vx + g * ex, vy + g * ey, t]
        return {i: (s[0], s[1]) for i, s in self.seen.items()}


class Robot:
    """실제 로봇: 카메라 + YOLO + 모터 (초음파는 cutin이 직접 읽음)."""
    side = None
    lane_y = LANE_W / 2                                   # 왼쪽 테이프 y (두 테이프 가운데가 0, 왼쪽 +)

    def __init__(self, source, tracing):
        import cv2
        from Raspbot_Lib import Raspbot
        self.yolo = None
        if tracing:
            mod, fn = tracing.split(":")
            self.detect = getattr(importlib.import_module(mod), fn)
        else:
            from hailo_yolo import HailoYolo
            yolo = self.yolo = HailoYolo(score_th=0.5)     # 사람을 학습한 YOLOv8 (키트 기본 모델)
            self.detect = lambda f: [box for label, score, box in yolo.detect(f) if label == "person"]
        self.H = floor_matrix()
        self.lane, self.people = Lane(self.H), People()
        self.near, self.near_i, self.near_t = None, None, 0.0      # 가장 가까운 사람 (앞, 왼쪽) [m], 박스 번호, 본 시간
        self.pwm = 0
        self.t0 = time.monotonic()
        self.window = os.name == "nt" or bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
        if not self.window:
            print("연결된 모니터(데스크톱)가 없음 → 카메라 화면 없이 실행")
        self.cam = cv2.VideoCapture(int(source) if source.isdigit() else source)
        self.cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)          # 밀린 옛날 프레임을 쓰지 않게
        if not self.cam.isOpened():
            raise RuntimeError(f"카메라를 열 수 없음: {source}")
        self.bot = Raspbot()

    def locate(self, box):
        """박스 → 로봇에서 본 사람 위치 (앞, 왼쪽) [m]. 따라가기용이라 테이프가 필요 없음."""
        x1, y1, x2, y2 = box[:4]
        mid = (x1 + x2) / 2
        if CAM_HORIZON + 5 < y2 < 477:                    # 발이 보임 → 바닥 위치
            u, v, w = self.H @ (mid, y2, 1.0)
            return v / w, -u / w
        ahead = CAM_F * PERSON_W / max(1.0, x2 - x1)      # 발이 안 보임 → 박스 폭으로 어림
        return ahead, ahead * math.tan(math.radians(CAM_YAW) - math.atan((mid - 320) / CAM_F))

    def read(self):
        """(시간, 로봇 y, 로봇 각도, 사람들 {번호: (x, y)}). 가장 가까운 사람은 self.near. 영상이 끊기면 None."""
        import cv2
        ok, frame = self.cam.read()
        if not ok:
            return None
        t = time.monotonic() - self.t0
        if frame.shape[:2] != (480, 640):
            frame = cv2.resize(frame, (640, 480))
        self.frame, self.boxes, self.notes = frame, [tuple(b) for b in self.detect(frame)], []
        spots = [self.locate(b) for b in self.boxes]
        self.near_i = min(range(len(spots)), key=lambda i: math.hypot(*spots[i]), default=None)
        if spots:
            self.near, self.near_t = spots[self.near_i], t
        elif t - self.near_t > NEAR_KEEP:
            self.near = None
        self.found = lane = self.lane.find(frame)
        if lane is None:                                  # 테이프를 못 찾음 → 차선까지 거리를 모름 (따라가기만 함)
            return t, None, 0.0, {}
        k, c = lane
        psi = math.atan(k)
        spots = []
        for box in self.boxes:
            x1, y1, x2, y2 = box[:4]
            if y2 >= 477 or y2 <= CAM_HORIZON + 5:        # 발이 화면 아래로 잘렸거나 바닥에 있지 않음
                self.notes.append("feet not visible")
                continue
            u, v, w = self.H @ ((x1 + x2) / 2, y2, 1.0)   # 발(박스 아래 가운데) → 바닥 위치
            right, ahead = u / w, v / w
            x = right * math.sin(psi) + ahead * math.cos(psi)
            y = -(right - k * ahead - c) * math.cos(psi)
            if x > PERSON_FAR:
                self.notes.append("too far")
            elif abs(y) > LANE_W / 2 + PERSON_SIDE:
                self.notes.append("outside")
            else:
                self.notes.append((x, y))
                spots.append((x, y))
        return t, c * math.cos(psi), psi, self.people.update(spots, t)

    def show(self, text, worker):
        """카메라 화면 띄우기. worker = 막는 중인 작업자 (x, y), None이면 따라가는 사람을 표시. q를 누르면 False."""
        if not self.window:
            return True
        import cv2
        import numpy as np
        img = self.frame.copy()
        img[red_mask(img) > 0] = (255, 0, 255)
        if self.found:
            k, c = self.found
            for side in (-LANE_W / 2, LANE_W / 2):
                ends = [np.linalg.inv(self.H) @ (k * y + c + side, y, 1.0) for y in VIEW[2:]]
                a, b = [(int(e[0] / e[2]), int(e[1] / e[2])) for e in ends]
                cv2.line(img, a, b, (255, 80, 0), 3)
        ok = {i: n for i, n in enumerate(self.notes) if not isinstance(n, str)}      # 차선 거리를 잰 사람
        now = self.near_i if worker is None else min(ok, key=lambda i: math.dist(ok[i], worker), default=None)
        for i, (x1, y1, x2, y2, *_) in enumerate(self.boxes):
            color = (0, 255, 255) if i == now else (0, 220, 0)
            note = f"ahead {self.locate(self.boxes[i])[0] * 100:.0f}cm "
            note += f"tape {(self.lane_y - ok[i][1]) * 100:.0f}cm" if i in ok else f"({(self.notes + ['no tape'] * 99)[i]})"
            cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
            cv2.putText(img, note, (max(0, int(x1)), max(60, int(y1) - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        cv2.rectangle(img, (0, 0), (640, 30), (0, 0, 0), -1)
        cv2.putText(img, text, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        try:
            cv2.imshow("cutin_test", img)
            return cv2.waitKey(1) & 0xFF != ord("q")
        except cv2.error:
            print("화면 창을 띄울 수 없음 → 화면 없이 계속")
            self.window = False
            return True

    def wheels(self, speeds):
        pwm = [v / NORMAL_SPEED * LOW_PWM for v in speeds]
        k = min(1.0, 255 / max(1.0, *map(abs, pwm)))      # 255를 넘으면 네 바퀴를 같은 비율로 줄임 (방향 유지)
        self.pwm = round(max(map(abs, pwm)) * k)          # 화면 표시용
        for m, v in enumerate(pwm):
            self.bot.Ctrl_Muto(m, int(v * k))

    def close(self):
        self.wheels([0] * 4)
        self.cam.release()
        if self.yolo is not None:
            self.yolo.close()


class Sim:
    """PC 가상 로봇: 작업자 2명. 2번은 더 가깝지만 안전, 1번이 차선으로 다가왔다가(2초~) 다시 멀어짐(9초~)."""
    DT = 1 / 15
    lane_y = 0.29                                         # 왼쪽 테이프 y
    pwm = 0

    def __init__(self, walk, seconds=20):
        self.t, self.end, self.walk, self.seen = 0.0, seconds, walk, 0.0
        self.x, self.y, self.psi = 0.0, self.lane_y - 0.35, math.radians(3)
        self.wx, self.wy = 1.2, self.lane_y - 0.40
        self.other = 0.9, self.lane_y - 0.55              # 2번 작업자

    def read(self):
        if self.t >= self.end:
            return None
        dx = self.wx - self.x
        if dx > 0.35:                                     # 카메라는 앞 0.35 m부터 보임
            self.seen = self.t
        people = {}
        if dx >= 0 and self.t - self.seen <= TRACK_KEEP:  # 안 보여도 1.5초는 위치를 예상함 (People)
            people[1] = dx, self.wy
        if self.other[0] - self.x > 0.35:
            people[2] = self.other[0] - self.x, self.other[1]
        self.near = min(((x, y - self.y) for x, y in people.values()), key=lambda p: math.hypot(*p), default=None)
        return self.t, self.y, self.psi, people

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
        goal = self.lane_y - (0.18 if 2 < self.t < 9 else 0.55)         # 작업자 옆 이동 0.15 m/s
        self.wy += max(-0.15 * self.DT, min(0.15 * self.DT, goal - self.wy)) if self.t > 2 else 0
        self.wx += self.walk * self.DT
        self.t += self.DT

    def show(self, text, worker):
        return True

    def close(self):
        pass


def choose(people, lane_y, robot_y):
    """볼 사람 번호: 차선 20cm 이내인 사람 중 가장 가까운 사람, 없으면 그냥 가장 가까운 사람. 아무도 없으면 None."""
    ahead = {i: math.hypot(x, y - robot_y) for i, (x, y) in people.items() if x >= 0}
    danger = [i for i in ahead if lane_y - people[i][1] <= LANE_MARGIN]
    return min(danger or ahead, key=ahead.get, default=None)


def follow(near, y, limit, side_d):
    """따라다니기: 가장 가까운 사람(앞, 왼쪽) 뒤에 맞춰 섬. limit = 차선 쪽으로 이 y를 안 넘음. → (tx, ty, 속도)"""
    ahead, left = near
    ty = min(y + left, limit)
    if ty < y and side_d is not None and side_d <= RETURN_GAP:      # 오른쪽 바로 옆에 사람 → 그쪽으로 안 감
        ty = y
    tx = LOOKAHEAD if ahead > FOLLOW_DIST else 0.0
    if ahead < TOO_CLOSE or (tx == 0 and abs(ty - y) <= ARRIVE_TOL):
        return tx, ty, 0.0
    return tx, ty, NORMAL_SPEED


def run(dev):
    """매 프레임: 측정 → cutin 판단 → 주행. 지나간 상태 목록을 돌려줌."""
    home_y, going_home, states, shown, next_log, cut = None, False, [], None, 0.0, None
    limit = dev.lane_y - LANE_MARGIN - RETURN_MARGIN
    try:
        cut = CutIn(dev.side)
        while (m := dev.read()) is not None:
            t, y, psi, workers = m
            if cut.active and cut.target_id is not None:
                wid = cut.target_id                       # 끼어드는 중엔 그 사람만 봄
            else:
                wid = None if y is None else choose(workers, dev.lane_y, y)
            wx, wy = workers.get(wid, (None, None))
            robot_d = None if y is None else dev.lane_y - y   # 화면 표시용 (차선을 넘으면 음수)
            worker_d = None if wy is None else dev.lane_y - wy
            was_active = cut.active
            cmd = cut.update(wx, wy, worker_d, y, t, wid if wx is not None else None)

            tape = f"tape {robot_d * 100:.0f}cm" if y is not None else f"NO TAPE: {dev.lane.why}"
            if cut.active:                                # 끼어들기: cutin 명령대로 (테이프가 안 보이면 정지)
                tx, ty, speed = LOOKAHEAD if cmd.target_x is None else cmd.target_x, cmd.target_y, cmd.speed
                doing = cut.state
            elif dev.near is not None:                    # 가장 가까운 작업자 따라다니기 (테이프가 없어도)
                going_home = False
                if y is None:                             # 차선을 모름 → 로봇 기준으로 따라감
                    tx, ty, speed = follow(dev.near, 0.0, math.inf, cut.side_d)
                    y, psi = 0.0, 0.0
                else:
                    tx, ty, speed = follow(dev.near, y, limit, cut.side_d)
                    home_y = min(y, limit)                # 제자리 = 끼어들기 직전에 따라가던 줄
                doing = "FOLLOW"
            else:                                         # 아무도 안 보임 → 정지 (끼어들기가 막 끝났으면 제자리까지는 감)
                going_home = going_home or was_active
                tx, ty, speed = 0.0, home_y, 0.0
                if going_home and None not in (y, home_y) and abs(home_y - y) > ARRIVE_TOL and \
                        not (home_y < y and cut.side_d is not None and cut.side_d <= RETURN_GAP):
                    speed = NORMAL_SPEED
                doing = "GO HOME" if speed else "NO PERSON"
            stop = speed == 0 or ty is None or y is None
            dev.wheels([0.0] * 4 if stop else wheel_speeds(tx, ty - y, speed, psi))
            text = f"{doing} {'stop' if stop else f'motor {dev.pwm}'} | {tape}"
            if not dev.show(text, (wx, wy) if cut.active and wx is not None else None):
                break

            if not states or states[-1] != cut.state:
                states.append(cut.state)
            if shown != cut.state or t >= next_log:       # 상태가 바뀔 때 + 0.5초마다
                cm = lambda v: "  -- " if v is None else f"{v * 100:5.1f}"
                who, near = "-" if wx is None else wid, dev.near and dev.near[0]
                print(f"{t:8.2f}s {doing:9} 작업자 {who:>2} 로봇-차선 {cm(robot_d)} 작업자-차선 {cm(worker_d)} 작업자 앞 {cm(wx)} "
                      f"가까운 사람 앞 {cm(near)} 초음파 {cm(cut.side_d)} cm | {'정지' if stop else f'{speed:.1f} m/s'}", flush=True)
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
    ap.add_argument("--source", default="0", help="카메라 번호")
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
