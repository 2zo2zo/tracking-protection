# 모드 2 방호(auto/avoidance_side) 테스트 — main 없이 전방 카메라 좌표와 guard.py만 연결해서 실행. 실측값이 없어도 임시값으로 돌아감
#
# 동작: 가만히 서 있다가, 왼쪽 테이프에 가까운 작업자가 있으면 guard.py가 정한 대로 움직임 (라인 추적은 안 함)
#
# 실행: 이 파일을 열고 F5 (또는 python3 test_code/avoidance_side_test.py)
#   로봇(Raspbot_Lib 있음)이면 실제로 주행하고, PC면 가상 로봇과 가상 작업자로 실행함
#   옵션 (안 써도 됨)
#     --sim        로봇에서도 가상 실행만 (바퀴 안 움직임)
#     --no-window  화면 없이 실행 (터미널에만 나옴)
#
# 화면: 왼쪽 = 전방 카메라 (방호 판단에 씀), 오른쪽 = 후방 카메라 (영상만), 아래 = 상태와 이유
#   화면을 누르고 q = 종료, r = 멈춘 것 풀기 (방호는 오류로 한 번 멈추면 풀어 줄 때까지 멈춰 있음)
# 주의: 임시값은 정지 거리를 0으로 침. 처음엔 바퀴를 띄우고, 다음엔 사람 대신 모형으로 확인. Ctrl+C를 누르면 정지.
import argparse
import importlib.util
import math
import os
import signal
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))      # 레포 최상위
sys.path.insert(0, str(Path(__file__).resolve().parent))             # cutin_test
import cutin_test                                                    # 카메라·초음파·각도 보정 코드를 같이 씀
from auto.avoidance_side import guard as side_guard

cfg = side_guard.cfg
LINE_Y = cfg.LEFT_TAPE_OUTER_Y       # guard가 쓰는 차선 = 왼쪽 테이프 바깥쪽 끝 [m]
# 아직 안 잰 칸에만 넣는 임시값 (simulation/config.yaml의 GUARD와 같음). 이 파일을 실행하는 동안만 쓰고 config.py는 안 바뀜
TEMP = dict(HARDWARE_CONTROL_ENABLED=True, COORDINATE_FRAME_VERIFIED=True, COORDINATE_ORIGIN_VERIFIED=True, ROAD_SIDE=1, ROAD_LINE=LINE_Y,
            WORKER_RADIUS=0.04, MIN_MARGIN=0.01, PATH_ALLOWANCE=0.0, STOP_DELAY=0.0, STOP_DISTANCE=0.0)
WIDTH, HEIGHT, PANEL = 560, 420, 100      # 카메라 한 칸 크기, 아래 칸 높이 [px]
FONT = cv2.FONT_HERSHEY_SIMPLEX
WHY = {      # 이유 (터미널용 한글). 없는 것은 영어 그대로 나옴
    "cruise": "막을 작업자가 없음: 곧장 가는 중",
    "stay": "작업자 옆에 도착함: 계속 정지 (r = 다시 출발)",
    "guard_move": "작업자 옆까지 직진하는 중",
    "worker_temporarily_unseen": "작업자를 잠깐 놓침: 조금만 더 감",
    "advance_until_right_sensor": "작업자가 카메라에서 사라짐: 오른쪽 초음파에 잡힐 때까지 직진",
    "worker_beside": "작업자 옆에서 막는 중",
    "worker_not_beside": "작업자가 있던 곳을 지났는데 초음파에 안 잡힘 (r = 풀기)",
    "worker_lost": "막던 작업자가 카메라에서 사라짐 (r = 풀기)",
    "no_person_data": "카메라 계산 결과가 없음 (각도 보정 중이거나 화면이 늦음)",
    "no_lane": "테이프를 못 찾음: 다시 보이면 이어서 막음",
    "right_5cm": "오른쪽 5cm 안에 물체가 있음",
    "waiting_for_right_clear": "오른쪽이 비었는지 초음파로 확인하는 중",
    "lane_boundary_clearance": "로봇 중심이 테이프를 넘어감 (차선 안쪽으로 옮기고 r)",
    "invalid_or_blocked_input": "작업자가 차선까지 감 (0cm): 작업자 뒤에서 정지 (r = 풀기)",
    "no_calibrated_clear_path": "막는 자리로 갈 길을 못 찾음 (r = 풀기)",
    "physical_guard_not_verified": "config.py의 값이 서로 안 맞음 (PATH_ALLOWANCE가 STOP_DISTANCE보다 작은지 확인)",
}


def fill_temp():
    """안 잰 칸(None, False)만 임시값으로 채우고, 채운 이름들을 돌려줌."""
    names = [k for k in TEMP if getattr(cfg, k) is None or getattr(cfg, k) is False]
    for k in names:
        setattr(cfg, k, TEMP[k])
    return names


class Robot(cutin_test.Robot):
    """실제 로봇. 카메라 읽기와 좌표 계산은 cutin_test.py 그대로."""

    def __init__(self):
        super().__init__("0", None)
        self.led = lambda on: self.bot.Ctrl_WQ2812_ALL(int(on), 0)      # 0 = 빨강
        self.buzzer = lambda on: self.bot.Ctrl_BEEP_Switch(int(on))

    def open_rear(self):
        try:
            super().open_rear()
        except Exception as e:                           # 후방은 영상만 보여 주므로 없어도 계속
            print(f"★ 후방 카메라를 못 엶 ({e}) → 전방만으로 계속", flush=True)

    def data(self):
        """다음 화면의 좌표 결과. 각도 보정 중이면 None. 영상이 끊기면 EOFError."""
        m = self.read()
        if m is None:
            raise EOFError("전방 카메라 영상이 끊김")
        if self.res.t == self.t_probe:
            return None
        return {**self.res.to_dict(), "t": self.t0 + m[0]}      # 시간은 guard와 같은 time.monotonic()으로

    def wheels(self, values):
        for m, v in enumerate(values):
            self.bot.Ctrl_Muto(m, v)

    def front_image(self):
        img = self.frame.copy()
        self.coord.draw_on_image(img, self.res.lane, self.proc.H)
        for b in self.boxes:
            cv2.rectangle(img, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 220, 0), 2)
        for w in self.res.workers:
            if w.src == "meas" and w.u is not None and self.res.lane.ok:
                cv2.putText(img, f"{(LINE_Y - w.y) * 100:.0f}cm", (max(0, int(w.u) - 30), min(int(w.v) + 24, 470)), FONT, 0.8, (0, 0, 255), 2)
        return img

    def rear_image(self):
        try:
            return None if self.rear_cam is None else cv2.rotate(self.rear_cam.capture_array(), cv2.ROTATE_180)      # 카메라가 거꾸로 달려 있음
        except Exception as e:
            print(f"★ 후방 카메라가 끊김 ({e}) → 전방만으로 계속", flush=True)
            self.rear_cam = None
            return None


class Virtual:
    """PC 가상 로봇. 작업자가 2초부터 왼쪽 테이프로 다가왔다가, 로봇이 가까이 오면 비켜서고, 옆에 선 로봇에게서 16초부터 멀어짐."""
    DT = 1 / 15
    NEAR = 0.35                                           # 전방 카메라는 앞 0.35 m부터 보임 (coordinate.py의 y_min)
    led = buzzer = staticmethod(lambda on: None)

    def __init__(self, seconds=20):
        self.t0, self.last, self.end = time.monotonic(), 0.0, seconds
        self.x, self.y, self.psi, self.values = 0.0, LINE_Y - 0.10, 0.0, [0] * 4
        self.wx, self.wy, self.vy = 1.2, LINE_Y - 0.55, 0.0

    def data(self):
        time.sleep(self.DT)
        t = time.monotonic() - self.t0
        if t >= self.end:
            raise EOFError("가상 실행 끝")
        dt, self.last = t - self.last, t
        fl, rl, fr, rr = self.values                      # 모터값 → 속도: config.py의 모터값 10 실측 (앞 0.19, 왼쪽 0.13 m/s, 회전 1.47 rad/s)
        vx, vy, w = 0.019 * (fl + rl + fr + rr) / 4, 0.013 * (-fl + rl + fr - rr) / 4, 0.147 * (-fl - rl + fr + rr) / 4
        self.x += (math.cos(self.psi) * vx - math.sin(self.psi) * vy) * dt
        self.y += (math.sin(self.psi) * vx + math.cos(self.psi) * vy) * dt
        self.psi += w * dt
        gap = 0.55 if not 2 < t < 16 else 0.30 if self.wx - self.x < 0.7 else 0.18      # 차선에서 떨어진 거리
        goal = LINE_Y - gap
        step = max(-0.15 * dt, min(0.15 * dt, goal - self.wy))
        self.wy, self.vy = self.wy + step, step / dt if dt else 0.0
        ahead = self.wx - self.x - cfg.ROBOT_HALF_LENGTH
        workers = [dict(id=1, x=ahead, y=self.wy, vx=0.0, vy=self.vy, src="meas", in_lane=True)] if ahead > self.NEAR else []
        robot = dict(ok=True, y=self.y, psi_deg=math.degrees(self.psi), lane_width=cfg.LANE_WIDTH, lane_mode="both")
        return dict(t=self.t0 + t, robot=robot, workers=workers)

    def side(self):
        """가짜 오른쪽 초음파."""
        d = self.y - self.wy - cfg.ROBOT_HALF_WIDTH - TEMP["WORKER_RADIUS"]
        return d if abs(self.wx - self.x) < 0.10 and d > 0 else None

    def wheels(self, values):
        self.values = values

    def front_image(self):
        """위에서 본 그림 (위 = 앞, 왼쪽 = 왼쪽 테이프)."""
        img = np.full((480, 640, 3), 235, np.uint8)
        spot = lambda x, y: (round(320 - y * 600), round(440 - x * 280))
        for y in (LINE_Y, -LINE_Y):
            cv2.line(img, spot(-0.2, y), spot(1.6, y), (0, 0, 220), 5)
        half = cfg.ROBOT_HALF_LENGTH, cfg.ROBOT_HALF_WIDTH
        cv2.rectangle(img, spot(self.x + half[0], self.y + half[1]), spot(self.x - half[0], self.y - half[1]), (150, 90, 0), -1)
        cv2.circle(img, spot(self.wx, self.wy), 14, (0, 170, 0), -1)
        cv2.putText(img, "VIRTUAL TOP VIEW", (380, 30), FONT, 0.7, (90, 90, 90), 2)
        return img

    def rear_image(self):
        return None

    def close(self):
        self.wheels([0] * 4)


def render(dev, lines, color):
    """전방, 후방, 아래 글자를 한 화면으로."""
    out = np.full((HEIGHT + PANEL, 2 * WIDTH, 3), 40, np.uint8)
    for i, (name, img) in enumerate((("FRONT", dev.front_image()), ("REAR", dev.rear_image()))):
        if img is None:
            cv2.putText(out, "NO CAMERA", (i * WIDTH + WIDTH // 2 - 110, HEIGHT // 2), FONT, 1.2, (0, 0, 255), 2)
        else:
            k = min(WIDTH / img.shape[1], HEIGHT / img.shape[0])      # 비율을 지켜 한 칸에 맞춤
            w, h = round(img.shape[1] * k), round(img.shape[0] * k)
            x, y = i * WIDTH + (WIDTH - w) // 2, (HEIGHT - h) // 2
            out[y:y + h, x:x + w] = cv2.resize(img, (w, h))
        cv2.putText(out, name, (i * WIDTH + 10, 26), FONT, 0.8, (0, 0, 0), 4)
        cv2.putText(out, name, (i * WIDTH + 10, 26), FONT, 0.8, (0, 255, 255), 2)
    for i, line in enumerate(lines):
        cv2.putText(out, line, (16, HEIGHT + 36 + 40 * i), FONT, 0.8, color if i == 0 else (255, 255, 255), 2)
    return out


def run(dev, window=True, direction=1, cruise=None, stay=False):
    """매 프레임: 좌표 → guard 판단 → 바퀴. 지나간 상태 목록을 돌려줌. direction = 1 앞으로, -1 뒤로 (dev.data()가 후방 카메라 좌표일 때).
    cruise(data) = 막을 사람이 없을 때의 주행 명령 (모터값, (앞 속도, 왼쪽 속도)). 없으면 서 있음.
    stay = True면 작업자 옆에 한 번 도착한(HOLD) 뒤로는 작업자가 떠나도 r을 누를 때까지 계속 정지."""
    temp = fill_temp()
    print("임시값 사용: " + (", ".join(temp) or "없음 (모두 config.py의 값)"), flush=True)
    guard, states, shown, next_log, stop_why, arrived = None, [], None, 0.0, "", False
    try:
        guard = side_guard.SideGuard(dev.led, dev.buzzer)
        while True:
            data, side = dev.data(), dev.side()
            out = guard.step(*((data, None) if direction == 1 else (None, data)), direction, side,
                             lane_step=cruise and (lambda _: cruise(data)))
            values = [int(v) for v in out[0]] if out else [0] * 4      # None = 막을 사람이 없음 → 서 있기 (cruise가 있으면 그 명령)
            arrived = arrived or (stay and guard.mode == "HOLD")
            if arrived:
                values = [0] * 4
            dev.wheels(values)

            stop_why = guard.why if guard.why != "latched_stop" else stop_why      # 멈춰 있는 동안에도 처음 멈춘 이유를 보여 줌
            mode, why, now = guard.mode, stop_why, time.monotonic()
            if cruise and mode == "NORMAL" and any(values):
                why = "cruise"
            if arrived and mode != "HOLD":
                why = "stay"
            near = max((direction * w["y"] for w in data["workers"] if w["src"] == "meas"), default=None) if data and data["robot"]["ok"] else None
            cm = lambda v: "--" if v is None else f"{v * 100:.0f}cm"
            worker = cm(None if near is None else LINE_Y - near)
            if (mode, why) != shown or now >= next_log:   # 상태가 바뀔 때 + 1초마다
                shown, next_log = (mode, why), now + 1.0
                people = [f"{w['id']}번 차선 {cm(LINE_Y - direction * w['y'])} {'앞' if direction == 1 else '뒤'} {cm(w['x'])}" for w in data["workers"] if w["src"] == "meas"] if near is not None else []
                print(f"{mode:8} 작업자-차선 {worker:>5}  초음파 {cm(side):>5}  모터 {values}  {WHY.get(why, why)}" + (f"  | 사람 {len(people)}명: " + ", ".join(people) if len(people) > 1 else ""), flush=True)
            if not states or states[-1] != mode:
                states.append(mode)
            if window:
                lines = (f"{mode}  {why}", f"LANE-WORKER {worker}  SIDE {cm(side)}  MOTOR {' '.join(map(str, values))}  {'TEMP VALUES' if temp else ''}")
                cv2.imshow("avoidance_side_test", render(dev, lines, (0, 0, 255) if mode == "STOP" else (0, 255, 0)))
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if key == ord("r"):
                    guard.reset()
                    arrived = False
                    print("멈춘 것을 풂", flush=True)
    except EOFError as e:
        print(e, flush=True)
    finally:
        try:
            dev.close()                                   # 오류·Ctrl+C에도 반드시 바퀴부터 정지
        finally:
            if guard is not None:
                guard.reset()                             # LED와 부저 끄기
            if window:
                cv2.destroyAllWindows()
    return states


def main():
    ap = argparse.ArgumentParser(description="모드 2 방호(auto/avoidance_side) 테스트")
    ap.add_argument("--sim", action="store_true", help="로봇에서도 가상 실행만")
    ap.add_argument("--no-window", action="store_true", help="화면 없이 실행")
    a = ap.parse_args()
    window = not a.no_window and (os.name == "nt" or bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")))
    if a.sim or importlib.util.find_spec("Raspbot_Lib") is None:
        print("가상 실행 (바퀴 안 움직임)")
        states = run(Virtual(), window)
        print("상태 순서:", " → ".join(states))
        return 0
    for name in ("SIGTERM", "SIGHUP"):                    # 터미널 창을 닫아도 정지하게
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: sys.exit(1))
    try:
        dev = Robot()
        print("실제 로봇: 3초 뒤 시작 (정지: Ctrl+C)", flush=True)
        time.sleep(3)
        run(dev, window)
    except KeyboardInterrupt:
        print("정지")
    return 0


if __name__ == "__main__":
    sys.exit(main())
