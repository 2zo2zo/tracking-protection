# 김예은 : 통합 화면 (전방·후방 카메라, 오른쪽 초음파, 모드 버튼)

# 12.24 최초 생성

# button.py가 부름. 그리기만 함. 버튼·키 입력과 실행 반복은 button.py, 카메라, 좌표 계산, 주행은 control.py
# 화면 표시: 초록 네모 = 사람 (위 숫자 = 카메라까지 바닥 거리), 주황 네모 = 라바콘
#   분홍 선 = 찾은 테이프, 빨간 선 = 차선 가운데 (coordinate.py), 사람 아래 숫자 = 위험한 차선(로봇 왼쪽 테이프)까지 거리
import cv2
import numpy as np

from control import MODES, coord

VIEW_W, VIEW_H, PANEL_H = 560, 420, 190      # 카메라 한 칸 크기, 아래 칸 높이 [px]
LABEL = {"STOP": "STOP", "MANUAL": "MODE 1", "AUTO": "MODE 2"}      # 화면에 보이는 이름 (보내는 값은 그대로 MANUAL, AUTO)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def draw(view, frame, persons, cones, cars=()):
    """화면에 차선과 네모칸을 그려서 돌려줌. view = control.py의 View (계산된 값)."""
    img = frame.copy()
    k = frame.shape[1] / 640                         # 큰 화면은 줄여서 보여 주므로 글자와 선을 그만큼 크게
    thick = round(2 * k)
    coord.draw_on_image(img, view.lane, view.proc.H)
    if not view.lane.ok:
        cv2.putText(img, "NO LANE", (round(10 * k), round(60 * k)), FONT, 0.8 * k, (0, 140, 255), thick)
    for found, color in ((persons, (0, 220, 0)), (cones, (0, 140, 255)), (cars, (255, 160, 0))):
        for label, score, b in found:
            x1, y1, x2, y2 = map(int, b)
            cv2.rectangle(img, (x1, y1), (x2, y2), color, thick)
            d = view.dist.get((round((b[0] + b[2]) / 2), round(b[3]))) if found is persons else None
            far = "" if d is None else f" {d * 100:.0f}cm"
            cv2.putText(img, f"{label} {score:.2f}{far}", (x1, max(round(18 * k), y1 - 6)), FONT, 0.6 * k, color, thick)
    for _, _, b in persons:
        d = view.feet.get((round((b[0] + b[2]) / 2), round(b[3])))
        if d is not None:
            cv2.putText(img, f"{d * 100:.0f}cm", (int(b[0]), min(int(b[3] + 24 * k), img.shape[0] - 8)), FONT, 0.8 * k, (0, 0, 255), thick)
    return img


class Screen:
    def __init__(self, control):
        self.control = control
        self.drawn = {name: (None, None) for name in control.cams}      # 카메라: (그린 재료의 번호, 그린 화면)
        w = 2 * VIEW_W
        self.buttons = {m: (w - 480 + i * 160, VIEW_H + 20, w - 340 + i * 160, VIEW_H + 90) for i, m in enumerate(MODES)}
        self.estop = (w - 480, VIEW_H + 105, w - 20, VIEW_H + 175)      # 긴급 정지 버튼

    def received_text(self):
        """받은 값 세 줄. 위치는 앞쪽/옆 [cm], LANE = 로봇에서 왼쪽 테이프까지. 안 들어온 값은 --."""
        c, cm = self.control, lambda v: "--" if v is None else f"{v * 100:.0f}"
        lane, car, target = c.lane or {}, c.car or {}, c.target or {}
        people, behind = ("--" if m is None else " ".join(
            [str(len(m["workers"]))] + [f"#{w['id']} {cm(w['x'])}/{cm(w['y'])}" for w in m["workers"][:3]]) for m in (c.workers, c.rear_workers))
        cones = "--" if c.mode != "AUTO" or c.cone_off else sum(len(s[3]) for s in c.scenes.values() if s)      # AUTO에서만 찾음
        who = "--" if target.get("target_id") is None else \
            f"#{target['target_id']} {cm(target.get('target_x'))}/{cm(target.get('target_y'))}"
        mode = "MODE --" if c.got_mode is None else LABEL.get(c.got_mode["mode"], c.got_mode["mode"])
        return (f"LANE {cm(lane.get('robot_d') if lane.get('lane_detected') else None)}  WORKERS {people}  REAR {behind}",
                f"CAR {cm(car.get('car_d'))}  CONES {cones}  TARGET {who}  {mode}  CUTIN {c.cut.state}  PPC {c.follow.why or '--'}  AUTO {c.auto.tracker.state} {c.guard.why}",
                self.sim_text())

    def sim_text(self):
        """임시: simulation의 vehicle_risk(뒤차 위험 단계, 닿기까지 시간, 거리)와 worker_tracker(위치, 라인까지 거리와 시간, 가려졌는지)."""
        c, cm, sec = self.control, lambda v: "--" if v is None else f"{v * 100:.0f}", lambda v: "--" if v is None else f"{v:.1f}s"
        risk = "--" if c.vehicle_risk is None else \
            f"{c.vehicle_risk['level']} {sec(c.vehicle_risk['ttc'])} {cm(c.vehicle_risk['distance'])}cm"
        if c.worker_position is None:
            return f"RISK {risk}  TRACK --"
        visible, line, left = ({w["id"]: w[key] for w in (m or {"workers": []})["workers"]} for m, key in (
            (c.worker_visible, "visible"), (c.worker_line_distance, "dist_to_line"), (c.worker_line_time, "time_to_line")))
        people = c.worker_position["workers"]
        return f"RISK {risk}  TRACK " + " ".join([str(len(people))] + [
            f"#{w['id']} {cm(w['x'])}/{cm(w['y'])} LINE {cm(line.get(w['id']))}cm {sec(left.get(w['id']))}"
            + (" HIDDEN" if visible.get(w["id"]) is False else "") for w in people[:3]])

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
        for i, (name, scene) in enumerate(self.control.scenes.items()):
            if scene is None:
                view = np.zeros((VIEW_H, VIEW_W, 3), np.uint8)
                cv2.putText(view, "NO CAMERA", (VIEW_W // 2 - 110, VIEW_H // 2), FONT, 1.2, (0, 0, 255), 2)
            else:
                key, *found = scene
                if key != self.drawn[name][0]:       # 바뀐 때만 다시 그림
                    self.drawn[name] = key, self.fit(draw(self.control.views[name], *found))
                view = self.drawn[name][1].copy()
            cv2.putText(view, name.upper(), (10, 26), FONT, 0.8, (0, 0, 0), 4)
            cv2.putText(view, name.upper(), (10, 26), FONT, 0.8, (0, 255, 255), 2)
            img[:VIEW_H, i * VIEW_W:(i + 1) * VIEW_W] = view
        side_d = (self.control.ultrasonics or {}).get("side_d")
        side = "--" if side_d is None else f"{side_d * 100:.1f} cm"
        cv2.putText(img, f"SIDE {side}", (16, VIEW_H + 34), FONT, 1.0, (255, 255, 255), 2)
        for i, line in enumerate(self.received_text()):
            cv2.putText(img, line, (16, VIEW_H + 58 + 20 * i), FONT, 0.5, (255, 255, 255), 1)
        off = [text for bad, text in ((self.control.person.error, "PERSON AI OFF"), (self.control.cone_off, "CONE AI OFF")) if bad]
        cv2.putText(img, "  ".join(off), (16, VIEW_H + 122), FONT, 0.6, (0, 0, 255), 2)
        for m, (x1, y1, x2, y2) in self.buttons.items():
            on = (0, 0, 200) if m == "STOP" else (0, 150, 0)
            cv2.rectangle(img, (x1, y1), (x2, y2), on if m == self.control.mode else (110, 110, 110), -1)
            tw = cv2.getTextSize(LABEL[m], FONT, 0.9, 2)[0][0]
            cv2.putText(img, LABEL[m], ((x1 + x2 - tw) // 2, y1 + 45), FONT, 0.9, (255, 255, 255), 2)
        (x1, y1, x2, y2), on = self.estop, self.control.bot.on
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 190, 255) if on else (0, 0, 230), -1)
        text = "STOPPED - RELEASE" if on else "EMERGENCY STOP"
        tw = cv2.getTextSize(text, FONT, 1.1, 3)[0][0]
        cv2.putText(img, text, ((x1 + x2 - tw) // 2, y1 + 47), FONT, 1.1, (0, 0, 0) if on else (255, 255, 255), 3)
        return img
