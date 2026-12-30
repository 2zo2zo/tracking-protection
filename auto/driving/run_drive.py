# 김주형 : 라인 왕복과 라바콘 회피만 실차에서 돌리는 실행 파일

# run_drive.py — main.py 의 AUTO 에서 작업자 방호를 뺀 것. driving.py, 라인 인식, 라바콘 찾기는 AUTO 와 같은 코드를 쓴다.
#   ⚠ 작업자를 막아 주지 않으므로 사람이 없는 곳에서만 쓴다. 카메라 팬·틸트는 움직이지 않는다 (미리 팬 90, 틸트 10).
#
# 실행 (로봇, main.py 를 끄고):
#     python3 auto/driving/run_drive.py                      → 바퀴는 멈춘 채 인식한 값만 보여 줌
#     python3 auto/driving/run_drive.py --drive --sec 60     → 60초 왕복. Enter 를 눌러야 출발, Ctrl+C = 정지
# 기록: ~/line_tracking_logs/drive_날짜_시각.csv
import argparse
import csv
import os
import signal
import sys
import time

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
sys.path[:0] = [os.path.join(ROOT, "main"), ROOT]
import control  # noqa: E402

LOGS = os.path.expanduser("~/line_tracking_logs")
WAIT = 40.0          # 카메라와 AI 칩이 켜지기를 기다리는 시간 [s]
OTHER = 0.4          # 가지 않는 쪽 화면을 계산하는 간격 [s]. 매번 하면 가는 쪽이 늦어짐 (실차: 0.5초 늦어 선 밖으로 나감)
OUT_Y = 0.26         # 로봇 가운데가 차선 가운데에서 이보다 멀면 (바퀴가 테이프 밖) 정지 [m]
WHERE = {1: "front", -1: "rear"}


def load_cone():
    from dataset.coneleng import ConeLength          # 로봇에만 있음 (hailo_yolo)
    yolo = ConeLength()
    return lambda frame: control.find_cones(yolo, frame), yolo.close


class Runner:
    def __init__(self, bot=None):
        self.bot = bot                               # None = 바퀴를 움직이지 않음
        self.cams = {"front": control.Cam("전방 카메라", control.open_front, control.SIZE["front"]),
                     "rear": control.Cam("후방 카메라", control.open_rear, control.SIZE["rear"])}
        self.finder = control.Finder("라바콘 찾기", load_cone, self.cams)
        self.views = {name: control.View(name) for name in self.cams}
        self.done = {name: None for name in self.cams}        # 카메라: 마지막으로 계산한 화면 번호
        self.auto, self.when = control.AutoDrive(), {name: 0.0 for name in self.cams}      # when = 마지막으로 계산한 시각

    def wheels(self, values):
        if self.bot:
            for m, v in enumerate(values):
                self.bot.Ctrl_Muto(m, v)

    def look(self):
        """새 화면이 있으면 다시 계산. 가는 쪽을 먼저, 반대쪽은 가끔 (차선 끝 가까이에서는 둘 다 매번)."""
        tr, now = self.auto.tracker, time.monotonic()
        for name in ("front", "rear")[::tr.direction]:
            if name != WHERE[tr.direction] and tr._left is None and now - self.when[name] < OTHER:
                continue
            cam = self.cams[name]
            n, frame = cam.read()
            cn, cones = self.finder.cones(name)
            if frame is None or n == self.done[name]:
                continue
            self.views[name].update(frame, 0, [], cones, cn)
            self.finder.stamp(self.views[name].robot, name, cam.when(n))
            self.done[name], self.when[name] = n, now

    def broken(self):
        """멈춰야 하는 고장이면 그 이유. 카메라나 라바콘 찾기가 1초 넘게 끊긴 것."""
        for name, cam in self.cams.items():
            if cam.read()[1] is None:
                return f"{cam.label} 화면이 없음 {cam.error}"
            if not self.finder.cones(name)[0]:
                return f"라바콘 찾기가 멈춤 {self.finder.error}"
        return ""

    def start(self):
        """둘 다 켜지고 전방 각도 보정이 끝날 때까지 기다림."""
        for w in (*self.cams.values(), self.finder):
            w.start()
        end = time.monotonic() + WAIT
        while self.broken() or not self.views["front"].ready or None in self.done.values():
            if time.monotonic() > end:
                raise SystemExit(f"준비가 안 됨: {self.broken() or self.views['front'].shown[0]}")
            self.look()
            time.sleep(0.01)

    def text(self):
        out = []
        for name, view in self.views.items():
            r = view.robot
            cone = r["cone"] or (view.hidden and "보임")
            out.append(("전방" if name == "front" else "후방") + (f" 라인 {r['y'] * 100:+.0f} cm {r['psi_deg']:+.0f}도" if r["ok"] else " 라인 안 보임")
                       + (" 라바콘 없음" if not cone else " 라바콘 가까움" if cone == "보임" or cone["dist"] is None
                          else f" 라바콘 {cone['dist'] * 100:.0f} cm"))
        return " | ".join(out)

    def show(self, sec):
        """바퀴 없이 인식한 값만."""
        end = time.monotonic() + sec
        told = 0.0
        while time.monotonic() < end:
            self.look()
            if self.broken():
                raise SystemExit(self.broken())
            if time.monotonic() - told > 0.5:
                told = time.monotonic()
                print(self.text(), flush=True)
            time.sleep(0.005)

    def run(self, sec):
        os.makedirs(LOGS, exist_ok=True)
        path = os.path.join(LOGS, time.strftime("drive_%m%d_%H%M%S.csv"))
        self.auto.reset()
        t0, last, was, way, out, turns = time.monotonic(), None, None, 1, 0, 0
        with open(path, "w", newline="") as f:
            log = csv.writer(f)
            log.writerow("t state dir ok y psi_deg x_far cone_dist cone_dy fl rl fr rr late".split())
            try:
                while time.monotonic() - t0 < sec:
                    self.look()
                    why = self.broken()
                    if why:
                        print("정지:", why)
                        break
                    views = [self.views[name].robot for name in ("front", "rear")]
                    values = self.auto.step(*views)
                    self.wheels(values)
                    tr = self.auto.tracker
                    if self.auto.last == last:       # 새로 판단하지 않음 (같은 값을 유지)
                        time.sleep(0.002)
                        continue
                    last, r = self.auto.last, views[way < 0]
                    c = r["cone"] or {}
                    log.writerow([round(last - t0, 3), tr.state, tr.direction, int(r["ok"]), *(None if v is None else round(v, 4) for v in (
                        r["y"], r["psi_deg"], r["x_far"], c.get("dist"), c.get("dy"))), *values, round(tr._late, 3)])
                    if tr.direction != way:
                        way, turns = tr.direction, turns + 1
                        print(f"  {last - t0:5.1f}초  {'앞으로' if way > 0 else '뒤로'} 방향 전환", flush=True)
                    if tr.state != was and tr.state in ("AVOID", "PASS", "HOLD"):
                        print(f"  {last - t0:5.1f}초  {dict(AVOID='라바콘 옆으로 비킴', PASS='라바콘 옆을 지나감', HOLD='정지 (라인이 안 보이거나 비킬 자리가 없음)')[tr.state]}", flush=True)
                    was = tr.state
                    out = out + 1 if r["ok"] and abs(r["y"]) > OUT_Y else 0
                    if out >= 3:
                        print("정지: 로봇이 테이프 밖으로 나감")
                        break
            finally:
                self.wheels([0] * 4)
        print(f"끝: 방향 전환 {turns}번, 기록 {path}", flush=True)

    def close(self):
        self.wheels([0] * 4)
        for w in (self.finder, *self.cams.values()):
            w.stop()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drive", action="store_true", help="바퀴를 움직임")
    ap.add_argument("--sec", type=float, default=60.0, help="달리는 시간 [s] (최대 300)")
    a = ap.parse_args()
    if not 1 <= a.sec <= 300:
        ap.error("--sec 는 1 ~ 300 사이로")
    for name in ("SIGTERM", "SIGHUP"):               # 터미널이 끊겨도 바퀴가 멈추게
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: sys.exit(1))
    bot = None
    if a.drive:
        from Raspbot_Lib import Raspbot              # 로봇에만 있음
        bot = Raspbot()
    r = Runner(bot)
    try:
        print("준비 중: 로봇을 라인 옆에 똑바로 세워 두세요 (바퀴는 멈춰 있음)", flush=True)
        r.start()
        print(r.text())
        if not a.drive:
            return r.show(a.sec)
        input("양옆과 뒤쪽을 비우고 들어 올릴 준비를 한 뒤 Enter = 출발, Ctrl+C = 정지 ")
        r.run(a.sec)
    except (KeyboardInterrupt, EOFError):
        print("\n중단")
    finally:
        r.close()


if __name__ == "__main__":
    main()
