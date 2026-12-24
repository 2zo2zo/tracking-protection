# 김주형 : 5단계 — 실차 부호 확인과 게인 조정 (라즈봇 V2 실차용)

# test_gain.py — 비켜 놓고 출발시켜 복귀 시간·오버슈트·출렁임을 기록하고, 게인을 어떻게 바꿀지 알려준다.
#
# 먼저 필요한 것: calib_front.npz, calib_rear.npz (좌표 전처리), PWM_MIN 과 속도 계수 (test_pwm.py, test_speed.py)
# 실행 (로봇에서)
#     python3 auto/driving/test_gain.py                    # 부호 확인. 모터를 쓰지 않고 y, 헤딩만 출력
#     python3 auto/driving/test_gain.py --rear --source 2  # 후방 카메라 부호 확인
#     python3 auto/driving/test_gain.py --drive            # 실제로 주행하며 기록. Ctrl+C 로 정지
#     python3 auto/driving/test_gain.py --drive --gain 0.75   # 게인을 0.75배로 바꿔 시험 (파일은 안 바뀜)
#   카메라가 0번이 아니면 --source 2 처럼 지정 (picamera2 는 --source picam)
# 기록은 ~/line_tracking_logs/ 에 CSV 로 남는다.

import argparse
import csv
import math
import os
import sys
import threading
import time

import driving
from driving import DriveCommand, LineTracker, to_pwm

TOL_Y, TOL_PSI = 0.015, 3.0          # 복귀 완료로 볼 오차 [m], [deg]  (시나리오의 N, M. 팀 기준이 정해지면 수정)
SWING_Y, SWING_PSI = 0.007, 1.5      # 이보다 크게 좌우로 오가면 출렁임으로 셈 [m], [deg]
SLOW = 4.0                           # 복귀가 이보다 오래 걸리면 느림 [s]
GROW_Y, GROW_PSI = 0.05, 6.0         # 출발보다 오차가 이만큼 커지면 바로 정지 [m], [deg]
WATCHDOG = 0.5                       # 카메라가 이 시간 동안 멈추면 모터 정지 [s]
FIELDS = ["t", "dt", "ok", "e", "psi_deg", "state", "vx", "vy", "wz", "FL", "FR", "RL", "RR"]


def scale_gains(m):
    """P 게인 m배, I 게인 m^2배 (출렁이는 정도를 그대로 두고 빠르기만 바꾸는 비율)."""
    driving.K_Y, driving.K_PSI = driving.K_Y * m, driving.K_PSI * m
    driving.KI_Y, driving.KI_PSI = driving.KI_Y * m * m, driving.KI_PSI * m * m


def run(read, send, tracker, sec, dist, clock=time.monotonic):
    """주행하며 한 프레임씩 기록. (rows, 끝난 이유). 모터 정지는 부른 쪽의 finally 가 맡는다."""
    rows, x, start = [], 0.0, None
    t0 = last = clock()
    while True:
        robot = read()
        if robot is None:
            return rows, "카메라에서 프레임이 오지 않음"
        now = clock()
        dt, last = now - last, now
        cmd, st = tracker.update(robot, dt=dt)
        cmd = cmd or DriveCommand()
        e = psi = None
        if st.lane_ok:
            e = tracker.side * ((robot.get("lane_width") or driving.LANE_WIDTH) / 2 - tracker.d0) - robot["y"]
            psi = robot["psi_deg"]
            start = start or (abs(e), abs(psi))
            if abs(e) > start[0] + GROW_Y or abs(psi) > start[1] + GROW_PSI:
                return rows, "오차가 출발보다 커짐"
        pwm = to_pwm(cmd)
        send(pwm)
        rows.append(dict(t=now - t0, dt=dt, ok=st.lane_ok, e=e, psi_deg=psi, state=st.state,
                         vx=cmd.vx, vy=cmd.vy, wz=cmd.wz, **pwm))
        x += abs(cmd.vx) * dt
        if now - t0 >= sec:
            return rows, "시간 끝"
        if x >= dist:
            return rows, "거리 끝"


def swings(values, thr):
    """±thr 를 번갈아 넘은 횟수."""
    n, side = 0, 0
    for v in values:
        s = (v > thr) - (v < -thr)
        if s and s != side:
            n, side = n + (side != 0), s
    return n


def analyze(rows):
    """기록 → 복귀 시간, 오버슈트, 남은 오차, 출렁임. 차선을 본 프레임이 적으면 None."""
    seen = [r for r in rows if r["ok"]]
    if len(seen) < 20:
        return None
    end = seen[-1]["t"]
    out = [r["t"] for r in seen if abs(r["e"]) > TOL_Y or abs(r["psi_deg"]) > TOL_PSI]
    settle = 0.0 if not out else next((r["t"] for r in seen if r["t"] > out[-1]), None)
    if settle is not None and end - settle < 1.0:        # 1초 이상 유지해야 복귀로 인정
        settle = None
    tail = [r for r in seen if r["t"] >= end / 2]
    over = lambda key: max(0.0, max(-math.copysign(1, seen[0][key]) * r[key] for r in seen))
    return dict(settle=settle, over_y=over("e"), over_psi=over("psi_deg"),
                rest_y=sum(abs(r["e"]) for r in tail) / len(tail), rest_psi=sum(abs(r["psi_deg"]) for r in tail) / len(tail),
                swing=swings([r["e"] for r in tail], SWING_Y) + swings([r["psi_deg"] for r in tail], SWING_PSI),
                lost=1 - len(seen) / len(rows), stuck=all(r["state"].startswith("ALIGN") for r in tail),
                moved=abs(seen[0]["e"] - seen[-1]["e"]) > 0.005 or abs(seen[0]["psi_deg"] - seen[-1]["psi_deg"]) > 1.0,
                hz=len(rows) / max(1e-6, rows[-1]["t"] - rows[0]["t"]))


def advise(a, reason, m):
    """분석 결과 → (한 줄 판정, 다음에 시험할 게인 배율 또는 None)."""
    if reason == "오차가 출발보다 커짐":
        if a and a["swing"] >= 2:            # 좌우로 오가다 커졌으면 부호가 아니라 출렁임
            return "출렁이다가 오차가 커졌습니다. 게인을 낮추세요.", round(m * 0.75, 2)
        return "반대로 움직였을 수 있습니다. 게인을 바꾸지 말고 부호 확인부터 다시 하세요.", None
    if reason.startswith("카메라"):
        return "카메라가 멈췄습니다. 연결을 확인하고 다시 시험하세요.", None
    if a is None:
        return "차선을 거의 못 봤습니다. 부호 확인 모드로 차선이 보이는지 먼저 보세요.", None
    if a["lost"] > 0.2:
        return f"차선을 {a['lost']:.0%} 놓쳤습니다. 게인보다 카메라·테이프 색부터 확인하세요.", None
    if a["stuck"] and not a["moved"]:
        return "보정 명령에도 거의 안 움직였습니다. PWM_MIN 을 다시 재세요.", None
    if a["swing"] >= 3:
        return "출렁입니다. 게인을 낮추세요.", round(m * 0.75, 2)
    if a["settle"] is None or a["settle"] > SLOW:
        if m >= 1.25:
            return "느리지만 게인은 더 올리지 마세요. PWM_MIN 과 속도 계수를 다시 재 보세요.", None
        return "출렁이지 않지만 느립니다. PWM_MIN 이 맞다면 게인을 조금 올려 보세요.", round(m * 1.25, 2)
    return "좋습니다. 이 게인을 쓰세요.", None


def report(rows, reason, m):
    a = analyze(rows)
    print(f"\n== 결과 ({reason}, 게인 {m}배)")
    if a:
        print(f"  복귀 시간    {'복귀 못 함' if a['settle'] is None else '%.1f 초' % a['settle']}")
        print(f"  오버슈트     거리 {a['over_y'] * 100:.1f} cm, 헤딩 {a['over_psi']:.1f}°")
        print(f"  남은 오차    거리 {a['rest_y'] * 100:.1f} cm, 헤딩 {a['rest_psi']:.1f}°  (후반 평균)")
        print(f"  출렁임       {a['swing']}번 (후반)")
        print(f"  차선 놓침    {a['lost']:.0%},  처리 속도 {a['hz']:.0f} Hz")
    text, nxt = advise(a, reason, m)
    print(f"  판정: {text}")
    if nxt:
        print(f"  다음 시험:  --drive --gain {nxt}")
    elif text.startswith("좋습니다") and m != 1:
        print("  driving.py 에 입력:")
        for n in ("K_Y", "K_PSI", "KI_Y", "KI_PSI"):
            print(f"    {n} = {getattr(driving, n):.3g}")


def check(read, sec):
    """모터 없이 y, 헤딩을 보여 준다."""
    print("모터는 돌지 않습니다. 로봇을 손으로 옮기며 부호를 확인하세요. Ctrl+C 로 끝내기\n"
          "  차선 중앙보다 왼쪽에 두면      y 가 +\n"
          "  왼쪽(반시계)으로 틀면          헤딩이 +\n")
    end = time.monotonic() + sec
    while time.monotonic() < end:
        r = read()
        if r is None:
            print("카메라에서 프레임이 오지 않습니다.")
            return
        print(f"\r  y {r['y'] * 100:+6.1f} cm   헤딩 {r['psi_deg']:+5.1f}°   {r['lane_mode']:<10}" if r["ok"]
              else f"\r  {'차선이 안 보임':<40}", end="", flush=True)
        time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser(description="실차 부호 확인과 게인 조정")
    ap.add_argument("--drive", action="store_true", help="실제로 주행 (없으면 모터를 쓰지 않는 부호 확인)")
    ap.add_argument("--gain", type=float, default=1.0, help="게인 배율 (0.3 ~ 1.5)")
    ap.add_argument("--sec", type=float, default=10.0, help="최대 주행 시간 [s]")
    ap.add_argument("--dist", type=float, default=1.0, help="최대 전진 거리 [m]")
    ap.add_argument("--source", default="0", help="카메라 번호 또는 picam")
    ap.add_argument("--rear", action="store_true", help="후방 카메라의 부호 확인 (calib_rear.npz 사용, 주행은 안 함)")
    a = ap.parse_args()
    if not 0.3 <= a.gain <= 1.5:
        ap.error("--gain 은 0.3 ~ 1.5 사이로 (시뮬레이션에서 1.5배부터 출렁이는 로봇이 나옴)")
    if a.rear and a.drive:
        ap.error("--rear 는 부호 확인에만 씁니다 (--drive 와 함께 쓸 수 없음)")
    if a.drive and driving.PWM_MIN <= 0:
        ap.error("driving.py 의 PWM_MIN 이 0 입니다. test_pwm.py, test_speed.py 를 먼저 하세요")

    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
    sys.path.insert(0, root)
    calib = "calib_rear.npz" if a.rear else "calib_front.npz"
    from coordinate.coordinate import Camera, CoordinateProcessor
    try:
        proc = CoordinateProcessor(os.path.join(root, "coordinate", calib))
    except FileNotFoundError:
        sys.exit(f"coordinate/{calib} 가 없습니다. 좌표 전처리 담당에게 받거나 coordinate.py calibrate 로 만드세요.")
    cam = Camera(a.source, *proc.img_size)

    def read():
        frame = cam.read()
        if frame is None:
            return None
        robot = proc.process(frame).robot
        return driving.from_rear(robot) if a.rear else robot

    if not a.drive:
        try:
            check(read, 600)
        except KeyboardInterrupt:
            print()
        finally:
            cam.release()
        return

    from mecanum import bot, MOTOR, stop      # 로봇에만 있음 (raspbot_setup 의 공용 모듈)
    scale_gains(a.gain)
    fed, dead, done = [time.monotonic()], threading.Event(), threading.Event()

    def guarded_read():
        r = read()
        fed[0] = time.monotonic()
        return None if dead.is_set() else r

    def watch():                              # 카메라 읽기가 멈추면 메인 루프도 멈추므로 따로 감시
        while not done.wait(0.1):
            if time.monotonic() - fed[0] > WATCHDOG:
                dead.set()
                stop()

    def send(pwm):
        if not dead.is_set():
            for wheel, v in pwm.items():
                bot.Ctrl_Muto(MOTOR[wheel], v)

    rows, reason = [], "중단"
    try:
        for _ in range(10):                   # 카메라 노출이 자리 잡을 때까지 버림
            read()
        input(f"라인에서 5 cm 쯤 더 비켜 놓고, 앞을 {a.dist + 0.7:.1f} m 비운 뒤 Enter ")
        for _ in range(5):                    # 기다리는 동안 쌓인 옛 프레임 버림
            read()
        fed[0] = time.monotonic()
        threading.Thread(target=watch, daemon=True).start()
        rows, reason = run(guarded_read, send, LineTracker(), a.sec, a.dist)
    except KeyboardInterrupt:
        print("\n중단했습니다. 이번 시험은 기록하지 않습니다.")
    finally:
        done.set()
        stop()
        cam.release()
    if not rows:
        return

    folder = os.path.expanduser("~/line_tracking_logs")
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, time.strftime(f"gain_%m%d_%H%M%S_x{a.gain}.csv"))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, FIELDS)
        w.writeheader()
        w.writerows(rows)
    report(rows, reason, a.gain)
    print(f"  기록: {path}")


if __name__ == "__main__":
    main()
