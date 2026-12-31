"""시뮬레이터 실행: python -m sim"""
import argparse
import sys
import time

from config import feature_config, load_config
from sim.core import Sim
from sim.teleop import Teleop


def main():
    ap = argparse.ArgumentParser(description="도로공사 안전 로봇 시뮬레이터")
    ap.add_argument("--headless", action="store_true", help="화면 없이 실행")
    ap.add_argument("--seconds", type=float, help="이 시간(초)이 지나면 종료")
    ap.add_argument("--view", choices=("3d", "2d"), help="화면 종류 (기본: config.yaml의 SIM.VIEW)")
    ap.add_argument("--no-keyboard", action="store_true", help="3D 창의 방향키 조작 끄기")
    ap.add_argument("--real", default="", help="실제로 켤 프로그램들 (쉼표로 구분). 시뮬레이터가 대신하지 않는다")
    ap.add_argument("--parts-drive", action="store_true", help="motor 없이 가상 모터로 직접 움직이기")
    ap.add_argument("--feature", help="기능 하나만 켤 때의 설정으로 (config.yaml의 FEATURES: RUN)")
    args = ap.parse_args()

    cfg = load_config()
    if args.feature:
        feature_config(cfg, args.feature)
    kind = None if args.headless else args.view or cfg["SIM"]["VIEW"]
    try:
        real = [n.strip() for n in args.real.split(",") if n.strip()]
        wrong = [n for n in real if n not in cfg["PORTS"] and n != "alarm"]
        if wrong:
            sys.exit("모르는 프로그램: " + ", ".join(wrong))
        if kind != "3d" and "detector" in real:
            print("카메라 영상은 3D 화면에서만 나옵니다.")
        sim = Sim(cfg, real, args.parts_drive)
        sim.crowd.spawn()
    except RuntimeError as e:
        sys.exit(str(e))
    view = teleop = None
    try:
        if kind == "2d":
            from sim.view import View
            view = View(sim)
        elif kind == "3d":
            from sim.view3d import View3D
            view = View3D(sim)
            if cfg["SIM"]["KEYBOARD"] and not args.no_keyboard:
                try:
                    teleop = Teleop(cfg)
                except RuntimeError:
                    print("behavior_manager가 켜져 있어 이 창의 방향키 조작은 끕니다.")
        print("시뮬레이터 시작" + (" (Ctrl+C로 종료)" if args.headless else ""))
        period = 1 / cfg["SIM"]["LOOP_HZ"]
        start = last = due = time.perf_counter()
        while args.seconds is None or last - start < args.seconds:
            now = time.perf_counter()
            # 창을 옮기는 동안 멈췄다가 한 번에 크게 움직이지 않도록 제한
            dt, last = min(now - last, 0.1), now
            if view and not view.handle_events():
                break
            if teleop:
                teleop.tick(view.command())
            sim.step(dt)
            if view:
                view.draw()
            due = max(due + period, now)
            time.sleep(max(0.0, due - time.perf_counter()))
    except KeyboardInterrupt:
        pass
    finally:
        if teleop:
            teleop.close()
        if view:
            view.close()
        sim.close()


if __name__ == "__main__":
    main()
