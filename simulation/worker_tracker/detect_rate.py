"""main이 AUTO일 때 카메라마다 초당 몇 번 찾는지, 찍고 나서 결과가 나올 때까지 얼마나 걸리는지 잰다.

main을 끄고 저장소 맨 위에서 실행한다: python3 simulation/worker_tracker/detect_rate.py [초] [--mode STOP]
main과 똑같이 카메라, AI 모델, 좌표 계산, 화면, 추적 프로그램을 켜고 AUTO로 바꾼다. AUTO에서는 라바콘도 찾아 STOP보다 느리다.
로봇 본체는 가짜로 바꾸므로 바퀴, LED, 부저는 움직이지 않는다.
"""
import argparse
import os
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
WARMUP = 5.0        # 초, 모드를 바꾼 뒤 이만큼은 재지 않는다
WAIT = 30.0         # 초, 두 카메라의 첫 결과를 이만큼 기다린다. 한쪽이 안 나와도 그다음에는 잰다


class FakeBot:
    """모든 명령을 받고 아무것도 하지 않는 로봇."""

    def __getattr__(self, name):
        return lambda *a: None


def summary(events, start, end, limit):
    """events: [(찍은 시각, 결과가 나온 시각)]. start부터 end까지를 센다. 그동안 결과가 없으면 None.

    빈 시간 = 한 화면을 찍은 때부터 그다음 결과가 나올 때까지. limit보다 길면 추적이 잠깐 "안 보임"이 된다.
    중간에 멈춘 카메라도 드러나게, 마지막 화면부터 end까지도 빈 시간으로 센다.
    """
    events = [e for e in events if e[1] <= end]
    inside = [e for e in events if e[1] >= start]
    if not inside:
        return None
    gaps = [b[1] - a[0] for a, b in zip(events, events[1:]) if b[1] >= start] + [end - events[-1][0]]
    return {"rate": len(inside) / (end - start), "delay": statistics.median(out - shot for shot, out in inside),
            "longest": max(gaps), "over": sum(g > limit for g in gaps), "count": len(gaps)}


class Found(dict):
    """Finder.found 대신 넣어, 결과가 나올 때마다 (찍은 시각, 나온 시각)을 적는다."""

    def __init__(self, found):
        super().__init__(found)
        self.events = {name: [] for name in found}

    def __setitem__(self, name, value):
        super().__setitem__(name, value)
        _, out, _, shot = value         # (화면 번호, 찾은 시각, 네모들, 찍은 시각)
        self.events[name].append((shot, out))


class Timer:
    """control.step 대신 불려, 첫 결과가 나오면 모드를 바꾸고 seconds초를 잰 뒤 끝낸다."""

    def __init__(self, control, events, mode, seconds, clock=time.monotonic):
        self.control, self.events, self.mode, self.seconds, self.clock = control, events, mode, seconds, clock
        self.step, self.opened, self.start, self.now, self.changed = control.step, clock(), None, None, False

    def __call__(self):
        self.now = self.clock()
        if self.start is None:
            if all(self.events.values()) or self.now - self.opened > WAIT:
                self.control.set_mode(self.mode)
                self.start = self.now + WARMUP
                print(f"[detect_rate] {WARMUP:.0f}초 뒤부터 {self.seconds:.0f}초 동안 잽니다", flush=True)
        elif self.control.mode != self.mode:        # 버튼이나 웹에서 바꿨다. 섞인 값은 쓸 수 없다
            self.changed = True
            raise KeyboardInterrupt
        elif self.now > self.start + self.seconds:
            raise KeyboardInterrupt
        self.step()


def main():
    import yaml
    ap = argparse.ArgumentParser(description="main의 탐지 횟수와 지연 재기")
    ap.add_argument("seconds", nargs="?", type=float, default=60.0)
    ap.add_argument("--mode", choices=("AUTO", "MANUAL", "STOP"), default="AUTO")
    args = ap.parse_args()
    limit = yaml.safe_load((ROOT / "simulation/config.yaml").read_text(encoding="utf-8"))["WORKER_TRACKER"]["VISIBLE_AGE"]
    sys.path[0:1] = [str(ROOT / "main"), str(ROOT)]      # main.py를 켤 때와 같게
    window = sys.platform == "win32" or os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
    sys.argv[1:] = [] if window else ["--web"]           # 모니터가 없으면 --web이 있어야 카메라가 켜진다 (main/button.py)
    import programs
    from button import Button
    from communication import broker
    from control import Control

    timer = None
    broker.start()
    try:
        programs.start()
        control = Control(FakeBot())
        control.person.found = Found(control.person.found)
        control.step = timer = Timer(control, control.person.found.events, args.mode, args.seconds)
        Button(control).run()
    except KeyboardInterrupt:
        pass
    finally:
        programs.stop()
        broker.stop()
    if timer.changed:
        sys.exit("재는 중에 모드가 바뀌었습니다. 다시 재세요")
    if timer.start is None or timer.now <= timer.start:
        sys.exit("재기 전에 끝났습니다")
    end = min(timer.now, timer.start + args.seconds)
    print(f"[detect_rate] {args.mode}에서 {end - timer.start:.0f}초 동안 잰 결과")
    if args.mode == "AUTO" and control.cone_off:
        print("!!! 라바콘 모델이 켜지지 않아 실제 AUTO보다 빠르게 나온 값입니다")
    for name, got in timer.events.items():
        s = summary(got, timer.start, end, limit)
        if s is None:
            print(f"{name}: 결과가 없음 {control.cams[name].error or control.person.error}")
        else:
            print(f"{name}: 초당 {s['rate']:.1f}번, 지연 {s['delay']:.2f}초, 가장 긴 빈 시간 {s['longest']:.2f}초, "
                  f"{limit}초를 넘은 횟수 {s['over']}/{s['count']}")


if __name__ == "__main__":
    main()
