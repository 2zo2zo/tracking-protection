"""main의 사람 찾기가 카메라마다 초당 몇 번 되는지, 찍고 나서 결과가 나올 때까지 얼마나 걸리는지 잰다.

main을 끄고 로봇의 데스크톱에서, 저장소 맨 위에서 실행한다: python3 simulation/worker_tracker/detect_rate.py [초]
main의 카메라, YOLO, 좌표 계산, 화면을 그대로 켜되 로봇 본체는 가짜로 바꿔 바퀴, LED, 부저가 움직이지 않는다.
"""
import os
import statistics
import sys
import time
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
WARMUP = 5.0        # 초, 두 카메라에서 첫 결과가 나온 뒤 이만큼은 재지 않는다
WAIT = 30.0         # 초, 첫 결과를 이만큼 기다린다. 한쪽이 안 나와도 그다음에는 잰다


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
    """Finder.found 대신 넣어 결과가 나올 때마다 시각을 적는다."""

    def __init__(self, found, shots):
        super().__init__(found)
        self.shots, self.events = shots, {name: [] for name in found}

    def __setitem__(self, name, value):
        super().__setitem__(name, value)
        if value[0] in self.shots[name]:
            self.events[name].append((self.shots[name][value[0]], value[1]))


def watch(control):
    """찍은 시각과 결과가 나온 시각을 적게 한다. 적은 것을 돌려준다."""
    shots = {name: {} for name in control.cams}

    def reader(cam, seen):
        def read():
            n, t, frame = cam.latest
            seen[n] = t
            return n, frame if time.monotonic() - t < 1.0 else None      # Cam.read와 같다
        return read

    for name, cam in control.cams.items():
        cam.read = reader(cam, shots[name])
    control.person.found = Found(control.person.found, shots)
    return control.person.found.events


def main(seconds):
    import yaml
    if sys.platform != "win32" and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        sys.exit("화면이 없어 잴 수 없습니다. main은 화면이 없으면 카메라를 켜지 않습니다. 로봇의 데스크톱에서 실행하세요")
    limit = yaml.safe_load((ROOT / "simulation/config.yaml").read_text(encoding="utf-8"))["WORKER_TRACKER"]["VISIBLE_AGE"]
    sys.path[0:1] = [str(ROOT / "main"), str(ROOT)]      # main.py를 켤 때와 같게
    sys.modules["Raspbot_Lib"] = types.SimpleNamespace(Raspbot=FakeBot)
    if not (ROOT / "manual/cutin/back_line.py").exists():       # 끼어들기에서 복귀할 때만 쓴다. 여기서는 STOP이라 쓰지 않는다
        print("manual/cutin/back_line.py가 없어 빈 것으로 바꿉니다. 이 파일이 없으면 main.py는 켜지지 않습니다")
        sys.modules["manual.cutin.back_line"] = types.SimpleNamespace(BackLine=FakeBot)
    from communication import broker
    from control import Control
    try:
        from button import Button as Window     # integration의 main
    except ModuleNotFoundError:
        from screen import Screen as Window     # dev의 main

    broker.start()
    start, stopped = None, None
    try:
        control = Control(FakeBot())
        events, opened = watch(control), time.monotonic()

        step = control.step

        def timed_step():       # 화면을 한 번 그릴 때마다 불린다
            nonlocal start, stopped
            stopped = now = time.monotonic()        # 끝내는 동안의 시간은 세지 않는다
            if start is None and (all(events.values()) or now - opened > WAIT):
                start = now + WARMUP
                print(f"[detect_rate] {WARMUP:.0f}초 뒤부터 {seconds:.0f}초 동안 잽니다", flush=True)
            if start is not None and now > start + seconds:
                raise KeyboardInterrupt
            step()

        control.step = timed_step
        try:
            Window(control).run()
        except KeyboardInterrupt:
            pass
    finally:
        broker.stop()
    if start is None or stopped <= start:
        sys.exit("재기 전에 끝났습니다")
    end = min(stopped, start + seconds)
    print(f"[detect_rate] {end - start:.0f}초 동안 잰 결과")
    for name, got in events.items():
        s = summary(got, start, end, limit)
        if s is None:
            print(f"{name}: 결과가 없음 {control.cams[name].error or control.person.error}")
        else:
            print(f"{name}: 초당 {s['rate']:.1f}번, 지연 {s['delay']:.2f}초, 가장 긴 빈 시간 {s['longest']:.2f}초, "
                  f"{limit}초를 넘은 횟수 {s['over']}/{s['count']}")


if __name__ == "__main__":
    main(float(sys.argv[1]) if len(sys.argv) > 1 else 60.0)
