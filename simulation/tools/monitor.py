"""모든 채널의 마지막 값, 수신 주기, 경과 시간을 표로 보여준다.

실행: python tools/monitor.py [--channels workers,cmd]  (Ctrl+C로 종료)
"""
import argparse
import os
import shutil
import sys
import time
import unicodedata
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from bus import Subscriber  # noqa: E402
from config import load_config  # noqa: E402
from messages import CAMERAS, validate  # noqa: E402
from tools.common import channel_list  # noqa: E402

RED, YELLOW, BOLD, RESET = "\x1b[97;41m", "\x1b[33m", "\x1b[1m", "\x1b[0m"


def brief(v):
    """값을 짧은 글자로. 소수는 셋째 자리까지."""
    if isinstance(v, dict):
        return " ".join(f"{k}={brief(x)}" for k, x in v.items())
    if isinstance(v, list):
        return "[" + ", ".join(f"({brief(x)})" if isinstance(x, dict) else brief(x) for x in v) + "]"
    if isinstance(v, float):
        return f"{v:.3f}"
    return "null" if v is None else str(v)


def fit(text, width):
    """한글(두 칸)을 고려해 width 칸에 맞춰 자르거나 채운다."""
    out, used = "", 0
    for ch in text:
        w = 2 if unicodedata.east_asian_width(ch) in "WF" else 1
        if used + w > width:
            break
        out, used = out + ch, used + w
    return out + " " * (width - used)


class Row:
    def __init__(self):
        self.times = deque()    # 최근 수신 시각들
        self.last = None        # 마지막 수신 시각
        self.value = ""


class Monitor:
    def __init__(self, channels, stale, window):
        self.stale, self.window = stale, window
        self.rows, self.warnings = {}, {}      # 경고: 채널 -> [횟수, 마지막 시각, 이유]
        for c in channels:
            for name in [f"{c} {cam}" for cam in CAMERAS] if c == "detections" else [c]:
                self.rows[name] = Row()

    def add(self, channel, data, now):
        errors = validate(channel, data)
        if errors:
            count = self.warnings.get(channel, [0])[0]
            self.warnings[channel] = [count + 1, now, "; ".join(errors)]
        name = channel
        if channel == "detections":
            name = f"detections {data.get('camera') if isinstance(data, dict) else None}"
        row = self.rows.get(name)
        if row is None:         # 카메라 이름이 틀린 detections 등은 경고로만 보인다
            return
        row.times.append(now)
        row.last = now
        row.value = brief({k: v for k, v in data.items() if k not in ("t", "camera") or
                           (k == "camera" and channel != "detections")}
                          if isinstance(data, dict) else data)

    def render(self, now, width, color):
        """표를 줄 목록으로 만든다."""
        paint = (lambda code, s: code + s + RESET) if color else (lambda code, s: s)
        head = fit("채널", 18) + fit("Hz", 6) + fit("경과(초)", 10) + "마지막 값"
        out = [paint(BOLD, fit(head, width))]
        for name, r in self.rows.items():
            while r.times and now - r.times[0] > self.window:
                r.times.popleft()
            ts = r.times
            hz = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and ts[-1] > ts[0] else 0.0
            stale = r.last is None or now - r.last > self.stale
            age = "-" if r.last is None else f"{now - r.last:.1f}"
            value = r.value if not stale else "!! 끊김  " + r.value if r.last is not None else "!! 수신 없음"
            line = fit(fit(name, 18) + fit("-" if stale else f"{hz:.1f}", 6) + fit(age, 10) + value, width)
            out.append(paint(RED, line) if stale else line)
        for channel, (count, when, why) in self.warnings.items():
            text = f"경고 {channel}: 형식 오류 {count}건, {now - when:.1f}초 전: {why}"
            out.append(paint(YELLOW, fit(text, width)))
        return out


def main():
    cfg = load_config()
    ap = argparse.ArgumentParser(description="채널 실시간 확인")
    ap.add_argument("--channels", type=channel_list(cfg), default=list(cfg["CHANNELS"]),
                    help="쉼표로 구분한 채널 (기본: 전체)")
    args = ap.parse_args()

    m = cfg["MONITOR"]
    sub = Subscriber(cfg, args.channels)
    mon = Monitor(args.channels, cfg["MSG_MAX_AGE"], m["RATE_WINDOW"])
    tty = sys.stdout.isatty()
    if tty:
        os.system("")               # 윈도우 콘솔에서 색과 커서 이동을 켠다
        print("\x1b[2J", end="")
    due = time.monotonic() + m["PRINT_PERIOD"]
    try:
        while True:
            for r in sub.poll_raw(max(0.001, due - time.monotonic())):
                mon.add(r.channel, r.data, time.monotonic())
            now = time.monotonic()
            if now < due:
                continue
            due = max(due + m["PRINT_PERIOD"], now)
            clock = time.strftime("%H:%M:%S")
            if tty:
                lines = mon.render(now, shutil.get_terminal_size().columns - 1, True)
                body = "".join(f"{ln}\x1b[K\n" for ln in [clock + "  Ctrl+C 종료", *lines])
                print("\x1b[H" + body + "\x1b[J", end="", flush=True)
            else:                   # 파일로 저장할 때는 이어서 쓴다
                print(clock, *mon.render(now, 200, False), "", sep="\n", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        sub.close()


if __name__ == "__main__":
    main()
