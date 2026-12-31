"""alarm: 차량 위험 단계에 맞춰 후면 LED 바와 부저를 켠다.

실행: python -m alarm            확장 보드 (시뮬레이터에서는 가상 부품)
      python -m alarm --console  보드 없이 화면에 글자로 출력
"""
import argparse
import math
import signal
import sys
import time

from alarm.backend import RED, YELLOW, BoardBackend, ConsoleBackend
from bus import Subscriber
from config import load_config

STATUS = {
    "off": "꺼짐",
    "caution": "1단계 주의: 노랑 점등",
    "warn": "2단계 경고: 노랑 깜빡임, 부저 짧게 반복",
    "danger": "3단계 위험: 빨강 빠른 깜빡임, 부저 연속",
    "fault": "이상 상태: 빨강 점등 (vehicle_risk나 state가 끊김)",
    "block": "작업자 차단: 부저 두 번씩",
}


def kind(level, mode, stale, a):
    """지금 상황에 맞는 패턴 이름. 차량 경고가 있으면 그것이 먼저다."""
    if level:
        return ("caution", "warn", "danger")[level - 1]
    if stale:
        return "fault"
    return "block" if mode == "block" and a["BEEP_ON_BLOCK"] else "off"


def pattern(level, mode, stale, t, a):
    """지금 켤 (LED 색 번호 또는 None, 부저). 설계서의 단계별 LED·부저 표를 따른다.

    stale = 이상 상태: vehicle_risk가 없거나, 받던 state가 끊겼다.
    """
    def blink(hz):
        return t * hz % 1 < 0.5
    name = kind(level, mode, stale, a)
    if name == "caution":
        return YELLOW, False
    if name == "warn":
        return YELLOW if blink(a["BLINK_WARN_HZ"]) else None, t % a["BEEP_PERIOD"] < a["BEEP_LENGTH"]
    if name == "danger":
        return RED if blink(a["BLINK_DANGER_HZ"]) else None, True
    if name == "fault":
        return RED, False
    if name == "block":         # 1초마다 짧게 두 번: 차량 경고와 구분
        return None, t % 1.0 < 0.08 or 0.16 <= t % 1.0 < 0.24
    return None, False


def run(cfg, going=lambda: True, backend=None):
    a = cfg["ALARM"]
    backend = backend or BoardBackend(cfg)
    sub = Subscriber(cfg, ("vehicle_risk", "state"))
    seen = {"vehicle_risk": -math.inf, "state": -math.inf}
    level, mode, shown, sent, warned = 0, None, None, -math.inf, -math.inf
    period = 1 / a["HZ"]
    due = time.monotonic()
    try:
        while going():
            due = max(due + period, time.monotonic() - 0.1)     # 조금 늦으면 따라잡고, 많이 늦으면 건너뛴다
            left = 1.0
            while left > 0:                 # 늦었어도 쌓인 메시지는 한 번 읽는다
                left = due - time.monotonic()
                for channel, m in sub.poll(max(0.0, left)):
                    if channel == "state":
                        mode = m.get("mode")
                    elif m.get("level") in (0, 1, 2, 3):
                        level = m["level"]
                    else:
                        continue
                    seen[channel] = time.monotonic()
            now = time.monotonic()
            old = {c: now - t > a["TIMEOUT"] for c, t in seen.items()}
            # state를 보내는 프로그램 없이 차량 경고만 쓸 수도 있으므로, state는 받다가 끊겼을 때만 이상 상태로 본다
            stale = old["vehicle_risk"] or old["state"] and seen["state"] > -math.inf
            args = 0 if old["vehicle_risk"] else level, None if old["state"] else mode, stale
            want = *pattern(*args, now, a), STATUS[kind(*args, a)]
            if want != shown or now - sent > 1:     # 바뀔 때와, 확인 삼아 1초마다 보낸다
                try:
                    backend.apply(*want)
                    shown, sent = want, now
                except OSError as e:
                    if now - warned > 1:
                        print(f"[alarm] 보드 통신 오류: {e}", flush=True)
                        warned = now
    finally:
        backend.close()
        sub.close()


def main():
    ap = argparse.ArgumentParser(description="후면 LED 바와 부저 경고")
    ap.add_argument("--console", action="store_true", help="보드 없이 화면에 글자로 출력")
    args = ap.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    try:
        run(load_config(), backend=ConsoleBackend() if args.console else None)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
