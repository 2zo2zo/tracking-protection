"""worker_tracker: 탐지·위치·초음파·라인을 받아 작업자와 라바콘 목록(workers)을 보낸다.

작업자의 위치, 가려짐 여부, 라인까지의 거리와 시간은 팀 통신으로도 보낸다. 토픽 하나에 정보 하나씩이다 (team.py).

실행: python -m worker_tracker.node [--config 다른_설정.yaml]
"""
import argparse
import signal
import sys
import time

import messages
from bus import Publisher, Subscriber
from config import load_config
from worker_tracker.core import WorkerTrackerCore
from worker_tracker.team import TeamSender

INPUTS = ("odom", "line_state", "ultrasonic", "detections")


def dispatch(core, channel, msg, t):
    """형식이 맞는 메시지만 core에 넘긴다. 문제 목록을 돌려준다."""
    errors = messages.validate(channel, msg)
    if not errors:
        getattr(core, "on_" + channel)(msg, t)
    return errors


def run(cfg, going=lambda: True):
    core = WorkerTrackerCore(cfg)
    pub = Publisher(cfg, "worker_tracker")
    sub = Subscriber(cfg, INPUTS)       # poll이 MSG_MAX_AGE보다 오래된 메시지를 버린다
    team = TeamSender(cfg)
    period, sending, warned = 1 / cfg["WORKER_TRACKER"]["HZ"], None, {}
    due = time.monotonic()
    try:
        while going():
            due = max(due + period, time.monotonic())
            while (left := due - time.monotonic()) > 0:
                for channel, msg in sub.poll(left):
                    errors = dispatch(core, channel, msg, time.monotonic())
                    if errors and time.monotonic() - warned.get(channel, -1e9) > 1:
                        print(f"[worker_tracker] 잘못된 {channel}을 버립니다: {'; '.join(errors)}", flush=True)
                        warned[channel] = time.monotonic()
            out = core.update(time.monotonic())
            if out is not None:
                pub.send("workers", out)
                team.send(out, core.tracks_at(out["t"]))
            if sending != (out is not None):
                sending = out is not None
                print("[worker_tracker] " + ("workers를 보냅니다" if sending else
                      "입력을 기다립니다 (odom과 두 카메라의 detections가 필요)"), flush=True)
    finally:
        pub.close()
        sub.close()
        team.close()


def main():
    ap = argparse.ArgumentParser(description="작업자 추적")
    ap.add_argument("--config", help="config.yaml 대신 읽을 설정 파일")
    cfg = load_config(ap.parse_args().config)
    if "WORKER_TRACKER" not in cfg:
        sys.exit("config.yaml에 WORKER_TRACKER 항목이 없습니다.")
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    try:
        print(f"[worker_tracker] 작업 차로: {cfg['WORK_LANE']}차로", flush=True)
        run(cfg)
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        sys.exit(str(e))


if __name__ == "__main__":
    main()
