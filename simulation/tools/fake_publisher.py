"""시뮬레이터 없이 tests/fake.py의 시나리오를 실제 채널·포트로 보낸다.

실행: python tools/fake_publisher.py approach           받는 프로그램: worker_tracker
      python tools/fake_publisher.py vehicle_approach   받는 프로그램: vehicle_risk, alarm
- 받는 프로그램이 모두 연결될 때까지 기다렸다가 시작하므로 어느 쪽을 먼저 켜도 된다.
- detector, line_follow, motor, sensors, behavior_manager의 포트를 쓰므로 sim과 함께 켤 수 없다.
"""
import argparse
import sys
import time
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "tests")]
from bus import Publisher  # noqa: E402
from config import load_config  # noqa: E402
from fake import SCENARIOS, events  # noqa: E402
from tools.replay import play  # noqa: E402

WORKER_CHANNELS = ("odom", "line_state", "ultrasonic", "detections")
VEHICLE_CHANNELS = ("line_state", "detections", "state")


def make_items(cfg, name):
    """시나리오를 [(보낼 시각, 채널, 메시지)]로 만든다. 탐지는 실물처럼 늦게 보낸다.

    받는 프로그램이 구독하는 채널만 담는다 (구독자가 모두 연결되기를 기다리므로).
    """
    options = {"right": lambda t: None, "latency": cfg["PI"]["DETECT_LATENCY"], **SCENARIOS[name][1]}
    channels = VEHICLE_CHANNELS if options.get("vehicles") else WORKER_CHANNELS
    return [item for item in events(cfg=cfg, **options) if item[1] in channels]


def receivers(name):
    return "vehicle_risk, alarm" if SCENARIOS[name][1].get("vehicles") else "worker_tracker"


def publish(cfg, items):
    """받는 쪽이 모두 연결되면 한 번 재생하고 채널별 개수를 돌려준다."""
    senders, channels = cfg["CHANNELS"], sorted({channel for _, channel, _ in items})
    pubs, sent = {}, Counter()
    try:
        for channel in channels:
            pubs[senders[channel]] = Publisher(cfg, senders[channel], watch=True)
        for channel in channels:
            while not pubs[senders[channel]].wait_subscriber(channel, 0.5):
                pass
        print("연결됨. 시작합니다", flush=True)
        play(items, pubs, senders, 1.0, sent)
        time.sleep(0.1)         # 마지막 메시지가 나갈 시간
    finally:
        for pub in pubs.values():
            pub.close()
    return sent


def main():
    ap = argparse.ArgumentParser(description="가짜 시나리오 송신", formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog="\n".join(f"  {k:<12}{v[0]}" for k, v in SCENARIOS.items()))
    ap.add_argument("scenario", choices=SCENARIOS, help="시나리오 이름")
    name = ap.parse_args().scenario
    cfg = load_config()
    items = make_items(cfg, name)
    print(f"{name}: {SCENARIOS[name][0]} ({items[-1][0]:.0f}초)\n"
          f"받는 프로그램을 기다립니다: {receivers(name)}. Ctrl+C로 종료", flush=True)
    try:
        sent = publish(cfg, items)
    except KeyboardInterrupt:
        return
    except RuntimeError as e:
        sys.exit(str(e))
    print("끝: " + ", ".join(f"{c} {n}개" for c, n in sorted(sent.items())), flush=True)


if __name__ == "__main__":
    main()
