"""logger.py가 만든 .jsonl을 원래 포트·채널·시간 간격으로 다시 보낸다.

실행: python tools/replay.py logs/파일.jsonl [--speed 2.0] [--loop] [--channels odom,detections]
- t는 현재 시각에 맞춰 바꾼다 (원래 t면 받는 쪽이 오래된 메시지로 보고 버린다).
- cmd는 --channels에 직접 적을 때만 보낸다 (실물 로봇이 움직일 수 있다).
"""
import argparse
import json
import math
import sys
import time
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from bus import FRAME_CHANNELS, Publisher  # noqa: E402
from config import load_config  # noqa: E402
from tools.common import channel_list  # noqa: E402


def load(path, channels):
    """[(recv_t, 채널, 메시지)], 읽지 못한 줄 수."""
    items, bad = [], 0
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                d = json.loads(line)
                item = (float(d["recv_t"]), d["channel"], d["data"])
            except (ValueError, KeyError, TypeError):
                bad += 1        # 강제 종료로 잘린 마지막 줄 등
                continue
            if item[1] in channels:
                items.append(item)
    return items, bad


def shift_t(data, first, start, speed):
    """기록 시각 first가 start가 되도록 t를 옮긴다. t가 숫자가 아니면 그대로 둔다."""
    t = data.get("t") if isinstance(data, dict) else None
    if isinstance(t, bool) or not isinstance(t, (int, float)):
        return data
    return {**data, "t": start + (t - first) / speed}


def open_ports(cfg, programs):
    """필요한 포트를 모두 연다. 하나라도 쓰는 중이면 전부 닫고 알린다."""
    pubs, busy = {}, []
    for p in programs:
        try:
            pubs[p] = Publisher(cfg, p)
        except RuntimeError:
            busy.append(f"{p}({cfg['PORTS'][p]})")
    if busy:
        for pub in pubs.values():
            pub.close()
        raise RuntimeError(f"재생할 수 없습니다. 이미 쓰는 포트: {', '.join(busy)}\n"
                           "그 프로그램이나 sim을 끄거나, --channels로 그 채널을 빼고 재생하세요.")
    return pubs


def play(items, pubs, senders, speed, sent):
    """한 번 재생한다. sent에 채널별 개수를 더한다."""
    first, start, clock = items[0][0], time.monotonic(), time.perf_counter()
    for recv_t, channel, data in items:
        wait = (recv_t - first) / speed - (time.perf_counter() - clock)
        if wait > 0:
            time.sleep(wait)
        try:
            pubs[senders[channel]].send(channel, shift_t(data, first, start, speed))
            sent[channel] += 1
        except ValueError:          # NaN처럼 JSON 표준에 없는 값
            sent["보내지 못함"] += 1


def positive(text):
    v = float(text)
    if not (math.isfinite(v) and v > 0):
        raise argparse.ArgumentTypeError("0보다 큰 수여야 합니다")
    return v


def main():
    cfg = load_config()
    ap = argparse.ArgumentParser(description="기록 재생")
    ap.add_argument("file", type=Path, help="logs/의 .jsonl 파일")
    ap.add_argument("--speed", type=positive, default=1.0, help="배속 (기본 1.0)")
    ap.add_argument("--loop", action="store_true", help="Ctrl+C까지 반복")
    ap.add_argument("--channels", type=channel_list(cfg), help="쉼표로 구분한 채널 (기본: cmd와 영상을 뺀 전체)")
    args = ap.parse_args()

    if args.channels and set(args.channels) & set(FRAME_CHANNELS):
        ap.error("영상 채널은 재생할 수 없습니다")
    channels = args.channels or [c for c in cfg["CHANNELS"] if c != "cmd" and c not in FRAME_CHANNELS]
    try:
        items, bad = load(args.file, channels)
    except OSError as e:
        sys.exit(f"파일을 열 수 없습니다: {e}")
    if bad:
        print(f"읽지 못한 줄 {bad}개를 건너뜁니다")
    if not items:
        sys.exit("재생할 메시지가 없습니다. 파일과 --channels를 확인하세요.")

    senders = cfg["CHANNELS"]
    try:
        pubs = open_ports(cfg, sorted({senders[c] for _, c, _ in items}))
    except RuntimeError as e:
        sys.exit(str(e))
    sent, delay = Counter(), cfg["REPLAY"]["START_DELAY"]
    seconds = (items[-1][0] - items[0][0]) / args.speed
    print(f"{delay:g}초 뒤 재생: {len(items)}개, {seconds:.1f}초, {args.speed:g}배속"
          + (", 반복" if args.loop else ""), flush=True)
    if "cmd" in channels:
        print("주의: cmd를 보냅니다. motor가 켜져 있으면 로봇이 움직입니다.", flush=True)
    try:
        time.sleep(delay)           # 이미 켜진 프로그램들이 새 포트에 연결될 시간
        while True:
            play(items, pubs, senders, args.speed, sent)
            time.sleep(0.1)         # 마지막 메시지가 나갈 시간
            if not args.loop:
                break
    except KeyboardInterrupt:
        pass
    finally:
        for pub in pubs.values():
            pub.close()
    print("재생 끝: " + ", ".join(f"{c} {n}개" for c, n in sorted(sent.items())), flush=True)


if __name__ == "__main__":
    main()
