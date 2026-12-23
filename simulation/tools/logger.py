"""모든 채널을 logs/YYYYMMDD_HHMMSS.jsonl에 기록한다.

실행: python tools/logger.py [--frames]  (Ctrl+C로 종료하면 요약 출력)
한 줄: {"recv_t": 수신 시각, "channel": 채널명, "data": 원본 메시지}
"""
import argparse
import json
import sys
import time
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from bus import FRAME_CHANNELS, Subscriber  # noqa: E402
from config import load_config  # noqa: E402
from messages import validate  # noqa: E402


class Recorder:
    def __init__(self, folder, name):
        folder.mkdir(parents=True, exist_ok=True)
        self.path = folder / f"{name}.jsonl"
        self.frame_dir = folder / f"{name}_frames"
        self.file = open(self.path, "x", encoding="utf-8", newline="\n")
        self.count, self.invalid, self.broken = Counter(), Counter(), Counter()

    def add(self, r):
        if r.data is None:          # JSON으로 읽을 수 없어 기록할 내용이 없다
            self.broken[r.channel] += 1
            return
        self.count[r.channel] += 1
        if validate(r.channel, r.data):
            self.invalid[r.channel] += 1
        line = {"recv_t": r.recv_t, "channel": r.channel, "data": r.data}
        self.file.write(json.dumps(line, ensure_ascii=False) + "\n")
        if r.jpeg is not None:
            self.frame_dir.mkdir(exist_ok=True)
            (self.frame_dir / f"{r.channel}_{r.recv_t:.6f}.jpg").write_bytes(r.jpeg)

    def summary(self, seconds):
        out = [f"기록 끝: {self.path} ({seconds:.1f}초, 총 {sum(self.count.values())}개)"]
        for c, n in sorted(self.count.items()):
            bad = f"  (형식 오류 {self.invalid[c]}개 포함)" if self.invalid[c] else ""
            out.append(f"  {c:<14}{n:>8}개{bad}")
        for c, n in sorted(self.broken.items()):
            out.append(f"  {c:<14}{n:>8}개  JSON을 읽을 수 없어 저장하지 못함")
        if not self.count:
            out.append("  받은 메시지가 없습니다. 보내는 프로그램이 켜져 있는지 확인하세요.")
        return "\n".join(out)

    def close(self):
        self.file.close()


def main():
    cfg = load_config()
    ap = argparse.ArgumentParser(description="채널 기록")
    ap.add_argument("--frames", action="store_true", help="영상(JPEG)도 별도 폴더에 저장")
    args = ap.parse_args()

    channels = [c for c in cfg["CHANNELS"] if args.frames or c not in FRAME_CHANNELS]
    s = cfg["LOGGER"]
    try:
        rec = Recorder(ROOT / s["DIR"], time.strftime("%Y%m%d_%H%M%S"))
    except FileExistsError as e:
        sys.exit(f"같은 이름의 기록이 이미 있습니다. 잠시 뒤 다시 실행하세요: {e.filename}")
    sub = Subscriber(cfg, channels)
    print(f"기록 시작: {rec.path} (Ctrl+C로 종료)", flush=True)
    start = flushed = time.monotonic()
    try:
        while True:
            for r in sub.poll_raw(0.2):
                rec.add(r)
            if time.monotonic() - flushed >= s["FLUSH_PERIOD"]:
                rec.file.flush()
                flushed = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        rec.close()
        sub.close()
    print(rec.summary(time.monotonic() - start), flush=True)


if __name__ == "__main__":
    main()
