"""line_follow: 전방 영상에서 추적 라인을 찾아 line_state를 보낸다. 전방에서 못 찾으면 후방 영상에서 찾는다.

라인은 팀의 coordinate/coordinate.py로 찾는다. 두 영상 모두에서 못 찾으면 valid: false를 보낸다.

실행: python -m line_follow.node [--config 다른_설정.yaml]
"""
import argparse
import os
import signal
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from bus import Publisher, Subscriber
from config import load_config
from line_follow.core import Chooser, LineFollowCore

SIMULATION = Path(__file__).resolve().parent.parent
if str(SIMULATION.parent) not in sys.path:
    sys.path.append(str(SIMULATION.parent))     # simulation 폴더에서 실행해도 coordinate를 찾게


class Finder:
    """카메라 하나의 차선 계산기. virtual이면 시뮬레이터의 가상 카메라에 맞춘다."""

    def __init__(self, cfg, camera, virtual):
        from coordinate.coordinate import CoordinateProcessor
        name, calib = camera.upper(), cfg["DETECTOR"][camera.upper() + "_CALIB"]
        if virtual or not calib:
            from sim.calib import homography, image_size
            self.processor = CoordinateProcessor(H=homography(cfg, camera), img_size=image_size(cfg, camera))
            return
        path = SIMULATION / calib
        try:
            self.processor = CoordinateProcessor(str(path))
        except (OSError, KeyError, ValueError) as e:
            raise RuntimeError(f"카메라 보정 파일을 읽을 수 없습니다: {path}\n({e})\n"
                               f"config.yaml의 DETECTOR: {name}_CALIB를 확인하세요.") from e

    def find(self, image, t):
        """coordinate.py의 결과 (ok, y, psi_deg)."""
        w, h = self.processor.img_size
        shown = round(image.shape[1] * h / w)       # 보정한 영상보다 높으면 위쪽은 camera가 채운 검은 부분이다
        return self.processor.process(image[max(0, len(image) - shown):], None, t).robot


def run(cfg, going=lambda: True, virtual=None):
    virtual = bool(os.environ.get("VIRTUAL_CAMERA")) if virtual is None else virtual    # 시뮬레이터가 켜면 있다
    finders = {camera: Finder(cfg, camera, virtual) for camera in ("front", "rear")}
    core, chooser = LineFollowCore(cfg, virtual), Chooser(cfg["MSG_MAX_AGE"])
    print("[line_follow] 보정값: " + ("가상 카메라" if virtual else "실물 (config.yaml의 DETECTOR)")
          + f", 작업 차로: {cfg['WORK_LANE']}차로", flush=True)
    pub, sub = Publisher(cfg, "line_follow"), Subscriber(cfg, ("frame_front", "frame_rear"))
    found, last, warned = None, time.monotonic(), time.monotonic()
    try:
        while going():
            shots = {}
            for r in sub.poll_raw(0.1):         # 밀린 영상은 버리고 카메라마다 가장 새 것만
                if r.jpeg and isinstance(r.data, dict) and isinstance(r.data.get("t"), (int, float)):
                    shots[r.channel[6:]] = r.data["t"], r.jpeg
            now = time.monotonic()
            if shots:
                last = now
            elif min(now - last, now - warned) > 5:
                print("[line_follow] 영상이 오지 않습니다. camera가 켜져 있는지 확인하세요.", flush=True)
                warned = now
            for camera, (t, jpeg) in sorted(shots.items()):     # 전방 먼저
                if time.monotonic() - t > cfg["MSG_MAX_AGE"] or not chooser.needs(camera, t):
                    continue
                image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if image is None:
                    continue
                msg = core.line_state(camera, finders[camera].find(image, t), t)
                if not chooser.use(msg):
                    continue
                pub.send("line_state", msg)
                state = msg["valid"] and camera
                if found != state:
                    found = state
                    print("[line_follow] " + ({"front": "전방에서 라인을 찾았습니다", "rear": "후방에서 라인을 찾았습니다"}[found]
                                             if found else "라인을 찾지 못합니다"), flush=True)
    finally:
        pub.close()
        sub.close()


def main():
    ap = argparse.ArgumentParser(description="카메라 영상에서 추적 라인 찾기")
    ap.add_argument("--config", help="config.yaml 대신 읽을 설정 파일")
    cfg = load_config(ap.parse_args().config)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    try:
        run(cfg)
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        sys.exit(str(e))


if __name__ == "__main__":
    main()
