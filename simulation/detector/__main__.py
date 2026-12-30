"""detector: 두 카메라 영상에서 YOLO로 사람, 차량, 라바콘을 찾아 detections를 보낸다.

실행: python -m detector
"""
import os
import signal
import sys
import time
from collections import deque

import cv2
import numpy as np

import messages
from bus import Publisher, Subscriber
from config import load_config
from detector import yolo
from detector.ground import make_ground


def to_message(camera, found, ground, t):
    objects = []
    for cls, conf, box in found:
        spot = ground.locate((box[0] + box[2]) / 2, box[3], cls)
        if spot:                # 바닥에 닿는 곳을 알 수 없는 박스는 보내지 않는다
            objects.append(messages.make_object(cls, conf, [round(v) for v in box], spot))
    return messages.make_detections(camera, objects, t)


def choosable(cfg, net):
    """시뮬레이터 창에서 고른 모델로 찾게 한다. 신뢰도 기준은 모델이 달라도 같다."""
    from sim.models import CONE, Chosen
    names = {**yolo.COCO, CONE: "cone"}
    return Chosen(cfg, yolo, net, names, yolo.limits(cfg["DETECTOR"], names), [yolo.GROUPS.get(n, 2) for n in names.values()], "detector")


def run(cfg, going=lambda: True):
    virtual = bool(os.environ.get("VIRTUAL_CAMERA"))      # 시뮬레이터의 실행 파일로 켜면 있다 (sim/board.py)
    size = cfg["CAMERA"]["WIDTH"], cfg["CAMERA"]["HEIGHT"]
    grounds = {(c, *size): make_ground(cfg, c, *size, virtual) for c in ("front", "rear")}      # 보정 파일이 없으면 여기서 알린다
    for label, key in (("전방", "FRONT_CALIB"), ("후방", "REAR_CALIB")):
        calib = cfg["DETECTOR"][key]
        print(f"[detector] {label} 바닥 위치: " + ("가상 카메라 값 (config.yaml)" if virtual else f"실물 보정값 ({calib})" if calib
                                             else "config.yaml의 카메라 값 (보정 파일을 쓰지 않음)"), flush=True)
    net, on_pc = yolo.load(cfg["DETECTOR"])
    if virtual and on_pc:
        net = choosable(cfg, net)
    pub, sub = Publisher(cfg, "detector"), Subscriber(cfg, ("frame_front", "frame_rear"))
    # PC는 칩보다 빠르거나 늦지 않게, 정해 둔 Pi의 처리량과 지연에 맞춘다
    period = 1 / cfg["PI"]["DETECTOR_FPS"] if on_pc else 0.0
    delay = cfg["PI"]["DETECT_LATENCY"] if on_pc else 0.0
    frames, waiting = {}, deque()
    camera, due, warned = "rear", time.monotonic(), time.monotonic()
    print("[detector] 영상을 기다립니다", flush=True)
    try:
        while going():
            for r in sub.poll_raw(0.003):
                if r.jpeg and isinstance(r.data, dict) and isinstance(r.data.get("t"), (int, float)):
                    frames[r.channel[6:]] = r.data["t"], r.jpeg       # 카메라마다 가장 새 것만
            while waiting and time.monotonic() >= waiting[0]["t"] + delay:
                pub.send("detections", waiting.popleft())
            now = time.monotonic()
            if now < due or not frames:
                if now - warned > 5:
                    print("[detector] 영상이 오지 않습니다. camera가 켜져 있는지 확인하세요.", flush=True)
                    warned = now
                continue
            other = "front" if camera == "rear" else "rear"           # 번갈아 처리한다
            camera = other if other in frames else camera
            t, jpeg = frames.pop(camera)
            if time.monotonic() - t > cfg["MSG_MAX_AGE"]:
                continue
            due, warned = max(due + period, now - 0.1), now
            image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                continue
            h, w = image.shape[:2]
            if (camera, w, h) not in grounds:
                grounds[camera, w, h] = make_ground(cfg, camera, w, h, virtual)
            ground = grounds[camera, w, h]
            waiting.append(to_message(camera, net(image), ground, t))
    finally:
        pub.close()
        sub.close()


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    try:
        run(load_config())
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        sys.exit(str(e))
