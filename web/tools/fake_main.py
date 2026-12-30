"""가짜 main: 로봇 없이 웹을 시험한다. 브로커, 토픽, 움직이는 카메라 영상(5572)을 main처럼 보낸다.

켜기: python -m web.tools.fake_main          웹은 다른 창에서 python -m web
제어 토픽이 없는 예전 topics.py에서는 제어 토픽 없이 돈다. 창에 아래 말을 치면 상황이 바뀐다.
  screen MANUAL|AUTO|STOP   로봇 화면의 버튼을 누른 것처럼    video on|off    front on|off    rear on|off
  topics on|off   ready on|off   stuck on|off (바퀴가 안 멈춤)   deaf on|off (웹 요청을 못 받음)   risk 0|1|2|3|auto|off   tracker on|off (작업자 추적)   quit
"""
import json
import math
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import zmq

VIDEO_HZ, WEB_KEEP, WEB_FRESH = 10, 1.0, 0.5       # main/control.py와 같은 값
SIZE = {"front": (640, 480), "rear": (1280, 720)}
SENT = {"front": (640, 480), "rear": (640, 360)}


def person_box(t):
    """전방 사람: 좌우로 걷는다. 640x480 기준."""
    x = 320 + 200 * math.sin(t * 0.7)
    return [x - 35, 150.0, x + 35, 390.0]


def car_box(t):
    """후방 차: 8초마다 다가온다. 1280x720 기준."""
    k = 0.25 + 0.75 * (t % 8) / 8
    return [820 - 420 * k, 420 - 220 * k, 820 + 60 * k, 420 + 200 * k]


def picture(name, t):
    w, h = SIZE[name]
    img = np.full((h, w, 3), (70, 60, 50) if name == "front" else (45, 60, 45), np.uint8)
    cv2.rectangle(img, (0, h * 2 // 3), (w, h), (190, 190, 190), -1)
    side = 0.2 if name == "front" else 0.8          # 라인은 전방 화면 왼쪽, 후방 화면 오른쪽
    cv2.line(img, (int(w * side), h), (int(w * (0.5 + (side - 0.5) * 0.4)), h * 2 // 3), (40, 40, 220), w // 50)
    box = [round(v) for v in (person_box if name == "front" else car_box)(t)]
    cv2.rectangle(img, box[:2], box[2:], (60, 200, 250) if name == "front" else (200, 80, 30), -1)
    cv2.putText(img, f"{name.upper()} {t % 1000:.1f}", (w // 40, h - h // 20), cv2.FONT_HERSHEY_SIMPLEX, w / 640, (0, 0, 0), w // 320)
    return img


class FakeMain(threading.Thread):
    """켜는 동안 on의 값을 바꿔 고장을 흉내 낸다. 소켓은 이 스레드에서만 쓴다."""

    def __init__(self, video_addr="tcp://127.0.0.1:5572", broker=True):
        super().__init__(daemon=True)
        from communication import topics
        self.topics, self.video_addr, self.broker = topics, video_addr, broker
        self.linked = hasattr(topics, "REQUEST_MODE") and hasattr(topics, "STATUS_MAIN")
        self.on = dict(video=True, front=True, rear=True, topics=True, ready=True, stuck=False, deaf=False, tracker=True)
        self.risk, self.screen = "auto", None
        self.mode, self.web_on, self.web_seq = "STOP", False, None
        self.watched, self.sent = set(), {"front": 0, "rear": 0}
        self.requests, self.log = [], []            # 받은 요청 (받은 시각, 값), 모드가 바뀐 기록 (시각, 모드)
        self.stopped = threading.Event()

    def set_mode(self, mode):
        self.mode, self.web_on = mode, False
        self.log.append((time.monotonic(), mode))

    def web(self, r):
        """main의 Control.web()과 같은 규칙."""
        if r is None:
            if self.web_on:
                self.set_mode("STOP")
            return
        if r["seq"] == self.web_seq:
            return
        self.web_seq = r["seq"]
        if r["mode"] == "STOP":
            self.set_mode("STOP")
        elif self.on["ready"] and 0 <= time.monotonic() - r["t"] <= WEB_FRESH:
            self.set_mode(r["mode"])
            self.web_on = True

    def run(self):
        from communication import broker
        from communication.interface import recv, send
        from communication.MQ import MQ
        T = self.topics
        if self.broker:
            broker.start()
        mq, cache = MQ([T.REQUEST_MODE] if self.linked else []), {}
        video = zmq.Context.instance().socket(zmq.XPUB)     # 구독 중인 카메라만 압축하려고
        video.setsockopt(zmq.LINGER, 0)
        video.setsockopt(zmq.SNDHWM, 2)
        video.bind(self.video_addr)
        tick = 0
        try:
            while not self.stopped.wait(0.02):
                now, tick = time.monotonic(), tick + 1
                while video.poll(0):
                    m = video.recv()
                    (self.watched.add if m[0] else self.watched.discard)(m[1:].decode())
                if self.screen:
                    self.set_mode(self.screen)
                    self.screen = None
                if self.linked:
                    r = recv(mq, cache, T.REQUEST_MODE, timeout=WEB_KEEP)
                    if r and not self.on["deaf"]:
                        self.requests = [*self.requests[-500:], (cache[T.REQUEST_MODE]["timestamp"], dict(r))]
                    self.web(None if self.on["deaf"] else r)
                if self.on["topics"]:
                    v = 30.0 if self.mode != "STOP" or self.on["stuck"] else 0.0
                    send(mq, T.WHEELS, t=now, fl=v, rl=v, fr=v, rr=v)
                    if tick % 5 == 0:
                        self.tell(mq, send, now)
                if tick % (50 // VIDEO_HZ) == 0:
                    for name in SIZE:
                        if not self.on[name]:
                            continue
                        if self.on["video"] and name in self.watched:
                            ok, jpeg = cv2.imencode(".jpg", cv2.resize(picture(name, now), SENT[name]), [cv2.IMWRITE_JPEG_QUALITY, 70])
                            video.send_multipart([name.encode(), json.dumps({"t": now}).encode(), jpeg.tobytes()])
                            self.sent[name] += 1
                        if self.on["topics"]:
                            box, label = (person_box(now), "person") if name == "front" else (car_box(now), "car")
                            send(mq, T.DETECTIONS, t=now, camera=name, boxes=[dict(label=label, score=0.87, bbox=box)])
        finally:
            mq.close()
            video.close()
            if self.broker:
                broker.stop()

    def tell(self, mq, send, now):
        T = self.topics
        send(mq, T.ULTRASONICS, side_f=None, side_d=0.42)
        send(mq, T.MODE, mode=self.mode if self.on["ready"] else "STOP")
        for name in SIZE:
            if self.on[name]:
                send(mq, T.LANE_POSE, t=now, camera=name, ok=True, y=0.14 + 0.02 * math.sin(now), psi_deg=4 * math.sin(now))
        send(mq, T.LANE, robot_y=0.14, robot_d=0.155, lane_detected=True)
        send(mq, T.WORKERS, workers=[dict(id=1, x=0.8, y=-0.05)])
        send(mq, T.REAR_WORKERS, workers=[], lane_detected=True)
        if self.on["tracker"]:
            self.track(mq, send, now)
        if self.risk != "off":
            ttc = 4 - (now % 8) / 2
            level = (3 if ttc < 1 else 2 if ttc < 2 else 1 if ttc < 3 else 0) if self.risk == "auto" else int(self.risk)
            some = dict(ttc=round(ttc, 2), distance=round(ttc * 0.3, 2), track_id=7) if level else dict(ttc=None, distance=None, track_id=None)
            send(mq, T.VEHICLE_RISK, t=now, level=level, **some)
        if self.linked:
            error = {name: "" if self.on[name] else "카메라 영상이 없음" for name in SIZE}
            send(mq, T.STATUS_MAIN, t=now, mode=self.mode, ready=self.on["ready"], web_on=self.web_on, web_seq=self.web_seq,
                 cutin="IDLE", follow="", auto="DRIVE", direction=1, guard="", led="OFF", beep=False,
                 front_error=error["front"], rear_error=error["rear"], ai_error="")

    def track(self, mq, send, now):
        T, y = self.topics, 0.05 + 0.1 * math.sin(now * 0.7)
        send(mq, T.WORKER_POSITION, t=now, workers=[dict(id=3, x=0.7, y=y), dict(id=5, x=-0.4, y=-0.15)])
        send(mq, T.WORKER_VISIBLE, t=now, workers=[dict(id=3, visible=True), dict(id=5, visible=False)])
        send(mq, T.WORKER_LINE_DISTANCE, t=now, workers=[dict(id=3, dist_to_line=0.295 - y), dict(id=5, dist_to_line=0.445)])
        send(mq, T.WORKER_LINE_TIME, t=now, workers=[dict(id=3, time_to_line=2.1), dict(id=5, time_to_line=None)])

    def stop(self):
        self.stopped.set()
        self.join(5)


def command(fake, line):
    name, _, value = line.strip().partition(" ")
    if name == "screen" and value in ("STOP", "MANUAL", "AUTO"):
        fake.screen = value
    elif name == "risk" and value in ("0", "1", "2", "3", "auto", "off"):
        fake.risk = value
    elif name in fake.on and value in ("on", "off"):
        fake.on[name] = value == "on"
    elif name:
        print("모르는 말:", line.strip(), flush=True)


def main():
    if "--root" in sys.argv:
        sys.path.insert(0, str(Path(sys.argv[sys.argv.index("--root") + 1]).resolve()))
    for stream in (sys.stdout, sys.stdin):
        stream.reconfigure(encoding="utf-8", errors="replace")
    fake = FakeMain()
    fake.start()
    print("[fake_main] 켰습니다. 제어 " + ("있음" if fake.linked else "없음 (main 수정 전)"), flush=True)
    try:
        for line in sys.stdin:
            if line.strip() == "quit":
                break
            command(fake, line)
        else:
            while fake.is_alive():
                time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    fake.stop()


if __name__ == "__main__":
    main()
