"""ZeroMQ 연결. 소켓은 모두 이 스레드 하나에서 만들고, 쓰고, 닫는다."""
import json
import math
import queue
import threading
import time

import zmq

POLL_MS = 5         # 버튼 요청이 이보다 오래 기다리지 않는다


class Link(threading.Thread):
    """store와 control에 받은 값을 넣고, control이 정한 request.mode를 보내고, 보는 카메라의 영상만 구독한다."""

    def __init__(self, cfg, store, control, on_frame, on_boxes):
        super().__init__(daemon=True, name="zeromq")
        from communication import topics        # --root로 정한 프로젝트의 것
        self.topics, self.cfg, self.store, self.control = topics, cfg, store, control
        self.on_frame, self.on_boxes = on_frame, on_boxes
        self.names = [t for t in topics.FIELDS if not t.startswith("request.")]
        self.stopped, self.wanted = threading.Event(), queue.SimpleQueue()
        self.cameras = frozenset()
        self.last_t, self.warned = {}, {}

    def watch(self, cameras):
        """영상을 받을 카메라를 정한다. 다른 스레드에서 부른다."""
        self.wanted.put(frozenset(cameras))

    def stop(self):
        self.stopped.set()
        self.join(3)

    def warn(self, text):
        now = time.monotonic()
        if now - self.warned.get(text, -10) >= 5:
            self.warned[text] = now
            print(f"[web] {text}", flush=True)

    def run(self):
        while not self.stopped.is_set():
            try:
                self.work()
            except Exception as e:          # 통신이 고장 나면 다시 연결. 그동안 값은 모두 끊김으로 보인다
                self.warn(f"통신 오류, 다시 연결합니다: {type(e).__name__}: {e}")
                self.stopped.wait(0.5)

    def work(self):
        from communication.MQ import MQ
        mq, video, poller, subscribed = MQ(self.names), zmq.Context.instance().socket(zmq.SUB), zmq.Poller(), frozenset()
        try:
            video.setsockopt(zmq.LINGER, 0)
            video.connect(self.cfg["VIDEO_ADDR"])
            poller.register(mq.sub, zmq.POLLIN)
            poller.register(video, zmq.POLLIN)
            while not self.stopped.is_set():
                poller.poll(POLL_MS)
                self.send(mq)
                self.receive(mq)
                while not self.wanted.empty():
                    self.cameras = self.wanted.get()
                for name in self.cameras - subscribed:
                    video.setsockopt(zmq.SUBSCRIBE, name.encode())
                for name in subscribed - self.cameras:
                    video.setsockopt(zmq.UNSUBSCRIBE, name.encode())
                subscribed = self.cameras
                self.receive_video(video)
                self.send(mq)
        finally:
            mq.close()
            video.close()

    def send(self, mq):
        from communication.interface import send
        request = self.control.tick(time.monotonic())
        if request:
            send(mq, self.topics.REQUEST_MODE, **request)
        estop = self.control.tick_estop(time.monotonic())
        if estop:
            send(mq, self.topics.REQUEST_ESTOP, **estop)

    def receive(self, mq):
        """하나씩 꺼내 확인하고 카메라별로 저장한다 (receive_latest는 전방·후방 중 하나를 잃는다)."""
        for _ in range(200):                # 끝없이 돌아 버튼 요청이 밀리지 않게
            try:
                got = mq.receive()
                if got is None:
                    return
                topic, message = got
                now, sent, data = time.monotonic(), message["timestamp"], message["data"]
                bad = self.topics.check(topic, data)
                if bad:
                    self.warn(f"{topic} 받은 값 버림: {', '.join(bad[:3])}")
                    continue
                if self.store.put(topic, sent, data, now):
                    if topic == getattr(self.topics, "STATUS_MAIN", None):
                        self.control.on_status(data, sent)
                    elif topic == getattr(self.topics, "STATUS_ESTOP", None):
                        self.control.on_estop(data, sent)
                    elif topic == self.topics.DETECTIONS:
                        self.on_boxes(data["camera"])
                    elif topic == self.topics.WHEELS:
                        self.control.on_wheels(data, sent)
            except (ValueError, KeyError, TypeError, AttributeError) as e:
                self.warn(f"읽을 수 없는 메시지 버림: {type(e).__name__}")

    def receive_video(self, video):
        latest = {}
        for _ in range(50):
            try:
                parts = video.recv_multipart(zmq.NOBLOCK)
            except zmq.Again:
                break
            try:
                name, head, jpeg = parts
                name, t = name.decode(), json.loads(head)["t"]
                if name not in self.cameras:
                    continue
                if isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t) or jpeg[:2] != b"\xff\xd8":
                    raise ValueError
            except (ValueError, KeyError, TypeError):
                self.warn("형식이 다른 영상 버림")
                continue
            latest[name] = t, jpeg
        now = time.monotonic()
        for name, (t, jpeg) in latest.items():
            # 같은 장면을 다시 보냈거나 이미 오래된 장면이면 새 장면으로 치지 않는다
            if t != self.last_t.get(name) and -0.05 <= now - t <= self.cfg["VIDEO_TIMEOUT"]:
                self.last_t[name] = t
                self.on_frame(name, t, jpeg)
