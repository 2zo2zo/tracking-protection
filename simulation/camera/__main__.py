"""camera: 두 카메라를 열어 frame_front, frame_rear로 나눠 준다.

실행: python -m camera
"""
import signal
import sys
import threading
import time

import cv2

import messages
from bus import Publisher
from config import load_config


def open_front(c):
    """전방: USB 카메라. (찍기, 닫기) 함수."""
    cap = cv2.VideoCapture(c["FRONT_DEVICE"])
    for prop, value in ((cv2.CAP_PROP_FRAME_WIDTH, c["WIDTH"]), (cv2.CAP_PROP_FRAME_HEIGHT, c["HEIGHT"]),
                        (cv2.CAP_PROP_FPS, c["HZ"]), (cv2.CAP_PROP_BUFFERSIZE, 1)):
        cap.set(prop, value)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError("열 수 없음")

    def shoot():
        ok, frame = cap.read()
        if not ok:
            raise RuntimeError("영상이 끊김")
        return frame
    return shoot, cap.release


def open_rear(c):
    """후방: Pi 카메라 모듈."""
    from picamera2 import Picamera2
    cam = Picamera2(c["REAR_NUM"])
    # picamera2의 "RGB888"이 OpenCV가 쓰는 B, G, R 순서다
    cam.configure(cam.create_video_configuration(main={"size": (c["WIDTH"], c["HEIGHT"]), "format": "RGB888"}))
    cam.start()
    return cam.capture_array, cam.close


class Grabber(threading.Thread):
    """카메라 하나를 계속 읽어 가장 새 JPEG 하나만 남긴다. 끊기면 다시 연다."""

    def __init__(self, name, opener, c, wake):
        super().__init__(daemon=True)
        self.camera, self.opener, self.c, self.wake = name, opener, c, wake
        self.lock, self.latest, self.stopped = threading.Lock(), None, threading.Event()

    def run(self):
        while not self.stopped.is_set():
            close = None
            try:
                shoot, close = self.opener(self.c)
                due = time.monotonic()
                while not self.stopped.is_set():
                    frame, t = shoot(), time.time()
                    now = time.monotonic()
                    if now < due - 0.25 / self.c["HZ"]:     # 카메라가 더 빠르면 건너뛴다
                        continue
                    due = max(due + 1 / self.c["HZ"], now - 0.1)
                    if frame.shape[:2] != (self.c["HEIGHT"], self.c["WIDTH"]):
                        frame = cv2.resize(frame, (self.c["WIDTH"], self.c["HEIGHT"]))
                    ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.c["JPEG_QUALITY"]])
                    if ok:
                        with self.lock:
                            self.latest = t, jpeg.tobytes()
                        self.wake.set()
            except (ImportError, OSError, RuntimeError, IndexError) as e:
                print(f"[camera] {self.camera} 카메라: {e}. 1초 뒤 다시 엽니다.", flush=True)
            finally:
                if close:
                    close()
            self.stopped.wait(1.0)

    def take(self):
        with self.lock:
            out, self.latest = self.latest, None
        return out


def run(cfg, going=lambda: True):
    c, wake = cfg["CAMERA"], threading.Event()
    pub = Publisher(cfg, "camera")
    grabbers = [Grabber("front", open_front, c, wake), Grabber("rear", open_rear, c, wake)]
    for g in grabbers:
        g.start()
    try:
        while going():
            wake.wait(0.2)
            wake.clear()
            for g in grabbers:
                shot = g.take()
                if shot:
                    pub.send_frame("frame_" + g.camera, messages.make_frame_header(shot[0]), shot[1])
    finally:
        for g in grabbers:
            g.stopped.set()
        for g in grabbers:
            g.join(3)
        pub.close()


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    try:
        run(load_config())
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        sys.exit(str(e))
