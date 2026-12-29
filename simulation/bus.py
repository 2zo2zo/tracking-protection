"""ZeroMQ PUB/SUB 연결 (팀 공용).

일반 메시지는 "<채널명> <JSON>", 영상은 [채널명, 헤더 JSON, JPEG] 세 조각이다.
어느 프로그램이 어떤 채널을 어느 포트로 보내는지는 config.yaml의 CHANNELS, PORTS에 있다.
"""
import json
import math
import time
from dataclasses import dataclass

import zmq

FRAME_CHANNELS = ("frame_front", "frame_rear")


class Publisher:
    """프로그램 하나의 포트로 방송한다."""

    def __init__(self, cfg, program, watch=False):
        """watch=True면 wait_subscriber를 쓸 수 있다 (XPUB, 받는 쪽은 PUB과 똑같다)."""
        self.program = program
        self.senders = cfg["CHANNELS"]
        self.sock = zmq.Context.instance().socket(zmq.XPUB if watch else zmq.PUB)
        self.sock.setsockopt(zmq.LINGER, 0)
        port = cfg["PORTS"][program]
        try:
            self.sock.bind(f"tcp://{cfg['HOST']}:{port}")
        except zmq.ZMQError as e:
            self.sock.close()
            raise RuntimeError(f"{program} 포트 {port}를 열 수 없습니다. "
                               f"같은 프로그램이 이미 켜져 있는지 확인하세요. ({e})") from e

    def send(self, channel, msg):
        if self.senders[channel] != self.program:
            raise ValueError(f"{channel} 채널은 {self.senders[channel]}만 보낼 수 있습니다")
        self.sock.send_string(channel + " " + json.dumps(msg, allow_nan=False))

    def send_frame(self, channel, header, jpeg):
        """영상 한 장: 헤더는 messages.make_frame_header, jpeg는 바이트."""
        if channel not in FRAME_CHANNELS or self.senders[channel] != self.program:
            raise ValueError(f"{self.program}이(가) 보낼 수 있는 영상 채널이 아닙니다: {channel}")
        self.sock.send_multipart([channel.encode(), json.dumps(header, allow_nan=False).encode(), jpeg])

    def wait_subscriber(self, channel, timeout):
        """누군가 channel을 구독할 때까지 기다린다. 시간 안에 없으면 False."""
        end = time.monotonic() + timeout
        while (left := end - time.monotonic()) > 0:
            if self.sock.poll(int(left * 1000) + 1) and self.sock.recv() == b"\x01" + channel.encode() + b" ":
                return True
        return False

    def close(self):
        self.sock.close()


@dataclass
class Received:
    """poll_raw가 돌려주는 메시지 하나."""
    recv_t: float               # 받은 시각 time.monotonic()
    channel: str
    data: object                # JSON 내용. 읽을 수 없으면 None
    jpeg: bytes | None = None   # 영상 채널만


class Subscriber:
    """여러 채널을 한 번에 구독한다."""

    def __init__(self, cfg, channels):
        self.max_age = cfg["MSG_MAX_AGE"]
        self.sock = zmq.Context.instance().socket(zmq.SUB)
        self.sock.setsockopt(zmq.LINGER, 0)
        for port in sorted({cfg["PORTS"][cfg["CHANNELS"][c]] for c in channels}):
            self.sock.connect(f"tcp://{cfg['HOST']}:{port}")
        for c in channels:
            self.sock.setsockopt_string(zmq.SUBSCRIBE, c if c in FRAME_CHANNELS else c + " ")

    def poll_raw(self, timeout=0.0):
        """쌓인 메시지를 검사하지 않고 모두 꺼낸다 (기록·확인 도구용)."""
        out = []
        if timeout > 0 and not self.sock.poll(int(timeout * 1000)):
            return out
        while True:
            try:
                parts = self.sock.recv_multipart(zmq.NOBLOCK)
            except zmq.Again:
                return out
            now = time.monotonic()
            if len(parts) == 1:
                head, _, body = parts[0].partition(b" ")
                jpeg = None
            else:
                head, body = parts[:2]
                jpeg = parts[2] if len(parts) > 2 else None
            try:
                data = json.loads(body)
            except ValueError:
                data = None
            out.append(Received(now, head.decode("utf-8", "replace"), data, jpeg))

    def poll(self, timeout=0.0):
        """쌓인 메시지를 [(채널, 데이터), ...]로 모두 꺼낸다. timeout은 첫 메시지를 기다릴 초.

        오래됐거나, 시각이 너무 앞서거나, 형식이 잘못된 메시지는 버린다.
        유닉스 시각이 섞이면 늘 미래로 보여, 막지 않으면 오래된 값도 계속 최신으로 받는다.
        """
        out = []
        for m in self.poll_raw(timeout):
            try:
                t = float(m.data["t"])
            except (ValueError, KeyError, TypeError):
                print(f"[bus] 잘못된 {m.channel} 메시지를 무시합니다: {str(m.data)[:80]}")
                continue
            if math.isfinite(t) and abs(time.monotonic() - t) <= self.max_age:
                out.append((m.channel, m.data))
        return out

    def close(self):
        self.sock.close()
