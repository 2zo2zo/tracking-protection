import json
import time

import zmq

# 시뮬레이터가 5550~5558, 5560을 쓰므로 겹치지 않는 번호
PUB_ADDR = "tcp://127.0.0.1:5570"   # 송신자 → 브로커
SUB_ADDR = "tcp://127.0.0.1:5571"   # 브로커 → 수신자


class MQ:
    def __init__(self, topics=()):
        context = zmq.Context.instance()
        self.pub = context.socket(zmq.PUB)
        self.pub.setsockopt(zmq.LINGER, 0)
        self.pub.connect(PUB_ADDR)
        self.sub = context.socket(zmq.SUB)
        self.sub.setsockopt(zmq.LINGER, 0)
        self.sub.connect(SUB_ADDR)
        for topic in topics:
            self.sub.setsockopt_string(zmq.SUBSCRIBE, topic + " ")

    def publish(self, topic, data):
        """보냈으면 True. NaN·Inf 등 보낼 수 없는 값이면 보내지 않고 False. (True여도 도착 보장은 아님)"""
        message = {"timestamp": time.monotonic(), "data": data}
        try:
            payload = json.dumps(message, allow_nan=False)
        except (ValueError, TypeError) as e:
            print(f"[comm] {topic} 보내지 않음: {e}")
            return False
        self.pub.send_string(f"{topic} {payload}")
        return True

    def receive(self):
        """메시지 하나를 (토픽, 메시지)로 반환. 없으면 기다리지 않고 None."""
        try:
            topic, payload = self.sub.recv_string(zmq.NOBLOCK).split(" ", 1)
        except zmq.Again:
            return None
        return topic, json.loads(payload)

    def receive_latest(self, max_messages=1000):
        """쌓인 메시지를 꺼내 토픽별 최신 것만 반환. max_messages는 끝없이 도는 것을 막는 한도."""
        # 1000 = ZeroMQ 기본 대기열 크기. 대기열(RCVHWM)을 작게 줄이면 새 메시지가 밀려 오래된 값을 받는다
        latest = {}
        for _ in range(max_messages):
            result = self.receive()
            if result is None:
                break
            latest[result[0]] = result[1]
        return latest

    def close(self):
        self.pub.close()
        self.sub.close()
