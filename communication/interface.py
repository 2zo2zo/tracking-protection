import time

from communication.topics import check

TIMEOUT = 0.3   # 데이터 유효시간 [s], 임시값
_warned = {}    # 같은 경고를 1초에 한 번만 출력

def _valid(topic, data, what):
    bad = check(topic, data)
    if bad and time.monotonic() - _warned.get((topic, what), -1.0) >= 1.0:
        _warned[topic, what] = time.monotonic()
        print(f"[comm] {topic} {what}: {', '.join(bad)}")
    return not bad

# 변수 송신 : 보냈으면 True, 보낼 수 없는 값(NaN 등)이거나 topics.py의 FIELDS와 다르면 False
def send(mq, topic, **data):
    return _valid(topic, data, "보내지 않음") and mq.publish(topic, data)

# 변수 수신 : 받은 적이 없거나, 유효시간이 지났거나, FIELDS와 다르면 None
def recv(mq, cache, topic, timeout=TIMEOUT):
    cache.update(mq.receive_latest())
    message = cache.get(topic)
    if message is None or time.monotonic() - message["timestamp"] > timeout:
        return None
    return message["data"] if _valid(topic, message["data"], "받은 값 버림") else None
