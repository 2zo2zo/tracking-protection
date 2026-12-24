import time

TIMEOUT = 0.3   # 데이터 유효시간 [s], 임시값

# 변수 송신 : 보냈으면 True, 보낼 수 없는 값(NaN 등)이면 False
def send(mq, topic, **data):
    return mq.publish(topic, data)

# 변수 수신 : 받은 적이 없거나 유효시간이 지났으면 None
def recv(mq, cache, topic, timeout=TIMEOUT):
    cache.update(mq.receive_latest())
    message = cache.get(topic)
    if message is None or time.monotonic() - message["timestamp"] > timeout:
        return None
    return message["data"]
