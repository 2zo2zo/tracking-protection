"""시험용: 켜져 있는 main이나 시뮬레이터와 섞이지 않게 다른 포트를 쓰고, topics.py에 없는 제어 토픽을 메모리에만 넣는다."""
import math
import socket


def free_ports(count):
    socks = [socket.socket() for _ in range(count)]
    try:
        for s in socks:
            s.bind(("127.0.0.1", 0))
        return [s.getsockname()[1] for s in socks]
    finally:
        for s in socks:
            s.close()


def use_ports(pub, sub):
    from communication import MQ, broker
    for module in (MQ, broker):
        module.PUB_ADDR, module.SUB_ADDR = f"tcp://127.0.0.1:{pub}", f"tcp://127.0.0.1:{sub}"


def add_control_topics():
    """dev의 communication/topics.py와 같은 내용. 파일은 바꾸지 않는다."""
    from communication import topics
    if hasattr(topics, "REQUEST_MODE"):
        return
    topics.REQUEST_MODE, topics.STATUS_MAIN = "request.mode", "status.main"
    modes, time_ = {"STOP", "MANUAL", "AUTO"}, (0, math.inf)
    topics.FIELDS[topics.REQUEST_MODE] = {"seq": int, "mode": modes, "t": time_}
    topics.FIELDS[topics.STATUS_MAIN] = {
        "t": time_, "mode": modes, "ready": bool, "web_on": bool, "web_seq": int, "cutin": str, "follow": str, "auto": str,
        "direction": int, "guard": str, "led": {"OFF", "RED", "YELLOW"}, "beep": bool, "front_error": str, "rear_error": str, "ai_error": str}
