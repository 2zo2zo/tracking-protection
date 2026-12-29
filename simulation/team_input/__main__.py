"""team_input: main이 팀 통신으로 보낸 값을 detections, line_state, ultrasonic, odom으로 바꿔 보낸다.

로봇에서는 main/control.py만 카메라, YOLO, 모터, 초음파를 다룬다. 그래서 detector, line_follow, sensors, motor 대신 켠다.
받는 토픽의 형식은 topics.py에 있다. main의 값이 끊기면 아무것도 새로 만들어 보내지 않는다.

실행: python -m team_input [--config 다른_설정.yaml]
"""
import argparse
import os
import signal
import sys
import time

from bus import Publisher
from config import load_config
from team_input.core import TeamInputCore
from team_input.topics import TOPICS
from communication.MQ import MQ     # topics가 찾는 곳을 더한 뒤에 부른다

CHANNELS = ("detections", "line_state", "ultrasonic", "odom")
MAX_MESSAGES = 1000     # 한 번에 꺼내는 한도. ZeroMQ의 기본 대기열 크기


def open_ports(cfg):
    """{채널: Publisher}. 하나라도 쓰는 중이면 모두 닫고 알린다."""
    pubs, busy = {}, []
    for channel in CHANNELS:
        program = cfg["CHANNELS"][channel]
        try:
            pubs[channel] = Publisher(cfg, program)
        except RuntimeError:
            busy.append(f"{program}({cfg['PORTS'][program]})")
    if busy:
        for pub in pubs.values():
            pub.close()
        raise RuntimeError(f"team_input을 켤 수 없습니다. 이미 쓰는 포트: {', '.join(busy)}\n"
                           "team_input은 이 프로그램들 대신 켭니다. 그 프로그램이나 시뮬레이터, 다른 team_input을 끄고 다시 실행하세요.")
    return pubs


def receive_all(mq, warn):
    """쌓인 (토픽, 메시지)를 하나씩 모두 꺼낸다. 토픽마다 최신 것만 남기면 전방과 후방 중 하나를 잃는다."""
    for _ in range(MAX_MESSAGES):
        try:
            got = mq.receive()
        except (ValueError, RecursionError) as e:       # 깨진 JSON. 이미 꺼냈으므로 다음 것을 이어서 받는다
            warn("팀 통신", e)
            continue
        if got is None:
            return
        yield got


def run(cfg, going=lambda: True, virtual=None):
    virtual = bool(os.environ.get("VIRTUAL_CAMERA")) if virtual is None else virtual    # 시뮬레이터가 켜면 있다
    core = TeamInputCore(cfg, virtual)
    pubs = open_ports(cfg)
    mq = MQ(TOPICS)
    print("[team_input] 보정값: " + ("가상 카메라" if virtual else "실물 (config.yaml의 DETECTOR)")
          + f", 작업 차로: {cfg['WORK_LANE']}차로. main의 값을 기다립니다", flush=True)
    period, warned, last = 1 / cfg["TEAM_INPUT"]["ODOM_HZ"], {}, {}

    def warn(name, text):
        if time.monotonic() - warned.get(name, -1e9) > 1:
            code = sys.stdout.encoding or "utf-8"       # 터미널이 표시할 수 없는 글자가 와도 꺼지지 않게
            line = f"[team_input] {name}을(를) 버립니다: {str(text)[:300]}"
            print(line.encode(code, "replace").decode(code), flush=True)
            warned[name] = time.monotonic()

    def send(channel, msg):
        pubs[channel].send(channel, msg)
        if channel not in last:
            print(f"[team_input] {channel}을(를) 보냅니다", flush=True)
        last[channel] = time.monotonic()

    due = time.monotonic()
    try:
        while going():
            mq.sub.poll(max(0, round((due - time.monotonic()) * 1000)))     # 새 값이 오거나 odom을 보낼 때까지
            for topic, message in receive_all(mq, warn):
                try:
                    out = core.convert(topic, message, time.monotonic())
                except Exception as e:      # 어떤 값이 와도 그 메시지만 버리고 계속 돈다
                    warn(topic, e if type(e) is ValueError else f"예상하지 못한 형식 ({type(e).__name__}: {e})")
                    continue
                for channel, msg in out:
                    send(channel, msg)
            now = time.monotonic()
            if now >= due:
                due = max(due + period, now)
                msg = core.odom_message(now)
                if msg is not None:
                    send("odom", msg)
            for channel in [c for c, t in last.items() if now - t > cfg["MSG_MAX_AGE"]]:
                del last[channel]
                print(f"[team_input] {channel}이(가) 끊겼습니다. main이 켜져 있는지 확인하세요", flush=True)
    finally:
        for pub in pubs.values():
            pub.close()
        mq.close()


def main():
    ap = argparse.ArgumentParser(description="main의 값을 simulation 채널로 바꾸기")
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
