"""vehicle_risk: 후방 탐지와 라인 위치를 받아 접근 차량의 위험 단계(vehicle_risk)를 보낸다.

같은 내용을 팀 통신의 VEHICLE_RISK 토픽으로도 보낸다 (team.py).

실행: python -m vehicle_risk.node [--config 다른_설정.yaml]
"""
import argparse
import signal
import sys
import time

import messages
from bus import Publisher, Subscriber
from config import load_config
from vehicle_risk.core import VehicleRiskCore
from vehicle_risk.team import TeamSender

INPUTS = ("line_state", "detections")


def dispatch(core, channel, msg, t):
    """형식이 맞는 메시지만 core에 넘긴다. 문제 목록을 돌려준다."""
    errors = messages.validate(channel, msg)
    if not errors:
        getattr(core, "on_" + channel)(msg, t)
    return errors


def run(cfg, going=lambda: True):
    core = VehicleRiskCore(cfg)
    print(f"[vehicle_risk] {cfg['WORK_LANE']}차로에서 작업: {3 - cfg['WORK_LANE']}차로로 오는 차를 봅니다", flush=True)
    pub = Publisher(cfg, "vehicle_risk")
    sub = Subscriber(cfg, INPUTS)       # poll이 MSG_MAX_AGE보다 오래된 메시지를 버린다
    team = TeamSender()
    period, sending, warned = 1 / cfg["VEHICLE_RISK"]["HZ"], None, {}
    due = time.monotonic()
    try:
        while going():
            due = max(due + period, time.monotonic())
            while (left := due - time.monotonic()) > 0:
                for channel, msg in sub.poll(left):
                    errors = dispatch(core, channel, msg, time.monotonic())
                    if errors and time.monotonic() - warned.get(channel, -1e9) > 1:
                        print(f"[vehicle_risk] 잘못된 {channel}을 버립니다: {'; '.join(errors)}", flush=True)
                        warned[channel] = time.monotonic()
            out = core.update(time.monotonic())
            if out is not None:
                pub.send("vehicle_risk", out)
                team.send(out)
            if sending != (out is not None):
                sending = out is not None
                print("[vehicle_risk] " + ("vehicle_risk를 보냅니다" if sending else
                      "입력을 기다립니다 (line_state와 후방 카메라의 detections가 필요)"), flush=True)
    finally:
        pub.close()
        sub.close()
        team.close()


def main():
    ap = argparse.ArgumentParser(description="후방 차량 위험 판단")
    ap.add_argument("--config", help="config.yaml 대신 읽을 설정 파일")
    cfg = load_config(ap.parse_args().config)
    if "VEHICLE_RISK" not in cfg:
        sys.exit("config.yaml에 VEHICLE_RISK 항목이 없습니다.")
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    try:
        run(cfg)
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        sys.exit(str(e))


if __name__ == "__main__":
    main()
