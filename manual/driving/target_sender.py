# PPC가 고른 위험한 작업자를 ZeroMQ로 보내기 (tracking.target) → cutin이 recv로 받아 끼어듦

# 쓰는 법 : best = selector.update(workers, line, now=time.monotonic())  →  send_target(mq, best)
#     selector = risk_selector.py의 RiskSelector. 위험한 동안에는 끼어드는 중에도 계속 부를 것 (0.3초 넘게 끊기면 cutin은 없는 것으로 봄)
from communication.interface import send
from communication.topics import TARGET

LEFT_LINE = 0.295     # 차선 가운데에서 왼쪽 테이프까지 [m]. coordinate.py의 LANE_WIDTH / 2와 같아야 함


def send_target(mq, best):
    """best = RiskSelector.update()의 결과. 차선 20cm 이내(block)일 때만 보냄. 보냈으면 True."""
    if best is None or best.zone != "block":          # approach(20cm 밖에서 다가오는 중)를 보내면 너무 일찍 끼어듦
        return False
    return send(mq, TARGET, target_id=best.id, target_x=best.x,
                target_y=LEFT_LINE + best.worker_y,   # 왼쪽 테이프 기준 → 차선 가운데 기준
                target_vx=None, target_vy=None, target_src="meas")


def send_none(mq):
    """지금 막을 작업자가 없다고 보냄 (모든 값 None)."""
    return send(mq, TARGET, target_id=None, target_x=None, target_y=None, target_vx=None, target_vy=None, target_src=None)
