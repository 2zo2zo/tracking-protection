# PPC에 주는 명령 형태 + 못 잰 측정값 판별

import math
from dataclasses import dataclass


@dataclass
class Command:
    target_x: float | None    # 목표점까지 앞쪽 거리 [m], None이면 PPC 기본 전방 주시 거리
    target_y: float | None    # 이동할 목표 횡위치 [m], None이면 그 자리 정지
    speed: float              # 이동 속도 [m/s], 0이면 정지


def valid(v):
    """쓸 수 있는 측정값인지 (None·NaN·무한대·숫자 아닌 값·True/False → False)."""
    try:
        return v is not None and not isinstance(v, bool) and math.isfinite(v)
    except TypeError:
        return False
