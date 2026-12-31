"""모드 1 요구 속도(m/s)를 mecanum.drive에 전달할 정수 세 개로 변환한다."""
if __package__:
    from .PPC import Result, finite
else:
    from PPC import Result, finite

# 1초 단발 주행 거리로 추정한 평균 속도. 0~20은 정지점과 첫 측정점 사이의 근사다.
# (속도 m/s, 명령값)
FORWARD = ((0., 0), (.21, 20), (.26, 30), (.37, 50))
LEFT = ((0., 0), (.11, 20), (.15, 30), (.26, 50))
WHEEL_LIMIT = 50


def _interpolate(speed, table):
    for (v0, u0), (v1, u1) in zip(table, table[1:]):
        if speed <= v1:
            return round(u0 + (speed - v0) * (u1 - u0) / (v1 - v0))
    return table[-1][1]


def motor_command(result: Result, *, allow_reverse=False) -> tuple[int, int, int] | None:
    """CUT_IN은 외부 제어기가 담당하므로 None을 반환한다. 하드웨어 호출은 하지 않는다."""
    if result.state == "CUT_IN":
        return None
    if result.state != "FOLLOW" or not finite(result.vx, result.vy):
        return (0, 0, 0)

    if result.vx < 0:
        # 후진 실측 전까지 전진 보간표를 대칭으로 사용한다.
        if not allow_reverse or result.vy != 0:
            return (0, 0, 0)
        return (-min(20, _interpolate(-result.vx, FORWARD)), 0, 0)

    # 우측 이동은 좌측과 대칭으로 가정한다. 회전 보정은 아직 적용하지 않는다.
    x, y = result.vx, abs(result.vy)

    def commands(scale):
        return _interpolate(x * scale, FORWARD), _interpolate(y * scale, LEFT)

    # wz=0일 때 최대 휠 명령은 |ux| + |uy|다. 비선형 보간 전에 두 속도를
    # 같은 비율로 줄여 요구 방향을 유지하고 실측한 휠 범위를 넘지 않게 한다.
    scale = 1 / max(1., x / FORWARD[-1][0], y / LEFT[-1][0])
    ux, uy = commands(scale)
    if ux + uy > WHEEL_LIMIT:
        low, high = 0., scale
        for _ in range(12):
            mid = (low + high) / 2
            if sum(commands(mid)) <= WHEEL_LIMIT:
                low = mid
            else:
                high = mid
        ux, uy = commands(low)
    return ux, (-uy if result.vy < 0 else uy), 0
