"""바퀴 모터값으로 추정한 로봇 위치 (worker_tracker/wheel_odom.py)."""
import math

import pytest

import messages
from config import load_config
from motor.drive import Drive
from worker_tracker.wheel_odom import WheelOdom

T0, DT = 1000.0, 0.05       # 모터값을 처음 보낸 시각, 보내는 간격


@pytest.fixture
def cfg():
    """값이 바뀌어도 시험이 그대로 통하게 간단한 속도표를 쓴다."""
    c = load_config()
    c["WHEEL_ODOM"] = {"AHEAD": [[0, 0.0], [10, 0.1], [20, 0.3]], "SIDE": [[0, 0.0], [10, 0.2]],
                       "TURN": [[0, 0.0], [10, 0.5]], "SIDE_DELAY": 0.0}
    return c


def drive(odom, wheels, seconds, t=T0):
    """wheels를 seconds초 동안 DT마다 보내고 끝난 시각을 돌려준다."""
    n = round(seconds / DT)
    for i in range(n + 1):
        odom.set_wheels(wheels, t + i * DT)
    return t + n * DT


def moved(cfg, wheels, seconds=1.0):
    """처음 위치에서 옮겨 간 (x, y, yaw)."""
    odom, start = WheelOdom(cfg), Drive(cfg)
    msg = odom.message(drive(odom, wheels, seconds))
    return msg["x"] - start.x, msg["y"] - start.y, msg["yaw"] - start.yaw


@pytest.mark.parametrize("wheels, want", [       # 바퀴는 왼쪽 앞, 왼쪽 뒤, 오른쪽 앞, 오른쪽 뒤
    ((10, 10, 10, 10), (0.1, 0, 0)),            # 직진
    ((-10, -10, -10, -10), (-0.1, 0, 0)),       # 후진
    ((-10, 10, 10, -10), (0, 0.2, 0)),          # 왼쪽
    ((10, -10, -10, 10), (0, -0.2, 0)),         # 오른쪽
    ((-10, -10, 10, 10), (0, 0, 0.5)),          # 왼쪽으로 회전 (반시계)
    ((10, 10, -10, -10), (0, 0, -0.5)),         # 오른쪽으로 회전
    ((0, 20, 20, 0), (0.1, 0.2, 0)),            # 왼쪽 앞 대각선: 방향마다 표를 따로 쓴다
])
def test_direction_and_distance(cfg, wheels, want):
    assert moved(cfg, wheels) == pytest.approx(want, abs=1e-9)


@pytest.mark.parametrize("value, speed", [(5, 0.05), (15, 0.2), (20, 0.3), (30, 0.5), (-15, -0.2)])
def test_table_is_joined_by_lines(cfg, value, speed):
    """표의 사이는 직선으로 잇고, 끝보다 크면 마지막 기울기로 늘린다."""
    assert moved(cfg, (value,) * 4)[0] == pytest.approx(speed)


def test_moves_along_heading(cfg):
    """왼쪽으로 90도 돈 뒤 앞으로 가면 트랙에서는 y가 늘어난다."""
    odom, start = WheelOdom(cfg), Drive(cfg)
    odom.set_wheels((-10, -10, 10, 10), T0)
    n = 40
    for i in range(1, n + 1):
        t = T0 + math.pi * i / n        # 0.5 rad/s로 pi초
        odom.set_wheels((-10, -10, 10, 10), t)
    msg = odom.message(drive(odom, (10,) * 4, 1.0, t))
    assert (msg["x"], msg["y"], msg["yaw"]) == pytest.approx((start.x, start.y + 0.1, math.pi / 2))


@pytest.mark.parametrize("lane", [1, 2])
def test_starts_where_motor_starts(cfg, lane):
    cfg["WORK_LANE"] = lane
    odom, start = WheelOdom(cfg), Drive(cfg)
    odom.set_wheels((0, 0, 0, 0), T0)
    msg = odom.message(T0)
    assert msg == messages.make_odom(start.x, start.y, 0.0, t=T0) and messages.validate("odom", msg) == []
    assert (msg["y"] > 0) == (lane == 1)


def test_stays_while_stopped(cfg):
    odom = WheelOdom(cfg)
    t = drive(odom, (10,) * 4, 1.0)
    before = odom.message(t)
    for i in range(1, 201):         # 10초 동안 정지 값을 보낸다. 값은 계속 나오고 시각만 바뀐다
        odom.set_wheels((0, 0, 0, 0), t + i * DT)
        if i > 1:
            assert odom.message(t + i * DT) == {**first, "t": t + i * DT}
        else:
            first = odom.message(t + DT)
    assert first["x"] - before["x"] == pytest.approx(0.1 * DT)      # 정지를 받기 전까지는 움직이던 중이다


def test_between_wheel_values_keeps_moving(cfg):
    """모터값 사이의 시각에도 그만큼 움직인 위치를 준다. 몇 번을 물어도 결과는 같다."""
    odom = WheelOdom(cfg)
    odom.set_wheels((10,) * 4, T0)
    x = [odom.message(T0 + s)["x"] for s in (0.0, 0.1, 0.2, 0.2, 0.1)]
    assert [v - x[0] for v in x] == pytest.approx([0, 0.01, 0.02, 0.02, 0.01])


def test_none_before_first_value_and_after_cut(cfg):
    odom, limit = WheelOdom(cfg), cfg["MSG_MAX_AGE"]
    assert odom.message(T0) is None
    odom.set_wheels((10,) * 4, T0)
    assert odom.message(T0 + limit) is not None
    assert odom.message(T0 + limit + 0.01) is None
    x = odom.message(T0)["x"]
    odom.set_wheels((0,) * 4, T0 + 60)      # 다시 오면 이어서 낸다. 끊긴 동안은 limit초만 움직인 것으로 본다
    assert odom.message(T0 + 60)["x"] - x == pytest.approx(0.1 * limit)


def test_backward_time_is_ignored(cfg):
    odom = WheelOdom(cfg)
    t = drive(odom, (10,) * 4, 1.0)
    before = odom.message(t + 0.1)
    odom.set_wheels((-20,) * 4, t - 0.2)
    assert odom.message(t + 0.1) == before
    assert odom.message(t - 0.2) is None


def test_unknown_wheel_value_is_ignored(cfg):
    """팀 통신은 모르는 값을 None으로 보낼 수 있다. 계속 None이면 끊긴 것과 같다."""
    odom = WheelOdom(cfg)
    odom.set_wheels((10,) * 4, T0)
    odom.set_wheels((10, None, 10, 10), T0 + 0.3)
    assert odom.message(T0 + 0.3)["x"] > odom.message(T0)["x"]
    assert odom.message(T0 + cfg["MSG_MAX_AGE"] + 0.01) is None


LEFT, STOP = (-10, 10, 10, -10), (0, 0, 0, 0)


def test_side_start_slips(cfg):
    """멈춰 있다가 옆으로 가면 SIDE_DELAY 동안은 제자리이고, 그 뒤로는 표의 속도로 간다. 모터값을 자주 보내도 같다."""
    cfg["WHEEL_ODOM"]["SIDE_DELAY"] = 0.08
    for step in (0.01, 0.05, 0.3):
        odom, y = WheelOdom(cfg), Drive(cfg).y
        for i in range(round(0.3 / step) + 1):
            odom.set_wheels(LEFT, T0 + i * step)
            if i == 0:
                assert [odom.message(T0 + s)["y"] - y for s in (0.05, 0.08, 0.18)] == pytest.approx([0, 0, 0.02])
        assert odom.message(T0 + 0.3)["y"] - y == pytest.approx(0.2 * 0.22)


def test_every_side_start_slips_again(cfg):
    """팀 실측: 모터값 12로 0.11초씩 16번 옆으로 가면 14.7 cm."""
    cfg["WHEEL_ODOM"].update(SIDE=[[0, 0.0], [12, 0.15]], SIDE_DELAY=0.049)
    odom, y, t = WheelOdom(cfg), Drive(cfg).y, T0
    for _ in range(16):
        odom.set_wheels((-12, 12, 12, -12), t)
        odom.set_wheels(STOP, t + 0.11)
        odom.set_wheels(STOP, t + 0.3)
        t += 0.4
    assert odom.message(t - 0.1)["y"] - y == pytest.approx(0.147, abs=0.002)


@pytest.mark.parametrize("before", [(10,) * 4, (-10, -10, 10, 10)])
def test_no_slip_when_already_rolling(cfg, before):
    """앞으로 가거나 돌던 중에 옆으로 가면 헛돌지 않는다."""
    ends = []
    for delay in (0.0, 0.08):
        cfg["WHEEL_ODOM"]["SIDE_DELAY"] = delay
        odom = WheelOdom(cfg)
        odom.set_wheels(before, T0)
        odom.set_wheels(LEFT, T0 + 0.01)
        ends.append(odom.message(T0 + 0.2))
    assert ends[0] == pytest.approx(ends[1])


def test_config_table_is_usable():
    """config.yaml의 표: 0에서 시작하고 모터값과 속도가 함께 커진다. 실측값으로 바꿀 때 잘못 적은 것을 찾는다."""
    p = load_config()["WHEEL_ODOM"]
    assert 0 <= p["SIDE_DELAY"] < 0.5
    for rows in (p["AHEAD"], p["SIDE"], p["TURN"]):
        assert rows[0] == [0, 0] and len(rows) >= 2
        assert all(a[0] < b[0] and a[1] < b[1] for a, b in zip(rows, rows[1:]))
