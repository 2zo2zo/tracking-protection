# 김예은 : 끼어들기
#   1. manual/driving/PPC.py에서 좌표를 받아온다
#   2. 차선과 15cm 이하로 가까워지면 과속하여 사람과 동일한 y좌표 차선으로 끼어든다
#   2-1. 이때, 해당 기능은 우선순위가 인식 및 추적보다 높은 인터럽트로 구현한다
#   3. 끼어든 후, 로봇과 작업자와의 y(횡) 거리를 계산한다
#   4. 작업자가 로봇에서 15cm 초과 멀어지면 차선과 15cm 멀어진 후 인터럽트를 해제한다

# 12.17 최초 생성
# 12.18 코드 작성

# 좌표 규약 (단위 m, 차량 좌표계): y = 횡방향, 왼쪽 차선 0, 왼쪽 +, 오른쪽 -.
#   x = 종방향, 로봇 0, 앞쪽 + (작업자 x는 전달만, 판단엔 안 씀)
#   로봇·작업자는 평소 차선 오른쪽(y < 0) → 차선까지 거리 = -y (차선을 넘어가면 음수)
# main에 추가할 코드:
#     cut = CutIn()
#     c = get_coords()
#     cmd = cut.update(c, get_lane_distance(c))
#     if cut.active: PPC가 cmd(목표 y, 속도)로 주행   ← 인식 및 추적보다 우선 (개념적 인터럽트)
#     else:          PPC 작업자 추종

from dataclasses import dataclass

# 변수
LANE_MARGIN = 0.15    # 위협거리 기준 [m]
ARRIVE_TOL = 0.03     # 작업자 y에 도착했다고 보는 오차 [m]
FAST_SPEED = 0.5      # 끼어들 때 과속 속도 [m/s]
NORMAL_SPEED = 0.2    # 방호·복귀 때 평소 속도 [m/s]

# 입출력
@dataclass
class Coords:
    robot_y: float            # 로봇 횡위치 [m] (차선 0, 왼쪽 +)
    worker_x: float | None    # 작업자 종위치 [m] (지금 로직엔 안 씀, 전달만)
    worker_y: float | None    # 작업자 횡위치 [m] (차선 0, 왼쪽 +), 못 찾으면 None

@dataclass
class Command:
    target_y: float           # 이동할 목표 횡위치 [m]
    speed: float              # 이동 속도 [m/s], 0이면 정지

def get_coords():
    """[임시] 좌표 입력. PPC 완성 시 PPC에서 받은 값으로 함수 안만 교체."""
    return Coords(robot_y=-0.30, worker_x=0.5, worker_y=-0.20)

def get_lane_distance(c):
    """[임시] (로봇-차선 거리, 작업자-차선 거리) [m]. PPC 완성 시 PPC에서 받은 값으로 함수 안만 교체."""
    worker_d = None if c.worker_y is None else -c.worker_y
    return -c.robot_y, worker_d               # 차선 오른쪽이 - 라서 거리 = -y


# ====================================================================================================
# 끼어들기 상태 머신
#   IDLE(대기) ──작업자-차선 ≤ 15cm──▶ CUTIN(끼어들기, 과속) ──작업자 y 도착──▶ GUARD(방호)
#   GUARD ──로봇-작업자 y거리 > 15cm──▶ RETURN(복귀, 작업자 따라감) ──로봇-차선 ≥ 15cm──▶ IDLE
#   RETURN 중 작업자가 다시 차선 15cm 이내 → CUTIN
#   CUTIN 중 (도착 전) 작업자가 차선에서 15cm 초과로 멀어짐 → RETURN
#   RETURN 중 작업자 놓침 → 차선에서 15cm 떨어진 위치로 이동, 도달하면 해제 / CUTIN·GUARD 중 놓침 → 정지
#   active = True 동안은 PPC 추종보다 이 명령이 우선 (개념적 인터럽트)
# ====================================================================================================

class CutIn:
    def __init__(self):
        self.state = "IDLE"
        self.active = False

    def update(self, c, lane_dist):
        """매 프레임 호출. 반환: Command (active일 때) 또는 None (IDLE, PPC 추종 담당)."""
        robot_d, worker_d = lane_dist

        if c.worker_y is None:                       # 작업자 못 찾음
            if self.state == "IDLE":
                return None
            if self.state == "RETURN":               # 복귀 중: 차선에서 15cm 떨어진 위치로 이동 후 해제
                if robot_d >= LANE_MARGIN:
                    self.state, self.active = "IDLE", False
                    return None
                return Command(-LANE_MARGIN, NORMAL_SPEED)  # 차선에서 15cm (y = -0.15)
            return Command(c.robot_y, 0.0)           # 끼어들기·방호 중: 상태 유지 + 정지

        if self.state == "IDLE":
            if worker_d > LANE_MARGIN:
                return None
            self.state, self.active = "CUTIN", True

        elif self.state == "CUTIN" and worker_d > LANE_MARGIN:   # 도착 전 작업자가 안전구역 복귀 → 복귀
            self.state = "RETURN"

        if self.state == "RETURN":
            if worker_d <= LANE_MARGIN:              # 작업자가 다시 위험구역 → 다시 끼어들기
                self.state = "CUTIN"
            elif robot_d >= LANE_MARGIN:             # 차선에서 충분히 멀어짐 → 인터럽트 해제
                self.state, self.active = "IDLE", False
                return None

        dy = abs(c.robot_y - c.worker_y)             # 로봇-작업자 y(횡) 거리
        if self.state == "CUTIN":
            if dy <= ARRIVE_TOL:
                self.state = "GUARD"
            return Command(c.worker_y, FAST_SPEED)
        if self.state == "GUARD":
            if dy > LANE_MARGIN:
                self.state = "RETURN"
            return Command(c.worker_y, NORMAL_SPEED)
        return Command(c.worker_y, NORMAL_SPEED)     # RETURN: 작업자를 따라 이동


# ====================================================================================================
# 자체 테스트 (python manual/cutin/cutin.py → 모두 통과하면 OK)
# ====================================================================================================

def test_lane_distance():
    r, w = get_lane_distance(Coords(robot_y=-0.30, worker_x=0.5, worker_y=-0.10))
    assert abs(r - 0.30) < 1e-9 and abs(w - 0.10) < 1e-9
    r, w = get_lane_distance(Coords(robot_y=-0.25, worker_x=None, worker_y=None))
    assert abs(r - 0.25) < 1e-9 and w is None


def step(cut, robot_y, worker_y, worker_x=0.5):
    c = Coords(robot_y, worker_x, worker_y)
    return cut.update(c, get_lane_distance(c))


def test_full_cycle():
    cut = CutIn()
    assert step(cut, -0.30, -0.20) is None and cut.state == "IDLE"       # 작업자-차선 0.20
    cmd = step(cut, -0.30, -0.10)                                        # 작업자-차선 0.10 → 끼어들기
    assert cut.state == "CUTIN" and cut.active and cmd == Command(-0.10, FAST_SPEED)
    step(cut, -0.11, -0.10); assert cut.state == "GUARD"                  # 도착 (0.01 ≤ 0.03)
    step(cut, -0.11, 0.0);   assert cut.state == "GUARD"                  # y거리 0.11
    step(cut, -0.11, -0.30); assert cut.state == "RETURN" and cut.active  # y거리 0.19 > 0.15
    step(cut, -0.13, -0.30); assert cut.state == "RETURN"                 # 로봇-차선 0.13
    assert step(cut, -0.20, -0.30) is None and cut.state == "IDLE" and not cut.active  # 로봇-차선 0.20


def test_worker_crosses_lane():
    cut = CutIn(); cmd = step(cut, -0.30, 0.05)                          # 작업자가 차선 왼쪽(+)으로 넘어감
    assert cut.state == "CUTIN" and cmd == Command(0.05, FAST_SPEED)


def test_worker_x_ignored():
    a, b = CutIn(), CutIn()
    assert step(a, -0.30, -0.10, worker_x=0.5) == step(b, -0.30, -0.10, worker_x=3.0)


def test_worker_lost():
    cut = CutIn(); step(cut, -0.30, -0.10)
    assert step(cut, -0.25, None) == Command(-0.25, 0.0) and cut.state == "CUTIN"


def test_target_tracks_worker():
    cut = CutIn(); step(cut, -0.30, -0.10)
    assert step(cut, -0.25, -0.05).target_y == -0.05


def test_reenter_during_return():
    cut = CutIn(); step(cut, -0.30, -0.10); step(cut, -0.11, -0.10); step(cut, -0.11, -0.30)
    assert cut.state == "RETURN"
    step(cut, -0.11, -0.05); assert cut.state == "CUTIN"                  # 작업자-차선 0.05, y거리 0.06


def test_idle_no_command():
    cut = CutIn(); assert step(cut, -0.30, -0.30) is None and not cut.active


def test_worker_safe_during_cutin():
    cut = CutIn(); step(cut, -0.30, -0.10)                               # 끼어들기 시작
    cmd = step(cut, -0.10, -0.30)                                        # 도착 전 작업자가 안전구역 복귀, 로봇-차선 0.10
    assert cut.state == "RETURN" and cmd == Command(-0.30, NORMAL_SPEED)
    cut = CutIn(); step(cut, -0.30, -0.10)
    assert step(cut, -0.25, -0.30) is None and cut.state == "IDLE"       # 로봇-차선 0.25 → 바로 해제


def test_worker_lost_in_return():
    cut = CutIn(); step(cut, -0.30, -0.10); step(cut, -0.11, -0.10); step(cut, -0.11, -0.30)
    assert cut.state == "RETURN"
    cmd = step(cut, -0.11, None)                                         # 복귀 중 작업자 놓침 → 차선에서 15cm 위치로
    assert cut.state == "RETURN" and cut.active
    assert cmd == Command(-LANE_MARGIN, NORMAL_SPEED)                    # 목표 y = -0.15
    assert step(cut, -0.15, None) is None and cut.state == "IDLE" and not cut.active  # 로봇-차선 0.15 → 해제


def _selftest():
    test_lane_distance()
    test_full_cycle()
    test_worker_crosses_lane()
    test_worker_x_ignored()
    test_worker_lost()
    test_target_tracks_worker()
    test_reenter_during_return()
    test_idle_no_command()
    test_worker_safe_during_cutin()
    test_worker_lost_in_return()

if __name__ == "__main__":
    _selftest()
    print("OK")
