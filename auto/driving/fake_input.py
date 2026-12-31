# 김주형 : 라인 추적 가짜 입력 (카메라·모터 없이 driving.py 시험)

# fake_input.py — 차선 위 로봇을 간단한 운동학으로 흉내 내서 coordinate.py 형식의 가짜 입력을 만든다.
#
# 실행:  python auto/driving/fake_input.py        → 데드밴드 검사 + 시나리오 8개 실행, 상태 전이 출력, 마지막에 OK
#
# 가짜 세계 (차선 좌표)
#   X = 차선 방향 위치 [m] (0 ~ LANE_LEN), Y = 차선 중앙 기준 옆 위치 [m] (왼쪽 +), PSI = 헤딩 [rad]
#   카메라 = 로봇 위치 그대로 (카메라 장착 오프셋, 잡음, 지연 없음)

import math
import driving
from driving import DriveCommand, D0, B_D, B_PSI, to_pwm, LineCore as LineTracker      # 상태 머신만 시험. 실측 PWM 은 sim_auto.py

DT = 0.05
LANE_LEN = 3.0          # 직선 차선 길이 [m] (사각형 구역의 한 변)
W = 0.58                # 테이프 중심선 사이 폭 [m]
VIS_Y = 0.45            # |Y|가 이보다 크면 카메라에 차선이 안 보인다고 가정
FIT_MAX = 1.8           # coordinate.py가 피팅하는 최대 거리 (x_far 상한)
WRONG_Y = 0.33          # 라인 밖 이 거리에서 차선을 새로 잡으면 coordinate.py가 반대쪽 라인으로 착각함
SEE_MIN = 0.65          # 라인이 이보다 짧게 보이면 coordinate.py가 차선으로 인정하지 않음
PSI_CLIP = 10.0         # coordinate.py가 자르는 헤딩 [deg]


class FakeWorld:
    def __init__(self, x=1.0, y=W / 2 - D0, psi_deg=0.0,     # 기본: 왼쪽 라인에서 d0 위치
                 drift=(0.0, 0.0)):                          # 바퀴 편차: 움직일 때 더해지는 (vy, wz)
        self.x, self.y, self.psi = x, y, math.radians(psi_deg)
        self.drift = drift
        self._wrong = {}                # 카메라별 라인 착각 [m]
        self.lane_visible = True        # 시나리오에서 강제로 끌 수 있음

    # ---- 가짜 센서 (coordinate.py res.robot 형식 + x_far). 후방 카메라는 뒤를 보므로 y 부호가 반대 ----
    def front(self):
        return self._see("front", self.y, LANE_LEN - self.x)

    def rear(self):
        return self._see("rear", -self.y, self.x)

    def _see(self, cam, y, x_far):
        ok = self.lane_visible and abs(y) < VIS_Y and x_far > SEE_MIN
        if not ok:
            self._wrong.pop(cam, None)
            return {"ok": False, "y": None, "psi_deg": None, "lane_width": None,
                    "lane_mode": "none", "x_far": None}
        y += self._wrong.setdefault(cam, -math.copysign(W, y) if abs(y) > WRONG_Y else 0.0)
        psi_deg = max(-PSI_CLIP, min(PSI_CLIP, math.degrees(self.psi)))
        return {"ok": True, "y": y, "psi_deg": psi_deg, "lane_width": W,
                "lane_mode": "left_only", "x_far": min(FIT_MAX, x_far)}

    # ---- 로봇 좌표계 명령 → 차선 좌표계 이동 ----
    def move(self, vx, vy, wz, dt=DT):
        if vx or vy or wz:
            vy, wz = vy + self.drift[0], wz + self.drift[1]
        c, s = math.cos(self.psi), math.sin(self.psi)
        self.x += (vx * c - vy * s) * dt
        self.y += (vx * s + vy * c) * dt
        self.psi += wz * dt


def run(name, world, steps, tracker=None, guard=None, hide=None):
    """steps 프레임 동안 실행. guard(k) → (takeover, resume, (gvx, gvy)), hide(k) → 차선 숨김 여부."""
    tracker = tracker or LineTracker()
    print(f"\n== {name}")
    states, dirs, last, returned = [], [], None, False
    prev = DriveCommand()
    for k in range(steps):
        takeover, resume, gcmd = guard(k) if guard else (False, False, (0.0, 0.0))
        world.lane_visible = not (hide and hide(k))
        cmd, st = tracker.update(world.front(), world.rear(), takeover, resume, gcmd, DT)
        # 모든 시나리오 공통: HOLD 는 바로 0, 나머지는 변화율 제한 안에서만 바뀜
        if cmd is None:
            prev = DriveCommand()
        elif st.state == "HOLD":
            assert cmd == DriveCommand(), cmd
            prev = cmd
        else:
            acc = max(abs(cmd.vx - prev.vx), abs(cmd.vy - prev.vy)) / DT
            assert acc <= driving.ACC_MAX + 1e-6, (k, st.state, acc)
            assert abs(cmd.wz - prev.wz) / DT <= driving.ALPHA_MAX + 1e-6, (k, st.state)
            prev = cmd
        if cmd is None:                         # 방호 중 → 방호 명령으로 이동 (차선 좌표계로 근사)
            world.x += gcmd[0] * DT
            world.y += gcmd[1] * DT
        else:
            world.move(cmd.vx, cmd.vy, cmd.wz)
        returned |= st.returned
        if not dirs or dirs[-1] != st.direction:
            dirs.append(st.direction)
        tag = f"{st.state}/{'+' if st.direction > 0 else '-'}"
        if tag != last:
            print(f"  t={k * DT:5.2f}s  {tag:14s} x={world.x:5.2f} y={world.y:+.3f} "
                  f"psi={math.degrees(world.psi):+5.1f}°  alarm={st.alarm}")
            states.append(st.state)
            last = tag
    tracker.dirs = dirs                         # 방향 변화 기록 (시나리오 2 검사용)
    return tracker, states, returned


def y0(side):
    return side * (W / 2 - D0)


def check_deadband():
    """PWM 상수를 가짜 값으로 바꿔 놓고 바퀴별 PWM 확인 (driving.py 의 실측값과 무관)."""
    names = ("PWM_MIN", "PWM_PER_MPS_X", "PWM_PER_MPS_Y", "PWM_PER_RADPS")
    saved = {n: getattr(driving, n) for n in names}
    try:
        driving.PWM_PER_MPS_X, driving.PWM_PER_MPS_Y, driving.PWM_PER_RADPS = 400.0, 500.0, 120.0
        driving.PWM_MIN = 0                     # 미측정: mecanum.drive() 와 같은 값
        assert to_pwm(DriveCommand(vx=0.15)) == {"FL": 60, "FR": 60, "RL": 60, "RR": 60}
        driving.PWM_MIN = 50
        assert set(to_pwm(DriveCommand()).values()) == {0}      # 정지는 그대로 정지
        assert to_pwm(DriveCommand(vy=0.03)) == {"FL": -65, "FR": 65, "RL": 65, "RR": -65}
        assert to_pwm(DriveCommand(wz=0.1)) == {"FL": -62, "FR": 62, "RL": -62, "RR": 62}
        assert to_pwm(DriveCommand(vx=9))["FL"] == 255          # 상한
    finally:
        for n, v in saved.items():
            setattr(driving, n, v)
    print("== 0. 데드밴드 보정 확인")


def main():
    check_deadband()

    # 1) 헤딩·거리 오차가 둘 다 있으면: 헤딩 먼저 → 거리 → 주행
    w = FakeWorld(x=1.0, y=y0(+1) - 0.08, psi_deg=8)
    t, s, _ = run("1. 헤딩 + 거리 오차", w, 120)
    assert s[:3] == ["ALIGN_YAW", "ALIGN_LAT", "DRIVE"], s
    assert abs(w.y - y0(+1)) < 0.03 and abs(w.psi) < B_PSI * 1.5

    # 2) 차선 끝에서 방향 반전 (전진 → 후진 → 전진)
    w = FakeWorld(x=1.0, y=y0(+1))
    t, s, _ = run("2. 왕복 주행", w, 700)
    assert t.dirs[:3] == [+1, -1, +1], t.dirs
    assert 0 < w.x < LANE_LEN, w.x

    # 3) 방호 → 해제 → 따라가던 라인(왼쪽)으로 복귀
    w = FakeWorld(x=1.0, y=y0(+1))
    guard = lambda k: ((True, False, (0.05, 0.04)) if 10 <= k < 50 else
                       (True, True, (0.0, 0.0)) if k == 50 else (False, False, (0.0, 0.0)))
    t, s, ret = run("3. 방호 후 복귀 (차선 보임)", w, 160, guard=guard)
    assert "YIELD" in s and "RETURN" in s and ret, s
    assert abs(w.y - y0(+1)) < 0.03

    # 4) 방호로 왼쪽 라인 밖까지 나감 → 되돌아가며 찾기 → 라인을 착각한 측정값을 바로잡고 왼쪽 라인으로 복귀
    w = FakeWorld(x=1.0, y=y0(+1))
    guard = lambda k: ((True, False, (0.0, 0.2)) if k < 40 else (False, False, (0.0, 0.0)))
    t, s, ret = run("4. 방호 후 복귀 (차선 안 보임)", w, 260, guard=guard)
    assert ret and t.side == +1 and abs(w.y - y0(+1)) < 0.03, (s, t.side, w.y)

    # 5) 주행 중 잠깐 차선 소실 → HOLD → 다시 주행
    w = FakeWorld(x=1.0, y=y0(+1))
    t, s, _ = run("5. 차선 소실", w, 60, hide=lambda k: 20 <= k < 30)
    assert s == ["DRIVE", "HOLD", "DRIVE"], s

    # 6) 방호 후 차선을 끝내 못 찾음 → 방호 횡이동만큼만 되돌아가고 정지 + alarm
    w = FakeWorld(x=1.0, y=y0(+1))
    guard = lambda k: ((True, False, (0.0, -0.2)) if k < 60 else (False, False, (0.0, 0.0)))
    t, s, ret = run("6. 복귀 실패", w, 320, guard=guard, hide=lambda k: True)
    assert s == ["YIELD", "RETURN", "HOLD"] and t.alarm and not ret, s
    assert abs(w.y - y0(+1)) < 0.02, w.y

    # 7) 바퀴 편차로 계속 쏠려도 멈추지 않고(ALIGN 없이) 왕복
    w = FakeWorld(x=1.0, y=y0(+1), drift=(-0.01, 0.02))
    t, s, _ = run("7. 쏠림이 있는 왕복", w, 700)
    assert set(s) == {"DRIVE"} and t.dirs[:3] == [+1, -1, +1], (s, t.dirs)
    assert abs(w.y - y0(+1)) < 0.003 and abs(w.psi) < math.radians(0.3)     # 적분항이 남는 오차를 없앰

    # 8) 쏠림이 크고 비켜서 출발해도 보정 상태에 갇히지 않음 (P 제어만으로는 못 빠져나옴)
    w = FakeWorld(x=1.0, y=y0(+1) - 0.06, psi_deg=6, drift=(-0.04, 0.10))
    t, s, _ = run("8. 큰 쏠림에서 보정", w, 180)
    assert t.state == "DRIVE" and len(s) <= 4, s
    assert abs(w.y - y0(+1)) < B_D and abs(w.psi) < B_PSI, (w.y, w.psi)

    print("\nOK")


if __name__ == "__main__":
    main()
