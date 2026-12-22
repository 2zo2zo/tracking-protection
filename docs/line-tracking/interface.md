# 라인 추적(모드 2) 인터페이스

작성: 2026-12-22 / 라인 추적 담당 / 대상 코드: `auto/driving/driving.py` (시험: `auto/driving/fake_input.py`, `sim_robot.py`)
요청 사항은 [requests.md](requests.md)에 따로 정리.

## 1. 역할 범위

모드 2(자율주행하다 따라가서 끼어드는 모드)에서 **방호 중이 아닐 때의 주행**을 맡는다.

| 하는 일 | 하지 않는 일 |
|---|---|
| 한쪽 라인을 따라 종방향 왕복 주행 (회전 없이 전진, 차선 끝에서 후진) | 차선 인식, y·ψ 계산 — 좌표 전처리 |
| 헤딩 오차 보정, 라인 거리 d₀ 보정 | 위험 판단, 방호 이동 — 측면 방호 |
| 차선을 놓치면 정지 | 작업자 인식·추적 — 인식·추적 |
| 방호에 제어권 넘기기, 방호 해제 후 주행 위치로 복귀 | 모드 전환, 모터 최종 구동 — 통합 |

## 2. 좌표와 오차 (coordinate.py 규약)

| 기호 | 의미 | 부호 / 식 |
|---|---|---|
| `y` | 차선 중앙에서 로봇까지 옆 거리 [m] | 왼쪽 + |
| `ψ` | 헤딩 오차 (차선 대비 로봇 방향) | 왼쪽(반시계) +. 입력은 `psi_deg`, 좌표 전처리가 ±10°로 자름 |
| `side` | 따라갈 라인 | +1 왼쪽 라인 (기본), −1 오른쪽 라인 |
| `y₀` | 목표 옆 위치 | `side · (W/2 − d₀)`. 왼쪽 라인, d₀ = 0.15 m, W = 0.58 m이면 +0.14 m |
| `x_far` | 라인이 보이는 가장 먼 점까지 종거리 [m]. 각 카메라가 보는 방향으로 잼 | 차선 끝 판단용 |
| `vx, vy, wz` | 로봇 좌표계 명령 [m/s, m/s, rad/s] | 정면 +, 왼쪽 +, 반시계 + |

- 진행 방향의 카메라 하나만 쓴다. **전진은 전방(`front`), 후진은 후방(`rear`)** 카메라로 거리·헤딩·차선 끝을 모두 판단한다.
- 후방 카메라는 뒤를 보므로 좌우(`y`) 부호가 반대이고 헤딩 부호는 같다. `driving.py`의 `from_rear()`가 변환하므로 좌표 전처리 출력을 그대로 넘긴다.
- 후진에 후방 카메라를 쓰는 이유: 방향을 바꾼 직후 전방에는 라인이 짧게만 남아 측정이 불안정하고, 후방에는 길게 보인다.

## 3. 입력

| 인자 | 보내는 쪽 | 형식 | 비고 |
|---|---|---|---|
| `front` | 좌표 전처리 (전방 카메라) | `dict`: `ok`, `y`, `psi_deg`, `lane_width`, `lane_mode`, `x_far` | `process(frame, None).robot`. 전진할 때 사용. **`x_far`는 추가 요청 항목** |
| `rear` | 좌표 전처리 (후방 카메라) | `front`와 같은 형식 | 후진할 때 사용. 후방 카메라용 보정 파일 필요. 안 쓰는 쪽 카메라는 처리하지 않고 `None`을 넣어도 됨 |
| `takeover` | 측면 방호 | `bool` | 방호가 제어권을 가짐 (`CutinResult.mode != 0`) |
| `resume` | 측면 방호 | `bool` | 방호 해제, 복귀 요청 (`mode == 3`) |
| `guard_cmd` | 측면 방호 | `(vx, vy)` [m/s] | 방호 중 매 프레임 명령. 횡성분을 적분해 둠 |
| `dt` | 통합 (메인 루프) | `float` [s] | 직전 호출과의 시간 차 |
| 생성자 인자 | 통합 | `follow_side`, `d0`, `speed` | 기본 +1, 0.15 m, 0.15 m/s |

## 4. 출력

| 이름 | 받는 쪽 | 형식 | 비고 |
|---|---|---|---|
| `DriveCommand` | 통합 → 모터 | `vx`, `vy`, `wz` | **방호 중(YIELD)에는 `None`** → 방호 명령을 모터로 |
| `DriveStatus` | 통합 | `state`, `direction`, `returned`, `lane_ok`, `alarm` | `returned`: RETURN → DRIVE 때 한 번 True. `alarm`: 복귀 실패로 정지 |

모터 구동은 교수님 자료 `raspbot_setup/files/examples/mecanum.py`의 `bot.Ctrl_Muto(바퀴, PWM)`를 쓴다. `to_pwm(cmd)`가 바퀴별 PWM(−255~255)을 돌려준다. 역기구학 식은 같은 파일의 `drive()`와 같고, 데드밴드 보정(`PWM_MIN`)을 바퀴마다 넣기 위해 `drive()` 대신 쓴다.

## 5. 상태 머신

우선순위: **방호(takeover)** > **복귀(RETURN)** > **차선 소실(HOLD)** > 헤딩 보정 > 거리 보정 > 주행

```
                 |ψ| > A_PSI                    |e| > A_D
   ┌──────────▶ ALIGN_YAW ──(|ψ| < B_PSI)──▶ ALIGN_LAT ──(|e| < B_D)──┐
   │                                                                   ▼
 DRIVE ◀──────────────────────────────────────────────────────────── DRIVE
   │   차선 끝(x_far < X_END, 5프레임) → direction 반전
   ├──(차선 소실)──▶ HOLD ──(차선 보임)──▶ DRIVE
   └──(takeover)──▶ YIELD ──(resume 또는 takeover 꺼짐)──▶ RETURN ──(정렬 완료)──▶ DRIVE
                                                            └──(되돌아가도 차선 없음)──▶ HOLD (alarm)
```

| 상태 | 명령 (vx, vy, wz) | 다음 상태 조건 |
|---|---|---|
| `DRIVE` | (direction · speed, PI(e), PI(−ψ)) | \|ψ\| > A_PSI → ALIGN_YAW · \|e\| > A_D → ALIGN_LAT · 차선 끝 → direction 반전 |
| `ALIGN_YAW` | (0, 0, PI(−ψ)) | \|ψ\| < B_PSI → 거리도 벗어났으면 ALIGN_LAT, 아니면 DRIVE |
| `ALIGN_LAT` | (0, PI(e), PI(−ψ)) | \|e\| < B_D → DRIVE · \|ψ\| > A_PSI → ALIGN_YAW |
| `HOLD` | (0, 0, 0) | 차선 보임 → DRIVE |
| `YIELD` | `None` | resume 또는 takeover 꺼짐 → RETURN |
| `RETURN` | 아래 식 | \|e\| < B_D 그리고 \|ψ\| < B_PSI → DRIVE (returned) · 되돌아가도 차선 없음 → HOLD (alarm) |

`e = y₀ − y`. 작은 오차(|e| ≤ A_D, |ψ| ≤ A_PSI)는 `DRIVE`에서 달리면서 고치고, 그보다 크면 멈춰서 고친다. 멈춰서 고칠 때 시작 조건은 큰 값 A, 끝 조건은 작은 값 B로 나눠 경계에서 상태가 떨리지 않게 한다.
헤딩을 먼저 맞추는 이유: 틀어진 채로 vy를 주면 비스듬히 움직이고, 회전하면 카메라 위치가 옆으로 움직여 맞춰 둔 거리가 다시 틀어진다.

표의 명령은 **목표값**이다. 실제 출력은 변화율 제한(`ACC_MAX`, `ALPHA_MAX`)을 거쳐 조금씩 따라가므로, 상태가 바뀐 직후 0.3초 정도는 이전 명령이 줄어들며 섞인다. 차선을 `LOST_SEC`보다 짧게 놓치면 직전 명령을 유지한다. `HOLD`는 안전 정지라 제한 없이 바로 0이고, `YIELD`에서 돌아오면 0부터 다시 올린다.

### PI 제어

```
PI(e)  = K_Y·e   + ∫ KI_Y·e dt          (적분항 ±I_Y_MAX, 합 ±V_LAT_MAX)
PI(−ψ) = −K_PSI·ψ − ∫ KI_PSI·ψ dt       (적분항 ±I_PSI_MAX, 합 ±WZ_MAX)
```

- 적분항은 바퀴 편차처럼 계속 한쪽으로 미는 쏠림을 상쇄한다. P만 쓰면 오차가 남고, 쏠림이 크면 ALIGN 상태에서 못 빠져나온다.
- `DRIVE`의 적분항은 전진·후진별로 기억하고, 나머지 상태는 들어갈 때마다 0부터 쌓는다. P 출력이 이미 상한이면 쌓지 않는다.
- `ALIGN_LAT`에서도 wz로 헤딩을 유지한다. 옆으로 가는 동안 헤딩이 틀어지면 `ALIGN_YAW`와 계속 오가기 때문이다.

### RETURN: 주행 위치로 복귀

1. YIELD 동안 방호 명령 횡속도를 적분: `Δy_guard += guard_vy · dt`
2. 차선이 보이면 **따라가던 라인**의 d₀ 위치로, 라인의 수직 방향(최단 거리)으로 이동한다. 다른 쪽 라인으로 갈아타지 않는다
   ```
   v_lat = PI(e)
   vx = −v_lat · sin ψ,  vy = v_lat · cos ψ,  wz = PI(−ψ)     # 라인 법선 방향 + 요 정렬
   ```
3. 차선이 안 보이면 `vy = −sign(Δy_guard) · V_SEARCH`로 되돌아가다가 보이면 2번으로
4. |Δy_guard|만큼 다 되돌아가도 안 보이면 HOLD + alarm

왼쪽 라인을 따라가는 로봇은 왼쪽 안전선 밖을 방호한다. 바깥에서는 라인이 하나만 보여, 차선을 놓쳤다 다시 잡으면 `coordinate.py`가 왼쪽 라인을 오른쪽으로 착각하고 `y`가 차선 폭만큼 틀린다. `_fix_side()`가 움직인 양으로 추정한 위치와 비교해 바로잡는다 (`lane_mode`가 `both`이면 측정값을 그대로 믿음).

명령값 적분이라 바퀴 슬립만큼 오차가 있다. 차선이 보이는 순간 카메라 기준으로 넘어간다.

## 6. Python 인터페이스

```python
from driving import LineTracker, to_pwm
from mecanum import bot, MOTOR

tracker = LineTracker(follow_side=+1, d0=0.15, speed=0.15)
cmd, status = tracker.update(front, rear, takeover, resume, guard_cmd, dt)
if cmd is not None:
    for wheel, v in to_pwm(cmd).items():
        bot.Ctrl_Muto(MOTOR[wheel], v)

@dataclass
class DriveCommand: vx: float = 0.0; vy: float = 0.0; wz: float = 0.0
@dataclass
class DriveStatus:  state: str; direction: int; returned: bool; lane_ok: bool; alarm: bool
```

## 7. 상수 (driving.py 상단, 실차 시험으로 조정)

| 이름 | 값 | 의미 |
|---|---|---|
| `FOLLOW_SIDE` | +1 | 기본으로 따라갈 라인 (왼쪽) |
| `D0` | 0.15 m | 라인(테이프 중심선)과의 목표 간격 |
| `SPEED` | 0.15 m/s | 종방향 속도 |
| `A_D` / `B_D` | 0.03 / 0.01 m | 거리 보정 시작 / 끝 |
| `A_PSI` / `B_PSI` | 5° / 2° | 헤딩 보정 시작 / 끝 |
| `K_Y` / `K_PSI` | 1.5 / 2.0 [1/s] | 횡·요 P 게인 |
| `KI_Y` / `KI_PSI` | 0.4 / 0.8 [1/s²] | 횡·요 I 게인 |
| `I_Y_MAX` / `I_PSI_MAX` | 0.06 m/s / 0.2 rad/s | 적분항 상한 (없앨 수 있는 쏠림의 최대 크기) |
| `V_LAT_MAX` / `WZ_MAX` | 0.15 m/s / 0.8 rad/s | 횡이동·회전 최대 |
| `ACC_MAX` / `ALPHA_MAX` | 0.5 m/s² / 2.0 rad/s² | 명령 변화율 제한 (vx·vy / wz) |
| `X_END` / `END_FRAMES` | 0.80 m / 5 | 차선 끝 판단. 좌표 전처리가 차선으로 인정하는 최소 길이(약 0.65 m)보다 커야 함 |
| `LOST_SEC` | 0.15 s | 차선을 이 시간까지 놓친 것은 직전 명령을 유지하고, 넘으면 HOLD |
| `V_SEARCH` | 0.05 m/s | 복귀 중 차선 찾기 횡속도 |
| `LANE_WIDTH` | 0.58 m | `lane_width`가 없을 때 (coordinate.LANE_WIDTH) |
| `PWM_MIN` | 0 (미측정) | 바퀴가 돌기 시작하는 최소 PWM. 0이면 보정 안 함. `test_pwm.py`로 측정 |
| `PWM_PER_MPS_X` / `PWM_PER_MPS_Y` / `PWM_PER_RADPS` | 400 / 400 / 120 (임시) | 전진 / 횡이동 / 회전 속도당 `PWM_MIN` 위로 더할 PWM. `test_speed.py`로 측정 |
