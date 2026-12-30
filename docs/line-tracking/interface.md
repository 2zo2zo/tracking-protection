# 라인 추적(모드 2) 인터페이스

작성: 2026-12-22 / 라인 추적 담당 / 대상 코드: `auto/driving/driving.py` (시험: `auto/driving/fake_input.py`, `sim_robot.py`, `sim_cone.py`)
요청 사항은 [requests.md](requests.md)에 따로 정리.

## 1. 역할 범위

모드 2(자율주행하다 따라가서 끼어드는 모드)에서 **방호 중이 아닐 때의 주행**을 맡는다.

| 하는 일 | 하지 않는 일 |
|---|---|
| 한쪽 라인을 따라 종방향 왕복 주행 (회전 없이 전진, 차선 끝에서 후진) | 차선 인식, y·ψ 계산 — 좌표 전처리 |
| 헤딩 오차 보정, 라인 거리 d₀ 보정 | 위험 판단, 방호 이동 — 측면 방호 |
| 차선을 놓치면 정지 | 작업자 인식·추적 — 인식·추적 |
| 라바콘을 만나면 라인 안쪽으로 돌아서 지나가기 | 사람·차량 회피 |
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

- 진행 방향의 카메라를 쓴다. **전진은 전방(`front`), 후진은 후방(`rear`)** 카메라로 거리·헤딩·차선 끝을 판단한다.
- 차선 끝 가까이에서 진행 방향 카메라가 라인을 놓치면(끝까지 약 0.65 m), **거리·헤딩은 반대쪽 카메라**로 잰다. 그래서 두 카메라 결과를 모두 넣어야 한다. 반대쪽이 `None`이면 라인을 놓친 곳에서 바로 방향을 바꾼다.
- 후방 카메라는 뒤를 보므로 좌우(`y`) 부호가 반대이고 헤딩 부호는 같다. `driving.py`의 `from_rear()`가 변환하므로 좌표 전처리 출력을 그대로 넘긴다.
- 후진에 후방 카메라를 쓰는 이유: 방향을 바꾼 직후 전방에는 라인이 짧게만 남아 측정이 불안정하고, 후방에는 길게 보인다.

## 3. 입력

| 인자 | 보내는 쪽 | 형식 | 비고 |
|---|---|---|---|
| `front` | 좌표 전처리 (전방 카메라) | `dict`: `ok`, `y`, `psi_deg`, `lane_width`, `lane_mode`, `x_far` | `process(frame, None).robot`. 전진할 때 사용. **`x_far`는 추가 요청 항목** |
| `rear` | 좌표 전처리 (후방 카메라) | `front`와 같은 형식 | 후진할 때 사용. 후방 카메라용 보정 파일 필요. 차선 끝 가까이에서는 반대쪽 카메라도 쓰므로 `front`, `rear`를 모두 넣을 것 |
| `front["cone"]`, `rear["cone"]` | YOLO + `cone.py` | `{"dist", "dy"}` 또는 `None` | 라바콘 회피용, 없어도 됨. `dist`: 카메라에서 라바콘까지 [m], 너무 가까워 못 재면 `None`. `dy`: 로봇 기준 옆 거리 [m], 카메라가 보는 쪽에서 왼쪽 + (후방은 `driving.py`가 뒤집음). 못 봤거나 YOLO를 돌리지 않은 프레임은 `"cone": None` |
| `takeover` | 측면 방호 | `bool` | 방호가 제어권을 가짐 (`CutinResult.mode != 0`) |
| `resume` | 측면 방호 | `bool` | 방호 해제, 복귀 요청 (`mode == 3`) |
| `guard_cmd` | 측면 방호 | `(vx, vy)` [m/s] | 방호 중 매 프레임 명령. 횡성분을 적분해 둠 |
| `dt` | 통합 (메인 루프) | `float` [s] | 직전 호출과의 시간 차 |
| 생성자 인자 | 통합 | `follow_side`, `d0`, `speed` | 기본 +1, 0.15 m, 0.15 m/s |

## 4. 출력

| 이름 | 받는 쪽 | 형식 | 비고 |
|---|---|---|---|
| `DriveCommand` | 통합 → 모터 | `vx`, `vy`, `wz` | **방호 중(YIELD)에는 `None`** → 방호 명령을 모터로 |
| `DriveStatus` | 통합 | `state`, `direction`, `returned`, `lane_ok`, `alarm` | `returned`: RETURN → DRIVE 때 한 번 True. `alarm`: 복귀 실패, 또는 라바콘을 비킬 자리가 없어 정지 |

모터 구동은 교수님 자료 `raspbot_setup/files/examples/mecanum.py`의 `bot.Ctrl_Muto(바퀴, PWM)`를 쓴다. `to_pwm(cmd)`가 바퀴별 PWM(−255~255)을 돌려준다. 역기구학 식은 같은 파일의 `drive()`와 같고, `LineTracker`의 명령에는 실차에서 정한 바퀴 PWM(`cmd.pwm`)이 들어 있어 그대로 돌려준다. `vx, vy, wz`로 직접 만든 명령만 `PWM_MIN`과 속도 계수로 계산한다.

## 5. 상태 머신

우선순위: **방호(takeover)** > **복귀(RETURN)** > **차선 소실(HOLD)** > **라바콘 회피(AVOID, PASS)** > 헤딩 보정 > 거리 보정 > 주행

```
                 |ψ| > A_PSI                    |e| > A_D
   ┌──────────▶ ALIGN_YAW ──(|ψ| < B_PSI)──▶ ALIGN_LAT ──(|e| < B_D)──┐
   │                                                                   ▼
 DRIVE ◀──────────────────────────────────────────────────────────── DRIVE
   │   차선 끝까지 END_STOP 남음 → direction 반전
   ├──(차선 소실)──▶ HOLD ──(차선 보임)──▶ DRIVE
   └──(takeover)──▶ YIELD ──(resume 또는 takeover 꺼짐)──▶ RETURN ──(정렬 완료)──▶ DRIVE
                                                            └──(되돌아가도 차선 없음)──▶ HOLD (alarm)
```

| 상태 | 명령 (vx, vy, wz) | 다음 상태 조건 |
|---|---|---|
| `DRIVE` | (direction · speed, PI(e), PI(−ψ)) | \|ψ\| > A_PSI → ALIGN_YAW · \|e\| > A_D → ALIGN_LAT · 차선 끝 → direction 반전 |
| `ALIGN_YAW` | (0, 0, PI(−ψ)) | \|ψ\| < B_PSI → 거리도 벗어났으면 ALIGN_LAT, 아니면 DRIVE |
| `ALIGN_LAT` | (0, PI(e), PI(−ψ)) | \|e\| < B_D → DRIVE · \|ψ\| > A_PSI → ALIGN_YAW |
| `AVOID` | (0, PI(e), PI(−ψ)), e는 비킬 위치까지 | \|e\| < B_D 그리고 \|ψ\| < B_PSI → PASS |
| `PASS` | DRIVE와 같음, e는 비킬 위치까지 | 다 지나감 → ALIGN_LAT → DRIVE · 크게 벗어남 → AVOID · 차선 끝 → direction 반전 |
| `HOLD` | (0, 0, 0) | 차선 보임 → DRIVE (피하던 중이면 AVOID나 PASS). 비킬 자리가 없어 멈췄으면 라바콘이 `BLOCK_SEC` 동안 안 보일 때 |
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

### LineTracker: 실차에서 고친 것 (2026-12-29)

상태 머신은 `LineCore`이고, AUTO가 쓰는 `LineTracker`는 여기에 아래를 더한 것이다. `update()`와 `to_pwm()`을 부르는 방법은 같다.

| 문제 (실차) | 고친 방법 |
|---|---|
| 느린 회전·횡이동에서 바퀴가 안 돎 | 고정 PWM으로 짧게 움직이고 쉬기를 반복. 기다리지 않고 프레임 단위로 켜고 꺼서 방호가 늦어지지 않음 |
| 전진은 오른쪽, 후진은 왼쪽으로 비스듬히 감 | 달리면서 방향별로 몸을 몇 도 틀어 상쇄 (`LEAN_MAX`까지) |
| 라바콘에 라인이 가려 멈춤 | 움직인 양으로 옆 위치를 계산해 이어 감 (`GONE_X`, `GONE_Y`까지). 카메라가 끊긴 것이면 정지 |
| 가려져 짧게 보인 라인을 차선 끝으로 착각 | 라바콘 너머가 안 보이는 것은 끝으로 보지 않음 |
| 후진할 때 라바콘을 못 봄 | 전진하며 3번 이상 본 라바콘의 위치를 기억해 비켜 감 |

앞뒤 위치는 보낸 PWM과 속도표로 어림한다 (엔코더 없음). 앞쪽 차선 끝에 올 때마다 다시 맞춘다.

### AVOID, PASS: 라바콘 회피

1. 로봇이 지나갈 길(라바콘까지 옆 거리 약 15.5 cm 이내)에 있는 라바콘이 `AVOID_DIST` 안에 들어오면 전진을 끊고 라인 안쪽(왼쪽 라인이면 오른쪽)으로 비킨다. `dist`가 `None`이면 바로 비킨다. DRIVE, ALIGN 어느 상태에서든 시작한다
2. 비킬 위치 = 라바콘 중심에서 `ROBOT_HALF_W + CONE_HALF + CONE_GAP`(약 17 cm). 반대쪽 라인을 넘어야 하면 비키지 않고 HOLD + alarm
3. 라바콘의 앞뒤 위치는 전진 명령을 적분해 계산하고, 카메라에 보이면 고친다. 로봇 뒤끝이 라바콘을 지나 `PASS_EXTRA`만큼 더 가면 끝
4. 지나가는 중이나 직후에 차선 끝에서 방향이 바뀌면, 라바콘이 카메라 사각지대의 가장 먼 끝에 있다고 보고 다시 지나간다
5. 방호가 끼어들면 YIELD → RETURN. 로봇이 아직 라바콘 안쪽 옆에 있으면 비킨 위치로 복귀해 이어서 지나간다. **방호로 라바콘 바깥쪽에 가 있었으면 복귀하며 부딪힐 수 있다**

## 6. Python 인터페이스

```python
from driving import LineTracker, to_pwm
from mecanum import bot, MOTOR

tracker = LineTracker(follow_side=+1, d0=0.15)
# 라바콘 회피를 쓸 때 (진행 방향 카메라만. 후진이면 rear 에 같은 방법으로)
# front = {**res.robot, "cone": find_cone(detect(frame), proc.H, res.lane, frame.shape, proc.img_size)}
cmd, status = tracker.update(front, rear, takeover, resume, guard_cmd, dt)
if cmd is not None:
    for wheel, v in to_pwm(cmd).items():
        bot.Ctrl_Muto(MOTOR[wheel], v)

@dataclass
class DriveCommand: vx: float = 0.0; vy: float = 0.0; wz: float = 0.0; pwm: dict = None
@dataclass
class DriveStatus:  state: str; direction: int; returned: bool; lane_ok: bool; alarm: bool
```

## 7. 상수 (driving.py 상단, 실차 시험으로 조정)

| 이름 | 값 | 의미 |
|---|---|---|
| `FOLLOW_SIDE` | +1 | 기본으로 따라갈 라인 (왼쪽) |
| `D0` | 0.15 m | 라인(테이프 중심선)과의 목표 간격 |
| `SPEED` | 0.2166 m/s | 종방향 속도 = 전진 PWM 10의 속도 |
| `A_D` / `B_D` | 0.045 / 0.01 m | 거리 보정 시작 / 끝. 라바콘을 피하는 동안의 시작은 `A_D_CONE` 0.03 m |
| `A_PSI` / `B_PSI` | 7° / 3.5° | 헤딩 보정 시작 / 끝. 화면이 느리면 끝 기준을 더 넓힘 |
| `K_Y` / `K_PSI` | 1.5 / 2.0 [1/s] | 횡·요 P 게인 |
| `KI_Y` / `KI_PSI` | 0.4 / 0.8 [1/s²] | 횡·요 I 게인 |
| `I_Y_MAX` / `I_PSI_MAX` | 0.06 m/s / 0.2 rad/s | 적분항 상한 (없앨 수 있는 쏠림의 최대 크기) |
| `V_LAT_MAX` / `WZ_MAX` | 0.15 m/s / 0.8 rad/s | 횡이동·회전 최대 |
| `ACC_MAX` / `ALPHA_MAX` | 0.5 m/s² / 2.0 rad/s² | 명령 변화율 제한 (vx·vy / wz) |
| `X_END` / `END_FRAMES` | 0.80 m / 5 | 라인이 이보다 짧게 5프레임 보이면 차선 끝까지 남은 거리를 세기 시작. 좌표 전처리가 차선으로 인정하는 최소 길이(약 0.65 m)보다 커야 함 |
| `END_STOP` | 0.30 m | 카메라에서 차선 끝까지 이만큼 남으면 방향 반전. 엔코더가 없어 여유를 둔 값, 실차에서 확인 후 줄일 것 |
| `X_LEARN` / `X_SKIP` | 1.5 / 0.10 m | 라인이 `X_LEARN`보다 짧게 보이면, 줄어드는 양으로 실제 속도를 배움. 방향을 바꾼 뒤 `X_SKIP`만큼은 제외 |
| `LOST_SEC` | 0.15 s | 차선을 이 시간까지 놓친 것은 직전 명령을 유지하고, 넘으면 HOLD |
| `V_SEARCH` | 0.05 m/s | 복귀 중 차선 찾기 횡속도 |
| `LANE_WIDTH` | 0.58 m | `lane_width`가 없을 때 (coordinate.LANE_WIDTH) |
| `AVOID_DIST` | 0.30 m | 카메라에서 라바콘까지 이 거리 안이면 회피 시작 |
| `CONE_GAP` | 0.03 m | 지나갈 때 로봇과 라바콘 사이 틈 |
| `CONE_HALF` | 0.057 m | 라바콘 반폭 (바닥판 8×8 cm의 대각선 절반) |
| `ROBOT_HALF_W` / `ROBOT_HALF_L` | 0.083 / 0.105 m | 로봇 폭 / 길이의 절반 |
| `PATH_MARGIN` / `LINE_GAP` | 0.015 / 0.02 m | 지나갈 길의 여유 / 반대쪽 라인과 남길 틈 |
| `PASS_EXTRA` / `PASS_BACK` | −0.02 / 0.07 m | 다 지나갔다고 보기 전에 더 가는 거리 (전진 / 후진). 음수는 라바콘 대각선 반폭으로 셈하므로 가능 |
| `BLOCK_SEC` | 1.0 s | 비킬 자리가 없어 멈춘 뒤 라바콘이 이 시간 동안 안 보이면 다시 주행 |
| `PWM_X` / `PWM_BACK` / `PWM_Y` / `PWM_W` | 10 / 16 / 12 / 40 | `LineTracker`가 쓰는 전진 / 후진 / 횡이동 / 제자리 회전 PWM (실차에서 정함) |
| `CAM_DELAY` / `MOTOR_LAG` | 0.15 / 0.08 s (가정) | 화면이 늦는 시간 / 바퀴 속도가 따라오는 시간. 라바콘 위치를 기억할 때 씀 |
| `PWM_MIN` | 0 | (직접 만든 명령에만) 바퀴가 돌기 시작하는 최소 PWM. 0이면 보정 안 함. `test_pwm.py`로 측정 |
| `PWM_PER_MPS_X` / `PWM_PER_MPS_Y` / `PWM_PER_RADPS` | 400 / 400 / 16 (임시) | 전진 / 횡이동 / 회전 속도당 `PWM_MIN` 위로 더할 PWM. `test_speed.py`로 측정 |
