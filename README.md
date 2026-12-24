# tracking-protection
2조 프로젝트

# 라인 추적 (모드 2) — `feat/line-tracking`

- 작업자 방호 로봇의 평상시 차선 추종 자율주행 기능
- 기능 구조와 1~4단계 개발 과정 정리

## 목차

1. [역할 개요](#1-역할-개요)
2. [아키텍처](#2-아키텍처)
3. [상태 머신](#3-상태-머신)
4. [다른 역할에서 받는 메시지](#4-다른-역할에서-받는-메시지)
5. [다른 역할로 보내는 메시지](#5-다른-역할로-보내는-메시지)
6. [기능 소개](#6-기능-소개)
7. [개발 과정: 기능 개발부터 4단계까지](#7-개발-과정-기능-개발부터-4단계까지)
8. [실행 방법](#8-실행-방법)
9. [현재 상태와 남은 일](#9-현재-상태와-남은-일)

## 1. 역할 개요

- 담당: 모드 2(자율주행하다 따라가서 끼어드는 모드)에서 **방호 중이 아닐 때의 주행**

| 하는 일 | 하지 않는 일 (맡은 역할) |
|---|---|
| 한쪽 라인을 따라 앞뒤로 왕복 주행 | 차선 인식, 거리·헤딩 계산 (좌표 전처리) |
| 라인과의 간격 15 cm, 차선과 평행 유지 | 위험 판단, 방호 이동 (측면 방호) |
| 차선을 놓치면 정지 | 작업자 인식·추적 (인식·추적) |
| 방호에 제어권을 넘기고, 끝나면 주행 위치로 복귀 | 모드 전환, 모터 최종 구동 (통합) |

## 2. 아키텍처

- ROS 미사용. 메인 루프가 매 프레임 각 모듈을 순서대로 호출
- 라인 추적 진입점: `LineTracker.update()` 하나

```mermaid
flowchart LR
  CF[전방 카메라] --> CO[좌표 전처리]
  CR[후방 카메라] --> CO
  CO -- "front, rear" --> LT
  GU[측면 방호] -- "takeover, resume, guard_cmd" --> LT
  subgraph LT[라인 추적 driving.py]
    direction TB
    SM[상태 머신] --> PI[PI 제어] --> RA[명령 변화율 제한]
  end
  LT -- "DriveCommand, DriveStatus" --> MA[통합 메인 루프]
  GU -- "방호 명령" --> MA
  MA --> PW["to_pwm: 바퀴별 PWM, 데드밴드 보정"] --> MO[메카넘 바퀴 4개]
```

| 파일 | 내용 |
|---|---|
| [auto/driving/driving.py](auto/driving/driving.py) | **기능 전체.** 하드웨어 import 없음, PC에서도 실행 가능 |
| [auto/driving/fake_input.py](auto/driving/fake_input.py) | 이상적인 가짜 로봇으로 상태 머신 시험 (시나리오 8개) |
| [auto/driving/sim_robot.py](auto/driving/sim_robot.py) | 데드밴드·지연·잡음이 있는 가짜 로봇으로 제어 시험 (4단계) |
| [auto/driving/cone.py](auto/driving/cone.py) | YOLO 라바콘 박스 → 거리와 옆 위치 |
| [auto/driving/sim_cone.py](auto/driving/sim_cone.py) | 라바콘 회피 시험 (시나리오 9개, 무작위 로봇 100대) |
| [auto/driving/test_pwm.py](auto/driving/test_pwm.py), [test_speed.py](auto/driving/test_speed.py) | 실차에서 모터 상수 측정 |
| [auto/driving/test_gain.py](auto/driving/test_gain.py) | 실차에서 부호 확인, 주행 기록, 게인 조정 (5단계) |
| [docs/line-tracking/demo/demo.html](docs/line-tracking/demo/demo.html) | 3D 시각화. `driving.py`를 돌린 기록을 재생 (`make_demo.py`로 생성, 3D 모델은 블렌더 `make_models.py`) |
| [docs/line-tracking/](docs/line-tracking/) | 인터페이스 상세, 다른 역할에 요청할 것, 측정 방법 |

## 3. 상태 머신

```mermaid
stateDiagram-v2
  [*] --> DRIVE
  DRIVE --> DRIVE: 차선 끝이면 방향 반전
  DRIVE --> ALIGN_YAW: 헤딩 오차 5도 초과
  DRIVE --> ALIGN_LAT: 거리 오차 3cm 초과
  ALIGN_YAW --> ALIGN_LAT: 헤딩 2도 이내, 거리는 3cm 초과
  ALIGN_YAW --> DRIVE: 헤딩 2도 이내
  ALIGN_LAT --> ALIGN_YAW: 헤딩 오차 5도 초과
  ALIGN_LAT --> DRIVE: 거리 1cm 이내
  DRIVE --> AVOID: 라바콘 40cm 이내
  AVOID --> PASS: 라인 안쪽으로 비킴
  PASS --> ALIGN_LAT: 다 지나감
  AVOID --> HOLD: 비킬 자리 없음, 경고
  DRIVE --> HOLD: 차선 놓침 0.15초 초과
  HOLD --> DRIVE: 차선 다시 보임
  DRIVE --> YIELD: 방호 시작
  YIELD --> RETURN: 방호 해제
  RETURN --> DRIVE: 거리와 헤딩 정렬 완료
  RETURN --> HOLD: 되돌아가도 차선 없음, 경고
```

- `YIELD`: 모든 상태에서 진입 가능
- `HOLD`: 보정 상태(`ALIGN_YAW`, `ALIGN_LAT`)에서도 진입 가능

| 상태 | 하는 일 | 명령 (vx, vy, wz) |
|---|---|---|
| `DRIVE` | 전진·후진하며 작은 오차 보정 | (±속도, 거리 PI, 헤딩 PI) |
| `ALIGN_YAW` | 정지 후 헤딩 보정 | (0, 0, 헤딩 PI) |
| `ALIGN_LAT` | 정지 후 라인과의 간격 보정 | (0, 거리 PI, 헤딩 PI) |
| `AVOID` | 전진을 끊고 라바콘 옆으로 비킴 | (0, 거리 PI, 헤딩 PI) |
| `PASS` | 비킨 간격으로 라바콘을 지나감 | (±속도, 거리 PI, 헤딩 PI) |
| `HOLD` | 차선 소실, 또는 비킬 자리가 없어 정지 | (0, 0, 0) |
| `YIELD` | 방호 중. 모터 제어권을 측면 방호에 양보 | `None` |
| `RETURN` | 따라가던 라인의 주행 위치로 복귀 | 라인 수직 방향 이동 + 헤딩 PI |

- 우선순위: 방호 > 복귀 > 차선 놓침 > 라바콘 회피 > 헤딩 보정 > 거리 보정 > 주행
- 보정 순서: 헤딩 먼저, 거리 나중 (틀어진 채 횡이동하면 비스듬히 이동)
- 보정 시작값(3 cm, 5°)과 종료값(1 cm, 2°) 분리 → 경계에서 상태 떨림 방지

## 4. 다른 역할에서 받는 메시지

- 전달 방식: `update(front, rear, takeover, resume, guard_cmd, dt)`의 인자
- 부호: y는 차선 중앙 기준 왼쪽 +, 헤딩은 반시계 +

| 메시지 | 보내는 역할 | 형식 | 쓰는 곳 |
|---|---|---|---|
| `front` | 좌표 전처리 (전방 카메라) | dict: `ok`, `y` [m], `psi_deg` [°], `lane_width` [m], `lane_mode`, `x_far` [m] | **전진 중** 거리·헤딩 오차, 차선 끝 판단 |
| `rear` | 좌표 전처리 (후방 카메라) | `front`와 같은 형식 | **후진 중** 거리·헤딩 오차, 차선 끝 판단 |
| `front["cone"]`, `rear["cone"]` | YOLO + `cone.py` | `{"dist", "dy"}` [m] 또는 `None` | 라바콘 회피 |
| `takeover` | 측면 방호 | `bool` | 방호가 제어권 획득 → `YIELD` |
| `resume` | 측면 방호 | `bool` | 방호 해제 → `RETURN` |
| `guard_cmd` | 측면 방호 | `(vx, vy)` [m/s] | 방호 중 횡이동량 계산 |
| `dt` | 통합 | `float` [s] | 직전 호출과의 시간 차 |

- 진행 방향의 카메라만 사용. 쓰지 않는 쪽은 `None` 가능
- 후방 카메라의 좌우 부호는 `driving.py`가 변환, 좌표 전처리 출력 그대로 전달
- `x_far`(라인이 보이는 가장 먼 거리): 현재 좌표 전처리 출력에 없음, 추가 요청 필요
- 요청 내용: [requests.md](docs/line-tracking/requests.md)

## 5. 다른 역할로 보내는 메시지

| 메시지 | 받는 역할 | 형식 | 뜻 |
|---|---|---|---|
| `DriveCommand` | 통합 (모터) | `vx`, `vy` [m/s], `wz` [rad/s] 또는 `None` | `None`이면 방호 명령을 모터로 전달 |
| `DriveStatus` | 통합 | `state`, `direction` (±1), `returned`, `lane_ok`, `alarm` | `returned`: 복귀 완료 때 한 번 True. `alarm`: 복귀 실패로 정지 |

```python
from driving import LineTracker, to_pwm
from mecanum import bot, MOTOR

tracker = LineTracker(follow_side=+1, d0=0.15)       # 왼쪽 라인, 간격 15 cm
cmd, status = tracker.update(front, rear, takeover, resume, guard_cmd, dt)
if cmd is not None:
    for wheel, v in to_pwm(cmd).items():
        bot.Ctrl_Muto(MOTOR[wheel], v)
```

## 6. 기능 소개

| 기능 | 동작 |
|---|---|
| **왕복 주행** | 회전 없이 전진, 진행 방향 라인이 0.8 m보다 짧게 보이면 그대로 후진. 반대쪽 끝에서 다시 전진 |
| **카메라 전환** | 진행 방향의 카메라 하나만 사용. 전진은 전방, 후진은 후방 카메라로 거리·헤딩·차선 끝 판단 |
| **간격·헤딩 유지** | 작은 오차는 주행 중 보정, 큰 오차는 정지 후 보정 |
| **차선 놓침 정지** | 0.15초까지 직전 명령 유지, 초과 시 즉시 정지 |
| **라바콘 회피** | 40 cm 안에 들어오면 전진을 끊고 라인 안쪽으로 비켜 지나간 뒤 간격 15 cm로 복귀. 후진도 같음. 비킬 자리가 없으면 정지 후 경고 |
| **방호 방향** | 왼쪽 라인을 따라가는 로봇은 왼쪽 안전선 밖으로 나가는 작업자를 방호 |
| **방호 전환** | 방호 시작 시 명령 출력 중단, 방호의 횡이동량만 기록 |
| **주행 위치 복귀** | 따라가던 라인의 간격 15 cm 위치로 최단 거리(라인 수직 방향) 이동, 헤딩 동시 정렬. 차선이 안 보이면 방호 횡이동량만큼 되돌아가며 탐색, 실패 시 정지 후 경고 |

## 7. 개발 과정: 기능 개발부터 4단계까지

| 단계 | 해결한 문제 | 추가한 것 |
|---|---|---|
| 기능 개발 | 상황마다 필요한 동작이 다름 | 상태 6개, P 제어 |
| 1단계 | 작은 명령에 바퀴가 안 돎, 급한 명령에 미끄러짐 | 데드밴드 보정, 명령 변화율 제한 |
| 2단계 | 조금만 벗어나도 정지와 출발 반복 | 주행 중 미세 보정 |
| 3단계 | 지속적인 쏠림에 오차가 남음, 심하면 보정 상태에 갇힘 | PI 제어 |
| 4단계 | 이상적인 시험으로는 찾지 못하는 문제 존재 | 실제에 가까운 가짜 로봇, 발견한 문제 2개 수정 |

### 기능 개발: 상태 머신

- `driving.py`에 상태 6개 구현
- `fake_input.py`로 왕복, 보정, 방호 후 복귀, 차선 놓침 시험
- 보정 방식: 오차가 3 cm 또는 5°를 넘으면 정지 후 P 제어 (오차에 비례하는 속도)

### 1단계: 데드밴드 보정과 명령 변화율 제한

- **데드밴드 보정**
  - 문제: PWM이 일정 값보다 작으면 마찰 때문에 모터가 돌지 않음
  - 해결: 0이 아닌 명령에 바퀴마다 최소 PWM(`PWM_MIN`)을 더함
  - 모두 같은 값을 더하므로 명령의 대소 순서 유지
- **명령 변화율 제한**
  - 문제: 급격한 명령 변화로 바퀴 미끄러짐, 카메라 흔들림
  - 해결: 0.15 m/s까지 0.3초에 걸쳐 가속·감속
  - 예외: 차선 놓침 정지는 제한 없이 즉시 정지
- **실차 측정 코드**: `PWM_MIN`과 속도 계수는 로봇마다 다름 → `test_pwm.py`, `test_speed.py`로 측정

### 2단계: 주행 중 미세 보정

- 문제: `DRIVE`에서 전진 명령만 출력 → 오차가 쌓일 때마다 정지
- 해결: 전진에 횡이동과 회전을 조금씩 섞어 **주행하면서** 보정
- 근거: 메카넘 바퀴는 전진, 횡이동, 회전 동시 가능
- 큰 오차만 정지 후 보정

### 3단계: PI 제어

- 문제: 바퀴 힘 차이로 계속 쏠리면 P 제어는 오차를 남긴 채 균형
- 쏠림이 크면 보정 종료값에 도달하지 못해 보정 상태에 갇힘
- 해결: 오차를 시간에 따라 쌓는 I(적분)를 더해 쏠림 상쇄

```
횡속도   = K_Y × 거리 오차  + 적분값 (매 프레임 KI_Y × 거리 오차 × dt 누적)
회전 속도 = K_PSI × 헤딩 오차 + 적분값 (매 프레임 KI_PSI × 헤딩 오차 × dt 누적)
```

- 적분값에 상한 적용, 출력이 최대이면 누적 중단 (와인드업 방지)
- `ALIGN_LAT`에서도 헤딩 유지 → 두 보정 상태를 계속 오가는 문제 해결

### 4단계: 실제에 가까운 시뮬레이션

- `sim_robot.py`의 가짜 로봇에 반영한 것: 데드밴드, 바퀴별 힘 차이, 모터 반응 지연, 카메라 지연과 잡음, 차선 놓침
- 발견한 문제와 수정
  1. **한 프레임만 놓쳐도 급정지** (2% 확률로 놓칠 때 1분에 28번) → 0.15초까지 직전 명령 유지
  2. **재출발할 때마다 적분값 초기화** → 다 쌓기 전에 다시 정지 → `DRIVE`의 적분값을 전진·후진별로 기억
- 이후 카메라 인식 한계(라인이 0.65 m 이상 보여야 인식)를 가짜 로봇에 반영하며 추가 수정
  - 문제: 차선 끝 기준 0.5 m가 인식 한계보다 짧아, 끝에서 후진하지 못하고 정지
  - 해결: 기준을 0.8 m로 변경, 후진 시 후방 카메라 사용
- 방호 후 복귀 추가 수정
  - 문제: 라인 바깥에서 차선을 놓쳤다 다시 잡으면 `coordinate.py`가 왼쪽 라인을 오른쪽으로 착각 → 위치가 차선 폭(58 cm)만큼 틀림
  - 해결: 움직인 양으로 추정한 위치와 비교해 차선 폭만큼 바로잡음

**단계별 효과** (단계를 하나씩 끄고 60초 주행)

- 시험 조건: 좌우 바퀴 힘 ±10% 차이, 차선 놓침 2%

| 조건 | 주행한 시간 | 멈춘 횟수 | 거리 오차 평균 / 최대 | 헤딩 오차 평균 / 최대 |
|---|---|---|---|---|
| **모두 켬** | **98%** | **1번** | **0.1 / 0.4 cm** | **0.4 / 2.8°** |
| 1단계 끔 (데드밴드 보정 없음) | 0% | — | 출발 못 함 | `ALIGN_YAW`에 갇힘 |
| 2단계 끔 (주행 중 보정 없음) | 65% | 34번 | 1.2 / 2.5 cm | 2.5 / 6.5° |
| 3단계 끔 (P 제어만) | 97% | 1번 | 0.1 / 0.6 cm | 2.5 / 2.9° |
| 4단계 끔 (한 프레임만 놓쳐도 정지) | 95% | 33번 | 0.1 / 0.4 cm | 0.5 / 2.8° |

**무작위 로봇 100대 시험** (마찰, 속도, 지연, 측정 오차를 무작위로 설정)

| 게인 | 통과 |
|---|---|
| 현재 값 | 100대 |
| 1.5배 | 97대 |
| 2배 | 75대 |

- 실차에서 출렁이면 게인을 0.75배로 낮출 것
- 위 결과는 모두 **PC 시뮬레이션** 기준, 가짜 로봇의 값은 가정
- 바퀴 미끄러짐 미반영 → 1단계 변화율 제한의 효과는 미확인

## 8. 실행 방법

**PC 시험** (카메라·모터 불필요, 파이썬 표준 라이브러리만 사용)

```bash
python3 auto/driving/fake_input.py     # 상태 머신 시나리오 8개
python3 auto/driving/sim_robot.py      # 실제에 가까운 로봇, 위 표를 출력 (약 10초)
python3 auto/driving/sim_cone.py       # 라바콘 회피
python3 auto/driving/cone.py           # YOLO 박스 → 거리 변환 (numpy, opencv 필요)
```

**로봇에서 측정과 조정** (순서대로)

```bash
python3 auto/driving/test_pwm.py       # PWM_MIN
python3 auto/driving/test_speed.py     # 속도 계수 3개
python3 auto/driving/test_gain.py      # 부호 확인 (모터 안 돎)
python3 auto/driving/test_gain.py --drive   # 주행하며 기록, 게인 조정
```

- 측정값은 `driving.py` 상단에 직접 입력
- 상세 방법: [test_pwm.md](docs/line-tracking/test_pwm.md), [test_speed.md](docs/line-tracking/test_speed.md), [test_gain.md](docs/line-tracking/test_gain.md)

## 9. 현재 상태와 남은 일

- 완료: 기능 개발과 1~4단계 코드, PC 시험
- **미완료: 실제 로봇 시험**

남은 일

- [ ] `PWM_MIN`(현재 0)과 속도 계수(현재 임시값)를 실차에서 측정
- [ ] 전방·후방 카메라 보정 파일, `x_far` 받기 (좌표 전처리). `x_far`가 없으면 차선 끝에서 방향 반전 불가
- [ ] `takeover`, `resume`, `guard_cmd` 연결 (측면 방호)
- [ ] 메인 루프에 연결 (통합)
- [ ] 라바콘 회피 실차 확인: YOLO 속도, 거리 정확도, `AVOID_DIST` 조정
- [ ] 5단계: `test_gain.py`로 실차에서 부호 확인과 게인 조정 (코드는 준비됨)
