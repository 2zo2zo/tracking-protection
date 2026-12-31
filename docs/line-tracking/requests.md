# 라인 추적(모드 2) — 다른 역할에 요청할 것

작성: 2026-12-22 / 라인 추적 담당 / 대상 코드: `auto/driving/driving.py`

라인 추적 모듈이 받는 값과 내보내는 값을 맞추기 위해 각 역할에 요청할 내용입니다.
좌표 규약은 `coordinate.py`를 따릅니다: y 왼쪽 +, ψ 반시계 +, 단위 m · rad(입력만 deg).

---

## 1. 좌표 전처리

| # | 요청 | 이유 | 형식 |
|---|---|---|---|
| 1-1 | **카메라 보정 파일 2개 공유** | 레포에 없음. 없으면 y·ψ가 안 나옴 | 전방 `coordinate/calib_front.npz`, 후방 `coordinate/calib_rear.npz` |
| 1-2 | **`res.robot`에 `x_far` 추가** | 차선 끝 판단. 사각형 구역이라 직선 차선이 끝에서 끊김 → 보이는 라인이 짧아지는 것으로 판단 | `x_far: float \| None` — 따라가는 쪽 라인(테이프)에서 가장 멀리 검출된 점까지 종거리 [m]. 왼/오 라인 각각 주면 더 좋음 (`x_far_left`, `x_far_right`) |
| 1-3 | **후방 카메라도 전방과 같은 출력** | 후진할 때는 거리·헤딩·차선 끝을 모두 후방 카메라로 판단. 차선 끝 가까이에서는 반대쪽 카메라도 쓰므로 **두 카메라 결과를 항상 함께** 필요 | `CoordinateProcessor(calib=후방 파일)`의 `res.robot` 그대로. 좌우 부호는 라인 추적이 변환하므로 **뒤집지 말고** 전달 |
| 1-4 | **`process(frame, None)` 처리 시간 (Pi 5)** | 제어 주기 결정 | ms 단위 측정값 |
| 1-5 | (나중에) 빨간 테이프 대응 | OpenCV에서 빨강은 H가 0~10과 170~179 두 구간이라 지금 `inRange` 한 구간으로는 못 잡음 | `h_lo > h_hi`일 때 두 구간을 OR (`tape_mask_hsv`, `cmd_tune` 두 곳) |
| 1-6 | **라인 바깥에서의 좌우 착각 확인** | 로봇이 라인 밖 약 35 cm 이상에서 차선을 새로 잡으면 왼쪽 라인을 `right_only`로 판단 (합성 화면으로 확인). 라인 추적에서 보정하지만 실제 카메라로도 확인 필요 | 로봇을 왼쪽 라인 밖에 두고 `coordinate.py run`의 `y`, `lane_mode` 확인 |

## 2. 측면 방호 (인지판단 · 끼어들기)

| # | 요청 | 이유 | 형식 |
|---|---|---|---|
| 2-1 | **제어권 신호를 매 프레임 제공** | 방호 중에는 라인 추적이 명령을 내지 않음 | `takeover: bool` (= `CutinResult.mode != 0`), `resume: bool` (= `mode == 3`) |
| 2-2 | **방호 이동 명령을 매 프레임 제공** | 방호 후 차선이 카메라에 안 보이면, 방호 때 움직인 횡이동만큼 되돌아가며 차선을 찾음 | `guard_cmd: (vx, vy)` [m/s] — `CutinResult.cmd` |
| 2-3 | **좌표계·크기 맞추기** | 지금 CutinSide는 도로 고정 좌표, 실차 크기(차체 2.0×0.4 m, 경계 y = 3 m) 기준. 축소 모형은 1:5.95 (차선 순수폭 58 cm) | `guard_cmd`의 y가 **왼쪽 +**인지 확인. 상수(GUARD_Y, HALF 등) 축소 모형 값으로 |
| 2-4 | **브랜치 기준 확인** | `avoidance_side`가 12/17 최초 커밋에서 따져 있어 dev와 폴더 구조가 다름 (`driving/` vs `auto/driving/`) | dev 기준으로 다시 따거나 merge 전에 정리 |
| 2-5 | **방호 방향** | 왼쪽 라인을 따라가는 로봇은 **왼쪽 안전선 밖**으로 나가는 작업자를 막음 | 방호 위치는 왼쪽 라인 바깥. `guard_cmd`의 y는 + |

## 3. 통합

| # | 요청 | 이유 | 형식 |
|---|---|---|---|
| 3-1 | **모드 2 모터 최종 구동 규칙** | 라인 추적과 방호가 둘 다 명령을 냄 | 라인 추적 명령이 `None`이면 방호 명령, 아니면 라인 추적 명령을 `to_pwm()`으로 바꿔 모터로 |
| 3-2 | **모터 구동 함수 통일** | 교수님 자료 `raspbot_setup/files/examples/mecanum.py`의 `bot`, `MOTOR` 사용. 데드밴드를 바퀴마다 보정해야 해서 `drive()`는 쓰지 않음 | `to_pwm(cmd)` = 바퀴별 PWM. `for wheel, v in to_pwm(cmd).items(): bot.Ctrl_Muto(MOTOR[wheel], v)` |
| 3-3 | **카메라 번호** | 전방·후방 카메라를 구분해서 프레임을 받아야 함 | picamera2 인덱스 (전방 = ?, 후방 = ?) |
| 3-4 | **모드 2 메인 루프 호출 순서와 주기** | 라인 추적 `update()`는 매 프레임 한 번, `dt` 필요 | 카메라 → 좌표 전처리 → 측면 방호 → 라인 추적 → 모터. 좌표 전처리는 진행 방향(`status.direction`, +1 전방 / −1 후방)의 카메라만 처리해도 됨 |
| 3-5 | **설정값 전달 방법** | 시작할 때 한 번 | `follow_side` (기본 +1 왼쪽 라인), `d0` (기본 0.15 m), `speed` |

## 3-1. 통합 (라바콘 회피)

| # | 요청 | 이유 | 형식 |
|---|---|---|---|
| 3-6 | **진행 방향 카메라로 라바콘 YOLO 실행** | 회피 입력. PC 시험에서는 초당 2번 이상이면 부딪히지 않았고, 1번이면 부딪히는 경우가 있었음 | `dataset/infer_yolo_onnx.py`의 `detect(frame)` 결과를 `auto/driving/cone.py`의 `find_cone()`에 넣고 `front["cone"]`, `rear["cone"]`으로 전달 |
| 3-7 | **`hailo_yolo` 파일 공유** | `infer_yolo_onnx.py`가 import하는데 레포에 없음 | 파일 또는 위치 |

## 4. 라인 추적이 직접 할 것 (요청 아님)

- 최소 PWM 측정: `auto/driving/test_pwm.py`를 로봇에서 실행 → `driving.py`의 `PWM_MIN`
- PWM ↔ 실제 속도 보정 (`PWM_MIN` 입력 후): `auto/driving/test_speed.py`를 로봇에서 실행 → `PWM_PER_MPS_X`, `PWM_PER_MPS_Y`, `PWM_PER_RADPS`
- 실차 부호 확인: 로봇을 왼쪽에 두면 y > 0, 반시계로 틀면 ψ > 0인지
- 게인(`K_Y`, `K_PSI`)과 속도 조정
- 라바콘까지 자로 잰 거리와 `find_cone()`의 `dist` 비교, `AVOID_DIST` 조정

---

## 라인 추적이 내보내는 값 (참고)

| 이름 | 받는 쪽 | 형식 |
|---|---|---|
| `DriveCommand` | 통합 → 모터 | `(vx, vy, wz)` m/s, m/s, rad/s. 방호 중에는 `None` |
| `DriveStatus` | 통합 | `state`, `direction`, `returned`, `lane_ok`, `alarm` |
