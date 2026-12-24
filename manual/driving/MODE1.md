# 모드 1 추종 제어기 연동

프로젝트 루트에서 `python3 -B -m unittest discover -s test_code -p "test_mode1*.py" -v`로 모의 입력을 검증한다.
통합 테스트에는 NumPy와 OpenCV가 필요하다. 합성 영상과 가상 보정 행렬을 사용한다.
실차 설정과 끼어들기 모듈의 신호 규약은 팀 검증 전이다.

## PPC.py 사용 경로

| 호출 | 입력 | 반환값 |
|---|---|---|
| `Mode1Controller().update(data, now=now)` | 차선 기준 전처리 결과 | 추종 속도(m/s)와 제어권 인계 상태를 담은 Result |
| `Mode1Controller.for_floor(...)`로 만든 세션의 `update(pos, t, yaw_error=err)` | 기체 기준 전방·좌측 거리(m), 촬영 시각(초), 회전 오차(도) | 시험 상태와 정수 모터 명령 세 개 |

각 제어기는 세션 시작 시 한 번 생성한다. 실차 경로의 대상 선택, 추종, 회전 보정과 재출발 판단은
PPC.py에 있다. person_preview.py는 영상과 좌표를 준비하고 floor_trial.py는 시간 감시와 모터 출력을 맡는다.
실차 세션은 arm() 이후에만 출발하며 종료 시 finally에서 close()를 호출한다.
모터를 생략하면 명령만 계산한다. 실차 시험에는 차선 기준 위험구역 판단과 제어권 인계가 연결되지 않았다.
Pi에서 기존 명령을 유지하려면 PPC.py, floor_trial.py, person_preview.py를 함께 갱신한다.

## 전방 영상에서 직접 처리

```python
from time import monotonic
from coordinate.coordinate import CoordinateProcessor
from manual.driving.mode1_pipeline import Mode1Pipeline

# 시작할 때 실제 전방 카메라 보정 파일을 읽는다.
pipeline = Mode1Pipeline(CoordinateProcessor(calib="coordinate/calib_front.npz"))

def camera_tick(camera, detect_workers, ack_id=None, done_id=None):
    ok, frame = camera.read()
    t = monotonic()  # 하드웨어 촬영 시각이 없다면 수신 직후, 추론 전에 기록
    boxes = detect_workers(frame) if ok else []
    return pipeline.step(frame if ok else None, boxes, captured_at=t,
                         ack_id=ack_id, done_id=done_id)
```

OpenCV 카메라와 작업자 전용 검출 함수를 받는 예시다. 박스 형식은
`[{"bbox": [x1, y1, x2, y2], "id": 3, "score": 0.95}]`이다.
전처리 기본 설정은 모든 클래스를 받아들이므로 작업자만 골라서 넘긴다.
같은 프레임을 중복 처리하지 않는다. 입력 시각은 초 단위로 증가해야 한다.
보정 파일 초기화 실패 시 구동을 시작하지 않는다. 지연, 영상 유실, 잘못된 박스,
차선 유실, 작업자 예측값만 남은 경우에는 STOP을 우선한다.

한쪽 차선만 보이면 해당 프레임의 폭은 신뢰하지 않는다. 유효한 양쪽 차선과 작업자를
마지막으로 확인한 촬영 시각부터 max_age(기본 0.25초) 안에서만 직전 폭을 사용한다.
이때 FOLLOW의 합성 속도 상한은 single_lane_speed(임시 0.10 m/s)다.
양쪽 차선을 모두 잃으면 폭을 폐기한다. 위험 진입 판단은 제한 추종보다 우선한다.

## 통합부에서 이미 전처리한 경우

위 파이프라인과 중복 실행하지 않고 같은 세션에서 아래 제어기 하나만 유지한다.

```python
from manual.driving.PPC import Mode1Controller

controller = Mode1Controller()  # 세션마다 한 번 생성

def control_tick(data, now, ack_id=None, done_id=None):
    return controller.update(data, now=now, ack_id=ack_id, done_id=done_id)
```

입력은 전처리 결과의 `to_dict()`다. `t`와 `now`는 같은 시계의 촬영 시각과 현재 시각(초)이다.
프레임이 끊겨도 통합 제어기에서 주기적으로 호출한다. 새 데이터가 없으면 마지막 프레임의 원래 시각을 유지하거나 None을 넘긴다.
통합 루프 자체가 멈추면 이 모듈도 정지 명령을 반환할 수 없으므로 모터 측 명령 만료 처리가 별도로 필요하다.

| state | 통합 제어기의 동작 |
|---|---|
| STOP | 양쪽 주행 출력을 차단하고 정지한다. reason으로 원인을 확인한다. |
| FOLLOW | 기체 기준 vx(앞 +), vy(왼쪽 +)를 m/s 단위로 받는다. 모터 입력 변환과 회전 보정은 통합부에서 처리한다. |
| HANDOVER | 추종을 중단하고 request_id별로 한 번만 끼어들기를 요청한다. 승인 전에는 정지한다. |
| CUT_IN | 승인된 외부 제어기의 출력만 선택한다. 이 모듈의 0 값을 중복 전송하지 않는다. |

승인 시 ack_id, 완료 시 done_id에 해당 request_id를 넣는다. 세션이 바뀌면 이전 신호를 비운다.
완료 후에도 작업자가 복귀선을 넘지 않았으면 STOP을 유지한다. 작업자 ID가 바뀌면 정지하며,
대상 재확인과 기존 끼어들기 종료 후 새 세션을 시작한다.

전방 카메라 기준 목표 거리는 50 cm, 허용 오차는 ±5 cm다 (`Config.gap_deadband=0.05`).
45~55 cm에서는 기체 전후 속도 명령을 0으로 유지한다. 45 cm보다 가까워져도 자동 후진하지 않는다.
55 cm를 초과하면 종방향 PD 제어를 재개한다. 횡방향 추종과 위험 판단은 계속한다.

왼쪽 차선 경계에서 안쪽 10 cm를 위험구역으로 둔다.
차선 폭 58 cm에서 작업자 y ≥ 19 cm이면 전환을 요청한다. 완료 후 y ≤ 14 cm이면 복귀할 수 있다.
로봇 반폭 8.25 cm에 임시 여유 3 cm를 더해 중심 이동 범위를 −17.75 cm부터 +7.75 cm까지로 제한한다.
이 계산은 차체가 차선과 평행한 경우를 가정하며 회전과 제동에 필요한 여유는 실차에서 확인해야 한다.
psi_deg는 차선 기준 반시계 방향을 양수로 가정한다. 전처리와 부호를 대조한다.
entry_eta는 좌측 등속 이동을 가정한 진입 예상 시간(초)이며 제어권 전환을 유발하지 않는다.
가감속, 제동 거리, 장애물 회피는 모델링하지 않는다.

## 속도 변환과 측정 기록

2026-12-21에 전진과 좌측 이동을 각 조건에서 1초씩 한 번 측정했다.
거리는 출발과 정지 영향을 포함한 근삿값이다. 정상 주행 속도나 엔코더 피드백으로 사용하지 않는다.

| 명령 | 전진 거리 | 좌측 거리 | 좌측 주행 중 관찰 |
|---:|---:|---:|---|
| 20 | 21 cm | 11 cm | 시계 방향 소폭 회전 |
| 30 | 26 cm | 15 cm | 20과 비슷한 회전 |
| 50 | 37 cm | 26 cm | 30보다 회전이 아주 조금 감소 |

```python
from manual.driving.motor_command import motor_command

command = motor_command(result)  # pipeline.step 또는 controller.update의 반환값
print(result.state, command)    # 하드웨어에 전송하지 않는 미리보기
```

FOLLOW는 기체 기준 요구 속도를 축별로 선형 보간해 (전진, 좌측, 회전) 명령으로 변환한다.
STOP과 HANDOVER는 (0, 0, 0), CUT_IN은 None이다. None이면 통합부에서 끼어들기 모듈의 명령을 선택한다.
유효한 외부 명령이 없으면 정지하고 이전 명령을 유지하지 않는다.

0~20 구간은 정지점부터 첫 측정점까지 선형으로 추정했고, 우측은 좌측과 대칭으로 가정했다.
회전 명령은 0이다. 대각선은 개별 바퀴 명령이 50을 넘지 않도록 두 요구 속도를 같은 비율로 줄인다.
저속에서 바퀴가 출발하지 않거나 대각선 방향이 달라질 수 있다. 실제 회전각과 이동 거리를 별도로 검증한다.

## 전방 거리 보정

pi2의 640×480, 80/120 cm 기준점 보정 행렬과 정확히 일치할 때만
`floor_offset.py`에서 전방 거리 +10 cm를 선택한다. Y와 속도는 바꾸지 않는다.
이는 12개 지점에서 관찰된 편향을 줄이는 임시 보정이다. 카메라 장착 위치를 다시 더하지 않는다.
카메라를 움직였거나 보정 파일을 교체했다면 프로그램을 재시작하고 새 측정으로 검증한다.

`check_floor.py`의 노란 십자는 원래 클릭 위치, 초록 눈금은 보정한 거리다.
`person_preview.py --floor calib_front.npz --show`는 차선 없이 기체 좌표만 표시한다.
두 스크립트를 단독 복사할 때는 같은 폴더에 `floor_offset.py`도 복사한다.
`Mode1Pipeline`은 제어기에 전달할 primary.x에 한 번 적용한다.
공용 coordinate.py와 Mode1Controller.update() 단독 호출은 원래 좌표를 유지한다.

### 일반 바닥에서 사람 추종 명령 확인

`python3 person_preview.py --source 0 --show --floor calib_front.npz --follow-preview`

같은 폴더에 `floor_offset.py`, `PPC.py`, `motor_command.py`가 필요하다.
화면의 DRY RUN 명령은 (전진, 좌측, 회전) 순서이며 모터로 보내지 않는다.
기존 `phone_preview.py`도 사람 추종을 실행한다. 두 파일을 같은 폴더에 복사한다.
COCO의 person만 사용하며 발 위치는 사람 박스 아래쪽 중앙으로 근사한다.
낮게 설치된 카메라는 가까운 사람의 다리만 볼 수 있다. 먼저 모터 없이 두 발과 접점 표시가 일치하는지 확인한다.
바닥 시험에서는 연속 프레임의 박스가 겹쳐야 같은 대상으로 간주한다.
접점이 가려지거나 다른 사람이 같은 자리에 들어오는 상황을 완전히 구분할 수 없다. 미검출, 복수 검출 또는 접점 유실 시 0을 표시한다.
이 실험은 기체 상대좌표로 P 제어만 확인한다. 차선과 위험 구역 판단은 제외한다.

횡방향 오차가 ±3 cm 이내이면 횡방향 추종을 멈춘다 (`Config.lateral_deadband`).
일반 바닥에서는 Y, 차선 주행에서는 작업자 Y와 로봇 Y의 차이를 사용한다.
차선 주행의 위험 판단과 기체 방향 보정은 그대로 유지한다.

### 일반 바닥 저속 실차 시험

`floor_trial.py`도 복사하고 기존 `mecanum.py`가 있는 폴더에서 실행한다.

```bash
python3 person_preview.py --source 0 --show --floor calib_front.npz --run-trial
```

한 명이 전방 70 cm 중앙에 서고 화면에서 좌표를 확인한 후 SPACE를 누른다.
3초 안에 X 40~100 cm, |Y| 25 cm 이내인 사람 한 명이 3프레임 연속 검출되면
기본 1초간 추종한다. 진단과 실차 시험에서 `--trial-seconds 2`를 추가하면 최대 2초까지 추종한다. 바퀴별 명령 절댓값은 20 이하로 제한한다.
주행 중 검출 유실, 범위 이탈, 목표 도달 또는 0.25초 동안 프레임 갱신이 없으면
정지 명령을 보낸다. q 또는 Esc로 종료하고 매 시험마다 다시 실행한다.
차선, 장애물, 위험 구역을 판단하지 않는다. 소프트웨어가 멈추거나 모터 통신이
실패하면 정지가 보장되지 않으므로 전원을 바로 끌 수 있는 상태에서 시험한다.

모터 없이 같은 출발 조건을 진단하려면 `--run-trial` 대신 `--check-trial`을 쓴다.
SPACE 이후 WAIT는 3초까지 유효한 연속 검출을 기다린다. WAIT TIMEOUT 뒤에는 마지막
대기 사유나 연속 검출 수가 표시된다. STALE은 시간 조건을 벗어난 프레임이다.
RUN 이후 FRAME TIMEOUT은 마지막 유효 명령 계산 후 250 ms 동안 새 명령이
없었다는 뜻이다. 별도로 읽기 시작 후 250 ms 이상 지난 프레임도 거부한다. DONE 1s 또는 DONE 2s는 주행 시간 종료다. 표시되는 ms 값은 현재 프레임의
읽기 시작부터 제어 계산까지 걸린 시간으로, 프레임 사이의 공백은 포함하지 않는다.

`--retry-once`는 1인 시험에서만 선택한다. RUN 중 사람이 한 프레임
미검출되면 즉시 정지하고 RECHECK로 전환한다. 바로 이어지는 3프레임 모두
마지막 주행 좌표에서 10 cm 이내에 사람 한 명이 검출돼야 한 번만
자동 재출발한다. 동일 인물임을 식별하지는 못한다. 최초 RUN 시점부터 설정한 시간이
지나면 재검출 대기 중에도 종료한다. 옵션을 생략하면 미검출 즉시 시험이 끝난다.

횡방향만 시험할 때는 `--check-trial` 또는 `--run-trial`에 `--lateral-only`를
추가한다. Y-ONLY 표시를 확인한다. X는 거리 제한 검사와 기록에 계속 사용하며,
전진과 회전 명령은 0이다. 이때 HOLD는 |Y|가 3 cm 이내라는 의미다.

고정 표적 대각선 시험에는 `--trial-seconds 5`를 선택할 수 있다.
카메라 투영점에서 차체 전방 70 cm, 좌측 10 cm에 양발의 중앙이 오도록 선다.
`--check-trial`로 확인한 뒤 실차에서는 `--run-trial`을 사용한다. 재출발 옵션은 생략한다.
5초 시험에서는 첫 RUN 이후 관측한 |Y| 최솟값보다 3 cm 이상 큰 값이
허용 범위 밖에서 2프레임 연속 관측되면 Y DRIFT로 종료한다.
이는 회전각을 측정하거나 보정하는 기능이 아니다. 차체가 돌아가면 즉시 시험을 중단한다.

### 일반 바닥에서 연속 추종

```bash
python3 person_preview.py --source 0 --show --floor calib_front.npz --check-trial --continuous --retry-once
```

실차에서는 `--check-trial`을 `--run-trial`로 바꾼다. `--continuous`는
`--trial-seconds`, `--lateral-only`와 함께 사용할 수 없다.
기본 연속 시험은 SPACE 후 3초 안에 유효한 3프레임을 확인하면 전체 시간 제한 없이 추종한다.
아래 기본 종료 조건은 `--auto-resume`을 사용하면 달라진다.
q, Esc, 창 닫기 또는 Ctrl+C로 종료한다. 종료 처리에서 모터에 정지 명령을 먼저 보낸다.
강제 종료(SIGKILL)나 통신 장애 시에는 정지 명령이 전달되지 않을 수 있다.
목표 X 50 cm 기준 ±6 cm(44~56 cm)에서 종방향으로 정지하고 |Y| 4 cm 이내에서 횡이동을 멈춘다.
후진 옵션이 없으면 40 cm 이상 44 cm 미만에서도 후진하지 않는다.
두 조건이 모두 맞으면 HOLD로 대기하고, 유효 범위 안에서 대상이 다시 움직여
허용 오차를 벗어나면 자동으로 RUN으로 복귀한다. 후진하지 않는다.
X 40~100 cm 또는 |Y| 25 cm의 범위를 벗어나면 시험이 종료된다.
미검출 시 즉시 정지한다. 연속 시험에서 `--retry-once`를 쓰면 최초 1~2프레임 연속 미검출 후
마지막 위치 10 cm 안에서 3프레임 연속 검출될 때 한 번만 재개한다. 3프레임 연속 미검출,
재확인 도중 다시 유실 또는 재개 후 추가 유실 시 종료한다. 대기 중에도 프레임 갱신 감시는 유지된다. 복수 검출이나 화면 가장자리에서 접점이 잘린 경우는 재개하지 않는다.

횡이동 명령을 내는 동안 |Y|가 해당 구간 최솟값보다 3 cm 이상 큰 상태가
2프레임 연속이면 Y DRIFT로 종료한다. 횡이동 명령이 0이 되거나 검출 유실로 RECHECK에 진입하면
구간 최솟값과 연속 횟수를 초기화한다.
표적의 실제 횡이동과 차체 회전을 구분하지 못한다. 이 시험에는 방향 보정,
차선 판단, 장애물 회피가 없다. 전원 차단을 준비하고 차체가 돌아가면 즉시 중단한다.

### 실습판 80/100 cm 보정으로 연속 추종 시험

`floor_offset.py`, `person_preview.py`, `check_floor.py`를 함께 갱신한다.
실습판 행렬은 640×480 원시 픽셀 4점의 투영값으로 확인한다. 파일명만으로 보정하지 않는다.
동일한 행렬의 기체 상대좌표에만 전방 +9.0 cm와 좌측 +5.2 cm를 한 번 적용한다.
`--calib` 차선 처리와 원본 npz 파일은 변경하지 않는다. 기존 바닥 행렬은 전방 +10 cm만 적용한다.

```bash
python3 check_floor.py --source 0 --floor calib_board.npz --x1 0.80 --x2 1.00
python3 person_preview.py --source 0 --show --floor calib_board.npz --check-trial --continuous --retry-once
```

체크 화면에서 노란 십자는 원본 기준점이고 초록선과 눈금은 보정 후 기준이다.
실습판에서 `Floor offset: X=+9.0 Y=+5.2 cm`를 확인한다. 한 명이 카메라 정면에서
50 cm → 70 cm → 50 cm로 이동하며 HOLD → RUN → HOLD를 확인한다.
각 프로그램은 q로 종료한다. 첫 실차 시험에서는 `--check-trial`을 `--run-trial`로 바꾸고
`--retry-once`를 생략하면 검출 유실 후에는 재출발하지 않는다.
이 보정은 중앙선 근처 실측을 기준으로 하므로 가장자리에서 오차가 커질 수 있다.

### 연속 시험 자동 재출발

연속 시험에서 `--retry-once` 대신 `--auto-resume`을 선택하면 화면에 AUTO가 표시된다.
SPACE 후 최초 검출 대기와 재출발 횟수에 제한이 없다. 미검출, 발 위치 계산 실패,
범위 이탈, 영상 갱신 지연(250 ms 이상) 시 정지하고 유효한 좌표가 3프레임 연속 들어오면 재개한다.
재확인 중 기준 위치에서 10 cm 넘게 이동하면 새 위치부터 3프레임을 다시 센다.
일반 추종 중에는 |Y|가 증가해도 25 cm 이내라면 Y DRIFT로 종료하지 않고
매 프레임 횡방향 명령을 다시 계산한다. |Y| 4 cm 이내에서는 횡이동을 멈춘다.
프로그램 종료, 카메라 수신 실패로 인한 종료, 잘못된 모터 명령은 자동 복구하지 않는다.
대기 중에도 자동 출발할 수 있으므로 로봇을 만지기 전에 q로 종료한다.

### 연속 시험에서 근거리 후진

```bash
python3 person_preview.py --source 0 --show --floor calib_board.npz --check-trial --continuous --auto-resume --allow-reverse
```

`--allow-reverse`를 지정한 연속 시험에서만 기존 40 cm 하한을 30 cm로 낮춘다.
30 cm 이상 44 cm 미만에서 먼저 REV WAIT로 정지하고 다음 유효 프레임도
근접하면 REVERSE로 직선 후진한다. 이때 횡이동과 회전 명령은 0이다.
44 cm 이상이면 후진이 끝나고 기존 제어 조건을 따른다. 30 cm 미만, 접점 잘림,
범위 이탈 시 주행을 중단한다. 미검출은 즉시 정지 후 기존 재검출 규칙을 따른다.
후진 명령은 전진 속도표의 부호를 바꿔 추정하고 크기를 최대 20으로 제한한다.
후진 명령 시간이 누적 1초에 도달하면 REVERSE LIMIT로 정지한다.
AUTO에서는 X가 44 cm 이상인 유효 좌표를 3프레임 연속 확인하면 추종을 재개하고
후진 허용 시간을 1초로 초기화한다. 그 외 모드에서는 시험이 종료된다.
후방 감지와 회전 보정은 없다. 후방 공간을 비우고 즉시 전원 차단이 가능한 상태에서만
실차 모드(`--run-trial`)를 사용한다. 후진 속도와 40 cm 미만의 보정 정확도는 실측 전이다.

### 맨 뒤 작업자 선택

```bash
python3 person_preview.py --source 0 --show --floor calib_board.npz --check-trial --continuous --auto-resume --rearmost
```

로봇이 작업자들 뒤에서 같은 방향을 바라보는 실습에서 사용한다. 전방 카메라의
사람 박스 하단을 각각 좌표로 변환하고 X가 가장 작은 한 명을 초록색으로 표시한다.
나머지는 회색이다. 이전 박스와 겹치는 비율(IoU)이 가장 큰 박스를 기존 대상으로 추정하고, X가 같으면 해당 후보를 우선한다.
대상이 바뀌면 정지하고 SWITCH 상태에서 새 후보를 3프레임 확인한다.
기존 시험의 제한 시간과 후진 누적 시간은 유지한다. 다른 사람의 발 위치가
계산되지 않으면 그 사람만 후보에서 제외한다. 기존 대상이 사라지거나 발 위치를
계산할 수 없으면 즉시 정지하고 미검출과 같은 규칙을 적용한다.
`--auto-resume`에서는 다른 사람으로 전환하지 않고 기존 후보의 발 위치를 새로 계산한다.
기존 박스와 겹치는 후보가 없으면 계속 정지한다. 재확인 도중 다시 가려지면 카운트를 초기화한다.
사람의 신원이나 작업복을 구별하지 않으며 주변 사람 역시 후보가 된다.
`--rearmost`를 생략하면 기존 1인 모드로 동작한다. 차선 모드에는 적용하지 않는다.

### 빨간 차선으로 차체 회전 보정

Pi의 같은 폴더에 빨간 테이프용 coordinate.py와 기존 calib_board.npz가 있어야 한다.
실습판을 평평하게 고정하고 차체를 테이프와 평행하게 둔다. 추종 대상을 전방 약 70 cm에 둔다.

모터 없이 확인한다.

```bash
python3 person_preview.py --source 0 --show --floor calib_board.npz --check-trial --continuous --auto-resume --allow-reverse --rearmost --lane-yaw
```

SPACE 전에도 psi와 err가 표시된다. 차체가 평행할 때 psi가 일정하게 치우치면
두 명령에 동일하게 실측값을 지정한다. 예를 들어 평행할 때 -2.3도라면
`--yaw-zero-deg -2.3`을 추가한다. 기본값은 0도이고 허용 범위는 ±5도다.
차선 검출기는 기울기를 ±10도로 제한하므로 큰 각도는 정확히 구분하지 못한다.
한쪽 차선만 보여도 보정한다. SPACE 후 RUN에서 차체를 왼쪽으로 기울이면
err가 양수이고 cmd의 세 번째 값이 음수여야 한다. 오른쪽은 그 반대다.
실측 부호가 다르거나 평행할 때 값이 불안정하면 모터 시험을 보류한다.

모터를 연결한 시험은 주변과 후방 공간을 비우고 전원 차단을 준비한 뒤 시작한다.

```bash
python3 person_preview.py --source 0 --show --floor calib_board.npz --run-trial --continuous --auto-resume --allow-reverse --rearmost --lane-yaw
```

전진 또는 횡이동 중 err = psi - 영점의 절댓값이 2도를 넘으면
회전 명령을 -err에 비례해 정수로 반올림하고 ±6으로 제한한다.
세 축 명령 절댓값의 합이 20 이하가 되도록 전진·횡이동을 함께 줄인다.
HOLD와 직선 후진 중에는 회전하지 않는다. NO LANE이면 정지하며 AUTO에서는
사람과 차선이 함께 유효한 3프레임을 확인해야 재개한다.
옵션을 생략하면 기존 차선 없는 추종을 사용한다. q 또는 Esc로 종료한다.
