# 모드 1 추종 제어기 연동

프로젝트 루트에서 `python3 -B -m unittest discover -s test_code -p "test_mode1*.py" -v`로 모의 입력을 검증한다.
실차 설정과 끼어들기 모듈의 신호 규약은 팀 검증 전이다.

```python
from auto.avoidance_rear.mode1_follow import Mode1Controller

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

기본 설정은 왼쪽 위험구역 폭 0.20 m, 복귀 여유 0.05 m, 로봇 중심 여유 0.10 m다.
Q&A 예시의 차선 폭 0.583 m 기준 진입선은 y = 0.0915 m다. 실제 로봇 폭과 트랙에 맞춰 Config를 조정한다.
psi_deg는 차선 기준 반시계 방향을 양수로 가정한다. 전처리와 부호를 대조한다.
entry_eta는 좌측 등속 이동을 가정한 진입 예상 시간(초)이며 제어권 전환을 유발하지 않는다.
속도 피드백이 없어 목표 간격은 0.50 m로 고정했다. 가감속, 제동 거리, 장애물 회피는 모델링하지 않는다.
