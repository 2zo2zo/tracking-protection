# main 담당에게 보내는 요청

`simulation/`의 `vehicle_risk`(후방 차량 경고)와 `worker_tracker`(작업자 추적)를 로봇에서 쓰려면 main이 값 세 가지를 보내야 한다.
2026-12-29에 `origin/integration`(`35dae58`)의 `main/control.py`를 읽고 썼다. 아래의 함수 이름은 모두 그 파일의 것이다.

```
main ── DETECTIONS, LANE_POSE, WHEELS, ULTRASONICS ──> team_input ──> vehicle_risk, worker_tracker
main <── VEHICLE_RISK, WORKER_POSITION, WORKER_VISIBLE, WORKER_LINE_DISTANCE, WORKER_LINE_TIME ──┘
```

로봇에서는 `main/main.py`만 켠다. 2026-12-30부터 main이 세 프로그램을 직접 켜므로, `로봇 실행.sh`를 함께 켜면 포트가 겹친다.

## 이미 된 것

| 내용 | 있는 곳 |
|---|---|
| 토픽 `DETECTIONS`, `LANE_POSE`, `WHEELS`의 이름과 형식 | `dev`의 `communication/topics.py` |
| `VEHICLE_RISK`와 작업자 추적 결과 4개를 받아 화면에 표시 | `origin/integration`의 `Control.receive()`, `main/screen.py`의 `sim_text()`. 아직 `dev`에는 없다 |
| `ULTRASONICS` 보내기 | `Control.step()` |

## 요청

지금은 두 프로그램 모두 아무것도 보내지 않아 main 화면에 `RISK --  TRACK --`로 나온다.

| 프로그램 | 있어야 보낸다 |
|---|---|
| `vehicle_risk` | 2번의 후방 `DETECTIONS`, 3번 `LANE_POSE` |
| `worker_tracker` | 2번의 전방과 후방 `DETECTIONS`, 4번 `WHEELS` |

**1번을 빼고 2번과 3번만 하면 안 된다.** 뒤에 차가 와도 `vehicle_risk`가 "차 없음"(0단계)을 계속 보낸다.

| 번호 | 요청 | 이유 | 형식 |
|---|---|---|---|
| 1 | `load_person()`에서 차량도 남긴다. 지금은 `d[0] == "person"`만 남긴다. 기존 추종과 방호에는 지금처럼 사람만 골라 넘긴다 | 차량을 여기서 버려서 뒤차를 알 방법이 없다. 거르지 않고 넘기면 차를 작업자로 보게 된다 | 쓰는 이름은 `person`, `car`, `motorcycle`, `bus`, `truck`(라바콘은 `cone`). 다른 이름은 보내도 `team_input`이 뺀다 |
| 2 | `DETECTIONS`를 보낸다. 카메라마다 YOLO가 새 화면을 끝낼 때 한 번씩 | 두 프로그램의 기본 입력이다 | `t`, `camera`, `boxes=[{"label", "score", "bbox"}]` |
| 3 | `LANE_POSE`를 보낸다. 카메라마다 새 화면으로 차선을 계산했을 때 한 번씩 | 라인까지의 거리와 옆 차로의 위치를 이 값으로 구한다 | `t`, `camera`, `ok`, `y`, `psi_deg` |
| 4 | `WHEELS`를 보낸다. 값이 바뀌면 바로, 같은 값이어도 초당 10번 이상. **STOP일 때도** 0을 계속 보낸다 | 엔코더가 없어 모터값으로 로봇의 위치를 어림한다. 0.5초 끊기면 `worker_tracker`가 멈춘다. 지금 `drive()`는 STOP이면 `wheels()`를 부르지 않고 끝난다 | `t`, `fl`, `rl`, `fr`, `rr` |
| 5 | LED와 부저를 한 곳에서 켠다. 규칙은 [`vehicle_risk/README.md`](../vehicle_risk/README.md)를 참고 | 지금은 두 곳이 LED를 따로 켠다(아래). 차량 경고까지 따로 켜면 서로 꺼 버린다 | `VEHICLE_RISK`의 `level` 0~3. `recv`가 `None`이면 0단계가 아니라 끊김이다 |

## 2~4번에서 지킬 것

| 지킬 것 | 이유 | 지금 코드에서 볼 곳 |
|---|---|---|
| `DETECTIONS`와 `LANE_POSE`의 `t`는 **그 화면을 찍은 시각**이다. YOLO나 차선 계산이 끝난 시각이 아니다 | 늦은 시각을 넣으면 차의 속도와 작업자 위치가 틀어진다 | 찍은 시각은 `Cam.latest`의 두 번째 값이다. `Cam.read()`가 이 값을 버리고, `Finder.found`에는 찾은 시각이 들어간다 |
| 물체가 없어도 `boxes=[]`로 보낸다 | 빈 목록은 "보고 있고 아무도 없다"는 뜻이다. 안 보내면 끊긴 것으로 본다 | `Finder.work()` |
| 카메라나 YOLO가 멈추면 보내지 않는다. 빈 목록으로 대신하지 않는다 | 못 보는 것을 "차가 없다"로 알리게 된다 | `Finder.boxes()`는 1초가 지나면 빈 목록을 준다. 화면 번호가 바뀐 때만 보내면 된다 |
| 보내기는 메인 루프(`Control.step()`)에서 한다 | ZeroMQ 소켓은 스레드끼리 나눠 쓰면 안 된다. `Finder`와 `Cam`은 다른 스레드다 | `Finder`는 결과만 남기고 `step()`이 꺼내 보낸다 |
| `WHEELS`의 `t`는 보낼 때마다 새로 적는다 | 같은 값을 다시 보내도 `t`가 0.5초보다 오래되면 버린다 | `Control.wheels()`, `set_mode()` |

모든 `t`는 `time.monotonic()`이다.

## 형식 예시

```python
send(mq, DETECTIONS, t=찍은_시각, camera="rear",        # "front" 또는 "rear"
     boxes=[{"label": "car", "score": 0.82, "bbox": [700.0, 330.0, 780.0, 560.0]}])
send(mq, LANE_POSE, t=찍은_시각, camera="front", ok=True, y=0.021, psi_deg=1.5)
send(mq, WHEELS, t=time.monotonic(), fl=10, rl=10, fr=10, rr=10)
```

- `bbox`는 `[x1, y1, x2, y2]`이고, YOLO에 넣은 main 영상의 픽셀이다. 전방 640x480, 후방 1280x720(180도 돌려 바로 세운 뒤).
- `y`, `psi_deg`, `ok`는 그 카메라의 `coordinate.py` 결과 `res.robot`의 값을 그대로 넣는다. 후방 값의 부호를 바꾸지 않는다. `team_input`이 바꾼다.
- 차선을 못 찾았으면 `ok=False, y=None, psi_deg=None`으로 보낸다.
- 모터값의 순서는 `Ctrl_Muto` 0~3번과 같다: `fl` 좌전, `rl` 좌후, `fr` 우전, `rr` 우후. 앞으로가 +다.
- 숫자는 `float()`, `ok`는 `bool()`로 바꿔 넣는다. numpy 값이면 `send`가 형식이 다르다고 보내지 않을 수 있다.

## 5번: 지금 LED와 부저를 켜는 곳

| 곳 | 켜는 것 |
|---|---|
| `Control.__init__()`의 `SideGuard(...)` | 빨간 LED, 부저 |
| `manual/cutin/warning.py`의 `SideWarning` | 빨간 LED. `Raspbot()`을 따로 만들어 켠다 |

`simulation/`의 `alarm`은 로봇에서 켜지 않는다. 켜면 LED와 부저를 두 프로그램이 다툰다.

**팀에서 정할 것**: 작업자 방호의 LED·부저와 차량 경고가 동시에 필요할 때 무엇을 먼저 보여 줄지. `vehicle_risk/README.md`에는 작업자를 막을 때의 부저보다 차량 경고가 먼저라고만 있고, LED의 순서는 없다.

## 확인이 필요한 것

- `hailo_yolo`가 주는 차량 이름이 `car`, `motorcycle`, `bus`, `truck`인지. 이 파일은 저장소에 없어 확인하지 못했다.
- 모니터 없이 켜면 `main/button.py`가 `Control.start()`를 부르지 않아 카메라와 YOLO가 켜지지 않는다. 이때는 `DETECTIONS`와 `LANE_POSE`도 나갈 수 없다. 시연을 모니터 없이 할지 정해야 한다.

## 다 된 뒤 확인하는 방법

1. `main/main.py`를 켠다. `로봇 실행.sh`는 함께 켜지 않는다.
2. `[team_input]`이 `detections`, `line_state`, `ultrasonic`, `odom`을 보낸다고 한 번씩 출력한다. 형식이 틀리면 버린 이유를 출력한다.
3. STOP 상태에서도 main 화면의 `RISK`와 `TRACK`에 `--` 대신 숫자가 나온다. 차가 없으면 `RISK 0`이다.
