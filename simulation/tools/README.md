# 개발용 도구

## 처음 받은 사람 (윈도우)
1. 파이썬 3.13을 설치한다 (python.org). 3.11로 이미 설치한 사람도 3.13을 설치한 뒤 2번을 다시 하면 된다.
2. `simulation` 폴더의 **`설치.bat`**을 두 번 클릭한다. 처음 한 번만 하면 되고 인터넷이 필요하다.
3. **`시뮬레이터 실행.bat`**을 두 번 클릭한다. 노트북은 충전기를 꽂아야 느려지지 않는다.

## 가장 쉬운 실행 방법 (윈도우)
프로젝트 폴더의 **`시뮬레이터 실행.bat`**을 두 번 클릭한다.
3D 시뮬레이터, 만들어진 로봇 프로그램(`camera`, `detector`, `motor`, `sensors`, `alarm` 등), monitor가 함께 켜지고, 시뮬레이터 창을 닫으면 모두 꺼진다.
아직 없는 프로그램이 할 일은 시뮬레이터가 대신한다.

| 조작 | 동작 |
|---|---|
| 방향키 | 로봇 이동 (화면에 보이는 방향) |
| `Q` / `E` | 반시계 / 시계 회전 |
| `V` 또는 차량 출발 버튼 | 1차로에 차량 출발. 다시 누르면 정지 / 계속 |
| 왼쪽 드래그 | 작업자나 차량 옮기기 (끄는 동안 스스로 움직이지 않는다) |
| 스페이스바 | 작업자의 랜덤 움직임 켜기/끄기 |
| `L` | 라인 색 바꾸기 (빨강, 노랑) |
| `R` | 로봇을 시작 위치로 |
| 로봇을 왼쪽 드래그 | 로봇 옮기기. 잡은 채 휠을 돌리면 방향이 바뀐다 (`motor`를 켰을 때는 안 됨) |
| `+` / `-` 또는 작업자 +/- 버튼 | 작업자 늘리기 / 줄이기 (0~7명) |
| 숫자 `0`~`3` | 차량 경고 단계 시험: LED와 부저 (`vehicle_risk`를 켜지 않았을 때만) |
| 오른쪽 드래그, 휠 | 시점 회전, 확대 |
| 전체 / 위 / 로봇 뒤 | 시점 바꾸기 |
| 센서 표시 | 카메라 화각과 초음파 표시 켜고 끄기 |

- 켤 때마다 작업자 3~4명이 무작위 위치에 나온다. 인원 범위는 `config.yaml`의 `SIM: CROWD: START_COUNT`에서 바꾸고, `null`로 하면 `SIM: WORKERS`의 자리에 그대로 선다.
- 속도·멈춤 시간·라인 접근 빈도는 `SIM: CROWD`에서 바꾼다.
- `CROWD: SEED`에 숫자를 넣으면 작업자가 매번 같은 인원과 위치로 나와 같은 순서로 행동을 고른다. 로봇이나 마우스가 끼어들면 그 뒤는 달라진다.
- 기본 실행에서는 실제 YOLO가 카메라 영상에서 사람을 찾는다. 오른쪽 작은 화면의 초록 박스와 `YOLO n명`이 그 결과다.
- 발밑 고리는 YOLO 결과가 아니라 시뮬레이터가 계산한 정답이다: 초록 = 보임, 주황 = 절반 넘게 가려짐, 회색 = 화각 밖.
- `camera`, `detector` 없이 `python -m sim`만 켜면 시뮬레이터가 `detections`를 대신 보내고, 절반 넘게 가려진 작업자를 뺀다. 2D 화면도 같다.
- YOLO 모델과 신뢰도 기준은 `config.yaml`의 `DETECTOR`에서 바꾼다. `models/yolov8s.onnx`는 더 크고 느리다.
- 작업자는 시연용 사진이다. `SIM: VIEW_3D: WORKER_PHOTOS`를 `false`로 하면 예전 3D 인형이 되지만 YOLO가 잘 찾지 못한다.
- 가림은 `SIM: OCCLUSION`으로 끄고, 기준 비율은 `SIM: MIN_VISIBLE`에서 바꾼다. 작업자와 차량도 서로 가린다.
- 차량은 트랙을 다 지나가면 사라진다. 속도, 출발 위치, 크기는 `SIM: VEHICLE`에서 바꾼다. 붙인 사진은 `sim/vehicle/`에 있다.
- 오른쪽 아래의 `차량 경고`는 `vehicle_risk`가 보낸 단계와 TTC이고, `실제`는 시뮬레이터가 계산한 참값이다.
- `behavior_manager` 폴더가 생기면 자동으로 함께 켜고 방향키 조작은 끈다. 둘 다 같은 포트로 `cmd`를 보내기 때문이다.
- 로봇 프로그램이 출력한 글은 `logs/run_<이름>.txt`에 남는다. 함께 켤 프로그램은 `config.yaml`의 `LAUNCH: PROGRAMS`에서 고른다.
- 예전 2D 화면은 `python -m sim --view 2d`로 켠다.

## 2모드 환경 (작업자 추종)
시뮬레이터는 2모드를 돌려 볼 **환경**만 제공한다. 추종은 `follower`, 상태 전환과 이동 명령은 `behavior_manager`가 해야 한다.
`config.yaml`의 `mode`를 `follow_worker`로 바꾸고 `시뮬레이터 실행.bat`을 켠다.

| 프로젝트 폴더에 있는 것 | 동작 |
|---|---|
| 둘 다 없음 | 방향키로 로봇을 움직인다. 앞뒤와 좌우로 회전 없이 움직일 수 있다 |
| `follower`만 | 자동으로 함께 켠다. 방향키로 움직이며 `follow_goal`이 맞는지 화면에서 본다 |
| `behavior_manager`도 | 함께 켜고 방향키를 끈다. 로봇이 스스로 움직인다 |

- 파란 고리 = `follow_goal`의 대상 작업자, 파란 네모 = `goal` 위치 (로봇 크기).
- 오른쪽 아래에 `state`의 `mode`, 대상 번호, `reason`이 나온다.
- 만드는 중인 코드는 `follower.py`나 `behavior_manager.py`를 `내 코드 실행.bat`에 끌어다 놓아도 된다.
- `작업자 교차` 버튼: 가장 멀리 떨어진 두 사람이 자리를 바꾸며 엇갈린다. 대상 전환을 시험할 때 쓴다. 두 명이 안 되면 채운다.
- 로봇이 라인에서 멀면 1차로 차량이 후방 카메라 화각을 벗어나 경고가 약해진다. 초속 0.3 m 차량으로 한 번씩 쟀을 때 라인까지 0.04 m에서는 3단계까지, 0.20 m에서는 1단계만 켜졌고, 0.37 m에서는 켜지지 않았다.

## 내 코드 돌려 보기
파이썬 파일을 **`내 코드 실행.bat`** 위로 끌어다 놓는다. 처음에는 `examples/parts_demo.py`로 해 본다.
로봇용 코드를 고치지 않아도 `sim/parts/`의 가상 부품이 실물 라이브러리 자리에 들어간다.

다른 사람이 만든 코드는 그 저장소를 다른 폴더에 통째로 받은 뒤, 실행할 파일을 끌어다 놓는다.
- 옵션을 받는 코드면 창에서 물어본다. 예: `run --source 0`. 없으면 그냥 Enter.
- `input()`을 쓰는 코드는 검은 창에 입력한다.
- 저장소의 맨 위 폴더(`.git`이나 `README.md`가 있는 폴더)에서 실행한 것처럼 동작한다. 옆 폴더의 모듈과 그 저장소의 `config.py`를 불러 쓴다.
- 실물에서 `python main/main.py`로 옆 폴더의 모듈을 부르려면 `PYTHONPATH=.`을 앞에 붙여야 할 수 있다. 시뮬레이터는 이것을 대신 해 준다.

터미널에서는 옵션을 파일 뒤에 적는다.
```
python tools/launch.py --code "C:\받은폴더\coordinate\coordinate.py" tune --source 0
```

| 코드에서 쓰는 것 | 시뮬레이터에서 |
|---|---|
| `Raspbot_Lib`의 `Ctrl_Car`, `Ctrl_Muto` | 바퀴가 돌아 로봇이 움직인다 |
| `mecanum`의 `drive`, `stop`, `bot`, `MOTOR`, `read_dist_mm` 등 | 교수님 자료(`raspbot_setup`)의 `mecanum.py`와 같게 움직인다 |
| `Ctrl_WQ2812_ALL`, `_Alone`, `_brightness_ALL`, `_brightness_Alone` | 로봇 뒤 LED 바의 색이 바뀐다 |
| `Ctrl_BEEP_Switch` | PC 스피커로 부저 소리가 난다 |
| `Ctrl_Ulatist_Switch`, `read_data_array(0x1b / 0x1a, 1)` | 앞 초음파 거리(mm)의 위 / 아래 바이트 |
| `gpiozero.DistanceSensor` | 우측 초음파 거리(m) |
| `cv2.VideoCapture(0)` | 전방 카메라 영상. 2번은 후방 (`config.yaml`의 `SIM: PARTS: REAR_VIDEO`) |
| `np.load("calib.npz")`, `calib_rear.npz` | 가상 전방, 후방 카메라의 보정값. 파일이 없어도 된다 |
| `picamera2.Picamera2` | 후방 카메라 영상 (`capture_array`) |

- `Raspbot_Lib`이나 `mecanum`을 쓰는 코드는 바퀴를 직접 돌리므로 `motor`, `sensors`, `alarm`을 켜지 않는다. 방향키도 듣지 않는다.
- 그때는 화면 오른쪽에 시작 위치에서 움직인 거리와 각도(`이동`)가 나오고, `R` 키를 누르면 로봇이 시작 위치로 돌아가 0부터 다시 잰다. `test_speed.py`처럼 거리를 재서 입력하는 코드는 이 값을 적으면 된다.
- 가상 모터로 잰 값(`PWM_MIN`, `PWM_PER_MPS_X` 등)은 가정한 모터 성능에서 나온 것이다. 실물 로봇에는 로봇에서 다시 잰 값을 넣는다.
- 카메라를 직접 여는 코드(불러 쓰는 파일 포함)를 돌리면 `camera`, `detector`는 켜지 않는다. 그동안은 시뮬레이터가 `detections`를 대신 보낸다.
- 카메라 영상은 3D 화면에서만 나온다.

팀의 `coordinate.py`, `test_gain.py`처럼 카메라로 라인을 찾는 코드는 이렇게 돌린다.
1. 시뮬레이터 창에서 `L`을 눌러 라인을 노란색으로 바꾼다. 이 코드들은 노란 테이프만 찾는다. 늘 노란색으로 켜려면 `config.yaml`의 `SIM: LINE_COLOR`를 `yellow`로 바꾼다.
2. 로봇을 마우스로 끌어 카메라가 보는 쪽에 라인이 길게 남게 한다. 전방은 트랙 왼쪽 끝, 후방은 오른쪽 끝에 둔다. `coordinate.py`는 카메라 앞에 라인이 약 0.65 m 넘게 보여야 찾으므로, 시작 위치에서는 전방 카메라로 찾지 못한다.
3. 로봇을 잡은 채 휠을 돌리면 로봇이 5도씩 돈다.

- 보정값은 `config.yaml`의 카메라 위치와 각도로 계산한다. 실물 로봇에는 쓸 수 없다. `calibrate` 명령을 돌려도 `calib.npz`를 저장하지 않는다 (로봇용 파일 보호).
- 파일이나 폴더 이름이 설계서의 프로그램 이름(`worker_tracker` 등)이면 그 프로그램 자리에 넣고 나머지와 함께 켠다.
- 실물처럼 바퀴는 마지막 명령을 계속 유지한다. 코드가 멈추라고 하지 않고 끝나면 로봇이 계속 간다.
- 서보, 리모컨, OLED, `LightShow`는 아직 없다. 바닥 라인 센서는 늘 "검은 선 없음"으로 답한다.
- 소리를 끄려면 `config.yaml`의 `SIM: PARTS: BUZZER_SOUND`를 `false`로 바꾼다.

## 터미널에서 실행하기
프로젝트 폴더에서 실행한다. 모두 `Ctrl+C`로 종료한다.
아래 `python`은 `.venv`의 파이썬이다 (윈도우: `.\.venv\Scripts\python.exe`).

## monitor.py: 채널 실시간 확인
```
python tools/monitor.py
python tools/monitor.py --channels workers,cmd
```
- 채널별 수신 주기(Hz), 마지막 수신 후 경과 시간, 마지막 값을 0.5초마다 보여준다.
- 빨간 줄: 0.5초 넘게 안 들어온 채널
- 노란 줄: 설계서 형식과 다른 메시지와 그 이유

## logger.py: 기록
```
python tools/logger.py
python tools/logger.py --frames
```
- `logs/YYYYMMDD_HHMMSS.jsonl`에 저장하고, 끝낼 때 채널별 개수를 출력한다.
- 한 줄 형식: `{"recv_t": 수신 시각, "channel": 채널명, "data": 원본 메시지}`
- 영상은 기본으로 빠진다. `--frames`를 주면 JPEG를 `logs/<기록 이름>_frames/`에 저장한다. 파일 이름은 `<채널>_<recv_t>.jpg`이다.
- VS Code의 정지 버튼으로 끄면 요약이 나오지 않는다. 터미널에서 `Ctrl+C`를 누른다.

## replay.py: 재생
```
python tools/replay.py logs/20261222_220000.jsonl
python tools/replay.py logs/20261222_220000.jsonl --speed 2.0 --loop
python tools/replay.py logs/20261222_220000.jsonl --channels odom,line_state,ultrasonic,detections
```
- 원래 포트로 보내므로 같은 채널을 보내는 프로그램(또는 sim)을 먼저 끈다. 켜져 있으면 어느 포트인지 알려주고 끝난다.
- **내 프로그램을 시험할 때는** 위 세 번째 예처럼 입력 채널만 재생한다. 예를 들어 worker_tracker를 켠 채 `workers`까지 재생하면 포트가 겹친다.
- `t`는 현재 시각에 맞춰 바뀐다. 나머지 값은 기록 그대로다.
- **`cmd`는 기본으로 보내지 않는다.** `--channels cmd`처럼 직접 적으면 보내며, 이때 실물 로봇이 움직일 수 있다.
- 배속을 쓰면 계산되는 속도도 달라진다(2배속이면 속도 2배, TTC 절반). 판단 로직은 1배속으로 시험한다.
- 영상은 재생하지 않는다.

## keyboard_cmd.py: 키보드로 로봇 움직이기
```
python tools/keyboard_cmd.py
```
- 창을 클릭한 뒤 방향키, `Q`/`E`(회전)를 누른다.
- 2D 화면이나 `--headless`일 때 쓴다. 3D 화면은 창에서 바로 방향키를 쓴다.
- behavior_manager, 3D 화면의 방향키와 같은 포트를 쓰므로 동시에 켤 수 없다.

## pi_run.py: Pi 5 성능으로 돌려 보기 (윈도우 전용)
**`Pi 성능으로 실행.bat`**을 두 번 클릭하면 3D 시뮬레이터와 함께 켜진다. 터미널에서는 이렇게 쓴다.
```
python tools/pi_run.py
python tools/pi_run.py tools/logger.py
```
- 직접 쓸 때는 시뮬레이터를 `python -m sim --real motor,sensors,alarm`처럼 켜서 포트가 겹치지 않게 한다.
- `config.yaml`의 `PI: PROGRAMS` 중 폴더(`이름/__main__.py`)가 만들어진 것을 자동으로 함께 실행한다.
- 켤 때마다 약 2~5초 동안 PC 속도를 재서 Pi 5 속도에 맞춘다. 코어 2개와 메모리 6GB 안에서만 돈다.
- **Pi CPU**: Pi 코어 하나를 꽉 쓰면 100%. 빨간 줄은 한도에 가깝거나, 설계서 주기를 못 지키거나, 꺼진 프로그램이다.
- 프로그램이 출력한 글은 `logs/pi_<이름>.txt`에 남는다.
- **실제 Pi가 생기면** Pi에서 `python tools/pi_run.py --bench`를 실행해 나온 값을 `PI: BENCH`에 적는다. 지금 값은 추정이다.
- `camera`와 `detector`는 성능 제한 없이 켠다(`PI: OUTSIDE`). YOLO는 로봇에서 AI HAT+가 맡기 때문이다. 대신 처리량과 지연을 `PI: DETECTOR_FPS`, `DETECT_LATENCY`에 맞춘다.
- 발열, 전원 부족, 카메라 영상 처리, AI HAT의 실제 속도는 재현하지 못한다. 최종 확인은 실물에서 한다.

설정값은 `config.yaml`의 `MONITOR`, `LOGGER`, `REPLAY`, `KEYBOARD_CMD`, `PI`에 있다.
