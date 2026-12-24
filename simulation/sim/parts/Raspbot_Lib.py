"""PC용 가상 Raspbot_Lib. 실물 로봇에는 제조사의 Raspbot_Lib이 설치되어 있어 이 파일을 쓰지 않는다.

함수 이름과 인자는 공개된 비공식 문서를 따랐다. 제조사 파일과 다르면 여기를 고친다.
"""
from sim.board import ask, load_config     # config로 부르면 실행하는 코드의 config.py와 섞인다

# 색 번호: 빨강, 초록, 파랑, 노랑, 보라, 청록, 하양, 꺼짐
COLORS = ((255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 0), (255, 0, 255), (0, 255, 255),
          (255, 255, 255), (0, 0, 0))


class Raspbot:
    def __init__(self):
        self._buzzer_on = load_config()["BOARD"]["BUZZER_ON"]

    # 모터: 0 왼쪽 앞, 1 왼쪽 뒤, 2 오른쪽 앞, 3 오른쪽 뒤
    def Ctrl_Car(self, motor_id, motor_dir, motor_speed):
        """motor_dir 0 = 앞, 1 = 뒤. motor_speed 0~255."""
        speed = max(0, min(255, int(motor_speed)))
        ask("motor", id=int(motor_id), speed=-speed if motor_dir else speed)

    def Ctrl_Muto(self, motor_id, motor_speed):
        """motor_speed -255~255. 양수 = 앞."""
        ask("motor", id=int(motor_id), speed=int(motor_speed))

    def Ctrl_Servo(self, servo_id, angle):
        """전방 카메라 받침 서보. 1 = 좌우, 2 = 위아래. angle 0~180, 90이 처음 각도."""
        ask("servo", id=int(servo_id), angle=int(angle))

    # LED 바
    def Ctrl_WQ2812_ALL(self, state, color):
        ask("led", n=None, rgb=COLORS[color] if state else (0, 0, 0))

    def Ctrl_WQ2812_Alone(self, number, state, color):
        ask("led", n=int(number), rgb=COLORS[color] if state else (0, 0, 0))

    def Ctrl_WQ2812_brightness_ALL(self, R, G, B):
        ask("led", n=None, rgb=(R, G, B))

    def Ctrl_WQ2812_brightness_Alone(self, number, R, G, B):
        ask("led", n=int(number), rgb=(R, G, B))

    # 부저, 초음파, 리모컨
    def Ctrl_BEEP_Switch(self, state):
        ask("beep", on=int(state) == self._buzzer_on)

    def Ctrl_Ulatist_Switch(self, state):
        ask("front_us", on=bool(state))

    def Ctrl_IR_Switch(self, state):
        """리모컨은 시뮬레이터에 없다."""

    def read_data_array(self, reg, length):
        """0x1b, 0x1a = 앞 초음파 거리(mm)의 위, 아래 바이트."""
        return ask("read", reg=int(reg), n=int(length))
