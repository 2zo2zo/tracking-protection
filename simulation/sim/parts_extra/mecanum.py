"""PC용 가상 mecanum. 실물 로봇에서는 raspbot_setup의 mecanum.py를 쓰므로 이 파일을 쓰지 않는다.

함수 이름, 부호, 계산을 raspbot_setup/files/examples/mecanum.py와 같게 했다.
실행하는 코드 쪽에 mecanum.py가 있으면 그 파일이 먼저 쓰인다 (sim/run_code.py).
"""
import atexit

from Raspbot_Lib import Raspbot

bot = Raspbot()
MOTOR = {"FL": 0, "RL": 1, "FR": 2, "RR": 3}
REG_DIST_H, REG_DIST_L, REG_LINE = 0x1B, 0x1A, 0x0A
LINE_ORDER = [1, 0, 2, 3]


def _set(wheel, v):
    bot.Ctrl_Muto(MOTOR[wheel], int(max(-255, min(255, v))))


def drive(vx, vy=0, wz=0):
    """vx 앞 +, vy 왼쪽 +, wz 반시계 +. 단위는 m/s가 아니라 PWM(-255~255)."""
    _set("FL", vx - vy - wz)
    _set("FR", vx + vy + wz)
    _set("RL", vx + vy - wz)
    _set("RR", vx - vy + wz)


def stop():
    drive(0, 0, 0)


def servo(sid, angle):
    angle = int(max(0, min(180, angle)))
    bot.Ctrl_Servo(sid, min(angle, 110) if sid == 2 else angle)


def ultrasonic(on=True):
    bot.Ctrl_Ulatist_Switch(1 if on else 0)


def read_dist_mm():
    """앞 초음파 거리(mm). ultrasonic(True)를 먼저 불러야 한다."""
    hi, lo = bot.read_data_array(REG_DIST_H, 1), bot.read_data_array(REG_DIST_L, 1)
    return (hi[0] << 8) | lo[0] if hi and lo else None


def read_line():
    """바닥 라인 센서 [왼쪽 -> 오른쪽], 1 = 검은 선 위. 가상 트랙에는 검은 선이 없어 늘 0이다."""
    r = bot.read_data_array(REG_LINE, 1)
    if not r:
        return None
    on = [1 - ((r[0] >> k) & 1) for k in (3, 2, 1, 0)]
    return [on[i] for i in LINE_ORDER]


def _stop_at_exit():
    try:
        stop()
    except OSError:     # 시뮬레이터가 먼저 꺼졌으면 멈출 바퀴도 없다
        pass


atexit.register(_stop_at_exit)
