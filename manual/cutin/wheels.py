# 끼어들기 명령 → 바퀴 속도 → 모터값 (속도 조절은 config.py의 LOW_PWM, FAST_PWM, SIDE_PWM)

import math

from .command import valid
from .config import FAST_PWM, FAST_SPEED, LOOKAHEAD, LOW_PWM, NORMAL_SPEED, PSI_GAIN, PSI_MAX, SIDE_PWM


def wheel_speeds(tx, dy, speed, psi, gain=PSI_GAIN):
    """차선 기준 목표 방향(앞 tx, 왼쪽 dy)과 속도 → 바퀴 속도 [m/s] (좌전, 좌후, 우전, 우후). gain = 회전 세기."""
    dist = math.hypot(tx, dy)
    if speed == 0 or dist < 1e-6:
        return [0.0] * 4
    lx, ly = speed * tx / dist, speed * dy / dist
    vx = math.cos(psi) * lx + math.sin(psi) * ly          # 차선 기준 → 로봇 기준
    vy = -math.sin(psi) * lx + math.cos(psi) * ly
    w = max(-PSI_MAX, min(PSI_MAX, -gain * psi))
    return [vx - vy - w, vx + vy - w, vx + vy + w, vx - vy + w]


def wheel_pwm(speeds):
    """바퀴 속도 [m/s] 4개 → 모터값 4개 (-255~255, Ctrl_Muto 순서). 옆걸음은 SIDE_PWM, 나머지는 LOW_PWM 기준.
    NORMAL_SPEED보다 빠르면 실측한 두 점(LOW_PWM, FAST_PWM)을 잇는 직선으로 구함 (모터값을 2배로 해도 속도는 2배가 안 됨)."""
    fl, rl, fr, rr = speeds
    sideways = abs(-fl + rl + fr - rr) > 0.8 * abs(fl + rl + fr + rr)      # 45도 대각선도 옆걸음으로 봄
    top, rate = abs(fl + rl + fr + rr) / 4, (SIDE_PWM if sideways else LOW_PWM) / NORMAL_SPEED
    if not sideways and top > NORMAL_SPEED and FAST_SPEED > NORMAL_SPEED:
        rate = (LOW_PWM + (top - NORMAL_SPEED) * (FAST_PWM - LOW_PWM) / (FAST_SPEED - NORMAL_SPEED)) / top
    pwm = [v * rate for v in speeds]
    k = min(1.0, 255 / max(1.0, *map(abs, pwm)))          # 255를 넘으면 네 바퀴를 같은 비율로 줄임 (방향 유지)
    return [round(v * k) for v in pwm]


def motor_values(cmd, robot_y, psi=0.0, gain=PSI_GAIN):
    """update()의 명령 → 모터값 4개 (좌전, 좌후, 우전, 우후). psi = 로봇이 차선에서 왼쪽으로 틀어진 각도 [rad] (cut.straight면 0).
    목표 x가 0이면 옆으로만, 음수면 뒤로, 양수면 앞으로 가면서 막는 줄을 유지. 정지 명령이면 모두 0."""
    if cmd.speed == 0 or cmd.target_y is None or not valid(robot_y):
        return [0] * 4
    tx = LOOKAHEAD if cmd.target_x is None else cmd.target_x
    return wheel_pwm(wheel_speeds(tx, cmd.target_y - robot_y, cmd.speed, psi, gain))
