# 오른쪽 초음파 센서 읽기 (라즈베리파이 GPIO에 직접 연결. 확장보드에 연결된 것은 앞 초음파)

TRIG, ECHO = 23, 24      # BCM 번호
MAX_DIST = 4.0           # 이 거리 이상은 못 잰 것으로 봄 [m]


class Ultrasonic:
    """만들면 센서가 켜지고, read()로 거리를 읽음. 끝나면 close()."""
    def __init__(self):
        from gpiozero import DistanceSensor     # 로봇에만 있음 (PC에서는 여기서 에러 → CutIn에 가짜 센서를 넘길 것)
        # 최근 3번의 가운데 값 사용. partial=True: 센서가 답이 없어도 read()가 멈춰서 기다리지 않음
        self._sensor = DistanceSensor(echo=ECHO, trigger=TRIG, max_distance=MAX_DIST, queue_len=3, partial=True)

    def read(self):
        """로봇 오른쪽 면에서 물체까지 거리 [m]. 못 읽으면 None."""
        d = self._sensor.distance
        return d if 0 < d < MAX_DIST - 0.01 else None

    def close(self):
        self._sensor.close()
