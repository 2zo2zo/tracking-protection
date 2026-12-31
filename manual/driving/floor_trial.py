"""실차 시험의 시간 감시, 동기화와 모터 입출력."""
from threading import Event, Lock, Thread
from time import monotonic

if __package__:
    from .PPC import FloorControl, floor_preview, yaw_command
    from .motor_command import motor_command
else:
    from PPC import FloorControl, floor_preview, yaw_command
    from motor_command import motor_command


# 기존 호출자가 명시적으로 넘긴 None은 유효하지 않은 명령이다.
_COMPUTE = object()


class FloorTrial(FloorControl):
    def __init__(self, motor, clock=monotonic, **options):
        super().__init__(**options)
        self.motor = motor
        self.clock = clock
        self.lock = Lock()
        self.closed = Event()
        self._brake()
        self.monitor = Thread(target=self._watch, daemon=True)
        self.monitor.start()

    def _brake(self):
        if self.motor is not None:
            self.motor.stop()

    def _drive(self):
        if self.motor is not None:
            self.motor.drive(*self.command)

    def arm(self):
        with self.lock:
            if self.status == "SPACE to arm" and not self.closed.is_set():
                self._begin(self.clock())

    def _watch(self):
        # 영상 수신이나 추론이 멈춰도 별도로 시간 제한을 검사한다.
        try:
            while not self.closed.wait(.01):
                with self.lock:
                    self._expire(self.clock())
        finally:
            self.closed.set()

    def update(self, position, captured_at, command=_COMPUTE, *, missed=False,
               switched=False, yaw_error=None, lateral_only=False):
        """전방·좌측 거리(m)와 각도 오차(도)를 받아 상태와 (vx, vy, wz) 명령을 반환한다."""
        if command is _COMPUTE:
            result = floor_preview(position, captured_at=captured_at, now=self.clock(),
                                   cfg=self.cfg, lateral_only=lateral_only,
                                   allow_reverse=self.allow_reverse)
            command = (motor_command(result, allow_reverse=self.allow_reverse)
                       if result.state == "FOLLOW" else None)
        with self.lock:
            if self.closed.is_set():
                raise RuntimeError("모터 감시 종료")
            return self._step(position, captured_at, command, self.clock(),
                              missed=missed, switched=switched, yaw_error=yaw_error)

    def close(self):
        self.closed.set()
        with self.lock:
            self._stop("END")
        self.monitor.join()
