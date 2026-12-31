"""PC용 가상 gpiozero. 우측 초음파(DistanceSensor)만 있다. 핀 번호는 확인하지 않는다."""
from sim.board import ask


class DistanceSensor:
    def __init__(self, echo=None, trigger=None, *, queue_len=9, max_distance=1, threshold_distance=0.3,
                 partial=False, pin_factory=None):
        self.max_distance = max_distance
        self.threshold_distance = threshold_distance

    @property
    def distance(self):
        """거리(m). 걸린 물체가 없거나 max_distance보다 멀면 max_distance."""
        d = ask("right")
        return self.max_distance if d is None else min(d, self.max_distance)

    @property
    def value(self):
        return self.distance / self.max_distance

    @property
    def in_range(self):
        return self.distance < self.threshold_distance

    def close(self):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
