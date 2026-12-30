# 한 축 칼만 필터 (작업자 추적용)


class Kalman1D:
    """한 축 칼만 필터. 상태 = [위치 p, 속도 v], 등속 모델, 측정 = 위치."""
    def __init__(self, p, r):
        self.p, self.v = p, 0.0
        self.P = [[r, 0.0], [0.0, 0.5]]       # 초기 속도 분산 0.5 (coordinate KalmanTrack과 같음)

    def predict(self, dt, q_acc):
        (a, b), (c, d) = self.P
        q = q_acc * q_acc
        self.p += self.v * dt
        self.P = [[a + dt * (b + c) + dt * dt * d + q * dt ** 4 / 4, b + dt * d + q * dt ** 3 / 2],
                  [c + dt * d + q * dt ** 3 / 2, d + q * dt * dt]]

    def innov(self, z, r):
        """(측정 − 예측, 그 분산 S)."""
        return z - self.p, self.P[0][0] + r

    def update(self, z, r):
        e, S = self.innov(z, r)
        (a, b), (c, d) = self.P
        k0, k1 = a / S, c / S                 # 칼만 이득
        self.p += k0 * e
        self.v += k1 * e
        self.P = [[a - k0 * a, b - k0 * b], [c - k1 * a, d - k1 * b]]
