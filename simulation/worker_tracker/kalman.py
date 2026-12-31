"""등속 모델 칼만필터. 상태 [px, py, vx, vy], 측정 [px, py]. 단위 m, m/s."""
import numpy as np

H = np.eye(2, 4)


class ConstantVelocityKalman:
    def __init__(self, x, y, t, pos_noise, accel_noise, init_speed_std, R=None):
        """R = 처음 위치의 오차 공분산(2x2). 없으면 pos_noise를 쓴다."""
        self.t = t
        self.x = np.array([x, y, 0.0, 0.0])
        self.R = np.eye(2) * pos_noise ** 2
        self.P = np.diag([0.0, 0.0] + [init_speed_std ** 2] * 2)
        self.P[:2, :2] = self.R if R is None else R
        self.q = accel_noise ** 2

    def predict(self, t):
        """상태를 시각 t로 옮긴다. 이미 지난 시각이면 그대로 둔다."""
        dt = t - self.t
        if dt <= 0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self.q * G @ G.T
        self.t = t

    def update(self, x, y, R=None):
        """predict로 측정 시각까지 옮긴 뒤 부른다. R = 이 측정의 오차 공분산. 없으면 pos_noise를 쓴다."""
        K = self.P @ H.T @ np.linalg.inv(H @ self.P @ H.T + (self.R if R is None else R))
        self.x = self.x + K @ (np.array([x, y]) - H @ self.x)
        self.P = (np.eye(4) - K @ H) @ self.P

    def gate(self, x, y, R):
        """측정 (x, y)가 예상 위치에서 벗어난 정도 (마할라노비스 거리의 제곱). 예측과 측정이 부정확할수록 작다."""
        d = np.array([x, y]) - self.x[:2]
        return float(d @ np.linalg.solve(self.P[:2, :2] + R, d))

    def hold(self, t, point):
        """시각 t에 측정 위치 point에 멈춰 있는 것으로 본다."""
        self.predict(t)
        self.update(*point)
        self.x[2:] = 0.0

    def vy_std(self):
        """vy 추정값의 표준편차. 막 만든 추적은 크고, 탐지가 쌓일수록 작아진다."""
        return float(self.P[3, 3]) ** 0.5

    def y_std_at(self, t):
        """시각 t의 예상 y의 표준편차. 속도 오차와 걸음의 변화 때문에 먼 미래일수록 크다."""
        dt = max(0.0, t - self.t)
        return float(self.P[1, 1] + 2 * dt * self.P[1, 3] + dt ** 2 * self.P[3, 3] + self.q * dt ** 4 / 4) ** 0.5

    def state_at(self, t):
        """시각 t의 예상 (x, y, vx, vy). 내부 상태는 바꾸지 않는다."""
        px, py, vx, vy = map(float, self.x)
        dt = max(0.0, t - self.t)
        return px + vx * dt, py + vy * dt, vx, vy
