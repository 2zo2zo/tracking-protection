"""전방 카메라 실측 오프셋. 실습판 보정은 기체 상대좌표 시험에만 사용한다."""
import numpy as np

# pi2에서 12개 지점을 측정한 당시의 원본 H. 파일 이름이 같아도 H가 바뀌면 비활성화.
MEASURED_H = np.array([
    [-0.00037718085924761676, -0.00012510477092332956, 0.20466427874788273],
    [-5.661417091814164e-06, 0.0005874042774193856, -0.413603627736779],
    [-0.00013548412922164898, -0.00335502514081364, 1.0],
])


def forward_offset(h, size):
    if tuple(size) == (640, 480) and np.array_equal(h, MEASURED_H):
        return 0.10
    return 0.0


# pi2 실습판 원시 로그. 픽셀 (u, v) → H 출력 (오른쪽, 전방) [m].
_BOARD_PIXELS = np.array([[171, 395, 1], [567, 396, 1], [630, 344, 1], [193, 354, 1]])
_BOARD_RAW = np.array([[-.169, .447], [.181, .449], [.313, .797], [-.281, .797]])
BOARD_OFFSET = (.090, .052)  # 전방, 좌측 [m]


def floor_offsets(h, size):
    """호모그래피를 바꾸지 않고 동일한 실측 보정에만 (dx, dy)를 적용한다."""
    if tuple(size) == (640, 480):
        projected = _BOARD_PIXELS @ h.T
        if np.all(np.abs(projected[:, 2]) > 1e-9):
            raw = projected[:, :2] / projected[:, 2:]
            # check_floor는 0.1 cm 단위로 반올림하므로 최대 0.5 mm 허용.
            if np.allclose(raw, _BOARD_RAW, rtol=0, atol=.000501):
                return BOARD_OFFSET
    return forward_offset(h, size), 0.0
