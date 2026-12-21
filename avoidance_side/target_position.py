"""Guard target candidate in a common fixed road frame; offline only."""
import numpy as np


def calculate_target(measured, predicted, line_point=(0., 2.),
                     inward_normal=(0., -1.), guard_offset=.65):
    p = np.asarray(measured, dtype=float)
    f = np.asarray(predicted, dtype=float)
    line = np.asarray(line_point, dtype=float)
    n = np.asarray(inward_normal, dtype=float)

    if (any(a.shape != (2,) for a in (p, f, line, n))
            or not np.isfinite(np.r_[p, f, line, n, guard_offset]).all()
            or np.linalg.norm(n) < 1e-9 or guard_offset <= 0):
        raise ValueError("Invalid target inputs")

    n = n / np.linalg.norm(n)
    lead = p + .15 * (f - p)
    distance = float(n @ (lead - line))
    return lead - (distance + guard_offset) * n
