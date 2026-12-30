"""Guard target must fit entirely on the work side of the lane boundary."""
import math

def calculate_target(worker, line_y, road_side, robot_width, worker_radius,
                     margin, allowance, *, fixed_y=None,
                     worker_clearance=0.0):
    if road_side not in (-1,1):
        raise ValueError("road_side must be +1 or -1")
    x, y = map(float, worker)
    values = (x, y, line_y, robot_width, worker_radius, margin, allowance,
              worker_clearance)
    if (not all(map(math.isfinite, values)) or robot_width <= 0
            or min(worker_radius, margin, allowance, worker_clearance) < 0):
        raise ValueError("invalid geometry")
    d = road_side*(line_y-y)
    half = robot_width/2
    # Depth measured into work region from line; two independent clearances.
    lo = half+margin+allowance
    hi = d-worker_radius-half-margin-allowance-worker_clearance
    if hi < lo:
        return None
    if fixed_y is not None:
        # Y is the chassis position recorded on guard entry, NOT a new
        # lateral target. The entire robot must fit at that fixed position.
        fixed_y = float(fixed_y)
        depth = road_side*(line_y-fixed_y)
        if not math.isfinite(depth) or not lo-1e-9 <= depth <= hi+1e-9:
            return None
        return x, fixed_y
    # Geometry helper retained for pre-positioning/analysis only.
    depth = (lo+hi)/2
    return (x, line_y-road_side*depth)
