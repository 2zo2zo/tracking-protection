"""Guard target must fit entirely on the work side of the lane boundary."""
import math

def calculate_target(worker, line_y, road_side, robot_width, worker_radius,
                     margin, allowance):
    if road_side not in (-1,1):
        raise ValueError("road_side must be +1 or -1")
    x, y = map(float, worker)
    values = (x,y,line_y,robot_width,worker_radius,margin,allowance)
    if not all(map(math.isfinite, values)) or robot_width <= 0 or min(worker_radius,margin,allowance)<0:
        raise ValueError("invalid geometry")
    d = road_side*(line_y-y)
    half = robot_width/2
    # Depth measured into work region from line; two independent clearances.
    lo = half+margin+allowance
    hi = d-worker_radius-half-margin-allowance
    if hi < lo:
        return None
    depth = (lo+hi)/2
    return (x, line_y-road_side*depth)
