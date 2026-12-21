# 신승훈 : 측면추돌방지(끼어들기 : 외부)
"""Offline kinematic prototype only. No physical robot control."""
from dataclasses import dataclass
import numpy as np

if __package__:
    from .target_position import calculate_target
else:
    from target_position import calculate_target

DT = .1
VMAX = .5
GUARD_Y = 2.65
# Body footprint 2.0 x 0.4 m; worker radius .2, clearance .15.
HALF = np.array([1., .2])
EXPANDED = HALF + .35
NORMAL_LANE_Y = 1.7

@dataclass
class CutinResult:
    cmd: np.ndarray
    target: np.ndarray
    mode: int
    takeover: bool
    resume: bool
    alarm: bool
    reason: str

def swept_clear(relative0, relative1):
    """Segment vs conservatively expanded axis-aligned rectangle."""
    lo, hi = 0., 1.
    d = relative1-relative0
    for j in range(2):
        if abs(d[j]) < 1e-12:
            if abs(relative0[j]) > EXPANDED[j]:
                return True
        else:
            a,b = sorted(((-EXPANDED[j]-relative0[j])/d[j],
                          (EXPANDED[j]-relative0[j])/d[j]))
            lo,hi = max(lo,a), min(hi,b)
            if lo>hi: return True
    return False

class CutinSide:
    def __init__(self):
        self.active = False
        self.fault = False

    def update(self, worker, robot, velocity, predicted, request, clear, stop,
               area_clear=True, dt=DT):
        try:
            p,r,v,f = map(lambda a:np.asarray(a,dtype=float), (worker,robot,velocity,predicted))
            dt = float(dt)
            valid = (all(a.shape == (2,) for a in (p,r,v,f))
                     and np.isfinite(np.r_[p,r,v,f,dt]).all())
        except (ValueError, TypeError, OverflowError):
            r = np.full(2, np.nan)
            valid = False
        if r.shape != (2,) or not np.isfinite(r).all():
            r = np.full(2, np.nan)
        def result(mode, reason, cmd=None, target=None):
            return CutinResult(np.zeros(2) if cmd is None else cmd,
                               r.copy() if target is None else target,
                               mode, mode != 0, mode == 3, mode in (1,2,4), reason)
        if stop or not area_clear or not valid or not 0<dt<=.2:
            if self.active: self.fault=True
            return result(4,"input_or_area_invalid")
        if self.active and clear and not request:
            self.active=False
            self.fault=False
            return result(3,"release_to_lane_reacquisition")
        if request:
            self.active=True
        if not self.active:
            return result(0,"normal_handoff")
        if self.fault:
            return result(4,"latched_stop")
        # Fixed heading, constant-road boundary. Final edge y=3.
        target = calculate_target(p, f)
        if (not .35<=r[1]<=GUARD_Y+1e-9 or
                max(p[1],p[1]+max(0.,v[1])*.5)>=GUARD_Y-EXPANDED[1]):
            self.fault=True
            return result(4,"insufficient_guard_space",target=target)
        # Travel first laterally at current longitudinal position, then align.
        # Near guard line keep x tracking. This is a simple two-stage planner.
        if abs(target[1]-r[1])>.08:
            waypoint=np.array([r[0],target[1]])
        else:
            waypoint=target
        if v[1]>.05:
            eta=(abs(target[1]-r[1])+abs(target[0]-r[0]))/VMAX+.3
            time_to_boundary=(3.-.2-p[1])/v[1]
            if eta>=time_to_boundary:
                self.fault=True
                return result(4,"insufficient_time",target=target)
        cmd=2.0*(waypoint-r)
        mag=np.linalg.norm(cmd)
        if mag>VMAX: cmd*=VMAX/mag
        next_r=r+cmd*dt
        if not .35<=next_r[1]<=GUARD_Y+1e-9 or not swept_clear(p-r,p+v*dt-next_r):
            self.fault=True
            return result(4,"predicted_clearance_violation",target=target)
        mode=2 if np.linalg.norm(target-r)<=.12 else 1
        return result(mode,"guard_hold" if mode==2 else "guard_move",cmd,target)






# 12.17 최초 생성
