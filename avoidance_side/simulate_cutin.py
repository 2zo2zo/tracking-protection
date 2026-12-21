"""Offline kinematic integration of prediction_side, target_position and cutin_side.

Run beside those modules. The normal-driving plant is a placeholder for LKAS:
0.1 m/s in X before the first RELEASE, stationary afterwards until takeover.
No physical robot commands are sent.
"""
from dataclasses import dataclass
import argparse
import csv
from pathlib import Path
import numpy as np

if __package__:
    from .prediction_side import PredictionSide
    from .cutin_side import CutinSide
else:
    from prediction_side import PredictionSide
    from cutin_side import CutinSide

DT = 0.1
RISK_LINE = 2.0
ROAD_LINE = 3.0
LKAS_LINE = 1.7
HALF = np.array([1.0, 0.2])
WORKER_RADIUS = 0.2
MIN_MARGIN = 0.15
MAX_HOLD_ERROR = 0.12
NAMES = ("NORMAL", "CUT_IN", "HOLD", "RELEASE", "STOP")
CASES = {f"TC{i:02d}": name for i, name in enumerate([
    "Nominal risk approach", "Rapid risk approach", "Normal movement",
    "Guard tracking", "Repeated risk approach", "Detection loss",
    "Worker ID change", "Obstacle blocked input", "Position noise",
    "Position outlier"], 1)}


@dataclass
class Scenario:
    name: str
    t: np.ndarray
    truth: np.ndarray
    measured: np.ndarray
    detected: np.ndarray
    ids: np.ndarray
    area: np.ndarray


def make_scenario(case, seed=42):
    """TC01/02 from saved init_cutin.m; others reconstructed from prior test descriptions."""
    if case not in CASES:
        raise ValueError(f"Unknown scenario: {case}")
    T = 40 if case == "TC05" else 30 if case == "TC04" else 20
    t = np.arange(int(round(T / DT)) + 1) * DT
    x = .1 * t
    y = np.interp(t, [0, 2, 7, 10, 12, 18.08, 20],
                  [.5, .5, 1.75, 2.02, 2.02, .5, .5])
    if case == "TC02":
        x = .2 * t
        y = np.interp(t, [0, 2, 6, 8, 12, 20], [.5, .5, 2.5, 2.5, .5, .5])
    elif case == "TC03":
        y = np.full_like(t, .5)
    elif case == "TC04":
        y = np.interp(t, [0, 2, 7, 20, 30], [.5, .5, 1.75, 1.75, .5])
    elif case == "TC05":
        cycle = np.mod(t, 20)
        y = np.interp(cycle, [0, 2, 7, 10, 12, 18.08, 20],
                      [.5, .5, 1.75, 2.02, 2.02, .5, .5])
    truth = np.column_stack((x, y))
    measured = truth.copy()
    detected = np.ones(len(t), dtype=bool)
    ids = np.ones(len(t), dtype=int)
    area = np.ones(len(t), dtype=bool)
    if case == "TC06":
        detected[(t >= 10.5) & (t < 11.5)] = False
    elif case == "TC07":
        ids[t >= 10.5] = 2
    elif case == "TC08":
        area[(t >= 7.5) & (t < 8.5)] = False
    elif case == "TC09":
        measured += np.random.default_rng(seed).normal(0, .03, truth.shape)
    elif case == "TC10":
        measured[int(round(10.5 / DT))] += [1., 1.]
    return Scenario(case, t, truth, measured, detected, ids, area)


def worker_gap(worker, robot):
    """Signed distance between a worker disk and axis-aligned robot rectangle."""
    q = np.abs(worker - robot) - HALF
    return float(np.linalg.norm(np.maximum(q, 0)) + min(np.max(q), 0) - WORKER_RADIUS)


def run(case="TC01", seed=42):
    s = make_scenario(case, seed)
    pred, cut = PredictionSide(), CutinSide()
    r = np.array([2., LKAS_LINE])
    released = False
    rows = []
    for k, t in enumerate(s.t):
        p = s.measured[k]
        q = pred.update(p, t, int(s.ids[k]), t, detected=bool(s.detected[k]))
        c = cut.update(p, r, q.worker_velocity, q.predicted_pos,
                       q.cutin_request, q.clear_confirmed, q.stop_request,
                       area_clear=bool(s.area[k]), dt=DT)
        # Match the saved MATLAB plant: no simulated LKAS reacquisition.
        cmd = np.zeros(2)
        if c.mode == 3:
            released = True
        if c.mode in (1, 2):
            cmd = c.cmd.copy()
        elif c.mode == 0 and not released:
            cmd = np.array([.1, 0.])
        wg = worker_gap(s.truth[k], r)
        rg = ROAD_LINE - (r[1] + HALF[1])
        track = float(np.linalg.norm(c.target - r)) if c.mode in (1, 2) else np.nan
        valid = bool(np.isfinite(np.r_[s.truth[k], r, cmd, wg, rg]).all()
                     and (c.mode not in (1, 2) or np.isfinite(track)))
        rows.append(dict(time=float(t), worker_x=s.truth[k,0], worker_y=s.truth[k,1],
                         measured_x=p[0], measured_y=p[1], robot_x=r[0], robot_y=r[1],
                         target_x=c.target[0], target_y=c.target[1],
                         vx=cmd[0], vy=cmd[1], mode=c.mode, alarm=int(c.alarm),
                         reason=c.reason, prediction_reason=q.reason,
                         prediction_valid=int(q.valid), request=int(q.cutin_request),
                         clear=int(q.clear_confirmed), stop_request=int(q.stop_request),
                         detected=int(s.detected[k]), worker_id=int(s.ids[k]),
                         area_clear=int(s.area[k]), fault=int(cut.fault),
                         worker_gap=wg, road_gap=rg, tracking_error=track,
                         collision=int(wg <= 0),
                         boundary_violation=int(rg < -1e-9 or r[1]-HALF[1] < -1e-9),
                         valid=int(valid), margin_ok=int(wg >= MIN_MARGIN-1e-9
                                                       and rg >= MIN_MARGIN-1e-9)))
        if k + 1 < len(s.t):
            r = r + cmd * DT
    return s, rows


def save_csv(rows, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def visualize(s, rows, animate=False, save=None):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Circle
    from matplotlib.animation import FuncAnimation
    values = lambda key: np.array([r[key] for r in rows])
    t, mode = values("time"), values("mode")
    wx, wy, rx, ry = (values(k) for k in ("worker_x", "worker_y", "robot_x", "robot_y"))
    tx, ty = values("target_x"), values("target_y")
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), layout="constrained")
    ax, modes, gaps, err = axes.flat
    ax.axhspan(0, RISK_LINE, color="#d7f8d9")
    ax.axhspan(RISK_LINE, ROAD_LINE, color="#ffdddd")
    ax.axhspan(ROAD_LINE, 5, color="#bcbcbc")
    ax.axhline(RISK_LINE, color="red", ls="--", label="Risk line")
    ax.axhline(ROAD_LINE, color="black", label="Road boundary")
    ax.axhline(LKAS_LINE, color="royalblue", ls="--", label="LKAS reference")
    ax.set(xlim=(min(wx.min(),rx.min())-1.5, max(wx.max(),rx.max())+1.5),
           ylim=(0,5), xlabel="Longitudinal X (m)", ylabel="Lateral Y (m)")
    ax.set_aspect("equal", adjustable="box")
    wp, = ax.plot([], [], "--", color="#c08a00", label="Worker")
    rp, = ax.plot([], [], "--", color="#2065ca", label="Robot")
    marker, = ax.plot([], [], "rx", ms=9)
    body = Rectangle((0,0), 2,.4, fc="#2065ca", ec="black")
    person = Circle((0,0), WORKER_RADIUS, fc="#ffdc00", ec="black")
    ax.add_patch(body); ax.add_patch(person)
    ax.legend(loc="lower left", fontsize=8)
    info = ax.text(.02,.98,"",transform=ax.transAxes,va="top",fontsize=9,
                   bbox=dict(facecolor="white",alpha=.85))
    modes.step(t,mode,where="post",label="Mode")
    modes.set(yticks=range(5),yticklabels=NAMES,ylim=(-.4,4.4),title="Driving mode")
    alarm_ax = modes.twinx()
    alarm_ax.step(t,values("alarm"),where="post",color="#d9822b",alpha=.7,label="Alarm")
    alarm_ax.set(yticks=[0,1],ylim=(-.2,1.2),ylabel="Alarm")
    gaps.plot(t,values("worker_gap"),label="Worker gap")
    gaps.plot(t,values("road_gap"),label="Road gap")
    gaps.axhline(MIN_MARGIN,ls="--",color="red",label="Required margin")
    gaps.axhline(0,color="gray",lw=.7)
    gaps.set(title="Sampled distances",ylabel="Distance (m)")
    gaps.legend(fontsize=8)
    err.plot(t,values("tracking_error"),label="Tracking error")
    err.axhline(MAX_HOLD_ERROR,ls="--",color="red",label="HOLD limit")
    err.set(title="Target tracking error",ylabel="Error (m)")
    err.legend(fontsize=8)
    for a in (modes,gaps,err):
        a.set_xlabel("Time (s)"); a.grid(alpha=.25)
    cursors = [a.axvline(0,color="black",alpha=.45) for a in (modes,gaps,err)]

    def draw(k):
        wp.set_data(wx[:k+1],wy[:k+1]); rp.set_data(rx[:k+1],ry[:k+1])
        body.set_xy((rx[k]-1,ry[k]-.2)); person.center = (wx[k],wy[k])
        marker.set_data([tx[k]],[ty[k]]) if mode[k] in (1,2) else marker.set_data([],[])
        info.set_text(f"t={t[k]:.1f}s | {NAMES[mode[k]]}\n"
                      f"Worker gap: {rows[k]['worker_gap']:.3f} m\n"
                      f"Road gap: {rows[k]['road_gap']:.3f} m\n"
                      f"Alarm: {'ON' if rows[k]['alarm'] else 'OFF'}")
        for line in cursors: line.set_xdata([t[k],t[k]])
        return wp,rp,body,person,marker,info,*cursors

    fig.suptitle(f"{s.name} - {CASES[s.name]} | Offline simulation")
    draw(len(t)-1)
    if save:
        fig.savefig(save,dpi=140)
    if animate:
        animation = FuncAnimation(fig,draw,frames=len(t),interval=50,repeat=False,
                                  blit=False,cache_frame_data=False)
        plt.show()
        return animation
    if not save:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case",choices=CASES,default="TC01")
    parser.add_argument("--seed",type=int,default=42)
    parser.add_argument("--animate",action="store_true")
    parser.add_argument("--save",type=Path,help="Save static PNG instead of opening a window")
    parser.add_argument("--no-plot",action="store_true")
    args = parser.parse_args()
    s, rows = run(args.case,args.seed)
    save_csv(rows,Path("results")/f"{args.case}.csv")
    print("Mode changes:")
    for k,row in enumerate(rows):
        if k == 0 or row["mode"] != rows[k-1]["mode"]:
            print(f"{row['time']:5.1f} s | {NAMES[row['mode']]:7} | {row['reason']}")
    print(f"Minimum worker gap: {min(r['worker_gap'] for r in rows):.4f} m")
    print(f"Minimum road gap:   {min(r['road_gap'] for r in rows):.4f} m")
    if not args.no_plot:
        visualize(s,rows,args.animate,args.save)
