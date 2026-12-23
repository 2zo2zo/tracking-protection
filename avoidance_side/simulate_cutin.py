"""Raspbot V2 predictive 20 cm cut-in: OFFLINE simulation only.

Run beside config.py, prediction_side.py, cutin_side.py and target_position.py.
All positions are model-scale metres; PWM is not a velocity.
Unmeasured geometry below is synthetic, not a hardware configuration.
"""
import argparse
import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import config as cfg
from prediction_side import CUTIN_DISTANCE, PredictionSide, select_most_dangerous
from cutin_side import CutinSide

DT = cfg.DT
LENGTH = cfg.STRAIGHT_TEST_LENGTH
AREA_WIDTH = cfg.AREA_WIDTH
Y_MIN, Y_MAX = -AREA_WIDTH / 2, AREA_WIDTH / 2
LKAS_LINE = cfg.LKAS_REFERENCE
HALF = np.array([cfg.ROBOT_HALF_LENGTH, cfg.ROBOT_HALF_WIDTH])

# Simulation-only assumptions: not physical measurements.
ROAD_LINE = cfg.SIM_ROAD_LINE
ROAD_SIDE = cfg.SIM_ROAD_SIDE
RISK_LINE = ROAD_LINE - ROAD_SIDE * CUTIN_DISTANCE
WORKER_RADIUS = 0.010
MIN_MARGIN = 0.005
PATH_ALLOWANCE = 0.002
MAX_HOLD_ERROR = cfg.MAX_TRACKING_ERROR
NORMAL_END_X = 0.45

NAMES = ("NORMAL", "CUT_IN", "HOLD", "RELEASE", "STOP")
CASES = dict(zip(
    (f"TC{i:02d}" for i in range(1, 11)),
    ("Nominal risk approach", "Rapid risk approach", "Normal movement",
     "Guard tracking", "Repeated risk approach", "Detection loss",
     "Worker ID change", "Obstacle blocked input", "Position noise",
     "Position outlier")
))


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
    """Synthetic trajectories within the 1.8 x 1.2 m experiment region."""
    if case not in CASES:
        raise ValueError(f"Unknown scenario: {case}")

    duration = 40 if case == "TC05" else 30 if case == "TC04" else 20
    t = np.arange(round(duration / DT) + 1) * DT
    x = np.full_like(t, 0.90)
    d = np.interp(t, [0, 2, 8, 12, 18, 20],
                  [.50, .50, .198, .198, .50, .50])

    if case == "TC02":
        d = np.interp(t, [0, 2, 3, 5, 12, 20],
                      [.50, .50, .06, .06, .50, .50])
    elif case == "TC03":
        d = np.full_like(t, .50)
    elif case == "TC04":
        d = np.interp(t, [0, 2, 8, 20, 28, 30],
                      [.50, .50, .198, .198, .50, .50])
        x = np.interp(t, [0, 8, 20, 30], [.90, .90, 1.20, 1.20])
    elif case == "TC05":
        cycle = np.mod(t, 20.)
        d = np.interp(cycle, [0, 2, 8, 12, 18, 20],
                      [.50, .50, .198, .198, .50, .50])
        x = np.where(t < 20., .90, 1.35)

    truth = np.column_stack((x, ROAD_LINE - ROAD_SIDE * d))
    measured = truth.copy()
    detected = np.ones(len(t), dtype=bool)
    ids = np.ones(len(t), dtype=int)
    area = np.ones(len(t), dtype=bool)

    if case == "TC06":
        detected[(t >= 9.) & (t < 10.)] = False
    elif case == "TC07":
        ids[t >= 9.] = 2
    elif case == "TC08":
        area[(t >= 6.) & (t < 7.)] = False
    elif case == "TC09":
        # Synthetic 5 mm standard deviation; not camera calibration.
        measured += np.random.default_rng(seed).normal(0, .005, truth.shape)
    elif case == "TC10":
        measured[round(9. / DT)] += [1., 1.]

    return Scenario(case, t, truth, measured, detected, ids, area)


def pwm_to_velocity(cmd):
    """Exact calibrated PWM lookup, one axis only, no turning.

    No extrapolation to +/-255; unmeasured commands are rejected.
    """
    px, py, yaw = cmd
    if yaw != 0 or (px != 0 and py != 0):
        raise ValueError("Uncalibrated simultaneous motion or rotation")
    if abs(px) > cfg.MOTOR_COMMAND_LIMIT or abs(py) > cfg.MOTOR_COMMAND_LIMIT:
        raise ValueError("PWM exceeds calibrated command limit")
    if px == py == 0:
        return np.zeros(2)

    if px:
        table = (cfg.FORWARD_SPEED_CALIBRATION if px > 0
                 else cfg.BACKWARD_SPEED_CALIBRATION)
        command = px
    else:
        table = (cfg.LEFT_SPEED_CALIBRATION if py > 0
                 else cfg.RIGHT_SPEED_CALIBRATION)
        command = py

    speeds = dict(table)
    if abs(command) not in speeds:
        raise ValueError(f"PWM {cmd} has no measured speed")
    speed = np.copysign(speeds[abs(command)], command)
    return np.array([speed, 0.] if px else [0., speed])


def worker_gap(worker, robot):
    """Signed disk-to-rectangle gap using the true worker position."""
    q = np.abs(worker - robot) - HALF
    return float(np.linalg.norm(np.maximum(q, 0))
                 + min(np.max(q), 0) - WORKER_RADIUS)


def road_gap(robot):
    return float(ROAD_SIDE * (ROAD_LINE - robot[1]) - HALF[1])


def boundary_violation(robot):
    x, y = robot
    return (x - HALF[0] < -1e-9
            or x + HALF[0] > LENGTH + 1e-9
            or y - HALF[1] < Y_MIN - 1e-9
            or y + HALF[1] > Y_MAX + 1e-9
            or road_gap(robot) < -1e-9)


def number(value):
    return np.nan if value is None else float(value)


def run(case="TC01", seed=42):
    s = make_scenario(case, seed)
    pred = PredictionSide(
        line_y=ROAD_LINE, road_side=ROAD_SIDE,
        clear_distance=cfg.CLEAR_DISTANCE,
        clear_hold=cfg.CLEAR_HOLD, max_age=cfg.MAX_AGE
    )
    cut = CutinSide(
        line_y=ROAD_LINE, road_side=ROAD_SIDE,
        robot_length=cfg.ROBOT_LENGTH, robot_width=cfg.ROBOT_WIDTH,
        worker_radius=WORKER_RADIUS, margin=MIN_MARGIN,
        allowance=PATH_ALLOWANCE
    )

    r = np.array([.30, LKAS_LINE])
    released = False
    rows = []
    # Offline test fixture standing in for the teammate's observation/forecast.
    # This code is not part of the physical control interface.
    history = []
    last_id = None

    for k, t in enumerate(s.t):
        p = s.measured[k]

        # The upstream interface uses an X origin that moves with the robot.
        # This synthetic plant keeps global truth only for evaluation/plots.
        local_worker = (p[0] - r[0], p[1])
        local_robot = (0., r[1])
        # Prediction horizon includes the nominal time to reach a target.
        eta = (cut.estimate_nominal_eta(local_worker, local_robot)
               if s.detected[k] and s.area[k] else None)
        # Synthetic upstream forecast only; real data comes from Seongjin.
        distance = ROAD_SIDE * (ROAD_LINE - p[1])
        wid = int(s.ids[k])
        if not s.detected[k] or (last_id is not None and wid != last_id):
            history.clear()
        last_id = wid
        if s.detected[k] and distance > 0:
            history.append((float(t), float(distance)))
            history = history[-3:]
        else:
            history.clear()
        horizon = max(1., eta if eta is not None else 0.)
        closing = None
        future = None
        if len(history) == 3:
            a = np.asarray(history)
            closing = -float(np.polyfit(a[:, 0]-a[0, 0], a[:, 1], 1)[0])
            future = distance - closing*horizon
        will_enter = bool(closing is not None and closing > .01
                          and future <= CUTIN_DISTANCE + 1e-9)
        # TC01-TC10 remain original one-worker fixtures. The selector is
        # exercised here too; multi-worker combinations are in unit tests.
        observation = dict(t=float(t), id=wid, x=local_worker[0],
                           y=local_worker[1], distance=float(distance),
                           will_enter_20cm=will_enter, valid=bool(s.detected[k]),
                           src="meas", predicted_distance=future,
                           prediction_horizon=horizon)
        try:
            selected, _ = select_most_dangerous([observation], now_ts=float(t),
                                                max_age=cfg.MAX_AGE)
        except (TypeError, ValueError, OverflowError):
            selected = None
        q = pred.update(
            (selected.x, selected.y) if selected else None,
            float(t), selected.id if selected else None, float(t),
            detected=selected is not None,
            distance=selected.distance if selected else None,
            will_enter_20cm=selected.will_enter_20cm if selected else None,
            predicted_distance=selected.predicted_distance if selected else None,
            prediction_horizon=selected.prediction_horizon if selected else None
        )
        c = cut.update(
            q, local_robot, robot_valid=bool(np.isfinite(r).all()),
            area_clear=bool(s.area[k])
        )

        # A short NORMAL motion is a placeholder, not an LKAS controller.
        pwm = c.cmd
        if c.mode == "RELEASE":
            released = True
        elif c.mode == "NORMAL" and not released:
            if r[0] + pwm_to_velocity((7, 0, 0))[0] * DT <= NORMAL_END_X + 1e-9:
                pwm = (7, 0, 0)

        velocity = pwm_to_velocity(pwm)

        target = (np.array([c.target[0] + r[0], c.target[1]], dtype=float)
                  if c.target is not None else np.full(2, np.nan))
        track = (float(np.linalg.norm(target - r))
                 if c.mode in ("CUT_IN", "HOLD") else np.nan)
        wg = worker_gap(s.truth[k], r)
        rg = road_gap(r)
        valid = (np.isfinite(np.r_[s.truth[k], r, velocity, wg, rg]).all()
                 and (c.mode not in ("CUT_IN", "HOLD") or np.isfinite(track)))

        rows.append(dict(
            time=float(t), worker_x=s.truth[k, 0], worker_y=s.truth[k, 1],
            measured_x=p[0], measured_y=p[1],
            robot_x=r[0], robot_y=r[1],
            worker_relative_x=local_worker[0], robot_relative_x=local_robot[0],
            selected_worker_id=selected.id if selected else -1,
            selected_distance=selected.distance if selected else np.nan,
            target_relative_x=(c.target[0] if c.target is not None else np.nan),
            target_x=target[0], target_y=target[1],
            vx=velocity[0], vy=velocity[1],
            pwm_x=pwm[0], pwm_y=pwm[1], pwm_z=pwm[2],
            mode=NAMES.index(c.mode), alarm=int(c.alarm),
            reason=c.reason, prediction_reason=q.reason,
            prediction_valid=int(q.distance is not None),
            request=int(q.cutin_request), clear=int(q.clear_confirmed),
            stop_request=int(q.stop_request),
            detected=int(s.detected[k]), worker_id=int(s.ids[k]),
            area_clear=int(s.area[k]), fault=int(cut.fault),
            distance=number(q.distance),
            closing_speed=number(closing),
            upstream_will_enter=int(will_enter),
            predicted_distance=number(q.predicted_distance),
            prediction_horizon=number(q.prediction_horizon),
            nominal_eta=number(eta),
            worker_gap=wg, road_gap=rg, tracking_error=track,
            collision=int(wg <= 0),
            boundary_violation=int(boundary_violation(r)),
            valid=int(valid),
            margin_ok=int(wg >= MIN_MARGIN - 1e-9
                          and rg >= MIN_MARGIN - 1e-9)
        ))

        # Ideal discrete plant: no accelerations, braking, drift or clipping.
        # STOP stays latched; no automatic reset is simulated.
        if k + 1 < len(s.t):
            r = r + velocity * (s.t[k + 1] - t)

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

    def val(key):
        return np.array([r[key] for r in rows])

    t, mode = val("time"), val("mode")
    wx, wy, rx, ry = (val(k) for k in
                      ("worker_x", "worker_y", "robot_x", "robot_y"))
    tx, ty = val("target_x"), val("target_y")

    fig, axes = plt.subplots(2, 3, figsize=(15, 8),
                             constrained_layout=True)
    ax, dist, modes, gaps, err, commands = axes.flat

    ax.axhspan(Y_MIN, RISK_LINE, color="#d7f8d9")
    ax.axhspan(RISK_LINE, ROAD_LINE, color="#ffdddd")
    ax.axhspan(ROAD_LINE, Y_MAX, color="#bcbcbc")
    ax.axhline(RISK_LINE, color="red", ls="--", label="20 cm threshold")
    ax.axhline(ROAD_LINE, color="black", label="Lane boundary")
    ax.axhline(LKAS_LINE, color="royalblue", ls="--", label="LKAS reference")
    ax.set(xlim=(0, LENGTH), ylim=(Y_MIN, Y_MAX),
           xlabel="Longitudinal X (m)", ylabel="Lateral Y (m)")
    ax.set_aspect("equal", adjustable="box")

    wp, = ax.plot([], [], "--", color="#c08a00", label="Worker")
    rp, = ax.plot([], [], "--", color="#2065ca", label="Robot")
    marker, = ax.plot([], [], "rx", ms=9, label="Guard target")
    body = Rectangle((0, 0), cfg.ROBOT_LENGTH, cfg.ROBOT_WIDTH,
                     fc="#2065ca", ec="black")
    person = Circle((0, 0), WORKER_RADIUS, fc="#ffdc00", ec="black")
    ax.add_patch(body)
    ax.add_patch(person)
    ax.legend(loc="lower left", fontsize=7)
    info = ax.text(.02, .98, "", transform=ax.transAxes, va="top",
                   fontsize=8, bbox=dict(facecolor="white", alpha=.85))

    dist.plot(t, val("distance"), label="Measured distance")
    dist.plot(t, val("predicted_distance"), "--", label="Predicted distance")
    dist.axhline(CUTIN_DISTANCE, color="red", ls="--", label="20 cm")
    dist.axhline(cfg.CLEAR_DISTANCE, color="green", ls=":", label="Release distance")
    dist.set(title="Predictive risk detection", ylabel="Distance (m)")
    dist.legend(fontsize=7)

    modes.step(t, mode, where="post", label="Mode")
    modes.set(yticks=range(5), yticklabels=NAMES, ylim=(-.4, 4.4),
              title="Driving mode")
    alarm_ax = modes.twinx()
    alarm_ax.step(t, val("alarm"), where="post", color="#d9822b", alpha=.7)
    alarm_ax.set(yticks=[0, 1], ylim=(-.2, 1.2), ylabel="Alarm")

    gaps.plot(t, val("worker_gap"), label="Worker gap")
    gaps.plot(t, val("road_gap"), label="Road gap")
    gaps.axhline(MIN_MARGIN, ls="--", color="red", label="Synthetic margin")
    gaps.axhline(0, color="gray", lw=.7)
    gaps.set(title="Sampled clearances", ylabel="Distance (m)")
    gaps.legend(fontsize=7)

    err.plot(t, val("tracking_error"), label="Tracking error")
    err.axhline(MAX_HOLD_ERROR, ls="--", color="red", label="HOLD limit")
    err.set(title="Target tracking", ylabel="Error (m)")
    err.legend(fontsize=7)

    commands.step(t, val("pwm_x"), where="post", label="PWM X")
    commands.step(t, val("pwm_y"), where="post", label="PWM Y")
    commands.set(title="PWM and calibrated model speed", ylabel="PWM")
    commands.legend(loc="upper left", fontsize=7)
    speed_ax = commands.twinx()
    speed_ax.plot(t, val("vx"), ":", label="Vx", color="tab:green")
    speed_ax.plot(t, val("vy"), ":", label="Vy", color="tab:red")
    speed_ax.set_ylabel("Speed (m/s)")
    speed_ax.legend(loc="upper right", fontsize=7)

    time_axes = (dist, modes, gaps, err, commands)
    for a in time_axes:
        a.set_xlabel("Time (s)")
        a.grid(alpha=.25)
    cursors = [a.axvline(0, color="black", alpha=.4) for a in time_axes]

    def draw(k):
        wp.set_data(wx[:k + 1], wy[:k + 1])
        rp.set_data(rx[:k + 1], ry[:k + 1])
        body.set_xy((rx[k] - HALF[0], ry[k] - HALF[1]))
        person.center = (wx[k], wy[k])
        if np.isfinite([tx[k], ty[k]]).all():
            marker.set_data([tx[k]], [ty[k]])
        else:
            marker.set_data([], [])
        row = rows[k]
        info.set_text(
            f"t={t[k]:.1f}s | {NAMES[mode[k]]}\n"
            f"Distance: {row['distance']:.3f} m\n"
            f"Predicted: {row['predicted_distance']:.3f} m\n"
            f"PWM: ({row['pwm_x']}, {row['pwm_y']}, 0)\n"
            f"Alarm: {'ON' if row['alarm'] else 'OFF'}"
        )
        for line in cursors:
            line.set_xdata([t[k], t[k]])
        return wp, rp, body, person, marker, info, *cursors

    fig.suptitle(f"{s.name} - {CASES[s.name]} | Offline model")
    draw(len(t) - 1)
    if save:
        fig.savefig(save, dpi=140)
    if animate:
        animation = FuncAnimation(fig, draw, frames=len(t),
                                  interval=DT * 1000, repeat=False,
                                  cache_frame_data=False)
        plt.show()
        return animation
    if not save:
        plt.show()
    else:
        plt.close(fig)


def print_summary(rows):
    print("Mode changes:")
    for k, row in enumerate(rows):
        if k == 0 or row["mode"] != rows[k - 1]["mode"]:
            print(f"{row['time']:5.1f} s | {NAMES[row['mode']]:7} | {row['reason']}")

    first = next((r for r in rows if r["request"] and r["mode"] == 1), None)
    if first:
        print(f"First CUT_IN: {first['time']:.2f} s")
        print(f"Distance at CUT_IN: {first['distance']:.4f} m")
        print(f"Predicted distance: {first['predicted_distance']:.4f} m")
        print("Predictive entry:", "YES" if first["distance"] >
              CUTIN_DISTANCE + 1e-9 else "NO")
    else:
        print("No CUT_IN entry")

    print(f"Minimum worker gap: {min(r['worker_gap'] for r in rows):.4f} m")
    print(f"Minimum road gap:   {min(r['road_gap'] for r in rows):.4f} m")
    hold = [r["tracking_error"] for r in rows if r["mode"] == 2]
    print(f"Maximum HOLD error: {max(hold):.4f} m" if hold else
          "Maximum HOLD error: N/A (no HOLD)")
    print("Collision:", "YES" if any(r["collision"] for r in rows) else "NO")
    print("Boundary violation:", "YES" if any(r["boundary_violation"] for r in rows) else "NO")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, default="TC01")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--animate", action="store_true")
    parser.add_argument("--save", type=Path, help="Optional static PNG")
    parser.add_argument("--csv", type=Path, help="Optional CSV output")
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args()
    s, rows = run(args.case, args.seed)
    print_summary(rows)
    if args.csv:
        save_csv(rows, args.csv)
    if not args.no_plot:
        visualize(s, rows, args.animate, args.save)
