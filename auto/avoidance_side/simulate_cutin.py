"""Raspbot V2 predictive 20 cm cut-in: offline and team virtual simulation.

Run beside config.py, prediction_side.py, cutin_side.py and target_position.py.
All positions are model-scale metres; PWM is not a velocity.
Unmeasured geometry below is synthetic, not a hardware configuration.
"""
import argparse
import csv
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import config as cfg
from prediction_side import CUTIN_DISTANCE, PredictionSide, select_most_dangerous
from cutin_side import CutinSide, guard_warning_led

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
    if yaw != 0 or py != 0:
        raise ValueError("Lateral/rotational motion is prohibited")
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

    r = np.array([.30, ROAD_LINE - ROAD_SIDE*cfg.SIM_GUARD_DEPTH])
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
            history = history[-11:]
        else:
            history.clear()
        horizon = max(1., eta if eta is not None else 0.)
        closing = None
        future = None
        if len(history) >= 3:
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

        # No independent LKAS or return-to-start command in this trial.
        pwm = c.cmd
        if c.mode == "RELEASE":
            released = True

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
            red_led_on=int(guard_warning_led(c.mode, t)),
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


# Run the actual tracker core in a separate interpreter with simulation/
# as cwd. Avoid the team's physical TeamSender and same-name config modules.
_TEAM_SIM_TRACKER = r"""
import time
from config import load_config
from bus import Publisher, Subscriber
import messages
from worker_tracker.core import WorkerTrackerCore
cfg = load_config()
core = WorkerTrackerCore(cfg)
pub = Publisher(cfg, "worker_tracker")
sub = Subscriber(cfg, ("odom", "line_state", "ultrasonic", "detections"))
period = 1 / cfg["WORKER_TRACKER"]["HZ"]
try:
    due = time.monotonic()
    while True:
        due = max(due + period, time.monotonic())
        while (left := due - time.monotonic()) > 0:
            for channel, msg in sub.poll(left):
                if not messages.validate(channel, msg):
                    getattr(core, "on_" + channel)(msg, time.time())
        out = core.update(time.time())
        if out is not None:
            pub.send("workers", out)
except KeyboardInterrupt:
    pass
finally:
    sub.close()
    pub.close()
"""


def publish_sim_command(pub, messages, result):
    """Forward virtual velocity, including the NORMAL lane-cruise command."""
    vx, vy = result["speed"]
    mode = result["mode"]
    if mode in ("STOP", "HOLD", "RELEASE"):
        vx = vy = 0.
    activity = {"NORMAL": "idle", "CUT_IN": "intercept", "HOLD": "block",
                "STOP": "stop", "RELEASE": "stop"}[mode]
    direction = "backward" if vx < 0 else "forward"
    if mode == "NORMAL" and vx != 0.:
        # Older forks only understand the original 'idle' state for NORMAL.
        # The robot model consumes the numeric cmd independently of the label.
        try:
            state = messages.make_state("patrol", direction, result["selected_id"])
            if not messages.validate("state", state):
                activity = "patrol"
        except (KeyError, ValueError, TypeError, AssertionError):
            pass
    state = messages.make_state(activity, direction, result["selected_id"])
    pub.send("cmd", messages.make_cmd(vx, vy, 0.0))
    pub.send("state", state)


def run_team_sim(args):
    """Launch the team's simulator and connect our algorithms via its bus."""
    import subprocess
    import yaml
    from guard import TeamSimulationGuard, VirtualOpenCVPreview
    if not math.isfinite(args.team_sim_seconds) or args.team_sim_seconds < 0:
        raise ValueError("--team-sim-seconds must be nonnegative")
    sim_dir = Path(__file__).resolve().parents[2] / "simulation"
    for file in ("config.yaml", "sim/__main__.py", "worker_tracker/core.py", "bus.py", "messages.py"):
        if not (sim_dir / file).is_file():
            raise FileNotFoundError(f"team simulator file missing: {sim_dir / file}")
    settings = yaml.safe_load((sim_dir / "config.yaml").read_text(encoding="utf-8"))
    # Refuse nonlocal destinations: this option is strictly simulation only.
    if settings["HOST"] not in ("127.0.0.1", "localhost", "::1"):
        raise ValueError("team simulation requires a loopback HOST")
    from simulation.bus import Publisher, Subscriber
    from simulation import messages
    guard = TeamSimulationGuard(settings)
    channels = ("workers", "odom", "ultrasonic", "line_state")
    pub = sub = None
    preview = None
    children = []
    deadline = None
    last = None
    try:
        if not args.team_sim_headless and not args.no_opencv:
            preview = VirtualOpenCVPreview(settings, camera_provider=args.camera_provider)
        # Reserve the command port before spawning anything, preventing two
        # active behavior managers from silently competing for the robot.
        pub = Publisher(settings, "behavior_manager")
        sub = Subscriber(settings, channels)
        cmd = [sys.executable, "-u", "-m", "sim", "--real",
               "worker_tracker,behavior_manager", "--no-keyboard",
               "--view", args.team_sim_view]
        if args.team_sim_headless:
            cmd += ["--headless"]
        if args.team_sim_seconds:
            cmd += ["--seconds", str(args.team_sim_seconds)]
            deadline = time.monotonic()+args.team_sim_seconds+15
        children.append(subprocess.Popen(cmd, cwd=sim_dir))
        children.append(subprocess.Popen([sys.executable, "-u", "-c", _TEAM_SIM_TRACKER], cwd=sim_dir))
        print("[team-sim] Virtual robot only | workers -> prediction -> cutin -> cmd/state", flush=True)
        print("[team-sim] Wait for tracking. Ctrl+C or close simulator to stop.", flush=True)
        print(f"[team-sim] lane={settings['WORK_LANE']} board={guard.board:.2f} m "
              f"length={guard.length:.2f} m worker radius={guard.cut.radius:.2f} m", flush=True)
        packets = {}
        due = time.monotonic()
        while True:
            if deadline is not None and time.monotonic() >= deadline:
                break
            if (code := children[0].poll()) is not None:
                return int(code != 0)
            if children[1].poll() is not None:
                raise RuntimeError("simulation worker_tracker exited")
            due = max(due+cfg.DT, time.monotonic())
            while (left := due-time.monotonic()) > 0:
                for channel, msg in sub.poll(left):
                    if not messages.validate(channel, msg):
                        packets[channel] = msg
                    else:
                        packets.pop(channel, None)
            result = guard.step(packets, time.time())
            vx, vy = result["speed"]
            if abs(vy) > 1e-9:
                result = guard.stop("non_longitudinal_command", latch=True)
                vx = vy = 0.0
            # The simulation bus has no dedicated LED field. Log the virtual
            # LED phase instead of inventing a new state message schema.
            led = guard_warning_led(result["mode"], time.time())
            publish_sim_command(pub, messages, result)
            if preview is not None and preview.show(packets, result, led):
                print("[team-sim] OpenCV quit; stopping virtual command.", flush=True)
                break
            label = result["mode"], result["reason"], result["selected_id"], led, vx
            if label != last:
                d = result["distance"]
                line = packets.get("line_state", {}).get("valid", False)
                right = packets.get("ultrasonic", {}).get("right")
                side = f"{100*right:.1f}cm" if type(right) in (int, float) else "--"
                print(f"[team-sim] {label[0]} id={label[2]} line_d={d} right={side} "
                      f"vx={vx:.3f} vy={vy:.3f} LED={'ON' if led else 'OFF'} line_valid={line} | {label[1]}", flush=True)
                last = label
    except KeyboardInterrupt:
        pass
    finally:
        if pub is not None:
            try:
                pub.send("cmd", messages.make_cmd(0., 0., 0.))
                pub.send("state", messages.make_state("stop", "forward"))
            except Exception:
                pass
        # Only children owned by this test are terminated.
        for child in reversed(children):
            if child.poll() is None:
                child.terminate()
        for child in reversed(children):
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        if preview is not None:
            preview.close()
        if sub is not None:
            sub.close()
        if pub is not None:
            pub.close()
    return 0



if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--team-sim", action="store_true", help="Run team 3D simulator with virtual guard only")
    parser.add_argument("--team-sim-view", choices=("2d", "3d"), default="3d")
    parser.add_argument("--team-sim-headless", action="store_true")
    parser.add_argument("--team-sim-seconds", type=float, default=0.)
    parser.add_argument("--no-opencv", action="store_true", help="Disable live guard diagnostic window")
    parser.add_argument("--camera-provider", help="Optional trusted module:function(packets) -> BGR front/rear frames")
    parser.add_argument("--case", choices=CASES, default="TC01")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--animate", action="store_true")
    parser.add_argument("--save", type=Path, help="Optional static PNG")
    parser.add_argument("--csv", type=Path, help="Optional CSV output")
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args()
    if args.team_sim:
        # The repo root must be importable for simulation.bus and any frame provider.
        root = str(Path(__file__).resolve().parents[2])
        if root not in sys.path:
            sys.path.append(root)
        try:
            raise SystemExit(run_team_sim(args))
        except (ImportError, OSError, RuntimeError, ValueError, TypeError, KeyError) as exc:
            print("TEAM SIM STOP:", exc, file=sys.stderr, flush=True)
            raise SystemExit(2)
    s, rows = run(args.case, args.seed)
    print_summary(rows)
    if args.csv:
        save_csv(rows, args.csv)
    if not args.no_plot:
        visualize(s, rows, args.animate, args.save)
