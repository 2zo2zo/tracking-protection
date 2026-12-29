"""Evaluate TC01-TC10 against the predictive 20 cm offline simulator.

Usage: python test_integrated.py [--case TC01] [--seed 42] [--save-csv]
This script does not operate the physical robot.
"""
import argparse
import csv
from pathlib import Path

import numpy as np
import config as cfg
from prediction_side import CUTIN_DISTANCE
from simulate_cutin import (
    run, save_csv, CASES, NAMES, MIN_MARGIN, MAX_HOLD_ERROR,
    ROAD_LINE, ROAD_SIDE,
)

TOL = 1e-9
NORMAL, CUT_IN, HOLD, RELEASE, STOP = (
    NAMES.index(name) for name in ("NORMAL", "CUT_IN", "HOLD", "RELEASE", "STOP")
)


def check_pwm(row):
    """Independently verify the logged command against measured calibration."""
    cmd = np.array([row["pwm_x"], row["pwm_y"], row["pwm_z"]], dtype=float)
    if not np.isfinite(cmd).all() or not np.equal(cmd, np.rint(cmd)).all():
        return False
    x, y, z = map(int, cmd)
    if (z != 0 or y != 0
            or any(not cfg.MOTOR_MIN <= v <= cfg.MOTOR_MAX for v in cmd)
            or max(abs(x), abs(y)) > cfg.MOTOR_COMMAND_LIMIT):
        return False

    vx, vy = 0., 0.
    if x:
        table = (cfg.FORWARD_SPEED_CALIBRATION if x > 0
                 else cfg.BACKWARD_SPEED_CALIBRATION)
        speed = dict(table).get(abs(x))
        if speed is None:
            return False
        vx = np.copysign(speed, x)
    elif y:
        table = (cfg.LEFT_SPEED_CALIBRATION if y > 0
                 else cfg.RIGHT_SPEED_CALIBRATION)
        speed = dict(table).get(abs(y))
        if speed is None:
            return False
        vy = np.copysign(speed, y)
    return bool(np.allclose([row["vx"], row["vy"]], [vx, vy],
                            atol=TOL, rtol=0))


def evaluate(case, rows):
    if case not in CASES or not rows:
        raise ValueError("Unknown case or empty simulation log")

    def col(key):
        return np.asarray([r[key] for r in rows])

    t, mode, alarm = col("time"), col("mode"), col("alarm")
    hold, stop = mode == HOLD, mode == STOP
    hold_error = col("tracking_error")[hold]
    wg, rg = col("worker_gap"), col("road_gap")
    worker_min, road_min = float(np.min(wg)), float(np.min(rg))
    hold_max = float(np.max(hold_error)) if hold_error.size else np.nan
    zero_pwm = np.all(np.column_stack([
        col("pwm_x"), col("pwm_y"), col("pwm_z")
    ]) == 0, axis=1)
    req_hold = case not in ("TC02", "TC03", "TC08")

    starts = np.r_[True, mode[1:] != mode[:-1]]
    cut_entries = np.flatnonzero(starts & (mode == CUT_IN))
    hold_entries = np.flatnonzero(starts & hold)
    release_entries = np.flatnonzero(starts & (mode == RELEASE))
    stop_entries = np.flatnonzero(starts & stop)
    no_stop = not stop.any()

    distance = col("distance")
    prediction = col("predicted_distance")
    true_distance = ROAD_SIDE * (ROAD_LINE - col("worker_y"))
    target_valid = np.isfinite(col("target_x"))
    checks = {
        "Relative X Coordinate Consistency": bool(
            np.all(col("robot_relative_x") == 0)
            and np.allclose(col("worker_relative_x") + col("robot_x"),
                            col("measured_x"), atol=TOL, rtol=0)
            and np.allclose(col("target_relative_x")[target_valid]
                            + col("robot_x")[target_valid],
                            col("target_x")[target_valid], atol=TOL, rtol=0)
        ),
        "Selected Worker ID and Distance": bool(
            np.all(col("selected_worker_id")[col("detected") == 1]
                   == col("worker_id")[col("detected") == 1])
            and np.allclose(col("selected_distance")[col("detected") == 1],
                ROAD_SIDE * (ROAD_LINE - col("measured_y")[col("detected") == 1]),
                atol=TOL, rtol=0)
        ),
        "Worker Safety Distance": bool(np.isfinite(wg).all()
                                       and worker_min >= MIN_MARGIN - TOL),
        "Road Safety Distance": bool(np.isfinite(rg).all()
                                     and road_min >= MIN_MARGIN - TOL),
        "HOLD Tracking Error": (
            bool(hold_error.size and np.isfinite(hold_error).all()
                 and hold_max <= MAX_HOLD_ERROR + TOL)
            if req_hold or hold_error.size else None
        ),
        "Collision": bool(not col("collision").any() and np.all(wg > 0)),
        "Boundary Violation": not col("boundary_violation").any(),
        "Numerical Data Validity": bool(
            np.all(col("valid") == 1)
            and np.isfinite(t).all()
            and np.all(np.diff(t) > 0)
            and np.isin(mode, range(len(NAMES))).all()
        ),
        "Safety Margin": bool(np.all(col("margin_ok") == 1)
                              and np.all(wg >= MIN_MARGIN - TOL)
                              and np.all(rg >= MIN_MARGIN - TOL)),
        "PWM Calibration and Speed": all(check_pwm(r) for r in rows),
        "Longitudinal Only": bool(
            np.all(col("pwm_z") == 0) and np.all(col("pwm_y") == 0)
            and np.allclose(col("robot_y"), col("robot_y")[0], atol=TOL, rtol=0)
        ),
        "Guard LED Blink": bool(np.array_equal(col("red_led_on"),
            (np.isin(mode, (CUT_IN, HOLD, STOP)) & (t % 1.0 < .5)).astype(int))),
        "HOLD/STOP/RELEASE Zero PWM": bool(
            np.all(zero_pwm[np.isin(mode, [HOLD, STOP, RELEASE])])
        ),
        "STOP Request Honored": bool(np.all(stop[col("stop_request") == 1])),
        "STOP Alarm and Fault": (
            bool(np.all(alarm[stop] == 1) and np.all(col("fault")[stop] == 1))
            if stop.any() else None
        ),
        "External Forecast Request Honored": bool(np.all(
            col("request")[(col("upstream_will_enter") == 1)
                           & (col("stop_request") == 0)] == 1)),

    }

    def all_in(mask, condition):
        return bool(mask.any() and np.all(condition[mask]))

    def predictive_entry(index):
        return bool(
            np.isfinite(distance[index])
            and np.isfinite(prediction[index])
            and distance[index] > CUTIN_DISTANCE + TOL
            and true_distance[index] > CUTIN_DISTANCE + TOL
            and prediction[index] <= CUTIN_DISTANCE + TOL
            and col("request")[index] == 1
            and col("prediction_reason")[index] == "predicted_20cm_entry"
        )

    early_entry = bool(cut_entries.size and predictive_entry(cut_entries[0]))
    released = bool(
        release_entries.size and mode[-1] == NORMAL and alarm[-1] == 0
        and col("fault")[-1] == 0
        and np.all(col("clear")[release_entries] == 1)
        and np.all(col("request")[release_entries] == 0)
    )
    ordered = bool(cut_entries.size and hold_entries.size and release_entries.size
                   and cut_entries[0] < hold_entries[0] < release_entries[0])

    def latched_from(index):
        # Simulator has no reset input: STOP must remain until simulation ends.
        return bool(np.all(stop[index:]) and np.all(col("fault")[index:] == 1)
                    and np.all(zero_pwm[index:]) and np.all(alarm[index:] == 1))

    def fault_checks(mask, prefix, prediction_reason=None):
        events = np.flatnonzero(mask)
        checks[f"{prefix} STOP"] = all_in(mask, stop)
        checks[f"{prefix} Alarm"] = all_in(mask, alarm == 1)
        checks[f"{prefix} Zero PWM"] = all_in(mask, zero_pwm)

        # A STOP already latched before the injected event is not evidence
        # that the new event triggered STOP.
        onset = int(events[0]) if events.size else None
        checks[f"{prefix} Input Response"] = bool(
            onset is not None
            and (onset == 0 or not stop[onset - 1])
            and stop[onset]
            and col("reason")[onset] == "invalid_or_blocked_input"
        )
        checks["Fault Latch Until End"] = bool(
            onset is not None and latched_from(onset)
        )
        checks["No Release After Fault"] = bool(
            onset is not None and not np.any(mode[onset:] == RELEASE)
        )
        if prediction_reason is not None:
            checks[f"{prefix} Prediction Response"] = all_in(
                mask, col("prediction_reason") == prediction_reason
            )
        return onset

    if case == "TC01":
        checks.update({
            "Predictive Entry Before 20 cm": early_entry,
            "HOLD then RELEASE": ordered,
            "No Unexpected STOP": no_stop,
            "Risk Release": released,
        })
    elif case == "TC02":
        narrow_gap = distance < (
            cfg.ROBOT_WIDTH + WORKER_RADIUS
            + 2 * (MIN_MARGIN + PATH_ALLOWANCE) - TOL
        )
        target_ok = (np.isfinite(col("target_x"))
                     & np.isin(mode, (CUT_IN, HOLD)))
        edge_gap = (col("worker_x") - col("target_x")
                    - (cfg.ROBOT_HALF_LENGTH + WORKER_RADIUS
                       + MIN_MARGIN + PATH_ALLOWANCE))
        checks.update({
            "Longitudinal 10 cm fallback": bool(
                np.any(narrow_gap & target_ok)
                and np.all(np.abs(edge_gap[narrow_gap & target_ok]
                                  - (cfg.GUARD_LONGITUDINAL_CLEARANCE
                                     + cfg.MAX_TRACKING_ERROR)) <= .005)
            ),
            "No Unexpected STOP": no_stop,
        })
    elif case == "TC03":
        checks.update({
            "Normal Driving Mode": bool(np.all(mode == NORMAL)),
            "No False Alarm": bool(np.all(alarm == 0)),
            "No False Cut-in Request": bool(np.all(col("request") == 0)),
        })
    elif case == "TC04":
        # A walking worker necessarily requires CUT_IN tracking pulses
        # interleaved with HOLD. Verify continuous protection, not a
        # continuously stationary HOLD state.
        continuous = bool(
            ordered and np.all(np.isin(mode[hold_entries[0]:release_entries[0]],
                                      (CUT_IN, HOLD)))
            and t[release_entries[0]] - t[hold_entries[0]] >= 5. - TOL
            and col("robot_x")[release_entries[0]]-col("robot_x")[hold_entries[0]] >= .20
        )
        checks.update({
            "Predictive Entry Before 20 cm": early_entry,
            "Continuous Longitudinal Protection": continuous,
            "No Unexpected STOP": no_stop,
            "Risk Release": released,
        })
    elif case == "TC05":
        twice = bool(
            len(hold_entries) == len(release_entries) == 2
            and hold_entries[0] < release_entries[0]
            < hold_entries[1] < release_entries[1]
        )
        second_start = np.array([], dtype=int)
        if release_entries.size:
            second_start = cut_entries[cut_entries > release_entries[0]]
        checks.update({
            "First Predictive Entry": early_entry,
            "Second Predictive Entry": bool(
                second_start.size and predictive_entry(second_start[0])
            ),
            "Two Ordered HOLD/RELEASE Cycles": twice,
            "No Unexpected STOP": no_stop,
            "Risk Release": released,
        })
    elif case == "TC06":
        fault_checks(col("detected") == 0, "Detection Loss", "invalid_detection")
    elif case == "TC07":
        changed = np.r_[False, np.diff(col("worker_id")) != 0]
        fault_checks(changed, "ID Change", "id_change_or_gap")
    elif case == "TC08":
        onset = fault_checks(col("area_clear") == 0, "Obstacle")
        checks["Cut-in Before Obstacle"] = bool(
            onset is not None and np.any(mode[:onset] == CUT_IN)
        )
    elif case == "TC09":
        checks.update({
            "Predictive Entry Before 20 cm": early_entry,
            "Noise Robustness - No STOP": no_stop,
            "HOLD Under Noise": bool(hold_entries.size),
            "Release Under Noise": released,
        })
    elif case == "TC10":
        # Identify the injected test event from truth/measurement discrepancy.
        # This is test-fixture information, NOT the real outlier detector.
        error = np.hypot(col("measured_x") - col("worker_x"),
                         col("measured_y") - col("worker_y"))
        onset = fault_checks(error > .50, "Outlier", "line_crossed")
        checks["HOLD Before Outlier"] = bool(
            onset is not None and np.any(hold[:onset])
        )

    first = int(cut_entries[0]) if cut_entries.size else None
    overall = all(bool(v) for v in checks.values() if v is not None)
    return checks, dict(
        case=case,
        result="PASS" if overall else "FAIL",
        min_worker_gap=worker_min,
        min_road_gap=road_min,
        max_hold_error=hold_max,
        hold_entries=len(hold_entries),
        release_entries=len(release_entries),
        first_cutin_time=float(t[first]) if first is not None else np.nan,
        first_cutin_distance=float(distance[first]) if first is not None else np.nan,
        first_predicted_distance=float(prediction[first]) if first is not None else np.nan,
        first_stop_time=float(t[stop_entries[0]]) if stop_entries.size else np.nan,
        first_stop_reason=str(col("reason")[stop_entries[0]]) if stop_entries.size else "",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, help="Default: all ten")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--save-csv", action="store_true",
                        help="Optionally save logs and summary to results/")
    args = parser.parse_args()

    results = Path("results")
    summary = []
    for case in ([args.case] if args.case else CASES):
        _, rows = run(case, args.seed)
        checks, metrics = evaluate(case, rows)
        summary.append(metrics)
        if args.save_csv:
            save_csv(rows, results / f"{case}.csv")

        print(f"\n{case} - {CASES[case]}")
        for label, value in checks.items():
            status = "N/A" if value is None else "PASS" if value else "FAIL"
            print(f"{label:39} {status}")

        print(f"Minimum Worker Gap: {metrics['min_worker_gap']:.4f} m")
        print(f"Minimum Road Gap: {metrics['min_road_gap']:.4f} m")
        hold = metrics["max_hold_error"]
        print(f"Maximum HOLD Error: {hold:.4f} m" if np.isfinite(hold)
              else "Maximum HOLD Error: N/A (no finite HOLD error)")
        if np.isfinite(metrics["first_cutin_time"]):
            print(f"First CUT_IN: {metrics['first_cutin_time']:.2f} s")
            print(f"Distance at CUT_IN: {metrics['first_cutin_distance']:.4f} m")
            print(f"Predicted distance: {metrics['first_predicted_distance']:.4f} m")
        if np.isfinite(metrics["first_stop_time"]):
            print(f"First STOP: {metrics['first_stop_time']:.2f} s | "
                  f"{metrics['first_stop_reason']}")
        print("OVERALL RESULT:", metrics["result"])

    if args.save_csv:
        results.mkdir(parents=True, exist_ok=True)
        name = f"{args.case}_summary.csv" if args.case else "summary.csv"
        with (results / name).open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(summary[0]))
            writer.writeheader()
            writer.writerows(summary)

    total = sum(m["result"] == "PASS" for m in summary)
    print(f"\nTOTAL: {total}/{len(summary)} PASS")
    return 0 if total == len(summary) else 1


if __name__ == "__main__":
    raise SystemExit(main())
