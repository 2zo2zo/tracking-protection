"""Evaluate offline integrated scenarios. Intended CLI: python test_integrated.py."""
import argparse
import csv
from pathlib import Path
import numpy as np

if __package__:
    from .simulate_cutin import (run, save_csv, CASES, MIN_MARGIN, MAX_HOLD_ERROR)
else:
    from simulate_cutin import (run, save_csv, CASES, MIN_MARGIN, MAX_HOLD_ERROR)

TOL = 1e-9


def evaluate(case, rows):
    col = lambda key: np.asarray([r[key] for r in rows])
    t, mode, alarm = col("time"), col("mode"), col("alarm")
    after_init = t >= .3-TOL
    hold = mode == 2
    hold_error = col("tracking_error")[hold]
    worker_min, road_min = float(min(col("worker_gap"))), float(min(col("road_gap")))
    hold_max = float(np.max(hold_error)) if hold_error.size else np.nan
    req_hold = case not in ("TC02","TC03","TC08")
    checks = {
        "Worker Safety Distance": worker_min >= MIN_MARGIN-TOL,
        "Road Safety Distance": road_min >= MIN_MARGIN-TOL,
        "HOLD Tracking Error": (bool(hold_error.size and np.isfinite(hold_error).all()
                                and hold_max <= MAX_HOLD_ERROR+TOL)
                                if req_hold or hold_error.size else None),
        "Collision": not col("collision").any(),
        "Boundary Violation": not col("boundary_violation").any(),
        "Numerical Data Validity": bool(col("valid").all()),
        "Safety Margin": bool(col("margin_ok").all())
    }
    starts = np.r_[True, mode[1:] != mode[:-1]]
    hold_entries = np.flatnonzero(starts & hold)
    release_entries = np.flatnonzero(starts & (mode == 3))
    released = bool(release_entries.size and mode[-1] == 0 and alarm[-1] == 0
                    and not col("fault")[-1] and col("clear")[release_entries].all())
    ordered = bool(hold_entries.size and release_entries.size
                   and hold_entries[0] < release_entries[0])
    no_stop = not np.any(after_init & (mode == 4))

    def all_in(mask, condition):
        return bool(mask.any() and np.all(condition[mask]))

    def fault_checks(mask, prefix):
        checks[f"{prefix} STOP"] = all_in(mask, mode == 4)
        checks[f"{prefix} Alarm"] = all_in(mask, alarm == 1)
        checks[f"{prefix} Input Response"] = all_in(mask, col("reason") == "input_or_area_invalid")
        event = np.flatnonzero(mask)
        later = release_entries[release_entries > event[0]] if event.size else np.array([])
        checks["Fault Latch Until Release"] = bool(event.size and later.size
                                         and np.all(mode[event[0]:later[0]] == 4)
                                         and np.all(col("fault")[event[0]:later[0]] == 1))
        checks["Risk Release"] = released

    if case == "TC01":
        checks.update({"Cut-in Entry": bool(np.any(mode == 1)), "HOLD then RELEASE": ordered,
                       "No Unexpected STOP": no_stop, "Risk Release": released})
    elif case == "TC02":
        checks.update({"Timing Shortage STOP": bool(np.any(after_init & (mode == 4) &
                                     (col("reason") == "insufficient_time"))),
                       "STOP Alarm": all_in(after_init & (mode == 4), alarm == 1),
                       "Risk Release": released})
    elif case == "TC03":
        checks.update({"Normal Driving": all_in(after_init, mode == 0),
                       "No False Alarm": all_in(after_init, alarm == 0)})
    elif case == "TC04":
        continuous = bool(ordered and np.all(mode[hold_entries[0]:release_entries[0]] == 2)
                          and t[release_entries[0]]-t[hold_entries[0]] >= 5.)
        checks.update({"Continuous HOLD": continuous, "No Unexpected STOP": no_stop,
                       "Risk Release": released})
    elif case == "TC05":
        twice = bool(len(hold_entries) == len(release_entries) == 2
                     and hold_entries[0] < release_entries[0] < hold_entries[1] < release_entries[1])
        checks.update({"Two Ordered HOLD/RELEASE Cycles": twice, "No Unexpected STOP": no_stop,
                       "Risk Release": released})
    elif case == "TC06":
        mask = col("detected") == 0
        fault_checks(mask,"Detection Loss")
        checks["Detection Loss Reason"] = all_in(mask,col("prediction_reason")=="detection_lost")
    elif case == "TC07":
        mask = np.r_[False,np.diff(col("worker_id")) != 0]
        fault_checks(mask,"ID Change")
        checks["ID Reset Response"] = all_in(mask,col("prediction_reason")=="warmup")
    elif case == "TC08":
        mask = col("area_clear") == 0
        fault_checks(mask,"Obstacle")
        checks["Cut-in Before Obstacle"] = bool(mask.any() and np.any(mode[:np.flatnonzero(mask)[0]]==1))
    elif case == "TC09":
        checks.update({"Noise Robustness - No STOP": no_stop,
                       "HOLD Under Noise": bool(hold_entries.size), "Release Under Noise": released})
    elif case == "TC10":
        mask = np.isclose(t,10.5,atol=TOL,rtol=0)
        fault_checks(mask,"Outlier")
        checks["Outlier Reset Response"] = all_in(mask,col("prediction_reason")=="outlier_reset")
        checks["HOLD Before Outlier"] = bool(mask.any() and np.any(hold[:np.flatnonzero(mask)[0]]))
    overall = all(bool(value) for value in checks.values() if value is not None)
    return checks,dict(case=case, result="PASS" if overall else "FAIL",
                       min_worker_gap=worker_min, min_road_gap=road_min,
                       max_hold_error=hold_max, hold_entries=len(hold_entries),
                       release_entries=len(release_entries))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case",choices=CASES,help="Evaluate a single scenario; default: all ten")
    parser.add_argument("--seed",type=int,default=42)
    args = parser.parse_args()
    results = Path("results")
    summary = []
    for case in ([args.case] if args.case else CASES):
        _, rows = run(case,args.seed)
        save_csv(rows,results/f"{case}.csv")
        checks, metrics = evaluate(case, rows)
        summary.append(metrics)
        print(f"\n{case} - {CASES[case]}")
        for label,value in checks.items():
            status = "N/A" if value is None else "PASS" if value else "FAIL"
            print(f"{label:35} {status}")
        print(f"Minimum Worker Gap: {metrics['min_worker_gap']:.4f} m")
        print(f"Minimum Road Gap: {metrics['min_road_gap']:.4f} m")
        print(f"Maximum HOLD Error: {metrics['max_hold_error']:.4f} m")
        print("OVERALL RESULT:",metrics["result"])
    with (results/("summary.csv" if not args.case else f"{args.case}_summary.csv")).open(
            "w",newline="",encoding="utf-8") as f:
        writer = csv.DictWriter(f,fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)
    total = sum(m["result"]=="PASS" for m in summary)
    print(f"\nTOTAL: {total}/{len(summary)} PASS")
    return 0 if total == len(summary) else 1


if __name__ == "__main__":
    raise SystemExit(main())
