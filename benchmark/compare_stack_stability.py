#!/usr/bin/env python3
"""Compare release builds of the same stack_stability benchmark, not engine settings."""
import argparse
import json
from pathlib import Path
import statistics
import subprocess


def run(executable, case, timing):
    height, grid, workers, scene = case
    args = [str(executable), "--height", str(height), "--grid", str(grid),
            "--workers", str(workers), "--scene", str(scene)]
    if timing:
        args.append("--timing")
    return json.loads(subprocess.check_output(args, text=True))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--extended", action="store_true",
                        help="add independent lateral/offset accuracy and timing holdouts")
    parser.add_argument("--output", type=Path, default=Path("stack-comparison.json"))
    args = parser.parse_args()
    if args.repeats < 3:
        parser.error("at least three paired repeats are required")
    baseline, candidate = args.baseline.resolve(), args.candidate.resolve()

    accuracy_cases = [(h, 1, 1, s) for h in (10, 50, 100) for s in range(4)]
    accuracy_cases += [(50, 8, 4, s) for s in (0, 1, 2)]
    timing_cases = [(50, g, w, s) for g, w in ((4, 1), (8, 4)) for s in (0, 1, 2)]
    if args.extended:
        # Do not tune against only the original heights. Tall holdouts expose
        # solver changes that look good at 50/100 boxes but collapse at 125.
        accuracy_cases += [(h, 1, 1, s)
                           for h in (20, 25, 35, 60, 75, 90, 110, 125, 150)
                           for s in (3, 5)]
        accuracy_cases += [(h, 1, 1, 5) for h in (10, 50, 100)]
        accuracy_cases += [(50, 8, 4, s) for s in (3, 5)]
        timing_cases += [(50, g, w, s) for g, w in ((4, 1), (8, 4)) for s in (3, 5)]
    # Units: metres, degrees, metres/second, body counts.
    tolerances = {
        "final_drift": 0.001, "peak_drift": 0.001, "final_tilt": 0.05,
        "peak_tilt": 0.05, "sat_adjacent": 0.001, "reported": 0.001,
        "floor": 0.001, "peak_up": 0.001, "late_speed": 0.001,
        "late_up": 0.001, "final_speed": 0.001, "tipped": 0,
        "escaped": 0, "peak_tipped": 0, "peak_escaped": 0,
    }
    result = {"extended": args.extended, "accuracy": [], "timing": [], "failures": []}
    for case in accuracy_cases:
        a, b = run(baseline, case, False), run(candidate, case, False)
        result["accuracy"].append({"case": case, "baseline": a, "candidate": b})
        for metric, tolerance in tolerances.items():
            if b[metric] > a[metric] + tolerance:
                result["failures"].append([case, metric, a[metric], b[metric]])
        if case in ((50, 1, 1, 0), (50, 8, 4, 0)):
            if b["final_drift"] > 0.8 * a["final_drift"]:
                result["failures"].append([case, "target drift improvement <20%",
                                           a["final_drift"], b["final_drift"]])
        print("accuracy", case, flush=True)

    # Run performance in isolation from per-frame geometry inspection. Alternate
    # ordering for each pair to reduce systematic first/second-run bias.
    for case in timing_cases:
        samples = []
        for i in range(args.repeats):
            if i % 2:
                b, a = run(candidate, case, True), run(baseline, case, True)
            else:
                a, b = run(baseline, case, True), run(candidate, case, True)
            samples.append({"baseline": a, "candidate": b})
        ratios = {}
        for metric in ("median_us", "mean_us", "p95_us"):
            ratio = statistics.median(s["candidate"][metric] / s["baseline"][metric]
                                      for s in samples)
            ratios[metric] = ratio
            if ratio > 1.0:
                result["failures"].append([case, metric, "ratio <= 1.0", ratio])
        result["timing"].append({"case": case, "ratios": ratios, "samples": samples})
        print("timing", case, ratios, flush=True)

    result["passed"] = not result["failures"]
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print("PASS" if result["passed"] else "NOT ACCEPTED", len(result["failures"]),
          "failures; report:", args.output)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
