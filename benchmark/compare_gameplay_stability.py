#!/usr/bin/env python3
"""Compare identical gameplay benchmark sources linked to different engine builds."""
import argparse
import itertools
import json
import math
import os
from pathlib import Path
import platform
import re
import statistics
import subprocess
import tempfile

from run_axial_windows import general_profile, GENERAL_METRICS

METRICS = ("median_us", "mean_us", "p95_us")


def invoke(path, args):
    data = json.loads(subprocess.check_output([str(path), *map(str, args)], text=True))
    if any(not math.isfinite(v) for v in data.values()):
        raise ValueError("non-finite benchmark result")
    return data


def general(path, scene):
    with tempfile.TemporaryDirectory() as cwd:
        log = subprocess.check_output([str(path), "-b=" + scene, "-w=4", "-r=1", "-s"], text=True, cwd=cwd)
        match = re.search(r"run\s+0\s*:\s*([0-9.eE+-]+)\s*\(ms\)", log)
        if not match:
            raise ValueError("missing general benchmark runtime")
        trace = (Path(cwd) / (scene + "_t4.dat")).read_text()
        return {"total_ms": float(match.group(1)), **general_profile(trace, scene), "trace": trace}


def sample(builds, run, metrics, repeats):
    orders = list(itertools.permutations(builds))
    samples = []
    for i in range(repeats):
        order = orders[i % len(orders)]
        samples.append({name: run(builds[name]) for name in order})
    ratios = {metric: statistics.median(row["candidate"][metric] / row["native"][metric] for row in samples)
              for metric in metrics}
    result = {"samples": samples, "candidate_over_native": ratios, "passed": all(r <= 1 for r in ratios.values())}
    if "previous" in builds:
        result["previous_over_native"] = {m: statistics.median(row["previous"][m] / row["native"][m] for row in samples)
                                          for m in metrics}
        result["candidate_over_previous"] = {m: statistics.median(row["candidate"][m] / row["previous"][m] for row in samples)
                                             for m in metrics}
    return result


def check_stack(report, label, results):
    tolerances = {
        "final_drift": .001, "peak_drift": .001, "final_tilt": .05, "peak_tilt": .05,
        "sat_adjacent": .001, "reported": .001, "floor": .001, "peak_up": .001,
        "late_speed": .001, "late_up": .001, "final_speed": .001,
        "tipped": 0, "escaped": 0, "peak_tipped": 0, "peak_escaped": 0,
    }
    for metric, tolerance in tolerances.items():
        bound = results["native"][metric] + tolerance
        if label.endswith("scene6"):
            # Deliberately unsupported topology: exact native state metrics.
            bound = results["native"][metric]
            failed = results["candidate"][metric] != bound
        else:
            failed = results["candidate"][metric] > bound
        if failed:
            report["stability_failures"].append([label, metric, results["candidate"][metric], bound])
    if label.endswith("scene0"):
        for metric in ("final_drift", "peak_up"):
            if results["candidate"][metric] > .001:
                report["stability_failures"].append([label, metric, results["candidate"][metric], .001])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("native", type=Path, help="directory containing benchmark executables")
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--previous", type=Path)
    parser.add_argument("--repeats", type=int, default=6)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    builds = {"native": args.native.resolve(), "candidate": args.candidate.resolve()}
    if args.previous:
        builds["previous"] = args.previous.resolve()
    if args.repeats < 6 or args.repeats % math.factorial(len(builds)):
        parser.error("use at least six repeats, divisible by the number of build permutations")
    report = {"platform": platform.platform(), "cpu_count": os.cpu_count(), "repeats": args.repeats,
              "accuracy": {}, "timing": {}, "stability_failures": [], "timing_failures": []}

    def save():
        args.output.write_text(json.dumps(report, indent=2) + "\n")

    def add(label, run, metrics):
        result = sample(builds, run, metrics, args.repeats)
        report["timing"][label] = result
        for metric, ratio in result["candidate_over_native"].items():
            if ratio > 1.0:
                report["timing_failures"].append([label, metric, ratio])
        print(label, result["candidate_over_native"], flush=True)
        save()

    for workers in (1, 4):
        for scene in range(6):
            label = f"gameplay_{scene}_w{workers}"
            results = {name: invoke(path / "gameplay_stability", [scene, workers, 600])
                       for name, path in builds.items()}
            report["accuracy"][label] = results
            c = results["candidate"]
            # Absolute physical targets, rather than merely matching an unstable native.
            checks = {"peak_escaped": (c["peak_escaped"], 0)}
            if scene in (0, 1, 2):
                checks.update(final_drift=(c["final_drift"], 0.05), peak_tipped=(c["peak_tipped"], 0))
            if scene in (2, 3, 5):
                checks.update(peak_stretch=(c["peak_stretch"], 0.05), final_stretch=(c["final_stretch"], 0.02))
            if scene == 4:
                # Thin wall begins at x=-.03, sphere starts to its left.
                checks["bullet_max_x"] = (c["bullet_max_x"], -0.03)
            for metric, (value, bound) in checks.items():
                if value > bound:
                    report["stability_failures"].append([label, metric, value, bound])
            add(label, lambda path: invoke(path / "gameplay_stability", [scene, workers, 600, "--timing"]), METRICS)

    for scene in (0, 1, 5, 6):
        label = f"stack_3200_scene{scene}"
        common = ["--height", 50, "--grid", 8, "--workers", 4, "--steps", 1200, "--scene", scene]
        report["accuracy"][label] = {name: invoke(path / "stack_stability", common) for name, path in builds.items()}
        check_stack(report, label, report["accuracy"][label])
        add(label, lambda path: invoke(path / "stack_stability", [*common, "--timing"]), METRICS)

    for scene in ("convex_pile", "large_pyramid", "joint_grid"):
        add(scene, lambda path: general(path / "benchmark", scene), GENERAL_METRICS)

    report["passed"] = not report["stability_failures"] and not report["timing_failures"]
    save()
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
