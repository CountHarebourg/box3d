#!/usr/bin/env python3
"""B012: compare anchor stretch, impact escape, free-pair invariants and full step time."""
import argparse
import json
import math
from pathlib import Path
import platform
import statistics
import subprocess

TIMING = ("median_us", "mean_us", "p95_us")
CONFIG = ("backend", "solver_attempted_islands", "solver_eligible_islands", "solver_solved_islands", "solver_fallback_islands", "solver_gather_fallback_islands", "solver_linear_solve_fallback_islands", "solver_linear_max_iteration_fallback_islands", "solver_linear_breakdown_fallback_islands", "solver_linear_residual_fallback_islands", "solver_linear_invalid_fallback_islands", "solver_commit_fallback_islands", "solver_total_iterations", "solver_total_factorization_steps", "solver_max_relative_residual", "scene", "ratio", "copies", "workers", "steps", "speed", "soft", "substeps", "timing_only", "no_ccd")


def invoke(executable, args):
    result = json.loads(subprocess.check_output([str(executable), *map(str, args)], text=True))
    if any(isinstance(value, (int, float)) and not math.isfinite(value) for value in result.values()):
        raise ValueError("non-finite ragdoll measurement")
    return result


def accuracy_cases():
    for workers in (1, 4):
        for scene in range(6):
            ratios = (0, 1, 10, 100, 1000) if scene == 2 else (1, 10, 100, 1000)
            for ratio in ratios:
                yield (scene, ratio, 1, workers, 360, 18)
        for ratio in (1, 10, 100, 1000):
            yield (3, ratio, 1, workers, 360, 100)
        for scene in (0, 1, 3, 4, 5):
            yield (scene, 10, 1, workers, 360, 18, "--soft")
        for speed in (40, 100):
            yield (2, 0, 1, workers, 360, speed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("native", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--expect-backend", choices=("CG", "LDLT"))
    parser.add_argument("--repeats", default=6, type=int)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if args.repeats < 6 or args.repeats % 2:
        parser.error("use at least six balanced paired repeats")
    builds = {"native": args.native.resolve(), "candidate": args.candidate.resolve()}
    report = {"platform": platform.platform(), "accuracy": [], "timing": [], "diagnostic_substeps": [],
              "regressions": [], "target_failures": []}
    for case in accuracy_cases():
        result = {name: invoke(path, case) for name, path in builds.items()}
        n, c = result["native"], result["candidate"]
        if n.get("backend") != "NATIVE":
            raise ValueError(f"native backend mismatch: {n.get('backend')}")
        if args.expect_backend and c.get("backend") != args.expect_backend:
            raise ValueError(f"candidate backend mismatch: expected {args.expect_backend}, got {c.get('backend')}")
        report["accuracy"].append({"args": case, **result})
        if c["scene"] in (0, 1, 4, 5) and not c["soft"] and (
                c["solver_solved_islands"] == 0 or c["solver_fallback_islands"] != 0):
            report["target_failures"].append(
                [case, "adapter_coverage", c["solver_solved_islands"], c["solver_fallback_islands"]])
        # No new geometry escape or worse peak/rms/late stretch by >1 mm.
        for metric in ("peak_stretch", "rms_stretch", "late_stretch", "final_stretch",
                       "escaped_body_frames", "wall_crossed_body_frames"):
            tolerance = .001 if metric.endswith("stretch") else 0
            if c[metric] > n[metric] + tolerance:
                report["regressions"].append([case, metric, n[metric], c[metric]])
        for metric in ("peak_cone_violation_rad", "peak_twist_violation_rad", "peak_hinge_misalignment_rad"):
            if metric in c and metric in n and c[metric] > n[metric] + .01:
                report["regressions"].append([case, metric, n[metric], c[metric]])
        if c["peak_speed"] > n["peak_speed"] * 1.01 + .01:
            report["regressions"].append([case, "peak_speed", n["peak_speed"], c["peak_speed"]])
        if c["soft"] and c["solver_solved_islands"] == 0:
            # Only native fallback is expected to reproduce native physics exactly.
            for metric in c.keys() - set(TIMING) - set(CONFIG):
                if metric.startswith("solver_"):
                    continue
                if c[metric] != n[metric]:
                    report["regressions"].append([case, "soft:" + metric, n[metric], c[metric]])
        if not c["soft"] and c["scene"] != 3:
            goal = .05 if c["scene"] == 2 else .06
            if c["peak_stretch"] > goal:
                report["target_failures"].append([case, "peak_stretch", c["peak_stretch"], goal])
        if c["scene"] == 3 and not c["soft"]:
            initial_energy = .5 * c["ratio"] * c["copies"] * c["speed"] ** 2
            # Free pair: no external force after the single known impulse.
            if c["momentum_error"] > 1e-5 or c["peak_energy"] > initial_energy * 1.0001:
                report["regressions"].append([case, "free_pair_invariants", c["momentum_error"], c["peak_energy"]])
        if c["escaped_body_frames"] or c["wall_crossed_body_frames"]:
            report["target_failures"].append([case, "escape", c["escaped_body_frames"], c["wall_crossed_body_frames"]])

    for scene, ratio in ((0, 1), (0, 100), (1, 100), (2, 0), (2, 100), (4, 100), (5, 100)):
        for workers in (1, 4):
            case = (scene, ratio, 32, workers, 360, 18, "--timing")
            samples = []
            for i in range(args.repeats):
                order = tuple(builds) if i % 2 == 0 else tuple(reversed(builds))
                samples.append({name: invoke(builds[name], case) for name in order})
                if samples[-1]["native"].get("backend") != "NATIVE":
                    raise ValueError("native backend mismatch during timing")
                if args.expect_backend and samples[-1]["candidate"].get("backend") != args.expect_backend:
                    raise ValueError(f"candidate backend mismatch during timing: expected {args.expect_backend}")
            ratios = {m: statistics.median(row["candidate"][m] / row["native"][m] for row in samples) for m in TIMING}
            report["timing"].append({"args": case, "samples": samples, "candidate_over_native": ratios,
                                     "passed": all(r <= 1 for r in ratios.values())})
    # Diagnostic only: more substeps are NOT an accepted no-cost mitigation.
    for scene, ratio in ((0, 100), (0, 1000), (1, 100), (1, 1000), (2, 0), (2, 100)):
        for substeps in (4, 8, 16):
            case = (scene, ratio, 1, 1, 360, 18, f"--substeps={substeps}")
            report["diagnostic_substeps"].append(invoke(builds["native"], case))
    report["passed"] = not report["regressions"] and not report["target_failures"] and all(x["passed"] for x in report["timing"])
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    print("accuracy:", len(report["accuracy"]), "regressions:", len(report["regressions"]),
          "target failures:", len(report["target_failures"]), "timing cases passed:",
          sum(x["passed"] for x in report["timing"]), "/", len(report["timing"]))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
