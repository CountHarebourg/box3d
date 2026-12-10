#!/usr/bin/env python3
"""Build and compare the native and experimental support-chain Box3D Release solvers.

Run through Run.bat. No third-party Python packages are required.
The support-chain and axial compile options are intentionally hardcoded.
"""
import datetime as dt
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import re
import shutil
import statistics
import subprocess
import sys
import traceback
import zipfile

ROOT = Path(__file__).resolve().parents[1]
REPEATS = 5
FALLBACK_REPEATS = 24
FALLBACK_CONTROL_REPEATS = 12
GENERAL_REPEATS = 8
JOBS = min(8, os.cpu_count() or 1)
METRICS = ("median_us", "mean_us", "p95_us")
GENERAL_METRICS = ("total_ms", "median_us", "p95_us", "median_all_us", "p95_all_us")
GENERAL_FRAMES = {"convex_pile": 500, "large_pyramid": 200, "joint_grid": 100}


def general_profile(text, scene):
    # benchmark/main.c writes raw numeric rows with no header. Preserve
    # the historical post-first-frame gate and add an all-frame gate.
    rows = [tuple(map(float, line.split())) for line in text.splitlines() if line.strip()]
    if len(rows) != GENERAL_FRAMES[scene]:
        raise ValueError(f"{scene}: expected {GENERAL_FRAMES[scene]} frame timings, got {len(rows)}")
    if any(len(row) != 7 or any(not math.isfinite(v) or v < 0 for v in row) for row in rows):
        raise ValueError(f"{scene}: invalid frame timing row")
    metrics = {"frame_count": len(rows), "first_frame_us": rows[0][0] * 1000.0}
    for suffix, frames in (("", rows[1:]), ("_all", rows)):
        timings = sorted(row[0] * 1000.0 for row in frames)
        metrics[f"median{suffix}_us"] = statistics.median(timings)
        metrics[f"p95{suffix}_us"] = timings[max(0, int(0.95 * len(timings)) - 1)]
    metrics["phase_total_ms"] = dict(zip(
        ("step", "pairs", "collide", "constraints", "transforms", "refit", "sleep"),
        (math.fsum(column) for column in zip(*rows))))
    return metrics


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def cache_info(path):
    prefixes = (
        "CMAKE_GENERATOR", "CMAKE_BUILD_TYPE:", "CMAKE_C_COMPILER:",
        "CMAKE_CXX_COMPILER:", "CMAKE_C_FLAGS", "CMAKE_CXX_FLAGS",
        "CMAKE_MAKE_PROGRAM:", "BOX3D_", "BUILD_SHARED_LIBS:",
    )
    return [line for line in path.read_text(encoding="utf-8", errors="replace").splitlines()
            if line.startswith(prefixes)]


def find_cmake():
    cmake = shutil.which("cmake")
    if cmake or os.name != "nt":
        return cmake
    # A double-clicked batch file may not inherit the Visual Studio
    # Developer Prompt PATH, even when CMake is installed with VS.
    program_files = os.environ.get("ProgramFiles")
    if program_files:
        standalone = Path(program_files) / "CMake" / "bin" / "cmake.exe"
        if standalone.is_file():
            return str(standalone)
    program_files_x86 = os.environ.get("ProgramFiles(x86)")
    if program_files_x86:
        vswhere = Path(program_files_x86) / "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
        if vswhere.is_file():
            try:
                found = subprocess.check_output(
                    [str(vswhere), "-latest", "-products", "*", "-find",
                     r"Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"],
                    text=True, timeout=15)
                for line in found.splitlines():
                    if Path(line.strip()).is_file():
                        return line.strip()
            except (OSError, subprocess.SubprocessError):
                pass
    return None


class Run:
    def __init__(self):
        stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        self.out = ROOT / "Experiments" / "_output" / "AXIAL" / stamp
        self.build = ROOT / "build" / "axial-runs" / stamp
        self.archive = self.out.parent / ("BOX3D_AXIAL_" + stamp + "_SEND_ME.zip")
        self.out.mkdir(parents=True)
        self.report = {
            "started": dt.datetime.now().isoformat(),
            "platform": platform.platform(),
            "machine": platform.machine(),
            "processor": platform.processor(),
            "logical_cpus": os.cpu_count(),
            "python": sys.version,
            "parallel_build_jobs": JOBS,
            "paired_repeats": REPEATS,
            "fallback_paired_repeats": FALLBACK_REPEATS,
            "fallback_control_repeats": FALLBACK_CONTROL_REPEATS,
            "general_paired_repeats": GENERAL_REPEATS,
            "commands": [],
            "builds": {},
            "tests": {},
            "errors": [],
            "comparison": None,
            "holdouts": {},
            "holdout_failures": [],
        }

    def run(self, name, args, timeout=300, cwd=None):
        log = self.out / (name + ".log")
        argv = [str(a) for a in args]
        print("  " + name, flush=True)
        entry = {"name": name, "argv": argv, "cwd": str(cwd or self.out), "log": log.name}
        self.report["commands"].append(entry)
        with log.open("wb") as f:
            try:
                result = subprocess.run(argv, cwd=str(cwd or self.out),
                                        stdout=f, stderr=subprocess.STDOUT,
                                        timeout=timeout, check=False)
                entry["returncode"] = result.returncode
                return result.returncode
            except (OSError, subprocess.TimeoutExpired) as exc:
                entry["returncode"] = None
                entry["error"] = str(exc)
                f.write(("\n" + str(exc) + "\n").encode("utf-8", errors="replace"))
                return None

    def error(self, message):
        print("ERROR: " + message, flush=True)
        self.report["errors"].append(message)

    def build_variant(self, cmake, name, experimental):
        build = self.build / name
        option = "ON" if experimental else "OFF"
        info = {"experimental_axial_stacks": option, "experimental_support_chains": option, "build_directory": str(build)}
        self.report["builds"][name] = info
        # Fresh directories avoid stale CMake or incremental-build artifacts.
        # CMake chooses the installed Visual Studio generator (2022/2026, etc.).
        configure = [
            cmake, "-S", ROOT, "-B", build,
            "-DCMAKE_BUILD_TYPE=Release",
            "-DBUILD_SHARED_LIBS=OFF",
            "-DBOX3D_SAMPLES=OFF", "-DBOX3D_BENCHMARKS=ON",
            "-DBOX3D_UNIT_TESTS=ON", "-DBOX3D_DOCS=OFF",
            "-DBOX3D_VALIDATE=OFF", "-DBOX3D_PROFILE=OFF",
            "-DBOX3D_SANITIZE=OFF", "-DBOX3D_COMPILE_WARNING_AS_ERROR=OFF",
            "-DBOX3D_DISABLE_SIMD=OFF", "-DBOX3D_DOUBLE_PRECISION=OFF",
            "-DBOX3D_EXPERIMENTAL_AXIAL_STACKS=" + option,
            "-DBOX3D_EXPERIMENTAL_SUPPORT_CHAINS=" + option,
        ]
        info["configure_exit"] = self.run(name + "_configure", configure, 600, ROOT)
        cache = build / "CMakeCache.txt"
        if cache.is_file():
            info["cache"] = cache_info(cache)
        if info["configure_exit"] != 0:
            self.error(name + " configuration failed; see " + name + "_configure.log")
            return None
        targets = ["stack_stability", "test", "benchmark", "joint_state_checks", "general_state_checks"]
        if experimental:
            targets.extend(("axial_stack_checks", "support_chain_checks"))
        info["build_exit"] = self.run(
            name + "_build", [cmake, "--build", build, "--config", "Release",
                              "--target", *targets, "--parallel", JOBS], 1800, ROOT)
        if info["build_exit"] != 0:
            self.error(name + " build failed; see " + name + "_build.log")
            return None
        exes = {}
        suffix = ".exe" if os.name == "nt" else ""
        for target in targets:
            paths = [build / "bin" / "Release" / (target + suffix),
                     build / "bin" / (target + suffix)]
            exe = next((p for p in paths if p.is_file()), None)
            if exe is None:
                self.error(name + ": could not find Release executable " + target)
                return None
            exes[target] = exe
        info["executables"] = {k: {"path": str(v), "sha256": digest(v)}
                               for k, v in exes.items()}
        return exes

    def bench(self, exe, name, args):
        rc = self.run(name, [exe, *args], timeout=300)
        if rc != 0:
            raise RuntimeError(name + " failed, see " + name + ".log")
        return json.loads((self.out / (name + ".log")).read_text(encoding="utf-8"))

    def holdouts(self, native, axial):
        for name, exe in (("native", native), ("axial", axial)):
            for scene in (4, 5, 6):
                key = name + "_scene" + str(scene)
                try:
                    self.report["holdouts"][key] = self.bench(
                        exe, key, ["--height", "100" if scene == 4 else "50",
                                   "--scene", str(scene)])
                except Exception as exc:
                    self.error(str(exc))
        # Separately time non-axial fallback and the initial impact window.
        cases = [
            ("fallback_800", 50, 4, 1, 6, 1200),
            ("fallback_3200", 50, 8, 4, 6, 1200),
            ("impact_800", 50, 4, 1, 0, 360),
            ("impact_3200", 50, 8, 4, 0, 360),
        ]
        for label, height, grid, workers, scene, frames in cases:
            args = ["--height", str(height), "--grid", str(grid),
                    "--workers", str(workers), "--scene", str(scene),
                    "--steps", str(frames), "--timing"]
            samples = []
            record = {"samples": samples}
            self.report["holdouts"][label] = record
            try:
                # Even sample count balances which executable runs first.
                repeats = FALLBACK_REPEATS if label.startswith("fallback_") else REPEATS
                for i in range(repeats):
                    order = [("native", native), ("axial", axial)]
                    if i % 2:
                        order.reverse()
                    sample = {}
                    for mode, exe in order:
                        sample[mode] = self.bench(exe, f"{label}_{i + 1}_{mode}", args)
                    samples.append(sample)
                record["ratios_axial_over_native"] = {
                    m: statistics.median(s["axial"][m] / s["native"][m] for s in samples)
                    for m in METRICS
                }
                if label.startswith("fallback_"):
                    half = repeats // 2
                    record["half_ratios_diagnostic_only"] = [
                        {m: statistics.median(s["axial"][m] / s["native"][m]
                                              for s in part) for m in METRICS}
                        for part in (samples[:half], samples[half:])
                    ]
            except Exception as exc:
                self.error(str(exc))

        # A/A control: quantify timing variability when identical native binaries
        # are compared. These measurements are diagnostic only, and cannot
        # waive a failure in any candidate/native performance metric.
        control = {"samples": []}
        self.report["fallback_native_control"] = control
        args = ["--height", "50", "--grid", "8", "--workers", "4",
                "--scene", "6", "--steps", "1200", "--timing"]
        try:
            for i in range(FALLBACK_CONTROL_REPEATS):
                order = ("a", "b") if i % 2 == 0 else ("b", "a")
                sample = {}
                for mode in order:
                    sample[mode] = self.bench(native, f"fallback_control_{i + 1}_{mode}", args)
                control["samples"].append(sample)
            control["ratios_b_over_a"] = {
                m: statistics.median(s["b"][m] / s["a"][m] for s in control["samples"])
                for m in METRICS
            }
        except Exception as exc:
            self.error(str(exc))

        # Separate diagnostics: inspect setup/solve phase costs without changing
        # the strict timing samples or their acceptance thresholds.
        for scene, steps in ((1, 1200), (0, 360), (5, 1200)):
            for mode, exe in (("native", native), ("axial", axial)):
                key = f"profile_scene{scene}_{mode}"
                try:
                    self.report["holdouts"][key] = self.bench(
                        exe, key, ["--height", "50", "--grid", "8", "--workers", "4",
                                   "--scene", str(scene), "--steps", str(steps), "--timing", "--profile"])
                except Exception as exc:
                    self.error(str(exc))

        # The unloaded top box intentionally travels 0.9 m. Treating all
        # lateral drift as an error would reward suppression of its impulse.
        failures = self.report["holdout_failures"]
        unloaded = self.report["holdouts"].get("axial_scene4")
        if unloaded:
            for metric, expected, tolerance in (
                ("final_drift", 0.9, 0.001),
                ("final_speed", 0.05, 0.001),
                ("peak_up", 0.0, 0.001),
                ("peak_tilt", 0.0, 0.05),
                ("sat_adjacent", 0.0, 0.001),
                ("peak_tipped", 0, 0),
                ("peak_escaped", 0, 0),
            ):
                if abs(unloaded[metric] - expected) > tolerance:
                    failures.append(["scene4", metric, expected, unloaded[metric]])
        a = self.report["holdouts"].get("native_scene6")
        b = self.report["holdouts"].get("axial_scene6")
        if a and b:
            for metric, value in a.items():
                if not metric.endswith("_us") and b[metric] != value:
                    failures.append(["scene6_fallback_state", metric, value, b[metric]])
        for name, data in self.report["holdouts"].items():
            for metric, ratio in data.get("ratios_axial_over_native", {}).items():
                if ratio > 1.0:
                    failures.append([name, metric, "ratio <= 1.0", ratio])

    def general_bench(self, exe, key, scene):
        work = self.build / "general-work" / key
        work.mkdir(parents=True)
        rc = self.run(key, [exe, "-b=" + scene, "-w=4", "-r=1", "-s"], 600, work)
        if rc != 0:
            raise RuntimeError(key + " failed, see " + key + ".log")
        log = (self.out / (key + ".log")).read_text(encoding="utf-8", errors="replace")
        match = re.search(r"run\s+0\s*:\s*([0-9.eE+-]+)\s*\(ms\)", log)
        if not match:
            raise RuntimeError(key + ": missing runtime")
        data = work / (scene + "_t4.dat")
        shutil.copyfile(data, self.out / (key + ".dat"))
        metrics = general_profile(data.read_text(encoding="utf-8"), scene)
        return {"total_ms": float(match.group(1)), **metrics}

    def general_holdouts(self, native, axial):
        # These scenes are independent of the original stack benchmark.
        # Keep the same strict gate, and save the complete frame traces.
        metrics = GENERAL_METRICS
        for scene in ("convex_pile", "large_pyramid", "joint_grid"):
            label = "general_" + scene
            samples = []
            record = {"samples": samples}
            self.report["holdouts"][label] = record
            try:
                for i in range(GENERAL_REPEATS):
                    order = [("native", native), ("axial", axial)]
                    if i % 2:
                        order.reverse()
                    sample = {}
                    for mode, exe in order:
                        sample[mode] = self.general_bench(exe, f"{label}_{i + 1}_{mode}", scene)
                    samples.append(sample)
                ratios = {m: statistics.median(s["axial"][m] / s["native"][m] for s in samples)
                          for m in metrics}
                record["ratios_axial_over_native"] = ratios
                for metric, ratio in ratios.items():
                    if ratio > 1.0:
                        self.report["holdout_failures"].append([label, metric, "ratio <= 1.0", ratio])
            except Exception as exc:
                self.error(str(exc))

    def general_native_control(self, native):
        # Independent A/A timing controls for the two contact-heavy scenes.
        # They are diagnostic only: no failed candidate/native metric is waived.
        metrics = GENERAL_METRICS
        controls = self.report["general_native_control"] = {}
        for scene in ("convex_pile", "large_pyramid"):
            samples = []
            record = controls[scene] = {"samples": samples}
            try:
                for i in range(GENERAL_REPEATS):
                    modes = ("a", "b") if i % 2 == 0 else ("b", "a")
                    sample = {}
                    for mode in modes:
                        key = f"general_control_{scene}_{i + 1}_{mode}"
                        sample[mode] = self.general_bench(native, key, scene)
                    samples.append(sample)
                record["ratios_b_over_a"] = {
                    m: statistics.median(s["b"][m] / s["a"][m] for s in samples)
                    for m in metrics
                }
            except Exception as exc:
                self.error(str(exc))

    def execute(self):
        # RC is CMake's Windows resource-compiler override, not an exit code.
        # An older Run.bat used RC=1; ignore numeric values inherited from
        # that launcher or another script, without touching real RC paths.
        rc_override = os.environ.get("RC", "").strip()
        if rc_override.isdecimal():
            del os.environ["RC"]
            self.report["ignored_numeric_rc_environment"] = rc_override
            print("Ignoring invalid numeric RC environment value: " + rc_override, flush=True)
        cmake = find_cmake()
        git = shutil.which("git")
        if git:
            self.run("git_revision", [git, "-C", ROOT, "rev-parse", "HEAD"])
            self.run("git_status", [git, "-C", ROOT, "status", "--short"])
        if not cmake:
            self.error("CMake was not found on PATH. Install CMake and Visual Studio C++ tools.")
            return
        self.run("cmake_version", [cmake, "--version"])
        print("\nBuilding native and experimental Release binaries...", flush=True)
        variants = {name: self.build_variant(cmake, name, enabled)
                    for name, enabled in (("native", False), ("axial", True))}
        print("\nRunning focused and engine tests...", flush=True)
        for name, exes in variants.items():
            if exes is None:
                continue
            # Keep unit-test recording scratch files outside the report directory.
            work = self.build / name / "test-work"
            work.mkdir()
            for target in ("test", "axial_stack_checks", "support_chain_checks"):
                if target not in exes:
                    continue
                key = name + "_" + target
                rc = self.run(key, [exes[target]], 600, work)
                self.report["tests"][key] = rc
                if rc != 0:
                    self.error(key + " failed; see " + key + ".log")
        if not all(variants.values()):
            return
        for kind in ("joint", "general"):
            target = kind + "_state_checks"
            print(f"\nComparing {kind}-state fingerprints...", flush=True)
            fingerprints = {}
            for mode, exes in variants.items():
                key = mode + "_" + target
                rc = self.run(key, [exes[target]], 600)
                if rc != 0:
                    self.error(key + " failed; see " + key + ".log")
                else:
                    fingerprints[mode] = (self.out / (key + ".log")).read_text(encoding="utf-8").splitlines()
            if len(fingerprints) == 2:
                matched = (fingerprints["native"] == fingerprints["axial"]
                           and len(fingerprints["native"]) == 4)
                self.report[kind + "_state_fingerprints"] = fingerprints
                self.report["tests"][kind + "_state_match"] = 0 if matched else 1
                if not matched:
                    self.error(f"Native and experimental {kind}-state fingerprints differ")
        native = variants["native"]["stack_stability"]
        axial = variants["axial"]["stack_stability"]
        print("\nRunning paired stability/performance comparison (this can take several minutes)...", flush=True)
        comparison = self.out / "stack_comparison.json"
        rc = self.run("compare_stack_stability",
                      [sys.executable, ROOT / "benchmark" / "compare_stack_stability.py",
                       native, axial, "--repeats", REPEATS, "--extended", "--output", comparison], 2400)
        if comparison.is_file():
            data = json.loads(comparison.read_text(encoding="utf-8"))
            self.report["comparison"] = {"returncode": rc, "passed": data["passed"],
                                         "failures": data["failures"],
                                         "timing_ratios": [{"case": x["case"], "ratios": x["ratios"]}
                                                           for x in data["timing"]]}
            if rc not in (0, 1):
                self.error("Comparison exited unexpectedly: " + str(rc))
        else:
            self.error("Comparison did not produce a report; see compare_stack_stability.log")
        print("\nRunning unloading, fallback and impact holdouts...", flush=True)
        self.holdouts(native, axial)
        print("\nRunning general convex-pile, pyramid and joint-grid holdouts...", flush=True)
        self.general_holdouts(variants["native"]["benchmark"], variants["axial"]["benchmark"])
        print("\nRunning identical-native contact timing controls (diagnostic only)...", flush=True)
        self.general_native_control(variants["native"]["benchmark"])

    def finish(self):
        self.report["finished"] = dt.datetime.now().isoformat()
        comp = self.report["comparison"]
        if self.report["errors"] or comp is None:
            status = "ERROR"
        elif comp["passed"] and not self.report["holdout_failures"]:
            status = "PASS"
        else:
            status = "REVIEW REQUIRED"
        self.report["status"] = status
        write_json(self.out / "report.json", self.report)
        lines = ["Box3D support-chain solver test", "Status: " + status,
                 "Native: EXPERIMENTAL_AXIAL_STACKS=OFF, EXPERIMENTAL_SUPPORT_CHAINS=OFF",
                 "Candidate: EXPERIMENTAL_AXIAL_STACKS=ON, EXPERIMENTAL_SUPPORT_CHAINS=ON",
                 "Build: Release, SIMD enabled, heavy validation disabled",
                 "Timing ratios: axial/native (below 1.0 is faster)", ""]
        for key, rc in self.report["tests"].items():
            lines.append(f"{key}: {'PASS' if rc == 0 else 'FAIL'} ({rc})")
        if comp:
            lines += ["", f"Extended strict gate: {'PASS' if comp['passed'] else 'NOT ACCEPTED'}",
                      f"Failed metrics: {len(comp['failures'])}"]
            for x in comp["timing_ratios"]:
                lines.append(f"{x['case']}: {x['ratios']}")
        lines += ["", "Additional workloads:"]
        for key, data in self.report["holdouts"].items():
            if "ratios_axial_over_native" in data:
                lines.append(f"{key}: {data['ratios_axial_over_native']}")
            elif "peak_up" in data:
                lines.append(f"{key}: drift={data['final_drift']:.6g} m, "
                             f"peak_up={data['peak_up']:.6g} m/s, tilt={data['peak_tilt']:.6g} deg")
        control = self.report.get("fallback_native_control", {})
        if "ratios_b_over_a" in control:
            lines += ["", "Identical-native control (diagnostic only): " + str(control["ratios_b_over_a"])]
        for scene, data in self.report.get("general_native_control", {}).items():
            if "ratios_b_over_a" in data:
                lines += [f"Identical-native {scene} control (diagnostic only): {data['ratios_b_over_a']}"]
        lines += ["", f"Additional failed checks: {len(self.report['holdout_failures'])}"]
        for failure in self.report["holdout_failures"]:
            lines.append(str(failure))
        lines += ["", "The support-chain solver is opt-in and remains experimental.",
                  "Send the ZIP even if the status is REVIEW REQUIRED or ERROR.", "", *self.report["errors"]]
        (self.out / "SUMMARY.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
        # Only logs and measurements, never source, binaries, or the build tree.
        with zipfile.ZipFile(self.archive, "w", zipfile.ZIP_DEFLATED) as z:
            for path in sorted(self.out.iterdir()):
                if path.is_file():
                    z.write(path, path.name)
        print("\n" + "\n".join(lines), flush=True)
        print("\nSEND THIS ZIP: " + str(self.archive), flush=True)
        return {"PASS": 0, "REVIEW REQUIRED": 1, "ERROR": 2}[status]


def main():
    run = Run()
    print("Box3D support-chain experimental test runner")
    print("Results: " + str(run.out), flush=True)
    try:
        run.execute()
    except Exception:
        run.error("Unexpected runner failure; see runner_exception.log")
        (run.out / "runner_exception.log").write_text(traceback.format_exc(), encoding="utf-8")
    except KeyboardInterrupt:
        run.error("Run interrupted by user; partial results are included.")
    return run.finish()


if __name__ == "__main__":
    sys.exit(main())
