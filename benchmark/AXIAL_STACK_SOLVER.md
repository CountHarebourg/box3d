# Experimental exact axial stack solver

**Status: opt-in research, not a replacement for the general 3D solver.**
The normal Box3D build is unchanged. The general perturbation acceptance gate
has not passed; do not enable this option globally in a production application.

## Why this works

The original Soft Step solver uses sequential per-point impulses. A small
angular error on a symmetric face contact can propagate through the stack.
Its finite speculative contact band can also miss a fast approaching box.

For a centered, upright, purely axial rectangular box column with zero
restitution, the normal contact problem reduces exactly to one-dimensional
unilateral constraints with a mass-weighted objective. Instead of iterating
over individual contact corners, the experimental solver subtracts cumulative
speculative velocity bounds and applies a pool-adjacent-violators (PAVA)
projection. This is a linear-time exact solve of the resulting axial velocity
inequalities. The position pass includes penetration correction; the second
projection removes correction velocity. At an exactly resting stack the
support impulses are cumulative weights, requiring no iterative solve.

Predictive gaps are computed for adjacent bodies from their actual box
geometry, even before the broad phase creates a manifold. No global
speculative-distance constant, iteration count, friction coefficient, gravity,
or body velocity limit is changed. No body is snapped upright or laterally.
Independent columns are processed in parallel. The stored normal impulses are
distributed to the manifold corners with a centered wrench.

Admission is intentionally narrow: a single rectangular static support,
centered axis-aligned boxes with identical horizontal footprints (heights and
masses may vary), disjoint columns, strictly axial linear motion, zero angular
velocity/torque, zero restitution, no joints, sensors, custom collision/material
callbacks or sleeping/disabled bodies, and continuous collision enabled.
Unsupported configurations fall back to the current general 3D solver.
Scratch limits and a bounded insertion-order check also cause fallback.

## Build

```sh
cmake -S . -B build-base -DCMAKE_BUILD_TYPE=Release \
  -DBOX3D_SAMPLES=OFF -DBOX3D_BENCHMARKS=ON
cmake --build build-base --config Release --target stack_stability

cmake -S . -B build-axial -DCMAKE_BUILD_TYPE=Release \
  -DBOX3D_SAMPLES=OFF -DBOX3D_BENCHMARKS=ON \
  -DBOX3D_EXPERIMENTAL_AXIAL_STACKS=ON
cmake --build build-axial --config Release --target stack_stability axial_stack_checks

./build-axial/benchmark/axial_stack_checks
python benchmark/compare_stack_stability.py \
  ./build-base/benchmark/stack_stability ./build-axial/benchmark/stack_stability \
  --repeats 5 --output comparison.json
```

The existing strict comparator is unchanged. It returns a nonzero exit status
because the 100-box lateral perturbation holdout regresses. The original
falling, touching and compact-fall workloads and all six timing cases pass
their checks. Do not interpret a passing supported scene as a guarantee for
general rigid-body stacks or ragdolls.

## Measured evidence

Linux x86-64, Intel Xeon Platinum 8573C, GCC 14.2, C17/C++17, Release
`-O3 -DNDEBUG -ffp-contract=off`, baseline engine
`c49bcc63b0a4adabab43042cdcafd6cf9d5cedf3`. The complete library was compiled
directly with GCC because CMake was not installed on the test machine.
Raw paired measurements are in `axial_stack_results.json` and
`axial_stack_impact_timing.json`.

### Accuracy (60 Hz, four substeps, 1200 frames, sleep disabled)

| Staggered fall | Baseline lateral drift | Axial drift | Baseline peak adjacent SAT overlap | Axial overlap | Baseline final tipped | Axial tipped |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 50 boxes | 3.433 m | 0 | 0.519 m | 0 | 0 | 0 |
| 100 boxes | 65.683 m | 0 | 0.993 m | 0 | 84 | 0 |
| 3200 boxes (64 columns × 50) | 5.036 m | 0 | 0.528 m | 0 | 0 | 0 |

All three had zero measured positive vertical velocity in the experimental
run, compared with 6.038, 20.725 and 6.038 m/s respectively in the native
solver. The compact-fall scenes had at most 7.63 micrometres of measured
adjacent overlap at height 100 (float roundoff).

### Performance

Five alternating paired repeats, timing only world steps. Speedup is the
reduction in frame time from the median paired ratio, not a guaranteed
machine-independent gain. The full mean and p95 gates also passed.

| Grid / workers | Scene | Baseline median µs | Axial median µs | Paired frame-time reduction |
| --- | --- | ---: | ---: | ---: |
| 4×4 / 1 | Staggered fall | 413.69 | 178.10 | 57.0% |
| 4×4 / 1 | Touching | 371.85 | 178.12 | 51.9% |
| 4×4 / 1 | Compact fall | 376.70 | 178.36 | 52.7% |
| 8×8 / 4 | Staggered fall | 1121.78 | 797.21 | 29.8% |
| 8×8 / 4 | Touching | 928.73 | 759.82 | 18.8% |
| 8×8 / 4 | Compact fall | 973.10 | 790.07 | 20.8% |


A separate three-repeat impact-window test (first 360 frames for 50-high
stacks, 600 frames for 100-high stacks) also passed all three timing metrics:

| Height / grid / workers | Median frame-time reduction | Mean reduction | p95 reduction |
| --- | ---: | ---: | ---: |
| 50 / 4×4 / 1 | 46.7% | 41.8% | 48.9% |
| 50 / 8×8 / 4 | 9.3% | 2.4% | 6.5% |
| 100 / 4×4 / 1 | 81.2% | 74.5% | 79.1% |
| 100 / 8×8 / 4 | 67.2% | 61.6% | 74.9% |

### Verified limitations and tests

- The 100-box lateral impulse scene regressed from 3.122 m final drift to
  3.651 m after leaving the exact axial path. Eight measured accuracy metrics
  in that case and one upward-velocity metric in the 50-box perturbation
  case exceeded the original regression tolerances. These failures are kept
  in the raw report.
- The experimental solver passed the existing Box3D test suite.
- Focused checks also passed a debug build with `BOX3D_VALIDATE` and
  UndefinedBehaviorSanitizer enabled.
- The focused checks verified different box heights/densities, one and four
  workers, conservation of vertical momentum in a zero-gravity inelastic
  collision, and a lateral impulse that correctly leaves the axial path.
- With the option disabled, the release solver object's machine-code
  `.text` section matched the native baseline byte-for-byte.

The next research problem is a general coupled normal/friction solve or a
physically consistent handoff from the exact axial solution to Soft Step.
Do not add alignment snapping or extra numerical damping simply to pass the
perturbation benchmark.
