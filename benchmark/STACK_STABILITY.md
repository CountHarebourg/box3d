# Tall box stack stability

This is a headless reproduction of a falling-stack instability, **not a solver
fix**. It only adds benchmark code; the Box3D library is unchanged.

## Build and compare

Build the same benchmark source against both the reference and candidate
libraries, using identical compiler, optimization, precision and SIMD options:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DBOX3D_SAMPLES=OFF -DBOX3D_BENCHMARKS=ON
cmake --build build --config Release --target stack_stability
./build/benchmark/stack_stability --height 50 --grid 8 --workers 4
```

On Windows use the appropriate Release executable path. The benchmark has no
graphics dependencies of its own; it uses the public API. The Python driver
takes two already-built executables:

```sh
python benchmark/compare_stack_stability.py /path/to/baseline/stack_stability \
  /path/to/candidate/stack_stability --repeats 5 --output comparison.json
```

A failed gate exits with status 1; examine the JSON for every measured value.
Run on idle hardware with fixed power and thread affinity where available.
The speed gate rejects any positive median paired regression in frame median,
mean or p95; repeated runs can distinguish a real regression from noise, but
cannot prove universal performance parity. Also run the existing test suite
and unrelated engine benchmarks before accepting a solver modification.

## Scene and measurements

Each body is a unit cube with default material, under gravity. A grid of
independent columns shares a static floor, with 2 m spacing in both horizontal
directions. Defaults: 60 Hz, four solver substeps, 1200 frames, sleep disabled.
Scene 0 drops a staggered stack (1 m gaps). Scene 1 begins at rest in contact.
Scene 2 drops an initially touching stack from 2 m above the floor. Scene 3 is
scene 1 with a small horizontal impulse to one top body after two seconds.
Scene 4 also removes gravity immediately before that impulse, so a physically
correct unloaded stack has no upward velocity and the top box moves freely
at 0.05 m/s. Scene 5 starts with a 2 mm alternate-layer horizontal offset,
then applies the same impulse as scene 3. It exercises the native fallback
rather than the axial specialization. Scenes 4 and 5 are separate holdouts:
in particular, scene 4 must not treat the deliberately imposed lateral
translation as a failure.
The optional `--sleep` flag enables sleeping for additional smoke tests.

Accuracy mode samples after every world step. The reported values include
maximum lateral displacement from initial column, tilt from upright, upward
velocity (including impact rebound), linear speed during the last quarter,
peak floor penetration and contact manifold separation. Independent SAT
measures geometric overlap only between original adjacent cube pairs; it is
not a global all-pairs overlap bound. Tipped counts use a 45 degree threshold.
Escaped counts flag bodies passing below the floor or beyond its bounds.
Timing mode measures only calls to `b3World_Step` with a steady clock, and
skips all intermediate accuracy inspection. The final state is still checked.
All speeds use metres/second, distances metres, angles degrees and timings
microseconds per frame.

The comparison checks 10, 50 and 100 cube single stacks, plus 64 simultaneous
50 cube stacks with four workers. It requires at least 20% less final drift
in both 50-cube staggered scenes without worsening other tested metrics beyond
small numerical tolerances, and no measured slowdown in six paired timing
cases. These are conservative research gates, not a claim that passing
constitutes an absolute bound on stability.

## Reference observations

Reference: `c49bcc63b0a4adabab43042cdcafd6cf9d5cedf3`. Linux x86-64,
Intel Xeon Platinum 8573C, GCC 14.2, `-O3 -DNDEBUG -ffp-contract=off`.
All original Box3D tests passed (see existing test executable).

Single column, 20 seconds, sleep disabled:

| Scene | Height | Final drift (m) | Peak adjacent overlap (m) | Final tipped |
| --- | ---: | ---: | ---: | ---: |
| Staggered fall | 50 | 3.433 | 0.519 | 0 |
| Touching | 50 | 0.044 | 0.036 | 0 |
| Compact fall | 50 | 0.929 | 0.071 | 0 |
| Staggered fall | 100 | 65.683 | 0.993 | 84 |
| Touching | 100 | 3.152 | 0.082 | 0 |
| Compact fall | 100 | 112.055 | 0.432 | 85 |

Median of three timing-only frame-median measurements (microseconds):

| Grid / workers | Staggered fall | Touching | Compact fall |
| --- | ---: | ---: | ---: |
| 4x4 / 1 (800 bodies) | 414.07 | 384.36 | 375.27 |
| 8x8 / 4 (3200 bodies) | 1005.11 | 919.02 | 883.32 |

These are illustrative machine-specific reference values, not hard-coded speed
thresholds. The comparison script measures fresh baselines.

Experiments with alternate graph traversal, warm-start recovery, speculative
margin, normal impulse prepasses, impact stiffening and diagonal point ordering
did not meet the combined stability criteria. No such change is included.
