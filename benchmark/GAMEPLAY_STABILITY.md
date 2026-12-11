# B011 gameplay stability research

Parent revision: `da92787` (`research/axial-stack-solver`).
This is an opt-in research experiment, not production acceptance. The
original native Box3D solver remains the performance baseline.

## Experiment

The previous hybrid rejected an entire world if any active joint existed.
This prevents a separate supported contact chain from using the fast solver
merely because, for example, a ragdoll is awake elsewhere.

`BOX3D_EXPERIMENTAL_JOINT_ISLAND_CHAINS` (default OFF) allows independent
contact chains to be evaluated in such a world. A body attached to any joint
invalidates its entire discovered chain. The remainder uses the existing
general solver, including contacts, joint limits, continuous collision,
integration and warm starting. Joint-connected clean islands are rejected
at the floor admission check. Dirty islands still get the conservative
endpoint/chain validation. The all-exact axial solver has not changed.

The irregular-stack failure was traced to the gyroscopic flag on anisotropic
boxes. This flag is required when the box rotates, but an exactly stationary
box with zero torque has zero gyroscopic acceleration. The separate option
`BOX3D_EXPERIMENTAL_STATIONARY_GYRO_CHAINS` (default OFF) admits such boxes
only to the existing aligned stationary equilibrium, requiring exact
touching planes, axis alignment, zero velocity/torque and feasible
nonnegative pressures. If that exact check fails, the original rejection
of gyroscopic boxes is restored for both tilted sticking and the moving
pressure predictor. No special velocity/pose clamping is introduced.

Assertion-enabled testing exposed a deferred broad-phase tree join that
was lost when the specialized solve completed synchronously with no
regular solver tasks. An empty solver task is emitted only when a
deferred tree join would otherwise be lost in a zero-task batch; this
honors the existing push/pull API's empty-batch termination convention.
The fix is scoped to the two new options. A pull-model regression test
deliberately delays tree tasks until the advertised join.
World-wide restrictions (one static support, all bodies awake, no mesh
contacts or convex overflow, standard material/filter behavior) still apply.

This does not implement arbitrary island selection yet. In particular,
ragdolls do not themselves use the specialized contact solver.

## Reproduce

Use a Release build with samples disabled, benchmarks enabled, and the same
compiler, FP flags and SIMD settings for all executables. Disable all
experimental flags for native; enable axial and support chains for previous;
enable all four for candidate. For example:

```sh
cmake -S . -B build/native -DCMAKE_BUILD_TYPE=Release -DBOX3D_SAMPLES=OFF -DBOX3D_BENCHMARKS=ON
cmake -S . -B build/previous -DCMAKE_BUILD_TYPE=Release -DBOX3D_SAMPLES=OFF -DBOX3D_BENCHMARKS=ON -DBOX3D_EXPERIMENTAL_AXIAL_STACKS=ON -DBOX3D_EXPERIMENTAL_SUPPORT_CHAINS=ON
cmake -S . -B build/candidate -DCMAKE_BUILD_TYPE=Release -DBOX3D_SAMPLES=OFF -DBOX3D_BENCHMARKS=ON -DBOX3D_EXPERIMENTAL_AXIAL_STACKS=ON -DBOX3D_EXPERIMENTAL_SUPPORT_CHAINS=ON -DBOX3D_EXPERIMENTAL_JOINT_ISLAND_CHAINS=ON -DBOX3D_EXPERIMENTAL_STATIONARY_GYRO_CHAINS=ON
cmake --build build/native -j
cmake --build build/previous -j
cmake --build build/candidate -j
build/candidate/bin/stationary_gyro_checks
python benchmark/compare_gameplay_stability.py build/native/bin build/candidate/bin --previous build/previous/bin --output gameplay.json
```

The runner executes six balanced permutations of native, candidate and
previous builds per configuration, without changing engine settings.
Accuracy is measured separately from timing. All recorded median-pair
ratios must be <= 1.0, including mean and p95. It preserves general
benchmark frame traces and every timing sample; it does not discard higher
ratios or relax the inherited gate. The absolute stability targets in the
new scenes are research targets, not established requirements for every
gameplay situation.

| Scene | Holdout |
| --- | --- |
| 0 | 50 falling boxes, alternating 100:1 density |
| 1 | 50 initially touching boxes: alternating heights, widths, offsets and density |
| 2 | 50 resting boxes, independent capsule, separate 9-link articulated capsule chain; heavy end link receives an impulse |
| 3 | Same, but bottom box is jointed to the static world and the top is struck |
| 4 | 400 m/s bullet sphere versus 6 cm thick wall |
| 5 | Articulated chain alone, heavy end link receives an impulse |

All gameplay scenes run 600 frames at 60 Hz with 4 substeps, at one and four
workers. Sleeping is disabled to avoid treating early sleep as a performance
improvement. The articulated scene is a stress test for spherical-joint
anchor separation, not yet a humanoid ragdoll. This research measures
world-space anchor error directly and does not cap stretch or velocities.
The bullet test is one frame-sampled CCD holdout, not exhaustive CCD validation.

## Local results

See `joint_island_trial_results.json` for the first candidate and
`stationary_gyro_trial_results.json` for the combined solver before the
scheduler correction, and `gameplay_stability_results.json` for the final
combined candidate (including the tree join fix). All failed measurements
are retained. The local environment is Linux x86-64, AMD EPYC
9V45, GCC 14.2, `-O3 -DNDEBUG -ffp-contract=off`, default runtime SIMD
dispatch with 1 or 4 workers. CMake was unavailable, so engine, shared and
benchmark sources were compiled directly with GCC/G++ using their matching
CMake definitions. The three builds differ only by experimental options.

### Final combined candidate (tree join corrected)

All 16 accuracy configurations pass their measured stability gates. 48 of 63 strict timing metrics pass; 15 fail. **Not accepted for production.**

| Workload | Candidate/native median | Mean or full runtime | p95 |
| --- | ---: | ---: | ---: |
| gameplay_0_w1 | 0.3281 | 0.3097 | 0.2376 |
| gameplay_1_w1 | 0.2610 | 0.2311 | 0.1303 |
| gameplay_2_w1 | 0.6901 | 0.6625 | 0.6111 |
| gameplay_1_w4 | 0.4446 | 0.4809 | 0.4679 |
| stack_3200_scene0 | 0.6645 | 0.6745 | 0.7478 |
| stack_3200_scene6 | 0.9950 | 1.0347 | 1.0306 |
| convex_pile | 1.1097 | 1.0212 | 1.0087 |
| large_pyramid | 1.0256 | 0.9888 | 0.9790 |
| joint_grid | 0.9506 | 0.9520 | 0.9524 |

The original 3200-body falling stack remains at zero final drift and
zero peak upward speed (native: 5.036 m and 6.038 m/s). The irregular
50-body stack now has zero drift/tilt/upward speed instead of 44.947 m
final drift and 39 peak tipped bodies. The equal-size 100:1 density
falling stack remains stable (native final drift 55.524 m).
The independent articulated-chain/capsule/stack scenario has zero stack
drift instead of 35.3 mm, and the joint anchor error is unchanged
(41.84 mm peak, 6.99 mm final). The 400 m/s sphere never crosses
the near face of the 6 cm wall (maximum sampled center x = -0.12995 m).
The mixed shape and joint tests are not comprehensive ragdoll or CCD
acceptance. The intentionally struck joint-connected stack is allowed
to respond rather than being frozen.

The native, previous and final candidate engine Release suites pass.
The final candidate's axial, support-chain and stationary gyro checks
pass in Release and assertion/heavy-validation/UBSan builds. The last
suite includes independent 17- and 83-body columns with other density
contrasts, positive separation, angular/lateral impulse, gravity
reversal and deferred pull-task joins. All 12 gameplay cases completed
under assertion/heavy-validation/UBSan. General and joint-state
fingerprints match the native build exactly.

The original main revision (`c49bcc6`) and the native comparison
build have identical GCC Release .text instruction bytes for all six
changed default-path engine translation units. With the two new
options disabled, the solver and world .text also match the preceding
hybrid exactly. This ensures the new code is not enabled by default;
it does not waive the opt-in candidate's performance failures.
