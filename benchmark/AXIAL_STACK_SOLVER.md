# Experimental exact axial stack solver

**Status: opt-in research, not a replacement for the general 3D solver.**
The normal Box3D build is unchanged. The extended stack gate has passed,
but the ordinary fallback timing gate is not consistently clean; do not
enable this option globally in a production application.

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

./build-axial/bin/axial_stack_checks
python benchmark/compare_stack_stability.py \
  ./build-base/bin/stack_stability ./build-axial/bin/stack_stability \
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

## Follow-up: unloading the axial support cache

When the exact solver has computed static support impulses, removing or
reversing gravity before a sideways impulse forces the next frame through
Soft Step. Reusing the old load as warm-start momentum can cause a spurious
upward impulse and rotation. The fix tags axial-generated warm starts and
invalidates their cached normal impulses when gravity is removed or
reversed. General solver preparation clears the tag. In the common recycled
contact case this is folded into the existing flag update rather than
introducing another store. The default-off compilation excludes all changes.

Reproduce the test with either build:

```sh
./build-axial/bin/stack_stability --height 100 --scene 4
./build-axial/bin/axial_stack_checks
```

100 touching unit boxes, 1200 frames, gravity removed at frame 120 alongside
a horizontal velocity impulse of 0.05 m/s on the top box:

| Metric | Native | Earlier axial | Axial + invalidation |
| --- | ---: | ---: | ---: |
| Peak upward velocity (m/s) | 6.276 | 0.186 | 0 |
| Maximum tilt (degrees) | 64.719 | 19.401 | 0 |
| Peak adjacent overlap (mm) | 81.884 | 5.343 | 0 |
| Peak tipped bodies | 4 | 0 | 0 |
| Final speed (m/s) | 6.276 | 0.115 | 0.050 |
| Final drift (m) | 3.725 | 0.670 | 0.900 |

The desired free translation in this test is 0.9 m, not zero: the top box
has been deliberately given 0.05 m/s for the remaining 18 seconds without
gravity. The dedicated check additionally verifies the per-body momentum
and angular velocity each frame, for both removed and reversed gravity.

This does not solve lateral perturbations while gravity still acts.
A pressure-reference continuation trial reduced 100-box scene-3 final
drift from 3.122 m to 0.016 m, but failed late upward velocity and
unloading holdouts. It has not been adopted. The original broad acceptance
gate remains failed; the solver remains experimental and disabled by default.

### Follow-up performance / regression evidence

The revised implementation passed the existing Box3D tests and focused
checks in Release and validation + UndefinedBehaviorSanitizer builds.
The preceding axial implementation fails the new unloading test. All
non-timing measurements in all 15 original accuracy cases are identical
before and after this change. The two additional initially offset workloads
(scene 5) also produce identical non-timing measurements in all three builds.
The default-off `.text` sections of contact, solver, physics_world, wide4
and wide8 match the native library object sections byte-for-byte.

Five alternating paired runs per case, pinned to one or four CPUs on the
same Linux test environment. Ratios below are candidate/reference;
lower is faster. Native is the original Box3D library, prior is the first
experimental axial implementation.

| Bodies / workers | Scene | Reference | Median ratio | Mean ratio | p95 ratio |
| --- | --- | --- | ---: | ---: | ---: |
| 800 / 1 | Staggered | Native | 0.426 | 0.495 | 0.534 |
| 800 / 1 | Touching | Native | 0.470 | 0.502 | 0.527 |
| 800 / 1 | Compact | Native | 0.462 | 0.471 | 0.436 |
| 3200 / 4 | Staggered | Native | 0.726 | 0.763 | 0.741 |
| 3200 / 4 | Touching | Native | 0.814 | 0.798 | 0.759 |
| 3200 / 4 | Compact | Native | 0.777 | 0.775 | 0.724 |
| 800 / 1 | Non-axial offset | Prior | 0.998 | 0.978 | 0.949 |
| 3200 / 4 | Non-axial offset | Prior | 1.005 | 1.000 | 0.984 |

All six original timing workloads retain a measurable speedup against
native. The four-worker non-axial fallback median was 0.5% higher than
the preceding experiment (near the observed timing variation); it is
not a strict no-regression proof for the opt-in build. The default-off
implementation is unchanged. Raw runs, including both references and
the new unloading holdout, are in `axial_gravity_handoff_results.json`.

## Windows one-click test

From the repository root, double-click `Run.bat` (or run it in a terminal).
It uses CMake and installed Visual Studio C++ tools, and Python 3.8 or newer.
It builds fresh **Release** native and experimental libraries, with
`BOX3D_EXPERIMENTAL_AXIAL_STACKS=ON` hardcoded for the experimental build,
then runs unit tests, focused checks, the original strict comparator and
unloading, non-axial fallback and impact timing holdouts. Five alternating
paired repeats are used. Close other CPU-heavy programs before running.

Look for the printed `SEND THIS ZIP:` path under
`Experiments/_output/AXIAL/`. Send that ZIP even if a build fails or the
strict comparison returns nonzero. It contains logs and raw JSON, including
the compiler/cache configuration, executable hashes, timings and failed
metrics. No source or binaries are included. Review-required results are
expected for current lateral-perturbation holdouts. Run `Run.bat --no-pause`
if invoking the runner from automation.

## Parallel recycled-contact refresh (Windows feedback)

The first successful Windows runner confirmed the aligned-stack stability
improvements. However, its 3200-body / 4-worker timing ratios versus native
were 0.976 staggered, 1.126 touching, 1.100 compact, and 1.184 during the
360-frame impact window (median). This was not a performance acceptance.

Linux profiling identified serial contact refresh as a substantial part of
axial admission overhead. Move this refresh into the owning independent
column task after admission has finished. For identity current and cached
rotations, a vertical manifold requires only relative Y translation; retain
the ordinary rotational refresh for any other cached rotation. Group up to
four columns per dispatch block, retaining small blocks when there are few
columns relative to workers. No admission rules or physics tolerances change.

Five rotated paired repeats, Release GCC 14.2, Intel Xeon Platinum 8573C
virtualized Linux, pinned to one or four CPUs. Ratios are new/native or
new/previous axial; smaller is better.

| Bodies / workers | Scene | Native median | Native mean | Native p95 | Prior axial median |
| --- | --- | ---: | ---: | ---: | ---: |
| 800 / 1 | Staggered | .361 | .427 | .493 | .839 |
| 800 / 1 | Touching | .403 | .425 | .460 | .841 |
| 800 / 1 | Compact | .397 | .394 | .396 | .842 |
| 800 / 1 | Non-axial fallback | 1.0002 | .996 | 1.009 | 1.0003 |
| 800 / 1 | Impact (360 frames) | .541 | .555 | .504 | .985 |
| 3200 / 4 | Staggered | .596 | .613 | .632 | .787 |
| 3200 / 4 | Touching | .649 | .655 | .627 | .803 |
| 3200 / 4 | Compact | .679 | .665 | .606 | .828 |
| 3200 / 4 | Non-axial fallback | 1.005 | 1.010 | 1.002 | .993 |
| 3200 / 4 | Impact (360 frames) | .732 | .775 | .713 | .833 |

All recorded non-timing metrics in 15 original cases and three extra
holdouts were unchanged from prior axial measurements. The full release
unit suite and focused axial checks passed; the focused checks additionally
passed with validation and UBSan enabled. The default-off solver object
`.text` section was byte-identical to the previous default-off build.

The fallback ratios are near parity but do not pass every exact 1.0 timing
threshold. The lateral-perturbation accuracy failures also remain. This
is an experimental optimization, not a production acceptance, and the
Windows timings must be remeasured on the target machine. Raw local
measurements are in `axial_parallel_refresh_results.json`.

The runner now adds separate `--timing --profile` diagnostic invocations
for 3200-body touching and impact cases. Their JSON contains the mean
profile phases (microseconds) for each half of the run. These diagnostics
do not change the strict timing cases or thresholds.

### Windows validation of parallel refresh (commit c11b634)

The second Windows run used Release MSVC on the same AMD machine. All
three executable test checks passed, and all 18 original timing metrics
passed their unchanged thresholds. The nine remaining original failures
were accuracy checks in lateral-perturbation scenes: no physics metrics
changed relative to the preceding experimental build.

| Bodies / workers | Scene | Median ratio | Mean ratio | p95 ratio |
| --- | --- | ---: | ---: | ---: |
| 800 / 1 | Staggered | .404 | .442 | .564 |
| 800 / 1 | Touching | .452 | .452 | .431 |
| 800 / 1 | Compact | .449 | .446 | .375 |
| 3200 / 4 | Staggered | .682 | .785 | .910 |
| 3200 / 4 | Touching | .802 | .809 | .783 |
| 3200 / 4 | Compact | .792 | .775 | .693 |
| 800 / 1 | Non-axial fallback | 1.001 | .995 | .985 |
| 3200 / 4 | Non-axial fallback | 1.013 | 1.075 | 1.425 |
| 800 / 1 | Impact (360 frames) | .567 | .593 | .590 |
| 3200 / 4 | Impact (360 frames) | 1.008 | .975 | 1.007 |

The main four-worker regression was removed, but the additional strict
gate still fails six checks. Fallback tail timing is particularly variable:
in the earlier Windows run the 3200-body fallback p95 ratio was .860,
whereas this run measured 1.425. This does not establish that the
difference is purely scheduling noise. The runner now profiles the
non-axial fallback as well as touching and impact, separately from timed
gate samples.

In the large touching profile, axial solver setup cost about 108–116 us
per frame and constraints cost about 31–39 us. During the first half of
the impact profile, constraints cost about 149 us and setup about 81 us.
Moving-column projection remains a potential optimization target.

### Rejected packed-motion experiment

A trial gathered vertical velocities, position deltas and coefficients in
contiguous chain order, instead of repeatedly indexing world arrays.
A second trial cached equal manifold weights and a third fused projection
passes. Although the simpler packed-motion version reproduced all 18
accuracy measurements, passed the unit and validation/UBSan checks, and
passed all 30 native-relative timing checks locally, it did not reliably
improve over the accepted parallel-refresh experiment.

The initial five paired repeats gave 3200-body impact median/mean/p95
ratios of .959/.941/.856 versus parallel refresh, but compact-settled
ratios of 1.058/1.025/1.016. An independent five-repeat rerun gave impact
1.008/1.050/1.052 and compact 1.032/1.044/1.071. Because the apparent gain
was not reproducible and compact performance was consistently worse,
the solver change was rejected. Only the new analytic free-motion
force/damping check and the fallback diagnostic are retained. No timing
or accuracy gates have been relaxed.

### Rejected general-contact experiments

The native wide normal solver performs sequential projected Gauss-Seidel
updates for each contact point, with a compliant push stage and a hard
relaxation stage. The general-contact instability is not fixed by simply
removing compliance: that trial was unstable. Reversing the relax color
order produced a 51.68 m peak drift and 10.34 m/s upward speed in the
100-box lateral case. Neither was retained.

A coupled projected trial instead evaluates point impulses from the same
incoming body velocity and applies their aggregate linear and angular
impulse. An exact local quadratic line search bounds the step based on
effective mass and compliance, and preserves nonnegative impulses.
The bias-stage trial additionally under-relaxes deeper penetration,
transitioning from full step at one linear slop to 0.6 step at four slops;
the relax stage uses up to 1.5 times the local minimizer, capped at one
feasible projected step. These are exploratory parameters, not defaults.

Local GCC Release results for one apparently promising configuration:

| Boxes / scene | Native peak drift (m) | Trial peak drift (m) | Native peak up (m/s) | Trial peak up (m/s) |
| --- | ---: | ---: | ---: | ---: |
| 50 / lateral | 0.08893 | 0.04100 | 0.42538 | 0.31024 |
| 100 / lateral | 3.12221 | 0.21656 | 2.52022 | 2.0711 |
| 100 / offset | 2.82310 | 0.0403 | 2.46799 | 1.8024 |
| 125 / lateral (holdout) | 80.0917 | 190.2419 | 10.7016 | 12.8838 |
| 125 / offset (holdout) | 65.0359 | 5.6243 | 11.1428 | 3.0467 |

The six initial lateral/offset cases passed the unchanged accuracy
tolerances but the unseen heights did not. At 125 boxes in scene 3 the
trial also caused one escaped body, versus zero in native. It therefore
fails the safety gate despite large gains at 100 boxes.

Five alternating timing pairs measured trial/native median ratios of
1.079 for 800-body lateral and 1.048 for 3200-body lateral (median of
paired ratios). The trial is also rejected on performance. No engine
solver source was modified or accepted in this round. The existing axial
solver remains unchanged. Raw results and the parameter/holdout sweeps
are recorded in `general_contact_trial_results.json`.

Use the optional `--extended` flag on `compare_stack_stability.py` when
evaluating a general-contact replacement. This preserves all original
cases and thresholds and adds 23 accuracy cases at additional heights
and offsets, plus four timing cases for lateral and offset stacks.

## Experimental support-chain extension

`BOX3D_EXPERIMENTAL_SUPPORT_CHAINS=ON` (requires
`BOX3D_EXPERIMENTAL_AXIAL_STACKS=ON`) is a separate, opt-in research
configuration. Both options default to OFF. The existing exact axial
path remains the first choice when its original admission succeeds.

The new path discovers independent, nonbranching support chains from
the constraint graph. The current scope is a single rectangular static
floor, awake dynamic single-box bodies, four-point nearly vertical
contact patches, downward vertical gravity, and default filtering and
material callbacks. Joints, mesh contacts, side or multiple supports,
unsupported shapes/materials, and invalid endpoints reject a chain.
This is not an articulated-body or arbitrary pile solver.

For each admitted chain:

1. A centered and motionless touching column balances its gravity load
   directly. In a stationary offset column the normal pressure
   distribution also balances the moments from the mass above.
2. A slow-moving chain can stick only if its contact patches can provide
   both the first-substep stopping wrench and the steady load wrench.
   The solver checks nonnegative point normal impulses, the Coulomb
   tangent bound, the separate twist bound and small contact gaps.
   The contact shell permits up to one overlap slop of separation
   (0.5 mm in default metre units) and one linear slop of penetration.
   This is a tolerance-based discrete contact approximation; it does
   not reposition bodies or guarantee exact nonpenetration.
3. If sticking is infeasible but the support pressure is valid, the
   ordinary SIMD push/relax solver runs on the moving chain. In the
   compliant push stage, half of the predicted static normal load is
   used as the reference: the softness term acts on
   `normalImpulse - 0.5 * predictedSupportImpulse` instead of the
   entire accumulated impulse. Unilateral projection remains in place.
   This is a heuristic to reduce the large compression wave from
   compliance in tall stacks, not an exact general-contact solve.
4. Unsupported chains remain in the native solver. Independent
   equilibrium chains need no iterative contact or integration stages.
   Large worlds evaluate compact chain roots with the existing task
   scheduler. The graph itself is not modified; only the per-step
   convex-contact work list is filtered. Ordinary wide kernels and
   scratch layouts are separate from the pressure-predicting kernels.

The support cache stores normal, tangent and twist impulses; any gravity
vector change invalidates those impulses. Contact geometry and topology
are rechecked each step. No time-step history or previous admission is
assumed valid. The focused public-API checks cover unloading and reversal,
upward release, zero-friction sliding and repeated lateral disturbances.

### Reproduction

On Windows, pull the research branch and run the existing root
`Run.bat`. It builds native (both options OFF) and the experimental
candidate (both ON), runs engine and focused tests, and runs the
unchanged strict extended accuracy and performance thresholds. It also
tests scene 6 (an otherwise identical offset stack with an extra static
body outside the simulation) to force both experimental paths to reject
the world. Numeric fallback state is required to match native exactly.
The old scene 5 is intentionally an admitted offset workload and is
included in the strict extended comparison instead. The runner still
prints the path of the result ZIP under `Experiments/_output/AXIAL`.

The optional feature should remain disabled in production pending
Windows results and broader real-world validation. In particular,
ragdolls, arbitrary piles, contacts with callbacks, sleeping/waking
chains and jointed objects have not been certified by this experiment.

### Local Release validation (GCC 14.2, Linux x86-64)

The final implementation passed the 38-case extended accuracy gate and
all 30 performance metrics (five alternating pairs per workload). The
engine's full Release test suite, axial checks and new support-chain
checks passed. The assertion/validation/UBSan build also passed the
focused checks and short 800-/3200-body fallback and lateral runs.

| Lateral stack height | Native final drift (m) | Candidate final drift (m) | Native peak up (m/s) | Candidate peak up (m/s) |
| ---: | ---: | ---: | ---: | ---: |
| 50 | 0.080945 | 0.000753 | 0.425383 | 0 |
| 100 | 3.122210 | 0.002026 | 2.520215 | 0.010171 |
| 125 | 80.091541 | 0.002362 | 10.701607 | 0.016444 |
| 150 | 171.197954 | 0.085260 | 12.505933 | 2.628323 |

At 125 boxes native had 107 tipped bodies, versus zero in the candidate.
The candidate had zero late speed through 125 boxes in these lateral
cases. At 150 boxes the candidate avoided collapse (native 134 tipped
and 3 escaped; candidate zero) but still moved and jumped measurably.
The original gate is relative to native, not a guarantee of zero motion.

| Workload | 800 bodies, median paired ratio | 3200 bodies, median paired ratio |
| --- | ---: | ---: |
| Falling | 0.369 | 0.643 |
| Touching | 0.406 | 0.603 |
| Compact | 0.394 | 0.666 |
| Lateral | 0.531 | 0.785 |
| Offset lateral | 0.541 | 0.855 |

Ratios are candidate/native; lower is faster. All unrestricted six
primary and four extended workload ratios for median, mean and p95
are below 1.0. The initial 360-frame impact holdouts also pass.
However the unsupported scene 6, although numerically identical to
native, produced unrestricted ratios of 0.991/1.007/0.977 (800 bodies)
and 1.062/1.040/1.044 (3200 bodies). A predeclared balanced retest
(12 pairs each, fixed CPU affinity) produced 0.998/0.996/0.985 and
1.004/1.001/0.990 respectively. Thus the large fallback differs by
fractions of a percent under controlled conditions, but it still
does **not** pass the literal strict no-regression gate. Do not claim
universal no-regression or enable this option by default. Windows
measurements are still needed.

See `support_chain_results.json` for raw accuracy results, individual
timing samples, unrestricted and balanced retests, and status. The
Windows runner uses a balanced 12-pair fallback comparison without
changing the ratio threshold.

## Windows follow-up: reduce admission and projection costs

Windows result `BOX3D_AXIAL_20261210-013733-437205_SEND_ME.zip`
(revision `eb769b1cc2f0d4b46eaadbbf6590f56407d1e200`) confirmed
all 38 accuracy workloads and both unsupported-world timing holdouts.
The 3,200-body lateral and offset median ratios remained 1.019 and
1.032; the offset mean ratio was 1.008 and the initial 360-frame
impact median ratio was 1.077. Those four measurements failed the
unchanged strict gate.

The follow-up preserves the same model and thresholds while reducing
work on both admitted and rejected worlds:

- Reject incompatible world topology before either specialized solver;
  sample only for early rejection of contacts crossing axial columns.
  Successful axial admission still validates every body and contact.
- Combine axial eligibility, column scratch initialization and traversal,
  and reuse the previous body plane and delta positions in ordered
  columns. Cache the constant force/damping terms for moving substeps.
- Skip mass-weighted projection only when the **free** velocities already
  satisfy every corresponding contact inequality. The unbiased
  relaxation uses the free velocities, not overlap-corrected velocities;
  a focused regression checks that correction cannot create a jump.
- Evaluate aligned offset support chains in one top-down pressure pass
  and store contacts only after the entire chain is admitted. Classify
  the chains using their compact roots rather than all bodies.

No tolerance, substep count, stability target, or timing threshold was
changed. Both options remain OFF by default.

### Follow-up local validation (GCC 14.2, Linux x86-64)

All 38 accuracy cases and all 30 original/extended timing metrics passed
in five alternating native/candidate pairs per case.

| Workload | 800 bodies median ratio | 3200 bodies median ratio |
| --- | ---: | ---: |
| Falling | 0.346 | 0.608 |
| Touching | 0.392 | 0.682 |
| Compact | 0.391 | 0.637 |
| Lateral | 0.404 | 0.714 |
| Offset lateral | 0.433 | 0.717 |

The accuracy measurements still report zero final drift and zero peak
upward speed for the 3,200-body undisturbed falling stacks. For the
125-box lateral case, final drift is 2.36 mm instead of 80.09 m, with
zero tipped instead of 107.

Independent paired timings with fixed CPU affinity (12 balanced pairs
for fallback, six balanced native/previous/candidate permutations for
other scenes):

| Workload | Candidate/native median / mean / p95 | Candidate/previous median |
| --- | --- | ---: |
| 800-body unsupported | 1.002 / 1.001 / 1.009 | — |
| 3200-body unsupported | 1.006 / 1.012 / 1.035 | — |
| 800-body initial impact | 0.479 / 0.544 / 0.556 | 0.874 |
| 3200-body initial impact | 0.750 / 0.791 / 0.762 | 1.008 |
| 3200-body lateral | 0.659 / 0.664 / 0.638 | 0.817 |
| 3200-body offset lateral | 0.692 / 0.693 / 0.665 | 0.819 |

All fallback accuracy measurements match native exactly. The literal
fallback timing gate remains unpassed locally; do not discard those
samples or use the main benchmark pass as proof of universal
no-regression. The large disturbance cases have improved markedly
relative to the previous candidate, but the fixed-affinity large
initial-impact test did not demonstrate an improvement over that
candidate. A fresh Windows run is required before acceptance.
See `support_chain_windows_followup.json` for the full results and
individual samples.

The full Release unit-test suite and both focused checks passed.
The assertion/validation/UBSan build passed both focused checks and
360-frame 3,200-body runs for falling, lateral, offset and unsupported
scenes. Compiling the before/after native-only solver with identical
GCC Release flags produced byte-identical executable `.text` sections.

A separate unrestricted scheduling comparison (same balanced order)
returned the following additional candidate/native ratios, retaining
all restricted and unrestricted samples in the report:

| Workload | Median | Mean | p95 |
| --- | ---: | ---: | ---: |
| 800-body unsupported | 0.993 | 0.964 | 0.919 |
| 3200-body unsupported | 1.029 | 1.023 | 1.019 |
| 3200-body initial impact | 0.740 | 0.777 | 0.740 |

The 3200-body unsupported holdout remains the outstanding local
performance blocker. The unrestricted large-impact median was 0.999
relative to the previous candidate, so the Windows initial-impact
regression must be remeasured rather than assumed solved. Status:
**research candidate; not accepted for production**.

## Windows follow-up: contiguous moving-column scratch

The Windows result `BOX3D_AXIAL_20261210-015800-391620_SEND_ME.zip`
(revision `90fd9d690400a0c05f09276a7e048a552727fbac`) passed the entire
38-case accuracy and 30-metric performance gate, plus both engine
and focused suites. The 3,200-body lateral and offset median ratios
were 0.679 and 0.738, down from 1.019 and 1.032 in the previous
Windows run. All unsupported-scene accuracy metrics matched native.

The remaining timing misses were 800-body fallback median 1.00099
and p95 1.00451, and 3200-body initial-impact median 1.02331. The
large fallback passed all three metrics, as did the 800-body impact.
The large impact mean and p95 passed at 0.948 and 0.765.

For moving axial columns, gather mass, separation, free/current
velocity, position delta, force and damping into contiguous scratch
once per frame. Run all substeps on this scratch and scatter the
final state once. Recover total normal impulses during the top-down
relaxation writeback rather than doing a separate traversal. The
order of the PAVA merges, unilateral bounds, correction/relaxation,
and top-down impulse summation is unchanged. The equilibrium path
does not touch this additional scratch. It shares the preexisting
shift allocation, so stack-allocator entry count is unchanged.
For the native fallback, construct filtered contact spans only when
some support chains really are solved; otherwise use the original
color contact counts and IDs directly.

The first paired large-impact comparison of packed scratch alone
against the previous candidate gave a median ratio of 0.926 over six
alternating repetitions. All accuracy and timing thresholds remain
unchanged; the experimental options remain OFF by default.

### Local validation (GCC 14.2, Linux x86-64)

The full 38-case accuracy and 30-metric performance gate passed.
Every reported non-timing accuracy metric was identical to the
previous locally tested revision in all 38 cases (including tall
and disturbed stacks). Native fallback accuracy was identical too.

| Workload | 800 bodies median ratio | 3200 bodies median ratio |
| --- | ---: | ---: |
| Falling | 0.360 | 0.634 |
| Touching | 0.386 | 0.668 |
| Compact | 0.380 | 0.597 |
| Lateral | 0.414 | 0.617 |
| Offset lateral | 0.440 | 0.684 |

Fixed-affinity independent timing (12 alternating fallback pairs,
six balanced native/previous/candidate permutations for other scenes):

| Workload | Candidate/native median / mean / p95 | Candidate/previous median |
| --- | --- | ---: |
| 800-body unsupported | 0.986 / 0.979 / 0.965 | — |
| 3200-body unsupported | 1.000 / 1.003 / 1.011 | — |
| 800-body initial impact | 0.458 / 0.504 / 0.501 | 0.961 |
| 3200-body initial impact | 0.667 / 0.723 / 0.690 | 0.897 |
| 3200-body lateral | 0.657 / 0.658 / 0.632 | 1.002 |
| 3200-body offset lateral | 0.702 / 0.691 / 0.631 | 0.986 |

The large impact is now 10.3% faster in median and 10.2% faster in
mean than the previous locally tested candidate. This gives margin
against the outstanding Windows 2.33% impact miss, but does not
prove it resolved on Windows. The fixed-affinity large unsupported
holdout still missed mean and p95 by 0.27% and 1.12% respectively;
keep all samples and do not claim a universal strict pass.

Unrestricted scheduling (same balanced orders):

| Workload | Median | Mean | p95 |
| --- | ---: | ---: | ---: |
| 800-body unsupported | 0.994 | 0.981 | 0.948 |
| 3200-body unsupported | 1.033 | 1.034 | 1.037 |
| 3200-body initial impact | 0.648 | 0.686 | 0.658 |

The unrestricted large-impact median was 0.910 relative to the
previous candidate. Both local small-fallback comparisons now pass.
The large Linux fallback remains unaccepted (while the last Windows
run passed); retain the exact same strict gate for the next run.

Full Release engine tests, both focused suites, assertion/validation
and UBSan focused checks, and short 3200-body debug runs of scenes
0/3/5/6 passed. Native-only and axial-only GCC Release solver
executable .text sections are byte-identical to before the change.
All raw accuracy and timing samples are in
`axial_packed_motion_results.json`. Status: research candidate,
not accepted for production until platform holdouts pass.

## Windows follow-up: native fallback synchronization

The Windows result `BOX3D_AXIAL_20261210-021202-804754_SEND_ME.zip`
(revision `c451e60c59683ec1875552d413b4249b2e368140`) passed all 38
accuracy cases, all 30 main timing metrics, the full engine tests,
both focused suites, and both initial-impact timing holdouts.
The 3200-body impact median/mean/p95 ratios were 0.752/0.789/0.778,
resolving the previous initial-impact regression on that machine.

Only fallback timing failed: 800-body median/mean 1.009/1.00012,
and 3200-body median/mean/p95 1.00049/1.035/1.059. Native fallback
accuracy remained identical. Rather than alter the axial or support
models again, reduce the general solver's synchronization overhead:

- A single solver worker executes each stage's blocks directly in
  their original order; there is no other solver worker to claim
  work or wait for.
- In parallel stages, the monotonically increasing block claim
  index is read first; already claimed blocks do not require a
  locked compare-exchange. A successful CAS is still the only way
  to claim a block. A stale low read merely triggers the existing
  CAS, while a current or greater value means the block was
  necessarily claimed already.
- A worker that completes zero blocks does not perform an atomic
  add of zero to the completion counter. Positive completions and
  all stage barriers are unchanged.

These are general scheduling optimizations under the experimental
support-chain build flag. They do not change graph coloring,
contacts, integration, iterations, task block sizes, or dependency
order. A separate single-worker block-coalescing trial was discarded
because it did not demonstrate a reliable additional improvement.
The retained trial's six balanced native/previous/candidate
permutations gave initial median ratios of 0.992 (800) and 0.867
(3200) versus native. All thresholds and default flags are unchanged.

### Local validation (GCC 14.2, Linux x86-64)

All 38 accuracy cases and 30 main timing metrics passed. The
reported non-timing metrics exactly match the previous candidate
in all 38 cases. The 800-body unsupported-scene output matches
native exactly.

| Workload | 800 bodies median ratio | 3200 bodies median ratio |
| --- | ---: | ---: |
| Falling | 0.349 | 0.616 |
| Touching | 0.389 | 0.735 |
| Compact | 0.381 | 0.712 |
| Lateral | 0.406 | 0.619 |
| Offset lateral | 0.439 | 0.637 |

Fixed-affinity balanced comparisons (12 alternating fallback pairs,
six balanced native/previous/candidate permutations for other scenes):

| Workload | Candidate/native median / mean / p95 |
| --- | --- |
| 800-body unsupported | 0.996 / 0.994 / 0.990 |
| 3200-body unsupported | 0.996 / 0.997 / 1.009 |
| 800-body initial impact | 0.470 / 0.551 / 0.578 |
| 3200-body initial impact | 0.683 / 0.717 / 0.681 |
| 3200-body lateral | 0.643 / 0.633 / 0.622 |
| 3200-body offset lateral | 0.685 / 0.683 / 0.655 |

The fixed-affinity fallback still misses one strict p95 measurement
by 0.90%; all other required measurements pass.

Unrestricted scheduling (same balanced orders):

| Workload | Median | Mean | p95 |
| --- | ---: | ---: | ---: |
| 800-body unsupported | 0.992 | 0.957 | 0.967 |
| 3200-body unsupported | 0.962 | 0.963 | 1.018 |
| 3200-body initial impact | 0.669 | 0.706 | 0.729 |

The large unsupported median/mean are now below native on both
local comparisons, but the unrestricted p95 is still 1.75% higher.
The last Windows result had 5.9% higher p95. A fresh Windows run
is required; keep the strict threshold and both local timing sets.
Full Release engine tests (including multithreaded determinism),
both focused suites, assertion/validation and UBSan focused checks,
and short 3200-body debug runs of scenes 0/3/5/6 passed.
Native-only Release executable solver .text is unchanged.

3200-body unsupported accuracy matches native at 1, 2, 4 and 8
workers (1200 frames each); legacy axial-only solver .text is also unchanged.

## Fallback tail follow-up (Windows revision f24aadc)

The latest Windows run passed 38 accuracy workloads, 30 main performance
metrics, both full engine suites and both focused suites. The 800-body
fallback ratios (median / mean / p95) improved to 0.9884 / 0.9875 / 0.9859.
The large fallback improved to 0.9917 / 0.9943 / 1.0087, leaving a single
strict timing failure. Large initial impact remains 0.7600 / 0.7923 / 0.7726.

Eight additional scheduler variants were screened: longer spin budgets,
fewer/more blocks, release stage publication, private setup stores,
a generation-tagged cursor, and stopping non-orchestrator scans on the first
failed claim. None demonstrated a consistent additional benefit; no solver
source change was retained. Some exploratory measurements overlapped and
are explicitly not acceptance evidence. A subsequent isolated 24-pair
native/current comparison gave:

| Large unsupported fallback | Median | Mean | p95 |
| --- | ---: | ---: | ---: |
| Unrestricted scheduling | 1.044 | 1.045 | 1.060 |
| Fixed CPU affinity (0-3) | 0.992 | 0.990 | 0.998 |

These inconsistent results do not establish zero fallback regression.
The runner now collects 24 balanced candidate/native pairs per fallback
workload, reports the two 12-pair medians as diagnostics, and runs a
12-pair identical-native A/A control on the 3200-body fallback.
All samples are retained. Neither the half medians nor the control
can waive a candidate failure; the strict median ratio limit is still
1.0 for each of median, mean, and p95. Production defaults are unchanged.
See `fallback_tail_followup.json` for raw timing ratios and selected
Windows accuracy data.

The local identical-native control itself measured 1.0185 / 1.0180 /
0.9813 with unrestricted scheduling, illustrating why a small performance
difference requires repeated, controlled measurement. It does not prove
that the candidate is regression-free.

## Parallel-for fallback follow-up (Windows revision 70b0dbf)

The longer Windows run passed all 38 accuracy cases, 30 main timing
metrics and four engine/focused test suites. The 800-body fallback
median/mean/p95 was 0.9941/0.9979/1.0045; the 3200-body fallback was
0.9973/0.9993/1.0448. Native/native control was
0.9935/0.9880/0.9843. Neither P95 failure was waived.

The retained experiment is entirely in `src/parallel_for.c`, guarded
by `BOX3D_EXPERIMENTAL_SUPPORT_CHAINS`:
* If exactly one task owns a parallel-for, traverse its original blocks
  directly, preserving callback arguments and order but eliminating atomic
  claims.
* For multithreaded body finalization, target at most 16 blocks per worker
  instead of 32; preserve dynamic claims for load balancing. Other
  multi-worker phases use their original granularity.

Coarser solver-stage claims, zero-damping reciprocal skipping, smaller
finalization granularity and main-thread orchestrator reservation were
screened and not retained. The dedicated 12 balanced permutations of
native/previous/candidate per configuration measured:

| Fallback | CPU affinity | Median | Mean | p95 |
| --- | --- | ---: | ---: | ---: |
| 800 | Fixed | 0.9952 | 0.9915 | 0.9798 |
| 800 | Unrestricted | 0.9904 | 0.9790 | 0.9810 |
| 3200 | Fixed | 0.9766 | 0.9785 | 0.9742 |
| 3200 | Unrestricted | 0.9503 | 0.9667 | 0.9428 |

All 12 metrics pass. The extended strict main gate passed 38/38 accuracy
and 30/30 timing metrics. Reported accuracy metrics are identical to
the preceding local revision. Independent initial-impact, lateral and
offset-lateral holdouts passed all metrics against native. Release
engine tests, both focused suites, assertion/validation/UBSan focused
checks, and short 3200-body debug scenes 0/3/5/6 passed. Native-only
and legacy axial-only parallel-for object .text are unchanged.

Broader four-worker holdouts (six balanced permutations, full scene
runtime / median frame / p95 frame, candidate/native):

| Scene | Runtime | Median | p95 |
| --- | ---: | ---: | ---: |
| Convex pile | 1.0452 | 1.0353 | 1.0216 |
| Joint grid | 0.9827 | 0.9984 | 0.9713 |
| Large pyramid | 1.1716 | 1.1583 | 1.1616 |

The convex-pile and pyramid regressions are already present in the
preceding experimental variant. The scheduler change improves full scene
runtime relative to that variant (0.9972 and 0.9951 respectively), but
does not solve the broad experimental admission overhead. The candidate
remains opt-in; the strict general-workload zero-regression objective
has not been met. Do not merge into the production default.

## Windows confirmation and support-chain admission follow-up

The clean Windows build of revision `5b7f239` reported PASS: all 38
accuracy cases, 30 main timing metrics, four test suites and all
additional strict checks. Both 24-pair fallback groups passed:
800 bodies 0.9899/0.9863/0.9870, 3200 bodies
0.9787/0.9769/0.9850 (median/mean/p95). The 3200-body falling
stack's final drift, tilt, velocity and peak upward speed were all zero.
The original native solver had 5.036 m final drift and 6.038 m/s peak
upward speed. See the new evidence JSON for archive checksum and
individual timing measurements.

The next candidate adds a necessary-condition admission check before
allocating the support graph. A valid floor-anchored chain necessarily
has a floor contact with four near-horizontal points, a box-shaped
bottom body, and at most two active contacts on that body. For an
island with no removed constraints, connectedness also implies that
such an isolated chain must have as many contact edges as bodies.
Dirty islands cannot be rejected by this count equivalence. If any
floor contact passes the conservative check, the complete original
chain classification still runs; the admission test never accepts a
chain by itself. The axial path remains unchanged, including free
fall. Non-experimental builds do not include this code.

Six balanced three-build permutations at four workers, comparing
the candidate to native:

| Benchmark | Runtime | Median | p95 |
| --- | ---: | ---: | ---: |
| Large pyramid | 0.9900 | 0.9900 | 0.9877 |
| Convex pile | 0.9975 | 0.9855 | 0.9948 |
| Joint grid, first | 1.1101 | 1.0144 | 1.3750 |
| Joint grid, repeat | 0.9782 | 1.0041 | 0.9243 |

The pyramid and convex-pile regressions are removed in this local
comparison. Joint-grid results are variable and the strict gate
does not waive positive ratios. Both joint-grid trials are retained.
Relative to the preceding experimental revision, pyramid runtime
is 0.8578 and convex-pile runtime is 0.9524.

The extended stack gate passes 38/38 accuracy and 30/30 timing
metrics; all 38 accuracy records match the preceding candidate
exactly when timing fields are removed. Independent 800/3200
fallback and initial-impact windows pass all 12 native-relative
timing metrics. Release engine tests, both focused suites and
assertion/validation/UBSan focused checks and short debug scenes
0/3/5/6 passed. New focused coverage includes a sphere colliding
with the same floor as a separate offset support chain.

The Windows runner now builds the general benchmark executable and
adds eight balanced pairs for convex pile, large pyramid and joint
grid. It archives the individual frame times as well as logs. Total
runtime, median and p95 are all gated independently at ratio <= 1.
The candidate remains an opt-in experimental hybrid; the production
default is unchanged.

A third joint-grid trial used 12 alternating native/candidate pairs:
0.9682 runtime / 1.0078 median / 0.7712 p95. The median still exceeds
the strict threshold, so the broad general-workload gate is not
fully accepted. All three joint-grid trials are preserved rather than
selecting a favorable run. The new Python runner's real benchmark
parser and archived frame traces were smoke-tested locally for all
three general scenes.

## Spherical-joint and zero-torque integration follow-up

The clean Windows report at `0f17dbb` passes all 38 stack accuracy
cases, 30 stack timing metrics and four test suites. Expanded
holdouts fail six of the strict timing metrics: fallback-800 p95
(1.0055), convex-pile median (1.0171), large-pyramid p95 (1.0436),
and joint-grid runtime/median/p95 (1.0399 / 1.0140 / 1.1389).
The large pyramid runtime itself is 0.9963. This is not a production
acceptance.

The joint follow-up avoids work rather than changing constraint
iterations, removing contacts, clamping velocity or modifying sleep
policy. Within the experimental build only:

- Spherical joints are dispatched directly in the colored warm-start
  and solve loops; every other joint uses the existing dispatcher.
- Static-body state is read from an immutable identity state. Only
  valid dynamic state indices receive impulse writes.
- The angular frame calculation runs only for an enabled angular
  constraint. Angular effective mass and spring softness are
  computed only when their consumers are enabled.
- For zero damping and zero applied torque, the original integration
  reduces to adding the linear force/gravity delta and a zero angular
  delta. Gyroscopic integration and all later constraint work remain
  intact. The original general calculation remains for other cases.

A differential executable now fingerprints position, orientation,
linear/angular velocity and joint force/torque each frame in a
12-by-12 constrained grid (180 frames, one and four workers).
The second scenario enables, disables and re-enables spring, motor,
cone and twist constraints, with nonzero damping and applied torque.
The Windows runner builds and compares both fingerprints and fails
if they differ. Native and experimental GCC Release fingerprints
match exactly in all four cases; do not compare hashes across
compilers or floating-point configurations.

Eight alternating native/candidate pairs, four workers (total
runtime / median frame / p95 frame):

| Benchmark | Runtime | Median | p95 |
| --- | ---: | ---: | ---: |
| Joint grid | 0.9934 | 0.9861 | 0.9888 |
| Convex pile | 0.9857 | 0.9902 | 1.0020 |
| Large pyramid | 0.9878 | 0.9916 | 1.0076 |

The extended stack gate passes all 38 accuracy and 30 timing
metrics. In the 3200-body falling stack, final drift and peak upward
velocity remain zero; native values are 5.036 m and 6.038 m/s.
Eight alternating pairs per independent holdout (median/mean/p95):

| Workload | Median | Mean | p95 |
| --- | ---: | ---: | ---: |
| Fallback 800 | 0.9763 | 0.9737 | 0.9716 |
| Fallback 3200 | 0.9533 | 0.9584 | 0.9540 |
| Impact 800 | 0.4769 | 0.5413 | 0.5991 |
| Impact 3200 | 0.6411 | 0.6902 | 0.6758 |

Both complete engine Release suites and both focused suites pass.
The two focused suites and joint-state checker also pass with
assertions, heavy validation, and undefined-behavior sanitization.
The changed C source files compile to identical default-build
instruction bytes compared with the original default configuration.
The local build used GCC 14.2 directly, with Release optimization and SIMD enabled,
and FP contraction disabled; CMake was not available locally.

All measured general runtimes and medians are faster, but two
general p95 ratios remain above 1.0. The strict performance gate
continues to count both as failures; no tolerance or favorable-trial
selection is introduced. This work is retained on the experimental
research branch for independent Windows confirmation, not enabled
in the production default. See
`joint_fallback_followup_results.json` for the original Windows
results, local screening and final measurement samples.

An eight-pair identical-native control produced convex-pile ratios
0.9991 / 0.9794 / 1.0071 and pyramid ratios
0.9976 / 1.0049 / 0.9929. Even identical binaries exceed the
strict threshold on some metrics. This is useful context for
sub-percent differences but does not establish equivalence or waive
the candidate failures. All control samples are retained.

## Windows confirmation of spherical-joint follow-up

The clean Windows result at `db656d5` passes all 38 stability cases,
all 30 extended stack timing metrics, all 12 fallback/impact timing
metrics, both engine suites, both focused suites and the joint-state
comparison. The general joint grid now improves runtime, median and
p95 by 10.4%, 10.4% and 13.2% respectively. Four general timing
checks remain above 1.0: convex-pile runtime (1.0099), large-pyramid
runtime (1.0208), median (1.0028), and p95 (1.0696).

The 3,200-body falling test still reports zero final drift and zero
upward speed, versus 5.036 m and 6.038 m/s for the native solver.
The 125-body lateral test reports 2.36 mm final drift and zero tipped
bodies versus 80.09 m and 101 tipped bodies in native. The 150-body
offset test reports zero escaped bodies versus one in native.

### General contact optimization screen (not accepted)

Seven experimental variants were screened across the unchanged
convex-pile and large-pyramid benchmarks: reuse the finalization
rotation matrix for hull AABBs, diagonal inertia scaling, both,
skip friction-vector normalization when no SIMD lane needs a clamp,
combine those changes, reject a single clean overconnected island
before specialized admission, and combine the latter with AABB reuse.

None passed all general timing metrics. The most promising combined
island/AABB candidate improved pyramid runtime, median and p95
(0.9683 / 0.9778 / 0.9740 in eight rotating comparisons), but
the convex-pile metrics were 1.0063 / 0.9896 / 1.0078. Other
screens were noisy, including several-fold differences between
otherwise comparable runs, so the favorable results were not
selected in isolation.

A differential body-motion check now runs the full ordinary
contact workloads (200 pyramid and 500 convex-pile frames, one and
four workers) and fingerprints body move events, pose, velocities
and sleep transitions. All four fingerprints match between native
and accepted experimental GCC builds; the rejected island/AABB
trial also matches. The Windows runner builds and compares the
general-state fingerprints alongside the existing joint-state
check. Two independent eight-pair identical-native controls also
archive convex-pile and pyramid timings. They are diagnostic only
and cannot waive any strict candidate/native performance failure.

No additional engine code changes were accepted. Production defaults
remain unchanged. The strict gate is still not fully satisfied.
See `contact_followup_results.json` for the Windows archive checksum,
individual results, phase timings, and all local screening trials.
