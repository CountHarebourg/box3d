# Experimental CG / LDLᵀ articulated-joint backend

## One-click Windows test (recommended)

Double-click `RunBox3DExperiment.bat` in this folder. It configures/builds
the native baseline plus CG and LDLᵀ experiment builds, runs numerical checks,
and runs matched spherical/revolute chain and humanoid smoke tests.

It creates / overwrites exactly one upload file beside the BAT:

`Experiment/Box3DExperimentResults.zip`

The expanded diagnostics are in `Experiment/Box3DExperimentResults/`.
Build caches are retained in `Experiment/_build/` so subsequent runs are
incremental. The default run is the fast focused suite. To run the much longer
full differential suite, change `BOX3D_FULL_SUITE=0` to `1` near the top of
the BAT. The ZIP is recreated on every run, including when a build/test fails,
so the failure log can still be sent back. ZIP creation is handled by
`package_results.py`, which verifies archive entries and CRCs before replacing
the previous archive.

Requirements: Windows, Git, CMake 3.22+, a working C/C++ toolchain supported
by CMake (for example Visual Studio Build Tools), Python 3.8+ (for the ZIP packager), and PowerShell.

This experiment is isolated from the production engine. It does not modify
`src/`, public APIs, or the original benchmark.

## What is connected

The experiment builds a private static copy of the engine. Its only engine
translation-unit replacement is `engine/solver.c`, which calls the adapter in
`engine/articulated_tree_solver.inl` after the native joint solve and after
the native relax stage.

The adapter assembles coupled three-DOF anchor rows for small spherical and
revolute joint trees. It builds the effective-mass system from the bodies'
inverse masses and world inverse inertias, solves it with the selected CG or
LDLᵀ backend, and applies the resulting impulse corrections to the existing
body velocity state and joint impulse cache.

This is a coupled anchor refinement, not a complete replacement for the
constraint solver. Angular constraints, limits, motors, contacts and CCD
remain native.

The first adapter assembles a dense effective-mass matrix for both backends;
CG currently applies that dense matrix through its operator callback. LDLᵀ
also uses dense storage and cubic factorization. The 16-joint cap is a safety
limit, not a scalability claim. This version is for correctness comparison
and measurement; it is not yet the sparse, linear-time large-island design.

## Conservative eligibility and fallback

An island is rejected and remains entirely on the native path if it has
contacts, loops, unsupported joint types, more than 16 joints, non-default
joint softness, finite reaction thresholds, kinematic members, or more than
one static-body attachment. It permits either no static attachment or exactly
one static attachment; branching from a static root is currently rejected.
The first adapter also requires a connected tree with at least two joints. It never writes partial impulses when assembly or the linear solve
fails.

The benchmark JSON reports the selected backend, attempted / eligible /
solved / fallback solve-pass counts, fallback causes (gather, linear solve,
max-iteration, breakdown, residual rejection, invalid system, or commit),
CG iterations, LDLᵀ factorization steps, and maximum measured relative
residual. The iteration and factorization counters are intentionally separate
and must not be compared as if they were the same unit. A low linear residual alone is not a physics pass:
ragdoll stretch, angular violations, escapes, energy invariants and paired
timing still matter.

## Build CG

From the repository root:

```sh
cmake -S Experiment -B build/experiment-cg -DCMAKE_BUILD_TYPE=Release -DBOX3D_COMPILE_WARNING_AS_ERROR=ON -DBOX3D_EXPERIMENTAL_JOINT_BACKEND=CG
cmake --build build/experiment-cg --config Release --parallel
```

Run numerical checks and the copied ragdoll cases:

```sh
./build/experiment-cg/bin/experiment_linear_solver_checks
./build/experiment-cg/bin/experiment_ragdoll_stability 0 100 1 1 360 18
./build/experiment-cg/bin/experiment_ragdoll_stability 1 100 1 1 360 18
./build/experiment-cg/bin/experiment_ragdoll_stability 2 0 1 1 360 18
```

## Build LDLᵀ

Use a separate build directory so the two backends cannot be mixed:

```sh
cmake -S Experiment -B build/experiment-ldlt -DCMAKE_BUILD_TYPE=Release -DBOX3D_COMPILE_WARNING_AS_ERROR=ON -DBOX3D_EXPERIMENTAL_JOINT_BACKEND=LDLT
cmake --build build/experiment-ldlt --config Release --parallel
./build/experiment-ldlt/bin/experiment_ragdoll_stability 0 100 1 1 360 18
./build/experiment-ldlt/bin/experiment_ragdoll_stability 1 100 1 1 360 18
```

The humanoid impact scene exercises the fallback when its island has contacts;
its pre-impact contact-free intervals may still be eligible for anchor refinement.
The contact-free spherical and revolute chain scenes remain the primary adapter
validation workloads. The current
tree eligibility rule permits at most one static-body attachment (not a
branching fixed root); a tree with no static attachment is also allowed.

## Compare against native

Build the untouched repository benchmark separately from the repository root:

```sh
cmake -S . -B build/native -DCMAKE_BUILD_TYPE=Release -DBOX3D_BENCHMARKS=ON -DBOX3D_SAMPLES=OFF -DBOX3D_UNIT_TESTS=OFF
cmake --build build/native --config Release --target ragdoll_stability --parallel
```

Compare physics and timing against the native executable:

```sh
python Experiment/compare_ragdoll_stability.py build/native/bin/ragdoll_stability build/experiment-cg/bin/experiment_ragdoll_stability --expect-backend CG --output build/experiment-cg/ragdoll-cg.json
python Experiment/compare_ragdoll_stability.py build/native/bin/ragdoll_stability build/experiment-ldlt/bin/experiment_ragdoll_stability --expect-backend LDLT --output build/experiment-ldlt/ragdoll-ldlt.json
```

The fast BAT validates backend identity, requires successful adapter coverage
for both chain types, rejects unexpected chain fallbacks, and checks the
reported residual. The standalone numerical test executable exercises CG and LDLT together. The Windows CI smoke output includes per-category fallback counters so CG rejection causes can be isolated;
it runs once after both backend builds. Ragdoll smoke tests are skipped if it
fails. The numerical unit
test uses a well-conditioned SPD chain matrix and high-resolution timing,
plus a near-singular stress case that may fail to converge but must never
report false convergence. CG periodically replaces its recursive residual
with a true residual and restarts. The Windows CI workflow builds both
backends and runs the same numerical and chain-coverage checks. Use the same compiler,
Release configuration, machine and run conditions for paired timing. Do not
use the humanoid contact case to claim adapter coverage:
its fallback is intentional until a contact-coupled system is implemented.
