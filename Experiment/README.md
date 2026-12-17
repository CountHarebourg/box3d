# Experimental CG / LDLᵀ joint-solver backend

This directory is deliberately isolated from the engine. It does not change
`src/`, the public API, the production solver, or the original benchmark.

## Current scope

- **PCG:** matrix-free preconditioned conjugate gradients with an optional
  Jacobi inverse diagonal, explicit residual checks, finite-value checks,
  and breakdown reporting. The operator contract is symmetric positive
  definite (SPD).
- **LDLᵀ:** a dense, no-pivot SPD reference solver. It validates symmetry and
  positive pivots. This is intentionally a correctness/reference backend for
  small systems, not a scalable sparse factorization and not suitable for
  indefinite KKT systems.
- **Numerical checks:** deterministic, ill-conditioned tridiagonal chain
  systems at increasing sizes. The executable reports residuals, iteration
  counts and CPU timings.
- **Ragdoll holdout:** `ragdoll_stability.cpp` and
  `compare_ragdoll_stability.py` are copied from the articulated-tree
  research branch so the original benchmark remains untouched.

**Important limitation:** the copied ragdoll executable currently runs the
repository engine's existing solver. The standalone CG/LDLᵀ library is not
yet connected to Box3D's internal joint constraint assembly. It would be
misleading to call its ragdoll output a CG/LDLᵀ physics result. This first
step validates the numerical kernels and preserves an identical ragdoll
workload ready for the internal adapter in the next step.

The next implementation step is an internal constraint-system adapter that
assembles the active joint rows, maps body Jacobians to a symmetric operator,
and applies the resulting impulses through the existing body state. It must
preserve unilateral limits, motors, warm starting, contact coupling and
CCD semantics; unsupported islands must stay on the native path. Do not
enable this backend in production until that adapter and the complete
ragdoll acceptance matrix exist.

## Build

From the repository root:

```sh
cmake -S Experiment -B build/experiment -DCMAKE_BUILD_TYPE=Release -DBOX3D_COMPILE_WARNING_AS_ERROR=ON
cmake --build build/experiment --config Release --parallel
```

Run the numerical backend checks:

```sh
./build/experiment/bin/experiment_linear_solver_checks
```

Build the original benchmark in a separate directory from the same checkout
and compiler configuration:

```sh
cmake -S . -B build/native -DCMAKE_BUILD_TYPE=Release -DBOX3D_BENCHMARKS=ON -DBOX3D_SAMPLES=OFF -DBOX3D_UNIT_TESTS=OFF
cmake --build build/native --config Release --target ragdoll_stability --parallel
```

Then compare it with the isolated copy:

```sh
python Experiment/compare_ragdoll_stability.py build/native/bin/ragdoll_stability build/experiment/bin/experiment_ragdoll_stability --output build/experiment/ragdoll-copy-check.json
```

Run an isolated copy of the existing ragdoll workload (native engine solver):

```sh
./build/experiment/bin/experiment_ragdoll_stability 0 100 1 1 360 18
./build/experiment/bin/experiment_ragdoll_stability 2 0 1 1 360 18
./build/experiment/bin/experiment_ragdoll_stability 2 100 1 1 360 18
```

Use the copied comparator with the original and experiment executables to
verify the benchmark duplication is behaviorally identical. The timing
comparison is meaningful only when both builds use the same compiler,
configuration, machine and run conditions.
