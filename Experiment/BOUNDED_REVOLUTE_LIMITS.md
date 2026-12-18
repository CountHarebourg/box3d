# Experimental coupled revolute limits

This note describes the bounded limit path in `engine/articulated_tree_solver.inl`.
It is isolated under `Experiment/`; the production engine is unchanged.

## Optimization problem

The articulated island solve contains bilateral anchor/collinearity variables
\(\lambda_b\) and unilateral lower/upper revolute-limit variables
\(\lambda_u\). The assembled Delassus operator is partitioned as

\[
K = J M^{-1} J^T
\]

and the experimental solve minimizes

\[
\min_{\lambda_b,\lambda_u}
\frac12
\begin{bmatrix}\lambda_b\\\lambda_u\end{bmatrix}^{T}
A
\begin{bmatrix}\lambda_b\\\lambda_u\end{bmatrix}
-
b^{T}
\begin{bmatrix}\lambda_b\\\lambda_u\end{bmatrix},
\qquad \lambda_b\in\mathbb{R}^{n_b},\quad
\lambda_u\ge 0.
\]

Lower and upper rows use opposite angular Jacobians. The full matrix can
therefore be positive semidefinite when both rows are present, even though
the reduced free-variable matrices used by the active-set method must be SPD.
The solver starts with all unilateral variables active at zero, avoiding an
initial factorization of the redundant full system.

## Active-set method

The common active-set implementation is shared by CG and LDLT:

1. Fix all unilateral impulses at zero.
2. Solve the current free-variable principal system.
3. If a free unilateral variable would become negative, take a feasible
   line-search step to the first bound and activate it.
4. Otherwise inspect gradients at active bounds and release a bound with a
   negative KKT multiplier.
5. Accept only when free-variable stationarity and bound complementarity
   satisfy the KKT tolerance.

CG uses Jacobi-preconditioned conjugate gradients for each reduced system;
LDLT uses a dense symmetric direct solve. Neither backend clamps an
unconstrained result after the fact.

## Warm starting and softness

The unknowns for the unilateral rows are total accumulated impulses, not
incremental impulses. The change of variables
\(y=\Delta\lambda+\lambda_{old}\) converts the native incremental bound
\(\Delta\lambda\ge-\lambda_{old}\) into \(y\ge0\). The old impulse
contribution is shifted through the complete coupled matrix, preserving
bilateral/limit cross terms. Common lower/upper warm-start components are
removed from both caches without changing their net axial impulse.

Per-joint softness is represented by diagonal Delassus regularization,
consistent with the existing experimental bilateral formulation. Speculative
limit bias is retained. Motors, springs, reaction-threshold joints, contact
islands, unsupported topology, and degenerate equal-angle limits remain on
the native path.

## Validation and limitations

`linear_solver_checks` covers both backends, a coupled active lower bound,
and an exact-opposite-row semidefinite system. The Windows workflow additionally
checks chain stability, softness, branching trees, differential physics, and
free-pair momentum/energy.

This is still an experimental dense small-island implementation. It is not
production-ready: CG convergence/fallback behaviour and runtime cost must pass
the full physical suite, and performance work (workspace reuse, sparse/tree
operators, and factorization reuse) remains separate follow-up work.
