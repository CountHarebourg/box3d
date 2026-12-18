// SPDX-License-Identifier: MIT
// Experimental, standalone linear-system backends. Not part of the Box3D runtime.
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void b3ExperimentLinearApplyFcn( const float* x, float* y, void* context );

typedef enum b3ExperimentLinearStatus
{
	b3_experimentLinearConverged,
	b3_experimentLinearMaxIterations,
	b3_experimentLinearBreakdown,
	b3_experimentLinearInvalidInput,
	b3_experimentLinearOutOfMemory,
} b3ExperimentLinearStatus;

typedef enum b3ExperimentLinearBackend
{
	b3_experimentBackendCG,
	b3_experimentBackendLDLT,
} b3ExperimentLinearBackend;

typedef struct b3ExperimentBoundedStats
{
	int activeSetIterations;
	int linearSolveCount;
	int totalCGIterations;
	int totalLDLTFactorizationSteps;
	double maximumLinearResidual;
	double maximumKKTViolation;
	int linearMaxIterationCount;
	double maximumFailedLinearResidual;
} b3ExperimentBoundedStats;

typedef struct b3ExperimentLinearStats
{
	int iterations; // CG iterations; zero for direct LDLT.
	int factorizationSteps; // LDLT pivots; zero for CG.
	int activeSetIterations;
	int boundedSolveCount;
	int boundedLinearMaxIterationCount;
	double maximumKKTViolation;
	double maximumInnerLinearResidual;
	double maximumFailedInnerLinearResidual;
	double initialResidual;
	double finalResidual;
	double relativeResidual; // final residual / max(||b||, 1).
} b3ExperimentLinearStats;

// Solve A*x=b with Jacobi-preconditioned conjugate gradients.
// A is supplied as a symmetric positive-definite matrix-vector operator.
// inverseDiagonal may be NULL to disable preconditioning.
b3ExperimentLinearStatus b3ExperimentSolveCG( int n, b3ExperimentLinearApplyFcn* apply, void* context,
	const float* b, float* x, const float* inverseDiagonal, int maxIterations, double relativeTolerance,
	double absoluteTolerance, b3ExperimentLinearStats* stats );

// Solve a small, dense, symmetric positive-definite system using A=L*D*L^T.
// This deliberately has O(n^2) storage and O(n^3) work; it is a reference/direct
// backend for small articulated islands, not the intended large-island path.
b3ExperimentLinearStatus b3ExperimentSolveLDLT( int n, const float* matrix, const float* b, float* x,
	double pivotTolerance, b3ExperimentLinearStats* stats );

// Solve the convex quadratic program min(0.5*x^T*A*x - b^T*x), with
// x[0:bilateralCount] unrestricted and x[bilateralCount:n] constrained >= 0.
// A must be symmetric; each reduced free-variable system must be SPD. The full
// matrix may be semidefinite when unilateral rows are exact opposites. Uses a primal active-set method;
// each reduced free-variable system is solved by the selected SPD backend.
b3ExperimentLinearStatus b3ExperimentSolveBoundedSPD( int n, int bilateralCount,
	const float* matrix, const float* b, float* x, b3ExperimentLinearBackend backend,
	int maxActiveSetIterations, b3ExperimentBoundedStats* stats );

// Optional feasible initial iterate, separate from output x. The caller must
// ensure the initial free principal system is SPD (e.g. no opposite limit pair).
b3ExperimentLinearStatus b3ExperimentSolveBoundedSPDWarm( int n, int bilateralCount,
	const float* matrix, const float* b, float* x, b3ExperimentLinearBackend backend,
	int maxActiveSetIterations, b3ExperimentBoundedStats* stats, const float* initial );

// Compute ||A*x-b||_2 / max(||b||_2, 1) for a dense row-major matrix.
double b3ExperimentDenseRelativeResidual( int n, const float* matrix, const float* b, const float* x );

#ifdef __cplusplus
}
#endif
