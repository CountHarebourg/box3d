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

typedef struct b3ExperimentLinearStats
{
	int iterations; // CG iterations; zero for direct LDLT.
	int factorizationSteps; // LDLT pivots; zero for CG.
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

// Compute ||A*x-b||_2 / max(||b||_2, 1) for a dense row-major matrix.
double b3ExperimentDenseRelativeResidual( int n, const float* matrix, const float* b, const float* x );

#ifdef __cplusplus
}
#endif
