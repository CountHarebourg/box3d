// SPDX-License-Identifier: MIT
// Deterministic SPD systems shaped like chain-coupled constraint operators.
#include "linear_solver.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#if defined( _WIN32 )
#include <windows.h>
#endif

typedef struct Tridiagonal
{
	int n;
	float diagonal;
	float offDiagonal;
} Tridiagonal;

static void ApplyTridiagonal( const float* x, float* y, void* context )
{
	const Tridiagonal* a = context;
	for ( int i = 0; i < a->n; ++i )
	{
		float value = a->diagonal * x[i];
		if ( i > 0 ) value += a->offDiagonal * x[i - 1];
		if ( i + 1 < a->n ) value += a->offDiagonal * x[i + 1];
		y[i] = value;
	}
}

static double GetMicroseconds( void )
{
#if defined( _WIN32 )
	static LARGE_INTEGER frequency;
	LARGE_INTEGER counter;
	if ( frequency.QuadPart == 0 )
	{
		QueryPerformanceFrequency( &frequency );
	}
	QueryPerformanceCounter( &counter );
	return 1.0e6 * (double)counter.QuadPart / (double)frequency.QuadPart;
#else
	struct timespec value;
	timespec_get( &value, TIME_UTC );
	return 1.0e6 * (double)value.tv_sec + 1.0e-3 * (double)value.tv_nsec;
#endif
}

static int RunCase( int n )
{
	// Keep the chain SPD and coupled without letting float output quantization
	// dominate the acceptance threshold as the chain length increases.
	Tridiagonal op = { n, 2.0001f, -0.9f };
	float* dense = calloc( (size_t)n * n, sizeof( float ) );
	float* b = malloc( (size_t)n * sizeof( float ) );
	float* xCG = calloc( (size_t)n, sizeof( float ) );
	float* xLDLT = calloc( (size_t)n, sizeof( float ) );
	float* inverseDiagonal = malloc( (size_t)n * sizeof( float ) );
	if ( dense == NULL || b == NULL || xCG == NULL || xLDLT == NULL || inverseDiagonal == NULL )
	{
		free( dense ); free( b ); free( xCG ); free( xLDLT ); free( inverseDiagonal );
		return 1;
	}

	for ( int i = 0; i < n; ++i )
	{
		dense[(size_t)i * n + i] = op.diagonal;
		if ( i > 0 ) dense[(size_t)i * n + i - 1] = op.offDiagonal;
		if ( i + 1 < n ) dense[(size_t)i * n + i + 1] = op.offDiagonal;
		b[i] = (float)( 1.0 + 0.25 * sin( 0.17 * i ) );
		inverseDiagonal[i] = 1.0f / op.diagonal;
	}

	b3ExperimentLinearStats cgStats = { 0 }, ldltStats = { 0 };
	double start = GetMicroseconds();
	b3ExperimentLinearStatus cgStatus = b3ExperimentSolveCG( n, ApplyTridiagonal, &op, b, xCG,
		inverseDiagonal, 4 * n, 1.0e-6, 1.0e-8, &cgStats );
	double cgMicroseconds = GetMicroseconds() - start;

	start = GetMicroseconds();
	b3ExperimentLinearStatus ldltStatus = b3ExperimentSolveLDLT( n, dense, b, xLDLT, 1.0e-12, &ldltStats );
	double ldltMicroseconds = GetMicroseconds() - start;

	double cgResidual = b3ExperimentDenseRelativeResidual( n, dense, b, xCG );
	double ldltResidual = b3ExperimentDenseRelativeResidual( n, dense, b, xLDLT );
	int passed = cgStatus == b3_experimentLinearConverged && ldltStatus == b3_experimentLinearConverged &&
		isfinite( cgResidual ) && isfinite( ldltResidual ) && cgResidual < 2.0e-5 && ldltResidual < 2.0e-5;

	// Retain the original nearly singular chain as a stress diagnostic. It is
	// allowed to hit the iteration limit in float, but it must never report
	// convergence unless the independently recomputed residual meets tolerance.
	Tridiagonal stressOp = { n, 2.0001f, -1.0f };
	for ( int i = 0; i < n; ++i )
	{
		dense[(size_t)i * n + i] = stressOp.diagonal;
		if ( i > 0 ) dense[(size_t)i * n + i - 1] = stressOp.offDiagonal;
		if ( i + 1 < n ) dense[(size_t)i * n + i + 1] = stressOp.offDiagonal;
		xCG[i] = 0.0f;
	}
	b3ExperimentLinearStats stressStats = { 0 };
	b3ExperimentLinearStatus stressStatus = b3ExperimentSolveCG( n, ApplyTridiagonal, &stressOp, b, xCG,
		inverseDiagonal, 4 * n, 1.0e-6, 1.0e-8, &stressStats );
	double stressResidual = b3ExperimentDenseRelativeResidual( n, dense, b, xCG );
	for ( int i = 0; i < n; ++i )
		xLDLT[i] = 0.0f;
	b3ExperimentLinearStats stressLDLTStats = { 0 };
	b3ExperimentLinearStatus stressLDLTStatus = b3ExperimentSolveLDLT( n, dense, b, xLDLT, 1.0e-12, &stressLDLTStats );
	double stressLDLTResidual = b3ExperimentDenseRelativeResidual( n, dense, b, xLDLT );
	int stressLDLTHonest = stressLDLTStatus == b3_experimentLinearConverged && isfinite( stressLDLTResidual );
	double rhsNormSquared = 0.0;
	for ( int i = 0; i < n; ++i )
		rhsNormSquared += (double)b[i] * b[i];
	double rhsNorm = sqrt( rhsNormSquared );
	double stressTarget = fmax( 1.0e-8, 1.0e-6 * rhsNorm ) / fmax( rhsNorm, 1.0 );
	int stressHonest = isfinite( stressResidual ) &&
		( ( stressStatus == b3_experimentLinearConverged && stressResidual <= stressTarget * 1.05 ) ||
		  ( ( stressStatus == b3_experimentLinearMaxIterations || stressStatus == b3_experimentLinearBreakdown ) &&
			stressResidual > stressTarget ) );
	passed = passed && stressHonest && stressLDLTHonest;

	printf( "{\"n\":%d,\"cg_status\":%d,\"cg_iterations\":%d,\"cg_residual\":%.9g,"
		"\"cg_us\":%.3f,\"ldlt_status\":%d,\"ldlt_factorization_steps\":%d,\"ldlt_residual\":%.9g,"
		"\"ldlt_us\":%.3f,\"cg_stress_status\":%d,\"cg_stress_iterations\":%d,\"cg_stress_residual\":%.9g,"
		"\"cg_stress_no_false_convergence\":%s,\"ldlt_stress_status\":%d,\"ldlt_stress_factorization_steps\":%d,\"ldlt_stress_residual\":%.9g,\"passed\":%s}\n", n, cgStatus, cgStats.iterations, cgResidual,
		cgMicroseconds, ldltStatus, ldltStats.factorizationSteps, ldltResidual, ldltMicroseconds, stressStatus, stressStats.iterations, stressResidual,
		stressHonest ? "true" : "false", stressLDLTStatus, stressLDLTStats.factorizationSteps, stressLDLTResidual, passed ? "true" : "false" );

	free( dense ); free( b ); free( xCG ); free( xLDLT ); free( inverseDiagonal );
	return passed ? 0 : 1;
}

static int RunBoundedActiveSetCase( b3ExperimentLinearBackend backend )
{
	// The exact solution has one active lower bound: x1=0, while x0 is
	// bilateral and x2 remains positive. Off-diagonal terms make this a
	// genuinely coupled complementarity problem, not a clamp-only test.
	const float matrix[9] = {
		2.0f, 1.0f, 1.0f,
		1.0f, 2.0f, 0.5f,
		1.0f, 0.5f, 2.0f
	};
	const float rhs[3] = { 1.0f, -2.0f, 3.0f };
	float solution[3] = { 0.0f, 0.0f, 0.0f };
	b3ExperimentBoundedStats stats = { 0 };
	b3ExperimentLinearStatus status = b3ExperimentSolveBoundedSPD(
		3, 1, matrix, rhs, solution, backend, 32, &stats );
	double g0 = 2.0 * solution[0] + solution[1] + solution[2] - rhs[0];
	double g1 = solution[0] + 2.0 * solution[1] + 0.5 * solution[2] - rhs[1];
	double g2 = solution[0] + 0.5 * solution[1] + 2.0 * solution[2] - rhs[2];
	bool passed = status == b3_experimentLinearConverged &&
		fabs( solution[0] + 1.0 / 3.0 ) < 2.0e-5 &&
		fabs( solution[1] ) < 1.0e-7 &&
		fabs( solution[2] - 5.0 / 3.0 ) < 2.0e-5 &&
		fabs( g0 ) < 2.0e-5 && g1 >= -2.0e-5 &&
		fabs( g2 ) < 2.0e-5 && solution[1] >= 0.0f &&
		stats.activeSetIterations > 0 && stats.maximumKKTViolation < 2.0e-5;
	printf( "{\"bounded_backend\":\"%s\",\"status\":%d,\"x\":[%.9g,%.9g,%.9g],"
		"\"gradient\":[%.9g,%.9g,%.9g],\"active_iterations\":%d,"
		"\"kkt_violation\":%.9g,\"passed\":%s}\n",
		backend == b3_experimentBackendCG ? "CG" : "LDLT", status,
		solution[0], solution[1], solution[2], g0, g1, g2,
		stats.activeSetIterations, stats.maximumKKTViolation, passed ? "true" : "false" );
	return passed ? 0 : 1;
}

static int RunOppositeBoundRowsCase( b3ExperimentLinearBackend backend )
{
	// Lower and upper rows are exact opposites. The full matrix is positive
	// semidefinite, not positive definite; the primal active set must first
	// fix both bounds, then release only the physically required side.
	const float matrix[9] = {
		2.0f, 1.0f, -1.0f,
		1.0f, 1.0f, -1.0f,
		-1.0f, -1.0f, 1.0f
	};
	const float rhs[3] = { 1.0f, -1.0f, 0.0f };
	float solution[3] = { 0.0f, 0.0f, 0.0f };
	b3ExperimentBoundedStats stats = { 0 };
	b3ExperimentLinearStatus status = b3ExperimentSolveBoundedSPD(
		3, 1, matrix, rhs, solution, backend, 32, &stats );
	double g0 = 2.0 * solution[0] + solution[1] - solution[2] - rhs[0];
	double g1 = solution[0] + solution[1] - solution[2] - rhs[1];
	double g2 = -solution[0] - solution[1] + solution[2] - rhs[2];
	bool passed = status == b3_experimentLinearConverged &&
		fabs( solution[0] - 1.0 ) < 2.0e-5 &&
		fabs( solution[1] ) < 1.0e-7 &&
		fabs( solution[2] - 1.0 ) < 2.0e-5 &&
		fabs( g0 ) < 2.0e-5 && g1 >= -2.0e-5 &&
		fabs( g2 ) < 2.0e-5 && stats.maximumKKTViolation < 2.0e-5;
	printf( "{\"opposite_bounds_backend\":\"%s\",\"status\":%d,\"x\":[%.9g,%.9g,%.9g],"
		"\"gradient\":[%.9g,%.9g,%.9g],\"active_iterations\":%d,"
		"\"kkt_violation\":%.9g,\"passed\":%s}\n",
		backend == b3_experimentBackendCG ? "CG" : "LDLT", status,
		solution[0], solution[1], solution[2], g0, g1, g2,
		stats.activeSetIterations, stats.maximumKKTViolation, passed ? "true" : "false" );
	return passed ? 0 : 1;
}

int main( void )
{
	const int sizes[] = { 8, 32, 64, 128, 256 };
	int failed = RunBoundedActiveSetCase( b3_experimentBackendCG );
	failed |= RunBoundedActiveSetCase( b3_experimentBackendLDLT );
	failed |= RunOppositeBoundRowsCase( b3_experimentBackendCG );
	failed |= RunOppositeBoundRowsCase( b3_experimentBackendLDLT );
	for ( size_t i = 0; i < sizeof( sizes ) / sizeof( sizes[0] ); ++i )
	{
		failed |= RunCase( sizes[i] );
	}
	return failed ? 1 : 0;
}
