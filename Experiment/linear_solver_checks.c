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


/* Exhaustively enumerate the faces of a small convex QP. Independent
 * double-precision Gaussian elimination with partial pivoting is used
 * instead of either production reduced-system backend. */
static bool ReferenceBounded( const float* a, const float* b, double* answer )
{
	enum { N = 6, B = 2 };
	double best = HUGE_VAL;
	for ( unsigned mask = 0; mask < ( 1u << ( N - B ) ); ++mask )
	{
		int indices[N], count = 0;
		double m[N][N + 1] = { { 0 } }, x[N] = { 0 };
		for ( int i = 0; i < N; ++i )
			if ( i < B || ( mask & ( 1u << ( i - B ) ) ) ) indices[count++] = i;
		for ( int i = 0; i < count; ++i )
		{
			for ( int j = 0; j < count; ++j ) m[i][j] = a[indices[i] * N + indices[j]];
			m[i][count] = b[indices[i]];
		}
		bool valid = true;
		for ( int k = 0; k < count; ++k )
		{
			int pivot = k;
			for ( int i = k + 1; i < count; ++i )
				if ( fabs( m[i][k] ) > fabs( m[pivot][k] ) ) pivot = i;
			if ( fabs( m[pivot][k] ) < 1.0e-12 ) { valid = false; break; }
			for ( int j = k; j <= count; ++j )
			{
				double t = m[k][j]; m[k][j] = m[pivot][j]; m[pivot][j] = t;
			}
			for ( int i = k + 1; i < count; ++i )
			{
				double t = m[i][k] / m[k][k];
				for ( int j = k; j <= count; ++j ) m[i][j] -= t * m[k][j];
			}
		}
		if ( !valid ) continue;
		for ( int i = count - 1; i >= 0; --i )
		{
			double v = m[i][count];
			for ( int j = i + 1; j < count; ++j ) v -= m[i][j] * x[indices[j]];
			x[indices[i]] = v / m[i][i];
		}
		for ( int i = B; i < N; ++i ) if ( x[i] < -1.0e-10 ) valid = false;
		if ( !valid ) continue;
		double objective = 0.0;
		for ( int i = 0; i < N; ++i )
		{
			objective -= b[i] * x[i];
			for ( int j = 0; j < N; ++j ) objective += 0.5 * x[i] * a[i * N + j] * x[j];
		}
		if ( objective < best )
		{
			best = objective;
			for ( int i = 0; i < N; ++i ) answer[i] = x[i];
		}
	}
	return isfinite( best ) != 0;
}

static int RunExhaustiveReferenceCases( void )
{
	enum { N = 6, B = 2, Cases = 384 };
	int failures = 0;
	double maxError = 0.0, maxKKT = 0.0;
	for ( int c = 0; c < Cases; ++c )
	{
		float a[N * N], b[N], r[N * N];
		double reference[N];
		for ( int i = 0; i < N * N; ++i )
			r[i] = (float)( ( ( c + 3 ) * ( i + 7 ) * 37 + i * i * 13 ) % 101 - 50 ) / 50.0f;
		for ( int i = 0; i < N; ++i )
		{
			b[i] = (float)( ( ( c + 11 ) * ( i + 5 ) * 19 + i * i * 7 ) % 97 - 48 ) / 16.0f;
			for ( int j = 0; j < N; ++j )
			{
				double v = i == j ? ( c < 128 ? 1.0 : 0.25 ) : 0.0;
				for ( int k = 0; k < N; ++k ) v += (double)r[k * N + i] * r[k * N + j];
				a[i * N + j] = (float)v;
				if ( c >= 256 && i != j ) a[i * N + j] = 0.0f;
			}
		}
		// Exact zero-gradient bounds exercise degenerate active sets.
		if ( c >= 256 ) { b[2] = 0.0f; b[3] = 0.0f; }
		if ( !ReferenceBounded( a, b, reference ) ) { ++failures; continue; }
		for ( int backend = 0; backend < 2; ++backend )
		for ( int warm = 0; warm < 3; ++warm )
		{
			float x[N] = { 0 };
			float initial[N];
			for ( int i = 0; i < N; ++i )
				initial[i] = warm == 1 ? (float)reference[i] : (float)( ( c + i * 7 ) % 11 - 5 );
			b3ExperimentLinearStatus status = b3ExperimentSolveBoundedSPDWarm( N, B, a, b, x,
				(b3ExperimentLinearBackend)backend, 128, NULL, warm ? initial : NULL );
			bool passed = status == b3_experimentLinearConverged;
			for ( int i = 0; i < N; ++i )
			{
				double g = -b[i];
				for ( int j = 0; j < N; ++j ) g += (double)a[i * N + j] * x[j];
				double error = fabs( x[i] - reference[i] );
				double kkt = i < B ? fabs( g ) :
					fmax( fmax( 0.0, -x[i] ), fmax( fmax( 0.0, -g ), fabs( x[i] * g ) ) );
				maxError = fmax( maxError, error );
				maxKKT = fmax( maxKKT, kkt );
				if ( !isfinite( error ) || !isfinite( kkt ) || error > 5.0e-5 || kkt > 1.0e-4 ) passed = false;
			}
			if ( !passed )
			{
				++failures;
				printf( "{\"reference_case\":%d,\"backend\":%d,\"status\":%d,\"passed\":false}\n", c, backend, status );
			}
		}
	}
	printf( "{\"reference_cases\":%d,\"failures\":%d,\"max_error\":%.9g,\"max_kkt\":%.9g,\"passed\":%s}\n",
		Cases, failures, maxError, maxKKT, failures == 0 ? "true" : "false" );
	return failures != 0;
}

static int RunSparseBoundedCase( b3ExperimentLinearBackend backend )
{
	enum { N = 48, B = 32 };
	float a[N * N] = { 0 }, b[N], x[N], expected[N], initial[N];
	for ( int i = 0; i < N; ++i )
	{
		a[i * N + i] = 4.0f;
		if ( i > 0 ) a[i * N + i - 1] = -1.0f;
		if ( i + 1 < N ) a[i * N + i + 1] = -1.0f;
		expected[i] = i >= B && i % 2 == 0 ? 0.0f : 0.25f * (float)( 1 + i % 5 );
		initial[i] = 1.0f;
	}
	for ( int i = 0; i < N; ++i )
	{
		b[i] = 0.0f;
		for ( int j = 0; j < N; ++j ) b[i] += a[i * N + j] * expected[j];
		if ( i >= B && expected[i] == 0.0f ) b[i] -= 0.5f;
	}
	b3ExperimentLinearStatus status = b3ExperimentSolveBoundedSPDWarm( N, B, a, b, x, backend, 128, NULL, initial );
	double error = 0.0;
	for ( int i = 0; i < N; ++i ) error = fmax( error, fabs( x[i] - expected[i] ) );
	bool passed = status == b3_experimentLinearConverged && error < 5.0e-5;
	printf( "{\"sparse_bounded_backend\":%d,\"max_error\":%.9g,\"passed\":%s}\n", backend, error, passed ? "true" : "false" );
	return !passed;
}

int main( void )
{
	const int sizes[] = { 8, 32, 64, 128, 256 };
	int failed = RunExhaustiveReferenceCases();
	failed |= RunSparseBoundedCase( b3_experimentBackendCG );
	failed |= RunSparseBoundedCase( b3_experimentBackendLDLT );
	failed |= RunBoundedActiveSetCase( b3_experimentBackendCG );
	failed |= RunBoundedActiveSetCase( b3_experimentBackendLDLT );
	failed |= RunOppositeBoundRowsCase( b3_experimentBackendCG );
	failed |= RunOppositeBoundRowsCase( b3_experimentBackendLDLT );
	for ( size_t i = 0; i < sizeof( sizes ) / sizeof( sizes[0] ); ++i )
	{
		failed |= RunCase( sizes[i] );
	}
	return failed ? 1 : 0;
}
