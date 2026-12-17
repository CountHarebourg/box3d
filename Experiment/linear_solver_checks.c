// SPDX-License-Identifier: MIT
// Deterministic SPD systems shaped like chain-coupled constraint operators.
#include "linear_solver.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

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

static int RunCase( int n )
{
	Tridiagonal op = { n, 2.0001f, -1.0f };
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
	clock_t start = clock();
	b3ExperimentLinearStatus cgStatus = b3ExperimentSolveCG( n, ApplyTridiagonal, &op, b, xCG,
		inverseDiagonal, 4 * n, 1.0e-6, 1.0e-8, &cgStats );
	double cgMicroseconds = 1.0e6 * (double)( clock() - start ) / CLOCKS_PER_SEC;

	start = clock();
	b3ExperimentLinearStatus ldltStatus = b3ExperimentSolveLDLT( n, dense, b, xLDLT, 1.0e-12, &ldltStats );
	double ldltMicroseconds = 1.0e6 * (double)( clock() - start ) / CLOCKS_PER_SEC;

	double cgResidual = b3ExperimentDenseRelativeResidual( n, dense, b, xCG );
	double ldltResidual = b3ExperimentDenseRelativeResidual( n, dense, b, xLDLT );
	int passed = cgStatus == b3_experimentLinearConverged && ldltStatus == b3_experimentLinearConverged &&
		isfinite( cgResidual ) && isfinite( ldltResidual ) && cgResidual < 2.0e-5 && ldltResidual < 2.0e-5;

	printf( "{\"n\":%d,\"cg_status\":%d,\"cg_iterations\":%d,\"cg_residual\":%.9g,"
		"\"cg_us\":%.3f,\"ldlt_status\":%d,\"ldlt_residual\":%.9g,"
		"\"ldlt_us\":%.3f,\"passed\":%s}\n", n, cgStatus, cgStats.iterations, cgResidual,
		cgMicroseconds, ldltStatus, ldltResidual, ldltMicroseconds, passed ? "true" : "false" );

	free( dense ); free( b ); free( xCG ); free( xLDLT ); free( inverseDiagonal );
	return passed ? 0 : 1;
}


static void ApplySingular2( const float* x, float* y, void* context )
{
	const float* matrix = context;
	y[0] = matrix[0] * x[0] + matrix[1] * x[1];
	y[1] = matrix[2] * x[0] + matrix[3] * x[1];
}

static int RunSingularCase( void )
{
	const float matrix[4] = { 1.0f, 0.0f, 0.0f, 0.0f };
	const float b[2] = { 0.0f, 1.0f };
	const float inverseDiagonal[2] = { 1.0f, 1.0f };
	float xCG[2] = { 0.0f, 0.0f };
	float xLDLT[2] = { 0.0f, 0.0f };
	b3ExperimentLinearStatus cg = b3ExperimentSolveCG( 2, ApplySingular2, (void*)matrix, b, xCG,
		inverseDiagonal, 8, 1.0e-6, 1.0e-8, NULL );
	b3ExperimentLinearStatus ldlt = b3ExperimentSolveLDLT( 2, matrix, b, xLDLT, 1.0e-12, NULL );
	int passed = cg == b3_experimentLinearBreakdown && ldlt == b3_experimentLinearBreakdown;
	printf( "{\\"singular_system\\":true,\\"cg_status\\":%d,\\"ldlt_status\\":%d,\\"passed\\":%s}\\n",
		cg, ldlt, passed ? "true" : "false" );
	return passed ? 0 : 1;
}

int main( void )
{
	const int sizes[] = { 8, 32, 64, 128, 256 };
	int failed = 0;
	for ( size_t i = 0; i < sizeof( sizes ) / sizeof( sizes[0] ); ++i )
	{
		failed |= RunCase( sizes[i] );
	}
	failed |= RunSingularCase();
	return failed ? 1 : 0;
}
