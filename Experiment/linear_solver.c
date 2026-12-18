// SPDX-License-Identifier: MIT
// Experimental, standalone linear-system backends. Not part of the Box3D runtime.
#include "linear_solver.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static bool b3ExperimentFinite( double x )
{
	return isfinite( x ) != 0;
}

static double b3ExperimentDot( int n, const float* a, const float* b )
{
	double sum = 0.0;
	for ( int i = 0; i < n; ++i )
	{
		sum += (double)a[i] * (double)b[i];
	}
	return sum;
}

static double b3ExperimentNorm( int n, const float* x )
{
	return sqrt( b3ExperimentDot( n, x, x ) );
}

static void b3ExperimentSetStats( b3ExperimentLinearStats* stats, int iterations, double initial, double final, double rhsNorm )
{
	if ( stats == NULL )
	{
		return;
	}

	stats->iterations = iterations;
	stats->initialResidual = initial;
	stats->finalResidual = final;
	stats->relativeResidual = final / fmax( rhsNorm, 1.0 );
}

b3ExperimentLinearStatus b3ExperimentSolveCG( int n, b3ExperimentLinearApplyFcn* apply, void* context,
	const float* b, float* x, const float* inverseDiagonal, int maxIterations, double relativeTolerance,
	double absoluteTolerance, b3ExperimentLinearStats* stats )
{
	if ( stats != NULL )
	{
		memset( stats, 0, sizeof( *stats ) );
	}

	if ( n <= 0 || apply == NULL || b == NULL || x == NULL || maxIterations <= 0 ||
		 relativeTolerance < 0.0 || absoluteTolerance < 0.0 ||
		 !b3ExperimentFinite( relativeTolerance ) || !b3ExperimentFinite( absoluteTolerance ) )
	{
		return b3_experimentLinearInvalidInput;
	}

	if ( (size_t)n > SIZE_MAX / ( 4 * sizeof( float ) ) )
	{
		return b3_experimentLinearOutOfMemory;
	}

	float* work = malloc( (size_t)4 * (size_t)n * sizeof( float ) );
	if ( work == NULL )
	{
		return b3_experimentLinearOutOfMemory;
	}

	float* r = work;
	float* z = r + n;
	float* p = z + n;
	float* ap = p + n;

	apply( x, ap, context );
	for ( int i = 0; i < n; ++i )
	{
		if ( !b3ExperimentFinite( b[i] ) || !b3ExperimentFinite( x[i] ) || !b3ExperimentFinite( ap[i] ) ||
			 ( inverseDiagonal != NULL && ( !b3ExperimentFinite( inverseDiagonal[i] ) || inverseDiagonal[i] <= 0.0f ) ) )
		{
			free( work );
			return b3_experimentLinearInvalidInput;
		}

		r[i] = b[i] - ap[i];
		z[i] = inverseDiagonal != NULL ? inverseDiagonal[i] * r[i] : r[i];
		p[i] = z[i];
	}

	double normB = b3ExperimentNorm( n, b );
	double initialResidual = b3ExperimentNorm( n, r );
	double residual = initialResidual;
	double target = fmax( absoluteTolerance, relativeTolerance * normB );
	if ( stats != NULL )
	{
		b3ExperimentSetStats( stats, 0, initialResidual, residual, normB );
	}

	if ( residual <= target )
	{
		free( work );
		return b3_experimentLinearConverged;
	}

	double rz = b3ExperimentDot( n, r, z );
	if ( !b3ExperimentFinite( rz ) || rz <= 0.0 )
	{
		free( work );
		return b3_experimentLinearBreakdown;
	}

	for ( int iteration = 0; iteration < maxIterations; ++iteration )
	{
		apply( p, ap, context );
		double pAp = b3ExperimentDot( n, p, ap );
		double pNormSquared = b3ExperimentDot( n, p, p );
		double apNormSquared = b3ExperimentDot( n, ap, ap );
		double breakdownFloor = DBL_EPSILON * sqrt( fmax( 0.0, pNormSquared * apNormSquared ) );
		if ( !b3ExperimentFinite( pAp ) || !b3ExperimentFinite( apNormSquared ) || pAp <= breakdownFloor )
		{
			b3ExperimentSetStats( stats, iteration, initialResidual, residual, normB );
			free( work );
			return b3_experimentLinearBreakdown;
		}

		double alpha = rz / pAp;
		if ( !b3ExperimentFinite( alpha ) )
		{
			b3ExperimentSetStats( stats, iteration, initialResidual, residual, normB );
			free( work );
			return b3_experimentLinearBreakdown;
		}

		for ( int i = 0; i < n; ++i )
		{
			x[i] = (float)( (double)x[i] + alpha * p[i] );
			r[i] = (float)( (double)r[i] - alpha * ap[i] );
		}

		residual = b3ExperimentNorm( n, r );
		if ( !b3ExperimentFinite( residual ) )
		{
			b3ExperimentSetStats( stats, iteration + 1, initialResidual, residual, normB );
			free( work );
			return b3_experimentLinearBreakdown;
		}

		// Recursive CG residuals drift in single precision. Recompute the true
		// residual periodically, and whenever the recursive residual claims
		// convergence. Restart the Krylov direction after residual replacement.
		// Do not truncate a full Krylov cycle for systems larger than 32 rows.
		int replacementInterval = n > 32 ? n : 32;
		bool reliableUpdate = ( ( iteration + 1 ) % replacementInterval ) == 0 || residual <= target;
		if ( reliableUpdate )
		{
			apply( x, ap, context );
			for ( int i = 0; i < n; ++i )
			{
				if ( !b3ExperimentFinite( ap[i] ) )
				{
					b3ExperimentSetStats( stats, iteration + 1, initialResidual, INFINITY, normB );
					free( work );
					return b3_experimentLinearBreakdown;
				}
				r[i] = b[i] - ap[i];
			}
			residual = b3ExperimentNorm( n, r );
			if ( !b3ExperimentFinite( residual ) )
			{
				b3ExperimentSetStats( stats, iteration + 1, initialResidual, residual, normB );
				free( work );
				return b3_experimentLinearBreakdown;
			}
			if ( residual <= target )
			{
				b3ExperimentSetStats( stats, iteration + 1, initialResidual, residual, normB );
				free( work );
				return b3_experimentLinearConverged;
			}
			for ( int i = 0; i < n; ++i )
			{
				z[i] = inverseDiagonal != NULL ? inverseDiagonal[i] * r[i] : r[i];
				p[i] = z[i];
			}
			rz = b3ExperimentDot( n, r, z );
			if ( !b3ExperimentFinite( rz ) || rz <= 0.0 )
			{
				b3ExperimentSetStats( stats, iteration + 1, initialResidual, residual, normB );
				free( work );
				return b3_experimentLinearBreakdown;
			}
			continue;
		}

		for ( int i = 0; i < n; ++i )
		{
			z[i] = inverseDiagonal != NULL ? inverseDiagonal[i] * r[i] : r[i];
		}

		double nextRz = b3ExperimentDot( n, r, z );
		if ( !b3ExperimentFinite( nextRz ) || nextRz <= 0.0 )
		{
			b3ExperimentSetStats( stats, iteration + 1, initialResidual, residual, normB );
			free( work );
			return b3_experimentLinearBreakdown;
		}

		double beta = nextRz / rz;
		for ( int i = 0; i < n; ++i )
		{
			p[i] = (float)( (double)z[i] + beta * p[i] );
		}
		rz = nextRz;
	}

	// Return diagnostics for the actual residual, not only the recursively
	// updated CG residual, which may have accumulated round-off drift.
	apply( x, ap, context );
	for ( int i = 0; i < n; ++i )
	{
		if ( !b3ExperimentFinite( ap[i] ) )
		{
			b3ExperimentSetStats( stats, maxIterations, initialResidual, INFINITY, normB );
			free( work );
			return b3_experimentLinearBreakdown;
		}
		r[i] = b[i] - ap[i];
	}
	residual = b3ExperimentNorm( n, r );
	b3ExperimentSetStats( stats, maxIterations, initialResidual, residual, normB );
	if ( residual <= target )
	{
		free( work );
		return b3_experimentLinearConverged;
	}
	free( work );
	return b3_experimentLinearMaxIterations;
}

b3ExperimentLinearStatus b3ExperimentSolveLDLT( int n, const float* matrix, const float* b, float* x,
	double pivotTolerance, b3ExperimentLinearStats* stats )
{
	if ( stats != NULL )
	{
		memset( stats, 0, sizeof( *stats ) );
	}

	if ( n <= 0 || matrix == NULL || b == NULL || x == NULL || pivotTolerance < 0.0 ||
		 !b3ExperimentFinite( pivotTolerance ) || (size_t)n > SIZE_MAX / (size_t)n ||
		 (size_t)n * (size_t)n > SIZE_MAX / sizeof( double ) )
	{
		return b3_experimentLinearInvalidInput;
	}

	size_t count = (size_t)n * (size_t)n;
	double* factor = malloc( count * sizeof( double ) );
	double* diagonal = malloc( (size_t)n * sizeof( double ) );
	double* rhs = malloc( (size_t)n * sizeof( double ) );
	if ( factor == NULL || diagonal == NULL || rhs == NULL )
	{
		free( factor );
		free( diagonal );
		free( rhs );
		return b3_experimentLinearOutOfMemory;
	}

	double scale = 0.0;
	for ( int i = 0; i < n; ++i )
	{
		if ( !b3ExperimentFinite( b[i] ) )
		{
			free( factor ); free( diagonal ); free( rhs );
			return b3_experimentLinearInvalidInput;
		}
		rhs[i] = b[i];
		for ( int j = 0; j < n; ++j )
		{
			double aij = matrix[(size_t)i * n + j];
			double aji = matrix[(size_t)j * n + i];
			if ( !b3ExperimentFinite( aij ) || !b3ExperimentFinite( aji ) ||
				 fabs( aij - aji ) > 1.0e-5 * fmax( 1.0, fmax( fabs( aij ), fabs( aji ) ) ) )
			{
				free( factor ); free( diagonal ); free( rhs );
				return b3_experimentLinearInvalidInput;
			}
			factor[(size_t)i * n + j] = aij;
			scale = fmax( scale, fabs( aij ) );
		}
	}

	double pivotFloor = pivotTolerance * fmax( scale, DBL_MIN );
	for ( int k = 0; k < n; ++k )
	{
		double d = factor[(size_t)k * n + k];
		for ( int j = 0; j < k; ++j )
		{
			double lkj = factor[(size_t)k * n + j];
			d -= lkj * lkj * diagonal[j];
		}

		if ( !b3ExperimentFinite( d ) || d <= pivotFloor )
		{
			free( factor ); free( diagonal ); free( rhs );
			return b3_experimentLinearBreakdown;
		}
		diagonal[k] = d;

		for ( int i = k + 1; i < n; ++i )
		{
			double value = factor[(size_t)i * n + k];
			for ( int j = 0; j < k; ++j )
			{
				value -= factor[(size_t)i * n + j] * factor[(size_t)k * n + j] * diagonal[j];
			}
			factor[(size_t)i * n + k] = value / d;
		}
	}

	// Forward substitution: L*y=b.
	for ( int i = 0; i < n; ++i )
	{
		double value = rhs[i];
		for ( int j = 0; j < i; ++j )
		{
			value -= factor[(size_t)i * n + j] * rhs[j];
		}
		rhs[i] = value;
	}

	// Diagonal solve followed by backward substitution: L^T*x=D^-1*y.
	for ( int i = 0; i < n; ++i )
	{
		rhs[i] /= diagonal[i];
	}
	for ( int i = n - 1; i >= 0; --i )
	{
		double value = rhs[i];
		for ( int j = i + 1; j < n; ++j )
		{
			value -= factor[(size_t)j * n + i] * rhs[j];
		}
		rhs[i] = value;
		if ( !b3ExperimentFinite( value ) || fabs( value ) > FLT_MAX )
		{
			free( factor ); free( diagonal ); free( rhs );
			return b3_experimentLinearBreakdown;
		}
		x[i] = (float)value;
		if ( !b3ExperimentFinite( x[i] ) )
		{
			free( factor ); free( diagonal ); free( rhs );
			return b3_experimentLinearBreakdown;
		}
	}

	double rhsNormSquared = b3ExperimentDot( n, b, b );
	double relativeResidual = b3ExperimentDenseRelativeResidual( n, matrix, b, x );
	double finalResidual = relativeResidual * fmax( sqrt( rhsNormSquared ), 1.0 );
	if ( !b3ExperimentFinite( relativeResidual ) || !b3ExperimentFinite( finalResidual ) )
	{
		b3ExperimentSetStats( stats, 0, sqrt( rhsNormSquared ), INFINITY, sqrt( rhsNormSquared ) );
		free( factor ); free( diagonal ); free( rhs );
		return b3_experimentLinearBreakdown;
	}
	b3ExperimentSetStats( stats, 0, sqrt( rhsNormSquared ), finalResidual, sqrt( rhsNormSquared ) );
	if ( stats != NULL )
	{
		stats->factorizationSteps = n;
	}
	free( factor );
	free( diagonal );
	free( rhs );
	return b3_experimentLinearConverged;
}

double b3ExperimentDenseRelativeResidual( int n, const float* matrix, const float* b, const float* x )
{
	if ( n <= 0 || matrix == NULL || b == NULL || x == NULL )
	{
		return INFINITY;
	}

	double residualSquared = 0.0;
	double rhsSquared = 0.0;
	for ( int i = 0; i < n; ++i )
	{
		double value = -b[i];
		for ( int j = 0; j < n; ++j )
		{
			value += (double)matrix[(size_t)i * n + j] * x[j];
		}
		residualSquared += value * value;
		rhsSquared += (double)b[i] * b[i];
	}
	return sqrt( residualSquared ) / fmax( sqrt( rhsSquared ), 1.0 );
}
