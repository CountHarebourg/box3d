// SPDX-License-Identifier: MIT
// Experimental, standalone linear-system backends. Not part of the Box3D runtime.
#include "linear_solver.h"

#include <float.h>
#include <limits.h>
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

	double* factor = NULL;
	double* diagonal = malloc( (size_t)n * sizeof( double ) );
	double* rhs = malloc( (size_t)n * 2 * sizeof( double ) );
	if ( diagonal == NULL || rhs == NULL )
	{
		free( factor );
		free( diagonal );
		free( rhs );
		return b3_experimentLinearOutOfMemory;
	}

	double scale = 0.0;
	int bandwidth = 0;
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
			if ( aij != 0.0 && i - j > bandwidth ) bandwidth = i - j;
			scale = fmax( scale, fabs( aij ) );
		}
	}

	// Store only the lower band, with the diagonal at the last column.
	size_t stride = (size_t)bandwidth + 1;
	factor = malloc( (size_t)n * stride * sizeof( double ) );
	if ( factor == NULL )
	{
		free( diagonal ); free( rhs );
		return b3_experimentLinearOutOfMemory;
	}
	for ( int i = 0; i < n; ++i )
	{
		int first = i > bandwidth ? i - bandwidth : 0;
		for ( int j = first; j <= i; ++j )
			factor[(size_t)i * stride + bandwidth - ( i - j )] = matrix[(size_t)i * n + j];
	}

	double pivotFloor = pivotTolerance * fmax( scale, DBL_MIN );
	for ( int k = 0; k < n; ++k )
	{
		double* rowK = factor + (size_t)k * stride;
		double d = rowK[bandwidth];
		int first = k > bandwidth ? k - bandwidth : 0;
		int last = bandwidth < n - 1 - k ? k + bandwidth + 1 : n;
		for ( int j = first; j < k; ++j )
		{
			double lkj = rowK[bandwidth - ( k - j )];
			d -= lkj * lkj * diagonal[j];
		}

		if ( !b3ExperimentFinite( d ) || d <= pivotFloor )
		{
			free( factor ); free( diagonal ); free( rhs );
			return b3_experimentLinearBreakdown;
		}
		diagonal[k] = d;

		// Cache D[j]*L[k,j] once per pivot in contiguous scratch storage.
		double* weighted = rhs + n;
		for ( int j = first; j < k; ++j )
			weighted[j] = rowK[bandwidth - ( k - j )] * diagonal[j];

		for ( int i = k + 1; i < last; ++i )
		{
			double* rowI = factor + (size_t)i * stride;
			double value = rowI[bandwidth - ( i - k )];
			for ( int j = i > bandwidth ? i - bandwidth : 0; j < k; ++j )
			{
				value -= rowI[bandwidth - ( i - j )] * weighted[j];
			}
			rowI[bandwidth - ( i - k )] = value / d;
		}
	}

	// Forward substitution: L*y=b.
	for ( int i = 0; i < n; ++i )
	{
		double value = rhs[i];
		for ( int j = i > bandwidth ? i - bandwidth : 0; j < i; ++j )
		{
			value -= factor[(size_t)i * stride + bandwidth - ( i - j )] * rhs[j];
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
		for ( int j = i + 1; j < n && j - i <= bandwidth; ++j )
		{
			value -= factor[(size_t)j * stride + bandwidth - ( j - i )] * rhs[j];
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


typedef struct b3ExperimentDenseApplyContext
{
	int n;
	const float* matrix;
} b3ExperimentDenseApplyContext;

static void b3ExperimentApplyDenseMatrix( const float* x, float* y, void* context )
{
	const b3ExperimentDenseApplyContext* op = context;
	for ( int i = 0; i < op->n; ++i )
	{
		double sum = 0.0;
		const float* row = op->matrix + (size_t)i * op->n;
		for ( int j = 0; j < op->n; ++j )
			sum += (double)row[j] * x[j];
		y[i] = (float)sum;
	}
}

typedef struct b3ExperimentSparseApplyContext
{
	int n;
	const int* offsets;
	const int* columns;
	const float* values;
} b3ExperimentSparseApplyContext;

static void b3ExperimentApplySparseMatrix( const float* x, float* y, void* context )
{
	const b3ExperimentSparseApplyContext* op = context;
	for ( int i = 0; i < op->n; ++i )
	{
		double sum = 0.0;
		for ( int k = op->offsets[i]; k < op->offsets[i + 1]; ++k )
			sum += (double)op->values[k] * x[op->columns[k]];
		y[i] = (float)sum;
	}
}

typedef struct b3ExperimentProjectedContext
{
	const b3ExperimentSparseApplyContext* full;
	const int* freeIndices;
	const int* freeMap;
	int count;
} b3ExperimentProjectedContext;

static void b3ExperimentApplyProjectedMatrix( const float* x, float* y, void* opaque )
{
	const b3ExperimentProjectedContext* p = opaque;
	for ( int i = 0; i < p->count; ++i )
	{
		int row = p->freeIndices[i];
		double sum = 0.0;
		for ( int k = p->full->offsets[row]; k < p->full->offsets[row + 1]; ++k )
		{
			int j = p->freeMap[p->full->columns[k]];
			if ( j >= 0 ) sum += (double)p->full->values[k] * x[j];
		}
		y[i] = (float)sum;
	}
}

static b3ExperimentLinearStatus b3ExperimentSolveReducedSPD( int n, const float* matrix,
	const float* rhs, float* solution, b3ExperimentLinearBackend backend,
	b3ExperimentBoundedStats* stats )
{
	b3ExperimentLinearStats linearStats = { 0 };
	b3ExperimentLinearStatus status;
	if ( backend == b3_experimentBackendLDLT )
	{
		status = b3ExperimentSolveLDLT( n, matrix, rhs, solution, 1.0e-12, &linearStats );
		if ( stats != NULL ) stats->totalLDLTFactorizationSteps += linearStats.factorizationSteps;
	}
	else
	{
		float* inverseDiagonal = malloc( (size_t)n * sizeof( float ) );
		if ( inverseDiagonal == NULL ) return b3_experimentLinearOutOfMemory;
		for ( int i = 0; i < n; ++i )
		{
			float diagonal = matrix[(size_t)i * n + i];
			if ( !b3ExperimentFinite( diagonal ) || diagonal <= 0.0f )
			{
				free( inverseDiagonal );
				return b3_experimentLinearInvalidInput;
			}
			inverseDiagonal[i] = 1.0f / diagonal;
		}
		b3ExperimentDenseApplyContext context = { n, matrix };
		// Exact structural zeros need not participate in Krylov products.
		// Keep the dense path for small or substantially dense systems.
		size_t nonzeros = 0;
		size_t count = (size_t)n * n;
		for ( size_t k = 0; k < count; ++k )
			if ( matrix[k] != 0.0f ) ++nonzeros;
		int* offsets = NULL;
		int* columns = NULL;
		float* values = NULL;
		if ( n >= 16 && nonzeros <= count / 2 && nonzeros <= INT_MAX )
		{
			offsets = malloc( ( (size_t)n + 1 ) * sizeof( int ) );
			columns = malloc( nonzeros * sizeof( int ) );
			values = malloc( nonzeros * sizeof( float ) );
		}
		if ( offsets != NULL && columns != NULL && values != NULL )
		{
			int k = 0;
			for ( int i = 0; i < n; ++i )
			{
				offsets[i] = k;
				for ( int j = 0; j < n; ++j )
				{
					float value = matrix[(size_t)i * n + j];
					if ( value == 0.0f ) continue;
					columns[k] = j;
					values[k++] = value;
				}
			}
			offsets[n] = k;
			b3ExperimentSparseApplyContext sparse = { n, offsets, columns, values };
			status = b3ExperimentSolveCG( n, b3ExperimentApplySparseMatrix, &sparse, rhs, solution,
				inverseDiagonal, 16 * n, 2.0e-6, 2.0e-6, &linearStats );
		}
		else
		{
			status = b3ExperimentSolveCG( n, b3ExperimentApplyDenseMatrix, &context, rhs, solution,
				inverseDiagonal, 16 * n, 2.0e-6, 2.0e-6, &linearStats );
		}
		free( offsets ); free( columns ); free( values );
		free( inverseDiagonal );
		if ( stats != NULL ) stats->totalCGIterations += linearStats.iterations;
	}
	if ( stats != NULL )
	{
		++stats->linearSolveCount;
		if ( b3ExperimentFinite( linearStats.relativeResidual ) &&
			 linearStats.relativeResidual > stats->maximumLinearResidual )
			stats->maximumLinearResidual = linearStats.relativeResidual;
		if ( status == b3_experimentLinearMaxIterations )
		{
			++stats->linearMaxIterationCount;
			if ( b3ExperimentFinite( linearStats.relativeResidual ) &&
				 linearStats.relativeResidual > stats->maximumFailedLinearResidual )
				stats->maximumFailedLinearResidual = linearStats.relativeResidual;
		}
	}
	return status;
}

b3ExperimentLinearStatus b3ExperimentSolveBoundedSPDWarm( int n, int bilateralCount,
	const float* matrix, const float* b, float* x, b3ExperimentLinearBackend backend,
	int maxActiveSetIterations, b3ExperimentBoundedStats* stats, const float* initial )
{
	if ( stats != NULL ) memset( stats, 0, sizeof( *stats ) );
	if ( n <= 0 || bilateralCount < 0 || bilateralCount > n || matrix == NULL ||
		 b == NULL || x == NULL || maxActiveSetIterations <= 0 ||
		 ( backend != b3_experimentBackendCG && backend != b3_experimentBackendLDLT ) ||
		 (size_t)n > SIZE_MAX / (size_t)n ||
		 (size_t)n * (size_t)n > SIZE_MAX / sizeof( float ) )
		return b3_experimentLinearInvalidInput;

	size_t matrixCount = (size_t)n * n;
	float* reducedMatrix = NULL;
	float* reducedRhs = malloc( (size_t)n * sizeof( float ) );
	float* reducedSolution = malloc( (size_t)n * sizeof( float ) );
	float* candidate = malloc( (size_t)n * sizeof( float ) );
	float* gradient = malloc( (size_t)n * sizeof( float ) );
	int* freeIndices = malloc( (size_t)n * sizeof( int ) );
	unsigned char* active = calloc( (size_t)n, sizeof( unsigned char ) );
	if ( reducedRhs == NULL || reducedSolution == NULL ||
		 candidate == NULL || gradient == NULL || freeIndices == NULL || active == NULL )
	{
		free( reducedMatrix ); free( reducedRhs ); free( reducedSolution );
		free( candidate ); free( gradient ); free( freeIndices ); free( active );
		return b3_experimentLinearOutOfMemory;
	}

	int* offsets = NULL;
	int* columns = NULL;
	float* values = NULL;
	int* freeMap = NULL;
	float* preconditioner = NULL;
	bool projected = false;
	b3ExperimentSparseApplyContext full = { 0 };
	size_t nonzeros = 0;
	double matrixScale = 0.0, rhsNormSquared = 0.0;
	for ( int i = 0; i < n; ++i )
	{
		x[i] = initial != NULL && b3ExperimentFinite( initial[i] ) ? initial[i] : 0.0f;
		if ( i >= bilateralCount )
		{
			x[i] = fmaxf( 0.0f, x[i] );
			active[i] = x[i] == 0.0f;
		}
		if ( !b3ExperimentFinite( b[i] ) ) goto invalid_input;
		rhsNormSquared += (double)b[i] * b[i];
		for ( int j = 0; j < n; ++j )
		{
			double aij = matrix[(size_t)i * n + j];
			double aji = matrix[(size_t)j * n + i];
			if ( !b3ExperimentFinite( aij ) ||
				 fabs( aij - aji ) > 1.0e-5 * fmax( 1.0, fmax( fabs( aij ), fabs( aji ) ) ) )
				goto invalid_input;
			matrixScale = fmax( matrixScale, fabs( aij ) );
			if ( aij != 0.0 ) ++nonzeros;
		}
	}
	if ( matrixScale <= DBL_MIN ) goto invalid_input;
	for ( int i = 0; i < n; ++i )
	{
		if ( matrix[(size_t)i * n + i] <= 0.0f ) goto invalid_input;
	}
	if ( backend == b3_experimentBackendCG && n >= 16 && nonzeros <= matrixCount / 2 && nonzeros <= INT_MAX )
	{
		offsets = malloc( ( (size_t)n + 1 ) * sizeof( int ) );
		columns = malloc( nonzeros * sizeof( int ) );
		values = malloc( nonzeros * sizeof( float ) );
		freeMap = malloc( (size_t)n * sizeof( int ) );
		preconditioner = malloc( (size_t)n * sizeof( float ) );
		projected = offsets && columns && values && freeMap && preconditioner;
		if ( projected )
		{
			int k = 0;
			for ( int i = 0; i < n; ++i )
			{
				offsets[i] = k;
				for ( int j = 0; j < n; ++j )
				{
					float value = matrix[(size_t)i * n + j];
					if ( value == 0.0f ) continue;
					columns[k] = j;
					values[k++] = value;
				}
			}
			offsets[n] = k;
			full = (b3ExperimentSparseApplyContext){ n, offsets, columns, values };
		}
	}
	double rhsNorm = sqrt( rhsNormSquared );
	double kktTolerance = 2.0e-6 * fmax( 1.0, rhsNorm );
	int result = b3_experimentLinearMaxIterations;
	if ( !projected )
	{
		reducedMatrix = malloc( matrixCount * sizeof( float ) );
		if ( reducedMatrix == NULL )
		{
			result = b3_experimentLinearOutOfMemory;
			goto cleanup;
		}
	}

	// Primal active-set method. Start with all unilateral variables fixed at
	// zero; solve the bilateral subsystem, release violated bounds, and use a
	// feasible line search whenever a free unilateral variable wants to go
	// negative. This avoids the cycling common to naive clamp-and-resolve.
	for ( int iteration = 0; iteration < maxActiveSetIterations; ++iteration )
	{
		int freeCount = 0;
		for ( int i = 0; i < n; ++i )
			if ( !active[i] ) freeIndices[freeCount++] = i;

		if ( freeCount > 0 )
		{
			for ( int i = 0; i < freeCount; ++i )
			{
				int sourceI = freeIndices[i];
				reducedRhs[i] = b[sourceI];
				reducedSolution[i] = x[sourceI];
				for ( int j = 0; !projected && j < freeCount; ++j )
					reducedMatrix[(size_t)i * freeCount + j] =
						matrix[(size_t)sourceI * n + freeIndices[j]];
			}
			b3ExperimentLinearStatus solveStatus;
			if ( projected )
			{
				for ( int i = 0; i < n; ++i ) freeMap[i] = -1;
				for ( int i = 0; i < freeCount; ++i )
				{
					int row = freeIndices[i];
					freeMap[row] = i;
					preconditioner[i] = 1.0f / matrix[(size_t)row * n + row];
				}
				b3ExperimentProjectedContext p = { &full, freeIndices, freeMap, freeCount };
				b3ExperimentLinearStats ls = { 0 };
				solveStatus = b3ExperimentSolveCG( freeCount, b3ExperimentApplyProjectedMatrix, &p,
					reducedRhs, reducedSolution, preconditioner, 16 * freeCount, 2.0e-6, 2.0e-6, &ls );
				if ( stats )
				{
					++stats->linearSolveCount;
					stats->totalCGIterations += ls.iterations;
					if ( b3ExperimentFinite( ls.relativeResidual ) )
						stats->maximumLinearResidual = fmax( stats->maximumLinearResidual, ls.relativeResidual );
					if ( solveStatus == b3_experimentLinearMaxIterations )
					{
						++stats->linearMaxIterationCount;
						if ( b3ExperimentFinite( ls.relativeResidual ) )
							stats->maximumFailedLinearResidual = fmax( stats->maximumFailedLinearResidual, ls.relativeResidual );
					}
				}
			}
			else solveStatus = b3ExperimentSolveReducedSPD(
				freeCount, reducedMatrix, reducedRhs, reducedSolution, backend, stats );
			if ( solveStatus != b3_experimentLinearConverged )
			{
				result = solveStatus;
				goto cleanup;
			}
			for ( int i = 0; i < freeCount; ++i ) candidate[freeIndices[i]] = reducedSolution[i];
		}

		// Move toward the equality-constrained minimizer only as far as the
		// first unilateral bound permits. The hit variable joins the active set.
		double alpha = 1.0;
		int blockingIndex = -1;
		for ( int i = bilateralCount; i < n; ++i )
		{
			if ( active[i] || candidate[i] >= 0.0f ) continue;
			double denominator = (double)x[i] - candidate[i];
			double step = denominator > 0.0 ? (double)x[i] / denominator : 0.0;
			if ( blockingIndex < 0 || step < alpha )
			{
				alpha = fmax( 0.0, step );
				blockingIndex = i;
			}
		}
		if ( blockingIndex >= 0 )
		{
			for ( int i = 0; i < freeCount; ++i )
			{
				int index = freeIndices[i];
				double value = (double)x[index] + alpha * ( (double)candidate[index] - x[index] );
				// Roundoff at simultaneous blocking bounds must not lose feasibility.
				x[index] = (float)( index >= bilateralCount ? fmax( 0.0, value ) : value );
			}
			x[blockingIndex] = 0.0f;
			active[blockingIndex] = 1;
			if ( stats != NULL ) stats->activeSetIterations = iteration + 1;
			continue;
		}

		for ( int i = 0; i < freeCount; ++i ) x[freeIndices[i]] = candidate[freeIndices[i]];
		for ( int i = 0; i < n; ++i )
		{
			double value = -b[i];
			if ( projected )
			{
				for ( int k = offsets[i]; k < offsets[i + 1]; ++k )
					value += (double)values[k] * x[columns[k]];
			}
			else
			{
				for ( int j = 0; j < n; ++j ) value += (double)matrix[(size_t)i * n + j] * x[j];
			}
			if ( !b3ExperimentFinite( value ) || fabs( value ) > FLT_MAX ) goto invalid_input;
			gradient[i] = (float)value;
		}

		int releaseIndex = -1;
		double worstDualViolation = -kktTolerance;
		for ( int i = bilateralCount; i < n; ++i )
		{
			if ( active[i] && gradient[i] < worstDualViolation )
			{
				worstDualViolation = gradient[i];
				releaseIndex = i;
			}
		}
		if ( releaseIndex >= 0 )
		{
			active[releaseIndex] = 0;
			if ( stats != NULL ) stats->activeSetIterations = iteration + 1;
			continue;
		}

		double maxViolation = 0.0;
		for ( int i = 0; i < n; ++i )
		{
			double violation = fabs( gradient[i] );
			if ( i >= bilateralCount )
			{
				if ( active[i] ) violation = fmax( 0.0, -gradient[i] );
				else violation = fmax( violation, fmax( 0.0, -x[i] ) );
			}
			maxViolation = fmax( maxViolation, violation );
		}
		if ( stats != NULL )
		{
			stats->activeSetIterations = iteration + 1;
			stats->maximumKKTViolation = maxViolation;
		}
		if ( maxViolation <= kktTolerance )
		{
			result = b3_experimentLinearConverged;
			goto cleanup;
		}
	}

	result = b3_experimentLinearMaxIterations;
	goto cleanup;

invalid_input:
	result = b3_experimentLinearInvalidInput;
cleanup:
	free( offsets ); free( columns ); free( values ); free( freeMap ); free( preconditioner );
	free( reducedMatrix ); free( reducedRhs ); free( reducedSolution );
	free( candidate ); free( gradient ); free( freeIndices ); free( active );
	return (b3ExperimentLinearStatus)result;
}

b3ExperimentLinearStatus b3ExperimentSolveBoundedSPD( int n, int bilateralCount,
	const float* matrix, const float* b, float* x, b3ExperimentLinearBackend backend,
	int maxActiveSetIterations, b3ExperimentBoundedStats* stats )
{
	return b3ExperimentSolveBoundedSPDWarm( n, bilateralCount, matrix, b, x, backend,
		maxActiveSetIterations, stats, NULL );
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
