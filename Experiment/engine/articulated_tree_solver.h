// SPDX-License-Identifier: MIT
// Private instrumentation for the isolated articulated-joint experiment.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3ExperimentArticulatedStats
{
	unsigned long long attemptedIslands;
	unsigned long long eligibleIslands;
	unsigned long long solvedIslands;
	unsigned long long fallbackIslands;
	unsigned long long gatherFallbackIslands;
	unsigned long long linearSolveFallbackIslands;
	unsigned long long linearMaxIterationFallbackIslands;
	unsigned long long linearBreakdownFallbackIslands;
	unsigned long long linearResidualFallbackIslands;
	unsigned long long linearInvalidFallbackIslands;
	unsigned long long commitFallbackIslands;
	unsigned long long totalIterations;
	unsigned long long totalFactorizationSteps;
	unsigned long long totalActiveSetIterations;
	unsigned long long boundedSolveCount;
	unsigned long long boundedLinearMaxIterationCount;
	double gatherMicroseconds;
	double systemMicroseconds;
	double backendMicroseconds;
	double commitMicroseconds;
	double maximumRelativeResidual;
	double maximumInnerLinearResidual;
	double maximumFailedInnerLinearResidual;
	double maximumKKTViolation;
} b3ExperimentArticulatedStats;

void b3ExperimentResetArticulatedStats( void );
b3ExperimentArticulatedStats b3ExperimentGetArticulatedStats( void );

#ifdef __cplusplus
}
#endif
