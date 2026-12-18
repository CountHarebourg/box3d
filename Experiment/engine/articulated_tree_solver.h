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
	unsigned long long totalIterations;
	unsigned long long totalFactorizationSteps;
	double maximumRelativeResidual;
} b3ExperimentArticulatedStats;

void b3ExperimentResetArticulatedStats( void );
b3ExperimentArticulatedStats b3ExperimentGetArticulatedStats( void );

#ifdef __cplusplus
}
#endif
