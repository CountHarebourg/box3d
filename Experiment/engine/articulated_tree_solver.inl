// SPDX-License-Identifier: MIT
// Experimental coupled anchor solve. Included only by Experiment/engine/solver.c.
#include "linear_solver.h"
#include "articulated_tree_solver.h"

#include "body.h"
#include "island.h"
#include "joint.h"
#include "physics_world.h"
#include "solver_set.h"

#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if !defined( BOX3D_EXPERIMENTAL_JOINT_BACKEND_CG ) && !defined( BOX3D_EXPERIMENTAL_JOINT_BACKEND_LDLT )
#error Select an experimental articulated backend (CG or LDLT).
#endif

enum
{
	b3ExperimentTreeMaxJoints = 16,
	b3ExperimentTreeMaxBodies = b3ExperimentTreeMaxJoints + 1,
	b3ExperimentTreeMaxDofs = 7 * b3ExperimentTreeMaxJoints,
};

static b3ExperimentArticulatedStats b3ExperimentTreeStats;

static double b3ExperimentElapsedMicroseconds( clock_t start )
{
	clock_t end = clock();
	return start == (clock_t)-1 || end == (clock_t)-1 || end < start ? 0.0 :
		1.0e6 * ( (double)end - (double)start ) / CLOCKS_PER_SEC;
}

void b3ExperimentResetArticulatedStats( void )
{
	memset( &b3ExperimentTreeStats, 0, sizeof( b3ExperimentTreeStats ) );
}

b3ExperimentArticulatedStats b3ExperimentGetArticulatedStats( void )
{
	return b3ExperimentTreeStats;
}

typedef struct b3ExperimentTreeRow
{
	b3JointSim* sim;
	int index[2];
	int islandIndex[2];
	float inverseMass[2];
	b3Matrix3 inverseInertia[2];
	b3Vec3 anchor[2];
	b3Vec3 rhs;
	b3Vec3 separation;
	b3Vec3* accumulatedImpulse;
	int offset, dofs;
	b3Vec3 angularAxis[2];
	b3Vec2 angularRhs;
	b3Vec2* angularImpulse;
	b3Vec3 twistAxis;
	float twistAngle;
	float twistSpeed;
	int lowerOffset, upperOffset;
} b3ExperimentTreeRow;

typedef struct b3ExperimentDenseOperator
{
	int dimension;
	const float* matrix;
} b3ExperimentDenseOperator;

static bool b3ExperimentIsFinite( double value )
{
	return isfinite( value ) != 0;
}

static bool b3ExperimentIsFiniteVec3( b3Vec3 value )
{
	return b3ExperimentIsFinite( value.x ) && b3ExperimentIsFinite( value.y ) &&
		b3ExperimentIsFinite( value.z );
}

// Generalized scalar Jacobian response. Linear and angular directions
// are separate so pure angular constraint rows can use the same operator.
static float b3ExperimentJacobianResponse( b3Vec3 linearI, b3Vec3 angularI,
	b3Vec3 linearJ, b3Vec3 angularJ, float inverseMass, b3Matrix3 inverseInertia )
{
	return inverseMass * b3Dot( linearI, linearJ ) +
		b3Dot( angularI, b3MulMV( inverseInertia, angularJ ) );
}

static void b3ExperimentRowJacobian( const b3ExperimentTreeRow* row, int endpoint, int component, b3Vec3* linear, b3Vec3* angular )
{
	const b3Vec3 axes[3] = { b3Vec3_axisX, b3Vec3_axisY, b3Vec3_axisZ };
	*linear = component < 3 ? axes[component] : b3Vec3_zero;
	*angular = component < 3 ? b3Cross( row->anchor[endpoint], *linear ) : row->angularAxis[component - 3];
}

static bool b3ExperimentGatherTree( b3StepContext* context, const b3Island* island,
	b3ExperimentTreeRow* rows, int* rowCount, bool useBias )
{
	b3World* world = context->world;
	int bodyCount = island->bodies.count;
	int count = 0;
	int fixedCount = 0;
	int parents[b3ExperimentTreeMaxJoints + 1];

	// Contact impulses are not part of this matrix. Never apply this partial
	// joint solve to a contact-bearing island.
	if ( island->contacts.count != 0 || bodyCount < 2 ||
		 bodyCount > b3ExperimentTreeMaxJoints + 1 || island->joints.count < 1 ||
		 island->joints.count > b3ExperimentTreeMaxJoints )
	{
		return false;
	}

	for ( int i = 0; i < bodyCount; ++i )
	{
		parents[i] = i;
	}

	for ( int i = 0; i < island->joints.count; ++i )
	{
		int jointId = island->joints.data[i].jointId;
		b3Joint* joint = world->joints.data + jointId;
		if ( joint->type == b3_filterJoint )
		{
			continue;
		}
		if ( joint->type != b3_sphericalJoint && joint->type != b3_revoluteJoint )
		{
			return false;
		}
		if ( count == b3ExperimentTreeMaxJoints )
		{
			return false;
		}

		b3JointSim* sim = b3GetJointSim( world, joint );
		// Axial motors and springs have bounded/soft force semantics of their
		// own. Until they are represented in this coupled matrix, preserve
		// native behaviour by declining the whole island.
		if ( joint->type == b3_revoluteJoint &&
			 ( sim == NULL || sim->revoluteJoint.enableMotor || sim->revoluteJoint.enableSpring ) )
			return false;
		// Per-joint diagonal regularization supports distinct finite softness
		// settings. Keep reaction-threshold side effects on the native path.
		if ( sim == NULL || !b3ExperimentIsFinite( sim->constraintHertz ) || sim->constraintHertz <= 0.0f ||
			 !b3ExperimentIsFinite( sim->constraintDampingRatio ) || sim->constraintDampingRatio < 0.0f ||
			 sim->forceThreshold != FLT_MAX || sim->torqueThreshold != FLT_MAX )
		{
			return false;
		}

		b3ExperimentTreeRow* row = rows + count;
		row->sim = sim;
		row->dofs = 3;
		row->lowerOffset = -1;
		row->upperOffset = -1;
		row->angularImpulse = NULL;
		row->inverseMass[0] = sim->invMassA;
		row->inverseMass[1] = sim->invMassB;
		row->inverseInertia[0] = sim->invIA;
		row->inverseInertia[1] = sim->invIB;

		b3Vec3 frame[2];
		b3Vec3 deltaCenter;
		if ( joint->type == b3_sphericalJoint )
		{
			b3SphericalJoint* spherical = &sim->sphericalJoint;
			row->index[0] = spherical->indexA;
			row->index[1] = spherical->indexB;
			frame[0] = spherical->frameA.p;
			frame[1] = spherical->frameB.p;
			deltaCenter = spherical->deltaCenter;
			row->accumulatedImpulse = &spherical->linearImpulse;
		}
		else
		{
			b3RevoluteJoint* revolute = &sim->revoluteJoint;
			row->index[0] = revolute->indexA;
			row->index[1] = revolute->indexB;
			frame[0] = revolute->frameA.p;
			frame[1] = revolute->frameB.p;
			deltaCenter = revolute->deltaCenter;
			row->accumulatedImpulse = &revolute->linearImpulse;
		}

		const b3BodyState* state[2];
		int node[2];
		for ( int endpoint = 0; endpoint < 2; ++endpoint )
		{
			b3Body* body = world->bodies.data + joint->edges[endpoint].bodyId;
			if ( row->index[endpoint] == B3_NULL_INDEX )
			{
				if ( body->type != b3_staticBody || ++fixedCount > 1 )
				{
					return false;
				}
				state[endpoint] = &b3_identityBodyState;
				node[endpoint] = B3_NULL_INDEX;
			}
			else
			{
				if ( body->type != b3_dynamicBody || body->islandId != island->islandId ||
					 body->islandIndex < 0 || body->islandIndex >= bodyCount ||
					 !( row->inverseMass[endpoint] > 0.0f ) )
				{
					return false;
				}
				state[endpoint] = context->states + row->index[endpoint];
				node[endpoint] = body->islandIndex;
			}
			row->islandIndex[endpoint] = node[endpoint];
			row->anchor[endpoint] = b3RotateVector( state[endpoint]->deltaRotation, frame[endpoint] );
		}

		if ( node[0] != B3_NULL_INDEX && node[1] != B3_NULL_INDEX )
		{
			int rootA = node[0];
			int rootB = node[1];
			while ( parents[rootA] != rootA ) rootA = parents[rootA];
			while ( parents[rootB] != rootB ) rootB = parents[rootB];
			if ( rootA == rootB )
			{
				return false;
			}
			parents[rootA] = rootB;
		}

		b3Vec3 velocityA = b3Add( state[0]->linearVelocity, b3Cross( state[0]->angularVelocity, row->anchor[0] ) );
		b3Vec3 velocityB = b3Add( state[1]->linearVelocity, b3Cross( state[1]->angularVelocity, row->anchor[1] ) );
		row->rhs = b3Sub( velocityA, velocityB );
		row->separation = b3Add( b3Add( b3Sub( state[1]->deltaPosition, state[0]->deltaPosition ),
			b3Sub( row->anchor[1], row->anchor[0] ) ), deltaCenter );
		if ( useBias )
		{
			row->rhs = b3MulSub( row->rhs, sim->constraintSoftness.biasRate, row->separation );
		}
		if ( joint->type == b3_revoluteJoint && !sim->fixedRotation )
		{
			b3RevoluteJoint* r = &sim->revoluteJoint;
			b3Quat qa = b3MulQuat( state[0]->deltaRotation, r->frameA.q );
			b3Quat qb = b3MulQuat( state[1]->deltaRotation, r->frameB.q );
			if ( b3DotQuat( qa, qb ) < 0.0f ) qb = b3NegateQuat( qb );
			b3Quat q = b3InvMulQuat( qa, qb );
			row->angularAxis[0] = b3MulSV( 0.5f, b3RotateVector( qa, b3Add( b3MulSV( q.s, b3Vec3_axisX ), b3Cross( q.v, b3Vec3_axisX ) ) ) );
			row->angularAxis[1] = b3MulSV( 0.5f, b3RotateVector( qa, b3Add( b3MulSV( q.s, b3Vec3_axisY ), b3Cross( q.v, b3Vec3_axisY ) ) ) );
			row->twistAxis = r->rotationAxisZ;
			row->twistAngle = b3GetTwistAngle( q );
			row->twistSpeed = b3Dot( b3Sub( state[1]->angularVelocity, state[0]->angularVelocity ), row->twistAxis );
			b3Vec3 w = b3Sub( state[0]->angularVelocity, state[1]->angularVelocity );
			row->angularRhs = (b3Vec2){ b3Dot( w, row->angularAxis[0] ), b3Dot( w, row->angularAxis[1] ) };
			if ( useBias ) row->angularRhs = b3Sub2( row->angularRhs, b3MulSV2( sim->constraintSoftness.biasRate, (b3Vec2){ q.v.x, q.v.y } ) );
			row->angularImpulse = &r->perpImpulse;
			row->dofs = 5;
		}
		++count;
	}

	// A connected acyclic tree has exactly V-1 edges after accounting for
	// the optional fixed root. This excludes disconnected forests and loops.
	if ( count < 1 || count - fixedCount != bodyCount - 1 )
	{
		return false;
	}

	*rowCount = count;
	return true;
}

static void b3ExperimentApplyDense( const float* x, float* y, void* userContext )
{
	const b3ExperimentDenseOperator* op = userContext;
	int n = op->dimension;
	for ( int i = 0; i < n; ++i )
	{
		double sum = 0.0;
		const float* row = op->matrix + (size_t)i * n;
		for ( int j = 0; j < n; ++j )
		{
			sum += (double)row[j] * x[j];
		}
		y[i] = (float)sum;
	}
}

static bool b3ExperimentSolveTreeSystem( b3StepContext* context, int rowCount, b3ExperimentTreeRow* rows, bool useBias,
	float* solution, b3ExperimentLinearStats* outputStats, b3ExperimentLinearStatus* outputStatus,
	bool* residualRejected )
{
	if ( outputStatus != NULL ) *outputStatus = b3_experimentLinearInvalidInput;
	if ( residualRejected != NULL ) *residualRejected = false;
	int baseDimension = 0;
	for ( int i = 0; i < rowCount; ++i )
	{
		rows[i].offset = baseDimension;
		baseDimension += rows[i].dofs;
		rows[i].lowerOffset = -1;
		rows[i].upperOffset = -1;
	}
	int dimension = baseDimension;
	int limitCount = 0;
	for ( int i = 0; i < rowCount; ++i )
	{
		if ( rows[i].dofs == 5 && rows[i].sim->revoluteJoint.enableLimit )
		{
			b3RevoluteJoint* joint = &rows[i].sim->revoluteJoint;
			if ( !b3ExperimentIsFinite( joint->lowerAngle ) || !b3ExperimentIsFinite( joint->upperAngle ) ||
				 joint->lowerAngle >= joint->upperAngle ||
				 !b3ExperimentIsFinite( joint->lowerImpulse ) || joint->lowerImpulse < 0.0f ||
				 !b3ExperimentIsFinite( joint->upperImpulse ) || joint->upperImpulse < 0.0f ||
				 !b3ExperimentIsFiniteVec3( rows[i].twistAxis ) ||
				 !b3ExperimentIsFinite( rows[i].twistAngle ) || !b3ExperimentIsFinite( rows[i].twistSpeed ) )
				return false;
			rows[i].lowerOffset = dimension++;
			rows[i].upperOffset = dimension++;
			limitCount += 2;
		}
	}
	if ( dimension > b3ExperimentTreeMaxDofs ) return false;
	float matrix[b3ExperimentTreeMaxDofs * b3ExperimentTreeMaxDofs];
	float rhs[b3ExperimentTreeMaxDofs];
	float inverseDiagonal[b3ExperimentTreeMaxDofs];
	memset( matrix, 0, (size_t)dimension * dimension * sizeof( float ) );

	// Precompute endpoint adjacency once. Only constraints sharing a dynamic
	// body can contribute to the Delassus matrix.
	unsigned char shared[b3ExperimentTreeMaxJoints][b3ExperimentTreeMaxJoints] = { { 0 } };
	for ( int i = 0; i < rowCount; ++i )
	{
		for ( int j = 0; j < rowCount; ++j )
		{
			for ( int a = 0; a < 2; ++a )
			{
				for ( int b = 0; b < 2; ++b )
				{
					if ( rows[i].index[a] != B3_NULL_INDEX && rows[i].index[a] == rows[j].index[b] )
						shared[i][j] |= (unsigned char)( 1u << ( 2 * a + b ) );
				}
			}
		}
	}

	// Jacobians are invariant throughout this assembly pass.
	b3Vec3 linearJacobian[b3ExperimentTreeMaxJoints][2][5];
	b3Vec3 angularJacobian[b3ExperimentTreeMaxJoints][2][5];
	for ( int i = 0; i < rowCount; ++i )
	{
		for ( int endpoint = 0; endpoint < 2; ++endpoint )
		{
			for ( int component = 0; component < rows[i].dofs; ++component )
				b3ExperimentRowJacobian( rows + i, endpoint, component,
					&linearJacobian[i][endpoint][component], &angularJacobian[i][endpoint][component] );
		}
	}

	// Assemble the bilateral anchor and collinearity block.
	for ( int i = 0; i < rowCount; ++i )
	{
		for ( int j = 0; j < rowCount; ++j )
		{
			if ( shared[i][j] == 0 ) continue;
			for ( int endpointI = 0; endpointI < 2; ++endpointI )
			{
				for ( int endpointJ = 0; endpointJ < 2; ++endpointJ )
				{
					int bodyIdI = endpointI == 0 ? rows[i].sim->bodyIdA : rows[i].sim->bodyIdB;
					int bodyIdJ = endpointJ == 0 ? rows[j].sim->bodyIdA : rows[j].sim->bodyIdB;
					if ( bodyIdI != bodyIdJ || rows[i].index[endpointI] == B3_NULL_INDEX ||
						 rows[j].index[endpointJ] == B3_NULL_INDEX )
						continue;

					float sign = endpointI == endpointJ ? 1.0f : -1.0f;
					for ( int column = 0; column < rows[j].dofs; ++column )
					{
						b3Vec3 lj = linearJacobian[j][endpointJ][column];
						b3Vec3 aj = angularJacobian[j][endpointJ][column];
						b3Vec3 weightedAngular = b3MulMV( rows[i].inverseInertia[endpointI], aj );
						for ( int component = 0; component < rows[i].dofs; ++component )
						{
							b3Vec3 li = linearJacobian[i][endpointI][component];
							b3Vec3 ai = angularJacobian[i][endpointI][component];
							matrix[(size_t)( rows[i].offset + component ) * dimension + rows[j].offset + column] +=
								sign * ( rows[i].inverseMass[endpointI] * b3Dot( li, lj ) +
									b3Dot( ai, weightedAngular ) );
						}
					}
				}
			}
		}

		int o = rows[i].offset;
		rhs[o] = rows[i].rhs.x;
		rhs[o + 1] = rows[i].rhs.y;
		rhs[o + 2] = rows[i].rhs.z;
		if ( rows[i].dofs == 5 )
		{
			rhs[o + 3] = rows[i].angularRhs.x;
			rhs[o + 4] = rows[i].angularRhs.y;
		}
	}

	// Append lower/upper revolute limits as unilateral scalar rows in the
	// SAME Delassus matrix. Lower uses J=(-axis,+axis), upper uses the
	// opposite Jacobian. Their impulses are constrained to be nonnegative.
	for ( int i = 0; i < rowCount; ++i )
	{
		if ( rows[i].lowerOffset < 0 ) continue;
		b3ExperimentTreeRow* limitRow = rows + i;
		b3RevoluteJoint* joint = &limitRow->sim->revoluteJoint;
		b3Softness softness = limitRow->sim->constraintSoftness;
		if ( useBias && ( !b3ExperimentIsFinite( softness.massScale ) || softness.massScale <= 0.0f ||
			 !b3ExperimentIsFinite( softness.impulseScale ) || softness.impulseScale < 0.0f ) )
			return false;

		float lowerC = limitRow->twistAngle - joint->lowerAngle;
		float upperC = joint->upperAngle - limitRow->twistAngle;
		float lowerBias = lowerC > 0.0f ? lowerC * context->inv_h :
			( useBias ? softness.biasRate * lowerC : 0.0f );
		float upperBias = upperC > 0.0f ? upperC * context->inv_h :
			( useBias ? softness.biasRate * upperC : 0.0f );
		rhs[limitRow->lowerOffset] = -limitRow->twistSpeed - lowerBias;
		rhs[limitRow->upperOffset] = limitRow->twistSpeed - upperBias;

		for ( int endpointL = 0; endpointL < 2; ++endpointL )
		{
			int bodyIdL = endpointL == 0 ? limitRow->sim->bodyIdA : limitRow->sim->bodyIdB;
			if ( limitRow->index[endpointL] == B3_NULL_INDEX ) continue;
			float baseSignL = endpointL == 0 ? -1.0f : 1.0f;
			for ( int endpointB = 0; endpointB < 2; ++endpointB )
			{
				int bodyIdB = endpointB == 0 ? limitRow->sim->bodyIdA : limitRow->sim->bodyIdB;
				if ( bodyIdL != bodyIdB || limitRow->index[endpointL] == B3_NULL_INDEX ) continue;
				for ( int j = 0; j < rowCount; ++j )
				{
					if ( shared[i][j] == 0 ) continue;
					for ( int endpointJ = 0; endpointJ < 2; ++endpointJ )
					{
						int bodyIdJ = endpointJ == 0 ? rows[j].sim->bodyIdA : rows[j].sim->bodyIdB;
						if ( bodyIdL != bodyIdJ || rows[j].index[endpointJ] == B3_NULL_INDEX ) continue;
						float signJ = endpointJ == 0 ? -1.0f : 1.0f;
						for ( int component = 0; component < rows[j].dofs; ++component )
						{
							b3Vec3 linearJ = linearJacobian[j][endpointJ][component];
							b3Vec3 angularJ = angularJacobian[j][endpointJ][component];
							float value = baseSignL * signJ * b3ExperimentJacobianResponse(
								b3Vec3_zero, limitRow->twistAxis, linearJ, angularJ,
								limitRow->inverseMass[endpointL], limitRow->inverseInertia[endpointL] );
							int column = rows[j].offset + component;
							matrix[(size_t)limitRow->lowerOffset * dimension + column] += value;
							matrix[(size_t)column * dimension + limitRow->lowerOffset] += value;
							matrix[(size_t)limitRow->upperOffset * dimension + column] -= value;
							matrix[(size_t)column * dimension + limitRow->upperOffset] -= value;
						}
					}
				}
			}
		}

		for ( int j = i; j < rowCount; ++j )
		{
			if ( rows[j].lowerOffset < 0 ) continue;
			for ( int endpointI = 0; endpointI < 2; ++endpointI )
			{
				int bodyIdI = endpointI == 0 ? limitRow->sim->bodyIdA : limitRow->sim->bodyIdB;
				if ( limitRow->index[endpointI] == B3_NULL_INDEX ) continue;
				for ( int endpointJ = 0; endpointJ < 2; ++endpointJ )
				{
					int bodyIdJ = endpointJ == 0 ? rows[j].sim->bodyIdA : rows[j].sim->bodyIdB;
					if ( bodyIdI != bodyIdJ || rows[j].index[endpointJ] == B3_NULL_INDEX ) continue;
					float signI = endpointI == 0 ? -1.0f : 1.0f;
					float signJ = endpointJ == 0 ? -1.0f : 1.0f;
					float response = signI * signJ * b3ExperimentJacobianResponse(
						b3Vec3_zero, limitRow->twistAxis, b3Vec3_zero, rows[j].twistAxis,
						limitRow->inverseMass[endpointI], limitRow->inverseInertia[endpointI] );
					int pairsI[2] = { limitRow->lowerOffset, limitRow->upperOffset };
					int pairsJ[2] = { rows[j].lowerOffset, rows[j].upperOffset };
					for ( int a = 0; a < 2; ++a )
					{
						for ( int b = 0; b < 2; ++b )
						{
							int oi = pairsI[a], oj = pairsJ[b];
							if ( oj < oi ) continue;
							float signedResponse = ( a == b ? response : -response );
							matrix[(size_t)oi * dimension + oj] += signedResponse;
							if ( oi != oj ) matrix[(size_t)oj * dimension + oi] += signedResponse;
						}
					}
				}
			}
		}
	}

	// Native point constraints compute:
	// delta = -massScale * Kii^-1 * (cdot + bias) - impulseScale * oldImpulse.
	// For a coupled solve, retain each joint's diagonal Kii block and scale
	// only cross-joint coupling by massScale:
	// (massScale * K + impulseScale * blockdiag(Kii)) * delta =
	// massScale * rhs - impulseScale * blockdiag(Kii) * oldImpulse.
	// Dividing by massScale gives the normalized diagonal regularization below.
	// This preserves the native per-joint softness model without applying
	// cached impulses from other joints as damping terms.
	if ( useBias )
	{
		for ( int i = 0; i < rowCount; ++i )
		{
			b3Softness softness = rows[i].sim->constraintSoftness;
			if ( !b3ExperimentIsFinite( softness.massScale ) || softness.massScale <= 0.0f ||
				 !b3ExperimentIsFinite( softness.impulseScale ) || softness.impulseScale < 0.0f ||
				 rows[i].accumulatedImpulse == NULL ||
				 !b3ExperimentIsFiniteVec3( *rows[i].accumulatedImpulse ) )
			{
				return false;
			}
			float gamma = softness.impulseScale / softness.massScale;
			if ( !b3ExperimentIsFinite( gamma ) || gamma < 0.0f )
			{
				return false;
			}
			int o = rows[i].offset;
			float old[5] = { rows[i].accumulatedImpulse->x, rows[i].accumulatedImpulse->y, rows[i].accumulatedImpulse->z, 0.0f, 0.0f };
			if ( rows[i].dofs == 5 ) { old[3] = rows[i].angularImpulse->x; old[4] = rows[i].angularImpulse->y; }
			for ( int component = 0; component < rows[i].dofs; ++component )
			{
				double effect = 0.0;
				// Native softness uses separate point and collinearity blocks.
				int first = component < 3 ? 0 : 3;
				int last = component < 3 ? 3 : 5;
				for ( int column = first; column < last; ++column )
				{
					float* value = matrix + (size_t)( o + component ) * dimension + o + column;
					effect += (double)*value * old[column];
					*value *= 1.0f + gamma;
				}
				rhs[o + component] -= (float)( gamma * effect );
			}
		}
	}
	// Regularize the limit rows using the same native softness parameters.
	// Solve for each accumulated (total) limit impulse y=delta+old, so y>=0
	// exactly represents the native incremental lower bound delta>=-old.
	float oldLimits[b3ExperimentTreeMaxDofs] = { 0.0f };
	for ( int i = 0; i < rowCount; ++i )
	{
		if ( rows[i].lowerOffset < 0 ) continue;
		b3RevoluteJoint* joint = &rows[i].sim->revoluteJoint;
		float old[2] = { joint->lowerImpulse, joint->upperImpulse };
		// The two unilateral Jacobians are exact opposites. Remove any common
		// stale warm-start component without changing the net axial impulse.
		float commonImpulse = fminf( old[0], old[1] );
		old[0] -= commonImpulse;
		old[1] -= commonImpulse;
		int offsets[2] = { rows[i].lowerOffset, rows[i].upperOffset };
		b3Softness softness = rows[i].sim->constraintSoftness;
		float gamma = useBias ? softness.impulseScale / softness.massScale : 0.0f;
		if ( !b3ExperimentIsFinite( gamma ) || gamma < 0.0f ) return false;
		for ( int k = 0; k < 2; ++k )
		{
			int offset = offsets[k];
			float diagonal = matrix[(size_t)offset * dimension + offset];
			if ( !b3ExperimentIsFinite( old[k] ) || old[k] < 0.0f ||
				 !b3ExperimentIsFinite( diagonal ) || diagonal <= 0.0f )
				return false;
			oldLimits[offset] = old[k];
			rhs[offset] -= gamma * diagonal * old[k];
			matrix[(size_t)offset * dimension + offset] *= 1.0f + gamma;
		}
	}
	// Shift the incremental impulse variables by their cached lower bounds.
	// This transforms delta>=-old into totalImpulse>=0 while preserving every
	// bilateral/limit cross term in the same coupled objective.
	for ( int i = 0; limitCount > 0 && i < dimension; ++i )
	{
		double shift = 0.0;
		for ( int j = baseDimension; j < dimension; ++j )
			if ( oldLimits[j] != 0.0f ) shift += (double)matrix[(size_t)i * dimension + j] * oldLimits[j];
		rhs[i] += (float)shift;
		if ( !b3ExperimentIsFinite( rhs[i] ) ) return false;
	}

	// Assemble each symmetric pair from the average of the two independently
	// evaluated responses. Roundoff in float inertia products is amplified
	// by large mass ratios; compare against the diagonal energy scale.
	for ( int i = 0; i < dimension; ++i )
	{
		float diagonal = matrix[(size_t)i * dimension + i];
		if ( !b3ExperimentIsFinite( diagonal ) || diagonal <= 0.0f || !b3ExperimentIsFinite( rhs[i] ) )
			return false;
		inverseDiagonal[i] = 1.0f / diagonal;
		solution[i] = 0.0f;
		for ( int j = i + 1; j < dimension; ++j )
		{
			float aij = matrix[(size_t)i * dimension + j];
			float aji = matrix[(size_t)j * dimension + i];
			float dj = matrix[(size_t)j * dimension + j];
			// Structurally disconnected rows have no response to validate.
			if ( aij == 0.0f && aji == 0.0f ) continue;
			double scale = fmax( 1.0, sqrt( (double)diagonal * dj ) );
			if ( !b3ExperimentIsFinite( aij ) || !b3ExperimentIsFinite( aji ) ||
				 !b3ExperimentIsFinite( dj ) || dj <= 0.0f ||
				 fabs( (double)aij - aji ) > 1.0e-5 * scale )
				return false;
			if ( dimension != 3 * rowCount )
			{
				float average = (float)( 0.5 * ( (double)aij + aji ) );
				matrix[(size_t)i * dimension + j] = average;
				matrix[(size_t)j * dimension + i] = average;
			}
		}
	}

	// The hard relaxation pass can be nearly singular for heavy/light
	// articulated chains. Use a proximal penalty on the incremental mixed
	// correction, not on the accumulated warm-start impulse. This bounds
	// amplification of weak modes without changing the spherical path.
	if ( baseDimension != 3 * rowCount && !useBias )
	{
		for ( int i = 0; i < baseDimension; ++i )
		{
			matrix[(size_t)i * dimension + i] *= 1.02f;
		}
	}

	// Mixed linear/angular equations have very different units and diagonal
	// magnitudes. Equilibrate by congruence, preserving symmetry and the
	// physical solution. Retain the original system for acceptance checks.
	float scaledMatrix[b3ExperimentTreeMaxDofs * b3ExperimentTreeMaxDofs];
	float scaledRhs[b3ExperimentTreeMaxDofs];
	float scales[b3ExperimentTreeMaxDofs];
	bool mixed = baseDimension != 3 * rowCount;
	for ( int i = 0; i < dimension; ++i )
	{
		scales[i] = mixed ? 1.0f / sqrtf( matrix[(size_t)i * dimension + i] ) : 1.0f;
		scaledRhs[i] = scales[i] * rhs[i];
	}
	for ( int i = 0; mixed && i < dimension; ++i )
	{
		for ( int j = i; j < dimension; ++j )
		{
			double value = 0.5 * ( (double)matrix[(size_t)i * dimension + j] + matrix[(size_t)j * dimension + i] );
			float scaled = (float)( value * scales[i] * scales[j] );
			scaledMatrix[(size_t)i * dimension + j] = scaled;
			scaledMatrix[(size_t)j * dimension + i] = scaled;
		}
		inverseDiagonal[i] = 1.0f / scaledMatrix[(size_t)i * dimension + i];
	}
	b3ExperimentLinearStats stats = { 0 };
	b3ExperimentLinearStatus status;
	const float* solveMatrix = mixed ? scaledMatrix : matrix;
	const float* solveRhs = mixed ? scaledRhs : rhs;
	if ( !mixed )
	{
		for ( int i = 0; i < dimension; ++i ) inverseDiagonal[i] = 1.0f / matrix[(size_t)i * dimension + i];
	}
	double actualResidual = 0.0;
	clock_t backendStart = clock();
	if ( limitCount > 0 )
	{
		b3ExperimentBoundedStats boundedStats = { 0 };
		float initial[b3ExperimentTreeMaxDofs] = { 0.0f };
		bool hasWarmStart = false;
		for ( int i = baseDimension; i < dimension; ++i )
		{
			initial[i] = oldLimits[i] / scales[i];
			hasWarmStart = hasWarmStart || initial[i] > 0.0f;
		}
#if defined( BOX3D_EXPERIMENTAL_JOINT_BACKEND_CG )
		const b3ExperimentLinearBackend backend = b3_experimentBackendCG;
#else
		const b3ExperimentLinearBackend backend = b3_experimentBackendLDLT;
#endif
		status = b3ExperimentSolveBoundedSPDWarm( dimension, baseDimension, solveMatrix, solveRhs,
			solution, backend, 8 * limitCount + 32, &boundedStats, hasWarmStart ? initial : NULL );
		if ( hasWarmStart && status != b3_experimentLinearConverged )
		{
			b3ExperimentBoundedStats retry = { 0 };
			status = b3ExperimentSolveBoundedSPD( dimension, baseDimension, solveMatrix, solveRhs,
				solution, backend, 8 * limitCount + 32, &retry );
			retry.totalCGIterations += boundedStats.totalCGIterations;
			retry.totalLDLTFactorizationSteps += boundedStats.totalLDLTFactorizationSteps;
			retry.activeSetIterations += boundedStats.activeSetIterations;
			retry.linearSolveCount += boundedStats.linearSolveCount;
			retry.linearMaxIterationCount += boundedStats.linearMaxIterationCount;
			retry.maximumLinearResidual = fmax( retry.maximumLinearResidual, boundedStats.maximumLinearResidual );
			retry.maximumFailedLinearResidual = fmax( retry.maximumFailedLinearResidual, boundedStats.maximumFailedLinearResidual );
			boundedStats = retry;
		}
		stats.iterations = boundedStats.totalCGIterations;
		stats.factorizationSteps = boundedStats.totalLDLTFactorizationSteps;
		stats.activeSetIterations = boundedStats.activeSetIterations;
		stats.boundedSolveCount = 1;
		stats.maximumKKTViolation = boundedStats.maximumKKTViolation;
		stats.maximumInnerLinearResidual = boundedStats.maximumLinearResidual;
		stats.maximumFailedInnerLinearResidual = boundedStats.maximumFailedLinearResidual;
		stats.boundedLinearMaxIterationCount = boundedStats.linearMaxIterationCount;
		stats.finalResidual = boundedStats.maximumKKTViolation;
		double rhsNormSquared = 0.0;
		for ( int i = 0; i < dimension; ++i )
			rhsNormSquared += (double)solveRhs[i] * solveRhs[i];
		actualResidual = boundedStats.maximumKKTViolation / fmax( sqrt( rhsNormSquared ), 1.0 );
		stats.relativeResidual = actualResidual;
	}
	else
	{
#if defined( BOX3D_EXPERIMENTAL_JOINT_BACKEND_CG )
		b3ExperimentDenseOperator op = { dimension, solveMatrix };
		status = b3ExperimentSolveCG( dimension, b3ExperimentApplyDense, &op, solveRhs, solution,
			inverseDiagonal, ( mixed ? 8 : 4 ) * dimension, mixed ? 1.0e-5 : 1.0e-4, 1.0e-7, &stats );
#else
		status = b3ExperimentSolveLDLT( dimension, solveMatrix, solveRhs, solution, 1.0e-12, &stats );
#endif
	}
	b3ExperimentTreeStats.backendMicroseconds += b3ExperimentElapsedMicroseconds( backendStart );
	for ( int i = 0; i < dimension; ++i ) solution[i] *= scales[i];
	if ( outputStats != NULL ) *outputStats = stats;
	if ( outputStatus != NULL ) *outputStatus = status;
	if ( status != b3_experimentLinearConverged || !b3ExperimentIsFinite( stats.finalResidual ) )
		return false;

	// Bilateral systems require a small equation residual. Bounded systems
	// instead require the KKT residual: free-variable stationarity plus
	// nonnegative multipliers and nonnegative active-bound gradients.
	if ( limitCount == 0 )
	{
		actualResidual = b3ExperimentDenseRelativeResidual( dimension, matrix, rhs, solution );
		if ( !b3ExperimentIsFinite( actualResidual ) || actualResidual > 2.0e-4 )
		{
			stats.relativeResidual = actualResidual;
			if ( outputStats != NULL ) *outputStats = stats;
			if ( residualRejected != NULL ) *residualRejected = true;
			return false;
		}
		stats.relativeResidual = actualResidual;
		if ( outputStats != NULL ) *outputStats = stats;
	}
	else
	{
		// Independently check the physical impulses after undoing equilibration.
		// Measure gradients in equilibrated units, so linear and angular rows
		// remain comparable even when their effective masses differ greatly.
		double maxViolation = 0.0, normSquared = 0.0;
		for ( int i = 0; i < dimension; ++i )
		{
			double gradient = -rhs[i];
			for ( int j = 0; j < dimension; ++j )
				gradient += (double)matrix[(size_t)i * dimension + j] * solution[j];
			gradient *= scales[i];
			double impulse = (double)solution[i] / scales[i];
			double violation = fabs( gradient );
			if ( i >= baseDimension )
			{
				violation = impulse > 0.0 ? violation : fmax( 0.0, -gradient );
				violation = fmax( violation, fmax( 0.0, -impulse ) );
			}
			if ( !b3ExperimentIsFinite( gradient ) || !b3ExperimentIsFinite( impulse ) )
			{
				maxViolation = INFINITY;
				break;
			}
			maxViolation = fmax( maxViolation, violation );
			normSquared += (double)scaledRhs[i] * scaledRhs[i];
		}
		actualResidual = maxViolation / fmax( sqrt( normSquared ), 1.0 );
		stats.relativeResidual = actualResidual;
		stats.maximumKKTViolation = fmax( stats.maximumKKTViolation, maxViolation );
		if ( outputStats != NULL ) *outputStats = stats;
		if ( !b3ExperimentIsFinite( actualResidual ) || actualResidual > 2.0e-4 )
		{
			if ( residualRejected != NULL ) *residualRejected = true;
			return false;
		}
	}

	for ( int i = 0; i < dimension; ++i )
	{
		if ( !b3ExperimentIsFinite( solution[i] ) )
		{
			if ( outputStatus != NULL ) *outputStatus = b3_experimentLinearBreakdown;
			return false;
		}
	}
	return true;
}

static bool b3ExperimentCommitTreeSolution( int rowCount, int bodyCount, b3ExperimentTreeRow* rows,
	b3StepContext* context, const float* solution )
{
	b3Vec3 newLinearVelocity[b3ExperimentTreeMaxBodies];
	b3Vec3 newAngularVelocity[b3ExperimentTreeMaxBodies];
	b3Vec3 newAccumulatedImpulse[b3ExperimentTreeMaxJoints];
	b3Vec2 newAngularImpulse[b3ExperimentTreeMaxJoints];
	float newLowerImpulse[b3ExperimentTreeMaxJoints] = { 0.0f };
	float newUpperImpulse[b3ExperimentTreeMaxJoints] = { 0.0f };
	b3BodyState* bodyStates[b3ExperimentTreeMaxBodies] = { NULL };

	// Preflight every cache and body update first. A bad value must not leave
	// an island with only some of its coupled impulses applied.
	for ( int i = 0; i < rowCount; ++i )
	{
		if ( rows[i].accumulatedImpulse == NULL )
		{
			return false;
		}
		if ( rows[i].lowerOffset >= 0 )
		{
			float lower = solution[rows[i].lowerOffset];
			float upper = solution[rows[i].upperOffset];
			if ( !b3ExperimentIsFinite( lower ) || !b3ExperimentIsFinite( upper ) ||
				 lower < -1.0e-6f || upper < -1.0e-6f )
				return false;
			newLowerImpulse[i] = fmaxf( 0.0f, lower );
			newUpperImpulse[i] = fmaxf( 0.0f, upper );
		}
		int o = rows[i].offset;
		b3Vec3 impulse = { solution[o], solution[o + 1], solution[o + 2] };
		b3Vec3 torque = b3Vec3_zero;
		if ( rows[i].dofs == 5 )
		{
			b3Vec2 delta = { solution[o + 3], solution[o + 4] };
			newAngularImpulse[i] = b3Add2( *rows[i].angularImpulse, delta );
			if ( !b3ExperimentIsFinite( newAngularImpulse[i].x ) || !b3ExperimentIsFinite( newAngularImpulse[i].y ) ) return false;
			torque = b3Add( b3MulSV( delta.x, rows[i].angularAxis[0] ), b3MulSV( delta.y, rows[i].angularAxis[1] ) );
		}
		b3Vec3 oldImpulse = *rows[i].accumulatedImpulse;
		newAccumulatedImpulse[i] = b3Add( oldImpulse, impulse );
		if ( !b3ExperimentIsFiniteVec3( impulse ) || !b3ExperimentIsFiniteVec3( oldImpulse ) ||
			 !b3ExperimentIsFiniteVec3( newAccumulatedImpulse[i] ) )
		{
			return false;
		}

		for ( int endpoint = 0; endpoint < 2; ++endpoint )
		{
			int index = rows[i].index[endpoint];
			if ( index == B3_NULL_INDEX )
			{
				continue;
			}

			int node = rows[i].islandIndex[endpoint];
			if ( node < 0 || node >= bodyCount || node >= b3ExperimentTreeMaxBodies ||
				 !b3ExperimentIsFinite( rows[i].inverseMass[endpoint] ) ||
				 rows[i].inverseMass[endpoint] <= 0.0f )
			{
				return false;
			}

			b3BodyState* state = context->states + index;
			if ( bodyStates[node] == NULL )
			{
				bodyStates[node] = state;
				newLinearVelocity[node] = state->linearVelocity;
				newAngularVelocity[node] = state->angularVelocity;
			}
			else if ( bodyStates[node] != state )
			{
				return false;
			}

			// Accumulate in the same row/endpoint order as the original native
			// sequential impulse application, but only in local scratch state.
			b3Vec3 signedImpulse = endpoint == 0 ? b3Neg( impulse ) : impulse;
			newLinearVelocity[node] = b3MulAdd( newLinearVelocity[node],
				rows[i].inverseMass[endpoint], signedImpulse );
			b3Vec3 angularImpulse = b3MulMV( rows[i].inverseInertia[endpoint],
				b3Add( b3Cross( rows[i].anchor[endpoint], signedImpulse ), endpoint == 0 ? b3Neg( torque ) : torque ) );
			newAngularVelocity[node] = b3Add( newAngularVelocity[node], angularImpulse );
			if ( !b3ExperimentIsFiniteVec3( newLinearVelocity[node] ) ||
				 !b3ExperimentIsFiniteVec3( newAngularVelocity[node] ) )
			{
				return false;
			}
		}
	}

	for ( int node = 0; node < bodyCount; ++node )
	{
		if ( bodyStates[node] == NULL )
		{
			return false;
		}
	}

	// Apply the bounded lower/upper impulses as part of the same coupled
	// velocity update. These are total accumulated impulses; subtract the
	// warm-start cache to obtain the incremental body response.
	for ( int i = 0; i < rowCount; ++i )
	{
		if ( rows[i].lowerOffset < 0 ) continue;
		b3RevoluteJoint* joint = &rows[i].sim->revoluteJoint;
		float oldLower = joint->lowerImpulse;
		float oldUpper = joint->upperImpulse;
		float commonImpulse = fminf( oldLower, oldUpper );
		oldLower -= commonImpulse;
		oldUpper -= commonImpulse;
		float delta = ( newLowerImpulse[i] - oldLower ) - ( newUpperImpulse[i] - oldUpper );
		b3Vec3 gA = b3MulMV( rows[i].inverseInertia[0], rows[i].twistAxis );
		b3Vec3 gB = b3MulMV( rows[i].inverseInertia[1], rows[i].twistAxis );
		int a = rows[i].index[0] == B3_NULL_INDEX ? -1 : rows[i].islandIndex[0];
		int b = rows[i].index[1] == B3_NULL_INDEX ? -1 : rows[i].islandIndex[1];
		if ( a >= 0 ) newAngularVelocity[a] = b3MulSub( newAngularVelocity[a], delta, gA );
		if ( b >= 0 ) newAngularVelocity[b] = b3MulAdd( newAngularVelocity[b], delta, gB );
		if ( ( a >= 0 && !b3ExperimentIsFiniteVec3( newAngularVelocity[a] ) ) ||
			 ( b >= 0 && !b3ExperimentIsFiniteVec3( newAngularVelocity[b] ) ) )
			return false;
	}

	// All outputs are now known finite; commit the complete coupled update.
	for ( int i = 0; i < rowCount; ++i )
	{
		*rows[i].accumulatedImpulse = newAccumulatedImpulse[i];
		if ( rows[i].dofs == 5 )
		{
			*rows[i].angularImpulse = newAngularImpulse[i];
			rows[i].sim->revoluteJoint.perpAxisX = rows[i].angularAxis[0];
			rows[i].sim->revoluteJoint.perpAxisY = rows[i].angularAxis[1];
			if ( rows[i].lowerOffset >= 0 )
			{
				rows[i].sim->revoluteJoint.lowerImpulse = newLowerImpulse[i];
				rows[i].sim->revoluteJoint.upperImpulse = newUpperImpulse[i];
			}
		}
	}
	for ( int node = 0; node < bodyCount; ++node )
	{
		bodyStates[node]->linearVelocity = newLinearVelocity[node];
		bodyStates[node]->angularVelocity = newAngularVelocity[node];
	}
	return true;
}

// Keep fallback categories separate: convergence, residual rejection, and
// transactional commit failures require different corrective actions.
static void b3ExperimentSolveTreeIsland( b3StepContext* context, const b3Island* island, bool useBias )
{
	++b3ExperimentTreeStats.attemptedIslands;
	b3ExperimentTreeRow rows[b3ExperimentTreeMaxJoints];
	float solution[b3ExperimentTreeMaxDofs];
	int rowCount = 0;
	clock_t phaseStart = clock();
	bool gathered = b3ExperimentGatherTree( context, island, rows, &rowCount, useBias );
	b3ExperimentTreeStats.gatherMicroseconds += b3ExperimentElapsedMicroseconds( phaseStart );
	if ( !gathered )
	{
		++b3ExperimentTreeStats.gatherFallbackIslands;
		++b3ExperimentTreeStats.fallbackIslands;
		return;
	}
	++b3ExperimentTreeStats.eligibleIslands;
	b3ExperimentLinearStats linearStats = { 0 };
	b3ExperimentLinearStatus linearStatus = b3_experimentLinearInvalidInput;
	bool residualRejected = false;
	phaseStart = clock();
	bool linearSolved = b3ExperimentSolveTreeSystem( context, rowCount, rows, useBias, solution, &linearStats,
		&linearStatus, &residualRejected );
	b3ExperimentTreeStats.systemMicroseconds += b3ExperimentElapsedMicroseconds( phaseStart );
	b3ExperimentTreeStats.totalIterations += (unsigned long long)linearStats.iterations;
	b3ExperimentTreeStats.totalFactorizationSteps += (unsigned long long)linearStats.factorizationSteps;
	b3ExperimentTreeStats.totalActiveSetIterations += (unsigned long long)linearStats.activeSetIterations;
	b3ExperimentTreeStats.boundedSolveCount += (unsigned long long)linearStats.boundedSolveCount;
	b3ExperimentTreeStats.boundedLinearMaxIterationCount += (unsigned long long)linearStats.boundedLinearMaxIterationCount;
	if ( b3ExperimentIsFinite( linearStats.maximumInnerLinearResidual ) &&
		 linearStats.maximumInnerLinearResidual > b3ExperimentTreeStats.maximumInnerLinearResidual )
		b3ExperimentTreeStats.maximumInnerLinearResidual = linearStats.maximumInnerLinearResidual;
	if ( b3ExperimentIsFinite( linearStats.maximumFailedInnerLinearResidual ) &&
		 linearStats.maximumFailedInnerLinearResidual > b3ExperimentTreeStats.maximumFailedInnerLinearResidual )
		b3ExperimentTreeStats.maximumFailedInnerLinearResidual = linearStats.maximumFailedInnerLinearResidual;
	if ( b3ExperimentIsFinite( linearStats.maximumKKTViolation ) &&
		 linearStats.maximumKKTViolation > b3ExperimentTreeStats.maximumKKTViolation )
		b3ExperimentTreeStats.maximumKKTViolation = linearStats.maximumKKTViolation;
	if ( b3ExperimentIsFinite( linearStats.relativeResidual ) &&
		 linearStats.relativeResidual > b3ExperimentTreeStats.maximumRelativeResidual )
	{
		b3ExperimentTreeStats.maximumRelativeResidual = linearStats.relativeResidual;
	}
	if ( !linearSolved )
	{
		++b3ExperimentTreeStats.linearSolveFallbackIslands;
		if ( residualRejected )
		{
			++b3ExperimentTreeStats.linearResidualFallbackIslands;
		}
		else if ( linearStatus == b3_experimentLinearMaxIterations )
		{
			++b3ExperimentTreeStats.linearMaxIterationFallbackIslands;
		}
		else if ( linearStatus == b3_experimentLinearBreakdown )
		{
			++b3ExperimentTreeStats.linearBreakdownFallbackIslands;
		}
		else
		{
			++b3ExperimentTreeStats.linearInvalidFallbackIslands;
		}
		++b3ExperimentTreeStats.fallbackIslands;
		return;
	}

	phaseStart = clock();
	bool committed = b3ExperimentCommitTreeSolution( rowCount, island->bodies.count, rows, context, solution );
	b3ExperimentTreeStats.commitMicroseconds += b3ExperimentElapsedMicroseconds( phaseStart );
	if ( !committed )
	{
		++b3ExperimentTreeStats.commitFallbackIslands;
		++b3ExperimentTreeStats.fallbackIslands;
		return;
	}
	++b3ExperimentTreeStats.solvedIslands;
}

static void b3SolveExperimentArticulatedTrees( b3StepContext* context, bool useBias )
{
	b3World* world = context->world;
	// Island topology can be mutated by the split task; do not inspect it then.
	if ( world->splitIslandId != B3_NULL_INDEX )
	{
		return;
	}

	b3SolverSet* awake = b3GetSolverSet( world, b3_awakeSet );
	for ( int i = 0; i < awake->islandSims.count; ++i )
	{
		const b3Island* island = world->islands.data + awake->islandSims.data[i].islandId;
		b3ExperimentSolveTreeIsland( context, island, useBias );
	}
}
