// Focused checks for the experimental axial solver. Uses the public API only.
#include <box3d/box3d.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace
{
void Require( bool condition, const char* message )
{
	if ( !condition )
	{
		std::fprintf( stderr, "Axial solver check failed: %s\n", message );
		std::exit( 1 );
	}
}

b3WorldId CreateWorld( float gravity, int workers )
{
	b3WorldDef wd = b3DefaultWorldDef();
	wd.gravity.y = gravity;
	wd.workerCount = workers;
	wd.enableSleep = false;
	b3WorldId world = b3CreateWorld( &wd );
	b3BodyDef bd = b3DefaultBodyDef();
	bd.position = { 0, -1, 0 };
	b3BodyId floor = b3CreateBody( world, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	b3BoxHull hull = b3MakeBoxHull( 100, 1, 100 );
	b3CreateHullShape( floor, &sd, &hull.base );
	return world;
}

b3BodyId CreateBox( b3WorldId world, b3Pos position, float halfHeight, float density, float verticalSpeed = 0 )
{
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	bd.position = position;
	bd.linearVelocity.y = verticalSpeed;
	b3BodyId body = b3CreateBody( world, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.density = density;
	b3BoxHull hull = b3MakeBoxHull( 0.5f, halfHeight, 0.5f );
	b3CreateHullShape( body, &sd, &hull.base );
	return body;
}

void CheckMixedStack( int workers )
{
	b3WorldId world = CreateWorld( -10.0f, workers );
	std::vector<b3BodyId> bodies;
	std::vector<float> expected;
	float height = 0.0f;
	for ( int i = 0; i < 12; ++i )
	{
		float halfHeight = i % 2 == 0 ? 0.25f : 0.75f;
		for ( int column = 0; column < 8; ++column )
		{
			bodies.push_back( CreateBox( world, { float( 2 * column ), height + halfHeight + 2.0f + i * 0.5f, 0 },
				halfHeight, 100.0f * ( i + 1 ) ) );
			expected.push_back( height + halfHeight );
		}
		height += 2.0f * halfHeight;
	}
	for ( int frame = 0; frame < 1200; ++frame )
	{
		b3World_Step( world, 1.0f / 60, 4 );
	}
	for ( size_t i = 0; i < bodies.size(); ++i )
	{
		b3Pos p = b3Body_GetPosition( bodies[i] );
		b3Quat q = b3Body_GetRotation( bodies[i] );
		Require( std::abs( p.x - float( 2 * ( i % 8 ) ) ) < 1e-5 && std::abs( p.z ) < 1e-5,
			"mixed stack lateral drift" );
		Require( std::abs( p.y - expected[i] ) < 1e-4, "mixed stack final height" );
		Require( b3Length( q.v ) < 1e-5 && b3Length( b3Body_GetLinearVelocity( bodies[i] ) ) < 1e-4,
			"mixed stack tilt or residual velocity" );
	}

	// A lateral impulse must be simulated, not discarded by the axial path.
	b3BodyId top = bodies.back();
	b3Pos before = b3Body_GetPosition( top );
	b3Body_ApplyLinearImpulseToCenter( top, { b3Body_GetMass( top ), 0, 0 }, true );
	b3World_Step( world, 1.0f / 60, 4 );
	Require( b3Body_GetPosition( top ).x > before.x + 1e-4, "lateral impulse must leave the axial path" );
	b3DestroyWorld( world );
}

// An equilibrium impulse is a cached estimate of the support load, not
// momentum that should survive the removal of gravity. A sideways impulse
// deliberately prevents the next step from taking the exact axial path.
void CheckGravityUnload( float newGravity )
{
	b3WorldId world = CreateWorld( -10.0f, 1 );
	std::vector<b3BodyId> bodies;
	for ( int i = 0; i < 100; ++i )
	{
		bodies.push_back( CreateBox( world, { 0, 0.5f + i, 0 }, 0.5f, 1000.0f ) );
	}
	for ( int frame = 0; frame < 120; ++frame )
	{
		b3World_Step( world, 1.0f / 60, 4 );
	}
	b3World_SetGravity( world, { 0, newGravity, 0 } );
	b3BodyId top = bodies.back();
	b3Body_ApplyLinearImpulseToCenter( top, { 0.05f * b3Body_GetMass( top ), 0, 0 }, true );

	for ( int frame = 0; frame < 120; ++frame )
	{
		b3World_Step( world, 1.0f / 60, 4 );
		float expectedVY = newGravity * ( frame + 1 ) / 60.0f;
		for ( size_t i = 0; i < bodies.size(); ++i )
		{
			b3BodyId body = bodies[i];
			b3Vec3 v = b3Body_GetLinearVelocity( body );
			float expectedVX = i + 1 == bodies.size() ? 0.05f : 0.0f;
			Require( std::abs( v.x - expectedVX ) < 1e-4f && std::abs( v.z ) < 1e-4f,
				"unloaded stack must preserve horizontal momentum" );
			Require( std::abs( v.y - expectedVY ) < 2e-4f, "obsolete support impulse after gravity change" );
			Require( b3Length( b3Body_GetAngularVelocity( body ) ) < 1e-4f,
				"unloaded stack must not generate torque" );
		}
	}
	b3Pos p = b3Body_GetPosition( top );
	Require( std::abs( p.x - 0.1f ) < 1e-4f, "unloaded top box must move freely" );
	b3DestroyWorld( world );
}

// With no active axial bound, free integration must still obey the ordinary
// force and damping recurrence on every substep. Use disjoint columns to
// exercise multiple worker-owned scratch ranges as well.
void CheckDampedFreeMotion()
{
	b3WorldId world = CreateWorld( 0.0f, 4 );
	constexpr int bodyCount = 8;
	constexpr int subSteps = 4;
	constexpr float dt = 1.0f / 60;
	constexpr float h = dt / subSteps;
	b3BodyId ids[bodyCount];
	float velocities[bodyCount], forces[bodyCount], damping[bodyCount];
	double positions[bodyCount];
	for ( int i = 0; i < bodyCount; ++i )
	{
		velocities[i] = 0.5f + 0.1f * i;
		damping[i] = 0.25f + 0.2f * i;
		positions[i] = 10.0;
		ids[i] = CreateBox( world, { float( 2 * i ), 10.0f, 0 }, 0.5f, 100.0f * ( i + 1 ), velocities[i] );
		b3Body_SetLinearDamping( ids[i], damping[i] );
		forces[i] = b3Body_GetMass( ids[i] ) * ( 0.3f + 0.1f * i );
	}
	for ( int frame = 0; frame < 90; ++frame )
	{
		for ( int i = 0; i < bodyCount; ++i )
		{
			b3Body_ApplyForceToCenter( ids[i], { 0, forces[i], 0 }, true );
			float invMass = 1.0f / b3Body_GetMass( ids[i] );
			float delta = 0;
			for ( int sub = 0; sub < subSteps; ++sub )
			{
				velocities[i] = h * invMass * forces[i] + velocities[i] / ( 1 + h * damping[i] );
				delta += h * velocities[i];
			}
			positions[i] += delta;
		}
		b3World_Step( world, dt, subSteps );
		for ( int i = 0; i < bodyCount; ++i )
		{
			b3Vec3 v = b3Body_GetLinearVelocity( ids[i] );
			b3Pos p = b3Body_GetPosition( ids[i] );
			Require( std::abs( v.y - velocities[i] ) < 1e-5f && std::abs( p.y - positions[i] ) < 1e-5,
				"moving axial column must preserve force and damping integration" );
			Require( v.x == 0 && v.z == 0 && b3Length( b3Body_GetAngularVelocity( ids[i] ) ) == 0,
				"free axial integration must not generate lateral or angular velocity" );
		}
	}
	b3DestroyWorld( world );
}

// A push used to correct overlap must not survive the unbiased relaxation.
void CheckOverlapRelaxation()
{
	b3WorldId world = CreateWorld( 0.0f, 1 );
	b3BodyId box = CreateBox( world, { 0, 0.4995, 0 }, 0.5f, 1000.0f );
	const double initialY = b3Body_GetPosition( box ).y;
	b3World_Step( world, 1.0f / 60, 4 );
	Require( b3Body_GetPosition( box ).y > initialY, "overlap correction must move the box outwards" );
	Require( std::abs( b3Body_GetLinearVelocity( box ).y ) < 1e-6f,
		"overlap correction must not generate persistent upward velocity" );
	b3DestroyWorld( world );
}

void CheckInelasticMomentum()
{
	b3WorldId world = CreateWorld( 0.0f, 1 );
	b3BodyId a = CreateBox( world, { 0, 5, 0 }, 0.5f, 1000.0f, 3.0f );
	b3BodyId b = CreateBox( world, { 0, 7, 0 }, 0.5f, 2000.0f );
	for ( int frame = 0; frame < 60; ++frame )
	{
		b3World_Step( world, 1.0f / 60, 4 );
		float gap = float( b3Body_GetPosition( b ).y - b3Body_GetPosition( a ).y ) - 1.0f;
		Require( gap >= -1e-4f, "inelastic impact penetration" );
	}
	b3Vec3 va = b3Body_GetLinearVelocity( a ), vb = b3Body_GetLinearVelocity( b );
	// 1000 * 3 + 2000 * 0 = (1000 + 2000) * 1.
	Require( std::abs( va.y - 1.0f ) < 1e-4f && std::abs( vb.y - 1.0f ) < 1e-4f,
		"inelastic impact momentum conservation" );
	Require( b3Length( b3Body_GetAngularVelocity( a ) ) < 1e-5f &&
			b3Length( b3Body_GetAngularVelocity( b ) ) < 1e-5f,
		"centered impact must not generate angular velocity" );
	b3DestroyWorld( world );
}
}

int main()
{
	CheckMixedStack( 1 );
	CheckMixedStack( 4 );
	CheckInelasticMomentum();
	CheckOverlapRelaxation();
	CheckDampedFreeMotion();
	CheckGravityUnload( 0.0f );
	CheckGravityUnload( 10.0f );
	std::puts( "All experimental axial-stack checks passed." );
}
