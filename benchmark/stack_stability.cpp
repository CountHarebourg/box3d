// Headless tall-stack regression benchmark. Uses only the public API.
#include <box3d/box3d.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <vector>

namespace
{
struct Config
{
	int height = 50, grid = 1, workers = 1, steps = 1200, hz = 60, subSteps = 4, scene = 0;
	bool timing = false, sleep = false, profile = false;
};

struct Pose
{
	b3Pos position;
	b3Quat rotation;
	b3Vec3 velocity, angularVelocity;
};

b3Vec3 Axis( b3Quat q, int axis )
{
	const b3Vec3 axes[] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
	return b3RotateVector( q, axes[axis] );
}

// Independent SAT for unit cubes. Only original vertical neighbors are tested,
// so this is not a global maximum over all possible collision pairs.
double AdjacentOverlap( const Pose& a, const Pose& b )
{
	b3Vec3 d = b3SubPos( b.position, a.position );
	b3Vec3 aa[3], bb[3];
	for ( int i = 0; i < 3; ++i )
	{
		aa[i] = Axis( a.rotation, i );
		bb[i] = Axis( b.rotation, i );
	}
	double minimum = std::numeric_limits<double>::infinity();
	auto test = [&]( b3Vec3 n )
	{
		float length = b3Length( n );
		if ( length < 1e-5f )
		{
			return;
		}
		n = b3MulSV( 1.0f / length, n );
		double radius = 0;
		for ( int i = 0; i < 3; ++i )
		{
			radius += 0.5 * ( std::abs( b3Dot( aa[i], n ) ) + std::abs( b3Dot( bb[i], n ) ) );
		}
		minimum = std::min( minimum, radius - std::abs( b3Dot( d, n ) ) );
	};
	for ( int i = 0; i < 3; ++i )
	{
		test( aa[i] );
		test( bb[i] );
		for ( int j = 0; j < 3; ++j )
		{
			test( b3Cross( aa[i], bb[j] ) );
		}
	}
	return std::max( 0.0, minimum );
}

bool Finite( const Pose& p )
{
	for ( double v : { double( p.position.x ), double( p.position.y ), double( p.position.z ),
			double( p.rotation.v.x ), double( p.rotation.v.y ), double( p.rotation.v.z ), double( p.rotation.s ),
			double( p.velocity.x ), double( p.velocity.y ), double( p.velocity.z ),
			double( p.angularVelocity.x ), double( p.angularVelocity.y ), double( p.angularVelocity.z ) } )
	{
		if ( !std::isfinite( v ) )
		{
			return false;
		}
	}
	return true;
}

bool Parse( int argc, char** argv, Config& c )
{
	for ( int i = 1; i < argc; ++i )
	{
		const char* key = argv[i];
		if ( std::strcmp( key, "--timing" ) == 0 )
		{
			c.timing = true;
			continue;
		}
		if ( std::strcmp( key, "--profile" ) == 0 )
		{
			c.profile = true;
			continue;
		}
		if ( std::strcmp( key, "--sleep" ) == 0 )
		{
			c.sleep = true;
			continue;
		}
		int* target = nullptr;
		int lo = 1, hi = 100000;
		if ( std::strcmp( key, "--height" ) == 0 ) { target = &c.height; hi = 1000; }
		else if ( std::strcmp( key, "--grid" ) == 0 ) { target = &c.grid; hi = 32; }
		else if ( std::strcmp( key, "--workers" ) == 0 ) { target = &c.workers; hi = 16; }
		else if ( std::strcmp( key, "--steps" ) == 0 ) { target = &c.steps; }
		else if ( std::strcmp( key, "--hz" ) == 0 ) { target = &c.hz; hi = 1000; }
		else if ( std::strcmp( key, "--sub" ) == 0 ) { target = &c.subSteps; hi = 64; }
		else if ( std::strcmp( key, "--scene" ) == 0 ) { target = &c.scene; lo = 0; hi = 6; }
		if ( target == nullptr || ++i >= argc )
		{
			return false;
		}
		char* end = nullptr;
		long v = std::strtol( argv[i], &end, 10 );
		if ( end == argv[i] || *end != '\0' || v < lo || v > hi )
		{
			return false;
		}
		*target = int( v );
	}
	return c.height * c.grid * c.grid <= 100000;
}
}

int main( int argc, char** argv )
{
	Config c;
	if ( !Parse( argc, argv, c ) )
	{
		std::fprintf( stderr, "Usage: stack_stability [--height N] [--grid N] [--workers N] [--steps N] "
			"[--hz N] [--sub N] [--scene 0..6] [--timing] [--sleep] [--profile]\n" );
		return 2;
	}
	b3WorldDef wd = b3DefaultWorldDef();
	wd.workerCount = c.workers;
	wd.enableSleep = c.sleep;
	b3WorldId world = b3CreateWorld( &wd );
	b3BodyDef bd = b3DefaultBodyDef();
	bd.position = { 0, -1, 0 };
	b3BodyId ground = b3CreateBody( world, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	auto floorHull = b3MakeBoxHull( 100, 1, 100 );
	b3CreateHullShape( ground, &sd, &floorHull.base );
    // An extra static body deliberately rejects both experimental paths.
    // It is outside the region of motion and does not change the workload.
    if ( c.scene == 6 )
    {
        bd.position = { 0, -1000, 0 };
        b3BodyId extra = b3CreateBody( world, &bd );
        auto extraHull = b3MakeCubeHull( 0.5f );
        b3CreateHullShape( extra, &sd, &extraHull.base );
    }

	bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	auto cube = b3MakeCubeHull( 0.5f );
	const int columns = c.grid * c.grid;
	std::vector<b3BodyId> ids;
	std::vector<b3Pos> initial;
	for ( int i = 0; i < c.height; ++i )
	{
		for ( int j = 0; j < c.grid; ++j )
		{
			for ( int k = 0; k < c.grid; ++k )
			{
				float y = c.scene == 1 || c.scene >= 3 ? 0.5f + i : c.scene == 2 ? 2.5f + i : 2.5f + 2 * i;
				bd.position = { -8.0f + 2.0f * j, y, -8.0f + 2.0f * k };
				// A small alternating offset deliberately rejects the exact axial path.
				if ( ( c.scene == 5 || c.scene == 6 ) && i % 2 != 0 )
				{
					bd.position.x += 0.002f;
				}
				initial.push_back( bd.position );
				b3BodyId id = b3CreateBody( world, &bd );
				b3CreateHullShape( id, &sd, &cube.base );
				ids.push_back( id );
			}
		}
	}

	std::vector<Pose> poses( ids.size() );
	std::vector<double> times;
	times.reserve( c.steps );
	std::vector<b3ContactData> contacts;
	double finalDrift = 0, finalTilt = 0, finalSpeed = 0;
	double peakDrift = 0, peakTilt = 0, peakSAT = 0, peakReported = 0, peakFloor = 0;
	double peakUp = 0, lateSpeed = 0, lateUp = 0;
	int tipped = 0, escaped = 0, peakTipped = 0, peakEscaped = 0;

	// Separate opt-in diagnostic run; never collected by strict timing gates.
	double profileSum[2][6] = {};
	int profileCount[2] = {};
	for ( int frame = 0; frame < c.steps; ++frame )
	{
		if ( c.scene >= 3 && frame == 2 * c.hz )
		{
			if ( c.scene == 4 )
			{
				b3World_SetGravity( world, { 0, 0, 0 } );
			}
			b3BodyId top = ids[ids.size() - columns];
			b3Body_ApplyLinearImpulseToCenter( top, { 0.05f * b3Body_GetMass( top ), 0, 0 }, true );
		}
		auto begin = std::chrono::steady_clock::now();
		b3World_Step( world, 1.0f / c.hz, c.subSteps );
		auto end = std::chrono::steady_clock::now();
		times.push_back( std::chrono::duration<double, std::micro>( end - begin ).count() );

		if ( c.profile )
		{
			int half = frame < c.steps / 2 ? 0 : 1;
			b3Profile p = b3World_GetProfile( world );
			const float fields[] = { p.step, p.collide, p.solve, p.solverSetup, p.constraints, p.transforms };
			for ( int i = 0; i < 6; ++i ) { profileSum[half][i] += 1000.0 * fields[i]; }
			++profileCount[half];
		}

		if ( c.timing && frame + 1 != c.steps )
		{
			continue;
		}

		double drift = 0, tilt = 0, up = 0, speed = 0;
		tipped = escaped = 0;
		for ( size_t i = 0; i < ids.size(); ++i )
		{
			b3BodyId id = ids[i];
			Pose p{ b3Body_GetPosition( id ), b3Body_GetRotation( id ), b3Body_GetLinearVelocity( id ),
					b3Body_GetAngularVelocity( id ) };
			poses[i] = p;
			if ( !Finite( p ) )
			{
				std::fprintf( stderr, "Non-finite body state at frame %d, body %zu\n", frame, i );
				b3DestroyWorld( world );
				return 3;
			}

			drift = std::max( drift, std::hypot( double( p.position.x - initial[i].x ), double( p.position.z - initial[i].z ) ) );
			double angle = std::acos( std::clamp( double( Axis( p.rotation, 1 ).y ), -1.0, 1.0 ) ) * 180.0 / 3.141592653589793;
			tilt = std::max( tilt, angle );
			tipped += angle > 45.0;
			escaped += std::abs( p.position.x ) > 100.5 || std::abs( p.position.z ) > 100.5 || p.position.y < -0.5;
			up = std::max( up, double( p.velocity.y ) );
			speed = std::max( speed, double( b3Length( p.velocity ) ) );
			double verticalRadius = 0.5 * ( std::abs( Axis( p.rotation, 0 ).y ) + std::abs( Axis( p.rotation, 1 ).y ) +
				std::abs( Axis( p.rotation, 2 ).y ) );
			peakFloor = std::max( peakFloor, verticalRadius - p.position.y );
		}

		if ( !c.timing )
		{
			for ( size_t i = columns; i < ids.size(); ++i )
			{
				peakSAT = std::max( peakSAT, AdjacentOverlap( poses[i - columns], poses[i] ) );
			}
			for ( b3BodyId id : ids )
			{
				int capacity = b3Body_GetContactCapacity( id );
				if ( capacity == 0 ) { continue; }
				contacts.resize( capacity );
				int count = b3Body_GetContactData( id, contacts.data(), capacity );
				for ( int j = 0; j < count; ++j )
				{
					for ( int m = 0; m < contacts[j].manifoldCount; ++m )
					{
						const b3Manifold& manifold = contacts[j].manifolds[m];
						for ( int p = 0; p < manifold.pointCount; ++p )
						{
							peakReported = std::max( peakReported, -double( manifold.points[p].separation ) );
						}
					}
				}
			}
		}
		peakDrift = std::max( peakDrift, drift );
		peakTilt = std::max( peakTilt, tilt );
		peakUp = std::max( peakUp, up );
		peakTipped = std::max( peakTipped, tipped );
		peakEscaped = std::max( peakEscaped, escaped );
		if ( frame >= c.steps * 3 / 4 )
		{
			lateSpeed = std::max( lateSpeed, speed );
			lateUp = std::max( lateUp, up );
		}
		finalDrift = drift;
		finalTilt = tilt;
		finalSpeed = speed;
	}

	std::sort( times.begin(), times.end() );
	double mean = 0;
	for ( double t : times ) { mean += t; }
	mean /= times.size();
	std::printf( "{\"final_drift\":%.9g,\"final_tilt\":%.9g,\"final_speed\":%.9g,\"tipped\":%d,\"escaped\":%d,"
		"\"median_us\":%.9g,\"mean_us\":%.9g,\"p95_us\":%.9g",
		finalDrift, finalTilt, finalSpeed, tipped, escaped, times[times.size() / 2], mean, times[( times.size() * 95 - 1 ) / 100] );
	if ( !c.timing )
	{
		std::printf( ",\"peak_drift\":%.9g,\"peak_tilt\":%.9g,\"sat_adjacent\":%.9g,\"reported\":%.9g,"
			"\"floor\":%.9g,\"peak_up\":%.9g,\"late_speed\":%.9g,\"late_up\":%.9g,\"peak_tipped\":%d,\"peak_escaped\":%d",
			peakDrift, peakTilt, peakSAT, peakReported, peakFloor, peakUp, lateSpeed, lateUp, peakTipped, peakEscaped );
	}
	if ( c.profile )
	{
		const char* halves[] = { "first_half", "second_half" };
		const char* names[] = { "step", "collide", "solve", "solver_setup", "constraints", "transforms" };
		std::printf( ",\"profile_us\":{" );
		for ( int half = 0; half < 2; ++half )
		{
			std::printf( "%s\"%s\":{", half == 0 ? "" : ",", halves[half] );
			for ( int i = 0; i < 6; ++i )
			{
				double meanProfile = profileCount[half] ? profileSum[half][i] / profileCount[half] : 0;
				std::printf( "%s\"%s\":%.9g", i == 0 ? "" : ",", names[i], meanProfile );
			}
			std::printf( "}" );
		}
		std::printf( "}" );
	}
	std::puts( "}" );
	b3DestroyWorld( world );
	return 0;
}
