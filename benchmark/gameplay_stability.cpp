// SPDX-License-Identifier: MIT
// Public API gameplay holdouts. Times only World_Step, and all accuracy
// observations are outside the timed region. No solver-specific API.
#include <box3d/box3d.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace
{
struct Link
{
    b3BodyId a, b;
    b3Vec3 pa, pb;
};
struct Scene
{
    b3WorldId world;
    b3BodyId floor;
    std::vector<b3BodyId> bodies, stack;
    std::vector<b3Pos> initial;
    std::vector<Link> links;
    Scene( int workers )
    {
        b3WorldDef wd = b3DefaultWorldDef();
        wd.enableSleep = false;
        wd.workerCount = workers;
        world = b3CreateWorld( &wd );
        b3BodyDef bd = b3DefaultBodyDef();
        bd.position = { 0, -1, 0 };
        floor = b3CreateBody( world, &bd );
        auto hull = b3MakeBoxHull( 100, 1, 100 );
        b3ShapeDef sd = b3DefaultShapeDef();
        b3CreateHullShape( floor, &sd, &hull.base );
    }
    ~Scene() { b3DestroyWorld( world ); }

    b3BodyId Box( b3Pos p, b3Vec3 half, float density, bool tracked )
    {
        b3BodyDef bd = b3DefaultBodyDef();
        bd.type = b3_dynamicBody;
        bd.position = p;
        auto body = b3CreateBody( world, &bd );
        auto hull = b3MakeBoxHull( half.x, half.y, half.z );
        b3ShapeDef sd = b3DefaultShapeDef();
        sd.density = density;
        b3CreateHullShape( body, &sd, &hull.base );
        bodies.push_back( body );
        if ( tracked ) { stack.push_back( body ); initial.push_back( p ); }
        return body;
    }
    b3BodyId Capsule( b3Pos p, float density )
    {
        b3BodyDef bd = b3DefaultBodyDef();
        bd.type = b3_dynamicBody;
        bd.position = p;
        auto body = b3CreateBody( world, &bd );
        b3ShapeDef sd = b3DefaultShapeDef();
        sd.density = density;
        b3Capsule capsule = { { 0, -0.25f, 0 }, { 0, 0.25f, 0 }, 0.2f };
        b3CreateCapsuleShape( body, &sd, &capsule );
        bodies.push_back( body );
        return body;
    }
    void Joint( b3BodyId a, b3BodyId b, b3Vec3 pa, b3Vec3 pb )
    {
        b3SphericalJointDef jd = b3DefaultSphericalJointDef();
        jd.base.bodyIdA = a;
        jd.base.bodyIdB = b;
        jd.base.localFrameA.p = pa;
        jd.base.localFrameB.p = pb;
        jd.enableConeLimit = true;
        jd.coneAngle = 0.7f;
        jd.enableTwistLimit = true;
        jd.lowerTwistAngle = -0.5f;
        jd.upperTwistAngle = 0.5f;
        b3CreateSphericalJoint( world, &jd );
        links.push_back( { a, b, pa, pb } );
    }
    void Column( bool irregular, bool massRatio, bool falling, float x = 0 )
    {
        float y = falling ? 2.0f : 0.0f;
        for ( int i = 0; i < 50; ++i )
        {
            float hh = irregular && i % 2 ? 0.25f : 0.5f;
            float hw = irregular && i % 3 ? 0.625f : 0.5f;
            // Binary-exact dimensions and offsets avoid accidental initial
            // overlaps. 100:1 density contrast stresses load propagation.
            auto p = b3Pos{ x + ( irregular && i % 2 ? 0.015625f : 0.0f ), y + hh, 0 };
            Box( p, { hw, hh, hw }, massRatio && i % 2 ? 100.0f : 1.0f, true );
            y += 2 * hh + ( falling ? 0.5f : 0.0f );
        }
    }
    void ArticulatedChain( float x )
    {
        // Capsule links with 100:1 density contrast. Suspended from the
        // existing floor body (static), so the stack is a separate island.
        b3BodyId parent = floor;
        for ( int i = 0; i < 9; ++i )
        {
            auto body = Capsule( { x, 12.0f - i, 0 }, i == 8 ? 100.0f : 1.0f );
            Joint( parent, body, i == 0 ? b3Vec3{ x, 13.5f, 0 } : b3Vec3{ 0, -0.5f, 0 }, { 0, 0.5f, 0 } );
            parent = body;
        }
    }
};

bool Finite( b3BodyId body )
{
    auto p = b3Body_GetPosition( body );
    auto q = b3Body_GetRotation( body );
    auto v = b3Body_GetLinearVelocity( body );
    auto w = b3Body_GetAngularVelocity( body );
    for ( double x : { double( p.x ), double( p.y ), double( p.z ), double( q.s ),
        double( q.v.x ), double( q.v.y ), double( q.v.z ), double( v.x ), double( v.y ),
        double( v.z ), double( w.x ), double( w.y ), double( w.z ) } )
        if ( !std::isfinite( x ) ) return false;
    return true;
}
}

int main( int argc, char** argv )
{
    // 0: mass-ratio falling; 1: irregular box stack; 2: mixed
    // shape + independent joint chain; 3: joint touching support chain;
    // 4: bullet vs thin wall; 5: articulated chain alone.
    if ( argc < 2 || argc > 5 ) return 2;
    auto parse = []( const char* arg, int lo, int hi )
    {
        char* end = nullptr;
        long value = std::strtol( arg, &end, 10 );
        return end != arg && *end == '\0' && value >= lo && value <= hi ? int( value ) : -1;
    };
    int kind = parse( argv[1], 0, 5 );
    int workers = argc > 2 ? parse( argv[2], 1, 16 ) : 1;
    int steps = argc > 3 ? parse( argv[3], 1, 100000 ) : 600;
    bool timing = argc > 4 && std::strcmp( argv[4], "--timing" ) == 0;
    if ( kind < 0 || kind > 5 || workers < 1 || workers > 16 || steps < 1 || steps > 100000 ||
        ( argc > 4 && !timing ) ) return 2;

    Scene s( workers );
    b3BodyId bullet = {};
    if ( kind == 0 ) s.Column( false, true, true );
    if ( kind == 1 ) s.Column( true, true, false );
    if ( kind == 2 || kind == 3 )
    {
        s.Column( false, false, false );
        s.ArticulatedChain( 15 );
        s.Capsule( { -15, 3, 0 }, 1 );
        if ( kind == 3 )
        {
            // A real joint to a stack member must prevent its specialized
            // chain from bypassing the joint solver.
            s.Joint( s.floor, s.stack.front(), { s.initial.front().x, s.initial.front().y + 1, 0 }, { 0, 0, 0 } );
        }
    }
    if ( kind == 5 ) s.ArticulatedChain( 15 );
    if ( kind == 4 )
    {
        b3BodyDef bd = b3DefaultBodyDef();
        bd.position = { 0, 2, 0 };
        auto wall = b3CreateBody( s.world, &bd );
        auto hull = b3MakeBoxHull( 0.03f, 2, 2 );
        auto sd = b3DefaultShapeDef();
        b3CreateHullShape( wall, &sd, &hull.base );
        bd.type = b3_dynamicBody;
        bd.position = { -3, 2, 0 };
        bd.gravityScale = 0;
        bd.isBullet = true;
        bd.linearVelocity = { 400, 0, 0 };
        bullet = b3CreateBody( s.world, &bd );
        b3Sphere sphere = { { 0, 0, 0 }, 0.1f };
        b3CreateSphereShape( bullet, &sd, &sphere );
        s.bodies.push_back( bullet );
    }

    double peakStretch = 0, finalStretch = 0, peakDrift = 0, finalDrift = 0, peakUp = 0, finalTilt = 0;
    double bulletMaxX = -3;
    int tipped = 0, escaped = 0, peakTipped = 0, peakEscaped = 0;
    std::vector<double> times;
    times.reserve( steps );
    for ( int frame = 0; frame < steps; ++frame )
    {
        if ( frame == 120 && !s.links.empty() )
        {
            auto body = kind == 3 ? s.stack.back() : s.links.back().b;
            b3Body_ApplyLinearImpulseToCenter( body, { 10 * b3Body_GetMass( body ), 0, 0 }, true );
        }
        auto start = std::chrono::steady_clock::now();
        b3World_Step( s.world, 1.0f / 60, 4 );
        auto end = std::chrono::steady_clock::now();
        times.push_back( std::chrono::duration<double, std::micro>( end - start ).count() );
        if ( timing && frame + 1 != steps ) continue;
        for ( auto body : s.bodies )
            if ( !Finite( body ) ) { std::fprintf( stderr, "Non-finite body at frame %d\n", frame ); return 3; }
        finalStretch = finalDrift = finalTilt = 0;
        tipped = escaped = 0;
        for ( const auto& link : s.links )
        {
            auto a = b3Body_GetWorldPoint( link.a, link.pa );
            auto b = b3Body_GetWorldPoint( link.b, link.pb );
            finalStretch = std::max( finalStretch, double( b3Length( b3SubPos( a, b ) ) ) );
        }
        for ( size_t i = 0; i < s.stack.size(); ++i )
        {
            auto p = b3Body_GetPosition( s.stack[i] );
            auto v = b3Body_GetLinearVelocity( s.stack[i] );
            auto up = b3RotateVector( b3Body_GetRotation( s.stack[i] ), { 0, 1, 0 } );
            finalDrift = std::max( finalDrift, std::hypot( double( p.x - s.initial[i].x ), double( p.z - s.initial[i].z ) ) );
            finalTilt = std::max( finalTilt, std::acos( std::clamp( double( up.y ), -1.0, 1.0 ) ) * 180 / 3.141592653589793 );
            peakUp = std::max( peakUp, double( v.y ) );
            tipped += up.y < 0.70710678f;
            escaped += p.y < -0.5 || std::abs( p.x ) > 100 || std::abs( p.z ) > 100;
        }
        if ( kind == 4 ) bulletMaxX = std::max( bulletMaxX, double( b3Body_GetPosition( bullet ).x ) );
        peakStretch = std::max( peakStretch, finalStretch );
        peakDrift = std::max( peakDrift, finalDrift );
        peakTipped = std::max( peakTipped, tipped );
        peakEscaped = std::max( peakEscaped, escaped );
    }
    double sum = 0;
    for ( double t : times ) sum += t;
    std::sort( times.begin(), times.end() );
    std::printf( "{\"scene\":%d,\"workers\":%d,\"peak_stretch\":%.9g,\"final_stretch\":%.9g,"
        "\"peak_drift\":%.9g,\"final_drift\":%.9g,\"final_tilt\":%.9g,\"peak_up\":%.9g,"
        "\"tipped\":%d,\"escaped\":%d,\"peak_tipped\":%d,\"peak_escaped\":%d,\"bullet_max_x\":%.9g,"
        "\"median_us\":%.9g,\"mean_us\":%.9g,\"p95_us\":%.9g}\n",
        kind, workers, peakStretch, finalStretch, peakDrift, finalDrift, finalTilt, peakUp,
        tipped, escaped, peakTipped, peakEscaped, bulletMaxX, times[times.size()/2], sum / times.size(), times[(times.size()-1)*95/100] );
}
