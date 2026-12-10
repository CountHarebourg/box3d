// Differential state fingerprints. Compare builds using the same compiler,
// floating-point flags and target architecture.
#include <box3d/box3d.h>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <vector>

static uint64_t hash = 1469598103934665603ull;

template<class T> static void Add( T value )
{
    const auto* bytes = reinterpret_cast<const unsigned char*>( &value );
    for ( std::size_t i = 0; i < sizeof( value ); ++i )
    {
        hash ^= bytes[i];
        hash *= 1099511628211ull;
    }
}

static void AddVector( b3Vec3 v )
{
    Add( v.x );
    Add( v.y );
    Add( v.z );
}

static void Scene( int workers, bool options )
{
    b3WorldDef wd = b3DefaultWorldDef();
    wd.workerCount = workers;
    wd.enableSleep = false;
    b3WorldId world = b3CreateWorld( &wd );

    std::vector<b3BodyId> bodies;
    std::vector<b3JointId> joints;
    b3ShapeDef sd = b3DefaultShapeDef();
    sd.filter.categoryBits = 2;
    sd.filter.maskBits = ~2u;
    b3Sphere sphere = { { 0, 0, 0 }, 0.4f };
    constexpr int n = 12;
    for ( int k = 0; k < n; ++k )
    {
        for ( int i = 0; i < n; ++i )
        {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = i == 0 ? b3_staticBody : b3_dynamicBody;
            bd.position = { float( k ), -float( i ), 0 };
            bd.linearDamping = options ? 0.1f : 0.0f;
            bd.angularDamping = options ? 0.2f : 0.0f;
            auto body = b3CreateBody( world, &bd );
            b3CreateSphereShape( body, &sd, &sphere );
            auto make = [&]( b3BodyId a, b3Vec3 pa, b3Vec3 pb )
            {
                b3SphericalJointDef jd = b3DefaultSphericalJointDef();
                jd.base.bodyIdA = a;
                jd.base.bodyIdB = body;
                jd.base.localFrameA.p = pa;
                jd.base.localFrameB.p = pb;
                joints.push_back( b3CreateSphericalJoint( world, &jd ) );
            };
            if ( i > 0 )
            {
                make( bodies.back(), { 0, -0.5f, 0 }, { 0, 0.5f, 0 } );
            }
            if ( k > 0 )
            {
                make( bodies[bodies.size() - n], { 0.5f, 0, 0 }, { -0.5f, 0, 0 } );
            }
            bodies.push_back( body );
        }
    }

    for ( int frame = 0; frame < 180; ++frame )
    {
        // Enable, disable and re-enable optional angular constraints.
        if ( options && ( frame == 30 || frame == 100 || frame == 140 ) )
        {
            bool enable = frame != 100;
            for ( auto joint : joints )
            {
                b3SphericalJoint_EnableSpring( joint, enable );
                b3SphericalJoint_SetSpringHertz( joint, 4 );
                b3SphericalJoint_SetSpringDampingRatio( joint, 0.7f );
                b3SphericalJoint_EnableMotor( joint, enable );
                b3SphericalJoint_SetMotorVelocity( joint, { 0.03f, 0.02f, -0.01f } );
                b3SphericalJoint_SetMaxMotorTorque( joint, 3 );
                b3SphericalJoint_EnableConeLimit( joint, enable );
                b3SphericalJoint_SetConeLimit( joint, 0.5f );
                b3SphericalJoint_EnableTwistLimit( joint, enable );
                b3SphericalJoint_SetTwistLimits( joint, -0.4f, 0.4f );
            }
        }
        if ( options && frame % 7 == 0 )
        {
            b3Body_ApplyTorque( bodies.back(), { 0.1f, 0.3f, -0.2f }, true );
        }
        b3World_Step( world, 1.0f / 60, 4 );
        for ( auto body : bodies )
        {
            auto p = b3Body_GetPosition( body );
            Add( p.x );
            Add( p.y );
            Add( p.z );
            auto q = b3Body_GetRotation( body );
            AddVector( q.v );
            Add( q.s );
            AddVector( b3Body_GetLinearVelocity( body ) );
            AddVector( b3Body_GetAngularVelocity( body ) );
        }
        for ( auto joint : joints )
        {
            AddVector( b3Joint_GetConstraintForce( joint ) );
            AddVector( b3Joint_GetConstraintTorque( joint ) );
        }
    }
    b3DestroyWorld( world );
    std::printf( "%d %d %016llx\n", workers, int( options ), (unsigned long long)hash );
}

int main()
{
    for ( int workers : { 1, 4 } )
    {
        for ( bool options : { false, true } )
        {
            hash = 1469598103934665603ull;
            Scene( workers, options );
        }
    }
}
