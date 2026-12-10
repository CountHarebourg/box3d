// SPDX-License-Identifier: MIT
// Public-API holdouts for the opt-in support-chain solver.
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
        std::fprintf( stderr, "Support-chain check failed: %s\n", message );
        std::exit( 1 );
    }
}

struct Stack
{
    b3WorldId world;
    std::vector<b3BodyId> bodies;
    Stack( int count, float friction = 0.6f )
    {
        b3WorldDef wd = b3DefaultWorldDef();
        wd.enableSleep = false;
        world = b3CreateWorld( &wd );
        b3BodyDef bd = b3DefaultBodyDef();
        bd.position = { 0, -1, 0 };
        b3BodyId floor = b3CreateBody( world, &bd );
        b3ShapeDef sd = b3DefaultShapeDef();
        sd.baseMaterial.friction = friction;
        auto floorHull = b3MakeBoxHull( 100, 1, 100 );
        b3CreateHullShape( floor, &sd, &floorHull.base );
        bd = b3DefaultBodyDef();
        bd.type = b3_dynamicBody;
        auto cube = b3MakeCubeHull( 0.5f );
        for ( int i = 0; i < count; ++i )
        {
            bd.position = { i % 2 == 0 ? 0.0f : 0.002f, 0.5f + i, 0 };
            b3BodyId body = b3CreateBody( world, &bd );
            b3CreateHullShape( body, &sd, &cube.base );
            bodies.push_back( body );
        }
    }
    ~Stack() { b3DestroyWorld( world ); }
    void Step( int count )
    {
        for ( int i = 0; i < count; ++i ) b3World_Step( world, 1.0f / 60.0f, 4 );
    }
    b3BodyId Top() const { return bodies.back(); }
};

// Removing or reversing gravity must not leave the offset-chain reaction in
// the warm-start cache. With no support load, all velocities are free motion.
void CheckUnload( float gravity )
{
    Stack stack( 50 );
    stack.Step( 120 );
    b3BodyId top = stack.Top();
    b3Pos before = b3Body_GetPosition( top );
    b3World_SetGravity( stack.world, { 0, gravity, 0 } );
    b3Body_ApplyLinearImpulseToCenter( top, { 0.05f * b3Body_GetMass( top ), 0, 0 }, true );
    stack.Step( 60 );
    for ( b3BodyId body : stack.bodies )
    {
        b3Vec3 v = b3Body_GetLinearVelocity( body );
        Require( std::abs( v.y - gravity ) < 0.002f, "obsolete load after gravity change" );
        Require( b3Length( b3Body_GetAngularVelocity( body ) ) < 0.002f, "obsolete torque after gravity change" );
    }
    Require( std::abs( b3Body_GetPosition( top ).x - before.x - 0.05 ) < 0.001, "free lateral motion after unloading" );
}

void CheckRelease()
{
    Stack stack( 50 );
    stack.Step( 120 );
    b3BodyId top = stack.Top();
    b3Pos before = b3Body_GetPosition( top );
    b3Body_ApplyLinearImpulseToCenter( top, { 0, 2.0f * b3Body_GetMass( top ), 0 }, true );
    stack.Step( 1 );
    Require( b3Body_GetPosition( top ).y - before.y > 0.02, "support cannot pull a separating body down" );
    Require( b3Body_GetLinearVelocity( top ).y > 1.5f, "upward momentum must be preserved" );
}

void CheckFrictionless()
{
    Stack stack( 20, 0.0f );
    stack.Step( 120 );
    b3BodyId top = stack.Top();
    b3Pos before = b3Body_GetPosition( top );
    b3Body_ApplyLinearImpulseToCenter( top, { 0.05f * b3Body_GetMass( top ), 0, 0 }, true );
    stack.Step( 30 );
    Require( std::abs( b3Body_GetPosition( top ).x - before.x - 0.025 ) < 0.002,
        "zero friction cannot stop horizontal momentum" );
}

// An incompatible floor contact must not hide a separate eligible chain.
void CheckMixedFloorContacts()
{
    Stack stack( 50 );
    b3BodyDef bd = b3DefaultBodyDef();
    bd.type = b3_dynamicBody;
    bd.position = { 12, 2, 0 };
    b3BodyId sphereBody = b3CreateBody( stack.world, &bd );
    b3ShapeDef sd = b3DefaultShapeDef();
    b3Sphere sphere = { { 0, 0, 0 }, 0.5f };
    b3CreateSphereShape( sphereBody, &sd, &sphere );
    b3Pos before = b3Body_GetPosition( stack.Top() );
    stack.Step( 120 );
    b3Pos after = b3Body_GetPosition( stack.Top() );
    Require( std::abs( after.x - before.x ) < 0.001 && std::abs( after.y - before.y ) < 0.001,
        "unrelated floor contact must not disable an eligible support chain" );
    Require( std::abs( b3Body_GetPosition( sphereBody ).y - 0.5 ) < 0.02,
        "unsupported shape must retain native collision response" );
}

void CheckRepeatedDisturbance()
{
    Stack stack( 50 );
    stack.Step( 120 );
    b3BodyId top = stack.Top();
    for ( int i = 0; i < 3; ++i )
    {
        // Different impulse direction and strength from the tuning scene.
        b3Body_ApplyLinearImpulseToCenter( top, { 0, 0, 0.035f * b3Body_GetMass( top ) }, true );
        stack.Step( 180 );
        Require( b3Length( b3Body_GetLinearVelocity( top ) ) < 0.005f, "supported stack must settle after repeated impulses" );
    }
    Require( b3Body_GetPosition( top ).y > 49.0, "repeated impulses must not collapse the stack" );
}
}

int main()
{
    CheckUnload( 0 );
    CheckUnload( 10 );
    CheckRelease();
    CheckFrictionless();
    CheckRepeatedDisturbance();
    CheckMixedFloorContacts();
    std::puts( "All experimental support-chain checks passed." );
    return 0;
}
