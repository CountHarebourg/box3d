// SPDX-License-Identifier: MIT
// Safety checks for exactly stationary anisotropic box admission.
#include <box3d/box3d.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

static void Require( bool result, const char* description )
{
    if ( !result )
    {
        std::fprintf( stderr, "Stationary gyro check failed: %s\n", description );
        std::exit( 1 );
    }
}

struct Stack
{
    b3WorldId world;
    std::vector<b3BodyId> bodies;
    std::vector<b3Pos> initial;
    Stack( int workers, int count = 50, float densityRatio = 100, float offset = .015625f )
    {
        auto wd = b3DefaultWorldDef();
        wd.workerCount = workers;
        wd.enableSleep = false;
        world = b3CreateWorld( &wd );
        auto bd = b3DefaultBodyDef();
        bd.position = { 0, -1, 0 };
        auto floor = b3CreateBody( world, &bd );
        auto sd = b3DefaultShapeDef();
        auto floorHull = b3MakeBoxHull( 100, 1, 100 );
        b3CreateHullShape( floor, &sd, &floorHull.base );
        bd.type = b3_dynamicBody;
        float y = 0;
        for ( int i = 0; i < count; ++i )
        {
            float hh = i % 2 ? .25f : .5f;
            float hw = i % 3 ? .625f : .5f;
            bd.position = { i % 2 ? offset : 0, y + hh, 0 };
            auto body = b3CreateBody( world, &bd );
            auto hull = b3MakeBoxHull( hw, hh, hw );
            sd.density = i % 2 ? densityRatio : 1;
            b3CreateHullShape( body, &sd, &hull.base );
            initial.push_back( bd.position );
            bodies.push_back( body );
            y += 2 * hh;
        }
    }
    ~Stack() { b3DestroyWorld( world ); }
    void Step( int n )
    {
        for ( int i = 0; i < n; ++i ) b3World_Step( world, 1.0f / 60, 4 );
    }
    void CheckStationary( bool pull = false )
    {
        if ( pull )
        {
            bool sawDeferred = false;
            for ( int frame = 0; frame < 120; ++frame )
            {
                const b3Task* held = nullptr;
                auto batch = b3World_BeginStep( world, 1.0f / 60, 4 );
                while ( batch.count > 0 )
                {
                    for ( int i = 0; i < batch.count; ++i )
                    {
                        const auto* task = batch.tasks + i;
                        if ( task->deferred )
                        {
                            Require( held == nullptr, "multiple outstanding tree tasks" );
                            held = task;
                            sawDeferred = true;
                        }
                        else
                            task->fcn( task->context );
                    }
                    if ( batch.joinCount )
                    {
                        Require( held != nullptr, "unexpected tree join" );
                        held->fcn( held->context );
                        held = nullptr;
                    }
                    batch = b3World_ContinueStep( world );
                }
                Require( held == nullptr, "deferred tree task not joined" );
            }
            Require( sawDeferred, "pull test did not exercise deferred tree work" );
        }
        else
            Step( 120 );
        for ( size_t i = 0; i < bodies.size(); ++i )
        {
            auto body = bodies[i];
            Require( b3Length( b3SubPos( b3Body_GetPosition( body ), initial[i] ) ) < .0001f,
                "stationary rectangular box moved" );
            Require( b3Length( b3Body_GetLinearVelocity( body ) ) < .0001f, "nonzero equilibrium velocity" );
            Require( b3Length( b3Body_GetAngularVelocity( body ) ) < .0001f, "nonzero equilibrium angular velocity" );
        }
    }
};

int main()
{
    for ( int workers : { 1, 4 } )
    {
        // Independent heights, offsets and density ratios, not the tuned scene.
        Stack( workers, 17, 10, .03125f ).CheckStationary();
        Stack( workers, 83, 1000, .0078125f ).CheckStationary();
        {
            Stack stack( workers );
            stack.CheckStationary();
            auto top = stack.bodies.back();
            // A positive separation impulse cannot be canceled by support.
            auto before = b3Body_GetPosition( top );
            b3Body_ApplyLinearImpulseToCenter( top, { 0, 3 * b3Body_GetMass( top ), 0 }, true );
            stack.Step( 1 );
            Require( b3Body_GetPosition( top ).y > before.y + .02f, "upward separation suppressed" );
            Require( b3Body_GetLinearVelocity( top ).y > 2, "upward momentum lost" );
        }
        {
            Stack stack( workers );
            stack.CheckStationary();
            auto top = stack.bodies.back();
            // Apply nonzero angular momentum to a gyroscopic body. The
            // exact stationary path must not absorb the lateral disturbance.
            b3Body_SetAngularVelocity( top, { 0.4f, 0.5f, 0.7f } );
            b3Body_ApplyLinearImpulseToCenter( top, { 5 * b3Body_GetMass( top ), 0, 0 }, true );
            auto before = b3Body_GetPosition( top );
            stack.Step( 1 );
            Require( b3Body_GetPosition( top ).x > before.x + .02f, "lateral impulse suppressed" );
            Require( b3Length( b3Body_GetAngularVelocity( top ) ) > .05f, "angular velocity suppressed" );
        }
        {
            Stack stack( workers );
            stack.CheckStationary();
            b3World_SetGravity( stack.world, { 0, 10, 0 } );
            stack.Step( 30 );
            for ( auto body : stack.bodies )
                Require( std::abs( b3Body_GetLinearVelocity( body ).y - 5 ) < .005f,
                    "obsolete support impulses after unloading anisotropic chain" );
        }
    }
    Stack( 4 ).CheckStationary( true );
    std::puts( "All stationary gyro-chain checks passed." );
}
