// Differential body-motion fingerprints for ordinary contact workloads.
// Compare builds with the same compiler, architecture and floating-point flags.
#include "benchmarks.h"

#include <box3d/box3d.h>
#include <stdint.h>
#include <stdio.h>

static uint64_t hash;

static void Add( const void* data, size_t size )
{
    const unsigned char* bytes = data;
    for ( size_t i = 0; i < size; ++i )
    {
        hash ^= bytes[i];
        hash *= 1099511628211ull;
    }
}

static void AddVector( b3Vec3 v )
{
    Add( &v.x, sizeof( v.x ) );
    Add( &v.y, sizeof( v.y ) );
    Add( &v.z, sizeof( v.z ) );
}

int main( void )
{
    for ( int workers = 1; workers <= 4; workers += 3 )
    {
        for ( int scene = 0; scene < 2; ++scene )
        {
            b3WorldDef wd = b3DefaultWorldDef();
            wd.workerCount = workers;
            if ( scene == 1 )
            {
                GetConvexPileCapacity( &wd.capacity );
            }
            b3WorldId world = b3CreateWorld( &wd );
            if ( scene == 0 )
            {
                CreateLargePyramid( world );
            }
            else
            {
                CreateConvexPile( world );
            }

            hash = 1469598103934665603ull;
            int frameCount = scene == 0 ? 200 : 500;
            for ( int frame = 0; frame < frameCount; ++frame )
            {
                b3World_Step( world, 1.0f / 60, 4 );
                b3BodyEvents events = b3World_GetBodyEvents( world );
                Add( &events.moveCount, sizeof( events.moveCount ) );
                for ( int i = 0; i < events.moveCount; ++i )
                {
                    const b3BodyMoveEvent* event = events.moveEvents + i;
                    // Exclude world identity and pointer-valued user data.
                    Add( &event->bodyId.index1, sizeof( event->bodyId.index1 ) );
                    Add( &event->transform.p.x, sizeof( event->transform.p.x ) );
                    Add( &event->transform.p.y, sizeof( event->transform.p.y ) );
                    Add( &event->transform.p.z, sizeof( event->transform.p.z ) );
                    AddVector( event->transform.q.v );
                    Add( &event->transform.q.s, sizeof( event->transform.q.s ) );
                    AddVector( b3Body_GetLinearVelocity( event->bodyId ) );
                    AddVector( b3Body_GetAngularVelocity( event->bodyId ) );
                    Add( &event->fellAsleep, sizeof( event->fellAsleep ) );
                }
            }
            printf( "%d %d %016llx\n", workers, scene, (unsigned long long)hash );
            fflush( stdout );
            b3DestroyWorld( world );
        }
    }
    return 0;
}
