// SPDX-License-Identifier: MIT
// Headless, public-API joint holdouts. The humanoid uses Box3D's existing
// shared/human.c definition, not a simplified visual-only representation.
#include <box3d/box3d.h>
#include "human.h"
#include "articulated_tree_solver.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

struct Link
{
    b3JointId joint;
    b3BodyId a, b;
    b3Vec3 pa, pb;
};

struct Trial
{
    b3WorldId world;
    std::vector<b3BodyId> bodies, targets;
    std::vector<Link> links;
    int scene;
    Trial( int kind, int ratio, int copies, int workers, float speed, bool soft, bool noCCD ) : scene( kind )
    {
        auto wd = b3DefaultWorldDef();
        wd.workerCount = workers;
        wd.enableSleep = false;
        if ( kind == 3 ) wd.gravity = { 0, 0, 0 };
        world = b3CreateWorld( &wd );
        if ( noCCD ) b3World_EnableContinuous( world, false );
        if ( kind == 2 )
        {
            auto bd = b3DefaultBodyDef();
            bd.position = { 0, -0.5f, 0 };
            auto ground = b3CreateBody( world, &bd );
            auto sd = b3DefaultShapeDef();
            auto hull = b3MakeBoxHull( 100, 0.5f, 100 );
            b3CreateHullShape( ground, &sd, &hull.base );
            bd.position = { 0, 4, 5 };
            auto wall = b3CreateBody( world, &bd );
            hull = b3MakeBoxHull( 100, 4, .25f );
            b3CreateHullShape( wall, &sd, &hull.base );
        }
        for ( int k = 0; k < copies; ++k )
        {
            float x = 4.0f * ( k % 16 - 8 );
            float z = -6.0f * ( k / 16 );
            if ( kind == 2 )
            {
                Human human = {};
                CreateHuman( &human, world, { x, 4, z }, 0.5f, 0, 1, k + 1, nullptr, false );
                if ( ratio )
                    for ( int i = 0; i < bone_count; ++i ) SetMass( human.bones[i].bodyId, i == bone_lower_arm_r ? float( ratio ) : 1.0f );
                for ( int i = 0; i < bone_count; ++i )
                {
                    bodies.push_back( human.bones[i].bodyId );
                    if ( i ) AddLink( human.bones[i].jointId );
                }
                Human_SetBullet( &human, true );
                Human_SetVelocity( &human, { 0, 0, speed } );
                targets.push_back( human.bones[bone_lower_arm_r].bodyId );
                continue;
            }
            auto bd = b3DefaultBodyDef();
            bd.position = { x, 8, z };
            b3BodyId parent = {};
            if ( kind != 3 ) parent = b3CreateBody( world, &bd );
            bd.type = b3_dynamicBody;
            auto sd = b3DefaultShapeDef();
            sd.filter.categoryBits = 2;
            sd.filter.maskBits = 0;
            b3Capsule capsule = { { 0, -.19f, 0 }, { 0, .19f, 0 }, .1f };
            int count = kind == 3 ? 2 : 9;
            const bool branching = kind == 4 || kind == 5;
            b3BodyId treeBodies[9] = {};
            decltype(bd.position) treePositions[9] = {};
            for ( int i = 0; i < count; ++i )
            {
                bd.position.y = 8 - .6f * ( i + ( kind == 3 ? 0 : 1 ) );
                if ( branching && i > 0 )
                {
                    int p = ( i - 1 ) / 2;
                    parent = treeBodies[p];
                    bd.position = treePositions[p];
                    bd.position.x += i % 2 ? -.35f : .35f;
                    bd.position.y -= .6f;
                }
                auto body = b3CreateBody( world, &bd );
                treeBodies[i] = body;
                treePositions[i] = bd.position;
                b3CreateCapsuleShape( body, &sd, &capsule );
                SetMass( body, i == count - 1 ? float( ratio ) : 1.0f );
                bodies.push_back( body );
                if ( i || kind != 3 )
                {
                    auto setup = [&]( b3JointDef& d )
                    {
                        d.bodyIdA = parent; d.bodyIdB = body;
                        d.localFrameA.p = { 0, -.3f, 0 }; d.localFrameB.p = { 0, .3f, 0 };
                        if ( branching && i > 0 )
                        {
                            float dx = i % 2 ? -.175f : .175f;
                            d.localFrameA.p.x = dx;
                            d.localFrameB.p.x = -dx;
                        }
                        if ( soft ) { d.constraintHertz = 5; d.constraintDampingRatio = .7f; }
                    };
                    if ( kind == 1 || kind == 5 )
                    {
                        auto d = b3DefaultRevoluteJointDef(); setup( d.base );
                        d.enableLimit = true; d.lowerAngle = -.8f; d.upperAngle = .8f;
                        AddLink( b3CreateRevoluteJoint( world, &d ) );
                    }
                    else
                    {
                        auto d = b3DefaultSphericalJointDef(); setup( d.base );
                        d.enableConeLimit = kind != 3; d.coneAngle = .8f;
                        d.enableTwistLimit = kind != 3; d.lowerTwistAngle = -.5f; d.upperTwistAngle = .5f;
                        AddLink( b3CreateSphericalJoint( world, &d ) );
                    }
                }
                parent = body;
            }
            targets.push_back( parent );
        }
    }
    ~Trial() { b3DestroyWorld( world ); }
    static void SetMass( b3BodyId body, float mass )
    {
        auto data = b3Body_GetMassData( body );
        data.inertia = b3MulSM( mass / data.mass, data.inertia );
        data.mass = mass;
        b3Body_SetMassData( body, data );
    }
    void AddLink( b3JointId id )
    {
        links.push_back( { id, b3Joint_GetBodyA( id ), b3Joint_GetBodyB( id ),
            b3Joint_GetLocalFrameA( id ).p, b3Joint_GetLocalFrameB( id ).p } );
    }
    void Kick( int frame, float speed )
    {
        if ( frame == 60 || ( frame == 180 && scene != 3 ) )
            for ( auto body : targets )
            {
                float m = b3Body_GetMass( body );
                if ( scene == 3 )
                    b3Body_ApplyLinearImpulseToCenter( body, { 0, -m * speed, 0 }, true );
                else
                    b3Body_ApplyLinearImpulseToCenter( body, { ( frame == 60 ? 1 : -2 ) * m * speed, 0, .3f * m * speed }, true );
            }
    }
};

static bool Finite( b3BodyId body )
{
    auto p = b3Body_GetPosition( body );
    auto q = b3Body_GetRotation( body );
    auto v = b3Body_GetLinearVelocity( body );
    auto w = b3Body_GetAngularVelocity( body );
    for ( double x : { double(p.x), double(p.y), double(p.z), double(q.s), double(q.v.x), double(q.v.y), double(q.v.z),
        double(v.x), double(v.y), double(v.z), double(w.x), double(w.y), double(w.z) } )
        if ( !std::isfinite(x) ) return false;
    return true;
}

static double Kinetic( b3BodyId body )
{
    auto data = b3Body_GetMassData( body );
    auto v = b3Body_GetLinearVelocity( body );
    auto w = b3InvRotateVector( b3Body_GetRotation( body ), b3Body_GetAngularVelocity( body ) );
    return .5 * ( double(data.mass) * b3LengthSquared(v) + b3Dot(w,b3MulMV(data.inertia,w)) );
}

int main( int argc, char** argv )
{
    // scene: spherical chain, revolute chain, humanoid impact, free pair,
    // spherical branching tree, revolute branching tree.
    // ratio: 0 means original humanoid masses, otherwise exact heavy:light.
    if ( argc < 7 || argc > 11 )
    {
        std::fprintf(stderr,"usage: ragdoll_stability scene ratio copies workers steps speed [--timing] [--soft] [--substeps=N] [--no-ccd]\n");
        return 2;
    }
    auto parse = []( const char* p, int lo, int hi )
    {
        char* end = nullptr; long x = std::strtol(p,&end,10);
        return end != p && *end == '\0' && x >= lo && x <= hi ? int(x) : -1;
    };
    int scene=parse(argv[1],0,5), ratio=parse(argv[2],0,1000), copies=parse(argv[3],1,128);
    int workers=parse(argv[4],1,16), steps=parse(argv[5],1,100000), speed=parse(argv[6],1,100);
    bool timing=false,soft=false,noCCD=false;
    int substeps=4;
    for ( int i=7;i<argc;++i )
    {
        if ( std::strcmp(argv[i],"--timing")==0 ) timing=true;
        else if ( std::strcmp(argv[i],"--soft")==0 ) soft=true;
        else if ( std::strcmp(argv[i],"--no-ccd")==0 ) noCCD=true;
        else if ( std::strncmp(argv[i],"--substeps=",11)==0 ) substeps=parse(argv[i]+11,1,32);
        else return 2;
    }
    if ( substeps<1 || scene<0 || ratio<0 || copies<1 || workers<1 || steps<1 || speed<1 || (!ratio && scene!=2) || (soft && scene==2) ) return 2;
#if !defined(BOX3D_EXPERIMENT_NATIVE_REFERENCE)
    b3ExperimentResetArticulatedStats();
#endif
    Trial trial(scene,ratio,copies,workers,float(speed),soft,noCCD);
    double peak=0, sumSq=0, final=0, late=0, peakSpeed=0, energy=0, peakEnergy=0, momentumError=0;
    double peakSpherical=0,peakRevolute=0,peakConeViolation=0,peakTwistViolation=0,peakHingeMisalignment=0;
    int peakFrame=0;
    int escaped=0, wallCrossed=0;
    size_t samples=0;
    std::vector<double> times; times.reserve(steps);
    for ( int frame=0;frame<steps;++frame )
    {
        trial.Kick(frame,float(speed));
        auto start=std::chrono::steady_clock::now();
        b3World_Step(trial.world,1.0f/60,substeps);
        auto end=std::chrono::steady_clock::now();
        times.push_back(std::chrono::duration<double,std::micro>(end-start).count());
        if ( timing && frame+1!=steps ) continue;
        final=0; energy=0; double py=0,px=0,pz=0;
        for ( auto body:trial.bodies )
        {
            if ( !Finite(body) ) { std::fprintf(stderr,"nonfinite frame %d\n",frame); return 3; }
            auto p=b3Body_GetPosition(body); auto v=b3Body_GetLinearVelocity(body);
            peakSpeed=std::max(peakSpeed,double(b3Length(v)));
            escaped+= scene==2 && (p.y < -2 || std::abs(p.x)>100 || std::abs(p.z)>100);
            wallCrossed+= scene==2 && p.z > 5.25f;
            if ( scene==3 )
            {
                energy+=Kinetic(body); double m=b3Body_GetMass(body);
                px+=m*v.x; py+=m*v.y; pz+=m*v.z;
            }
        }
        if ( scene==3 )
        {
            double expected=frame>=60 ? -double(ratio)*copies*speed : 0;
            momentumError=std::max(momentumError,std::sqrt(px*px+(py-expected)*(py-expected)+pz*pz)/std::max(1.0,std::abs(expected)));
            peakEnergy=std::max(peakEnergy,energy);
        }
        for ( const auto& link:trial.links )
        {
            double error=b3Length(b3SubPos(b3Body_GetWorldPoint(link.b,link.pb),b3Body_GetWorldPoint(link.a,link.pa)));
            if ( b3Joint_GetType(link.joint)==b3_sphericalJoint )
            {
                peakSpherical=std::max(peakSpherical,error);
                if ( b3SphericalJoint_IsConeLimitEnabled(link.joint) )
                    peakConeViolation=std::max(peakConeViolation,double(b3SphericalJoint_GetConeAngle(link.joint)-b3SphericalJoint_GetConeLimit(link.joint)));
                if ( b3SphericalJoint_IsTwistLimitEnabled(link.joint) )
                {
                    float angle=b3SphericalJoint_GetTwistAngle(link.joint);
                    peakTwistViolation=std::max({peakTwistViolation,double(angle-b3SphericalJoint_GetUpperTwistLimit(link.joint)),
                        double(b3SphericalJoint_GetLowerTwistLimit(link.joint)-angle)});
                }
            }
            else
            {
                peakRevolute=std::max(peakRevolute,error);
                if ( b3RevoluteJoint_IsLimitEnabled(link.joint) )
                {
                    float angle=b3RevoluteJoint_GetAngle(link.joint);
                    peakTwistViolation=std::max({peakTwistViolation,double(angle-b3RevoluteJoint_GetUpperLimit(link.joint)),
                        double(b3RevoluteJoint_GetLowerLimit(link.joint)-angle)});
                }
                auto qa=b3MulQuat(b3Body_GetRotation(link.a),b3Joint_GetLocalFrameA(link.joint).q);
                auto qb=b3MulQuat(b3Body_GetRotation(link.b),b3Joint_GetLocalFrameB(link.joint).q);
                peakHingeMisalignment=std::max(peakHingeMisalignment,double(b3GetSwingAngle(b3InvMulQuat(qa,qb))));
            }
            final=std::max(final,error); sumSq+=error*error; ++samples;
        }
        if ( final>peak ) { peak=final; peakFrame=frame; }
        if ( frame>=steps*3/4 ) late=std::max(late,final);
    }
    double total=0; for (double t:times) total+=t;
    std::sort(times.begin(),times.end());
    size_t middle = times.size() / 2;
    double medianTime = times[middle];
    if ( times.size() % 2 == 0 )
        medianTime = 0.5 * ( times[middle - 1] + times[middle] );
#if defined(BOX3D_EXPERIMENT_NATIVE_REFERENCE)
    b3ExperimentArticulatedStats solverStats = {};
    const char* backend = "NATIVE";
#else
    auto solverStats = b3ExperimentGetArticulatedStats();
#if defined(BOX3D_EXPERIMENTAL_JOINT_BACKEND_CG)
    const char* backend = "CG";
#else
    const char* backend = "LDLT";
#endif
#endif
    std::printf("{\"backend\":\"%s\",\"solver_attempted_islands\":%llu,\"solver_eligible_islands\":%llu,\"solver_solved_islands\":%llu,\"solver_fallback_islands\":%llu,\"solver_gather_fallback_islands\":%llu,\"solver_linear_solve_fallback_islands\":%llu,\"solver_linear_max_iteration_fallback_islands\":%llu,\"solver_linear_breakdown_fallback_islands\":%llu,\"solver_linear_residual_fallback_islands\":%llu,\"solver_linear_invalid_fallback_islands\":%llu,\"solver_commit_fallback_islands\":%llu,\"solver_total_iterations\":%llu,\"solver_total_factorization_steps\":%llu,\"solver_bounded_solve_count\":%llu,\"solver_total_active_set_iterations\":%llu,\"solver_bounded_linear_max_iterations\":%llu,\"solver_max_inner_linear_residual\":%.9g,\"solver_max_failed_inner_linear_residual\":%.9g,\"solver_max_relative_residual\":%.9g,\"solver_max_kkt_violation\":%.9g,"
        "\"scene\":%d,\"ratio\":%d,\"copies\":%d,\"workers\":%d,\"steps\":%d,\"speed\":%d,\"soft\":%d,\"substeps\":%d,\"timing_only\":%d,\"no_ccd\":%d,"
        "\"peak_stretch\":%.9g,\"rms_stretch\":%.9g,\"final_stretch\":%.9g,\"late_stretch\":%.9g,\"peak_spherical\":%.9g,\"peak_revolute\":%.9g,\"peak_frame\":%d,\"peak_cone_violation_rad\":%.9g,\"peak_twist_violation_rad\":%.9g,\"peak_hinge_misalignment_rad\":%.9g,"
        "\"peak_speed\":%.9g,\"peak_energy\":%.9g,\"final_energy\":%.9g,\"momentum_error\":%.9g,\"escaped_body_frames\":%d,\"wall_crossed_body_frames\":%d,"
        "\"solver_gather_clock_us\":%.9g,\"solver_system_clock_us\":%.9g,\"solver_backend_clock_us\":%.9g,\"solver_commit_clock_us\":%.9g,"
        "\"median_us\":%.9g,\"mean_us\":%.9g,\"p95_us\":%.9g}\n",backend,solverStats.attemptedIslands,solverStats.eligibleIslands,solverStats.solvedIslands,
        solverStats.fallbackIslands,solverStats.gatherFallbackIslands,solverStats.linearSolveFallbackIslands,solverStats.linearMaxIterationFallbackIslands,solverStats.linearBreakdownFallbackIslands,solverStats.linearResidualFallbackIslands,solverStats.linearInvalidFallbackIslands,solverStats.commitFallbackIslands,solverStats.totalIterations,solverStats.totalFactorizationSteps,solverStats.boundedSolveCount,solverStats.totalActiveSetIterations,solverStats.boundedLinearMaxIterationCount,solverStats.maximumInnerLinearResidual,solverStats.maximumFailedInnerLinearResidual,solverStats.maximumRelativeResidual,solverStats.maximumKKTViolation,scene,ratio,copies,workers,steps,speed,int(soft),substeps,int(timing),int(noCCD),peak,
        std::sqrt(sumSq/std::max<size_t>(1,samples)),final,late,peakSpherical,peakRevolute,peakFrame,peakConeViolation,peakTwistViolation,peakHingeMisalignment,peakSpeed,peakEnergy,energy,momentumError,escaped,wallCrossed,
        solverStats.gatherMicroseconds,solverStats.systemMicroseconds,solverStats.backendMicroseconds,solverStats.commitMicroseconds,
        medianTime,total/times.size(),times[(times.size()-1)*95/100]);
}
