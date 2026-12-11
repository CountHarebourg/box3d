// SPDX-License-Identifier: MIT
// Experimental support-chain classification, pressure predictor and sticking dispatch.
//
// Each node is a dynamic body with at most one support below and one supported
// body above. A side contact, branch, unsupported geometry or disconnected
// end invalidates the entire chain. The topology is read-only after setup;
// the task scheduler then evaluates disjoint chains independently.
// No body transform is corrected or snapped by this path.
// The dynamic chain path also admits slightly rotated boxes. All other
// shape/filter/event restrictions match the axial path.
static bool b3SupportBoxEligible(b3World* world, const b3BodySim* sim, const b3HullData** cached)
{
    b3Body* body = world->bodies.data + sim->bodyId;
    if ( body->shapeCount != 1 || !b3AxialIsZero(sim->localCenter) ) return false;
    b3Shape* sh = world->shapes.data + body->headShapeId;
    if ( sh->type != b3_hullShape || sh->sensorIndex != B3_NULL_INDEX || sh->flags != b3_enableSpeculative ||
         sh->filter.categoryBits != B3_DEFAULT_CATEGORY_BITS || sh->filter.maskBits != B3_DEFAULT_MASK_BITS ||
         sh->filter.groupIndex || sh->material.restitution != 0 || sh->material.rollingResistance != 0 ||
         !b3AxialIsZero(sh->material.tangentVelocity) ) return false;
    if ( sh->hull == *cached ) return true;
    const b3HullData* hull = sh->hull;
    b3Vec3 lo = hull->aabb.lowerBound, hi = hull->aabb.upperBound;
    if ( hull->vertexCount != 8 || hull->faceCount != 6 || lo.x != -hi.x || lo.y != -hi.y || lo.z != -hi.z ||
         hi.x <= 0 || hi.y <= 0 || hi.z <= 0 ) return false;
    const b3Vec3* points = b3GetHullPoints(hull);
    unsigned mask = 0;
    for (int k=0;k<8;++k)
    {
        b3Vec3 v=points[k];
        if (fabsf(v.x)!=hi.x || fabsf(v.y)!=hi.y || fabsf(v.z)!=hi.z) return false;
        mask |= 1u << ((v.x>0?1:0)|(v.y>0?2:0)|(v.z>0?4:0));
    }
    if (mask != 255) return false;
    *cached = hull;
    return true;
}

#include "support_chain_wrench.inl"
// Fast path for touching, motionless, axis-aligned columns, including
// staggered centers. Check each body's shape only once and carry the
// preceding upper body's bottom plane down the chain.
static bool b3AlignedSupportChain( b3StepContext* ctx, b3SupportNode* nodes, int top, b3Vec3 floorHalf,
                                   const b3HullData** cached )
{
    b3World* world = ctx->world;
    b3Pos center = ctx->sims[top].center;
    double load = 0, mx = 0, mz = 0;
    double bottom = 0;
    bool centered = true;
    for ( int j = top; j >= 0; j = nodes[j].lower )
    {
        b3SupportNode* node = nodes + j;
        b3BodySim* sim = ctx->sims + j;
        b3Vec3 half;
        if ( node->invalid || node->lower == -2 || !b3AxialBodyEligible( ctx, j ) ||
             ctx->states[j].linearVelocity.y != 0 || !b3AxialBoxEligible( world, sim, &half, cached ) )
            return false;
        if ( j != top && sim->center.y + half.y != bottom )
            return false;
        bottom = sim->center.y - half.y;
        b3Manifold* m = node->contact->manifolds;
        if ( m->normal.x != 0 || m->normal.z != 0 || fabsf( m->normal.y ) != 1 )
            return false;
        float x[4], z[4], cx = 0, cz = 0;
        bool upperB = m->normal.y > 0;
        for ( int k = 0; k < 4; ++k )
        {
            b3Vec3 a = upperB ? m->points[k].anchorB : m->points[k].anchorA;
            x[k] = a.x; z[k] = a.z;
            cx += a.x; cz += a.z;
        }
        double force = -( sim->force.y + sim->gravityScale * world->gravity.y / sim->invMass );
        if ( !( force >= 0 ) || !isfinite( force ) )
            return false;
        load += force;
        mx += force * sim->center.x;
        mz += force * sim->center.z;
        centered = centered && sim->center.x == center.x && sim->center.z == center.z;
        float quarter = (float)( .25 * load );
        if ( centered && cx == 0 && cz == 0 )
        {
            float impulse = quarter * ctx->h;
            if ( !isfinite( impulse ) ) return false;
            for ( int k = 0; k < 4; ++k ) node->ref[k] = impulse;
            continue;
        }
        cx *= .25f; cz *= .25f;
        float xx = 0, xz = 0, zz = 0;
        for ( int k = 0; k < 4; ++k )
        {
            x[k] -= cx; z[k] -= cz;
            xx += x[k] * x[k]; xz += x[k] * z[k]; zz += z[k] * z[k];
        }
        float det = xx * zz - xz * xz;
        if ( !( det > FLT_MIN ) || !( load > 0 ) ) return false;
        float dx = (float)( mx - load * ( sim->center.x + cx ) );
        float dz = (float)( mz - load * ( sim->center.z + cz ) );
        float invDet = 1 / det;
        float ux = ( zz * dx - xz * dz ) * invDet;
        float uz = ( xx * dz - xz * dx ) * invDet;
        for ( int k = 0; k < 4; ++k )
        {
            float pressure = quarter + x[k] * ux + z[k] * uz;
            if ( pressure < 0 || !isfinite( pressure ) ) return false;
            node->ref[k] = pressure * ctx->h;
            if ( !isfinite( node->ref[k] ) ) return false;
        }
    }
    return bottom == ctx->staticSims->center.y + floorHalf.y;
}

// A chain must include a qualified body touching the single static floor.
static bool b3MayHaveSupportChain( b3StepContext* ctx )
{
    b3World* world = ctx->world;
    const b3Body* floor = world->bodies.data + ctx->staticSims->bodyId;
    for ( int key = floor->headContactKey; key != B3_NULL_INDEX; )
    {
        const b3Contact* contact = world->contacts.data + ( key >> 1 );
        int edge = key & 1;
        key = contact->edges[edge].nextKey;
        if ( contact->colorIndex == B3_NULL_INDEX || contact->manifoldCount != 1 )
            continue;
        const b3Manifold* m = contact->manifolds;
        if ( m->pointCount != 4 || fabsf( m->normal.y ) < .999f )
            continue;
        const b3Body* body = world->bodies.data + contact->edges[edge ^ 1].bodyId;
        if ( body->shapeCount != 1
#ifdef BOX3D_EXPERIMENTAL_JOINT_ISLAND_CHAINS
             || body->jointCount != 0
#endif
        )
            continue;
        const b3Shape* shape = world->shapes.data + body->headShapeId;
        if ( shape->type != b3_hullShape || shape->hull->vertexCount != 8 || shape->hull->faceCount != 6 )
            continue;
        // Clean islands are connected. A chain anchored to one static body
        // has exactly as many contacts as dynamic bodies. Dirty islands may
        // contain disconnected components, so do not reject those by counts.
        if ( body->islandId != B3_NULL_INDEX )
        {
            const b3Island* island = world->islands.data + body->islandId;
            if ( island->constraintRemoveCount == 0 &&
                 (
#ifdef BOX3D_EXPERIMENTAL_JOINT_ISLAND_CHAINS
                   island->joints.count != 0 ||
#endif
                   island->contacts.count != island->bodies.count ) )
                continue;
        }
        // A bottom body has one support contact and at most one above.
        int degree = 0;
        for ( int otherKey = body->headContactKey; otherKey != B3_NULL_INDEX; )
        {
            const b3Contact* other = world->contacts.data + ( otherKey >> 1 );
            otherKey = other->edges[otherKey & 1].nextKey;
            if ( other->colorIndex != B3_NULL_INDEX && ++degree > 2 )
                break;
        }
        if ( degree <= 2 )
            return true;
    }
    return false;
}

// Discover chains without mutating the graph, manifolds, or body states.
static b3SupportNode* b3BuildSupportChains(b3StepContext* ctx)
{
    b3World* world=ctx->world;
    b3Vec3 gravity=world->gravity;
    if(b3GetIdCount(&world->bodyIdPool)!=ctx->awakeBodyCount+1 || b3GetSolverSet(world,b3_staticSet)->bodySims.count!=1 || world->customFilterFcn!=NULL || !world->enableContinuous || !b3WorldHasDefaultMaterialCallbacks(world))return NULL;
    if(gravity.x!=0 || gravity.z!=0 || !(gravity.y<0) || !world->enableWarmStarting) return NULL;
    b3GraphColor* colors=world->constraintGraph.colors;
    if(colors[B3_OVERFLOW_INDEX].convexContacts.count) return NULL;
    if(ctx->subStepCount<1 || ctx->awakeBodyCount>100000 || world->stack.entryCount+2>B3_MAX_STACK_ENTRIES)return NULL;
    const b3HullData* floorCache=NULL;
    b3Vec3 floorHalf;
    if(!b3AxialBoxEligible(world,ctx->staticSims,&floorHalf,&floorCache)) return NULL;
    int count=ctx->awakeBodyCount;
#ifdef BOX3D_EXPERIMENTAL_JOINT_ISLAND_CHAINS
    bool hasJoints = b3GetIdCount( &world->jointIdPool ) != 0;
#endif
    for(int k=0;k<B3_GRAPH_COLOR_COUNT;++k)
        if (
#ifndef BOX3D_EXPERIMENTAL_JOINT_ISLAND_CHAINS
            colors[k].jointSims.count ||
#endif
            colors[k].contacts.count ) return NULL;
    if ( !b3MayHaveSupportChain( ctx ) ) return NULL;
    b3SupportNode* nodes=b3StackAlloc(&world->stack,count*(int)(sizeof(b3SupportNode)+sizeof(int)),"support chains");
    for(int i=0;i<count;++i)
    {
        // The stopping and steady wrenches are written only for a fully
        // evaluated sticking chain. Initialize only the common fields.
        nodes[i].lower = -2;
        nodes[i].upper = -1;
        nodes[i].contact = NULL;
        nodes[i].invalid = false;
        nodes[i].exact = false;
        nodes[i].stick = false;
        memset( nodes[i].ref, 0, sizeof( nodes[i].ref ) );
        b3BodySim* sim=ctx->sims+i;
#ifdef BOX3D_EXPERIMENTAL_JOINT_ISLAND_CHAINS
        // A joint can transmit impulses that the support-chain model does not
        // represent. Reject every chain touching a joint endpoint, not the
        // entire world. Invalidity propagates along the discovered chain.
        if ( hasJoints && world->bodies.data[sim->bodyId].jointCount != 0 ) nodes[i].invalid=true;
#endif
        uint32_t invalidFlags = b3_hadTimeOfImpact | b3_isBullet | b3_fixedRotation;
#ifndef BOX3D_EXPERIMENTAL_STATIONARY_GYRO_CHAINS
        invalidFlags |= b3_enableGyroscopicTorque;
#endif
        if(!(sim->invMass>=1.0e-20f) || !isfinite(sim->invMass) || (sim->flags & invalidFlags) || !(ctx->states[i].flags&b3_dynamicFlag) || sim->force.x!=0 || sim->force.z!=0 ||
            sim->torque.x!=0 || sim->torque.y!=0 || sim->torque.z!=0) nodes[i].invalid=true;
    }
    for(int k=0;k<B3_GRAPH_COLOR_COUNT-1;++k)
    {
        b3GraphColor* color=colors+k;
        for(int j=0;j<color->convexContacts.count;++j)
        {
            b3Contact* co=world->contacts.data+color->convexContacts.data[j];

            int a=b3DecodeAwakeIndex(co->encodedBodySimA),b=b3DecodeAwakeIndex(co->encodedBodySimB);
            b3Manifold* m=co->manifolds;
            if(co->manifoldCount!=1 || !m){if(a>=0)nodes[a].invalid=true;if(b>=0)nodes[b].invalid=true;continue;}
            bool valid=co->manifoldCount==1 && co->restitution==0 && co->rollingResistance==0 &&
              co->tangentVelocity.x==0 && co->tangentVelocity.y==0 && co->tangentVelocity.z==0 &&
              !(co->flags&(b3_simEnableHitEvent|b3_simEnablePreSolveEvents)) &&
              m->pointCount==4 && fabsf(m->normal.y)>=.999f;
            int upper=m->normal.y>0?b:a,lower=m->normal.y>0?a:b;
            valid=valid && upper>=0 && nodes[upper].lower==-2 && (lower<0 || nodes[lower].upper<0);
            if(valid && lower>=0 && ctx->sims[upper].center.y<=ctx->sims[lower].center.y)valid=false;
            if(valid)for(int p=0;p<4;++p)if(m->points[p].separation>B3_LINEAR_SLOP)valid=false;
            if(!valid)
            {
                if(a>=0)nodes[a].invalid=true;
                if(b>=0)nodes[b].invalid=true;
                continue;
            }
            nodes[upper].lower=lower; nodes[upper].contact=co;
            if(lower>=0)nodes[lower].upper=upper;
        }
    }

    // Compact roots, rather than distributing the body array: row-major body
    // insertion may place every root at the end of the array.
    int* roots=(int*)(nodes+count);
    int rootCount=0;
    for(int i=0;i<count;++i)if(nodes[i].upper<0)roots[rootCount++]=i;
    ctx->supportRootCount = rootCount;
    return nodes;
}

static void b3StoreSupportChainContact(b3StepContext* ctx,b3SupportNode* node);
static void b3EvaluateSupportChainsTask(int start,int end,int workerIndex,void* data)
{
    (void)workerIndex;
    b3StepContext* ctx=data;
    b3SupportNode* nodes=ctx->supportNodes;
    b3World* world=ctx->world;
    b3Vec3 gravity=world->gravity;
    const b3HullData* cached=NULL;
    b3Vec3 floorHalf;
    bool floorBox=b3AxialBoxEligible(world,ctx->staticSims,&floorHalf,&cached);
    const int* roots=(const int*)(nodes+ctx->awakeBodyCount);
    for(int r=start;r<end;++r)
    {
        int i=roots[r];
        if(floorBox&&b3AlignedSupportChain(ctx,nodes,i,floorHalf,&cached))
        {
            for(int j=i;j>=0;j=nodes[j].lower){nodes[j].exact=true;b3StoreSupportChainContact(ctx,nodes+j);}
            continue;
        }
        bool stationary=true, tilted=false;
        for(int j=i;j>=0;j=nodes[j].lower)
        {
#ifdef BOX3D_EXPERIMENTAL_STATIONARY_GYRO_CHAINS
            // The exact aligned equilibrium above proves zero angular
            // velocity and zero torque, hence zero gyroscopic acceleration.
            // Do not broaden the tilted sticking or moving pressure models.
            if ( ctx->sims[j].flags & b3_enableGyroscopicTorque ) { stationary=false; break; }
#endif
            if(nodes[j].invalid || nodes[j].lower==-2 || !b3AxialIsZero(ctx->states[j].linearVelocity) || !b3AxialIsZero(ctx->states[j].angularVelocity)){stationary=false;break;}
            tilted|=!b3AxialIsZero(ctx->sims[j].transform.q.v);
        }
        if(stationary&&tilted&&floorBox&&b3TryStickSupportChain(ctx,nodes,i,&cached))
        {
            for(int j=i;j>=0;j=nodes[j].lower){nodes[j].exact=true;nodes[j].stick=true;b3StoreSupportChainContact(ctx,nodes+j);}
            continue;
        }
        double F=0,mx=0,mz=0;
        bool ok=floorBox,exact=floorBox;
        for(int j=i;j>=0;j=nodes[j].lower)
        {
            if(nodes[j].invalid || nodes[j].lower==-2){ok=false;break;}
            b3BodySim* sim=ctx->sims+j;
#ifdef BOX3D_EXPERIMENTAL_STATIONARY_GYRO_CHAINS
            if ( sim->flags & b3_enableGyroscopicTorque ) { ok=false; break; }
#endif
            if(!ok || !b3SupportBoxEligible(world,sim,&cached)){ok=false;break;}
            double force=-(sim->force.y+sim->gravityScale*gravity.y/sim->invMass);
            if(!(force>=0) || !isfinite(force)){ok=false;break;}
            // Accumulate weight and its first moments from the top down.
            F+=force;
            mx+=force*sim->center.x; mz+=force*sim->center.z;
            b3Manifold* m=nodes[j].contact->manifolds;
            bool upperB=m->normal.y>0;
            if(exact)
            {
                b3Vec3 half,lowerHalf;
                int lower=nodes[j].lower;
                b3BodySim* lowerSim=lower<0?ctx->staticSims:ctx->sims+lower;
                exact=b3AxialBodyEligible(ctx,j)&&ctx->states[j].linearVelocity.y==0&&
                    fabsf(m->normal.y)==1&&m->normal.x==0&&m->normal.z==0&&
                    b3AxialBoxEligible(world,sim,&half,&cached);
                if(lower<0)lowerHalf=floorHalf;
                else if(exact)exact=b3AxialBoxEligible(world,lowerSim,&lowerHalf,&cached);
                if(exact)exact=sim->center.y-half.y==lowerSim->center.y+lowerHalf.y;
            }
            float x[4],z[4],cx=0,cz=0;
            for(int k=0;k<4;++k)
            {
                b3Vec3 a=upperB?m->points[k].anchorB:m->points[k].anchorA;
                x[k]=a.x;z[k]=a.z;cx+=a.x;cz+=a.z;
            }
            cx*=.25f;cz*=.25f;
            float xx=0,xz=0,zz=0;
            for(int k=0;k<4;++k){x[k]-=cx;z[k]-=cz;xx+=x[k]*x[k];xz+=x[k]*z[k];zz+=z[k]*z[k];}
            float det=xx*zz-xz*xz;
            if(!(det>FLT_MIN) || !(F>0)){ok=false;break;}
            // Compute pressure directly from load/moment, avoiding division by F.
            float dx=(float)(mx-F*(sim->center.x+cx)),dz=(float)(mz-F*(sim->center.z+cz));
            float invDet=1/det;
            float ux=(zz*dx-xz*dz)*invDet,uz=(xx*dz-xz*dx)*invDet;
            float scale=ctx->h/fabsf(m->normal.y),quarter=(float)(.25*F);
            for(int k=0;k<4;++k)
            {
                float pressure=quarter+x[k]*ux+z[k]*uz;
                if(pressure<0 || !isfinite(pressure)){ok=false;break;}
                nodes[j].ref[k]=pressure*scale;
                if(!isfinite(nodes[j].ref[k])){ok=false;break;}
            }
            if(!ok)break;
        }
        // An infeasible sticking wrench is not a failure of pressure
        // prediction. Leave the moving chain in the normal SIMD solver.
        bool stick=ok&&!exact&&b3TryStickSupportChain(ctx,nodes,i,&cached);
        for(int j=i;j>=0;j=nodes[j].lower)
        {
            if(!ok) {memset(nodes[j].ref,0,sizeof(nodes[j].ref)); nodes[j].invalid=true;}
            else {nodes[j].exact=exact||stick;nodes[j].stick=stick;if(nodes[j].exact)b3StoreSupportChainContact(ctx,nodes+j);}
        }
    }

}

static void b3StoreSupportChainContact(b3StepContext* ctx, b3SupportNode* node)
{
    b3Contact* co=node->contact;
    if(node->stick)b3PrepareRecycledContact(co,ctx->sims,ctx->staticSims);
    else b3AxialPrepareContact(ctx,co);
    co->flags|=b3_simAxialWarmStart;
    b3Manifold* m=co->manifolds;

    if(node->stick)
    {
        int count=ctx->subStepCount;
        m->frictionImpulse=count>1?node->steadyT:node->firstT;
        m->twistImpulse=count>1?node->steadyTwist:node->firstTwist;
        m->rollingImpulse=b3Vec3_zero;
        for(int k=0;k<4;++k)
        {
            m->points[k].normalImpulse=count>1?node->steady[k]:node->first[k];
            m->points[k].totalNormalImpulse=node->first[k]+(count-1)*node->steady[k];
        }
        int upper=b3DecodeAwakeIndex(m->normal.y>0?co->encodedBodySimB:co->encodedBodySimA);
        ctx->states[upper].linearVelocity=b3Vec3_zero;
        ctx->states[upper].angularVelocity=b3Vec3_zero;
    }
    else
    {
        m->frictionImpulse=b3Vec3_zero;m->twistImpulse=0;m->rollingImpulse=b3Vec3_zero;
        for(int k=0;k<4;++k)
        {
            m->points[k].normalImpulse=node->ref[k];
            m->points[k].totalNormalImpulse=node->ref[k]*ctx->subStepCount;
        }
    }

}
