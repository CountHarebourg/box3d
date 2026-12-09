// SPDX-License-Identifier: MIT
// Feasible sticking impulses for a chain of four-point support patches.
//
// P and L are the required net impulse and angular impulse about the upper
// body's COM. A nonnegative pressure distribution carries its normal load
// and bending moment. The remaining tangent and twist impulses must lie
// within the same separate friction bounds as the ordinary contact model.
// Wrenches use the solver's fixed contact anchors and a small contact shell.
// The first substep stops the existing motion; subsequent substeps balance
// only external load. If either wrench is infeasible, do not stop the chain.
static bool b3ComputeSupportWrench(b3StepContext* ctx,b3SupportNode* node,b3Vec3 P,b3Vec3 L,
    float out[4],b3Vec3* tangent,float* twist)
{
    b3Contact* co=node->contact;
    b3Manifold* m=co->manifolds;
    bool upperB=m->normal.y>0;
    b3Vec3 n=upperB?m->normal:b3Neg(m->normal);
    float N=b3Dot(P,n);
    if(!(N>0) || !isfinite(N))return false;
    b3Vec3 T=b3MulSub(P,N,n);
    float frictionLimit=co->friction*N;
    if(!(b3Dot(T,T)<=frictionLimit*frictionLimit))return false;
    int ia=b3DecodeAwakeIndex(co->encodedBodySimA),ib=b3DecodeAwakeIndex(co->encodedBodySimB);
    const b3BodySim* a=ia>=0?ctx->sims+ia:ctx->staticSims;
    const b3BodySim* b=ib>=0?ctx->sims+ib:ctx->staticSims;
    b3Vec3 dc=b3SubPos(b->center,a->center);
    b3Quat qa=b3MulQuat(a->transform.q,b3Conjugate(co->cachedRotationA));
    b3Quat qb=b3MulQuat(b->transform.q,b3Conjugate(co->cachedRotationB));
    b3Vec3 p[4],center=b3Vec3_zero;
    for(int k=0;k<4;++k)
    {
        b3ManifoldPoint* mp=m->points+k;
        float sep=mp->separation;
        if(co->flags&b3_simRecycled)
            sep=mp->baseSeparation+b3Dot(b3Add(dc,b3Sub(b3RotateVector(qb,mp->anchorB),b3RotateVector(qa,mp->anchorA))),m->normal);
        // Treat the existing overlap slop as a small contact shell; never admit a larger gap.
        if(!(sep<=B3_OVERLAP_SLOP && sep >= -B3_LINEAR_SLOP))return false;
        p[k]=upperB?mp->anchorB:mp->anchorA;
        center=b3MulAdd(center,.25f,p[k]);
    }
    // Remaining torque about the contact center.
    b3Vec3 R=b3Sub(L,b3Cross(center,P));
    float twistImpulse=b3Dot(R,n);
    b3Vec3 shift=b3MulSV(1/N,b3Cross(n,R));
    b3Vec3 t1=b3Perp(n),t2=b3Cross(t1,n);
    float x[4],z[4],xx=0,xz=0,zz=0;
    for(int k=0;k<4;++k)
    {
        b3Vec3 q=b3Sub(p[k],center);
        x[k]=b3Dot(q,t1);z[k]=b3Dot(q,t2);
        xx+=x[k]*x[k];xz+=x[k]*z[k];zz+=z[k]*z[k];
    }
    float det=xx*zz-xz*xz;
    if(!(det>FLT_MIN))return false;
    float dx=b3Dot(shift,t1),dz=b3Dot(shift,t2),invDet=1/det;
    float ux=(zz*dx-xz*dz)*invDet,uz=(xx*dz-xz*dx)*invDet;
    float twistLimit=0;
    for(int k=0;k<4;++k)
    {
        float weight=.25f+x[k]*ux+z[k]*uz;
        if(weight<0 || !isfinite(weight))return false;
        out[k]=weight*N;
        if(!isfinite(out[k]))return false;
        if(twistImpulse!=0)twistLimit+=out[k]*b3Length(b3Sub(p[k],center));
    }
    if(!(fabsf(twistImpulse)<=co->friction*twistLimit))return false;
    *tangent=upperB?T:b3Neg(T);*twist=twistImpulse;
    return true;
}
static bool b3TryStickSupportChain(b3StepContext* ctx,b3SupportNode* nodes,int top,const b3HullData** cached)
{
    b3Vec3 P=b3Vec3_zero,L=b3Vec3_zero,Ps=b3Vec3_zero,Ls=b3Vec3_zero;
    b3Pos previous=ctx->sims[top].center;
    float h=ctx->h;
    bool stationary=true;
    for(int j=top;j>=0;j=nodes[j].lower)
    {
        b3BodySim* sim=ctx->sims+j;
        b3BodyState* b=ctx->states+j;
        if(!b3SupportBoxEligible(ctx->world,sim,cached))return false;
        if(!(b->flags&b3_dynamicFlag) || sim->flags&(b3_fixedRotation|b3_enableGyroscopicTorque|b3_isBullet|b3_hadTimeOfImpact))return false;
        // Restrict the stopping solution to small moves, with no extrapolation
        // of the contact patch during a large dynamic impact.
        if(!(b3LengthSquared(b->linearVelocity)*h*h<=B3_LINEAR_SLOP*B3_LINEAR_SLOP) || !(b3LengthSquared(b->angularVelocity)*h*h<=.002f*.002f))return false;
        stationary=stationary&&b3AxialIsZero(b->linearVelocity)&&b3AxialIsZero(b->angularVelocity);
        b3Vec3 arm=b3SubPos(previous,sim->center);
        L=b3Add(L,b3Cross(arm,P)); Ls=b3Add(Ls,b3Cross(arm,Ps));
        float mass=1/sim->invMass;
        b3Vec3 g=b3MulSV(h*sim->gravityScale,ctx->world->gravity);
        b3Vec3 external=b3MulAdd(g,h*sim->invMass,sim->force);
        b3Vec3 v=b3MulAdd(external,1/(1+h*sim->linearDamping),b->linearVelocity);
        b3Vec3 w=b3MulSV(1/(1+h*sim->angularDamping),b->angularVelocity);
        b3Vec3 angularMomentum=b3AxialIsZero(w)?b3Vec3_zero:b3RotateVector(sim->transform.q,b3MulMV(sim->inertia,b3InvRotateVector(sim->transform.q,w)));
        P=b3MulSub(P,mass,v); L=b3Sub(L,angularMomentum);
        Ps=b3MulSub(Ps,mass,external);
        previous=sim->center;
        if(!b3ComputeSupportWrench(ctx,nodes+j,P,L,nodes[j].first,&nodes[j].firstT,&nodes[j].firstTwist))return false;
        if(stationary)
        {
            memcpy(nodes[j].steady,nodes[j].first,sizeof(nodes[j].first));
            nodes[j].steadyT=nodes[j].firstT;
            nodes[j].steadyTwist=nodes[j].firstTwist;
        }
        else if(!b3ComputeSupportWrench(ctx,nodes+j,Ps,Ls,nodes[j].steady,&nodes[j].steadyT,&nodes[j].steadyTwist))return false;
    }
    return true;
}
