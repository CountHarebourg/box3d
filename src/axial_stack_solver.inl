// SPDX-License-Identifier: MIT
//
// Experimental exact axial support solver. Included by solver.c only when
// BOX3D_EXPERIMENTAL_AXIAL_STACKS is enabled. Admission is conservative:
// all awake bodies must be centered, axis-aligned boxes translating along Y,
// in non-overlapping columns above a single rectangular static support.
// No positions, orientations or lateral velocities are snapped to this model.
// Any unsupported configuration uses the ordinary 3D contact solver.
//
// For two neighboring bodies, the unilateral velocity bound is
// v[i] - v[i - 1] >= -gap/h (with positive bias for penetration correction).
// Subtract the cumulative bounds and solve a mass-weighted isotonic regression
// using the pool-adjacent-violators algorithm. This is the exact minimum
// kinetic-energy change satisfying the axial inequalities, in O(n) per chain.
// Independent columns execute in parallel. A second projection without the
// overlap bias removes correction velocity after position integration.
//
typedef struct b3AxialNode
{
	int prev, next;
	b3Contact* contact;
	float separation, mass, freeVelocity, total, impulse, halfHeight;
	float weights[4];
} b3AxialNode;
#ifdef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
// Moving-column scratch in bottom-to-top order. State and geometry are
// gathered once per frame, not indirectly loaded on every substep.
typedef struct b3AxialMotion
{
    float mass, separation, velocity, delta;
    float freeVelocity, externalDelta, dampingDenominator;
    float total, impulse;
    bool capped;
} b3AxialMotion;
#endif
typedef struct b3AxialPool
{
	int first, last;
	double weight, momentum;
} b3AxialPool;

static bool b3AxialIsZero( b3Vec3 v )
{
	return v.x == 0 && v.y == 0 && v.z == 0;
}

static bool b3AxialBodyEligible( b3StepContext* ctx, int i )
{
	b3BodySim* s = ctx->sims + i;
	b3BodyState* b = ctx->states + i;
	float acceleration = s->force.y * s->invMass + s->gravityScale * ctx->world->gravity.y;
	return ( b->flags & b3_dynamicFlag ) && s->invMass > 0 && s->invMass >= 1.0e-20f &&
		isfinite( acceleration ) && isfinite( b->linearVelocity.y ) &&
		fabsf( b->linearVelocity.y ) + ctx->dt * fabsf( acceleration ) < ctx->maxLinearVelocity * 0.5f &&
		b->linearVelocity.x == 0 && b->linearVelocity.z == 0 && b3AxialIsZero( b->angularVelocity ) &&
		s->force.x == 0 && s->force.z == 0 && b3AxialIsZero( s->torque ) &&
		!( s->flags & b3_hadTimeOfImpact );
}

#ifdef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
static void b3ProjectAxialMotion( b3StepContext* ctx, b3AxialMotion* motion, int count,
    b3AxialPool* pools, double* shifts, bool push )
{
    double shift = 0;
    int poolCount = 0;
    float lowerDelta = 0;
    for ( int i = 0; i < count; ++i )
    {
        b3AxialMotion* n = motion + i;
        float gap = n->separation + n->delta - lowerDelta;
        lowerDelta = n->delta;
        float bias = gap > 0 ? -gap * ctx->inv_h : push ?
            b3MinFloat( -gap * ( i == 0 ? ctx->staticSoftness.biasRate : ctx->contactSoftness.biasRate ), ctx->world->contactSpeed ) : 0;
        shift += bias;
        shifts[i] = shift;
        b3AxialPool p = { i, i, n->mass, n->mass * ( n->freeVelocity - shift ) };
        while ( poolCount > 0 )
        {
            b3AxialPool* prev = pools + poolCount - 1;
            if ( prev->momentum * p.weight <= p.momentum * prev->weight ) break;
            p.first = prev->first;
            p.weight += prev->weight;
            p.momentum += prev->momentum;
            --poolCount;
        }
        pools[poolCount++] = p;
    }
    if ( push )
    {
        for ( int k = 0; k < poolCount; ++k )
        {
            const b3AxialPool* p = pools + k;
            double v = p->momentum / p->weight;
            if ( v < 0 ) v = 0;
            for ( int i = p->first; i <= p->last; ++i )
                motion[i].velocity = (float)( v + shifts[i] );
        }
    }
    else
    {
        // Recover the net normal impulse while writing the relaxed solution
        // top-down, retaining the original floating-point reduction order.
        double impulse = 0;
        for ( int k = poolCount - 1; k >= 0; --k )
        {
            const b3AxialPool* p = pools + k;
            double v = p->momentum / p->weight;
            if ( v < 0 ) v = 0;
            for ( int i = p->last; i >= p->first; --i )
            {
                b3AxialMotion* n = motion + i;
                n->velocity = (float)( v + shifts[i] );
                impulse += n->mass * ( n->velocity - n->freeVelocity );
                n->impulse = b3MaxFloat( 0, (float)impulse );
                n->total += n->impulse;
            }
        }
    }
}
#else
static void b3ProjectAxialChain( b3StepContext* ctx, b3AxialNode* nodes, const int* order, int count,
	b3AxialPool* pools, double* shifts, bool push )
{
	double shift = 0;
	int poolCount = 0;
	for ( int i = 0; i < count; i++ )
	{
		int id = order[i];
		b3AxialNode* n = nodes + id;
        float separation = n->separation + ctx->states[id].deltaPosition.y -
            (n->prev < 0 ? 0 : ctx->states[n->prev].deltaPosition.y );
		float bias = separation > 0 ? -separation * ctx->inv_h : push ?
			b3MinFloat( -separation * (n->prev < 0 ? ctx->staticSoftness.biasRate : ctx->contactSoftness.biasRate ), ctx->world->contactSpeed ) : 0;
		shift += bias;
		shifts[i] = shift;
		b3AxialPool p = { i, i, n->mass, n->mass * ( n->freeVelocity - shift ) };
		while ( poolCount > 0 )
		{
			b3AxialPool* prev = pools + poolCount - 1;
			if ( prev->momentum * p.weight <= p.momentum * prev->weight )
			{
				break;
			}
			p.first = prev->first;
			p.weight += prev->weight;
			p.momentum += prev->momentum;
			poolCount--;
		}
		pools[poolCount++] = p;
	}
	for ( int k = 0; k < poolCount; k++ )
	{
		b3AxialPool* p = pools + k;
		double v = p->momentum / p->weight;
		if ( v < 0 )
		{
			v = 0;
		}
		for ( int i = p->first; i <= p->last; i++ )
		{
			ctx->states[order[i]].linearVelocity.y = (float)( v + shifts[i] );
		}
	}
	if ( !push )
	{
		double impulse = 0;
		for ( int i = count - 1; i >= 0; i-- )
		{
			int id = order[i];
			b3AxialNode* n = nodes + id;
			impulse += n->mass * (ctx->states[id].linearVelocity.y - n->freeVelocity );
			n->impulse = b3MaxFloat( 0, (float)impulse );
			n->total += n->impulse;
		}
	}
}

#endif

typedef struct b3AxialWorkspace
{
	b3AxialNode* nodes;
	int* order;
	double* shifts;
#ifdef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
    b3AxialMotion* motion;
#endif
	b3AxialPool* pools;
	int* starts;
	int rootCount;
} b3AxialWorkspace;

static void b3FreeAxialWorkspace( b3World* world, b3AxialWorkspace* work )
{
	b3StackFree( &world->stack, work->starts );
	b3StackFree( &world->stack, work->pools );
	b3StackFree( &world->stack, work->shifts );
	b3StackFree( &world->stack, work->order );
	b3StackFree( &world->stack, work->nodes );
	b3StackFree( &world->stack, work );
}

// Admission guarantees identity current rotations, one static support, and
// a single four-point vertical manifold. Refresh accepted contacts in their
// owning column task. Cached rotations that are not identity still need the
// generic rotational correction.
static void b3AxialPrepareContact( b3StepContext* ctx, b3Contact* contact )
{
	if ( ( contact->flags & b3_simRecycled ) == 0 )
	{
		return;
	}
	if ( !b3AxialIsZero( contact->cachedRotationA.v ) || fabsf( contact->cachedRotationA.s ) != 1 ||
		!b3AxialIsZero( contact->cachedRotationB.v ) || fabsf( contact->cachedRotationB.s ) != 1 )
	{
		b3PrepareRecycledContact( contact, ctx->sims, ctx->staticSims );
		return;
	}

	int a = b3DecodeAwakeIndex( contact->encodedBodySimA );
	int b = b3DecodeAwakeIndex( contact->encodedBodySimB );
	const b3BodySim* sa = a >= 0 ? ctx->sims + a : ctx->staticSims;
	const b3BodySim* sb = b >= 0 ? ctx->sims + b : ctx->staticSims;
	float dy = (float)( sb->center.y - sa->center.y );
	b3Manifold* m = contact->manifolds;
	float ny = m->normal.y;
	for ( int k = 0; k < 4; k++ )
	{
		b3ManifoldPoint* mp = m->points + k;
		mp->separation = mp->baseSeparation + ( dy + ( mp->anchorB.y - mp->anchorA.y ) ) * ny;
		mp->normalVelocity = 0;
		mp->persisted = true;
	}
	contact->flags &= ~b3_simRecycled;
}

static void b3StoreAxialContact( b3StepContext* ctx, b3AxialNode* node )
{
    if ( !node->contact ) return;
    b3Contact* contact = node->contact;
    b3AxialPrepareContact( ctx, contact );
    contact->flags |= b3_simAxialWarmStart;
    b3Manifold* m = contact->manifolds;
    m->frictionImpulse = b3Vec3_zero;
    m->twistImpulse = 0;
    m->rollingImpulse = b3Vec3_zero;
    for ( int k = 0; k < 4; ++k )
    {
        m->points[k].normalImpulse = node->weights[k] * node->impulse;
        m->points[k].totalNormalImpulse = node->weights[k] * node->total;
    }
}

static void b3AxialSolveTask( int start, int end, int workerIndex, void* context )
{
	(void)workerIndex;
	b3StepContext* ctx = context;
	b3AxialWorkspace* w = ctx->axialWorkspace;
	float h = ctx->h;
	float gravity = ctx->world->gravity.y;
	for ( int r = start; r < end; r++ )
	{
		int offset = w->starts[r], count = w->starts[r + 1] - offset;
		const int* order = w->order + offset;
		bool equilibrium = true;
		for ( int j = 0; j < count; j++ )
		{
			int i = order[j];
			b3BodySim* sim = ctx->sims + i;
			if ( w->nodes[i].separation != 0 || ctx->states[i].linearVelocity.y != 0 ||
				sim->force.y * sim->invMass + sim->gravityScale * gravity > 0 )
			{
				equilibrium = false;
				break;
			}
		}
		if ( equilibrium )
		{
			double impulse = 0;
			for ( int j = count - 1; j >= 0; j-- )
			{
				int i = order[j];
				b3BodySim* sim = ctx->sims + i;
				impulse -= h * (sim->force.y + w->nodes[i].mass * sim->gravityScale * gravity );
				w->nodes[i].impulse = b3MaxFloat( 0, (float ) impulse );
				w->nodes[i].total = w->nodes[i].impulse * ctx->subStepCount;
#ifdef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
                b3StoreAxialContact( ctx, w->nodes + i );
#endif
			}
#ifdef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
            continue;
#endif
		}
        else
        {
#ifdef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
            b3AxialMotion* motion = w->motion + offset;
            for ( int j = 0; j < count; ++j )
            {
                int i = order[j];
                const b3BodySim* sim = ctx->sims + i;
                const b3BodyState* state = ctx->states + i;
                const b3AxialNode* node = w->nodes + i;
                motion[j] = (b3AxialMotion){
                    .mass = node->mass, .separation = node->separation,
                    .velocity = state->linearVelocity.y, .delta = state->deltaPosition.y,
                    .externalDelta = h * sim->invMass * sim->force.y + h * sim->gravityScale * gravity,
                    .dampingDenominator = 1 + h * sim->linearDamping
                };
            }
            for ( int step = 0; step < ctx->subStepCount; ++step )
            {
                bool pushFeasible = true;
                float lowerVelocity = 0, lowerDelta = 0;
                for ( int j = 0; j < count; ++j )
                {
                    b3AxialMotion* n = motion + j;
                    float v = n->externalDelta + n->velocity / n->dampingDenominator;
                    n->freeVelocity = v;
                    n->velocity = v;
                    if ( pushFeasible )
                    {
                        float gap = n->separation + n->delta - lowerDelta;
                        float bias = gap > 0 ? -gap * ctx->inv_h :
                            b3MinFloat( -gap * ( j == 0 ? ctx->staticSoftness.biasRate : ctx->contactSoftness.biasRate ), ctx->world->contactSpeed );
                        pushFeasible = (double)v - lowerVelocity >= bias;
                        lowerDelta = n->delta;
                    }
                    lowerVelocity = v;
                }
                if ( !pushFeasible )
                    b3ProjectAxialMotion( ctx, motion, count, w->pools + offset, w->shifts + offset, true );
                bool relaxFeasible = true;
                bool unchanged = pushFeasible;
                lowerVelocity = 0; lowerDelta = 0;
                for ( int j = 0; j < count; ++j )
                {
                    b3AxialMotion* n = motion + j;
                    float v = n->velocity;
                    if ( fabsf( v ) > ctx->maxLinearVelocity )
                    {
                        v = copysignf( ctx->maxLinearVelocity, v );
                        n->capped = true;
                        unchanged = false;
                    }
                    n->velocity = v;
                    n->delta += h * v;
                    if ( relaxFeasible )
                    {
                        float gap = n->separation + n->delta - lowerDelta;
                        relaxFeasible = (double)n->freeVelocity - lowerVelocity >= -b3MaxFloat( gap, 0 ) * ctx->inv_h;
                        lowerDelta = n->delta;
                    }
                    lowerVelocity = n->freeVelocity;
                }
                if ( relaxFeasible )
                {
                    for ( int j = 0; j < count; ++j )
                    {
                        b3AxialMotion* n = motion + j;
                        if ( !unchanged ) n->velocity = n->freeVelocity;
                        n->impulse = 0;
                    }
                }
                else
                    b3ProjectAxialMotion( ctx, motion, count, w->pools + offset, w->shifts + offset, false );
            }
            for ( int j = 0; j < count; ++j )
            {
                int i = order[j];
                b3BodyState* state = ctx->states + i;
                b3AxialNode* node = w->nodes + i;
                state->linearVelocity.y = motion[j].velocity;
                state->deltaPosition.y = motion[j].delta;
                if ( motion[j].capped ) state->flags |= b3_isSpeedCapped;
                node->impulse = motion[j].impulse;
                node->total = motion[j].total;
                b3StoreAxialContact( ctx, node );
            }
            continue;
#else
			for ( int step = 0; step < ctx->subStepCount; step++ )
			{
				for ( int j = 0; j < count; j++ )
				{
					int i = order[j];
					b3BodyState* state = ctx->states + i;
                    b3BodySim* sim = ctx->sims + i;
                    float v = (h * sim->invMass * sim->force.y + h * sim->gravityScale * gravity ) + state->linearVelocity.y / (1 + h * sim->linearDamping );
					w->nodes[i].freeVelocity = v;
					state->linearVelocity.y = v;
				}
                    b3ProjectAxialChain( ctx, w->nodes, order, count, w->pools + offset, w->shifts + offset, true );
				for ( int j = 0; j < count; j++ )
				{
					int i = order[j];
					b3BodyState* state = ctx->states + i;
					float v = state->linearVelocity.y;
					if ( fabsf( v ) > ctx->maxLinearVelocity )
					{
						v = copysignf( ctx->maxLinearVelocity, v );
						state->flags |= b3_isSpeedCapped;
					}
					state->linearVelocity.y = v;
					state->deltaPosition.y += h * v;
				}
                    b3ProjectAxialChain( ctx, w->nodes, order, count, w->pools + offset, w->shifts + offset, false );
			}
#endif
        }
		for ( int j = 0; j < count; j++ )
		{
			int i = order[j];
            b3StoreAxialContact( ctx, w->nodes + i );
		}
	}
}

typedef struct b3AxialColumn
{
	double x, z;
	int head, tail;
} b3AxialColumn;

static bool b3AxialBoxEligible( b3World* world, b3BodySim* sim, b3Vec3* half, const b3HullData** cached )
{
	b3Body* b = world->bodies.data + sim->bodyId;
	if ( b->shapeCount != 1 || !b3AxialIsZero( sim->transform.q.v ) || fabsf( sim->transform.q.s ) != 1 || !b3AxialIsZero( sim->localCenter ) )
	{
		return false;
	}
	b3Shape* sh = world->shapes.data + b->headShapeId;
	if ( sh->type != b3_hullShape || sh->sensorIndex != B3_NULL_INDEX || sh->flags != b3_enableSpeculative ||
		sh->filter.categoryBits != B3_DEFAULT_CATEGORY_BITS || sh->filter.maskBits != B3_DEFAULT_MASK_BITS ||
		sh->filter.groupIndex || sh->material.restitution != 0 || sh->material.rollingResistance != 0 ||
		!b3AxialIsZero( sh->material.tangentVelocity ) )
		{
			return false;
		}
	const b3HullData* hull = sh->hull;
	b3Vec3 lo = hull->aabb.lowerBound, hi = hull->aabb.upperBound;
	if ( hull == *cached )
	{
		*half = hi;
		return true;
	}
	if ( hull->vertexCount != 8 || hull->faceCount != 6 || lo.x != -hi.x || lo.y != -hi.y || lo.z != -hi.z ||
		hi.x <= 0 || hi.y <= 0 || hi.z <= 0 )
		{
			return false;
		}
	const b3Vec3* points = b3GetHullPoints( hull );
	unsigned mask = 0;
	for ( int k = 0; k < 8; k++ )
	{
		b3Vec3 v = points[k];
		if ( fabsf( v.x ) != hi.x || fabsf( v.y ) != hi.y || fabsf( v.z ) != hi.z )
		{
			return false;
		}
		mask |= 1u << ( (v.x > 0 ? 1 : 0 )|(v.y > 0 ? 2 : 0 )|(v.z > 0 ? 4 : 0 ) );
	}
	if ( mask != 255 )
	{
		return false;
	}
	*half = hi;
	*cached = hull;
	return true;
}

static bool b3TryAxialSolve( b3StepContext* ctx )
{
	b3World* world = ctx->world;
	if ( world->gravity.x != 0 || world->gravity.z != 0 || ctx->subStepCount < 1 ||
		!world->enableContinuous || !b3WorldHasDefaultMaterialCallbacks( world ) )
	{
		return false;
	}
	if ( ctx->graph->colors[B3_OVERFLOW_INDEX].contacts.count )
	{
		return false;
	}

	for ( int c = 0; c < B3_GRAPH_COLOR_COUNT; c++ )
	{
		b3GraphColor* color = ctx->graph->colors + c;
		if ( color->jointSims.count || color->contacts.count )
		{
			return false;
		}
	}
	if ( b3GetIdCount( &world->bodyIdPool ) != ctx->awakeBodyCount + 1 || b3GetIdCount( &world->jointIdPool ) != 0 ||
		b3GetSolverSet( world, b3_staticSet )->bodySims.count != 1 || world->customFilterFcn != NULL )
	{
		return false;
	}
#ifdef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
    // Cheap rejection before the full body scan and column construction:
    // a sampled dynamic/dynamic contact crossing XZ columns can never be
    // admitted to the original axial model. All contacts are still
    // validated normally when this early check succeeds.
    for ( int c = 0; c < B3_GRAPH_COLOR_COUNT; ++c )
    {
        b3GraphColor* color = ctx->graph->colors + c;
        if ( color->convexContacts.count == 0 ) continue;
        const b3Contact* co = world->contacts.data + color->convexContacts.data[0];
        int a = b3DecodeAwakeIndex( co->encodedBodySimA ), b = b3DecodeAwakeIndex( co->encodedBodySimB );
        if ( a >= 0 && b >= 0 &&
             ( ctx->sims[a].center.x != ctx->sims[b].center.x || ctx->sims[a].center.z != ctx->sims[b].center.z ) )
            return false;
    }
#endif
	int count = ctx->awakeBodyCount;
	// Bound stack scratch size and prevent integer overflow in allocator sizes.
	if ( count > 100000 || world->stack.entryCount + 6 > B3_MAX_STACK_ENTRIES )
	{
		return false;
	}
#ifndef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
	// Reject obvious non - axial worlds before allocating scratch arrays.
	for ( int i = 0; i < count; i++ )
	{
		if ( !b3AxialBodyEligible( ctx, i ) )
		{
			return false;
		}
	}
#endif

	b3AxialWorkspace* work = b3StackAlloc( &world->stack, sizeof( b3AxialWorkspace ), "axial workspace" );
	memset( work, 0, sizeof( *work ) );
	b3AxialNode* nodes = work->nodes = b3StackAlloc( &world->stack, count * sizeof( b3AxialNode ), "axial nodes" );
#ifndef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
	memset( nodes, 0, count * sizeof( b3AxialNode ) );
#endif
	int* order = work->order = b3StackAlloc( &world->stack, count * sizeof( int ), "axial order" );
	#ifdef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
    work->shifts = b3StackAlloc( &world->stack, count * ( sizeof( double ) + sizeof( b3AxialMotion ) ), "axial motion and shifts" );
    work->motion = (b3AxialMotion*)( work->shifts + count );
#else
    work->shifts = b3StackAlloc( &world->stack, count * sizeof( double ), "axial shifts" );
#endif
	work->pools = b3StackAlloc( &world->stack, count * sizeof( b3AxialPool ), "axial pools" );
	work->starts = b3StackAlloc( &world->stack, (count + 1 )*sizeof( int ), "axial columns" );
#ifndef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
	for ( int i = 0; i < count; i++ )
	{
		nodes[i].prev = -1;
		nodes[i].next = -1;
		nodes[i].mass = 1 / ctx->sims[i].invMass;
	}
#endif
	b3Vec3 floorHalf;
	b3BodySim* floor = ctx->staticSims;
	const b3HullData* cached = NULL;
	if ( !b3AxialBoxEligible( world, floor, &floorHalf, &cached ) )
	{
		goto fail;
	}
	const double floorTop = floor->center.y + floorHalf.y;
	b3AxialColumn columns[256];
	int columnCount = 0;
	int table[512] = { 0 };
	b3Vec3 footprint = { 0 };
	for ( int i = 0; i < count; i++ )
	{
		b3BodySim* sim = ctx->sims + i;
#ifdef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
        if ( !b3AxialBodyEligible( ctx, i ) ) goto fail;
        nodes[i].prev = -1;
        nodes[i].next = -1;
        nodes[i].mass = 1 / sim->invMass;
        nodes[i].total = 0;
        nodes[i].contact = NULL;
#endif
		b3Vec3 half;
		if ( !b3AxialBoxEligible( world, sim, &half, &cached ) )
		{
			goto fail;
		}
		if ( i == 0 )
		{
			footprint = half;
		}
		if ( half.x != footprint.x || half.z != footprint.z ||
			fabs( sim->center.x - floor->center.x )+half.x > floorHalf.x ||
			fabs( sim->center.z - floor->center.z )+half.z > floorHalf.z ||
			sim->center.y < floorTop )
		{
			goto fail;
		}
		nodes[i].halfHeight = half.y;
		double x = sim->center.x, z = sim->center.z;
		uint64_t xb = 0, zb = 0;
		if ( x != 0 )
		{
			memcpy( &xb, &x, sizeof( x ) );
		}
		if ( z != 0 )
		{
			memcpy( &zb, &z, sizeof( z ) );
		}
		uint64_t hash = (xb^(xb >> 32 ) )*0x9E3779B185EBCA87ull ^ (zb^(zb >> 32 ) )*0xC2B2AE3D27D4EB4Full;
		hash ^= hash >> 33;
		int slot = (int )(hash & 511 );
		while ( table[slot] && (columns[table[slot] - 1].x != x || columns[table[slot] - 1].z != z ) )
		{
			slot = (slot + 1 ) & 511;
		}
		int c = table[slot] ? table[slot] - 1 : columnCount;
		if ( c == columnCount )
		{
			if ( columnCount == 256 )
			{
				goto fail;
			}
			for ( int j = 0; j < c; j++ )
			{
				if ( fabs( columns[j].x - x ) <= 2 * half.x && fabs( columns[j].z - z ) <= 2 * half.z )
				{
					goto fail;
				}
			}
			columns[c] = (b3AxialColumn){ x, z, i, i };
			columnCount++;
			table[slot] = c + 1;
		}
		else
		{
			b3AxialColumn* col = columns + c;
			int prev = col->tail;
			int comparisons = 0;
			while ( prev >= 0 && ctx->sims[prev].center.y > sim->center.y )
			{
				// Avoid a quadratic cost on adversarial body insertion order.
				if ( ++comparisons > 64 )
				{
					goto fail;
				}
				prev = nodes[prev].prev;
			}
			if ( prev < 0 )
			{
				nodes[i].next = col->head;
				nodes[col->head].prev = i;
				col->head = i;
			}
			else
			{
				int next = nodes[prev].next;
				nodes[prev].next = i;
				nodes[i].prev = prev;
				nodes[i].next = next;
				if ( next >= 0 )
				{
					nodes[next].prev = i;
				}
				else
				{
					col->tail = i;
				}
			}
		}
	}
#ifndef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
	for ( int i = 0; i < count; i++ )
	{
		b3AxialNode* n = nodes + i;
		double bottom = ctx->sims[i].center.y - n->halfHeight;
		double top = n->prev < 0 ? floorTop : ctx->sims[n->prev].center.y + nodes[n->prev].halfHeight;
		n->separation = (float )(bottom - top );
		if ( !isfinite( n->separation ) || n->separation <  -B3_LINEAR_SLOP )
		{
			goto fail;
		}
	}
#endif
	// Match active manifolds to analytic constraints. Speculative pairs that
	// have not yet entered the broadphase are still solved by their swept gap.
	for ( int c = 0; c < B3_GRAPH_COLOR_COUNT; c++ )
	{
		b3GraphColor* color = ctx->graph->colors + c;
		for ( int k = 0; k < color->convexContacts.count; k++ )
		{
			b3Contact* co = world->contacts.data + color->convexContacts.data[k];
			if ( co->manifoldCount != 1 || co->restitution != 0 || co->rollingResistance != 0 ||
				!b3AxialIsZero( co->tangentVelocity ) || (co->flags&(b3_simEnableHitEvent|b3_simEnablePreSolveEvents ) ) )
				{
					goto fail;
				}
			b3Manifold* m = co->manifolds;
			if ( m->pointCount != 4 || fabsf( m->normal.y ) != 1 || m->normal.x != 0 || m->normal.z != 0 )
			{
				goto fail;
			}
			int a = b3DecodeAwakeIndex( co->encodedBodySimA ), b = b3DecodeAwakeIndex( co->encodedBodySimB );
			int lower = m->normal.y > 0 ? a : b, upper = m->normal.y > 0 ? b : a;
			if ( upper < 0 || nodes[upper].prev != lower || nodes[upper].contact )
			{
				goto fail;
			}
			// Store a centered wrench even if clipping rounded the four
			// corners asymmetrically. The projected centroid is known to
			// lie safely in the rectangle from geometric admission.
			b3Vec3 points[4];
			float meanX = 0, meanZ = 0;
			for ( int j = 0; j < 4; j++ )
			{
				points[j] = upper == a ? m->points[j].anchorA : m->points[j].anchorB;
				meanX += 0.25f * points[j].x;
				meanZ += 0.25f * points[j].z;
			}
			for ( int j = 0; j < 4; j++ )
			{
				nodes[upper].weights[j] = 0.25f;
			}
			if ( meanX != 0 || meanZ != 0 )
			{
				double xx = 0, xz = 0, zz = 0;
				for ( int j = 0; j < 4; j++ )
				{
					double x = points[j].x - meanX, z = points[j].z - meanZ;
					xx += x * x;
					xz += x * z;
					zz += z * z;
				}
				double det = xx * zz - xz * xz;
				if ( det <= 0 )
				{
					goto fail;
				}
				double u = (-meanX * zz + meanZ * xz )/det, v = (-meanZ * xx + meanX * xz )/det;
				for ( int j = 0; j < 4; j++ )
				{
					double weight = 0.25 + u * (points[j].x - meanX )+v * (points[j].z - meanZ );
					if ( !isfinite( weight ) || weight < 0 || weight > 1 )
					{
						goto fail;
					}
					nodes[upper].weights[j] = (float ) weight;
				}
			}
			nodes[upper].contact = co;
		}
	}
#ifdef BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
    int offset = 0;
    for ( int c = 0; c < columnCount; ++c )
    {
        int i = columns[c].head;
        work->starts[work->rootCount++] = offset;
        double correctionBound = 0;
        double top = floorTop;
        for ( int j = i; j >= 0; j = nodes[j].next )
        {
            b3AxialNode* n = nodes + j;
            double bottom = ctx->sims[j].center.y - n->halfHeight;
            n->separation = (float)( bottom - top );
            if ( !isfinite( n->separation ) || n->separation < -B3_LINEAR_SLOP )
                goto fail;
            top = ctx->sims[j].center.y + n->halfHeight;
            order[offset++] = j;
            if ( n->separation < 0 )
            {
                float biasRate = n->prev < 0 ? ctx->staticSoftness.biasRate : ctx->contactSoftness.biasRate;
                correctionBound += b3MinFloat( -n->separation * biasRate, ctx->world->contactSpeed );
            }
        }
        if ( correctionBound > 0.25f * ctx->maxLinearVelocity )
            goto fail;
    }
#else
	int offset = 0;
	for ( int i = 0; i < count; i++ )
	{
		if ( nodes[i].prev >= 0 )
		{
			continue;
		}
		work->starts[work->rootCount++] = offset;
		double correctionBound = 0;
		for ( int j = i; j >= 0; j = nodes[j].next )
		{
			order[offset++] = j;
			float biasRate = nodes[j].prev < 0 ? ctx->staticSoftness.biasRate : ctx->contactSoftness.biasRate;
			correctionBound += b3MinFloat( b3MaxFloat( 0, -nodes[j].separation * biasRate ), ctx->world->contactSpeed );
		}
		if ( correctionBound > 0.25f * ctx->maxLinearVelocity )
		{
			goto fail;
		}
	}
#endif
	work->starts[work->rootCount] = offset;
	if ( offset != count )
	{
		goto fail;
	}

	ctx->axialWorkspace = work;
	return true;
fail:
	b3FreeAxialWorkspace( world, work );
	return false;
}
