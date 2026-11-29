/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Deterministic hop-lattice A*.
 *
 * The search is over the hop edges the rest of the tool already uses:
 * every edge rolls the real pmove once via hopGraphRoll, so a node is a
 * full player state and an edge is one jump-to-jump hop. The cost is the
 * game time the hop consumed, not a distance; the Recast field the nav
 * builder solves gives the lower-bound estimate of the time still to go.
 *
 * States are bucketed by arc, cross-track, speed, heading, vertical
 * speed, grounded, haste and whether the timer has started. A bucket
 * keeps the lowest-g state and may be reopened when a better g arrives.
 * That is the lattice approximation: two states in one bucket are
 * treated as the same decision point. The bucket sizes are deliberately
 * the same order as hopKey in hop.c, which the beam and DP use.
 *
 * No random sampling and no seed: heading order, tie breaks and the nav
 * build are all deterministic, so two runs produce the same plan. */
#include "lattice.h"
#include "archive.h"
#include "prof.h"
#include "latticekey.h"
#include "stitch.h"
#include "search.h"
#include "nav.h"
#include "par.h"
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <unistd.h>

constexpr int LATTICE_CHUNK = 4096;
static_assert( LATTICE_CHUNK > 0, "the lattice arena needs a positive chunk size" );
#define LATTICE_MAX_CHUNKS 128
#define LATTICE_MAX_CHAIN 8192
#define LATTICE_NO_NODE UINT32_MAX

typedef struct {
	simPlayer state;
	int64_t g;              /* ms from the root */
	uint64_t key;           /* bucket, for the superseded check on pop */
	float h;                /* heuristic, fixed for the state */
	uint32_t parent;
	uint32_t closedEpoch;   /* the ARA* iteration this state was expanded in */
	uint16_t heading;       /* index into the heading offset table */
	int8_t side;            /* forced strafe side, 0 when the controller chose */
	uint8_t hops;           /* hops rolled along this edge */
	uint8_t jumpMode;       /* jump vs ride mode along this edge */
	uint8_t inOpen;
	uint8_t inIncons;
} latticeNode;

typedef struct {
	latticeNode *chunk[LATTICE_MAX_CHUNKS];
	int chunkCount;
	int count;
	int cap;
} latticeArena;

typedef struct {
	uint64_t key;
	uint32_t node;
} latticeSlot;

typedef struct {
	latticeSlot *slots;
	uint32_t mask;
	uint32_t used;
} latticeHash;

typedef struct {
	int64_t f, g;
	uint32_t seq;
	uint32_t node;
} latticeItem;

typedef struct {
	latticeItem *items;
	int count, cap;
} latticeHeap;

/* states whose g improved after they were already expanded in the current
 * ARA* iteration. They wait here until the next (lower) epsilon. */
typedef struct {
	uint32_t *items;
	int count, cap;
} latticeIncons;

typedef struct {
	navGraph *nav;
	float leg1Start;        /* field's start-to-finish cost */
	float total;            /* ruler length */
	float vmax;             /* speed the distance heuristic divides by */
} latticeHeur;

static double nowMs( void ) {
	struct timeval tv;
	gettimeofday( &tv, NULL );
	return ( double )tv.tv_sec * 1000.0 + ( double )tv.tv_usec / 1000.0;
}

/* ---- arena ---- */

static latticeNode *arenaAt( latticeArena *a, uint32_t i ) {
	return &a->chunk[i / LATTICE_CHUNK][i % LATTICE_CHUNK];
}

static uint32_t arenaAlloc( latticeArena *a ) {
	if ( a->count >= a->cap ) return LATTICE_NO_NODE;
	if ( a->count % LATTICE_CHUNK == 0 ) {
		if ( a->chunkCount >= LATTICE_MAX_CHUNKS ) return LATTICE_NO_NODE;
		a->chunk[a->chunkCount] = malloc( sizeof( latticeNode ) * LATTICE_CHUNK );
		if ( !a->chunk[a->chunkCount] ) return LATTICE_NO_NODE;
		a->chunkCount++;
	}
	return ( uint32_t )a->count++;
}

static void arenaFree( latticeArena *a ) {
	int i;
	for ( i = 0; i < a->chunkCount; i++ ) free( a->chunk[i] );
	a->chunkCount = 0;
	a->count = 0;
}

/* ---- open-addressing bucket table ---- */

static uint32_t hashMix( uint64_t x ) {
	x ^= x >> 33;
	x *= 0xff51afd7ed558ccdULL;
	x ^= x >> 33;
	x *= 0xc4ceb9fe1a85ec53ULL;
	x ^= x >> 33;
	return ( uint32_t )x;
}

static int hashInit( latticeHash *h, int maxStates ) {
	uint32_t size = 1024;
	uint32_t i;
	while ( size < ( uint32_t )maxStates * 2u ) {
		if ( size >= ( 1u << 23 ) ) { size = 1u << 23; break; }
		size <<= 1;
	}
	h->slots = malloc( sizeof( latticeSlot ) * size );
	if ( !h->slots ) return 0;
	h->mask = size - 1;
	h->used = 0;
	for ( i = 0; i < size; i++ ) h->slots[i].node = LATTICE_NO_NODE;
	return 1;
}

static uint32_t hashFind( const latticeHash *h, uint64_t key ) {
	uint32_t i = hashMix( key ) & h->mask;
	while ( h->slots[i].node != LATTICE_NO_NODE ) {
		if ( h->slots[i].key == key ) return h->slots[i].node;
		i = ( i + 1 ) & h->mask;
	}
	return LATTICE_NO_NODE;
}

static void hashPut( latticeHash *h, uint64_t key, uint32_t node ) {
	uint32_t i = hashMix( key ) & h->mask;
	while ( h->slots[i].node != LATTICE_NO_NODE && h->slots[i].key != key )
		i = ( i + 1 ) & h->mask;
	if ( h->slots[i].node == LATTICE_NO_NODE ) h->used++;
	h->slots[i].key = key;
	h->slots[i].node = node;
}

static void hashFree( latticeHash *h ) {
	free( h->slots );
	h->slots = NULL;
}

/* ---- binary heap ---- */

static int heapLess( const latticeItem *a, const latticeItem *b ) {
	if ( a->f != b->f ) return a->f < b->f;
	/* same f: prefer the state closer to the goal, then insertion order */
	if ( a->g != b->g ) return a->g > b->g;
	return a->seq < b->seq;
}

static int heapInit( latticeHeap *h ) {
	h->cap = 4096;
	h->count = 0;
	h->items = malloc( sizeof( latticeItem ) * (unsigned long)(h->cap) );
	return h->items != NULL;
}

static void heapPush( latticeHeap *h, int64_t f, int64_t g, uint32_t seq, uint32_t node ) {
	int i;
	if ( h->count == h->cap ) {
		h->cap *= 2;
		h->items = realloc( h->items, sizeof( latticeItem ) * (unsigned long)(h->cap) );
		if ( !h->items ) {
			fprintf( stderr, "lattice: out of memory for the open list\n" );
			exit( 1 );
		}
	}
	i = h->count++;
	h->items[i].f = f;
	h->items[i].g = g;
	h->items[i].seq = seq;
	h->items[i].node = node;
	while ( i > 0 ) {
		int p = ( i - 1 ) / 2;
		latticeItem tmp;
		if ( !heapLess( &h->items[i], &h->items[p] ) ) break;
		tmp = h->items[i];
		h->items[i] = h->items[p];
		h->items[p] = tmp;
		i = p;
	}
}

static latticeItem heapPop( latticeHeap *h ) {
	latticeItem top = h->items[0];
	latticeItem last = h->items[--h->count];
	int i = 0;
	if ( h->count > 0 ) {
		h->items[0] = last;
		for ( ;; ) {
			int l = i * 2 + 1, r = l + 1, m = i;
			latticeItem tmp;
			if ( l < h->count && heapLess( &h->items[l], &h->items[m] ) ) m = l;
			if ( r < h->count && heapLess( &h->items[r], &h->items[m] ) ) m = r;
			if ( m == i ) break;
			tmp = h->items[i];
			h->items[i] = h->items[m];
			h->items[m] = tmp;
			i = m;
		}
	}
	return top;
}

static void heapFree( latticeHeap *h ) {
	free( h->items );
	h->items = NULL;
}

/* ---- ARA* helpers ---- */

static void pushNode( latticeHeap *heap, latticeNode *n, uint32_t idx,
	double eps, uint32_t *seq ) {
	n->inOpen = 1;
	heapPush( heap, n->g + ( int64_t )( eps * (double)(n->h) + 0.5 ), n->g, ( *seq )++, idx );
}

/* A lower epsilon changes every f-value, so the heap order changes with it.
 * Rebuilding from the arena is O(states) and happens only a few times. */
static void heapRebuild( latticeHeap *heap, latticeArena *a, double eps, uint32_t *seq ) {
	int i;
	heap->count = 0;
	for ( i = 0; i < a->count; i++ ) {
		latticeNode *n = arenaAt( a, ( uint32_t )i );
		if ( !n->inOpen ) continue;
		n->inOpen = 0;
		pushNode( heap, n, ( uint32_t )i, eps, seq );
	}
}

static int inconsPush( latticeIncons *l, uint32_t node ) {
	if ( l->count == l->cap ) {
		l->cap = l->cap ? l->cap * 2 : 1024;
		l->items = realloc( l->items, sizeof( uint32_t ) * (unsigned long)(l->cap) );
		if ( !l->items ) {
			fprintf( stderr, "lattice: out of memory for INCONS\n" );
			exit( 1 );
		}
	}
	l->items[l->count++] = node;
	return 1;
}

static void inconsFree( latticeIncons *l ) {
	free( l->items );
	l->items = NULL;
}

/* ---- state, key, heuristic ---- */

/* airborne, descending, no walkable landing within the next 0.48 s: a
 * hop chain that reaches this state cannot continue, and the void would
 * otherwise feed the search forever */
/* ---- one expansion's hop chains, rolled in parallel ----
 * Every (heading, side, jump mode) chain of an expansion depends only on
 * the expanded state, so the workers roll them into their own slots and
 * the merge below then runs the serial insertion logic over the slots in
 * the original loop order. The result does not depend on the thread
 * count or on timing. */
typedef struct {
	simPlayer state;
	int edgeSlams;       /* slams over the chain so far */
	float edgeLoss;
	float s, cross;      /* the state's ruler projection */
} latticeHopOut;

typedef struct {
	int heading, side, jumpMode;
	int count;           /* hops kept: the chain stops where the serial loop broke */
	latticeHopOut *hops;
} latticeTask;

typedef struct {
	const simWorld *w;
	const refPoint *refs;
	const float *arc;
	int refCount;
	const latticeCfg *cfg;
	const simPlayer *from;
	const float *offsets;
	int maxHops, tickCap;
	latticeTask *tasks;
	int taskCount;
	atomic_int next;
} latticeRollCtx;

static int latticeStranded( const simWorld *w, const simPlayer *p );

/* --stall: true once the best has stood for cfg->stallSeconds. The clock
 * starts at the first solution and restarts at every improvement. */
static int latticeStalled( const latticeCfg *cfg, int64_t best, long long *seen, double *since ) {
	if ( cfg->stallSeconds <= 0.0f || best < 0 ) return 0;
	if ( *seen < 0 || best < *seen ) {
		*seen = best;
		*since = nowMs();
		return 0;
	}
	return nowMs() - *since > (double)(cfg->stallSeconds) * 1000.0;
}

static int latticeAtGoal( const latticeCfg *cfg, const simPlayer *p ) {
	const float *b = cfg->goalBox;
	return cfg->hasGoal && !p->dead && simGrounded( &p->ps )
		&& ( !cfg->goalNeedsRL || p->hasRL )
		&& ( cfg->goalAmmo <= 0 || ( p->hasRL && p->ps.ammo[WP_ROCKET_LAUNCHER] >= cfg->goalAmmo ) )
		&& ( cfg->goalHealth <= 0 || p->ps.stats[STAT_HEALTH] >= cfg->goalHealth )
		&& ( cfg->goalSpeed <= 0.0f || p->ps.velocity[0] * p->ps.velocity[0]
			+ p->ps.velocity[1] * p->ps.velocity[1] >= cfg->goalSpeed * cfg->goalSpeed )
		&& p->ps.origin[0] >= b[0] && p->ps.origin[0] <= b[1]
		&& p->ps.origin[1] >= b[2] && p->ps.origin[1] <= b[3]
		&& p->ps.origin[2] >= b[4] && p->ps.origin[2] <= b[5];
}

static void latticeRollTask( latticeRollCtx *c, latticeTask *t ) {
	simPlayer child = *c->from;
	int hc, edgeSlams = 0;
	float edgeLoss = 0.0f;
	t->count = 0;
	for ( hc = 1; hc <= c->maxHops; hc++ ) {
		int tookOff = 0, used, seg = 0;
		int prevSteps = child.steps;
		latticeHopOut *o;
		used = hopGraphRollMode( c->w, c->refs, c->arc, c->refCount, c->cfg->look, &child,
			c->offsets[t->heading], t->side, t->jumpMode,
			t->jumpMode == HOP_JUMP_WALK ? c->cfg->walkHop : c->tickCap, NULL, &tookOff );
		edgeSlams += hopGraphSlamCount();
		edgeLoss += hopGraphSlamLoss();
		if ( used <= 0 || child.dead ) break;
		if ( child.steps <= prevSteps ) break;
		if ( latticeStranded( c->w, &child ) ) break;
		if ( c->cfg->crashJunk && edgeSlams > 0 ) break;
		o = &t->hops[t->count++];
		o->state = child;
		o->edgeSlams = edgeSlams;
		o->edgeLoss = edgeLoss;
		o->s = stitchProjectLine( c->refs, c->arc, c->refCount, &seg, child.ps.origin, &o->cross );
		if ( child.finished || latticeAtGoal( c->cfg, &child ) ) break;
	}
}

static void latticeRollRange( void *ctx, int tid, int from, int to ) {
	latticeRollCtx *c = ( latticeRollCtx * )ctx;
	int k;
	( void )tid; ( void )from; ( void )to;
	/* one range per worker; the tasks are handed out one at a time, since
	 * a walk hop costs 24 ticks and a fall can cost 1,200 */
	while ( ( k = atomic_fetch_add( &c->next, 1 ) ) < c->taskCount )
		latticeRollTask( c, &c->tasks[k] );
}

static int latticeStranded( const simWorld *w, const simPlayer *p ) {
	vec3_t n;
	if ( simGrounded( &p->ps ) ) return 0;
	if ( p->ps.velocity[2] > 0 ) return 0;
	if ( p->trigSteps >= 0 && p->steps - p->trigSteps < 400 ) return 0;
	return !searchLandingPlane( w, &p->ps, 60, n );
}

/* the same bucket shape hopKey uses, plus vertical speed, haste and the
 * timer latch. A bucket is a decision point, not a physical equivalence:
 * two states in one bucket are treated as one by the search */
static float latticeBucketAt( float s, float startArc, float finishArc, float bucket, float midBucket, float endBand ) {
	if ( midBucket <= 0.0f || endBand <= 0.0f ) return bucket;
	if ( fabsf( s - startArc ) <= endBand || fabsf( finishArc - s ) <= endBand )
		return bucket;
	return midBucket;
}

/* the key itself lives in latticekey.c so the unit suite can pin it */
static uint64_t latticeKeyAt( float s, float cross, const simPlayer *p, float bucket ) {
	return latticeStateKey( s, cross, p, bucket );
}

static double latticeHAt( const latticeHeur *H, float s, const simPlayer *p ) {
	float d = H->total - s;
	if ( H->nav ) {
		/* before the timer starts the runner still has to reach the line:
		 * leg 0 is the remaining cost to the start, leg1Start the rest */
		float c = navCostToGo( H->nav, p->started ? 1 : 0, p->ps.origin );
		if ( c >= 0.0f )
			d = p->started ? c : c + H->leg1Start;
	}
	if ( d < 0.0f ) d = 0.0f;
	return ( double )d / (double)(H->vmax) * 1000.0;
}

/* the circle-jump windup: a beam chase from the spawn to the start line,
 * then the handover state the A* continues from. The gate logic is the
 * one the removed OMPL glue used: a course that doubles back over its own
 * line gets an align gate further along and an off-axis first gate. */
#define LATTICE_MAX_ROOTS 12

float latticeSpeedSeen;
float latticeSpeedUsed;

static void latticeSeeSpeed( const simPlayer *p ) {
	float v;
	if ( p->dead ) return;
	v = sqrtf( p->ps.velocity[0] * p->ps.velocity[0] + p->ps.velocity[1] * p->ps.velocity[1] );
	if ( v > latticeSpeedSeen ) latticeSpeedSeen = v;
}

static simPlayer *latticeChildRoot;
static plan *latticeChildPre;
/* --windup-to: the launch lip the grounded windup runs to. Set from the
 * cfg in runLattice, read by latticeEntry. */
static float latticeWindupTo[2];
static qboolean latticeHasWindupTo;
/* --windup-loop, read by latticeEntry the same way */
static const latticeCfg *latticeLoopCfg;

static int latticeEntry( const simWorld *w, const refPoint *refs, const float *arc,
	int refCount, plan *pres, simPlayer *entries, int maxEntries, qboolean fanOut,
	qboolean corner ) {
	vec3_t center;
	refPoint gate, align;
	float cross, lineArc, gateArc, courseDirX = 0.0f, courseDirY = 1.0f;
	int seg = 0, ticks = 0;
	if ( !w->hasStart ) return 0;
	memset( entries, 0, sizeof( *entries ) * ( size_t )maxEntries );
	memset( &align, 0, sizeof( align ) );
	VectorSet( center, ( w->startMins[0] + w->startMaxs[0] ) * 0.5f,
		( w->startMins[1] + w->startMaxs[1] ) * 0.5f,
		( w->startMins[2] + w->startMaxs[2] ) * 0.5f );
	lineArc = stitchProjectLine( refs, arc, refCount, &seg, center, &cross );
	gateArc = lineArc + 140.0f;
	if ( gateArc > arc[refCount - 1] ) gateArc = arc[refCount - 1];
	stitchPointAt( refs, arc, refCount, gateArc, &gate );
	{
		refPoint before, after;
		float dot, t1 = lineArc - 100.0f, t2 = lineArc + 300.0f;
		float tx, ty, tlen;
		if ( t1 < 0.0f ) t1 = 0.0f;
		if ( t2 > arc[refCount - 1] ) t2 = arc[refCount - 1];
		stitchPointAt( refs, arc, refCount, t1, &before );
		stitchPointAt( refs, arc, refCount, t2, &after );
		tx = after.x - before.x;
		ty = after.y - before.y;
		tlen = sqrtf( tx * tx + ty * ty );
		if ( tlen > 1.0f ) {
			courseDirX = tx / tlen;
			courseDirY = ty / tlen;
		}
		dot = tx * ( gate.x - before.x ) + ty * ( gate.y - before.y );
		if ( dot < 0.0f ) {
			float alignArc = lineArc + 700.0f;
			if ( alignArc > arc[refCount - 1] ) alignArc = arc[refCount - 1];
			stitchPointAt( refs, arc, refCount, alignArc, &align );
			gate.x -= 100.0f;
			gate.y = w->startMins[1] - 250.0f;
			ticks = 500;
		}
	}
	if ( ticks < 150 ) ticks = 150;
	if ( latticeLoopCfg && latticeLoopCfg->windupLoopCount > 0 ) {
		/* the windup laps the spawn room through the given gates, then
		 * crosses toward a point 400 units down the line */
		refPoint aim;
		const latticeCfg *lc = latticeLoopCfg;
		float aimArc = lineArc + 400.0f;
		if ( aimArc > arc[refCount - 1] ) aimArc = arc[refCount - 1];
		stitchPointAt( refs, arc, refCount, aimArc, &aim );
		{
			/* the crossing vz spans a fall from the room's floor
			 * (about -400) to a fresh jump (270): N equal bands, one
			 * root each, and the lattice keeps the best run */
			int bands = lc->windupLoopBands > 0 ? lc->windupLoopBands : 1, b, got = 0;
			if ( bands > maxEntries ) bands = maxEntries;
			for ( b = 0; b < bands; b++ ) {
				/* --windup K builds band K alone: several roots go to the
				 * forked per-root search, which deadlocks once the
				 * beam's thread pool has started */
				if ( lc->windup >= 0 && b != lc->windup ) continue;
				float lo = bands == 1 ? -1.0e9f : -400.0f + 680.0f * (float)(b) / (float)(bands);
				float hi = bands == 1 ? 1.0e9f : -400.0f + 680.0f * (float)(b + 1) / (float)(bands);
				if ( b == 0 && bands > 1 ) lo = -1.0e9f;
				if ( b == bands - 1 && bands > 1 ) hi = 1.0e9f;
				memset( &pres[got], 0, sizeof( pres[got] ) );
				if ( searchWindupLoop( w, ( const float ( * )[2] )lc->windupLoop, lc->windupLoopCount,
					lo, hi, aim.x, aim.y, lc->windupLoopWidth > 0 ? lc->windupLoopWidth : 256,
					lc->windupLoopTicks > 0 ? lc->windupLoopTicks : 900, &pres[got], &entries[got] ) > 0 )
					got++;
			}
			if ( got > 0 ) return got;
		}
		printf( "lattice: loop windup never crossed after its last gate\n" );
		return 0;
	}
	/* A start line that hangs over a pit cannot be stood in. Hand over
	 * on the last floor before it with the fastest grounded state the
	 * windup beam finds, and let the first hop jump the line and the
	 * pit together. kragle-funrun's line starts 96 units past the spawn
	 * platform's edge and 500 units above the pit. */
	{
		static const vec3_t pmins = { -15, -15, -24 }, pmaxs = { 15, 15, 32 };
		vec3_t a, b;
		trace_t tr;
		VectorCopy( center, a );
		a[2] = w->startMaxs[2] + 32.0f;
		VectorCopy( a, b );
		b[2] = w->startMins[2] - 512.0f;
		simTraceBox( &tr, a, b, pmins, pmaxs, MASK_PLAYERSOLID );
		if ( tr.fraction >= 1.0f || tr.endpos[2] < w->spawnOrigin[2] - 64.0f ) {
			/* the gate sits at the line's near face; the grounded
			 * requirement makes the beam hand over on the last floor
			 * before the pit, which is the takeoff the first hop needs */
			float gx, gy;
			if ( w->startMaxs[0] - w->startMins[0] < w->startMaxs[1] - w->startMins[1] ) {
				gx = ( w->spawnOrigin[0] < ( w->startMins[0] + w->startMaxs[0] ) * 0.5f )
					? w->startMins[0] : w->startMaxs[0];
				gy = ( w->startMins[1] + w->startMaxs[1] ) * 0.5f;
			} else {
				gx = ( w->startMins[0] + w->startMaxs[0] ) * 0.5f;
				gy = ( w->spawnOrigin[1] < ( w->startMins[1] + w->startMaxs[1] ) * 0.5f )
					? w->startMins[1] : w->startMaxs[1];
			}
			if ( latticeHasWindupTo ) {
				float wdx = latticeWindupTo[0] - gx, wdy = latticeWindupTo[1] - gy;
				float wl = sqrtf( wdx * wdx + wdy * wdy );
				if ( wl > 1.0f ) { wdx /= wl; wdy /= wl; }
				else { wdx = courseDirX; wdy = courseDirY; }
				if ( searchPrestartGroundedTo( w, gx, gy, latticeWindupTo[0], latticeWindupTo[1],
					wdx, wdy, 512, 900, qfalse, &pres[0], &entries[0] ) > 0 ) {
					printf( "lattice: full-straight windup to %.0f %.0f, speed %.0f\n",
						(double)(latticeWindupTo[0]), (double)(latticeWindupTo[1]),
						(double)(sqrtf( entries[0].ps.velocity[0] * entries[0].ps.velocity[0]
							+ entries[0].ps.velocity[1] * entries[0].ps.velocity[1] )) );
					return 1;
				}
			}
			if ( searchPrestartGrounded( w, gx, gy, courseDirX, courseDirY,
				96, 250, &pres[0], &entries[0] ) > 0 ) {
				printf( "lattice: start line over a pit, grounded handover at %.0f %.0f\n", (double)(gx), (double)(gy) );
				return 1;
			}
		}
	}
	if ( corner ) {
		/* Hand the windup over at the first corner past the line, not
		 * at the crossing. The beam then has the whole run-up to turn
		 * and can ride the corner face while the timer is already
		 * running, which is how the record enters Stone Halls' west
		 * hall: the line crossing alone is too early to carry a
		 * heading fast enough for the corner. */
		int v;
		for ( v = 1; v + 1 < refCount; v++ ) {
			float ax = refs[v].x - refs[v - 1].x, ay = refs[v].y - refs[v - 1].y;
			float bx = refs[v + 1].x - refs[v].x, by = refs[v + 1].y - refs[v].y;
			float la = sqrtf( ax * ax + ay * ay ), lb = sqrtf( bx * bx + by * by );
			if ( arc[v] <= lineArc + 32.0f || la < 1.0f || lb < 1.0f ) continue;
			if ( ( ax * bx + ay * by ) / ( la * lb ) > cosf( 20.0f * ( float )M_PI / 180.0f ) ) continue;
			stitchPointAt( refs, arc, refCount, arc[v] + 120.0f, &align );
			searchBeamNoSlams = 1;
			if ( searchPrestart( w, gate.x, gate.y, align.x, align.y,
				courseDirX, courseDirY, 256, 250, &pres[0], &entries[0] ) > 0 ) {
				searchBeamNoSlams = 0;
				printf( "lattice: corner windup hands over past (%.0f %.0f)\n", (double)(align.x), (double)(align.y) );
				return 1;
			}
			searchBeamNoSlams = 0;
			/* no clean windup reaches this corner: fall through to the
			 * ordinary crossing handover */
			break;
		}
	}
	if ( ticks > 150 || maxEntries < 2 || !fanOut ) {
		/* a course that doubles back over its line keeps its one
		 * dodge windup */
		if ( searchPrestart( w, gate.x, gate.y, align.x, align.y, courseDirX, courseDirY,
			96, ticks, &pres[0], &entries[0] ) > 0 )
			return 1;
		if ( getenv( "PUFFLING_TRACE_PRESTART" ) )
			printf( "lattice: prestart failed, gate %.0f %.0f align %.0f %.0f dir %.2f %.2f ticks %d arc %.0f\n",
				(double)(gate.x), (double)(gate.y), (double)(align.x), (double)(align.y), (double)(courseDirX), (double)(courseDirY), ticks, (double)(lineArc) );
		return 0;
	}
	{
		/* The windup that crosses fastest is not the one that runs the
		 * course fastest: Stone Halls' beam crossed at 540 ups heading
		 * straight up the start room, and no hop could turn that into
		 * the west hall before the far wall took 390 ups (the record
		 * crosses at 506, already 16 degrees left, and cuts the
		 * doorway). Each windup in the fan hands over at its crossing
		 * with the most velocity along one direction, and every windup
		 * becomes a root: the search picks by run time. */
		static const float fan[] = { 0.0f, -20.0f };
		static const float along[] = { 0.0f, 100.0f, 200.0f, 400.0f, 700.0f };
		int f, n = 0, v;
		memset( &pres[0], 0, sizeof( pres[0] ) );
		if ( searchPrestart( w, gate.x, gate.y, 0.0f, 0.0f, courseDirX, courseDirY,
			96, ticks, &pres[0], &entries[0] ) > 0 )
			n++;
		else
			planFree( &pres[0] );
		for ( f = 0; f < ( int )( sizeof( fan ) / sizeof( fan[0] ) ) && n < maxEntries; f++ ) {
			float a = fan[f] * ( float )M_PI / 180.0f, ca = cosf( a ), sa = sinf( a );
			float dx = courseDirX * ca - courseDirY * sa, dy = courseDirX * sa + courseDirY * ca;
			memset( &pres[n], 0, sizeof( pres[n] ) );
			if ( searchWindupCross( w, center[0] + dx * 200.0f, center[1] + dy * 200.0f,
				dx, dy, 256, 250, &pres[n], &entries[n] ) > 0 ) {
				printf( "lattice: windup %d crosses toward %+.0f degrees\n", n, (double)(fan[f]) );
				n++;
			} else {
				planFree( &pres[n] );
			}
		}
		/* the first corner past the line: a crossing pointed at it (and
		 * at points further along its exit) is how the record enters
		 * Stone Halls' west hall, cutting the doorway's jamb */
		for ( v = 1; v + 1 < refCount; v++ ) {
			float ax = refs[v].x - refs[v - 1].x, ay = refs[v].y - refs[v - 1].y;
			float bx = refs[v + 1].x - refs[v].x, by = refs[v + 1].y - refs[v].y;
			float la = sqrtf( ax * ax + ay * ay ), lb = sqrtf( bx * bx + by * by );
			if ( arc[v] <= lineArc + 32.0f || la < 1.0f || lb < 1.0f ) continue;
			if ( ( ax * bx + ay * by ) / ( la * lb ) > cosf( 20.0f * ( float )M_PI / 180.0f ) ) continue;
			for ( f = 0; f < ( int )( sizeof( along ) / sizeof( along[0] ) ) && n < maxEntries; f++ ) {
				refPoint target;
				stitchPointAt( refs, arc, refCount, arc[v] + along[f], &target );
				memset( &pres[n], 0, sizeof( pres[n] ) );
				if ( searchWindupAim( w, target.x, target.y, 256, 250, &pres[n], &entries[n] ) > 0 ) {
					printf( "lattice: windup %d aims at the corner %+.0f (%.0f %.0f)\n",
						n, (double)(along[f]), (double)(target.x), (double)(target.y) );
					n++;
				} else {
					planFree( &pres[n] );
				}
			}
			break;
		}
		return n;
	}
}

/* PUFFLING_CURV: ms of cost per degree an edge turns the velocity heading.
 * 0 keeps the pure time cost. */
static float curvBeta = -1.0f;
static float curvBetaGet( void ) {
	const char *s = getenv( "PUFFLING_CURV" );
	return curvBeta = s ? ( float )atof( s ) : 0.0f;
}

void latticeDefaults( latticeCfg *c ) {
	memset( c, 0, sizeof( *c ) );
	c->seconds = 60.0;
	c->weight = 3.0f;   /* initial ARA* inflation */
	c->look = 420.0f;
	c->hSpeed = 1200.0f;
	/* the settings every measurement in the README used; headings is the
	 * Stone Halls best (17); Haste and Rhythm and Lava Ledges measured
	 * best at 11 */
	c->bucket = 0.35f;
	c->midBucket = 1.0f;
	c->endBand = 1200.0f;
	c->maxHops = 4;
	c->jumpModes = qfalse;
	c->reopt = qtrue;
	c->maxStates = 300000;
	c->headings = 17;
	c->headingRange = 30.0f;
	c->sides = qfalse;
	c->walkHop = 0;
	c->tickCap = 120;
	c->prestart = qtrue;
	c->mergePos = 24.0f;
	c->mergeVel = 40.0f;
	c->crashJunk = getenv( "PUFFLING_CRASHJUNK" ) != NULL;
	c->skimModes = getenv( "PUFFLING_SKIMS" ) != NULL;
	c->crashPrice = 0.0f;
	c->crashLossPrice = 0.0f;
	{
		const char *cp = getenv( "PUFFLING_CRASH_PRICE" );
		if ( cp ) {
			float v = ( float )atof( cp );
			if ( v > 0.0f ) c->crashPrice = v;
		}
		const char *cl = getenv( "PUFFLING_CRASH_LOSS" );
		if ( cl ) {
			float v = ( float )atof( cl );
			if ( v > 0.0f ) c->crashLossPrice = v;
		}
	}
	c->coarse = 16.0f;   /* the field is a routing guide; a 16-unit grid
	                      * halves each axis and the ruler keeps the fine
	                      * 8-unit line for aiming */
	c->windupFan = qfalse;
	c->cornerWindup = qfalse;
	c->windup = -1;
	c->cutFrom = 1000.0f;
	c->cutStep = 500.0f;
	c->cutTick = -1;
	c->cutOffset = 0;
	c->cutAir = qfalse;
	c->firstJump = qfalse;
}

/* a merge test against the archive: replay the archived run's remaining
 * commands from this state, open loop, and keep the cheapest finish */
typedef struct {
	const simWorld *w;
	const simPlayer *child;
	int64_t ng;           /* the child's search cost */
	int elapsed;          /* its run ms so far */
	int64_t bound;        /* the cost to beat (-1: none yet) */
	int found, index, run;
	int64_t cost;
	int verified;
} latticeMergeCtx;

static int latticeMergeVisit( archive *a, int index, void *vctx ) {
	latticeMergeCtx *m = vctx;
	const archiveEntry *e = &a->e[index];
	const simCmd *cmds;
	int n, k, limit;
	simPlayer q;
	int64_t bound = m->found ? m->cost : m->bound;
	if ( m->ng >= a->tried[index] ) return 0;
	if ( bound >= 0 && m->ng + e->remain >= bound + 200 ) return 0;
	a->tried[index] = m->ng;
	n = archiveSuffix( a, index, &cmds );
	q = *m->child;
	limit = e->remain / simStepMs + 250;
	for ( k = 0; k < n && k < limit && !q.finished && !q.dead; k++ ) simStep( m->w, &q, &cmds[k] );
	m->verified++;
	if ( q.finished && !q.dead ) {
		int run = simRunTimeMs( &q );
		int64_t cost = m->ng + ( run - m->elapsed );
		if ( run > 0 && ( bound < 0 || cost < bound ) ) {
			m->found = 1;
			m->index = index;
			m->run = run;
			m->cost = cost;
		}
	}
	return 0;
}

[[nodiscard]] int runLattice( const simWorld *w, const char *ruler, const latticeCfg *cfg, plan *out ) {
	refPoint *refs;
	float *arc;
	int refCount, i, headingCount, tickCap;
	float offsets[32];
	float bucket, midBucket, endBand, startArc = 0.0f, finishArc = 0.0f;
	int sideCount, maxHops, jmCount, jumpModeList[6];
	simPlayer root, roots[LATTICE_MAX_ROOTS];
	plan pre, pres[LATTICE_MAX_ROOTS];
	int rootCount = 1, chosenRoot = 0;
	qboolean useEntry = qfalse;
	latticeArena arena;
	latticeHash hash;
	latticeHeap heap;
	latticeIncons incons;
	latticeHeur H;
	latticeTask *rollTasks = NULL;
	latticeHopOut *rollHops = NULL;
	latticeRollCtx rollCtx;
	parPool *rollPool = NULL;
	int traceExpand = getenv( "PUFFLING_TRACE_EXPAND" ) != NULL;
	int traceLattice = getenv( "PUFFLING_LATTICE_TRACE" ) != NULL;
	uint32_t rootNode;
	int64_t best = -1;
	int64_t bestCost = -1;   /* g of the best finish (time + slam price) */
	uint32_t bestParent = LATTICE_NO_NODE;
	int bestHeading = -1;
	int bestSide = 0;
	int bestHops = 1;
	int bestJumpMode = 0;
	double t0, firstMs = -1.0, buildMs;
	double eps;
	uint32_t epoch = 1;
	uint32_t seq = 0;
	uint32_t expansions = 0;
	float frontierArc = -1.0f;
	int frontierOnly = 0, goalHit = 0;
	long long passBest = -1;
	double improvedMs = 0.0;
	simPlayer frontier;
	/* the edge that reached the frontier, so a search without a finish can
	 * still write how far it got (PUFFLING_LATTICE_FRONTIER) */
	uint32_t frontierParent = LATTICE_NO_NODE;
	int frontierHeading = -1, frontierSide = 0, frontierHops = 1, frontierJump = 0;
	int chain[LATTICE_MAX_CHAIN];
	int8_t chainSide[LATTICE_MAX_CHAIN];
	uint8_t chainHops[LATTICE_MAX_CHAIN];
	uint8_t chainJump[LATTICE_MAX_CHAIN];
	int chainCount, ms, rc = -1;
	archive arch;
	int bestMerge = -1, mergeChecks = 0, mergeFinishes = 0;

	memset( &arch, 0, sizeof( arch ) );
	latticeSpeedSeen = 0.0f;
	latticeSpeedUsed = cfg->hSpeed > 1.0f ? cfg->hSpeed : 1200.0f;
	memset( &arena, 0, sizeof( arena ) );
	memset( &heap, 0, sizeof( heap ) );
	memset( &hash, 0, sizeof( hash ) );
	memset( &incons, 0, sizeof( incons ) );
	memset( &H, 0, sizeof( H ) );
	memset( &pre, 0, sizeof( pre ) );
	memset( pres, 0, sizeof( pres ) );
	memset( &frontier, 0, sizeof( frontier ) );
	latticeHasWindupTo = cfg->hasWindupTo;
	latticeLoopCfg = cfg->windupLoopCount > 0 ? cfg : NULL;
	if ( cfg->hasWindupTo ) {
		latticeWindupTo[0] = cfg->windupTo[0];
		latticeWindupTo[1] = cfg->windupTo[1];
	}

	stitchNavFieldOff = 1;
	refCount = stitchLoadLine( ruler, w, &refs );
	stitchNavFieldOff = 0;
	if ( refCount <= 0 ) {
		fprintf( stderr, "lattice: cannot load ruler %s\n", ruler );
		return -1;
	}
	/* stitchLoadLine returned a positive count, and both buffers come from
	 * the checked allocators: every arc[refCount - 1] below is valid. */
	__builtin_assume( refCount > 0 );
	__builtin_assume( refs != NULL );
	arc = stitchBuildArc( refs, refCount );
	__builtin_assume( arc != NULL );

	if ( latticeChildRoot ) {
		/* a portfolio child: the parent's windup, already rolled */
		roots[0] = *latticeChildRoot;
		pres[0] = *latticeChildPre;
		latticeChildRoot = NULL;
		latticeChildPre = NULL;
		rootCount = 1;
		useEntry = qtrue;
	} else if ( cfg->prefix ) {
		/* hand over from a given plan (the record-following stitcher
		 * runs the corners a second faster than the hops; the hops run
		 * the straights faster): roll it, and cut at every cutStep of
		 * ruler arc past cutFrom, on the tick of a landing so each root
		 * starts a hop the way the search's own states do */
		plan pp = planParse( cfg->prefix );
		simPlayer q;
		plan acc;
		int t, tk, wasAir = 0;
		float nextCut = cfg->cutFrom;
		int exactCut = cfg->cutTick;
		int cutCountdown = -1;
		memset( &acc, 0, sizeof( acc ) );
		simInitPlayer( w, &q );
		rootCount = 0;
		for ( t = 0; t < pp.count && !q.finished && rootCount < LATTICE_MAX_ROOTS; t++ ) {
			for ( tk = 0; tk < pp.rows[t].ticks && !q.finished; tk++ ) {
				simCmd cmd;
				float cross, s;
				int seg = 0;
				planRowCmd( &pp.rows[t], tk, &cmd );
				simStep( w, &q, &cmd );
				planPushW( &acc, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, cmd.pitch, cmd.attack, cmd.weapon );
				s = stitchProjectLine( refs, arc, refCount, &seg, q.ps.origin, &cross );
				if ( cutCountdown < 0 && rootCount < LATTICE_MAX_ROOTS
					&& ( exactCut >= 0
						? ( q.steps >= exactCut && simGrounded( &q.ps ) )
						: ( q.started && s >= nextCut
							&& ( cfg->cutAir ? !simGrounded( &q.ps )
								: ( wasAir && simGrounded( &q.ps ) ) ) ) ) ) {
					/* cfg->cutOffset rolls the plan's own next ticks
					 * (the leave-the-ground jump) before the handover:
					 * a root on the landing tick has the jump key held or
					 * not yet pressed, and the search then rides the floor
					 * out of a fast landing */
					cutCountdown = cfg->cutOffset;
					if ( exactCut >= 0 ) exactCut = -1;
				}
				if ( cutCountdown == 0 ) {
					int r;
					roots[rootCount] = q;
					memset( &pres[rootCount], 0, sizeof( pres[rootCount] ) );
					for ( r = 0; r < acc.count; r++ )
						planPushW( &pres[rootCount], 1, ( int )acc.rows[r].f0, ( int )acc.rows[r].r0,
							( int )acc.rows[r].u0, acc.rows[r].yaw0, acc.rows[r].pitch0, ( int )acc.rows[r].a0, ( int )acc.rows[r].w0 );
					printf( "lattice: cut %d at arc %.0f, %.0f %.0f, speed %.0f, tick %d\n", rootCount, (double)(s),
						(double)(q.ps.origin[0]), (double)(q.ps.origin[1]),
						(double)(sqrtf( q.ps.velocity[0] * q.ps.velocity[0] + q.ps.velocity[1] * q.ps.velocity[1] )), q.steps );
					rootCount++;
					nextCut = s + cfg->cutStep;
					cutCountdown = -1;
				} else if ( cutCountdown > 0 ) {
					cutCountdown--;
				}
				wasAir = !simGrounded( &q.ps );
			}
		}
		planFree( &pp );
		planFree( &acc );
		if ( rootCount == 0 ) {
			fprintf( stderr, "lattice: the prefix plan never reached the first cut\n" );
			goto done;
		}
		useEntry = qtrue;
	} else if ( cfg->prestart
		&& ( rootCount = latticeEntry( w, refs, arc, refCount, pres, roots, LATTICE_MAX_ROOTS,
			cfg->windupFan, cfg->cornerWindup ) ) > 0 ) {
		useEntry = qtrue;
	} else {
		rootCount = 1;
		simInitPlayer( w, &roots[0] );
	}
	if ( cfg->windup >= 0 && cfg->windup < rootCount ) {
		roots[0] = roots[cfg->windup];
		plan tmp = pres[0];
		pres[0] = pres[cfg->windup];
		pres[cfg->windup] = tmp;
		rootCount = 1;
	}
	/* every branch above either produced at least one root or jumped to
	 * done (the prefix and windup fan both check their count). */
	__builtin_assume( rootCount >= 1 && rootCount <= LATTICE_MAX_ROOTS );
	root = roots[0];
	/* The windup prefix is rolled before the search, so the search cannot
	 * reject a slam it contains. With a hard reject, refuse a prefix that
	 * slams rather than hand back a plan that starts with one. The fan
	 * branch checks its prefixes in the parent replay instead, because it
	 * must compare whole plans across windups. */
	if ( cfg->crashJunk && rootCount == 1 ) {
		simPlayer q;
		int t, tk, prefixSlams = 0;
		simInitPlayer( w, &q );
		for ( t = 0; t < pres[0].count; t++ ) {
			for ( tk = 0; tk < pres[0].rows[t].ticks; tk++ ) {
				simCmd cmd;
				planRowCmd( &pres[0].rows[t], tk, &cmd );
				simStep( w, &q, &cmd );
				if ( simStepContact.hit && simStepContact.cls == SIM_CONTACT_WALL )
					prefixSlams++;
			}
		}
		if ( prefixSlams > 0 ) {
			printf( "lattice: the windup prefix slams %d times\n", prefixSlams );
			rc = -1;
			goto done;
		}
		if ( getenv( "PUFFLING_TRACE_PREFIX" ) )
			printf( "lattice: windup prefix %d rows, %d slams\n", pres[0].count, prefixSlams );
	}
	if ( rootCount > 1 ) {
		/* One search per windup, each in its own process (the search
		 * state is file-static). Sharing one search loses: windups'
		 * states meet in the same buckets, the lower g evicts the
		 * better-moving state, and the shared run measured 17.12 s
		 * against 16.77 s for the first windup alone. The parent
		 * re-rolls every child's plan and keeps the fastest; ties go
		 * to the lower windup, so the result is deterministic. */
		char paths[LATTICE_MAX_ROOTS][96];
		pid_t pids[LATTICE_MAX_ROOTS];
		int k, bestK = -1, bestRun = -1;
		int64_t bestFanCost = -1;
		fflush( stdout );
		for ( k = 0; k < rootCount; k++ ) {
			snprintf( paths[k], sizeof( paths[k] ), "/tmp/puffling-lattice-%d-%d.tas", ( int )getpid(), k );
			pids[k] = fork();
			if ( pids[k] == 0 ) {
				latticeCfg sub = *cfg;
				plan childOut;
				int run;
				if ( !freopen( "/dev/null", "w", stdout ) ) _exit( 2 );
				char childHops[128];
				sub.windupFan = qfalse;
				/* each child its own hop list: a shared path kept
				 * whichever child exited last, and optim then re-rolled
				 * another windup's hops from this one's prefix */
				snprintf( childHops, sizeof( childHops ), "%s.hops", paths[k] );
				if ( cfg->hopsOut ) sub.hopsOut = childHops;
				latticeChildRoot = &roots[k];
				latticeChildPre = &pres[k];
				memset( &childOut, 0, sizeof( childOut ) );
				run = runLattice( w, ruler, &sub, &childOut );
				/* exact floats: the parent re-rolls this file, and a
				 * 4-decimal yaw can cross a view angle */
				if ( run > 0 ) planWriteExact( &childOut, paths[k] );
				{
					/* the parent's latticeSpeedSeen covers every windup */
					char sp[128];
					FILE *sf;
					snprintf( sp, sizeof( sp ), "%s.speed", paths[k] );
					sf = fopen( sp, "w" );
					if ( sf ) {
						fprintf( sf, "%.9g %.9g\n", (double)(latticeSpeedSeen), (double)(latticeSpeedUsed) );
						fclose( sf );
					}
				}
				_exit( run > 0 ? 0 : 1 );
			}
		}
		for ( k = 0; k < rootCount; k++ ) {
			int status = 0, t, run = -1, slams = 0;
			float loss = 0.0f;
			if ( pids[k] > 0 ) waitpid( pids[k], &status, 0 );
			{
				char sp[128];
				FILE *sf;
				float seen = 0.0f, used = 0.0f;
				snprintf( sp, sizeof( sp ), "%s.speed", paths[k] );
				sf = fopen( sp, "r" );
				if ( sf ) {
					if ( fscanf( sf, "%f %f", &seen, &used ) == 2 ) {
						if ( seen > latticeSpeedSeen ) latticeSpeedSeen = seen;
						if ( used > latticeSpeedUsed ) latticeSpeedUsed = used;
					}
					fclose( sf );
				}
				unlink( sp );
			}
			if ( pids[k] > 0 && WIFEXITED( status ) && WEXITSTATUS( status ) == 0 ) {
				plan cp = planParse( paths[k] );
				simPlayer q;
				int64_t cost;
				simInitPlayer( w, &q );
				for ( t = 0; t < cp.count && !q.finished; t++ ) {
					int tk;
					for ( tk = 0; tk < cp.rows[t].ticks && !q.finished; tk++ ) {
						simCmd cmd;
						planRowCmd( &cp.rows[t], tk, &cmd );
						simStep( w, &q, &cmd );
						if ( simStepContact.hit && simStepContact.cls == SIM_CONTACT_WALL ) {
							slams++;
							loss += simStepContact.loss;
						}
					}
				}
				run = simRunTimeMs( &q );
				/* the parent re-rolls the whole plan, windup included,
				 * so its slam count is the one that decides between
				 * windups; a child search cannot change its prefix */
				cost = run + ( int64_t )( cfg->crashPrice * (float)(slams) )
					+ ( int64_t )( cfg->crashLossPrice * loss );
				if ( cfg->crashJunk && slams > 0 ) run = -1;
				if ( run > 0 && ( bestFanCost < 0 || cost < bestFanCost ) ) {
					bestRun = run;
					bestFanCost = cost;
					bestK = k;
				}
				planFree( &cp );
			}
			printf( "lattice: windup %d runs %d ms, %d slams, %.0f ups lost\n", k, run, slams, (double)(loss) );
		}
		if ( bestK >= 0 ) {
			plan cp = planParse( paths[bestK] );
			for ( i = 0; i < cp.count; i++ ) {
				const planRow *r = &cp.rows[i];
				planPushW( out, r->ticks, ( int )r->f0, ( int )r->r0, ( int )r->u0,
					r->yaw0, r->pitch0, ( int )r->a0, ( int )r->w0 );
			}
			planFree( &cp );
			printf( "lattice: chose windup %d, run %d ms\n", bestK, bestRun );
			if ( cfg->hopsOut ) {
				char childHops[128];
				snprintf( childHops, sizeof( childHops ), "%s.hops", paths[bestK] );
				if ( rename( childHops, cfg->hopsOut ) != 0 )
					fprintf( stderr, "lattice: cannot move the chosen hop list to %s\n", cfg->hopsOut );
			}
		}
		for ( k = 0; k < rootCount; k++ ) {
			char childHops[128];
			snprintf( childHops, sizeof( childHops ), "%s.hops", paths[k] );
			unlink( childHops );
			unlink( paths[k] );
		}
		rc = bestRun;
		goto done;
	}

	headingCount = cfg->headings;
	if ( headingCount < 3 ) headingCount = 7;
	if ( headingCount > 32 ) headingCount = 32;
	{
		float range = cfg->headingRange > 0.0f ? cfg->headingRange : 30.0f;
		for ( i = 0; i < headingCount; i++ )
			offsets[i] = -range + 2.0f * range * ( float )i / ( float )( headingCount - 1 );
	}
	tickCap = cfg->tickCap;
	if ( tickCap < 16 ) tickCap = 120;
	bucket = cfg->bucket > 0.05f ? cfg->bucket : 1.0f;
	midBucket = cfg->midBucket > 0.05f ? cfg->midBucket : 0.0f;
	endBand = cfg->endBand > 0.0f ? cfg->endBand : 1200.0f;
	maxHops = cfg->maxHops > 1 ? cfg->maxHops : 1;
	if ( maxHops > 8 ) maxHops = 8;
	jmCount = 0;
	if ( cfg->jumpModes ) {
		jumpModeList[jmCount++] = HOP_JUMP_FORCE;
		jumpModeList[jmCount++] = HOP_JUMP_RIDE;
	}
	if ( cfg->skimModes ) {
		/* skim falls back to the auto aim when no face qualifies, but it
		 * can also pull an edge off the ruler; the search has to be able
		 * to keep the ordinary hop */
		jumpModeList[jmCount++] = HOP_JUMP_AUTO;
		jumpModeList[jmCount++] = HOP_JUMP_SKIM;
	}
	if ( cfg->walkHop > 0 && jmCount < 6 ) jumpModeList[jmCount++] = HOP_JUMP_WALK;
	if ( jmCount == 0 ) jumpModeList[jmCount++] = HOP_JUMP_AUTO;
	sideCount = cfg->sides ? 2 : 1;
	/* the clamps just above fix the ranges the expansion loops assume:
	 * headingCount 3..32 fits offsets[32], maxHops 1..8 indexes the
	 * per-task hop arrays, jmCount is at most the six jump-mode slots,
	 * and tickCap is at least 16 for every hop roll. */
	__builtin_assume( headingCount >= 3 && headingCount <= 32 );
	__builtin_assume( tickCap >= 16 );
	__builtin_assume( maxHops >= 1 && maxHops <= 8 );
	__builtin_assume( jmCount >= 1 && jmCount <= 6 );
	__builtin_assume( sideCount >= 1 && sideCount <= 2 );
	__builtin_assume( bucket > 0.05f );
	__builtin_assume( endBand > 0.0f );
	finishArc = arc[refCount - 1];
	if ( w->hasStart ) {
		vec3_t center;
		float cross;
		int seg = 0;
		VectorSet( center, ( w->startMins[0] + w->startMaxs[0] ) * 0.5f,
			( w->startMins[1] + w->startMaxs[1] ) * 0.5f,
			( w->startMins[2] + w->startMaxs[2] ) * 0.5f );
		startArc = stitchProjectLine( refs, arc, refCount, &seg, center, &cross );
	}

	buildMs = nowMs();
	{
		navParams np;
		navGraph *nav;
		navDefaults( &np );
		/* the heuristic field can be coarser than the ruler: it only
		 * orders the frontier, and the fine line still aims the hops */
		if ( cfg->coarse > 0.0f ) np.cellSize = cfg->coarse;
		if ( cfg->maxLaunchSpeed > 0.0f ) np.maxLaunchSpeed = cfg->maxLaunchSpeed;
		else if ( stitchNavMaxLaunch > 0.0f ) np.maxLaunchSpeed = stitchNavMaxLaunch;
		np.pads = ( cfg->pads || stitchNavPads ) ? qtrue : qfalse;
		nav = cfg->noNav ? NULL : navOpen( w, w->name, &np );
		if ( nav && navLegs( nav ) >= 2 ) {
			H.nav = nav;
			if ( w->hasStart ) {
				float center[3];
				float c;
				center[0] = ( w->startMins[0] + w->startMaxs[0] ) * 0.5f;
				center[1] = ( w->startMins[1] + w->startMaxs[1] ) * 0.5f;
				center[2] = ( w->startMins[2] + w->startMaxs[2] ) * 0.5f;
				c = navCostToGo( nav, 1, center );
				if ( c > 0.0f ) H.leg1Start = c;
			}
		} else if ( nav ) {
			navFree( nav );
		}
	}
	H.total = arc[refCount - 1];
	if ( curvBeta < 0.0f ) curvBetaGet();
	H.vmax = cfg->hSpeed > 1.0f ? cfg->hSpeed : 1200.0f;
	if ( cfg->recordMs > 0 && H.total > 0.0f ) {
		/* the ruler over a known time is a pace someone already beat
		 * the estimate with: an h-speed under it prunes toward a slower
		 * run than the record. It only ever raises the h-speed. */
		float pace = H.total / ( (float)(cfg->recordMs) / 1000.0f );
		if ( H.vmax < pace ) {
			if ( cfg->hSpeedAuto ) {
				H.vmax = ceilf( pace * 1.1f / 100.0f ) * 100.0f;
				printf( "lattice: h-speed raised to %.0f, the ruler at the %d ms pace is %.0f ups\n",
					(double)(H.vmax), cfg->recordMs, (double)(pace) );
			} else {
				printf( "lattice: h-speed %.0f is under the ruler's %.0f ups at %d ms; use --h-speed auto or raise it\n",
					(double)(H.vmax), (double)(pace), cfg->recordMs );
			}
		}
	}
	latticeSpeedUsed = H.vmax;
	if ( cfg->archivePath ) {
		if ( archiveLoad( w, cfg->archivePath, &arch ) < 0 )
			printf( "lattice: no archive at %s\n", cfg->archivePath );
		else {
			archiveIndex( &arch, cfg->mergePos );
			printf( "lattice: merge goals from %d archived states (within %.0f units, %.0f ups)\n",
				arch.count, (double)(cfg->mergePos), (double)(cfg->mergeVel) );
		}
	}
	printf( "lattice: heuristic %s, %.0f units, %.2f s to build\n",
		H.nav ? "Recast field" : "ruler arc", (double)(H.total), ( nowMs() - buildMs ) / 1000.0 );

	if ( !hashInit( &hash, cfg->maxStates ) || !heapInit( &heap ) ) {
		fprintf( stderr, "lattice: out of memory\n" );
		goto done;
	}
	arena.cap = cfg->maxStates;
	if ( arena.cap < 1024 ) arena.cap = 1024;
	if ( arena.cap > LATTICE_CHUNK * LATTICE_MAX_CHUNKS )
		arena.cap = LATTICE_CHUNK * LATTICE_MAX_CHUNKS;
	/* the arena cap is clamped to a chunk-aligned range before the first
	 * allocation; arenaAlloc only ever compares against this cap. */
	__builtin_assume( arena.cap >= 1024 && arena.cap <= LATTICE_CHUNK * LATTICE_MAX_CHUNKS );

	for ( i = 0; i < rootCount; i++ ) {
		latticeNode *rn;
		float cross, s;
		int seg = 0;
		uint64_t rk;
		root = roots[i];
		s = stitchProjectLine( refs, arc, refCount, &seg, root.ps.origin, &cross );
		rk = latticeKeyAt( s, cross, &root, latticeBucketAt( s, startArc, finishArc, bucket, midBucket, endBand ) );
		if ( hashFind( &hash, rk ) != LATTICE_NO_NODE ) continue;
		rootNode = arenaAlloc( &arena );
		if ( rootNode == LATTICE_NO_NODE ) goto done;
		rn = arenaAt( &arena, rootNode );
		rn->state = root;
		/* windups hand over at different ticks after their crossing */
		rn->g = root.started ? ( int64_t )( root.steps - root.startStep ) * simStepMs : 0;
		rn->parent = LATTICE_NO_NODE;
		rn->heading = ( uint16_t )i;   /* a root's heading is its windup */
		rn->side = 0;
		rn->hops = 0;
		rn->jumpMode = 0;
		rn->closedEpoch = 0;
		rn->inOpen = 0;
		rn->inIncons = 0;
		rn->key = rk;
		rn->h = ( float )latticeHAt( &H, s, &root );
		latticeSeeSpeed( &root );
		hashPut( &hash, rn->key, rootNode );
		pushNode( &heap, rn, rootNode, (double)(cfg->weight), &seq );
	}
	if ( root.finished ) {
		int run = simRunTimeMs( &root );
		if ( run > 0 ) {
			best = run;
			bestCost = 0;
			bestParent = LATTICE_NO_NODE;
			bestHeading = -1;
			firstMs = 0.0;
		}
	}

	{
		/* the per-expansion slots: every (heading, side, jump mode)
		 * chain, maxHops states each */
		int capTasks = headingCount * sideCount * jmCount, k;
		/* 3..32 headings x 1..2 sides x 1..6 jump modes: the task slots
		 * cannot be empty and fit the fixed offsets[] table. */
		__builtin_assume( capTasks > 0 && capTasks <= 32 * 2 * 6 );
		rollTasks = calloc( ( size_t )capTasks, sizeof( *rollTasks ) );
		rollHops = calloc( ( size_t )capTasks * ( size_t )maxHops, sizeof( *rollHops ) );
		for ( k = 0; k < capTasks; k++ ) rollTasks[k].hops = rollHops + ( size_t )k * ( size_t )maxHops;
		memset( &rollCtx, 0, sizeof( rollCtx ) );
		rollCtx.w = w;
		rollCtx.refs = refs;
		rollCtx.arc = arc;
		rollCtx.refCount = refCount;
		rollCtx.cfg = cfg;
		rollCtx.offsets = offsets;
		rollCtx.maxHops = maxHops;
		rollCtx.tickCap = tickCap;
		rollCtx.tasks = rollTasks;
		hopPrepare( w );
		rollPool = parShared();
		printf( "lattice: %d threads roll each expansion's %d hop chains\n", parThreads( rollPool ), capTasks );
	}
	eps = (double)(cfg->weight);
	if ( eps < 1.0 ) eps = 1.0;
	t0 = nowMs();

	/* ARA*: improve under the current inflation, then lower it and reuse
	 * the g-values. CLOSED is an epoch number on each state, and the
	 * states whose g improved after they were expanded wait in INCONS
	 * until the next iteration. */
	for ( ;; ) {
		uint32_t j;
		while ( heap.count > 0 ) {
			latticeItem it;
			latticeNode *n;
			if ( ( expansions & 63 ) == 0 && nowMs() - t0 > cfg->seconds * 1000.0 )
				break;
			if ( ( expansions & 63 ) == 0 && latticeStalled( cfg, best, &passBest, &improvedMs ) )
				break;
			if ( arena.count >= arena.cap ) break;
			it = heapPop( &heap );
			n = arenaAt( &arena, it.node );
			if ( n->closedEpoch == epoch ) continue;
			if ( hashFind( &hash, n->key ) != it.node ) continue;
			if ( bestCost >= 0 && it.f >= bestCost ) {
				/* no open state can beat the current solution under this
				 * inflation: stop this iteration and lower epsilon */
				n->inOpen = 1;
				heapPush( &heap, it.f, it.g, it.seq, it.node );
				break;
			}
			n->closedEpoch = epoch;
			n->inOpen = 0;
			expansions++;
			{
				int k, taskCount = 0, sj, jmj;
				PROF_ZONE( ez, "lattice expand" );
				int jmHere = ( cfg->firstJump && n->parent == LATTICE_NO_NODE ) ? 1 : jmCount;
				float fanLimit = 1e9f;
				if ( cfg->fanSpeed > 0.0f ) {
					float sp = sqrtf( n->state.ps.velocity[0] * n->state.ps.velocity[0]
						+ n->state.ps.velocity[1] * n->state.ps.velocity[1] );
					/* a fast runner cannot use a wide turn in one hop: most
					 * of the outer headings land in the same buckets and are
					 * thrown away after a full roll */
					if ( sp > cfg->fanSpeed ) fanLimit = cfg->headingRange * cfg->fanSpeed / sp;
				}
				for ( i = 0; i < headingCount; i++ ) {
					if ( fabsf( offsets[i] ) > fanLimit && fabsf( offsets[i] ) > 180.0f / ( float )headingCount ) continue;
					for ( sj = 0; sj < sideCount; sj++ )
						for ( jmj = 0; jmj < jmHere; jmj++ ) {
							latticeTask *t = &rollTasks[taskCount++];
							t->heading = i;
							t->side = cfg->sides ? ( sj == 0 ? -1 : 1 ) : 0;
							t->jumpMode = jumpModeList[jmj];
						}
				}
				rollCtx.from = &n->state;
				rollCtx.taskCount = taskCount;
				atomic_store( &rollCtx.next, 0 );
				{
					/* the parallel part of an expansion; the merge below
					 * runs on the main thread */
					PROF_ZONE( rz, "lattice roll" );
					parRanges( rollPool, parThreads( rollPool ), latticeRollRange, &rollCtx );
					PROF_END( rz );
				}
				PROF_PLOT( "lattice open", heap.count );
				PROF_PLOT( "lattice states", arena.count );
				for ( k = 0; k < taskCount; k++ ) {
					const latticeTask *t = &rollTasks[k];
					int side = t->side, jumpMode = t->jumpMode, h;
					i = t->heading;
					for ( h = 0; h < t->count; h++ ) {
						const latticeHopOut *o = &t->hops[h];
						const simPlayer *child = &o->state;
						int hc = h + 1, edgeSlams = o->edgeSlams, atGoal;
						float edgeLoss = o->edgeLoss, cross = o->cross, s = o->s, effBucket;
						int64_t ng;
						uint64_t ck;
						uint32_t existing;
						if ( traceExpand && expansions <= 12 )
							printf( "expand %d at %.0f %.0f z %.0f spd %.0f hop %d: off %.1f side %d jm %d dead %d steps %d -> z %.0f vz %.0f gr %d\n",
								expansions, (double)(n->state.ps.origin[0]), (double)(n->state.ps.origin[1]), (double)(n->state.ps.origin[2]),
								(double)(sqrtf( n->state.ps.velocity[0] * n->state.ps.velocity[0] + n->state.ps.velocity[1] * n->state.ps.velocity[1] )),
								n->hops, (double)(offsets[i]), side, jumpMode, child->dead, child->steps,
								(double)(child->ps.origin[2]), (double)(child->ps.velocity[2]), simGrounded( &child->ps ) );
						ng = n->g + ( int64_t )( child->steps - n->state.steps ) * simStepMs;
						/* Charge a slam what it measured. A flat price
						 * orders contacts equally; the measured normal
						 * loss tells a 221-ups corner from a 794-ups
						 * head-on wall, and is what the classifier
						 * already reports. */
						if ( edgeSlams > 0 && cfg->crashPrice > 0.0f )
							ng += ( int64_t )( cfg->crashPrice * (float)(edgeSlams) );
						if ( edgeLoss > 0.0f && cfg->crashLossPrice > 0.0f )
							ng += ( int64_t )( cfg->crashLossPrice * edgeLoss );
						if ( curvBeta > 0.0f ) {
							/* PUFFLING_CURV: charge the heading change an
							 * edge turns through, in ms per degree. The
							 * greedy per-tick yaw keeps turning the
							 * velocity, so the runner spends the flight
							 * curving and covers less ground per second
							 * than its speed suggests. */
							float pvx = n->state.ps.velocity[0], pvy = n->state.ps.velocity[1];
							float cvx = child->ps.velocity[0], cvy = child->ps.velocity[1];
							if ( pvx * pvx + pvy * pvy > 100 && cvx * cvx + cvy * cvy > 100 ) {
								float d = atan2f( cvy, cvx ) - atan2f( pvy, pvx );
								while ( d > ( float )M_PI ) d -= 2.0f * ( float )M_PI;
								while ( d < -( float )M_PI ) d += 2.0f * ( float )M_PI;
								ng += ( int64_t )( curvBeta * fabsf( d ) * 57.29578f );
							}
						}
						/* a runner this far off the line is lost (a fall
						 * into a reset net, off the map): its projection
						 * is the clamped end of whichever segment is
						 * nearest, and scored as progress it took the
						 * kragle frontier off 89 into t6, t3 and the pit */
						latticeSeeSpeed( child );
						atGoal = !child->finished && latticeAtGoal( cfg, child );
						if ( cfg->maxCross > 0.0f && cross > cfg->maxCross && !child->finished && !atGoal ) continue;
						if ( s > frontierArc ) {
							frontierArc = s;
							frontier = *child;
							frontierParent = it.node;
							frontierHeading = i;
							frontierSide = side;
							frontierHops = hc;
							frontierJump = jumpMode;
						}
						if ( child->finished || atGoal ) {
							/* a goal landing has no run time: its move count
							 * orders goal routes the same way */
							int run = atGoal ? child->steps * simStepMs : simRunTimeMs( child );
							if ( atGoal ) goalHit = 1;
							/* the search minimizes g (time plus any
							 * slam price); the reported time is the
							 * winner's real run. With no price the two
							 * orderings are identical. */
							if ( run > 0 && ( bestCost < 0 || ng < bestCost ) ) {
								best = run;
								bestCost = ng;
								bestMerge = -1;
								bestParent = it.node;
								bestHeading = i;
								bestSide = side;
								bestHops = hc;
								bestJumpMode = jumpMode;
								if ( firstMs < 0.0 ) firstMs = nowMs() - t0;
								if ( traceLattice )
									printf( "lattice: finish candidate %d ms (cost %lld) at %.0f %.0f %.0f\n",
										run, ( long long )ng, (double)(child->ps.origin[0]), (double)(child->ps.origin[1]), (double)(child->ps.origin[2]) );
							}
							break;
						}
						if ( arch.count && child->started && !child->dead ) {
							latticeMergeCtx m;
							memset( &m, 0, sizeof( m ) );
							m.w = w;
							m.child = child;
							m.ng = ng;
							m.elapsed = ( child->steps - child->startStep ) * simStepMs;
							m.bound = bestCost;
							{
								PROF_ZONE( mz, "lattice merge" );
								archiveNear( &arch, child, cfg->mergePos, cfg->mergeVel, latticeMergeVisit, &m );
								PROF_END( mz );
							}
							mergeChecks += m.verified;
							if ( m.found ) {
								mergeFinishes++;
								best = m.run;
								bestCost = m.cost;
								bestParent = it.node;
								bestHeading = i;
								bestSide = side;
								bestHops = hc;
								bestJumpMode = jumpMode;
								bestMerge = m.index;
								if ( firstMs < 0.0 ) firstMs = nowMs() - t0;
								if ( traceLattice )
									printf( "lattice: merge candidate %d ms into %s at command %d\n",
										m.run, arch.e[m.index].plan, arch.e[m.index].cmd );
							}
						}
						effBucket = latticeBucketAt( s, startArc, finishArc, bucket, midBucket, endBand );
						ck = latticeKeyAt( s, cross, child, effBucket );
						existing = hashFind( &hash, ck );
						if ( existing != LATTICE_NO_NODE && arenaAt( &arena, existing )->g <= ng )
							continue;
						{
							uint32_t ci = arenaAlloc( &arena );
							latticeNode *cn;
							if ( ci == LATTICE_NO_NODE ) break;
							cn = arenaAt( &arena, ci );
							cn->state = *child;
							cn->g = ng;
							cn->key = ck;
							cn->h = ( float )latticeHAt( &H, s, child );
							cn->parent = it.node;
							cn->heading = ( uint16_t )i;
							cn->side = ( int8_t )side;
							cn->hops = ( uint8_t )hc;
							cn->jumpMode = ( uint8_t )jumpMode;
							cn->closedEpoch = 0;
							cn->inOpen = 0;
							cn->inIncons = 0;
							hashPut( &hash, ck, ci );
							if ( existing != LATTICE_NO_NODE
								&& ( arenaAt( &arena, existing )->closedEpoch == epoch
									|| arenaAt( &arena, existing )->inIncons ) ) {
								/* already expanded this iteration: wait for the
								 * next, lower epsilon */
								cn->inIncons = 1;
								inconsPush( &incons, ci );
							} else {
								pushNode( &heap, cn, ci, eps, &seq );
							}
						}
					}
				}
				PROF_END( ez );
			}
		}

		PROF_PLOT( "lattice best", best );
		PROF_MESSAGE( "lattice: ARA* pass done" );
		if ( best >= 0 ) {
			if ( cfg->crashPrice > 0.0f )
				printf( "lattice: eps %.2f, best %lld ms, cost %lld, %d states, %u expanded, %.2f s\n",
					eps, ( long long )best, ( long long )bestCost, arena.count, expansions,
					( nowMs() - t0 ) / 1000.0 );
			else
				printf( "lattice: eps %.2f, best %lld ms, %d states, %u expanded, %.2f s\n",
					eps, ( long long )best, arena.count, expansions, ( nowMs() - t0 ) / 1000.0 );
		}
		if ( eps <= 1.0 ) break;
		if ( nowMs() - t0 > cfg->seconds * 1000.0 ) break;
		if ( latticeStalled( cfg, best, &passBest, &improvedMs ) ) {
			printf( "lattice: no improvement for %.0f s (--stall): stopping\n", (double)(cfg->stallSeconds) );
			break;
		}
		if ( heap.count == 0 && incons.count == 0 ) break;

		eps *= 0.7;
		if ( eps < 1.0 ) eps = 1.0;
		epoch++;

		/* move the inconsistent states back into OPEN and rebuild the
		 * heap because every f-value changed with epsilon */
		for ( j = 0; j < ( uint32_t )incons.count; j++ ) {
			uint32_t idx = incons.items[j];
			latticeNode *in = arenaAt( &arena, idx );
			in->inIncons = 0;
			if ( hashFind( &hash, in->key ) != idx ) continue;
			in->inOpen = 1;
		}
		incons.count = 0;
		heapRebuild( &heap, &arena, eps, &seq );
	}

	if ( best < 0 ) {
		printf( "lattice: no solution in %.2f s, %d states, %u expanded\n",
			( nowMs() - t0 ) / 1000.0, arena.count, expansions );
		if ( frontierArc >= 0.0f ) {
			float spd = sqrtf( frontier.ps.velocity[0] * frontier.ps.velocity[0]
				+ frontier.ps.velocity[1] * frontier.ps.velocity[1] );
			printf( "lattice: frontier arc %.0f of %.0f at %.0f %.0f %.0f, speed %.0f, haste %d, %d moves in\n",
				(double)(frontierArc), (double)(H.total), (double)(frontier.ps.origin[0]), (double)(frontier.ps.origin[1]),
				(double)(frontier.ps.origin[2]), (double)(spd), frontier.hasHaste, frontier.steps );
		}
		if ( frontierHeading < 0 || !getenv( "PUFFLING_LATTICE_FRONTIER" ) ) goto done;
		/* write the plan to the frontier instead: same replay, no finish */
		printf( "lattice: writing the frontier plan (PUFFLING_LATTICE_FRONTIER)\n" );
		bestMerge = -1;
		best = 0;
		bestCost = 0;
		bestParent = frontierParent;
		bestHeading = frontierHeading;
		bestSide = frontierSide;
		bestHops = frontierHops;
		bestJumpMode = frontierJump;
		frontierOnly = 1;
	}

	if ( goalHit && best >= 0 ) {
		printf( "lattice: goal box reached, %lld ms of moves\n", ( long long )best );
		frontierOnly = 1;
	}

	chainCount = 0;
	/* the finish action goes first in the backward list, then the parent
	 * chain; replaying the reverse runs root to finish */
	if ( bestHeading >= 0 ) {
		chain[chainCount] = bestHeading;
		chainSide[chainCount] = ( int8_t )bestSide;
		chainHops[chainCount] = ( uint8_t )bestHops;
		chainJump[chainCount] = ( uint8_t )bestJumpMode;
		chainCount++;
	}
	{
		uint32_t idx = bestParent;
		while ( idx != LATTICE_NO_NODE && chainCount < LATTICE_MAX_CHAIN ) {
			latticeNode *nd = arenaAt( &arena, idx );
			if ( nd->parent == LATTICE_NO_NODE ) {
				chosenRoot = nd->heading;
				break;
			}
			chain[chainCount] = nd->heading;
			chainSide[chainCount] = nd->side;
			chainHops[chainCount] = nd->hops > 0 ? nd->hops : 1;
			chainJump[chainCount] = nd->jumpMode;
			chainCount++;
			idx = nd->parent;
		}
	}
	if ( chainCount >= LATTICE_MAX_CHAIN ) {
		fprintf( stderr, "lattice: action chain too long\n" );
		goto done;
	}

	root = roots[chosenRoot];
	pre = pres[chosenRoot];
	if ( rootCount > 1 )
		printf( "lattice: chose windup %d of %d\n", chosenRoot, rootCount );
	if ( useEntry ) {
		for ( i = 0; i < pre.count; i++ ) {
			const planRow *r = &pre.rows[i];
			planPushW( out, r->ticks, ( int )r->f0, ( int )r->r0, ( int )r->u0,
				r->yaw0, r->pitch0, ( int )r->a0, ( int )r->w0 );
		}
	}
	{
		float chosenOff[LATTICE_MAX_CHAIN];
		simPlayer p = root;
		int tookOff, hc;
		int planSlams = 0;
		float planLoss = 0.0f;
		for ( i = 0; i < chainCount; i++ )
			chosenOff[i] = offsets[chain[i]];
		if ( arch.count )
			printf( "lattice: %d merge replays, %d improved the best%s\n", mergeChecks, mergeFinishes,
				bestMerge >= 0 ? "; the plan ends on an archived run" : "" );
		/* a merged plan's suffix was verified from this exact state: a
		 * reoptimized heading would hand it another */
		if ( cfg->reopt && chainCount > 0 && !frontierOnly && bestMerge < 0 ) {
			/* deterministic per-edge 1-D coordinate descent on the heading
			 * offset around the chosen value, re-rolling the suffix. The
			 * objective is the search's: real time plus the slam price,
			 * because a pure-time pass puts back the very wall contacts
			 * the search paid to avoid. The fixed prefix's own price is
			 * carried into every candidate, or a prefix slam would be
			 * compared against a suffix with none and the reopt hands
			 * back a plan the search had just rejected. */
			static const float stepSizes[] = { 4.0f, 2.0f, 1.0f, 0.5f };
			int pass, k;
			int curBest = ( int )best;
			int64_t curBestCost = bestCost;
			for ( pass = 0; pass < 4; pass++ ) {
				float step = stepSizes[pass];
				simPlayer prefix = root;
				int prefixSlams = 0;
				float prefixLoss = 0.0f;
				for ( i = chainCount - 1; i >= 0; i-- ) {
					float baseOff = chosenOff[i];
					float bestOff = baseOff;
					int d;
					for ( d = -2; d <= 2; d++ ) {
						float candOff = baseOff + (float)(d) * step;
						simPlayer q = prefix;
						int slams = prefixSlams;
						float loss = prefixLoss;
						int64_t candCost;
						if ( d == 0 ) continue;
						if ( candOff < -45.0f || candOff > 45.0f ) continue;
						for ( k = i; k >= 0 && !q.finished && !q.dead; k-- ) {
							float off = ( k == i ) ? candOff : chosenOff[k];
							for ( hc = 0; hc < ( int )chainHops[k] && !q.finished && !q.dead; hc++ ) {
								tookOff = 0;
								hopGraphRollMode( w, refs, arc, refCount, cfg->look, &q, off,
									chainSide[k], chainJump[k],
									chainJump[k] == HOP_JUMP_WALK ? cfg->walkHop : tickCap, NULL, &tookOff );
								slams += hopGraphSlamCount();
								loss += hopGraphSlamLoss();
							}
						}
						if ( q.finished && !q.dead ) {
							int run = simRunTimeMs( &q );
							candCost = run + ( int64_t )( cfg->crashPrice * (float)(slams) )
								+ ( int64_t )( cfg->crashLossPrice * loss );
							if ( run > 0 && !( cfg->crashJunk && slams > 0 )
								&& candCost < curBestCost ) {
								curBest = run;
								curBestCost = candCost;
								bestOff = candOff;
							}
						}
					}
					chosenOff[i] = bestOff;
					for ( hc = 0; hc < ( int )chainHops[i] && !prefix.finished && !prefix.dead; hc++ ) {
						tookOff = 0;
						hopGraphRollMode( w, refs, arc, refCount, cfg->look, &prefix, chosenOff[i],
							chainSide[i], chainJump[i],
							chainJump[i] == HOP_JUMP_WALK ? cfg->walkHop : tickCap, NULL, &tookOff );
						prefixSlams += hopGraphSlamCount();
						prefixLoss += hopGraphSlamLoss();
					}
				}
			}
			printf( "lattice: reopt %lld -> %d ms\n", ( long long )best, curBest );
		}
		for ( i = chainCount - 1; i >= 0; i-- ) {
			for ( hc = 0; hc < ( int )chainHops[i] && !p.finished; hc++ ) {
				tookOff = 0;
				hopGraphRollMode( w, refs, arc, refCount, cfg->look, &p, chosenOff[i],
					chainSide[i], chainJump[i],
					chainJump[i] == HOP_JUMP_WALK ? cfg->walkHop : tickCap, out, &tookOff );
				planSlams += hopGraphSlamCount();
				planLoss += hopGraphSlamLoss();
			}
			if ( p.finished ) break;
		}
		if ( bestMerge >= 0 && !frontierOnly && !p.finished ) {
			/* the archived run's remaining commands, as the search
			 * verified them from this state */
			const simCmd *cmds;
			int n = archiveSuffix( &arch, bestMerge, &cmds ), k;
			for ( k = 0; k < n && !p.finished && !p.dead; k++ ) {
				simStep( w, &p, &cmds[k] );
				planPushW( out, 1, cmds[k].forward, cmds[k].right, cmds[k].up, cmds[k].yaw, cmds[k].pitch,
					cmds[k].attack, cmds[k].weapon );
				if ( simStepContact.hit && simStepContact.cls == SIM_CONTACT_WALL ) {
					planSlams++;
					planLoss += simStepContact.loss;
				}
			}
			printf( "lattice: merged into %s at command %d (%d commands)\n",
				arch.e[bestMerge].plan, arch.e[bestMerge].cmd, k );
		}
		ms = simRunTimeMs( &p );
		if ( cfg->hopsOut ) {
			/* the hop list `optim` mutates: the plan's first prefix-ticks
			 * rows rebuild the root, then one hopGraphRollMode call per
			 * line, root to finish */
			FILE *hf = fopen( cfg->hopsOut, "w" );
			if ( hf ) {
				int pt = 0, r;
				if ( useEntry ) for ( r = 0; r < pre.count; r++ ) pt += pre.rows[r].ticks;
				fprintf( hf, "# puffling hops v1\n" );
				fprintf( hf, "ruler %s\n", cfg->rulerPath ? cfg->rulerPath : ruler );
				fprintf( hf, "look %.9g\n", (double)(cfg->look) );
				fprintf( hf, "tick-cap %d\n", tickCap );
				fprintf( hf, "walk-hop %d\n", cfg->walkHop );
				fprintf( hf, "prefix-ticks %d\n", pt );
				for ( i = chainCount - 1; i >= 0; i-- )
					for ( hc = 0; hc < ( int )chainHops[i]; hc++ )
						fprintf( hf, "hop %.9g %d %d\n", (double)(chosenOff[i]),
							( int )chainSide[i], ( int )chainJump[i] );
				/* optim replays these commands after the last hop */
				if ( bestMerge >= 0 && !frontierOnly )
					fprintf( hf, "suffix %s %d\n", arch.e[bestMerge].plan, arch.e[bestMerge].cmd );
				fclose( hf );
			}
		}
		if ( cfg->crashPrice > 0.0f || cfg->crashLossPrice > 0.0f )
			printf( "lattice: %d states, %u expanded, %.2f s, first finish %.2f s, best %lld ms, cost %lld\n",
				arena.count, expansions, ( nowMs() - t0 ) / 1000.0,
				firstMs < 0.0 ? -1.0 : firstMs / 1000.0, ( long long )best, ( long long )bestCost );
		else
			printf( "lattice: %d states, %u expanded, %.2f s, first finish %.2f s, best %lld ms\n",
				arena.count, expansions, ( nowMs() - t0 ) / 1000.0,
				firstMs < 0.0 ? -1.0 : firstMs / 1000.0, ( long long )best );
		printf( "lattice: %d hops, replay finished %d, run %d ms",
			chainCount, p.finished, ms );
		if ( planSlams > 0 || planLoss > 0.0f )
			printf( ", %d slams (%.0f ups lost)", planSlams, (double)(planLoss) );
		printf( "\n" );
		if ( cfg->crashJunk && planSlams > 0 ) {
			printf( "lattice: the replayed plan slams %d times\n", planSlams );
			rc = -1;
			goto done;
		}
		if ( ms != best && getenv( "PUFFLING_LATTICE_TRACE" ) )
			printf( "lattice: replay differs from the search (%d vs %lld)\n", ms, ( long long )best );
		rc = ms > 0 ? ms : (int)(best);
	}

done:
	archiveFree( &arch );
	free( rollTasks );
	free( rollHops );
	for ( i = 0; i < LATTICE_MAX_ROOTS; i++ ) planFree( &pres[i] );
	arenaFree( &arena );
	hashFree( &hash );
	heapFree( &heap );
	inconsFree( &incons );
	if ( H.nav ) navFree( H.nav );
	free( refs );
	free( arc );
	return rc;
}
