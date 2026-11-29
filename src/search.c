/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "search.h"
#include "beamlogic.h"
#include "cpmact.h"
#include "par.h"
#include "xalloc.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <limits.h>

#define GATE_RADIUS SEARCH_GATE_RADIUS

/* ---- shared helpers ---- */

/* hot leaf: two multiplies, an add and a square root, called from every
 * search loop. The audit already inlined it everywhere; pin it so a cost
 * change cannot split it back out of those loops. */
static inline __attribute__(( always_inline )) float speedXY( const playerState_t *ps ) {
	return sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] );
}

static float heading( const playerState_t *ps, float fallback ) {
	if ( speedXY( ps ) < 1.0f ) return fallback;
	return (float)((double)(atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f) / M_PI);
}

/* True if walkable ground is within the next ticks of free
 * fall, and the plane it lands on. */
qboolean searchLandingPlane( [[maybe_unused]] const simWorld *w, const playerState_t *ps, int ticks, vec3_t normal ) {
	vec3_t end;
	trace_t tr;
	float t = (float)(ticks) * 0.008f;
	int i;
	static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
	if ( ps->velocity[2] > 0 ) return qfalse;
	for ( i = 0; i < 3; i++ )
		end[i] = ps->origin[i] + ps->velocity[i] * t;
	end[2] -= 400 * t * t + 0.25f;
	simTraceBox( &tr, ps->origin, end, mins, maxs, MASK_PLAYERSOLID );
	if ( tr.fraction < 1.0f && tr.plane.normal[2] >= 0.7f ) {
		VectorCopy( tr.plane.normal, normal );
		return qtrue;
	}
	return qfalse;
}

qboolean searchLandingNear( const simWorld *w, const playerState_t *ps, int ticks ) {
	vec3_t normal;
	return searchLandingPlane( w, ps, ticks, normal );
}

/* the ground plane under the player's feet: the resting box touches it,
 * so a four-unit down-trace hits it at once */
qboolean searchGroundPlane( [[maybe_unused]] const simWorld *w, const playerState_t *ps, vec3_t normal ) {
	trace_t tr;
	vec3_t end;
	static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
	VectorCopy( ps->origin, end );
	end[2] -= 4.0f;
	simTraceBox( &tr, ps->origin, end, mins, maxs, MASK_PLAYERSOLID );
	if ( tr.fraction >= 1.0f ) return qfalse;
	VectorCopy( tr.plane.normal, normal );
	return qtrue;
}

/* ---- scripted baselines ---- */

float searchBaseline( const simWorld *w, baselineKind kind, const beamCfg *cfg, plan *out ) {
	simPlayer p;
	int t, side = 1, sideTicks = 0;

	simInitPlayerAt( w, &p, ( float[3] ) { cfg->startX, cfg->startY, cfg->startZ }, cfg->startYaw );
	for ( t = 0; t < cfg->totalTicks; t++ ) {
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		float yaw = cfg->startYaw;
		int forward = 127, right = 0, up = 0;

		memset( &cmd, 0, sizeof( cmd ) );
		switch ( kind ) {
		case BASE_WALK:
			break;
		case BASE_HOP:
			up = !simGrounded( &p.ps ) ? ( p.ps.velocity[2] < 0 && searchLandingNear( w, &p.ps, 3 ) ? 127 : 0 ) : 127;
			break;
		case BASE_FIXED_STRAFE:
			if ( ++sideTicks >= 40 ) { side = -side; sideTicks = 0; }
			right = -side * 127;
			up = !simGrounded( &p.ps ) ? ( p.ps.velocity[2] < 0 && searchLandingNear( w, &p.ps, 3 ) ? 127 : 0 ) : 127;
			break;
		case BASE_ANALYTIC:
			/* steer the side that pulls back toward the run line */
			{
				float cross = cfg->dir[0] * p.ps.velocity[1] - cfg->dir[1] * p.ps.velocity[0];
				side = cross > 0 ? 1 : -1;
				if ( speedXY( &p.ps ) < 250 && simGrounded( &p.ps ) && fabsf( cross ) < 1 ) side = 1;
				yaw = searchAnalyticYaw( &p.ps, side, cfg->startYaw );
				searchAirKeys( side, &forward, &right );
				up = simGrounded( &p.ps ) ? ( ( p.ps.pm_flags & PMF_JUMP_HELD ) ? 0 : 127 )
					: searchLandingNear( w, &p.ps, 3 ) ? 127 : 0;
			}
			break;
		}
		cmd.forward = forward;
		cmd.right = right;
		cmd.up = up;
		cmd.yaw = yaw;
		simStep( w, &p, &cmd );
		planPush( out, 1, forward, right, up, yaw, 0, 0 );
		if ( p.dead ) break;
	}
	printf( "  progress %.1f speed %.1f dead %d\n",
		(double)(p.ps.origin[0] * cfg->dir[0] + p.ps.origin[1] * cfg->dir[1]), (double)(speedXY( &p.ps )), p.dead );
	return speedXY( &p.ps );
}

/* ---- beam search, flat and gate-based course variants ---- */

constexpr int MAX_ACTIONS = 64;
static_assert( MAX_ACTIONS > 0, "the search needs at least one action" );

typedef struct {
	simPlayer state;
	int depth;               /* decisions taken */
	int gateIdx;             /* highest gate passed */
	qboolean finished;
	int score;
	long long bucket;
	int parent;              /* index in the previous layer */
	int action;              /* action taken from that parent */
} beamNode;

typedef struct {
	int forward, right;
	float yawBase;           /* absolute yaw for this action */
	int jump;
} action;

int searchBuildActions( const simPlayer *p, const beamCfg *cfg, action *out, const float aim[2] );   /* fwd */

/* The beam's action set: CPM's pure side strafe (wishspeed 30, accel 70),
 * the diagonal (accel 1 at ps.speed), forward-only air control for turns,
 * and aim-steered moves for corners. The DP uses it too, with the
 * demo-line point 300 units ahead as aim. */
int searchBuildActions( const simPlayer *p, const beamCfg *cfg, action *out, const float aim[2] ) {
	const playerState_t *ps = &p->ps;
	int n = 0, side;
	/* CPM's pure side strafe is the turning/thrusting pattern with
	 * its own clamp law; the diagonal keeps accel 1 at wishspeed
	 * ps.speed and is the straight-line gainer. Both belong in the set. */
	static const int cpmOffsets[] = { 0, 4, 10, 20, 35, 55 };
	static const int diagOffsets[] = { -4, 0, 4 };
	float vhd = speedXY( ps ) > 1.0f ? heading( ps, cfg->startYaw ) : cfg->startYaw;
	int k;
	for ( side = -1; side <= 1; side += 2 ) {
		float base = searchAnalyticYaw( ps, side, cfg->startYaw );
		for ( k = 0; k < ( int )( sizeof( cpmOffsets ) / sizeof( cpmOffsets[0] ) ); k++ ) {
			out[n].forward = 0;
			out[n].right = -side * 127;
			out[n].yawBase = base + (float)(side) * ( float ) cpmOffsets[k];
			out[n].jump = 0;
			out[n + 1] = out[n];
			out[n + 1].jump = 1;
			n += 2;
		}
	}
	for ( side = -1; side <= 1; side += 2 ) {
		float base = cpmActDiagonalYaw( ps, side, 0, cfg->startYaw );
		for ( k = 0; k < ( int )( sizeof( diagOffsets ) / sizeof( diagOffsets[0] ) ); k++ ) {
			out[n].forward = 127;
			out[n].right = -side * 127;
			out[n].yawBase = base + (float)(side) * ( float ) diagOffsets[k];
			out[n].jump = 0;
			out[n + 1] = out[n];
			out[n + 1].jump = 1;
			n += 2;
		}
	}
	/* forward-only: air control turns the velocity toward the view,
	 * so the view is the direction to turn to */
	out[n].forward = 127;
	out[n].right = 0;
	out[n].yawBase = vhd;
	out[n].jump = 0;
	out[n + 1] = out[n];
	out[n + 1].jump = 1;
	n += 2;
	if ( aim ) {
		float aimHeading = (float)((double)(atan2f( aim[1] - ps->origin[1], aim[0] - ps->origin[0] ) * 180.0f) / M_PI);
		out[n].forward = 127;
		out[n].right = 0;
		out[n].yawBase = aimHeading;
		out[n].jump = 0;
		out[n + 1] = out[n];
		out[n + 1].jump = 1;
		n += 2;
		/* the strafe's push aimed at the corner: wishdir on the aim
		 * heading, which is the hardest turn while it still adds */
		for ( side = -1; side <= 1; side += 2 ) {
			out[n].forward = 0;
			out[n].right = -side * 127;
			out[n].yawBase = aimHeading - (float)(side) * 90.0f;
			out[n].jump = 0;
			out[n + 1] = out[n];
			out[n + 1].jump = 1;
			n += 2;
		}
	}
	return n;
}

static int buildActions( const beamNode *node, const beamCfg *cfg, action *out ) {
	float aim[2];
	if ( cfg->gateCount > 0 ) {
		aim[0] = cfg->gates[node->gateIdx < cfg->gateCount ? node->gateIdx : cfg->gateCount - 1][0];
		aim[1] = cfg->gates[node->gateIdx < cfg->gateCount ? node->gateIdx : cfg->gateCount - 1][1];
		return searchBuildActions( &node->state, cfg, out, aim );
	}
	return searchBuildActions( &node->state, cfg, out, NULL );
}

static int cmpNode( const void *a, const void *b ) {
	const beamNode *na = *( const beamNode * const * )a, *nb = *( const beamNode * const * )b;
	if ( nb->score != na->score ) return nb->score - na->score;
	return nb->depth - na->depth;
}

/* splitmix64's finalizer: bucketKey is already a packed int, so one
 * multiply-based mix spreads it over the table */
static unsigned bucketHash( long long key ) {
	uint64_t x = ( uint64_t )key;
	x ^= x >> 30;
	x *= 0xbf58476d1ce4e5b9ull;
	x ^= x >> 27;
	x *= 0x94d049bb133111ebull;
	x ^= x >> 31;
	return ( unsigned )x;
}

/* The beam admits one node per state bucket, first ranked candidate wins.
 * A nested scan over the kept nodes made that O(width^2) per layer; an
 * open-addressing set of the kept buckets makes it O(1), with the same
 * admission order and the same winner. */
typedef struct {
	long long *key;
	int *slot;
	int cap;
} bucketSet;

static void bucketSetInit( bucketSet *s, int width ) {
	size_t cap = 1;
	while ( cap < ( size_t )width * 2 ) cap <<= 1;
	if ( cap > ( size_t )INT_MAX ) {
		fprintf( stderr, "puffling: beam width too large for the dedup table\n" );
		exit( 1 );
	}
	s->cap = ( int )cap;
	s->key = xmallocarray( cap, sizeof( *s->key ) );
	s->slot = xmallocarray( cap, sizeof( *s->slot ) );
}

static void bucketSetClear( bucketSet *s ) {
	memset( s->slot, 0xff, ( size_t )s->cap * sizeof( int ) );
}

static void bucketSetFree( bucketSet *s ) {
	free( s->key );
	free( s->slot );
}

/* returns nonzero when the bucket was already kept */
static int bucketSetAdd( bucketSet *s, long long key ) {
	unsigned h = bucketHash( key ) & ( unsigned )( s->cap - 1 );
	while ( s->slot[h] >= 0 ) {
		if ( s->key[h] == key ) return 1;
		h = ( h + 1 ) & ( unsigned )( s->cap - 1 );
	}
	s->slot[h] = 1;
	s->key[h] = key;
	return 0;
}

/* Rebuild the winning action sequence from the per-layer links. A kept
 * node has an index in its own layer; a terminal candidate (finish, gate,
 * cross) carries the action it took and its parent's index instead. The
 * chain is read once here, so candidates no longer copy the history. */
static void beamPath( const beamNode *node, int idx, int width,
	const int *parentLink, const int *actionLink, int *path ) {
	int n = node->depth;
	if ( idx < 0 ) {
		path[n - 1] = node->action;
		idx = node->parent;
		n--;
	}
	while ( n > 0 ) {
		path[n - 1] = actionLink[( size_t )n * (unsigned long)(width) + (unsigned long)(idx)];
		idx = parentLink[( size_t )n * (unsigned long)(width) + (unsigned long)(idx)];
		n--;
	}
}

/* One layer's expansion, split over the pool's contiguous parent ranges.
 * Each worker writes its own candidate buffer in parent-then-action order;
 * the merge walks the workers in order, so the candidate sequence and the
 * gate recordings are exactly the single-threaded ones. */
#define BEAM_MAX_THREADS 32

typedef struct {
	const simWorld *w;
	const beamCfg *cfg;
	const beamNode *prev;
	int t;
	int width;
	beamNode *kids[BEAM_MAX_THREADS];
	unsigned char *isGate[BEAM_MAX_THREADS];
	int count[BEAM_MAX_THREADS];
} beamJob;

static void beamExpandRange( void *arg, int tid, int from, int to ) {
	beamJob *j = ( beamJob * )arg;
	action acts[MAX_ACTIONS];
	beamNode *kids = j->kids[tid];
	unsigned char *isGate = j->isGate[tid];
	int count = 0, i, a, n;
	for ( i = from; i < to; i++ ) {
		const beamNode *node = &j->prev[i];
		if ( node->depth != j->t || node->finished || node->score <= -1000000000 ) continue;
		n = buildActions( node, j->cfg, acts );
		for ( a = 0; a < n; a++ ) {
			beamNode *kid = &kids[count];
			simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
			kid->state = node->state;
			cmd.forward = acts[a].forward;
			cmd.right = acts[a].right;
			cmd.up = acts[a].jump ? 127 : 0;
			cmd.yaw = acts[a].yawBase;
			cmd.pitch = 0;
			simStep( j->w, &kid->state, &cmd );
			kid->depth = j->t + 1;
			kid->gateIdx = searchAdvanceGates( j->cfg, node->gateIdx, &kid->state.ps );
			kid->finished = kid->state.finished;
			kid->bucket = searchBucketKey( &kid->state, kid->gateIdx, j->cfg );
			kid->score = ( int )( searchNodeScore( &kid->state, kid->gateIdx, kid->finished, j->cfg ) * 16.0f );
			/* bull-highway's line is a floor edge with a pit behind it: a
			 * loop crossing counts only if 100 moves of coasting from it
			 * (no new jump) do not die there */
			if ( j->cfg->loopGates && kid->state.started && kid->score > -1000000000 ) {
				simPlayer c = kid->state;
				int s2;
				for ( s2 = 0; s2 < 100 && !c.dead; s2++ ) {
					simCmd cc; memset( &cc, 0, sizeof( cc ) );
					cc.forward = 127;
					cc.yaw = c.ps.viewangles[YAW];
					simStep( j->w, &c, &cc );
					if ( simGrounded( &c.ps ) && s2 > 2 ) break;
				}
				if ( c.dead ) kid->score = -1600000000;
			}
			if ( searchBeamNoSlams && simStepContact.hit
				&& simStepContact.cls == SIM_CONTACT_WALL )
				kid->score = -2000000000;
			kid->parent = i;
			kid->action = a;
			/* a candidate that stops on the last gate leaves the beam
			 * and only competes for the fastest grounded arrival */
			isGate[count] = ( unsigned char )( j->cfg->stopAtLastGate
				&& kid->gateIdx >= j->cfg->gateCount
				&& simGrounded( &kid->state.ps ) );
			count++;
		}
	}
	j->count[tid] = count;
}

/* shared beam engine; gateCount > 0 runs the course objective (DeFRaG run
 * time between the start and finish triggers), otherwise the flat test */
static int beamRun( const simWorld *w, const beamCfg *cfg, plan *out, int *runMs ) {
	size_t nodeSize = sizeof( beamNode );
	beamNode *pool, *bestFinish = NULL, *bestCross = NULL, *bestGate = NULL;
	float bestCrossAlong = -1e9f;
	beamNode **candPtr;
	bucketSet seen;
	int *parentLink, *actionLink, *path;
	int candCount = 0, t, i, n, bestIdx = -1;
	int jt, nThreads, chunk;
	size_t bufCap;
	action acts[MAX_ACTIONS];
	parPool *poolPtr = parShared();
	beamJob job;

	/* a zero width cannot hold the root and a negative horizon cannot
	 * index the per-layer links; the CLI used to reach both unchecked. */
	if ( cfg->beamWidth < 1 || cfg->totalTicks < 1 ) {
		fprintf( stderr, "puffling: beam needs a positive width and tick count\n" );
		return -1;
	}
	__builtin_assume( cfg->beamWidth >= 1 );
	__builtin_assume( cfg->totalTicks >= 1 );
	memset( &job, 0, sizeof( job ) );
	nThreads = parThreads( poolPtr );
	if ( nThreads > cfg->beamWidth ) nThreads = cfg->beamWidth;
	if ( nThreads < 1 ) nThreads = 1;
	if ( nThreads > BEAM_MAX_THREADS ) nThreads = BEAM_MAX_THREADS;
	/* the clamps above keep the split on live workers and inside the
	 * fixed per-thread candidate arrays. */
	__builtin_assume( nThreads >= 1 && nThreads <= BEAM_MAX_THREADS );
	chunk = ( cfg->beamWidth + nThreads - 1 ) / nThreads;
	__builtin_assume( chunk >= 1 && chunk <= cfg->beamWidth );
	bufCap = ( ( size_t )chunk + 1 ) * MAX_ACTIONS;
	for ( jt = 0; jt < nThreads; jt++ ) {
		job.kids[jt] = xmallocarray( bufCap, nodeSize );
		job.isGate[jt] = xmallocarray( bufCap, 1 );
	}

	bucketSetInit( &seen, cfg->beamWidth );
	pool = xcalloc( ( size_t )cfg->beamWidth, nodeSize );
	candPtr = xcalloc( ( size_t )cfg->beamWidth, MAX_ACTIONS * sizeof( beamNode * ) );
	bestFinish = xcalloc( 1, nodeSize );
	bestCross = xcalloc( 1, nodeSize );
	bestGate = xcalloc( 1, nodeSize );
	parentLink = xmallocarray( ( size_t )cfg->totalTicks + 1, ( size_t )cfg->beamWidth * sizeof( int ) );
	actionLink = xmallocarray( ( size_t )cfg->totalTicks + 1, ( size_t )cfg->beamWidth * sizeof( int ) );
	path = xmallocarray( ( size_t )cfg->totalTicks + 1, sizeof( int ) );
	#define NODE( k ) ( ( beamNode * )( void * ) ( ( byte * )pool + ( size_t )(k) * nodeSize ) )

	{
		beamNode *root = NODE( 0 );
		if ( cfg->entryState ) {
			root->state = *cfg->entryState;
		} else if ( cfg->spawnAtWorldStart ) {
			simInitPlayer( w, &root->state );
		} else {
			simInitPlayerAt( w, &root->state, ( float[3] ) { cfg->startX, cfg->startY, cfg->startZ }, cfg->startYaw );
		}
		root->depth = 0;
		root->gateIdx = searchAdvanceGates( cfg, 0, &root->state.ps );
		root->finished = root->state.finished;
		root->bucket = searchBucketKey( &root->state, root->gateIdx, cfg );
		root->score = ( int )( float )( searchNodeScore( &root->state, root->gateIdx, root->finished, cfg ));
		for ( i = 1; i < cfg->beamWidth; i++ ) NODE( i )->depth = -1;
	}

	for ( t = 0; t < cfg->totalTicks; t++ ) {
		int kept = 0;
		candCount = 0;

		job.w = w;
		job.cfg = cfg;
		job.prev = NODE( 0 );
		job.t = t;
		job.width = cfg->beamWidth;
		parRanges( poolPtr, cfg->beamWidth, beamExpandRange, &job );

		/* gates first, in the same parent-then-action order the serial
		 * expansion recorded them */
		for ( jt = 0; jt < nThreads; jt++ ) {
			int k;
			for ( k = 0; k < job.count[jt]; k++ ) {
				beamNode *kid = &job.kids[jt][k];
				if ( !job.isGate[jt][k] ) continue;
				if ( !bestGate->depth || speedXY( &kid->state.ps ) > speedXY( &bestGate->state.ps ) )
					memcpy( bestGate, kid, nodeSize );
			}
		}
		for ( jt = 0; jt < nThreads; jt++ ) {
			int k;
			for ( k = 0; k < job.count[jt]; k++ ) {
				if ( job.isGate[jt][k] ) continue;
				candPtr[candCount++] = &job.kids[jt][k];
			}
		}

		/* rank, then keep one node per state bucket so the beam stays
		 * diverse instead of collapsing onto the fastest line; finished
		 * candidates leave the beam and only compete for earliest finish */
		qsort( candPtr, (unsigned long)(candCount), sizeof( beamNode * ), cmpNode );
		bucketSetClear( &seen );
		for ( i = 0; i < candCount && kept < cfg->beamWidth; i++ ) {
			if ( candPtr[i]->score <= -1000000000 ) break;
			if ( cfg->crossHandover && candPtr[i]->state.started ) {
				const playerState_t *cp = &candPtr[i]->state.ps;
				float along = cp->velocity[0] * cfg->dir[0] + cp->velocity[1] * cfg->dir[1];
				if ( cfg->hasCrossAim ) {
					float ax = cfg->crossAim[0] - cp->origin[0], ay = cfg->crossAim[1] - cp->origin[1];
					float al = sqrtf( ax * ax + ay * ay );
					along = al > 1.0f ? ( cp->velocity[0] * ax + cp->velocity[1] * ay ) / al : 0.0f;
				}
				if ( along > bestCrossAlong ) {
					bestCrossAlong = along;
					memcpy( bestCross, candPtr[i], nodeSize );
				}
				continue;
			}
			if ( candPtr[i]->finished ) {
				if ( !bestFinish->depth || candPtr[i]->state.finishStep < bestFinish->state.finishStep )
					memcpy( bestFinish, candPtr[i], nodeSize );
				continue;
			}
			if ( bucketSetAdd( &seen, candPtr[i]->bucket ) ) continue;
			memcpy( NODE( kept ), candPtr[i], nodeSize );
			parentLink[( size_t )( t + 1 ) * (unsigned long)(cfg->beamWidth) + (unsigned long)(kept)] = candPtr[i]->parent;
			actionLink[( size_t )( t + 1 ) * (unsigned long)(cfg->beamWidth) + (unsigned long)(kept)] = candPtr[i]->action;
			kept++;
		}
		for ( i = kept; i < cfg->beamWidth; i++ ) NODE( i )->depth = -1;

		if ( t % 250 == 0 ) {
			beamNode *top = NODE( 0 );
			printf( "  tick %4d/%d: gate %d/%d score %d speed %.1f (kept %d of %d)%s\n",
				t, cfg->totalTicks, top->gateIdx, cfg->gateCount, top->score,
				(double)(speedXY( &top->state.ps )), kept, candCount,
				bestFinish->depth ? "  FINISHED" : "" );
		}
	}

	{
		beamNode *best = bestFinish->depth ? bestFinish : NULL;
		if ( cfg->crossHandover )
			best = bestCross->depth ? bestCross : NULL;
		if ( cfg->stopAtLastGate && bestGate->depth )
			best = bestGate;
		if ( !best ) {
			for ( i = 0; i < cfg->beamWidth; i++ ) {
				beamNode *node = NODE( i );
				if ( node->depth == cfg->totalTicks && ( !best || node->score > best->score ) ) {
					best = node;
					bestIdx = i;
				}
			}
		}
		if ( !best ) {
			fprintf( stderr, "puffling: beam kept nothing\n" );
			bucketSetFree( &seen );
			free( pool ); free( candPtr ); free( bestFinish ); free( bestCross ); free( bestGate );
			free( parentLink ); free( actionLink ); free( path );
			for ( jt = 0; jt < nThreads; jt++ ) { free( job.kids[jt] ); free( job.isGate[jt] ); }
			return -1;
		}
		beamPath( best, bestIdx, cfg->beamWidth, parentLink, actionLink, path );
		if ( getenv( "PUFFLING_VERBOSE" ) ) {
			printf( "best node: depth %d score %d hist[0..7]:", best->depth, best->score );
			for ( t = 0; t < 8 && t < cfg->totalTicks; t++ ) printf( " %d", path[t] );
			printf( "\n" );
		}

		/* rebuild the best plan from the action history; the replay state
		 * matches the beam node per move because the sim is deterministic */
		{
			simPlayer p;
			if ( cfg->entryState ) {
				p = *cfg->entryState;
			} else if ( cfg->spawnAtWorldStart ) {
				simInitPlayer( w, &p );
			} else {
				simInitPlayerAt( w, &p, ( float[3] ) { cfg->startX, cfg->startY, cfg->startZ }, cfg->startYaw );
			}
			{
				int gateIdx = searchAdvanceGates( cfg, 0, &p.ps );
				for ( t = 0; t < cfg->totalTicks && t < best->depth; t++ ) {
					simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
					beamNode cur;
					cur.state = p;
					cur.gateIdx = gateIdx;
					n = buildActions( &cur, cfg, acts );
					if ( path[t] >= n ) {
						fprintf( stderr, "puffling: action history invalid at %d\n", t );
						exit( 1 );
					}
					cmd.forward = acts[path[t]].forward;
					cmd.right = acts[path[t]].right;
					cmd.up = acts[path[t]].jump ? 127 : 0;
					cmd.yaw = acts[path[t]].yawBase;
					cmd.pitch = 0;
					simStep( w, &p, &cmd );
					gateIdx = searchAdvanceGates( cfg, gateIdx, &p.ps );
					planPush( out, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, 0, cmd.attack );
					if ( p.finished ) break;
				}
				printf( "beam final: ticks %d speed %.1f grounded %d dead %d started %d finished %d run %d ms\n",
					t, (double)(speedXY( &p.ps )), simGrounded( &p.ps ), p.dead, p.started, p.finished,
					simRunTimeMs( &p ) );
				if ( runMs ) *runMs = simRunTimeMs( &p );
			}
		}
	}

	bucketSetFree( &seen );
	free( pool );
	free( candPtr );
	free( bestFinish );
	free( bestCross );
	free( bestGate );
	free( parentLink );
	free( actionLink );
	free( path );
	for ( jt = 0; jt < nThreads; jt++ ) { free( job.kids[jt] ); free( job.isGate[jt] ); }
	return 0;
}

float searchBeam( const simWorld *w, const beamCfg *cfg, plan *out ) {
	beamRun( w, cfg, out, NULL );
	return 0;
}

int searchCourse( const simWorld *w, const beamCfg *cfg, plan *out ) {
	int runMs = -1;
	if ( beamRun( w, cfg, out, &runMs ) < 0 ) return -1;
	return runMs;
}

/* ---- pre-start circle jump ---- */

/* The timer starts at the start-line trigger, so everything before the
 * crossing is free: a beam chase from the standing spawn through one
 * gate past the line, then pure speed. The beam's own action set (jump
 * released, W+strafe, per-tick yaw offsets) is what turns on the ground
 * to build speed: the circle jump. The chase hands over at the exact
 * crossing tick, with the built speed and heading. */
int searchPrestart( const simWorld *w, float gateX, float gateY,
	float alignX, float alignY, float dirX, float dirY, int beamWidth,
	int totalTicks, plan *out, simPlayer *entry ) {
	beamCfg cfg;
	plan sub;
	simPlayer p;
	float gates[2][2];
	int twoGates, t, crossedAt = -1, alignedAt = -1;

	twoGates = ( alignX != 0.0f || alignY != 0.0f ) ? 1 : 0;
	memset( &cfg, 0, sizeof( cfg ) );
	gates[0][0] = gateX;
	gates[0][1] = gateY;
	gates[1][0] = alignX;
	gates[1][1] = alignY;
	cfg.beamWidth = beamWidth;
	cfg.totalTicks = totalTicks;
	cfg.gates = gates;
	cfg.gateCount = twoGates ? 2 : 1;
	cfg.spawnAtWorldStart = qtrue;
	cfg.speedPastGates = qtrue;
	/* a wrong-way touch of the start line is a real mistake only when
	 * the course doubles back over it (the align gate exists) */
	cfg.dodgeLine = twoGates ? qtrue : qfalse;
	VectorSet( cfg.dir, dirX, dirY, 0 );

	memset( &sub, 0, sizeof( sub ) );
	/* a hand-authored start prefix replaces the beam: the beam cannot
	 * optimize a doubling-back dodge (it crowns slow touches or
	 * free-runs off-line), so PUFFLING_PRESTART_PLAN hands the search a
	 * file of rows to roll from the spawn instead. The handover is
	 * the plan's end state; the timer must have latched on the way */
	{
		const char *handPath = getenv( "PUFFLING_PRESTART_PLAN" );
		if ( handPath ) {
			int t2;
			plan hand = planParse( handPath );
			simInitPlayer( w, &p );
			for ( t2 = 0; t2 < hand.count; t2++ ) {
				const planRow *r = &hand.rows[t2];
				int k;
				for ( k = 0; k < r->ticks; k++ ) {
					simCmd cmd;
					planRowCmd( r, k, &cmd );
					simStep( w, &p, &cmd );
					planPush( out, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, 0, cmd.attack );
					if ( p.started && crossedAt < 0 ) crossedAt = t2 + 1;
					if ( p.finished ) break;
				}
				if ( p.finished ) break;
			}
			planFree( &hand );
			if ( crossedAt < 0 ) {
				printf( "prestart: hand plan never crossed the start line\n" );
				out->count = 0;
				return -1;
			}
			*entry = p;
			printf( "prestart: hand plan handed over at tick %d, speed %.1f, at %.0f %.0f, heading %.0f\n",
				hand.count, (double)(speedXY( &p.ps )), (double)(p.ps.origin[0]), (double)(p.ps.origin[1]),
				p.ps.velocity[0] * p.ps.velocity[0] + p.ps.velocity[1] * p.ps.velocity[1] > 1.0f
					? (double)(atan2f( p.ps.velocity[1], p.ps.velocity[0] ) * 180.0f / ( float )M_PI) : (double)(0.0f) );
			return hand.count;
		}
	}
	if ( beamRun( w, &cfg, &sub, NULL ) < 0 ) return -1;

	/* roll the beam's plan tick by tick: the handover is the align
	 * gate on dodge courses (past the line, on the line, facing the
	 * course, with the windup's own momentum, which a phased handover
	 * would throw away), the down-course crossing when the beam never
	 * reaches the align gate, and the crossing itself on ordinary
	 * courses */
	simInitPlayer( w, &p );
	for ( t = 0; t < sub.count; t++ ) {
		const planRow *r = &sub.rows[t];
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		float along = p.ps.velocity[0] * dirX + p.ps.velocity[1] * dirY;
		float dx = p.ps.origin[0] - alignX;
		float dy = p.ps.origin[1] - alignY;
		cmd.forward = ( int )r->f0;
		cmd.right = ( int )r->r0;
		cmd.up = ( int )r->u0;
		cmd.yaw = r->yaw0;
		cmd.pitch = 0;
		simStep( w, &p, &cmd );
		planPush( out, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, 0, cmd.attack );
		if ( p.started && crossedAt < 0 && along > 0.0f ) {
			crossedAt = t + 1;
			printf( "prestart: line crossed at tick %d, speed %.1f, at %.0f %.0f, heading %.0f\n",
				crossedAt, (double)(speedXY( &p.ps )), (double)(p.ps.origin[0]), (double)(p.ps.origin[1]),
				p.ps.velocity[0] * p.ps.velocity[0] + p.ps.velocity[1] * p.ps.velocity[1] > 1.0f
					? (double)(atan2f( p.ps.velocity[1], p.ps.velocity[0] ) * 180.0f / ( float )M_PI) : (double)(0.0f) );
			if ( !twoGates ) break;
		}
		if ( twoGates && p.started && dx * dx + dy * dy < GATE_RADIUS * GATE_RADIUS ) {
			alignedAt = t + 1;
			break;
		}
	}
	planFree( &sub );
	if ( crossedAt < 0 && alignedAt < 0 ) {
		printf( "prestart: never crossed the start line\n" );
		out->count = 0;
		return -1;
	}
	if ( alignedAt > 0 )
		out->count = alignedAt;
	else if ( twoGates && crossedAt > 0 ) {
		/* the beam crossed down-course but never visited the align
		 * circle: prefer the crossing state when it was fast enough
		 * for the search to work with (measured: the beam's free-run
		 * end state ran 60 degrees off the aim into the void), else
		 * the full-plan end as the last resort */
		simPlayer cut;
		int t2;
		memset( &cut, 0, sizeof( cut ) );
		simInitPlayer( w, &cut );
		for ( t2 = 0; t2 < crossedAt && t2 < out->count; t2++ ) {
			const planRow *r = &out->rows[t2];
			simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
			cmd.forward = ( int )r->f0;
			cmd.right = ( int )r->r0;
			cmd.up = ( int )r->u0;
			cmd.yaw = r->yaw0;
			cmd.pitch = 0;
			simStep( w, &cut, &cmd );
		}
		if ( speedXY( &cut.ps ) > 330.0f ) {
			out->count = crossedAt;
			p = cut;
		}
	}
	else
		out->count = crossedAt;
	*entry = p;
	printf( "prestart: handover %s at tick %d, speed %.1f, at %.0f %.0f\n",
		alignedAt > 0 ? "aligned" : "crossing", alignedAt > 0 ? alignedAt : crossedAt,
		(double)(speedXY( &p.ps )), (double)(p.ps.origin[0]), (double)(p.ps.origin[1]) );
	if ( getenv( "PUFFLING_DUMP_PRESTART" ) )
		planWrite( out, "build/plans/prestart-dump.tas" );
	return alignedAt > 0 ? alignedAt : crossedAt;
}

int searchPrestartGrounded( const simWorld *w, float gateX, float gateY,
	float dirX, float dirY, int beamWidth, int totalTicks, plan *out, simPlayer *entry ) {
	beamCfg cfg;
	plan sub;
	simPlayer p;
	float gates[1][2];
	float gx = gateX - dirX * 16.0f, gy = gateY - dirY * 16.0f;
	int t, taken = -1;

	memset( &cfg, 0, sizeof( cfg ) );
	gates[0][0] = gx;
	gates[0][1] = gy;
	cfg.beamWidth = beamWidth;
	cfg.totalTicks = totalTicks;
	cfg.gates = gates;
	cfg.gateCount = 1;
	cfg.spawnAtWorldStart = qtrue;
	cfg.speedPastGates = qtrue;
	cfg.groundedGates = qtrue;
	VectorSet( cfg.dir, dirX, dirY, 0 );

	memset( &sub, 0, sizeof( sub ) );
	if ( beamRun( w, &cfg, &sub, NULL ) < 0 ) return -1;
	simInitPlayer( w, &p );
	for ( t = 0; t < sub.count; t++ ) {
		simCmd cmd;
		memset( &cmd, 0, sizeof( cmd ) );
		planRowCmd( &sub.rows[t], 0, &cmd );
		simStep( w, &p, &cmd );
		planPush( out, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, 0, cmd.attack );
		if ( simGrounded( &p.ps ) ) {
			float dx = gx - p.ps.origin[0], dy = gy - p.ps.origin[1];
			if ( dx * dx + dy * dy < GATE_RADIUS * GATE_RADIUS ) {
				/* the last grounded state at the gate, not the first:
				 * the beam enters the circle at walking speed and
				 * accelerates across it */
				taken = t + 1;
				*entry = p;
			}
		}
	}
	planFree( &sub );
	if ( taken < 0 ) {
		out->count = 0;
		return -1;
	}
	out->count = taken;
	printf( "prestart: grounded handover at tick %d, speed %.1f, at %.0f %.0f\n",
		taken, (double)(speedXY( &entry->ps )), (double)(entry->ps.origin[0]), (double)(entry->ps.origin[1]) );
	return taken;
}

/* The start straight's speed build: cross the line gate, then run the
 * straight to a second grounded gate (the launch lip) and hand over the
 * fastest state that reaches it. Used where the lip's launch needs more
 * speed than the line crossing carries. */
int searchPrestartGroundedTo( const simWorld *w, float gateX, float gateY,
	float toX, float toY, float dirX, float dirY, int beamWidth, int totalTicks,
	qboolean full, plan *out, simPlayer *entry );

int searchPrestartGroundedTo( const simWorld *w, float gateX, float gateY,
	float toX, float toY, float dirX, float dirY, int beamWidth, int totalTicks,
	qboolean full, plan *out, simPlayer *entry ) {
	beamCfg cfg;
	plan sub;
	simPlayer p;
	float gates[2][2];
	float gx = gateX - dirX * 16.0f, gy = gateY - dirY * 16.0f;
	float lx = toX - dirX * 16.0f, ly = toY - dirY * 16.0f;
	int t, taken = -1;
	float bestGround = 0.0f, bestGroundX = 0.0f, bestGroundY = 0.0f;

	memset( &cfg, 0, sizeof( cfg ) );
	gates[0][0] = gx;
	gates[0][1] = gy;
	gates[1][0] = lx;
	gates[1][1] = ly;
	cfg.beamWidth = beamWidth;
	cfg.totalTicks = totalTicks;
	cfg.gates = gates;
	cfg.gateCount = 2;
	cfg.spawnAtWorldStart = qtrue;
	cfg.speedPastGates = qtrue;
	cfg.groundedGates = qtrue;
	cfg.stopAtLastGate = full ? qfalse : qtrue;
	VectorSet( cfg.dir, dirX, dirY, 0 );

	memset( &sub, 0, sizeof( sub ) );
	if ( beamRun( w, &cfg, &sub, NULL ) < 0 ) return -1;
	simInitPlayer( w, &p );
	for ( t = 0; t < sub.count; t++ ) {
		simCmd cmd;
		memset( &cmd, 0, sizeof( cmd ) );
		planRowCmd( &sub.rows[t], 0, &cmd );
		simStep( w, &p, &cmd );
		planPush( out, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, 0, cmd.attack );
		if ( simGrounded( &p.ps ) ) {
			float sp = speedXY( &p.ps );
			if ( sp > bestGround ) {
				bestGround = sp;
				bestGroundX = p.ps.origin[0];
				bestGroundY = p.ps.origin[1];
			}
			float dx = lx - p.ps.origin[0], dy = ly - p.ps.origin[1];
			if ( dx * dx + dy * dy < GATE_RADIUS * GATE_RADIUS ) {
				/* the fastest grounded state at the lip, not the first */
				taken = t + 1;
				*entry = p;
			}
		}
	}
	planFree( &sub );
	if ( full ) {
		*entry = p;
		printf( "prestart: full windup %d ticks, final speed %.1f, at %.0f %.0f\n",
			out->count, (double)(speedXY( &entry->ps )), (double)(entry->ps.origin[0]), (double)(entry->ps.origin[1]) );
		printf( "prestart: max grounded speed %.1f at %.0f %.0f\n",
			(double)(bestGround), (double)(bestGroundX), (double)(bestGroundY) );
		return out->count;
	}
	if ( taken < 0 ) {
		out->count = 0;
		return -1;
	}
	out->count = taken;
	printf( "prestart: lip handover at tick %d, speed %.1f, at %.0f %.0f\n",
		taken, (double)(speedXY( &entry->ps )), (double)(entry->ps.origin[0]), (double)(entry->ps.origin[1]) );
	printf( "prestart: max grounded speed %.1f at %.0f %.0f\n",
		(double)(bestGround), (double)(bestGroundX), (double)(bestGroundY) );
	return taken;
}

static int windupRun( const simWorld *w, float gateX, float gateY,
	float dirX, float dirY, const float *aim, int beamWidth, int totalTicks, plan *out, simPlayer *entry ) {
	beamCfg cfg;
	float gates[1][2];
	int t;
	simPlayer p;
	memset( &cfg, 0, sizeof( cfg ) );
	gates[0][0] = gateX;
	gates[0][1] = gateY;
	cfg.beamWidth = beamWidth;
	cfg.totalTicks = totalTicks;
	cfg.gates = gates;
	cfg.gateCount = 1;
	cfg.spawnAtWorldStart = qtrue;
	cfg.speedPastGates = qtrue;
	cfg.crossHandover = qtrue;
	VectorSet( cfg.dir, dirX, dirY, 0 );
	if ( aim ) {
		cfg.hasCrossAim = qtrue;
		cfg.crossAim[0] = aim[0];
		cfg.crossAim[1] = aim[1];
	}
	if ( beamRun( w, &cfg, out, NULL ) < 0 || out->count == 0 ) return -1;
	simInitPlayer( w, &p );
	for ( t = 0; t < out->count; t++ ) {
		simCmd cmd;
		planRowCmd( &out->rows[t], 0, &cmd );
		simStep( w, &p, &cmd );
	}
	if ( !p.started ) return -1;
	*entry = p;
	printf( "prestart: windup crossed at tick %d, speed %.1f, at %.0f %.0f, heading %.0f\n",
		out->count, (double)(speedXY( &p.ps )), (double)(p.ps.origin[0]), (double)(p.ps.origin[1]),
		(double)(atan2f( p.ps.velocity[1], p.ps.velocity[0] ) * 180.0f / ( float )M_PI) );
	return out->count;
}

int searchWindupCross( const simWorld *w, float gateX, float gateY,
	float dirX, float dirY, int beamWidth, int totalTicks, plan *out, simPlayer *entry ) {
	return windupRun( w, gateX, gateY, dirX, dirY, NULL, beamWidth, totalTicks, out, entry );
}

/* --windup-loop: the windup passes these gates in order, then crosses the
 * line toward the aim. The crossing is terminal and scored by its velocity
 * toward the aim, as windupRun does. */
int searchWindupLoop( const simWorld *w, const float ( *gates )[2], int gateCount,
	float crossVzLo, float crossVzHi, float aimX, float aimY, int beamWidth, int totalTicks, plan *out, simPlayer *entry ) {
	beamCfg cfg;
	float g[16][2];
	int t, k;
	simPlayer p;
	if ( gateCount < 1 || gateCount > 16 ) return -1;
	for ( k = 0; k < gateCount; k++ ) { g[k][0] = gates[k][0]; g[k][1] = gates[k][1]; }
	memset( &cfg, 0, sizeof( cfg ) );
	cfg.beamWidth = beamWidth;
	cfg.totalTicks = totalTicks;
	cfg.gates = g;
	cfg.gateCount = gateCount;
	cfg.spawnAtWorldStart = qtrue;
	cfg.crossHandover = qtrue;
	cfg.hasCrossAim = qtrue;
	cfg.crossAim[0] = aimX;
	cfg.crossAim[1] = aimY;
	cfg.loopGates = qtrue;
	cfg.loopCrossVzLo = crossVzLo;
	cfg.loopCrossVzHi = crossVzHi;
	if ( beamRun( w, &cfg, out, NULL ) < 0 || out->count == 0 ) return -1;
	simInitPlayer( w, &p );
	for ( t = 0; t < out->count; t++ ) {
		simCmd cmd;
		planRowCmd( &out->rows[t], 0, &cmd );
		simStep( w, &p, &cmd );
	}
	if ( !p.started ) return -1;
	*entry = p;
	printf( "prestart: loop windup (vz %.0f..%.0f) crossed at tick %d, speed %.1f, vz %.0f, at %.0f %.0f, heading %.0f\n",
		(double)(crossVzLo), (double)(crossVzHi), out->count, (double)(speedXY( &p.ps )), (double)(p.ps.velocity[2]), (double)(p.ps.origin[0]), (double)(p.ps.origin[1]),
		(double)(atan2f( p.ps.velocity[1], p.ps.velocity[0] ) * 180.0f / ( float )M_PI) );
	return out->count;
}

int searchWindupAim( const simWorld *w, float aimX, float aimY,
	int beamWidth, int totalTicks, plan *out, simPlayer *entry ) {
	float aim[2] = { aimX, aimY };
	return windupRun( w, aimX, aimY, 0.0f, 0.0f, aim, beamWidth, totalTicks, out, entry );
}

int searchBeamNoSlams = 0;
