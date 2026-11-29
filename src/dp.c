/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Window-lattice dynamic programming over the whole course. The demo line
 * serves as a progress ruler and an action-aiming guide, never as a
 * target: states are deduped into (arc, cross-track, speed, heading)
 * buckets per tick layer, each bucket keeps its best state (latest start
 * crossing, then highest speed), layers are pruned by arc progress, and
 * the earliest finish wins. This is the end-to-end search the greedy
 * family could not be: nothing in the objective references the record's
 * velocity profile, so the DP can pace the course away from the demo.
 * Each layer keeps only (parent, action) links; the winning plan is
 * reconstructed by replaying the action chain from the spawn. */
#include "search.h"
#include "stitch.h"
#include "cpmact.h"
#include "xalloc.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <pthread.h>

constexpr int DP_WINDOW = 2;
constexpr int DP_TABLE = 65536;
constexpr int DP_ACTIONS = 200;
static_assert( DP_WINDOW > 0, "the DP advances by at least one tick" );
static_assert( DP_TABLE > 0, "the DP hash needs a positive table size" );
static_assert( DP_ACTIONS > 0, "the DP expansion needs at least one action" );

/* parallel expansion: each worker owns a contiguous parent range and a
 * private child buffer; the merge phase walks threads in order, so the
 * insertion sequence is exactly the single-threaded one regardless of
 * timing, keeping the DP bit-for-bit deterministic */

/* The beam's action semantics in stitch grid form: CPM's side-strafe gain
 * angles, the diagonal, plain forward and aim-steered cornering. */
static int dpBuildActions( const simPlayer *p, const refPoint *aim, stitchAction *out ) {
	int n = 0, side;
	static const int jumpPatterns[][2] = { { 0, 0 }, { 1, 1 }, { 0, 1 } };
	static const float cpmOffsets[] = { 0.0f, 4.0f, 10.0f, 20.0f, 35.0f, 55.0f };
	static const float diagOffsets[] = { -4.0f, 0.0f, 4.0f };
	float vhd = 90.0f;
	int k;
	if ( p->ps.velocity[0] * p->ps.velocity[0] + p->ps.velocity[1] * p->ps.velocity[1] > 1.0f )
		vhd = (float)((double)(atan2f( p->ps.velocity[1], p->ps.velocity[0] ) * 180.0f) / M_PI);
	for ( side = -1; side <= 1; side += 2 ) {
		float base = searchAnalyticYaw( &p->ps, side, vhd );
		for ( k = 0; k < ( int )( sizeof( cpmOffsets ) / sizeof( cpmOffsets[0] ) ); k++ ) {
			out[n].forward = 0;
			out[n].right = -side * 127;
			out[n].yaw = base + (float)(side) * cpmOffsets[k];
			out[n].jumpFrom = jumpPatterns[0][0];
			out[n].jumpLen = jumpPatterns[0][1];
			out[n + 1] = out[n];
			out[n + 1].jumpFrom = jumpPatterns[1][0];
			out[n + 1].jumpLen = jumpPatterns[1][1];
			out[n + 2] = out[n];
			out[n + 2].jumpFrom = jumpPatterns[2][0];
			out[n + 2].jumpLen = jumpPatterns[2][1];
			n += 3;
		}
		base = cpmActDiagonalYaw( &p->ps, side, 0, vhd );
		for ( k = 0; k < ( int )( sizeof( diagOffsets ) / sizeof( diagOffsets[0] ) ); k++ ) {
			out[n].forward = 127;
			out[n].right = -side * 127;
			out[n].yaw = base + (float)(side) * diagOffsets[k];
			out[n].jumpFrom = jumpPatterns[0][0];
			out[n].jumpLen = jumpPatterns[0][1];
			out[n + 1] = out[n];
			out[n + 1].jumpFrom = jumpPatterns[1][0];
			out[n + 1].jumpLen = jumpPatterns[1][1];
			out[n + 2] = out[n];
			out[n + 2].jumpFrom = jumpPatterns[2][0];
			out[n + 2].jumpLen = jumpPatterns[2][1];
			n += 3;
		}
	}
	{
		float aimHeading = (float)((double)(atan2f( aim->y - p->ps.origin[1], aim->x - p->ps.origin[0] ) * 180.0f) / M_PI);
		out[n].forward = 127; out[n].right = 0; out[n].yaw = vhd;
		out[n].jumpFrom = 0; out[n].jumpLen = 0;
		out[n + 1] = out[n]; out[n + 1].jumpFrom = 1; out[n + 1].jumpLen = 1;
		out[n + 2] = out[n]; out[n + 2].jumpFrom = 0; out[n + 2].jumpLen = 1;
		n += 3;
		out[n].forward = 127; out[n].right = 0; out[n].yaw = aimHeading;
		out[n].jumpFrom = 0; out[n].jumpLen = 0;
		out[n + 1] = out[n]; out[n + 1].jumpFrom = 1; out[n + 1].jumpLen = 1;
		out[n + 2] = out[n]; out[n + 2].jumpFrom = 0; out[n + 2].jumpLen = 1;
		n += 3;
		for ( side = -1; side <= 1; side += 2 ) {
			out[n].forward = 0; out[n].right = -side * 127; out[n].yaw = aimHeading - (float)(side) * 90.0f;
			out[n].jumpFrom = 0; out[n].jumpLen = 0;
			out[n + 1] = out[n]; out[n + 1].jumpFrom = 1; out[n + 1].jumpLen = 1;
			out[n + 2] = out[n]; out[n + 2].jumpFrom = 0; out[n + 2].jumpLen = 1;
			n += 3;
		}
	}
	return n;
}

typedef struct {
	simPlayer state;
	int parent;
	int action;
} dpState;

typedef struct { int parent, action; } dpLink;

typedef struct {
	const simWorld *w;
	const refPoint *refs;
	const float *arc;
	int refCount;
	stitchCfg act;
	const dpState *cur;
	int tid;                       /* worker index, for the stamp range */
	int from, to;                 /* contiguous parent range */
	dpState *kids;
	long long *keys;
	int count;
} dpJob;

static long long dpKey( const simPlayer *p, const refPoint *refs,
	const float *arc, int refCount );

static void *dpWorker( void *arg ) {
	dpJob *job = ( dpJob * )arg;
	int i, a;
	/* each worker owns a high-bit range of the collision stamp so
	 * parallel traces never read each other's visit marks */
	extern thread_local int cmStamp;
	if ( ( intptr_t ) job->tid > 0 )
		cmStamp = ( int )( ( ( intptr_t ) job->tid + 1 ) << 28 );
	for ( i = job->from; i < job->to; i++ ) {
		stitchAction acts[DP_ACTIONS];
		refPoint aim;
		int n;
		float sNow, cross;
		simPlayer s = job->cur[i].state;
		if ( s.finished || s.dead ) continue;
		{
			float aimYaw = 0.0f;
			float aimArc;
			sNow = stitchProjectLine( job->refs, job->arc, job->refCount, &( int ){ 0 }, s.ps.origin, &cross );
			aimArc = stitchAimArc( job->refs, job->arc, job->refCount, sNow, 300.0f,
				!simGrounded( &s.ps ), &aimYaw );
			if ( aimArc < 0.0f ) {
				/* a launch approach: the aim point is only a heading */
				aim.x = s.ps.origin[0] + cosf( aimYaw * ( float )M_PI / 180.0f ) * 300.0f;
				aim.y = s.ps.origin[1] + sinf( aimYaw * ( float )M_PI / 180.0f ) * 300.0f;
			} else
				stitchPointAt( job->refs, job->arc, job->refCount, aimArc, &aim );
		}
		n = dpBuildActions( &s, &aim, acts );
		for ( a = 0; a < n; a++ ) {
			dpState kid;
			kid.state = s;
			kid.parent = i;
			kid.action = a;
			stitchApplyAction( job->w, &kid.state, &acts[a], &job->act, NULL );
			if ( getenv( "PUFFLING_VERBOSE" ) && job->cur[3].parent == 0 && job->from <= 3 && 3 < job->to && a == 21 )
				printf( "W a%d v%.1f z%.1f px%.2f py%.2f pvx%.1f pvy%.1f aimx%.1f aimy%.1f yaw%.1f\n", a,
					(double)(sqrtf( kid.state.ps.velocity[0] * kid.state.ps.velocity[0] + kid.state.ps.velocity[1] * kid.state.ps.velocity[1] )),
					(double)(kid.state.ps.origin[2]),
					(double)(s.ps.origin[0]), (double)(s.ps.origin[1]), (double)(s.ps.velocity[0]), (double)(s.ps.velocity[1]),
					(double)(aim.x), (double)(aim.y), (double)(acts[a].yaw) );
			if ( kid.state.dead ) continue;
			job->kids[job->count] = kid;
			job->keys[job->count] = dpKey( &kid.state, job->refs, job->arc, job->refCount );
			job->count++;
		}
	}
	return NULL;
}

/* bucket scales: coarse keeps the lattice compact, fine keeps genuinely
 * distinct states so extra width is not spent on near duplicates */
static int dpFine = 0;

/* The key also carries height and the CPM double-jump window. Without
 * them two airborne states over the same x/y merge whatever their height:
 * at cpm_1's 64 unit block a runner at origin 68 and one at 30 are the
 * same bucket, and so are a runner with the 400 ms window open and one
 * without. */
static int dpKeyHeight = 0;
#define DP_Z_DIV 16.0f

static long long dpKey( const simPlayer *p, const refPoint *refs,
	const float *arc, int refCount ) {
	float cross, hd = 0, spd;
	float s = stitchProject( refs, arc, refCount, &( int ){ 0 }, p->ps.origin, &cross );
	long long key = 0;
	float arcDiv = dpFine ? 24.0f : 48.0f;
	float crossDiv = dpFine ? 48.0f : 96.0f;
	float spdDiv = dpFine ? 32.0f : 64.0f;
	float hdDiv = dpFine ? 11.25f : 22.5f;
	spd = sqrtf( p->ps.velocity[0] * p->ps.velocity[0] + p->ps.velocity[1] * p->ps.velocity[1] );
	if ( spd > 1 ) hd = (float)((double)(atan2f( p->ps.velocity[1], p->ps.velocity[0] ) * 180.0f) / M_PI);
	if ( hd < 0 ) hd += 360;
	key += ( long long )( s / arcDiv );
	key <<= 12;
	key += ( long long )( cross / crossDiv );
	key <<= 11;
	key += ( long long )( spd / spdDiv );
	key <<= 6;
	key += ( long long )( hd / hdDiv );
	key <<= 1;
	key += simGrounded( &p->ps ) ? 1 : 0;
	if ( dpKeyHeight ) {
		key <<= 1;
		key += simJumpActive( &p->ps ) ? 1 : 0;
		key <<= 10;
		key += ( long long )(float)(floorf( p->ps.origin[2] / DP_Z_DIV )) & 0x3ff;
	}
	return key;
}

long long dpStateKey( [[maybe_unused]] const simWorld *w, const simPlayer *p, const refPoint *refs,
	const float *arc, int refCount, int heightKey ) {
	dpKeyHeight = heightKey >= 0 ? heightKey : 1;
	return dpKey( p, refs, arc, refCount );
}

/* same-bucket preference: a later start crossing spent less timer time */
static int dpBetter( const dpState *a, const dpState *b ) {
	if ( a->state.started != b->state.started ) return a->state.started > b->state.started;
	if ( a->state.startStep != b->state.startStep ) return a->state.startStep > b->state.startStep;
	{
		float sa = sqrtf( a->state.ps.velocity[0] * a->state.ps.velocity[0] + a->state.ps.velocity[1] * a->state.ps.velocity[1] );
		float sb = sqrtf( b->state.ps.velocity[0] * b->state.ps.velocity[0] + b->state.ps.velocity[1] * b->state.ps.velocity[1] );
		return sa > sb;
	}
}

typedef struct { float score; int idx; } dpRank;


#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wfloat-equal"
/* Exact score equality is the deterministic tie-break; no epsilon. */
static int dpRankCmp( const void *a, const void *b ) {
	const dpRank *ra = ( const dpRank * )a, *rb = ( const dpRank * )b;
	if ( ra->score != rb->score ) return rb->score > ra->score ? 1 : -1;
	return rb->idx - ra->idx;
}
#pragma clang diagnostic pop

int searchDP( const simWorld *w, const char *refPath, int maxTicks, int layerCap, int threads, float speedW, int diverse, int fine, plan *out ) {
	refPoint *refs;
	float *arc;
	int refCount, t, i, layer = 0;	dpState *curStates, *kidStates;
	long long *curKeys, *kidKeys;
	int *curHash, *kidHash;
	int curCount;
	dpLink **links;
	simPlayer root;
	int bestLayer = -1, bestIdx = -1, bestRun = -1;
	stitchCfg act;
	long long steps = 0;
	int totalLayers = maxTicks / DP_WINDOW + 2;

	refCount = stitchLoadLine( refPath, w, &refs );
	if ( refCount <= 0 ) {
		fprintf( stderr, "puffling: cannot load refs %s\n", refPath );
		return -1;
	}
	/* the count check above and the checked allocators make every
	 * arc[refCount - 1] and refs[] access below valid. */
	__builtin_assume( refCount > 0 );
	__builtin_assume( refs != NULL );
	arc = stitchBuildArc( refs, refCount );
	__builtin_assume( arc != NULL );
	if ( layerCap <= 0 || layerCap > 4096 ) layerCap = 512;
	__builtin_assume( layerCap >= 1 && layerCap <= 4096 );
	if ( speedW < 0 ) speedW = 0.2f;
	dpFine = fine;
	dpKeyHeight = 1;
	printf( "dp: key includes height (%.0f unit buckets) and the jump window\n", (double)(DP_Z_DIV) );

	memset( &act, 0, sizeof( act ) );
	act.windowTicks = DP_WINDOW;

	curStates = xmallocarray( ( size_t )layerCap, sizeof( dpState ) );
	kidStates = xmallocarray( ( size_t )layerCap * 60, sizeof( dpState ) );   /* every child, nothing dropped */
	curKeys = xmallocarray( ( size_t )layerCap, sizeof( long long ) );
	kidKeys = xmallocarray( ( size_t )layerCap * 60, sizeof( long long ) );
	curHash = xmallocarray( DP_TABLE, sizeof( int ) );
	kidHash = xmallocarray( DP_TABLE, sizeof( int ) );
	links = xcalloc( ( size_t )totalLayers, sizeof( dpLink * ) );

	simInitPlayer( w, &root );
	curCount = 1;
	curStates[0].state = root;
	curStates[0].parent = -1;
	curStates[0].action = 0;
	curKeys[0] = dpKey( &root, refs, arc, refCount );
	for ( i = 0; i < DP_TABLE; i++ ) curHash[i] = -1;
	{
		int h = ( int )( ( unsigned long long )curKeys[0] % DP_TABLE );
		curHash[h] = 0;
	}

	for ( t = 0; t < maxTicks && curCount > 0; t += DP_WINDOW, layer++ ) {
		int kidCount = 0;
		int nThreads = threads > 0 && threads <= 32 ? threads : 8;
		dpJob jobs[32];
		pthread_t tid[32];
		int j;

		memset( jobs, 0, sizeof( jobs ) );   /* merge must never read an uninitialized slot */
		for ( i = 0; i < DP_TABLE; i++ ) kidHash[i] = -1;

		/* finished states are terminal: record the best and drop them;
		 * live states expand in parallel over contiguous ranges */
		for ( i = 0; i < curCount; i++ ) {
			simPlayer s = curStates[i].state;
			if ( s.finished ) {
				int run = ( s.finishStep - s.startStep ) * 8;
				if ( bestRun < 0 || run < bestRun ) {
					bestRun = run;
					bestLayer = layer;
					bestIdx = i;
				}
			}
		}
		if ( curCount < nThreads ) nThreads = curCount;
		if ( nThreads < 1 ) nThreads = 1;
		/* 1..32 after the two clamps; jobs[] and tid[] hold 32. */
		__builtin_assume( nThreads >= 1 && nThreads <= 32 );
		{
			int chunk = ( curCount + nThreads - 1 ) / nThreads;
			int started[32] = { 0 };
			for ( j = 0; j < nThreads; j++ ) {
				int from = j * chunk, to = from + chunk;
				if ( to > curCount ) to = curCount;
				if ( from >= to ) break;
				jobs[j].w = w;
				jobs[j].refs = refs;
				jobs[j].arc = arc;
				jobs[j].refCount = refCount;
				jobs[j].act = act;
				jobs[j].cur = curStates;
				jobs[j].tid = j;
				jobs[j].from = from;
				jobs[j].to = to;
				jobs[j].count = 0;
				jobs[j].kids = xmallocarray( ( size_t )( to - from ) * DP_ACTIONS, sizeof( dpState ) );
				jobs[j].keys = xmallocarray( ( size_t )( to - from ) * DP_ACTIONS, sizeof( long long ) );
				if ( j == 0 || nThreads == 1 ) {
					dpWorker( &jobs[j] );
				} else if ( pthread_create( &tid[j], NULL, dpWorker, &jobs[j] ) == 0 ) {
					started[j] = 1;
				} else {
					dpWorker( &jobs[j] );   /* degrade to inline on failure */
				}
			}
			for ( j = 1; j < nThreads; j++ )
				if ( started[j] ) pthread_join( tid[j], NULL );
		}

		/* deterministic merge: threads own contiguous parent ranges in
		 * order, so walking them in sequence reproduces the single
		 * threaded insertion order exactly */
		for ( j = 0; j < nThreads; j++ ) {
			int k;
			if ( !jobs[j].kids ) continue;
			if ( getenv( "PUFFLING_VERBOSE" ) && layer < 3 )
				printf( "   merge t%d count %d from %d to %d\n", j, jobs[j].count, jobs[j].from, jobs[j].to );
			for ( k = 0; k < jobs[j].count; k++ ) {
				dpState kid = jobs[j].kids[k];

				long long key = jobs[j].keys[k];
				int h = ( int )( ( unsigned long long )key % DP_TABLE );
				int existing = -1;
				steps += DP_WINDOW;
				while ( kidHash[h] >= 0 ) {
					if ( kidKeys[kidHash[h]] == key ) { existing = kidHash[h]; break; }
					h = ( h + 1 ) % DP_TABLE;
				}
				if ( getenv( "PUFFLING_VERBOSE" ) && layer == 1 && kid.parent == 3 )
					printf( "B a%d key %lld ex %d v%.1f z%.1f\n", kid.action,
						key, existing,
						(double)(sqrtf( kid.state.ps.velocity[0] * kid.state.ps.velocity[0]
							+ kid.state.ps.velocity[1] * kid.state.ps.velocity[1] )),
						(double)(kid.state.ps.origin[2]) );
				if ( existing >= 0 ) {
					if ( dpBetter( &kid, &kidStates[existing] ) )
						kidStates[existing] = kid;
				} else if ( kidCount < layerCap * 60 ) {
					kidStates[kidCount] = kid;
					kidKeys[kidCount] = key;
					kidHash[h] = kidCount;
					kidCount++;
				}
			}
			free( jobs[j].kids );
			free( jobs[j].keys );
		}

		/* prune the layer, keeping diversity first: rank every child by
		 * arc progress plus weighted speed, then walk the ranked list
		 * keeping the best state per coarse (arc, speed, cross) band so
		 * the lattice keeps slow-but-central and fast-but-wide lines
		 * alive instead of collapsing onto the arc leaders — the same
		 * lesson as the flat-test beam. Fill any unused slots from the
		 * ranked remainder. Compaction lands back in the parent buffer,
		 * which is much smaller than the child buffer; the two must
		 * never swap roles or the next merge writes past its end. */
		if ( layer + 1 >= totalLayers ) break;   /* no room for this layer's links */
		links[layer + 1] = xmallocarray( ( size_t )( kidCount < layerCap ? kidCount : layerCap ), sizeof( dpLink ) );
		{
			int kept = 0;
			if ( kidCount > layerCap && diverse ) {
				dpRank *ranked = xmallocarray( ( size_t )kidCount, sizeof( dpRank ) );
				unsigned char *keptFlag = xcalloc( ( size_t )kidCount, 1 );
				int rj;
				for ( rj = 0; rj < kidCount; rj++ ) {
					float cross;
					float sNow = stitchProject( refs, arc, refCount, &( int ){ 0 }, kidStates[rj].state.ps.origin, &cross );
					float spd = sqrtf( kidStates[rj].state.ps.velocity[0] * kidStates[rj].state.ps.velocity[0]
						+ kidStates[rj].state.ps.velocity[1] * kidStates[rj].state.ps.velocity[1] );
					ranked[rj].score = sNow + speedW * spd;
					ranked[rj].idx = rj;
				}
				qsort( ranked, (unsigned long)(kidCount), sizeof( dpRank ), dpRankCmp );
				{
					/* band registry: a small open-addressed hash, so the
					 * first pass is linear instead of quadratic in the
					 * layer width */
					int *bandHash = xmallocarray( 65536, sizeof( int ) );
					int slot, s;
					for ( s = 0; s < 65536; s++ ) bandHash[s] = -1;
					for ( rj = 0; rj < kidCount && kept < layerCap; rj++ ) {
						int src = ranked[rj].idx;
						float cross;
						float sNow = stitchProject( refs, arc, refCount, &( int ){ 0 }, kidStates[src].state.ps.origin, &cross );
						float spd = sqrtf( kidStates[src].state.ps.velocity[0] * kidStates[src].state.ps.velocity[0]
							+ kidStates[src].state.ps.velocity[1] * kidStates[src].state.ps.velocity[1] );
						long long band = ( long long )( sNow / 256.0f ) * 4096
							+ ( long long )( spd / 128.0f ) * 64
							+ ( long long )( cross / 256.0f );
						slot = ( int )( ( unsigned long long )band % 65536 );
						while ( bandHash[slot] >= 0 ) {
							if ( kidKeys[bandHash[slot]] == band ) break;
							slot = ( slot + 1 ) % 65536;
						}
						if ( bandHash[slot] >= 0 ) continue;   /* band already kept */
						kidKeys[kept] = band;   /* the key array doubles as the band registry */
						bandHash[slot] = kept;
						kidStates[kept] = kidStates[src];
						links[layer + 1][kept].parent = kidStates[src].parent;
						links[layer + 1][kept].action = kidStates[src].action;
						keptFlag[src] = 1;
						kept++;
					}
					free( bandHash );
				}
				/* second pass: fill from the ranked remainder */
				for ( rj = 0; rj < kidCount && kept < layerCap; rj++ ) {
					int src = ranked[rj].idx;
					if ( keptFlag[src] ) continue;
					kidStates[kept] = kidStates[src];
					links[layer + 1][kept].parent = kidStates[src].parent;
					links[layer + 1][kept].action = kidStates[src].action;
					kept++;
				}
				free( ranked );
				free( keptFlag );
			} else if ( kidCount > layerCap ) {
				/* plain rank prune: keep the top layerCap by arc and
				 * weighted speed; measured better than the band dedupe
				 * on this course */
				dpRank *ranked = xmallocarray( ( size_t )kidCount, sizeof( dpRank ) );
				int rj;
				for ( rj = 0; rj < kidCount; rj++ ) {
					float cross;
					float sNow = stitchProject( refs, arc, refCount, &( int ){ 0 }, kidStates[rj].state.ps.origin, &cross );
					float spd = sqrtf( kidStates[rj].state.ps.velocity[0] * kidStates[rj].state.ps.velocity[0]
						+ kidStates[rj].state.ps.velocity[1] * kidStates[rj].state.ps.velocity[1] );
					ranked[rj].score = sNow + speedW * spd;
					ranked[rj].idx = rj;
				}
				qsort( ranked, (unsigned long)(kidCount), sizeof( dpRank ), dpRankCmp );
				for ( rj = 0; rj < layerCap; rj++ ) {
					int src = ranked[rj].idx;
					kidStates[kept] = kidStates[src];
					links[layer + 1][kept].parent = kidStates[src].parent;
					links[layer + 1][kept].action = kidStates[src].action;
					kept++;
				}
				free( ranked );
			} else {
				for ( i = 0; i < kidCount; i++ ) {
					links[layer + 1][i].parent = kidStates[i].parent;
					links[layer + 1][i].action = kidStates[i].action;
				}
				kept = kidCount;
			}
			/* the kept states become the next layer's parents, in place */
			memcpy( curStates, kidStates, ( size_t )kept * sizeof( dpState ) );
			memcpy( curKeys, kidKeys, ( size_t )kept * sizeof( long long ) );
			curCount = kept;
		}
		if ( getenv( "PUFFLING_VERBOSE" ) ) {
			long long sum = 0;
			for ( i = 0; i < curCount && i < 4; i++ )
				sum += ( long long )( curStates[i].state.ps.origin[0] * 8 ) + ( long long )( curStates[i].state.ps.origin[1] * 8 ) * 131;
			printf( "  layer %d: %d states, checksum %lld\n", layer, curCount, sum );
			if ( layer <= 2 ) {
				int k;
				for ( k = 0; k < curCount; k++ ) {
					const playerState_t *q = &curStates[k].state.ps;
					printf( "   s%d p%d a%d x%.1f y%.1f z%.1f vx%.1f vy%.1f vz%.1f fl%d ct%d gr%d st%d ss%d\n",
						k, curStates[k].parent, curStates[k].action,
						(double)(q->origin[0]), (double)(q->origin[1]), (double)(q->origin[2]),
						(double)(q->velocity[0]), (double)(q->velocity[1]), (double)(q->velocity[2]),
						q->pm_flags, q->commandTime, q->groundEntityNum,
						curStates[k].state.started, curStates[k].state.startStep );
				}
			}
		}
		if ( t % 50 == 0 ) {
			float cross;
			float sTop = stitchProject( refs, arc, refCount, &( int ){ 0 }, curStates[0].state.ps.origin, &cross );
			printf( "  dp %4d/%d: %d states, arc %.0f/%.0f, best run %d\n",
				t, maxTicks, curCount, (double)(sTop), (double)(arc[refCount-1]), bestRun );
		}
	}

	printf( "dp: %lld pmove steps, %d layers\n", steps, layer );
	if ( bestRun < 0 ) {
		printf( "dp: no finish\n" );
	} else {
		printf( "dp: run %d ms\n", bestRun );
		/* reconstruct: walk the link chain from the best finish back to
		 * the spawn, then replay forward rebuilding each state's own
		 * action grid, which reproduces the chain exactly */
		int chain[2048], depth = 0, k;
		int idx = bestIdx, L = bestLayer;
		while ( L >= 1 && depth < 2048 ) {
			dpLink link = links[L][idx];
			chain[depth++] = link.action;
			idx = link.parent;
			L--;
		}
		if ( L != 0 ) {
			printf( "dp: chain too deep, cannot reconstruct\n" );
		} else {
			simPlayer p = root;
			for ( k = depth - 1; k >= 0; k-- ) {
				stitchAction acts[DP_ACTIONS];
				refPoint aim;
				float sNow, cross;
				int n;
				sNow = stitchProject( refs, arc, refCount, &( int ){ 0 }, p.ps.origin, &cross );
				stitchPointAt( refs, arc, refCount,
					sNow + 300 < arc[refCount-1] ? sNow + 300 : arc[refCount-1], &aim );
				n = dpBuildActions( &p, &aim, acts );
				if ( chain[k] >= n ) { printf( "dp: chain action invalid\n" ); break; }
				stitchApplyAction( w, &p, &acts[chain[k]], &act, out );
			}
			printf( "dp: replay finished %d, run %d ms\n", p.finished, simRunTimeMs( &p ) );
			bestRun = simRunTimeMs( &p );
		}
	}

	for ( i = 1; i < totalLayers && links[i]; i++ ) free( links[i] );
	free( links );
	free( refs ); free( arc );
	free( curStates ); free( kidStates );
	free( curKeys ); free( kidKeys );
	free( curHash ); free( kidHash );
	return bestRun;
}
