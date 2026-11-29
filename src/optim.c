/* SPDX-License-Identifier: GPL-2.0-or-later */
/* `optim`: a hill climber over a lattice plan's hop list.
 *
 * The design is bxt-rs's TAS optimizer (Half-Life, src/modules/
 * tas_optimizer): the plan is a short script, here one hopGraphRollMode
 * call per hop with a heading offset, a forced side and a jump mode; each
 * try changes one hop a little, re-rolls the run from the cached state
 * before that hop, and keeps the change only if the result is strictly
 * better. The hop controller regenerates every later tick from the new
 * state, so a change does not break the rest of the run the way an
 * open-loop row edit does (refinehops.c).
 *
 * Mutation mix, as bxt-rs: the offset moves by up to 1 degree, or 5% of the
 * time jumps anywhere in +-60; 5% of the time the side changes; 5% of the
 * time the jump mode changes. A round tries `batch` mutants in parallel and
 * takes the best improvement by index, so the result does not depend on the
 * thread count.
 *
 * The objective is the run time (or the tick a goal box is reached),
 * alive and with at least minHealth; at equal time, higher speed wins, so
 * the climber can move along a plateau of equal ticks. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>

#include "optim.h"
#include "prof.h"
#include "archive.h"
#include "par.h"
#include "stitch.h"
#include "cm_public.h"

#define OPTIM_EXTRA_HOPS 64

typedef struct {
	float off;
	int side;
	int jump;
} optimGene;

typedef struct {
	int ok;
	int t;          /* run ms, or goal-tick ms (progress mode: move) */
	float val;      /* minimized: t, or minus the ruler arc at atTick */
	float spd;      /* horizontal speed when done */
	int used;       /* genes rolled, extra repeats of the last one included */
	int steps;      /* sim steps when done */
	int health;
	int tele;       /* the teleport that ended a --to-teleport run */
	int fragile;    /* some move came within simSnapMargin of a .5 tie.
	                 * Reported only: with the snap model exact (rint, ties
	                 * to even) it does not predict divergence, and ranking
	                 * by it once let a run that went nowhere win */
} optimScore;

typedef struct {
	const simWorld *w;
	const optimCfg *cfg;
	const refPoint *refs;
	const float *arc;
	int refCount;
	float look;
	int tickCap, walkHop;
	const optimGene *genes;
	int n;
	/* a merged plan's archived tail, replayed after the last hop */
	const simCmd *suffix;
	int suffixCount;
	const simPlayer *cache;   /* cache[k]: the state before gene k */
	const unsigned char *cacheFrag; /* fragile before gene k */
	int teleportsAtRoot;
	int teleportIndex;    /* the seed's teleport; -1 until the seed is rolled */
	int limitSteps;           /* prune: past this, the run cannot win */
	/* the round's mutants: gene `at` replaced by `gene` */
	const int *at;
	const optimGene *mut;
	const int *blockLen;      /* genes at+1 .. at+len-1 shift by blockDelta */
	const float *blockDelta;
	optimScore *score;
} optimCtx;

static double optimNowMs( void ) {
	struct timeval tv;
	gettimeofday( &tv, NULL );
	return ( double )tv.tv_sec * 1000.0 + ( double )tv.tv_usec / 1000.0;
}

static unsigned optimRand( unsigned *s ) {
	unsigned x = *s;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*s = x ? x : 0x9e3779b9u;
	return *s;
}

static float optimUniform( unsigned *s, float lo, float hi ) {
	return lo + ( hi - lo ) * ( float )( optimRand( s ) >> 8 ) / ( float )( 1u << 24 );
}

void optimDefaults( optimCfg *c ) {
	memset( c, 0, sizeof( *c ) );
	c->seconds = 60.0;
	c->batch = 16;
	c->seed = 1;
	c->minHealth = 1;
	c->maxCross = 500.0f;
	c->maxDrop = 250.0f;
	c->floorDepth = 300.0f;
}

static int optimAtGoal( const optimCfg *cfg, const simPlayer *p ) {
	const float *b = cfg->goalBox;
	return cfg->hasGoal && !p->dead && simGrounded( &p->ps )
		&& ( cfg->goalHealth <= 0 || p->ps.stats[STAT_HEALTH] >= cfg->goalHealth )
		&& ( cfg->goalAmmo <= 0 || ( p->hasRL && p->ps.ammo[WP_ROCKET_LAUNCHER] >= cfg->goalAmmo ) )
		&& ( cfg->goalSpeed <= 0.0f || p->ps.velocity[0] * p->ps.velocity[0]
			+ p->ps.velocity[1] * p->ps.velocity[1] >= cfg->goalSpeed * cfg->goalSpeed )
		&& p->ps.origin[0] >= b[0] && p->ps.origin[0] <= b[1]
		&& p->ps.origin[1] >= b[2] && p->ps.origin[1] <= b[3]
		&& p->ps.origin[2] >= b[4] && p->ps.origin[2] <= b[5];
}

static int optimDone( const optimCfg *cfg, const simPlayer *p, int teleportsAtRoot ) {
	/* a reset net back to the section start also teleports: only the
	 * teleport the seed reached counts (optimTeleportIndex) */
	if ( cfg->toTeleport ) return p->teleportCount > teleportsAtRoot;
	return cfg->hasGoal ? optimAtGoal( cfg, p ) : ( p->finished ? 1 : 0 );
}

/* roll genes from index k (gene k replaced by *alt when alt != NULL),
 * starting at cache[k]. record != NULL stores the state before each gene;
 * out != NULL appends the rows. */
static optimScore optimRollBody( const optimCtx *c, int k, const optimGene *alt,
	int blen, float bdelta, int limitSteps, simPlayer *record, unsigned char *recordFrag, plan *out );

static optimScore optimRoll( const optimCtx *c, int k, const optimGene *alt,
	int blen, float bdelta, int limitSteps, simPlayer *record, unsigned char *recordFrag, plan *out ) {
	optimScore sc;
	PROF_ZONE( zone, "optim roll" );
	sc = optimRollBody( c, k, alt, blen, bdelta, limitSteps, record, recordFrag, out );
	PROF_END( zone );
	return sc;
}

static optimScore optimRollBody( const optimCtx *c, int k, const optimGene *alt,
	int blen, float bdelta, int limitSteps, simPlayer *record, unsigned char *recordFrag, plan *out ) {
	optimScore sc;
	simPlayer q = c->cache[k];
	int g, frag = c->cacheFrag[k];
	memset( &sc, 0, sizeof( sc ) );
	/* with a suffix the hop list does not grow: the tail finishes */
	for ( g = k; g < c->n + ( c->suffix ? 0 : OPTIM_EXTRA_HOPS ); g++ ) {
		optimGene shifted;
		const optimGene *ge = ( g == k && alt ) ? alt : &c->genes[g < c->n ? g : c->n - 1];
		if ( g > k && g < k + blen && g < c->n ) {
			shifted = *ge;
			shifted.off += bdelta;
			ge = &shifted;
		}
		int tookOff = 0;
		int cap = ge->jump == HOP_JUMP_WALK ? c->walkHop : c->tickCap;
		if ( record ) record[g] = q;
		if ( recordFrag ) recordFrag[g] = ( unsigned char )frag;
		if ( c->cfg->atTick > 0 && c->cfg->atTick - q.steps < cap ) cap = c->cfg->atTick - q.steps;
		simSnapFragile = 0;
		hopGraphRollMode( c->w, c->refs, c->arc, c->refCount, c->look, &q, ge->off,
			ge->side, ge->jump, cap, out, &tookOff );
		frag |= simSnapFragile;
		if ( c->suffix && g == c->n - 1 && !q.dead && !q.finished ) {
			int s;
			for ( s = 0; s < c->suffixCount && !q.dead && !q.finished; s++ ) {
				simStep( c->w, &q, &c->suffix[s] );
				if ( out ) planPushW( out, 1, c->suffix[s].forward, c->suffix[s].right, c->suffix[s].up,
					c->suffix[s].yaw, c->suffix[s].pitch, c->suffix[s].attack, c->suffix[s].weapon );
				if ( c->cfg->atTick > 0 && q.steps >= c->cfg->atTick ) break;
				if ( c->cfg->atTick <= 0 && limitSteps > 0 && q.steps > limitSteps ) return sc;
			}
			frag |= simSnapFragile;
		}
		sc.fragile = frag;
		if ( q.dead ) return sc;
		if ( c->cfg->atTick > 0 && q.steps >= c->cfg->atTick ) {
			int seg = 0;
			float cross;
			sc.health = q.ps.stats[STAT_HEALTH];
			if ( sc.health < c->cfg->minHealth ) return sc;
			sc.ok = 1;
			sc.used = g + 1;
			sc.steps = q.steps;
			sc.t = q.steps;
			sc.val = -stitchProjectLine( c->refs, c->arc, c->refCount, &seg, q.ps.origin, &cross );
			if ( c->cfg->maxCross > 0.0f && fabsf( cross ) > c->cfg->maxCross ) {
				sc.ok = 0;
				return sc;
			}
			if ( c->cfg->floorDepth > 0.0f ) {
				static const vec3_t fmins = { -15, -15, -24 }, fmaxs = { 15, 15, 32 };
				trace_t tr;
				vec3_t down;
				VectorCopy( q.ps.origin, down );
				down[2] -= c->cfg->floorDepth;
				CM_BoxTrace( &tr, q.ps.origin, down, fmins, fmaxs, 0, MASK_PLAYERSOLID, qfalse );
				if ( tr.fraction >= 1.0f ) {
					sc.ok = 0;
					return sc;
				}
			}
			if ( c->cfg->maxDrop > 0.0f && seg >= 0 && seg < c->refCount ) {
				float zLow = c->refs[seg].z;
				if ( seg + 1 < c->refCount && c->refs[seg + 1].z < zLow ) zLow = c->refs[seg + 1].z;
				if ( q.ps.origin[2] < zLow - c->cfg->maxDrop ) {
					sc.ok = 0;
					return sc;
				}
			}
			sc.spd = sqrtf( q.ps.velocity[0] * q.ps.velocity[0] + q.ps.velocity[1] * q.ps.velocity[1] );
			return sc;
		}
		if ( c->cfg->toTeleport && q.teleportCount > c->teleportsAtRoot
			&& c->teleportIndex >= 0 && q.teleportIndex != c->teleportIndex ) return sc;
		if ( optimDone( c->cfg, &q, c->teleportsAtRoot ) ) {
			sc.health = q.ps.stats[STAT_HEALTH];
			if ( sc.health < c->cfg->minHealth ) return sc;
			sc.ok = 1;
			sc.used = g + 1;
			sc.steps = q.steps;
			sc.tele = q.teleportIndex;
			sc.t = c->cfg->toTeleport ? q.teleportStep * SIM_STEP_MS
				: c->cfg->hasGoal ? q.steps * SIM_STEP_MS : simRunTimeMs( &q );
			sc.val = ( float )sc.t;
			sc.spd = sqrtf( q.ps.velocity[0] * q.ps.velocity[0] + q.ps.velocity[1] * q.ps.velocity[1] );
			return sc;
		}
		if ( q.finished ) return sc;
		if ( c->cfg->atTick <= 0 && limitSteps > 0 && q.steps > limitSteps ) return sc;
	}
	return sc;
}

static int optimBetter( const optimScore *a, const optimScore *b ) {
	if ( !a->ok ) return 0;
	if ( !b->ok ) return 1;
	if ( a->val < b->val - 0.01f ) return 1;
	if ( a->val > b->val + 0.01f ) return 0;
	return a->spd > b->spd + 0.5f;
}

static void optimRange( void *ctx, int tid, int from, int to ) {
	const optimCtx *c = ( const optimCtx * )ctx;
	int i;
	( void )tid;
	for ( i = from; i < to; i++ )
		c->score[i] = optimRoll( c, c->at[i], &c->mut[i], c->blockLen[i], c->blockDelta[i],
			c->limitSteps, NULL, NULL, NULL );
}

static int optimLoadHops( const char *path, char *ruler, size_t rulerSize, float *look,
	int *tickCap, int *walkHop, int *prefixTicks, optimGene **genes, int *n,
	char *suffixPlan, size_t suffixSize, int *suffixCmd ) {
	FILE *f = fopen( path, "r" );
	char line[4096];
	int cap = 0;
	if ( !f ) return 0;
	*genes = NULL;
	*n = 0;
	ruler[0] = 0;
	while ( fgets( line, sizeof( line ), f ) ) {
		float off;
		int side, jump;
		line[strcspn( line, "\r\n" )] = 0;
		if ( !strncmp( line, "ruler ", 6 ) ) snprintf( ruler, rulerSize, "%s", line + 6 );
		else if ( sscanf( line, "look %f", look ) == 1 ) continue;
		else if ( sscanf( line, "tick-cap %d", tickCap ) == 1 ) continue;
		else if ( sscanf( line, "walk-hop %d", walkHop ) == 1 ) continue;
		else if ( sscanf( line, "prefix-ticks %d", prefixTicks ) == 1 ) continue;
		else if ( !strncmp( line, "suffix ", 7 ) ) {
			char *sp = strrchr( line + 7, ' ' );
			if ( sp && sscanf( sp + 1, "%d", suffixCmd ) == 1 ) {
				*sp = 0;
				snprintf( suffixPlan, suffixSize, "%s", line + 7 );
			}
		}
		else if ( sscanf( line, "hop %f %d %d", &off, &side, &jump ) == 3 ) {
			if ( *n == cap ) {
				cap = cap ? cap * 2 : 64;
				*genes = realloc( *genes, ( size_t )cap * sizeof( **genes ) );
			}
			( *genes )[*n].off = off;
			( *genes )[*n].side = side;
			( *genes )[*n].jump = jump;
			( *n )++;
		}
	}
	fclose( f );
	return ruler[0] && *n > 0;
}

static void optimWriteHops( const char *path, const char *ruler, float look, int tickCap,
	int walkHop, int prefixTicks, const optimGene *genes, int n, const char *suffixPlan, int suffixCmd ) {
	FILE *f = fopen( path, "w" );
	int i;
	if ( !f ) return;
	fprintf( f, "# puffling hops v1\nruler %s\nlook %.9g\ntick-cap %d\nwalk-hop %d\nprefix-ticks %d\n",
		ruler, (double)(look), tickCap, walkHop, prefixTicks );
	for ( i = 0; i < n; i++ )
		fprintf( f, "hop %.9g %d %d\n", (double)(genes[i].off), genes[i].side, genes[i].jump );
	if ( suffixPlan && suffixPlan[0] ) fprintf( f, "suffix %s %d\n", suffixPlan, suffixCmd );
	fclose( f );
}

int runOptim( const simWorld *w, const char *planPath, const char *hopsPath,
	const char *outPath, const optimCfg *cfg ) {
	char ruler[4096], suffixPlan[512] = "";
	int suffixCmd = 0, suffixCount = 0;
	simCmd *suffix = NULL;
	float look = 420.0f;
	int tickCap = 120, walkHop = 0, prefixTicks = 0, n = 0, i, t, rc = -1;
	optimGene *genes = NULL, *mut = NULL;
	refPoint *refs = NULL;
	float *arc = NULL;
	int refCount;
	plan pl, prefix, out;
	simPlayer root, *cache = NULL;
	unsigned char *cacheFrag = NULL;
	int prefixFragile;
	optimCtx ctx;
	optimScore best;
	int *at = NULL, *blockLen = NULL;
	float *blockDelta = NULL;
	optimScore *score = NULL;
	int jumpModes[5], jumpCount = 0;
	unsigned rng = cfg->seed ? cfg->seed : 1u;
	double t0 = optimNowMs();
	long long tries = 0, accepted = 0;
	int rounds = 0, batch = cfg->batch > 0 ? cfg->batch : 16;
	parPool *pool;

	memset( &prefix, 0, sizeof( prefix ) );
	memset( &out, 0, sizeof( out ) );
	if ( !optimLoadHops( hopsPath, ruler, sizeof( ruler ), &look, &tickCap, &walkHop,
		&prefixTicks, &genes, &n, suffixPlan, sizeof( suffixPlan ), &suffixCmd ) ) {
		fprintf( stderr, "optim: cannot read the hop list %s\n", hopsPath );
		return -1;
	}
	stitchNavFieldOff = 1;
	refCount = stitchLoadLine( ruler, w, &refs );
	stitchNavFieldOff = 0;
	if ( refCount <= 0 ) {
		fprintf( stderr, "optim: cannot load ruler %s\n", ruler );
		free( genes );
		return -1;
	}
	/* the check above and the checked allocators make refs/arc valid and
	 * refCount a positive index for every hop roll below. */
	__builtin_assume( refCount > 0 );
	__builtin_assume( refs != NULL );
	arc = stitchBuildArc( refs, refCount );
	__builtin_assume( arc != NULL );
	hopPrepare( w );

	/* the root: the plan's own first prefix-ticks moves, as the lattice
	 * rolled them */
	pl = planParse( planPath );
	simInitPlayer( w, &root );
	simSnapFragile = 0;
	for ( i = 0, t = 0; i < pl.count && t < prefixTicks; i++ ) {
		int k;
		for ( k = 0; k < pl.rows[i].ticks && t < prefixTicks; k++, t++ ) {
			simCmd cmd;
			planRowCmd( &pl.rows[i], k, &cmd );
			simStep( w, &root, &cmd );
			planPushW( &prefix, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, cmd.pitch, cmd.attack, cmd.weapon );
		}
	}
	planFree( &pl );
	prefixFragile = simSnapFragile;
	if ( t < prefixTicks ) {
		fprintf( stderr, "optim: the plan has %d ticks, the hop list needs a %d-tick prefix\n", t, prefixTicks );
		goto done;
	}

	jumpModes[jumpCount++] = HOP_JUMP_AUTO;
	jumpModes[jumpCount++] = HOP_JUMP_FORCE;
	jumpModes[jumpCount++] = HOP_JUMP_RIDE;
	if ( cfg->skim ) jumpModes[jumpCount++] = HOP_JUMP_SKIM;
	if ( walkHop > 0 ) jumpModes[jumpCount++] = HOP_JUMP_WALK;

	cache = malloc( ( size_t )( n + OPTIM_EXTRA_HOPS + 1 ) * sizeof( *cache ) );
	cacheFrag = calloc( ( size_t )( n + OPTIM_EXTRA_HOPS + 1 ), 1 );
	if ( prefixFragile )
		printf( "optim: the fixed prefix touches a .5 rounding tie; the engine may diverge there\n" );
	memset( &ctx, 0, sizeof( ctx ) );
	ctx.w = w;
	ctx.cfg = cfg;
	ctx.refs = refs;
	ctx.arc = arc;
	ctx.refCount = refCount;
	ctx.look = look;
	ctx.tickCap = tickCap;
	ctx.walkHop = walkHop;
	ctx.genes = genes;
	ctx.n = n;
	if ( suffixPlan[0] ) {
		suffixCount = archiveLoadSuffix( suffixPlan, suffixCmd, &suffix );
		ctx.suffix = suffix;
		ctx.suffixCount = suffixCount;
		printf( "optim: the plan ends on %s from command %d (%d commands)\n", suffixPlan, suffixCmd, suffixCount );
	}
	ctx.cache = cache;
	ctx.cacheFrag = cacheFrag;
	ctx.teleportsAtRoot = root.teleportCount;
	ctx.teleportIndex = -1;
	cache[0] = root;
	best = optimRoll( &ctx, 0, NULL, 1, 0.0f, 0, cache, cacheFrag, NULL );
	if ( cfg->toTeleport && best.ok ) {
		ctx.teleportIndex = best.tele;
		printf( "optim: the seed's teleport is %d\n", best.tele );
	}
	if ( !best.ok ) {
		fprintf( stderr, "optim: the seed does not reach its %s alive with %d health\n",
			cfg->hasGoal ? "goal" : "finish", cfg->minHealth );
		goto done;
	}
	/* the run ends at gene best.used: repeats of the last gene become
	 * genes of their own so they can be mutated */
	if ( best.used > n ) {
		genes = realloc( genes, ( size_t )best.used * sizeof( *genes ) );
		for ( i = n; i < best.used; i++ ) genes[i] = genes[n - 1];
	}
	/* a progress run keeps the hops past atTick for a later time run */
	if ( cfg->atTick <= 0 || best.used > n ) n = best.used;
	ctx.genes = genes;
	ctx.n = n;
	if ( cfg->atTick > 0 )
		printf( "optim: seed arc %.1f at move %d, %d hops, speed %.0f, health %d\n",
			(double)(-best.val), best.t, n, (double)(best.spd), best.health );
	else
		printf( "optim: seed %d ms, %d hops, speed %.0f, health %d%s\n", best.t, n, (double)(best.spd), best.health,
			best.fragile ? ", fragile" : "" );

	at = malloc( ( size_t )batch * sizeof( *at ) );
	mut = malloc( ( size_t )batch * sizeof( *mut ) );
	score = malloc( ( size_t )batch * sizeof( *score ) );
	blockLen = malloc( ( size_t )batch * sizeof( *blockLen ) );
	blockDelta = malloc( ( size_t )batch * sizeof( *blockDelta ) );
	pool = parShared();
	while ( optimNowMs() - t0 < cfg->seconds * 1000.0 && ( cfg->maxRounds <= 0 || rounds < cfg->maxRounds ) ) {
		int lo = cfg->fromHop > 0 ? cfg->fromHop : 0;
		int hi = cfg->toHop > 0 && cfg->toHop < n ? cfg->toHop : n;
		int pick = -1;
		/* a progress run caches states only for the hops rolled before
		 * atTick: a later hop would re-roll from an unset cache entry
		 * (seen: steps and arc -349807008 accepted as the best) */
		if ( cfg->atTick > 0 && hi > best.used ) hi = best.used;
		if ( lo >= hi ) break;
		for ( i = 0; i < batch; i++ ) {
			int k = lo + ( int )( optimRand( &rng ) % ( unsigned )( hi - lo ) );
			optimGene g = genes[k];
			if ( optimUniform( &rng, 0.0f, 1.0f ) < 0.05f ) g.off = optimUniform( &rng, -60.0f, 60.0f );
			else g.off += optimUniform( &rng, -1.0f, 1.0f );
			if ( g.off > 90.0f ) g.off = 90.0f;
			if ( g.off < -90.0f ) g.off = -90.0f;
			if ( optimUniform( &rng, 0.0f, 1.0f ) < 0.05f ) {
				/* one of the other two sides of -1 (right), 0 (the
				 * controller's choice) and 1 (left) */
				int opts[3], m = 0, s;
				for ( s = -1; s <= 1; s++ ) if ( s != g.side ) opts[m++] = s;
				g.side = opts[optimRand( &rng ) % ( unsigned )m];
			}
			if ( optimUniform( &rng, 0.0f, 1.0f ) < 0.05f )
				g.jump = jumpModes[optimRand( &rng ) % ( unsigned )jumpCount];
			at[i] = k;
			mut[i] = g;
			blockLen[i] = 1;
			blockDelta[i] = 0.0f;
			/* block move: a corner needs several hops to turn together,
			 * which one-hop moves never find (the 55 ramp on kragle) */
			if ( optimUniform( &rng, 0.0f, 1.0f ) < 0.2f ) {
				blockLen[i] = 2 + ( int )( optimRand( &rng ) % 4u );
				if ( k + blockLen[i] > hi ) blockLen[i] = hi - k;
				blockDelta[i] = optimUniform( &rng, -4.0f, 4.0f );
				mut[i] = genes[k];
				mut[i].off += blockDelta[i];
			}
		}
		ctx.at = at;
		ctx.mut = mut;
		ctx.blockLen = blockLen;
		ctx.blockDelta = blockDelta;
		ctx.score = score;
		ctx.limitSteps = best.steps;
		{
			PROF_ZONE( zone, "optim round" );
			parRanges( pool, batch, optimRange, &ctx );
			PROF_END( zone );
		}
		tries += batch;
		rounds++;
		for ( i = 0; i < batch; i++ )
			if ( optimBetter( &score[i], pick < 0 ? &best : &score[pick] ) ) pick = i;
		if ( pick >= 0 ) {
			int k = at[pick];
			optimScore sc;
			genes[k] = mut[pick];
			for ( i = 1; i < blockLen[pick] && k + i < n; i++ ) genes[k + i].off += blockDelta[pick];
			sc = optimRoll( &ctx, k, NULL, 1, 0.0f, 0, cache, cacheFrag, NULL );
			if ( !sc.ok || sc.t != score[pick].t || fabsf( sc.val - score[pick].val ) > 0.0f ) {
				fprintf( stderr, "optim: re-roll of hop %d differs (%d vs %d)\n", k, sc.t, score[pick].t );
				goto done;
			}
			if ( sc.used > n ) {
				genes = realloc( genes, ( size_t )sc.used * sizeof( *genes ) );
				for ( i = n; i < sc.used; i++ ) genes[i] = genes[n - 1];
				/* The cache rebuild below reads genes through ctx too. */
				ctx.genes = genes;
				cache = realloc( cache, ( size_t )( sc.used + OPTIM_EXTRA_HOPS + 1 ) * sizeof( *cache ) );
				cacheFrag = realloc( cacheFrag, ( size_t )( sc.used + OPTIM_EXTRA_HOPS + 1 ) );
				ctx.cache = cache;
				ctx.cacheFrag = cacheFrag;
				/* the new cache entries past n come from this same roll */
				sc = optimRoll( &ctx, k, NULL, 1, 0.0f, 0, cache, cacheFrag, NULL );
			}
			if ( cfg->atTick <= 0 || sc.used > n ) n = sc.used;
			ctx.genes = genes;
			ctx.n = n;
			accepted++;
			if ( cfg->atTick > 0 && sc.val < best.val - 1.0f )
				printf( "optim: %.1f s, round %d, hop %d: arc %.1f (speed %.0f, health %d)\n",
					( optimNowMs() - t0 ) / 1000.0, rounds, k, (double)(-sc.val), (double)(sc.spd), sc.health );
			else if ( cfg->atTick <= 0 && sc.t < best.t )
				printf( "optim: %.1f s, round %d, hop %d: %d ms (speed %.0f, health %d%s)\n",
					( optimNowMs() - t0 ) / 1000.0, rounds, k, sc.t, (double)(sc.spd), sc.health,
					sc.fragile ? ", fragile" : "" );
			best = sc;
			PROF_PLOT( "optim best", best.val );
			fflush( stdout );
		}
	}
	printf( "optim: %d rounds, %lld tries, %lld accepted, %.1f s, best %d %s, %d hops%s\n",
		rounds, tries, accepted, ( optimNowMs() - t0 ) / 1000.0,
		cfg->atTick > 0 ? ( int )( -best.val ) : best.t, cfg->atTick > 0 ? "arc" : "ms", n,
		best.fragile ? ", touches a .5 tie" : "" );

	for ( i = 0; i < prefix.count; i++ ) {
		const planRow *r = &prefix.rows[i];
		planPushW( &out, r->ticks, ( int )r->f0, ( int )r->r0, ( int )r->u0, r->yaw0, r->pitch0, ( int )r->a0, ( int )r->w0 );
	}
	{
		optimScore fin = optimRoll( &ctx, 0, NULL, 1, 0.0f, 0, NULL, NULL, &out );
		if ( !fin.ok || fin.t != best.t || fabsf( fin.val - best.val ) > 0.0f ) {
			fprintf( stderr, "optim: the final replay differs (%d vs %d ms)\n", fin.t, best.t );
			goto done;
		}
	}
	planWriteExact( &out, outPath );
	{
		char hp[4096];
		snprintf( hp, sizeof( hp ), "%s.hops", outPath );
		optimWriteHops( hp, ruler, look, tickCap, walkHop, prefixTicks, genes, n, suffixPlan, suffixCmd );
	}
	printf( "wrote %s (%d rows)\n", outPath, out.count );
	rc = best.t;

done:
	free( suffix );
	free( at );
	free( mut );
	free( score );
	free( blockLen );
	free( blockDelta );
	free( cache );
	free( cacheFrag );
	free( genes );
	free( refs );
	free( arc );
	planFree( &prefix );
	planFree( &out );
	return rc;
}
