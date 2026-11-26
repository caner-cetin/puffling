/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "tbeam.h"
#include "search.h"
#include "cpmact.h"
#include "nav.h"
#include "simstate.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <pthread.h>
#include <sys/stat.h>

#define TB_MAX_ACTIONS 64
#define TB_MAX_THREADS 32

typedef struct {
	int parent;
	float yaw;
	int8_t forward, right, up;
} tbLink;

typedef struct {
	simPlayer state;
	double value;
	uint64_t key;
	int parent;
	tbLink link;
	float s;
} tbKid;

typedef struct {
	const tbeamCfg *cfg;
	const simPlayer *cur;
	int from, to, tid;
	tbKid *kids;
	int count;
} tbJob;

/* The CPM action set below covers the strafe offsets from the gain-optimal
 * yaw. */

static double tbValue( const tbeamCfg *cfg, const simPlayer *p, float *sOut ) {
	const playerState_t *ps = &p->ps;
	float cross, s, d = -1.0f, c;
	double v, k = (double)(cfg->k), rem, timer;
	int seg = 0;
	s = stitchProjectLine( cfg->refs, cfg->arc, cfg->refCount, &seg, ps->origin, &cross );
	*sOut = s;
	if ( p->dead ) return 1e18;
	if ( cfg->nav ) {
		c = navCostToGo( ( const navGraph * )cfg->nav, p->started ? 1 : 0, ps->origin );
		if ( c >= 0.0f ) d = p->started ? c : c + cfg->leg1Start;
	}
	if ( d < 0.0f ) {
		/* off the field (mid-air above a gap, or no field): the ruler */
		d = cfg->arc[cfg->refCount - 1] - s;
		if ( !p->started ) d += cfg->leg1Start;
		if ( d < 0.0f ) d = 0.0f;
	}
	v = sqrt( ( double )ps->velocity[0] * (double)(ps->velocity[0]) + ( double )ps->velocity[1] * (double)(ps->velocity[1]) );
	timer = p->started ? ( p->steps - p->startStep ) * simStepMs / 1000.0 : 0.0;
	if ( cfg->aheadSeconds > 0.0f && v > 1.0 && ( p->started || cfg->windupPool > 0 ) ) {
		/* judge the state where its velocity takes it: fly the box
		 * straight for aheadSeconds, read the distance to go there, and
		 * at a wall keep only the speed the clip leaves. Distance to go
		 * from the current spot alone cannot tell a state aimed down
		 * the corridor from one aimed at its end wall */
		/* the box flies straight in a few sub-steps and slides along
		 * any wall the way PM_SlideMove does: inside the skim window
		 * (pm_time after a landing faster than 200 ups down) the wall
		 * blocks the box but the velocity survives, so a skim along a
		 * wall that ends in time comes out at full speed; after it, the
		 * wall takes the normal component */
		static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
		int n = cfg->aheadSteps > 0 ? cfg->aheadSteps : 6, i2;
		double dt = (double)(cfg->aheadSeconds / (float)(n)), elapsed = 0.0, dEnd = -1.0;
		double skim = ( ( ps->pm_flags & PMF_TIME_LAND ) && ps->pm_time > 0 ) ? ps->pm_time / 1000.0 : 0.0;
		double vx = (double)(ps->velocity[0]), vy = (double)(ps->velocity[1]);
		vec3_t pos;
		VectorCopy( ps->origin, pos );
		pos[2] += 2.0f;
		for ( i2 = 0; i2 < n; i2++ ) {
			trace_t tr;
			vec3_t b;
			VectorSet( b, (double)pos[0] + vx * dt, (double)pos[1] + vy * dt, pos[2] );
			simTraceBox( &tr, pos, b, mins, maxs, MASK_PLAYERSOLID );
			if ( tr.startsolid ) break;
			VectorCopy( tr.endpos, pos );
			if ( tr.fraction < 1.0f && fabsf( tr.plane.normal[2] ) < 0.7f ) {
				double mx = vx * dt * ( 1.0 - (double)(tr.fraction) ), my = vy * dt * ( 1.0 - (double)(tr.fraction) );
				double mn = mx * (double)(tr.plane.normal[0]) + my * (double)(tr.plane.normal[1]);
				trace_t t2;
				vec3_t c2;
				mx -= mn * (double)(tr.plane.normal[0]);
				my -= mn * (double)(tr.plane.normal[1]);
				VectorSet( c2, pos[0] + ( float )mx, pos[1] + ( float )my, pos[2] );
				simTraceBox( &t2, pos, c2, mins, maxs, MASK_PLAYERSOLID );
				if ( !t2.startsolid ) VectorCopy( t2.endpos, pos );
				if ( elapsed >= skim ) {
					double vn = vx * (double)(tr.plane.normal[0]) + vy * (double)(tr.plane.normal[1]);
					if ( vn < 0.0 ) {
						vx -= vn * (double)(tr.plane.normal[0]);
						vy -= vn * (double)(tr.plane.normal[1]);
					}
				}
			}
			elapsed += dt;
		}
		if ( cfg->nav ) {
			float e[3] = { pos[0], pos[1], pos[2] - 2.0f };
			c = navCostToGo( ( const navGraph * )cfg->nav, 1, e );
			if ( c >= 0.0f ) dEnd = (double)(c);
		}
		if ( dEnd < 0.0 ) dEnd = (double)(d) - (double)(cfg->aheadSeconds) * v;
		if ( dEnd < 0.0 ) dEnd = 0.0;
		v = sqrt( vx * vx + vy * vy );
		if ( cfg->aimUnits > 0.0f && v > 1.0 ) {
			/* the ruler bends before the distance field does: a state
			 * whose velocity points away from the ruler point aimUnits
			 * ahead has that turn still to pay for */
			refPoint aim;
			float sa;
			int sg = 0;
			float ce[3] = { pos[0], pos[1], pos[2] };
			sa = stitchProjectLine( cfg->refs, cfg->arc, cfg->refCount, &sg, ce, &cross );
			stitchPointAt( cfg->refs, cfg->arc, cfg->refCount, sa + cfg->aimUnits, &aim );
			{
				double ax = (double)(aim.x - pos[0]), ay = (double)(aim.y - pos[1]), al = sqrt( ax * ax + ay * ay );
				if ( al > 1.0 ) {
					/* small angles cost nothing: strafing at this speed
					 * swings the velocity a few degrees, and charging for
					 * that made the beam coast down Stone Halls' last hall
					 * at a constant 1296 ups */
					double cs = ( vx * ax + vy * ay ) / ( v * al );
					double th = acos( fmax( -1.0, fmin( 1.0, cs ) ) ) - (double)(cfg->aimDeadzone) * M_PI / 180.0;
					cs = th > 0.0 ? cos( th ) : 1.0;
					if ( cs < 0.0 ) cs = 0.0;
					v *= ( 1.0 - (double)(cfg->aimWeight) ) + (double)(cfg->aimWeight) * cs;
				}
			}
		}
		if ( v < 320.0 ) v = 320.0;
		rem = ( pow( 1.5 * k * dEnd + v * v * v, 2.0 / 3.0 ) - v * v ) / k;
		return timer + (double)(cfg->aheadSeconds) + rem;
	}
	if ( cfg->lookSeconds > 0.0f && v > 1.0 ) {
		/* a wall ahead costs its normal component when the box meets
		 * it: sweep the box along the velocity and price the state at
		 * the speed the clip leaves. Without this the whole beam flies
		 * at the same wall together (Stone Halls: 643 ups into the
		 * west hall's far wall at tick 250) */
		static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
		vec3_t a, b;
		trace_t tr;
		VectorCopy( ps->origin, a );
		a[2] += 2.0f;
		VectorSet( b, a[0] + ps->velocity[0] * cfg->lookSeconds, a[1] + ps->velocity[1] * cfg->lookSeconds, a[2] );
		simTraceBox( &tr, a, b, mins, maxs, MASK_PLAYERSOLID );
		if ( !tr.startsolid && tr.fraction < 1.0f && fabsf( tr.plane.normal[2] ) < 0.7f ) {
			/* until the hit the runner can still turn away: air
			 * control turns about 320 / v radians a second, so the
			 * approach angle shrinks by that much before the clip
			 * takes the normal component. A far wall costs little, a
			 * near head-on one costs everything */
			double vn = (double)(-( ps->velocity[0] * tr.plane.normal[0] + ps->velocity[1] * tr.plane.normal[1] ));
			double nl = sqrt( ( double )tr.plane.normal[0] * (double)(tr.plane.normal[0])
				+ ( double )tr.plane.normal[1] * (double)(tr.plane.normal[1]) );
			double beta = asin( fmin( fmax( vn / ( v * ( nl > 1e-3 ? nl : 1.0 ) ), 0.0 ), 1.0 ) );
			double phi = (double)(cfg->turnAccel * tr.fraction * cfg->lookSeconds) / v;
			beta = beta > phi ? beta - phi : 0.0;
			v = v * cos( beta );
		}
	}
	if ( v < 320.0 ) v = 320.0;
	rem = ( pow( 1.5 * k * (double)(d) + v * v * v, 2.0 / 3.0 ) - v * v ) / k;
	return timer + rem;
}

static uint64_t tbKey( const simPlayer *p ) {
	const playerState_t *ps = &p->ps;
	float spd = sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] );
	float hd = atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f / ( float )M_PI + 360.0f;
	uint64_t k = 0;
	k = k * 4099u + ( uint64_t )( int64_t )(float)(floorf( ps->origin[0] / 12.0f ));
	k = k * 4099u + ( uint64_t )( int64_t )(float)(floorf( ps->origin[1] / 12.0f ));
	k = k * 1031u + ( uint64_t )( int64_t )(float)(floorf( ps->origin[2] / 24.0f ));
	k = k * 521u + ( uint64_t )( spd / 6.0f );
	k = k * 257u + ( uint64_t )( hd / 2.0f );
	k = k * 3u + ( uint64_t )( simGrounded( ps ) ? 1 : 0 );
	k = k * 3u + ( uint64_t )( ( ps->pm_flags & PMF_JUMP_HELD ) ? 1 : 0 );
	k = k * 2u + ( uint64_t )( simJumpActive( ps ) ? 1 : 0 );
	k = k * 4u + ( uint64_t )( p->waterlevel & 3 );
	k = k * 2u + ( uint64_t )( ( ps->pm_flags & PMF_TIME_WATERJUMP ) ? 1 : 0 );
	return k;
}

static int tbActions( const tbeamCfg *cfg, const simPlayer *p, tbLink *out ) {
	const playerState_t *ps = &p->ps;
	float spd = sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] );
	float vhd = spd > 1.0f ? atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f / ( float )M_PI
		: ps->viewangles[YAW];
	int grounded = simGrounded( ps ), n = 0, side, ride;
	int up;
	if ( grounded ) up = ( ps->pm_flags & PMF_JUMP_HELD ) ? 0 : 127;
	else {
		/* PM_CmdScale counts upmove: holding jump with W and a strafe
		 * cuts wishspeed from 320 to 261, so press only at the end of
		 * the fall. One tick can miss a slope landing, and a landing
		 * with the key not held costs a ground-friction tick before the
		 * repress (measured on Stone Halls' last hall: 1289 to 1052). */
		int press = cfg->pressTicks > 0 ? cfg->pressTicks : 1;
		up = ps->velocity[2] < 0.0f && searchLandingNear( cfg->w, ps, press ) ? 127 : 0;
	}
	/* a jump is decided on the landing tick: also try staying down
	 * (slope rides, ground strafes) */
	ride = up != 0;
	/* CPM's turning/thrusting air move is the pure side strafe
	 * (wishspeed 30 at 70 accel); the diagonal keeps accel 1 at
	 * wishspeed ps.speed and is the straight-line gainer. The
	 * forward-only move is the air-control turn. */
	static const float cpmOffsets[] = { 0.0f, 4.0f, 10.0f, 20.0f, 35.0f, 55.0f };
	static const float diagOffsets[] = { -4.0f, 0.0f, 4.0f };
	static const float cpmTurnOffsets[] = { -10.0f, 0.0f, 10.0f };
	int k;
	for ( side = -1; side <= 1; side += 2 ) {
		float base = searchAnalyticYaw( ps, side, vhd );
		for ( k = 0; k < ( int )( sizeof( cpmOffsets ) / sizeof( cpmOffsets[0] ) ); k++ ) {
			out[n].forward = 0;
			out[n].right = ( int8_t )( -side * 127 );
			out[n].yaw = base + (float)(side) * cpmOffsets[k];
			out[n].up = ( int8_t ) up;
			n++;
			if ( ride ) {
				out[n] = out[n - 1];
				out[n].up = 0;
				n++;
			}
		}
	}
	for ( side = -1; side <= 1; side += 2 ) {
		float base = cpmActDiagonalYaw( ps, side, up != 0, vhd );
		for ( k = 0; k < ( int )( sizeof( diagOffsets ) / sizeof( diagOffsets[0] ) ); k++ ) {
			out[n].forward = 127;
			out[n].right = ( int8_t )( -side * 127 );
			out[n].yaw = base + (float)(side) * diagOffsets[k];
			out[n].up = ( int8_t ) up;
			n++;
			if ( ride ) {
				out[n] = out[n - 1];
				out[n].up = 0;
				n++;
			}
		}
	}
	if ( !grounded && spd > 320.0f ) {
		for ( side = -1; side <= 1; side += 2 ) {
			out[n].forward = 0;
			out[n].right = ( int8_t )( -side * 127 );
			out[n].yaw = searchSnapYaw( ps, side, vhd );
			out[n].up = ( int8_t ) up;
			n++;
			if ( ride ) {
				out[n] = out[n - 1];
				out[n].up = 0;
				n++;
			}
		}
		/* the diagonal's snapping zone is its own: the push is 3.3
		 * ups with haste, not 16.8 */
		for ( side = -1; side <= 1; side += 2 ) {
			out[n].forward = 127;
			out[n].right = ( int8_t )( -side * 127 );
			out[n].yaw = searchSnapYawPattern( ps, side, vhd, SEARCH_PATTERN_CPM_DIAG, NULL );
			out[n].up = ( int8_t ) up;
			n++;
			if ( ride ) {
				out[n] = out[n - 1];
				out[n].up = 0;
				n++;
			}
		}
	}
	for ( k = 0; k < ( int )( sizeof( cpmTurnOffsets ) / sizeof( cpmTurnOffsets[0] ) ); k++ ) {
		out[n].forward = 127;
		out[n].right = 0;
		out[n].yaw = vhd + cpmTurnOffsets[k];
		out[n].up = ( int8_t ) up;
		n++;
		if ( ride ) {
			out[n] = out[n - 1];
			out[n].up = 0;
			n++;
		}
	}
	return n;
}

static void *tbWorker( void *arg ) {
	tbJob *job = ( tbJob * )arg;
	int i, a;
	extern _Thread_local int cmStamp;
	if ( job->tid > 0 ) cmStamp = ( int )( ( job->tid + 1 ) << 28 );
	job->count = 0;
	for ( i = job->from; i < job->to; i++ ) {
		tbLink acts[TB_MAX_ACTIONS];
		int n = tbActions( job->cfg, &job->cur[i], acts );
		for ( a = 0; a < n; a++ ) {
			tbKid *kid = &job->kids[job->count++];
			simCmd cmd;
			memset( &cmd, 0, sizeof( cmd ) );
			cmd.forward = acts[a].forward;
			cmd.right = acts[a].right;
			cmd.up = acts[a].up;
			cmd.yaw = acts[a].yaw;
			kid->state = job->cur[i];
			simSnapFragile = 0;
			simStep( job->cfg->w, &kid->state, &cmd );
			if ( simSnapFragile ) kid->state.dead = qtrue;
			kid->parent = i;
			kid->link = acts[a];
			kid->link.parent = i;
			kid->value = tbValue( job->cfg, &kid->state, &kid->s );
			kid->key = tbKey( &kid->state );
		}
	}
	return NULL;
}

static const tbKid *tbSortBase;
static int tbCmp( const void *a, const void *b ) {
	int ia = *( const int * )a, ib = *( const int * )b;
	double va = tbSortBase[ia].value, vb = tbSortBase[ib].value;
	if ( va < vb ) return -1;
	if ( va > vb ) return 1;
	return ia - ib;
}

typedef struct {
	simPlayer state;
	double value;
	uint64_t key;
	int layer;                /* windup layer the crossing kid belongs to */
	tbLink link;
} tbSeed;

static int tbSeedCmp( const void *a, const void *b ) {
	const tbSeed *x = ( const tbSeed * )a, *y = ( const tbSeed * )b;
	if ( x->value < y->value ) return -1;
	if ( x->value > y->value ) return 1;
	if ( x->layer != y->layer ) return x->layer - y->layer;
	return x->link.parent - y->link.parent;
}

/* keeps the best `keep` distinct seeds, in value order */
static int tbSeedPrune( tbSeed *pool, int n, int keep ) {
	int i, kept = 0;
	qsort( pool, (unsigned long)(n), sizeof( tbSeed ), tbSeedCmp );
	for ( i = 0; i < n && kept < keep; i++ ) {
		int j, dup = 0;
		for ( j = kept - 1; j >= 0 && j >= kept - 64; j-- )
			if ( pool[j].key == pool[i].key ) { dup = 1; break; }
		if ( dup ) continue;
		if ( kept != i ) pool[kept] = pool[i];
		kept++;
	}
	return kept;
}

/* write the input plan that leads to links[layer][idx], with the beam's
 * own prefix in front: the suffix search can then start from this state */
static void tbDump( const plan *prefix, tbLink **links, int layer, int idx, const char *path ) {
	plan d;
	tbLink *chain;
	int k;
	chain = malloc( sizeof( tbLink ) * ( size_t )layer );
	chain[layer - 1] = links[layer][idx];
	for ( k = layer - 1; k >= 1; k-- ) chain[k - 1] = links[k][chain[k].parent];
	memset( &d, 0, sizeof( d ) );
	d.cap = prefix->count + layer;
	d.rows = malloc( sizeof( planRow ) * ( size_t )d.cap );
	memcpy( d.rows, prefix->rows, sizeof( planRow ) * ( size_t )prefix->count );
	d.count = prefix->count;
	d.hasSpawnOverride = prefix->hasSpawnOverride;
	VectorCopy( prefix->spawnOrigin, d.spawnOrigin );
	d.spawnYaw = prefix->spawnYaw;
	VectorCopy( prefix->spawnVelocity, d.spawnVelocity );
	d.spawnHaste = prefix->spawnHaste;
	d.spawnJumpTime = prefix->spawnJumpTime;
	d.spawnFlags = prefix->spawnFlags;
	d.spawnPmTime = prefix->spawnPmTime;
	d.spawnGround = prefix->spawnGround;
	d.spawnStarted = prefix->spawnStarted;
	d.spawnStartStep = prefix->spawnStartStep;
	d.spawnSteps = prefix->spawnSteps;
	for ( k = 0; k < layer; k++ )
		planPush( &d, 1, chain[k].forward, chain[k].right, chain[k].up, chain[k].yaw, 0.0f, 0 );
	planWrite( &d, path );
	planFree( &d );
	free( chain );
}

/* the frontier state a dumped plan ends on, in the form `stitch
 * --from-state` and `puffling follow --from-state` read: a suffix chase
 * starts exactly there, with the jump window, ground flag and timer
 * start the beam had. */
static void tbWriteState( const simPlayer *p, const char *path ) {
	simStateWrite( p, path );
}

int tbeamRun( const tbeamCfg *cfg, const simPlayer *start, plan *out, simPlayer *end ) {
	int width = cfg->width > 0 ? cfg->width : 1024;
	int threads = cfg->threads > 0 && cfg->threads <= TB_MAX_THREADS ? cfg->threads : 8;
	int maxKids = width * TB_MAX_ACTIONS;
	simPlayer *cur = malloc( sizeof( simPlayer ) * (unsigned long)(width) );
	simPlayer *next = malloc( sizeof( simPlayer ) * (unsigned long)(width) );
	tbKid *kids = malloc( sizeof( tbKid ) * (unsigned long)(maxKids) );
	int *order = malloc( sizeof( int ) * (unsigned long)(maxKids) );
	uint64_t *seen = NULL;
	int seenCap = 1;
	tbLink **links = calloc( ( size_t )cfg->maxTicks + 2, sizeof( tbLink * ) );
	int curCount = 1, t, rc = -1;
	/* the best terminal: its layer, its own link, its state */
	int termLayer = -1;
	tbLink termLink;
	simPlayer termState;
	double termValue = 1e18;
	int termRun = -1;
	tbJob jobs[TB_MAX_THREADS];
	/* the windup pool: its own links, and each timed root's seed */
	tbLink **wLinks = NULL;
	tbSeed *pool = NULL;
	int poolCount = 0, wLayers = 0, dumped = 0;

	while ( seenCap < width * 4 ) seenCap <<= 1;
	seen = malloc( sizeof( uint64_t ) * (unsigned long)(seenCap) );
	if ( !cur || !next || !kids || !order || !seen || !links ) {
		fprintf( stderr, "tbeam: out of memory\n" );
		exit( 1 );
	}
	memset( &termLink, 0, sizeof( termLink ) );
	memset( &termState, 0, sizeof( termState ) );
	cur[0] = *start;
	if ( cfg->windupPool > 0 && !start->started ) {
		/* The timer starts at the line, so a windup tick costs nothing,
		 * but the timed beam ranks a layer by ticks since the spawn:
		 * the windup that crosses first wins, slow or not (Stone Halls:
		 * 408 ups, grounded, against the record's 511 in the air). Here
		 * the pre-start layers are ranked by the estimate alone, every
		 * crossing is pooled with its own timer, and the timed beam
		 * starts from the best of them at once */
		int poolCap = width * 8;
		pool = malloc( sizeof( tbSeed ) * ( size_t )poolCap );
		wLinks = calloc( ( size_t )cfg->windupPool + 2, sizeof( tbLink * ) );
		if ( !pool || !wLinks ) {
			fprintf( stderr, "tbeam: out of memory\n" );
			exit( 1 );
		}
		for ( t = 0; t < cfg->windupPool && curCount > 0; t++ ) {
			int nThreads = threads < curCount ? threads : curCount;
			int chunk = ( curCount + nThreads - 1 ) / nThreads, j, kc = 0, kept = 0, i;
			pthread_t tid[TB_MAX_THREADS];
			int started[TB_MAX_THREADS];
			memset( started, 0, sizeof( started ) );
			for ( j = 0; j < nThreads; j++ ) {
				jobs[j].cfg = cfg;
				jobs[j].cur = cur;
				jobs[j].from = j * chunk;
				jobs[j].to = jobs[j].from + chunk < curCount ? jobs[j].from + chunk : curCount;
				jobs[j].tid = j;
				jobs[j].kids = kids + ( size_t )jobs[j].from * TB_MAX_ACTIONS;
				jobs[j].count = 0;
				if ( jobs[j].from >= jobs[j].to ) continue;
				if ( j == 0 ) continue;
				started[j] = pthread_create( &tid[j], NULL, tbWorker, &jobs[j] ) == 0;
				if ( !started[j] ) tbWorker( &jobs[j] );
			}
			if ( jobs[0].from < jobs[0].to ) tbWorker( &jobs[0] );
			for ( j = 1; j < nThreads; j++ ) if ( started[j] ) pthread_join( tid[j], NULL );
			for ( j = 0; j < nThreads; j++ ) {
				int k;
				if ( jobs[j].from >= jobs[j].to ) continue;
				for ( k = 0; k < jobs[j].count; k++ ) {
					tbKid *kid = &jobs[j].kids[k];
					if ( kid->state.dead || kid->state.finished ) continue;
					if ( kid->state.started ) {
						/* the estimate floors speed at 320, so a crossing
						 * slower than that looks as good as one at 320 */
						const float *vel = kid->state.ps.velocity;
						tbSeed *sd;
						if ( vel[0] * vel[0] + vel[1] * vel[1] < 320.0f * 320.0f ) continue;
						/* a grounded crossing can jump on the line; an
						 * airborne one must land first */
						if ( cfg->windupGrounded && !simGrounded( &kid->state.ps ) ) continue;
						if ( kid->state.ps.origin[0] < cfg->windupXMin
							|| kid->state.ps.origin[0] > cfg->windupXMax ) continue;
						if ( poolCount == poolCap ) poolCount = tbSeedPrune( pool, poolCount, width );
						sd = &pool[poolCount++];
						sd->state = kid->state;
						sd->value = kid->value;
						sd->key = kid->key;
						sd->layer = t + 1;
						sd->link = kid->link;
						continue;
					}
					order[kc++] = ( int )( kid - kids );
				}
			}
			tbSortBase = kids;
			qsort( order, (unsigned long)(kc), sizeof( int ), tbCmp );
			memset( seen, 0, sizeof( uint64_t ) * ( size_t )seenCap );
			wLinks[t + 1] = malloc( sizeof( tbLink ) * (unsigned long)(width) );
			for ( i = 0; i < kc && kept < width; i++ ) {
				tbKid *kid = &kids[order[i]];
				uint64_t key = kid->key | 1u;
				uint32_t h = ( uint32_t )( ( key * 0x9E3779B97F4A7C15ull ) >> 32 ) & ( (unsigned int)(seenCap - 1) );
				int dup = 0;
				while ( seen[h] ) {
					if ( seen[h] == key ) { dup = 1; break; }
					h = ( h + 1 ) & ( (unsigned int)(seenCap - 1) );
				}
				if ( dup ) continue;
				seen[h] = key;
				next[kept] = kid->state;
				wLinks[t + 1][kept] = kid->link;
				kept++;
			}
			{
				simPlayer *tmp = cur;
				cur = next;
				next = tmp;
				curCount = kept;
			}
		}
		wLayers = t;
		poolCount = tbSeedPrune( pool, poolCount, width );
		if ( poolCount == 0 ) {
			printf( "tbeam: no windup crossed the line in %d ticks\n", wLayers );
			goto done;
		}
		for ( t = 0; t < poolCount; t++ ) cur[t] = pool[t].state;
		curCount = poolCount;
		for ( t = 0; t < poolCount && t < 8; t++ ) {
			const playerState_t *ps = &pool[t].state.ps;
			printf( "tbeam: pooled %d crossings over %d windup ticks; seed %d at tick %d, %.0f %.0f z %.0f vz %.0f grounded %d, speed %.0f, heading %.0f, estimate %.3f s\n",
				poolCount, wLayers, t, pool[t].layer, (double)(ps->origin[0]), (double)(ps->origin[1]),
				(double)(ps->origin[2]), (double)(ps->velocity[2]), simGrounded( ps ),
				(double)(sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] )),
				(double)(atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f / ( float )M_PI), pool[t].value );
		}
		fflush( stdout );
	}

	for ( t = 0; t < cfg->maxTicks && curCount > 0; t++ ) {
		int nThreads = threads < curCount ? threads : curCount;
		int chunk = ( curCount + nThreads - 1 ) / nThreads, j, kc = 0, kept = 0, i;
		pthread_t tid[TB_MAX_THREADS];
		int started[TB_MAX_THREADS];
		double bestLive = 1e18;
		memset( started, 0, sizeof( started ) );
		for ( j = 0; j < nThreads; j++ ) {
			jobs[j].cfg = cfg;
			jobs[j].cur = cur;
			jobs[j].from = j * chunk;
			jobs[j].to = jobs[j].from + chunk < curCount ? jobs[j].from + chunk : curCount;
			jobs[j].tid = j;
			jobs[j].kids = kids + ( size_t )jobs[j].from * TB_MAX_ACTIONS;
			jobs[j].count = 0;
			if ( jobs[j].from >= jobs[j].to ) continue;
			if ( j == 0 ) continue;
			started[j] = pthread_create( &tid[j], NULL, tbWorker, &jobs[j] ) == 0;
			if ( !started[j] ) tbWorker( &jobs[j] );
		}
		if ( jobs[0].from < jobs[0].to ) tbWorker( &jobs[0] );
		for ( j = 1; j < nThreads; j++ ) if ( started[j] ) pthread_join( tid[j], NULL );

		/* deterministic merge: thread ranges in order; terminals leave */
		for ( j = 0; j < nThreads; j++ ) {
			int k;
			if ( jobs[j].from >= jobs[j].to ) continue;
			for ( k = 0; k < jobs[j].count; k++ ) {
				tbKid *kid = &jobs[j].kids[k];
				if ( kid->state.dead ) continue;
				if ( kid->state.finished ) {
					int run = simRunTimeMs( &kid->state );
					if ( run > 0 && ( termRun < 0 || run < termRun ) ) {
						termRun = run;
						termValue = run / 1000.0;
						termLayer = t + 1;
						termLink = kid->link;
						termState = kid->state;
					}
					continue;
				}
				if ( cfg->endArc > 0.0f && kid->state.started && kid->s >= cfg->endArc ) {
					double val = kid->value;
					if ( cfg->endSpeedBonus != 0.0f ) {
						const float *v2 = kid->state.ps.velocity;
						val -= (double)(cfg->endSpeedBonus) * sqrt( ( double )v2[0] * (double)(v2[0]) + ( double )v2[1] * (double)(v2[1]) );
					}
					if ( termRun < 0 && val < termValue ) {
						termValue = val;
						termLayer = t + 1;
						termLink = kid->link;
						termState = kid->state;
					}
					continue;
				}
				order[kc++] = ( int )( kid - kids );
			}
		}
		tbSortBase = kids;
		qsort( order, (unsigned long)(kc), sizeof( int ), tbCmp );
		memset( seen, 0, sizeof( uint64_t ) * ( size_t )seenCap );
		links[t + 1] = malloc( sizeof( tbLink ) * (unsigned long)(width) );
		for ( i = 0; i < kc && kept < width; i++ ) {
			tbKid *kid = &kids[order[i]];
			uint64_t key = kid->key | 1u;
			uint32_t h = ( uint32_t )( ( key * 0x9E3779B97F4A7C15ull ) >> 32 ) & ( (unsigned int)(seenCap - 1) );
			int dup = 0;
			while ( seen[h] ) {
				if ( seen[h] == key ) { dup = 1; break; }
				h = ( h + 1 ) & ( (unsigned int)(seenCap - 1) );
			}
			if ( dup ) continue;
			seen[h] = key;
			next[kept] = kid->state;
			links[t + 1][kept] = kid->link;
			if ( kid->value < bestLive ) bestLive = kid->value;
			kept++;
		}
		{
			simPlayer *tmp = cur;
			cur = next;
			next = tmp;
			curCount = kept;
		}
		if ( cfg->dumpArc > 0.0f && !dumped && kept > 0 ) {
			/* The dump is a suffix handover: the best state at or past the
			 * arc. The leader's own arc can sit short of it for the whole
			 * run (a corridor whose projected arc plateaus), which is why
			 * the old cur[0]-only test wrote nothing. Scan the kept set,
			 * keep the first state past the arc in value order, and dump
			 * it and the states after it. */
			int sg = 0, j2, bestIdx = -1;
			float cr, sa = 0.0f, maxArc = 0.0f, bestArc = 0.0f;
			for ( j2 = 0; j2 < kept; j2++ ) {
				int sg2 = 0;
				float cr2;
				float s2 = stitchProjectLine( cfg->refs, cfg->arc, cfg->refCount,
					&sg2, cur[j2].ps.origin, &cr2 );
				if ( s2 > maxArc ) maxArc = s2;
				if ( s2 >= cfg->dumpArc && bestIdx < 0 ) {
					bestIdx = j2;
					bestArc = s2;
				}
			}
			sa = stitchProjectLine( cfg->refs, cfg->arc, cfg->refCount, &sg, cur[0].ps.origin, &cr );
			if ( bestIdx >= 0 ) {
				int n = cfg->dumpCount < kept - bestIdx ? cfg->dumpCount : kept - bestIdx;
				char path[512];
				dumped = 1;
				for ( j2 = 0; j2 < n; j2++ ) {
					int idx = bestIdx + j2;
					snprintf( path, sizeof( path ), "%s/fr-%02d.tas", cfg->dumpDir, j2 );
					tbDump( out, links, t + 1, idx, path );
					snprintf( path, sizeof( path ), "%s/fr-%02d.state", cfg->dumpDir, j2 );
					tbWriteState( &cur[idx], path );
				}
				printf( "tbeam: dumped %d states at tick %d, arcs %.0f..%.0f (threshold %.0f) to %s\n",
					n, t + 1, (double)(bestArc), (double)(maxArc), (double)(cfg->dumpArc), cfg->dumpDir );
				fflush( stdout );
			} else if ( ( t % 100 ) == 0 ) {
				printf( "tbeam: --dump-arc %.0f not reached; leader arc %.0f, best kept arc %.0f\n",
					(double)(cfg->dumpArc), (double)(sa), (double)(maxArc) );
				fflush( stdout );
			}
		}
		if ( ( t % 100 ) == 0 || kept == 0 ) {
			float spd = kept ? sqrtf( cur[0].ps.velocity[0] * cur[0].ps.velocity[0]
				+ cur[0].ps.velocity[1] * cur[0].ps.velocity[1] ) : 0.0f;
			printf( "tbeam: tick %d, %d kept of %d, best estimate %.3f s, lead %.0f %.0f speed %.0f\n",
				t + 1, kept, kc, bestLive, kept ? (double)(cur[0].ps.origin[0]) : (double)(0.0f),
				kept ? (double)(cur[0].ps.origin[1]) : (double)(0.0f), (double)(spd) );
			fflush( stdout );
		}
		/* a finish ends the search: every later finish is slower. An
		 * end-arc terminal ends it once no live state is estimated to
		 * beat it */
		if ( termRun > 0 ) break;
		if ( termLayer > 0 ) {
			double liveValue = bestLive;
			/* a live state's bonus can raise it by at most 2000 ups */
			if ( cfg->endSpeedBonus != 0.0f ) liveValue -= (double)(cfg->endSpeedBonus) * 2000.0;
			if ( liveValue >= termValue ) break;
		}
	}

	if ( termLayer > 0 ) {
		int L = termLayer, idx, k;
		tbLink *chain = malloc( sizeof( tbLink ) * ( size_t )L );
		chain[L - 1] = termLink;
		idx = termLink.parent;
		for ( k = L - 1; k >= 1; k-- ) {
			chain[k - 1] = links[k][idx];
			idx = links[k][idx].parent;
		}
		if ( pool ) {
			/* idx is the timed root: its seed's windup goes first */
			const tbSeed *sd = &pool[idx];
			int W = sd->layer, wi;
			tbLink *wc = malloc( sizeof( tbLink ) * ( size_t )W );
			wc[W - 1] = sd->link;
			wi = sd->link.parent;
			for ( k = W - 1; k >= 1; k-- ) {
				wc[k - 1] = wLinks[k][wi];
				wi = wLinks[k][wi].parent;
			}
			for ( k = 0; k < W; k++ )
				planPush( out, 1, wc[k].forward, wc[k].right, wc[k].up, wc[k].yaw, 0.0f, 0 );
			free( wc );
			printf( "tbeam: the winning windup crosses at tick %d\n", W );
		}
		for ( k = 0; k < L; k++ )
			planPush( out, 1, chain[k].forward, chain[k].right, chain[k].up, chain[k].yaw, 0.0f, 0 );
		free( chain );
		*end = termState;
		rc = termRun > 0 ? termRun : 0;
		printf( "tbeam: %s at tick %d, %s %.3f s\n", termRun > 0 ? "finished" : "reached the end arc",
			L, termRun > 0 ? "run" : "estimate", termValue );
	} else {
		printf( "tbeam: no terminal in %d ticks\n", t );
	}
done:
	if ( wLinks ) {
		for ( t = 0; t <= wLayers + 1; t++ ) free( wLinks[t] );
		free( wLinks );
	}
	free( pool );
	for ( t = 0; t <= cfg->maxTicks + 1; t++ ) free( links[t] );
	free( links );
	free( cur );
	free( next );
	free( kids );
	free( order );
	free( seen );
	return rc;
}
