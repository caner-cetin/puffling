/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Hop-boundary refinement: per flight, three small parameters with the
 * real run time as the objective — how long the jump stays held after
 * takeoff, how many ticks before landing it is pressed again, and a yaw
 * bias applied across the flight (the hop graph's closed-form yaw is
 * optimal for free space, but corners reward biasing the whole flight
 * early or late). Zero deltas mean the plan keeps its exact original
 * values; a perturbation that breaks the open-loop suffix scores as
 * unfinished and dies. */
#include "refine.h"
#include "par.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

typedef struct {
	int takeoff, landing;    /* tick indices in the plan */
	int rBase, pBase;        /* the plan's own held/pressed tick counts */
	float yawBase;           /* the plan's own yaw at takeoff */
} hopSpan;

typedef struct {
	const simWorld *w;
	plan *pl;
	hopSpan *hops;
	int hopCount;
	float *origU;            /* the plan's original upmove column */
	float *origYaw;          /* the plan's original yaw column */
	int evals;
	int pruned;
	float best;
	/* wind-speed mode: the same flight parameters, scored by the fastest
	 * grounded state before a lip instead of the run time. */
	int windMode;
	float lipX, lipY;
	float maxPushSpeed;
} hopCtx;

/* one candidate's outcome, folded into the shared context in sample
 * order once the population has been evaluated */
typedef struct {
	double cost;
	float bestSpeed, bestX, bestY;
	int mask;
	int finished;
	int pruned;
} hopEvalResult;

typedef struct {
	hopCtx *ctx;
	const int *samples;
	hopEvalResult *results;
	int dims;
	int offset;
	double threshold;
	plan *plans;             /* one per worker: applyHopParams writes */
} hopEvalJob;

/* the windup mode's best, read by refineWindupHops after the CEM */
static int hopWindMode;
static float hopWindLipX, hopWindLipY;
static float hopWindSpeed, hopWindX, hopWindY;
static int hopWindHaste;

/* restore every flight's original values, then rewrite only the flights
 * whose deltas are nonzero; rBase/pBase came from the originals, so the
 * rewrite shifts the pattern rather than replacing it */
static void applyHopParams( hopCtx *ctx, const int *x, plan *pl ) {
	const hopSpan *hops = ctx->hops;
	int h, t;
	for ( h = 0; h < ctx->hopCount; h++ ) {
		int T = hops[h].takeoff, L = hops[h].landing;
		for ( t = T; t < L && t < pl->count; t++ ) {
			pl->rows[t].u0 = ctx->origU[t];
			pl->rows[t].yaw0 = ctx->origYaw[t];
		}
	}
	for ( h = 0; h < ctx->hopCount; h++ ) {
		int T = hops[h].takeoff, L = hops[h].landing;
		int r = hops[h].rBase + x[h * 3];
		int p = hops[h].pBase + x[ctx->hopCount + h];
		int yaw = x[ctx->hopCount * 2 + h];
		if ( x[h * 3] == 0 && x[ctx->hopCount + h] == 0 && yaw == 0 ) continue;
		if ( T < 0 || L > pl->count || L - T < 3 ) continue;
		if ( r < 0 ) r = 0;
		if ( p < 0 ) p = 0;
		if ( r + p > L - T - 1 ) {
			int over = r + p - ( L - T - 1 );
			if ( x[h * 2] > 0 ) r -= over; else p -= over;
		}
		for ( t = T; t < L; t++ ) {
			int up = ( t < T + r ) ? 127 : ( t >= L - p ) ? 127 : 0;
			pl->rows[t].u0 = ( float )up;
			pl->rows[t].yaw0 = ctx->origYaw[t] + ( float )yaw;
		}
	}
}

/* One candidate's replay. Workers own the plan copy they write, so this
 * touches no shared state. threshold is a proven lower bound on the true
 * cost, used to cut a candidate that cannot reach the current elite. */
static void hopEvalCompute( hopCtx *ctx, const int *x, plan *pl, double threshold,
	hopEvalResult *r ) {
	simPlayer p;
	int t;
	memset( r, 0, sizeof( *r ) );
	applyHopParams( ctx, x, pl );
	if ( ctx->windMode ) {
		float best = 0.0f, bx = 0.0f, by = 0.0f;
		int mask = 0;
		simInitPlayer( ctx->w, &p );
		for ( t = 0; t < pl->count; t++ ) {
			const planRow *row = &pl->rows[t];
			simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
			cmd.forward = ( int )row->f0;
			cmd.right = ( int )row->r0;
			cmd.up = ( int )row->u0;
			cmd.yaw = row->yaw0;
			cmd.pitch = 0;
			simStep( ctx->w, &p, &cmd );
			mask |= p.hasteMask;
			if ( p.dead ) break;
			if ( p.ps.origin[0] > ctx->lipX + 64.0f ) break;
			if ( simGrounded( &p.ps )
				&& p.ps.origin[0] <= ctx->lipX + 8.0f
				&& p.ps.origin[0] >= ctx->lipX - 400.0f
				&& fabsf( p.ps.origin[1] - ctx->lipY ) < 320.0f ) {
				float sp = sqrtf( p.ps.velocity[0] * p.ps.velocity[0]
					+ p.ps.velocity[1] * p.ps.velocity[1] );
				if ( sp > best ) { best = sp; bx = p.ps.origin[0]; by = p.ps.origin[1]; }
			}
			/* the same speed bound as the yaw CEM: 64 ups a tick
			 * covers haste accel, gravity and a rocket, plus one
			 * push's set velocity */
			if ( threshold < 1e299 ) {
				float rem = ( float )( pl->count - 1 - t );
				float vx = p.ps.velocity[0], vy = p.ps.velocity[1], vz = p.ps.velocity[2];
				float cur = sqrtf( vx * vx + vy * vy + vz * vz );
				float base = best > cur ? best : cur;
				float upper = base + 64.0f * rem + ctx->maxPushSpeed + 500.0f;
				double lower = 1e6 - 1000.0 * ( double )upper;
				if ( lower > threshold ) {
					r->cost = lower;
					r->bestSpeed = best;
					r->pruned = 1;
					return;
				}
			}
		}
		r->bestSpeed = best;
		r->bestX = bx;
		r->bestY = by;
		r->mask = mask;
		{
			double cost = 1e6 - (double)(best) * 1000.0;
			if ( p.dead ) cost += 200000.0;
			if ( p.ps.origin[0] < ctx->lipX - 64.0f )
				cost += ( (double)(ctx->lipX - 64.0f - p.ps.origin[0]) ) * 50.0;
			r->cost = cost;
		}
		return;
	}
	simInitPlayer( ctx->w, &p );
	for ( t = 0; t < pl->count; t++ ) {
		const planRow *row = &pl->rows[t];
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		cmd.forward = ( int )row->f0;
		cmd.right = ( int )row->r0;
		cmd.up = ( int )row->u0;
		cmd.yaw = row->yaw0;
		cmd.pitch = 0;
		simStep( ctx->w, &p, &cmd );
		if ( p.finished ) {
			r->cost = (double)(( float )( p.finishStep - p.startStep ));
			r->finished = 1;
			return;
		}
		if ( p.dead ) break;
		/* a run already longer than the cutoff cannot finish faster */
		if ( p.started && threshold < 1e299
			&& ( double )( p.steps - p.startStep ) > threshold ) {
			r->cost = ( double )( p.steps - p.startStep );
			r->pruned = 1;
			return;
		}
	}
	{
		float dx = p.ps.origin[0] - ctx->w->finishMins[0] * 0.5f - ctx->w->finishMaxs[0] * 0.5f;
		float dy = p.ps.origin[1] - ctx->w->finishMins[1] * 0.5f - ctx->w->finishMaxs[1] * 0.5f;
		r->cost = 1e6 + (double)(sqrtf( dx * dx + dy * dy )) * 0.01;
	}
}

static void hopEvalMerge( hopCtx *ctx, const hopEvalResult *r ) {
	if ( r->pruned ) return;
	if ( ctx->windMode ) {
		if ( r->bestSpeed > hopWindSpeed ) {
			hopWindSpeed = r->bestSpeed;
			hopWindX = r->bestX;
			hopWindY = r->bestY;
			hopWindHaste = r->mask;
		}
	} else if ( r->finished && r->cost < (double)(ctx->best) ) {
		ctx->best = ( float )r->cost;
	}
}

/* the serial entry, used for the base evaluation */
static double hopEvalRaw( hopCtx *ctx, const int *x ) {
	hopEvalResult r;
	hopEvalCompute( ctx, x, ctx->pl, 1e300, &r );
	hopEvalMerge( ctx, &r );
	ctx->evals++;
	return r.cost;
}

static void hopEvalRange( void *arg, int tid, int from, int to ) {
	hopEvalJob *j = ( hopEvalJob * )arg;
	int k;
	for ( k = from; k < to; k++ ) {
		int i = j->offset + k;
		hopEvalCompute( j->ctx, &j->samples[( size_t )i * (unsigned long)(j->dims)],
			&j->plans[tid], j->threshold, &j->results[i] );
	}
}

/* k-th smallest fit among the merged samples so far: the elite cutoff. */
static double hopKthFit( const float *fits, int count, int k, float *scratch ) {
	int i, j;
	if ( count < k || k < 1 ) return 1e300;
	memcpy( scratch, fits, ( size_t )count * sizeof( float ) );
	for ( i = 0; i < k; i++ ) {
		int m = i;
		float t;
		for ( j = i + 1; j < count; j++ )
			if ( scratch[j] < scratch[m] ) m = j;
		t = scratch[i]; scratch[i] = scratch[m]; scratch[m] = t;
	}
	return (double)(scratch[k - 1]);
}

static float hopNormal( void ) {
	static unsigned long long s = 0xA0761D6478BD642Full;
	float sum = 0;
	int i;
	for ( i = 0; i < 4; i++ ) {
		s ^= s << 13; s ^= s >> 7; s ^= s << 17;
		sum += ( float )( ( s >> 40 ) & 0xFFFFFF ) / ( float )0xFFFFFF;
	}
	return ( sum - 2.0f ) * 1.732f;
}

int refineHops( const simWorld *w, plan *pl, int pop, int iters ) {
	hopCtx ctx;
	hopSpan *hops;
	int h, t, dims;
	simPlayer p;
	int *x, *bestX;
	float best, baseFit;
	int wasGround = qtrue;

	hops = malloc( 512 * sizeof( hopSpan ) );
	ctx.hopCount = 0;
	simInitPlayer( w, &p );
	for ( t = 0; t < pl->count && ctx.hopCount < 512; t++ ) {
		const planRow *r = &pl->rows[t];
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		int grounded;
		cmd.forward = ( int )r->f0;
		cmd.right = ( int )r->r0;
		cmd.up = ( int )r->u0;
		cmd.yaw = r->yaw0;
		cmd.pitch = 0;
		simStep( w, &p, &cmd );
		grounded = simGrounded( &p.ps );
		if ( wasGround && !grounded && p.ps.velocity[2] > 100 )
			hops[ctx.hopCount].takeoff = t;
		if ( !wasGround && grounded && t > hops[ctx.hopCount].takeoff
			&& hops[ctx.hopCount].takeoff > 0 ) {
			hops[ctx.hopCount].landing = t;
			if ( hops[ctx.hopCount].landing - hops[ctx.hopCount].takeoff > 6 )
				ctx.hopCount++;
		}
		wasGround = grounded;
		if ( p.finished ) break;
	}
	if ( ctx.hopCount == 0 ) {
		printf( "hop-refine: no flights found\n" );
		free( hops );
		return -1;
	}

	/* each flight's own timing: held ticks after takeoff, pressed ticks
	 * before landing, read from the plan's upmove column */
	ctx.origU = malloc( (unsigned long)(pl->count) * sizeof( float ) );
	ctx.origYaw = malloc( (unsigned long)(pl->count) * sizeof( float ) );
	for ( t = 0; t < pl->count; t++ ) {
		ctx.origU[t] = pl->rows[t].u0;
		ctx.origYaw[t] = pl->rows[t].yaw0;
	}
	for ( h = 0; h < ctx.hopCount; h++ ) {
		int T = hops[h].takeoff, L = hops[h].landing;
		int heldCount = 0, pressedCount = 0;
		for ( t = T; t < L && ctx.origU[t] >= 10; t++ ) heldCount++;
		for ( t = L - 1; t > T && ctx.origU[t] >= 10; t-- ) pressedCount++;
		hops[h].rBase = heldCount;
		hops[h].pBase = pressedCount;
	}

	dims = ctx.hopCount * 3;
	ctx.w = w;
	ctx.pl = pl;
	ctx.hops = hops;
	ctx.evals = 0;
	ctx.best = 1e9f;
	ctx.windMode = hopWindMode;
	ctx.lipX = hopWindLipX;
	ctx.lipY = hopWindLipY;
	ctx.maxPushSpeed = 0.0f;
	for ( h = 0; h < w->nPushes; h++ ) {
		float s = VectorLength( w->pushes[h].launch );
		if ( s > ctx.maxPushSpeed ) ctx.maxPushSpeed = s;
	}
	x = calloc( (unsigned long)(dims), sizeof( int ) );
	bestX = calloc( (unsigned long)(dims), sizeof( int ) );

	baseFit = ( float )hopEvalRaw( &ctx, x );
	best = baseFit;
	printf( "hop-refine: %d flights, base %.0f ticks, %d pop x %d iters\n",
		ctx.hopCount, (double)(baseFit), pop, iters );

	{
		int *samples = malloc( ( size_t )pop * (unsigned long)(dims) * sizeof( int ) );
		float *fits = malloc( (unsigned long)(pop) * sizeof( float ) );
		int *order = malloc( (unsigned long)(pop) * sizeof( int ) );
		hopEvalResult *results = malloc( ( size_t )pop * sizeof( *results ) );
		float *scratch = malloc( ( size_t )pop * sizeof( float ) );
		int elites = pop / 5 > 2 ? pop / 5 : 2;
		float *mean = malloc( (unsigned long)(dims) * sizeof( float ) );
		float *std = malloc( (unsigned long)(dims) * sizeof( float ) );
		parPool *pool = parShared();
		int nThreads = parThreads( pool );
		plan *copies;
		hopEvalJob job;
		int i, it, d;

		if ( nThreads > pop ) nThreads = pop;
		if ( nThreads < 1 ) nThreads = 1;
		copies = calloc( (unsigned long)(nThreads), sizeof( plan ) );
		for ( i = 0; i < nThreads; i++ ) {
			copies[i] = *pl;
			copies[i].rows = malloc( ( size_t )pl->count * sizeof( planRow ) );
			memcpy( copies[i].rows, pl->rows, ( size_t )pl->count * sizeof( planRow ) );
		}
		memset( &job, 0, sizeof( job ) );
		job.ctx = &ctx;
		job.samples = samples;
		job.results = results;
		job.dims = dims;
		job.plans = copies;

		for ( d = 0; d < dims; d++ ) { mean[d] = 0.0f; std[d] = 1.2f; }

		for ( it = 0; it < iters; it++ ) {
			int elbow = elites > pop ? pop : elites;
			for ( i = 0; i < pop; i++ ) {
				for ( d = 0; d < dims; d++ ) {
					float v = mean[d] + std[d] * hopNormal();
					int iv = ( int )( v < -3 ? -3 : v > 3 ? 3 : v );
					samples[( size_t )i * (unsigned long)(dims) + (unsigned long)(d)] = iv;
				}
			}
			/* elite-sized waves: each merge tightens the cutoff to the
			 * k-th best fit so far, and the merge stays in sample
			 * order */
			for ( i = 0; i < pop; ) {
				int wave = elbow;
				int end;
				if ( wave > pop - i ) wave = pop - i;
				end = i + wave;
				job.offset = i;
				job.threshold = hopKthFit( fits, i, elbow, scratch );
				parRanges( pool, wave, hopEvalRange, &job );
				for ( ; i < end; i++ ) {
					if ( results[i].pruned ) ctx.pruned++;
					hopEvalMerge( &ctx, &results[i] );
					fits[i] = ( float )results[i].cost;
					if ( !results[i].pruned && fits[i] < best ) {
						best = fits[i];
						memcpy( bestX, &samples[( size_t )i * ( size_t )dims], ( size_t )dims * sizeof( int ) );
					}
				}
			}
			ctx.evals += pop;
			for ( i = 0; i < pop; i++ ) order[i] = i;
			for ( i = 0; i < pop; i++ ) {
				int j;
				for ( j = i + 1; j < pop; j++ ) {
					if ( fits[order[j]] < fits[order[i]] ) {
						int tmp = order[i]; order[i] = order[j]; order[j] = tmp;
					}
				}
			}
			for ( d = 0; d < dims; d++ ) {
				float m = 0, s2 = 0;
				for ( i = 0; i < elites; i++ )
					m += ( float )samples[( size_t )order[i] * (unsigned long)(dims) + (unsigned long)(d)];
				m /= (float)(elites);
				for ( i = 0; i < elites; i++ ) {
					float v = ( float )samples[( size_t )order[i] * (unsigned long)(dims) + (unsigned long)(d)] - m;
					s2 += v * v;
				}
				s2 /= (float)(elites);
				mean[d] = m;
				std[d] = sqrtf( s2 + 0.09f );
				if ( std[d] < 0.25f ) std[d] = 0.25f;
				if ( std[d] > 1.5f ) std[d] = 1.5f;
			}
		}
		for ( i = 0; i < nThreads; i++ ) free( copies[i].rows );
		free( copies );
		free( samples ); free( fits ); free( order ); free( results ); free( scratch );
		free( mean ); free( std );
	}

	printf( "hop-refine: %.0f -> %.0f ticks in %d evals\n", (double)(baseFit), (double)(best), ctx.evals );
	if ( getenv( "PUFFLING_DEBUG_PRUNE" ) )
		fprintf( stderr, "hop-cem: %d of %d candidates pruned\n", ctx.pruned, ctx.evals - 1 );
	applyHopParams( &ctx, bestX, pl );
	free( hops );
	free( ctx.origU );
	free( ctx.origYaw );
	free( x );
	free( bestX );
	return ( int )( best * 8 );
}

/* The windup variant: per flight, the jump hold, the landing press and a yaw
 * bias, scored by the fastest grounded state in the last 400 units before
 * the lip. The flight timing, not just the yaw, is what a speed build needs. */
int refineWindupHops( const simWorld *w, plan *pl, float lipX, float lipY,
	int pop, int iters, float *speed, float *px, float *py, int *haste ) {
	int rc;
	hopWindMode = 1;
	hopWindLipX = lipX;
	hopWindLipY = lipY;
	hopWindSpeed = 0;
	hopWindX = hopWindY = 0;
	hopWindHaste = 0;
	rc = refineHops( w, pl, pop, iters );
	hopWindMode = 0;
	if ( speed ) *speed = hopWindSpeed;
	if ( px ) *px = hopWindX;
	if ( py ) *py = hopWindY;
	if ( haste ) *haste = hopWindHaste;
	(void)rc;
	return hopWindSpeed > 0.0f ? ( int )hopWindSpeed : -1;
}
