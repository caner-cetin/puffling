/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Global continuous refinement (Phase 3.1): the plan's yaws become control
 * points, one per cpEvery ticks, linearly interpolated, bounded around the
 * stitched plan. Three optimizers share one objective and are compared:
 * the hand-rolled cross-entropy method, libcmaes (CMA-ES) and NLopt
 * (BOBYQA). The objective is the real run time between the map's timer
 * triggers, so a refinement that breaks the course is punished, not
 * rewarded. */
#include "refine.h"
#include "optwrap.h"
#include "par.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <pthread.h>

#ifdef PUFFLING_HAVE_NLOPT
#include <nlopt.h>
#endif

typedef struct {
	const simWorld *w;
	const plan *base;
	int cpEvery, dims;
	int evals;
	int pruned;
	float best;
	/* wind-speed mode: maximize the grounded speed near a lip instead of
	 * minimizing the run time (the start straight's launch speed). */
	int windMode;
	float lipX, lipY;
	float bestSpeed, bestX, bestY;
	int windHaste;
	/* the fastest way the map can set a velocity (a push trigger); the
	 * early exit's speed bound must not claim a state is hopeless when
	 * a trigger can still fling it */
	float maxPushSpeed;
	pthread_mutex_t lock;
} globalCtx;

/* One candidate's result, kept separate from the shared context so the
 * population can be evaluated in parallel and folded in sample order. */
typedef struct {
	double cost;
	float bestSpeed, bestX, bestY;
	int mask;
	int finished;
	int pruned;
} globalEvalResult;

typedef struct {
	globalCtx *ctx;
	const double *samples;
	globalEvalResult *results;
	int dims;
	int offset;
	double threshold;
} globalEvalJob;

static void globalEvalCompute( globalCtx *ctx, const double *x, double threshold,
	globalEvalResult *r );
static void globalEvalMerge( globalCtx *ctx, const globalEvalResult *r );
static double globalEvalRaw( globalCtx *ctx, const double *x );

#ifdef PUFFLING_HAVE_CMAES
static double globalEvalShim( const double *x, int n, void *ctx ) {
	globalCtx *g = ( globalCtx * )ctx;
	( void )n;
	return globalEvalRaw( g, x );
}
#endif

#ifdef PUFFLING_HAVE_NLOPT
static double globalEvalNlopt( unsigned n, const double *x, double *grad, void *ctx ) {
	globalCtx *g = ( globalCtx * )ctx;
	( void )n;
	if ( grad ) memset( grad, 0, sizeof( double ) * n ); /* derivative-free */
	return globalEvalRaw( g, x );
}
#endif

/* The run time in ticks for one yaw-delta vector; x has dims entries.
 * Candidates are independent, so this writes its own result and never
 * touches the shared context. threshold, when finite, is the elite
 * cutoff: a candidate whose cost lower bound is above it cannot be an
 * elite, because the caller has at least that many better candidates,
 * so it can be cut short and the bound returned. */
static void globalEvalCompute( globalCtx *ctx, const double *x, double threshold,
	globalEvalResult *r ) {
	simPlayer p;
	int t;
	float clamped[512];
	memset( r, 0, sizeof( *r ) );
	if ( ctx->dims > 512 ) {
		r->cost = 1e9;
		r->finished = 1;
		return;
	}

	for ( t = 0; t < ctx->dims; t++ ) {
		float v = ( float )x[t];
		clamped[t] = v < -12.0f ? -12.0f : v > 12.0f ? 12.0f : v;
	}

	if ( ctx->windMode ) {
		float best = 0.0f, bestX = 0.0f, bestY = 0.0f;
		int mask = 0;
		simInitPlayer( ctx->w, &p );
		for ( t = 0; t < ctx->base->count; t++ ) {
			const planRow *row = &ctx->base->rows[t];
			simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
			float f;
			int i0, i1;
			cmd.forward = ( int )row->f0;
			cmd.right = ( int )row->r0;
			cmd.up = ( int )row->u0;
			if ( ctx->dims == 1 ) {
				cmd.yaw = row->yaw0 + clamped[0];
			} else {
				f = ( float )t * ( (float)(ctx->dims - 1) ) / ( float )ctx->base->count;
				i0 = ( int )f;
				i1 = i0 + 1 < ctx->dims ? i0 + 1 : ctx->dims - 1;
				cmd.yaw = row->yaw0 + clamped[i0] + ( clamped[i1] - clamped[i0] ) * ( f - (float)(i0) );
			}
			cmd.pitch = 0;
			simStep( ctx->w, &p, &cmd );
			mask |= p.hasteMask;
			if ( p.dead ) break;
			if ( p.ps.origin[0] > ctx->lipX + 64.0f ) break;
			/* the takeoff: the fastest grounded state in the last 400
			 * units before the lip, inside the straight's corridor */
			if ( simGrounded( &p.ps )
				&& p.ps.origin[0] <= ctx->lipX + 8.0f
				&& p.ps.origin[0] >= ctx->lipX - 400.0f
				&& fabsf( p.ps.origin[1] - ctx->lipY ) < 320.0f ) {
				float sp = sqrtf( p.ps.velocity[0] * p.ps.velocity[0]
					+ p.ps.velocity[1] * p.ps.velocity[1] );
				if ( sp > best ) { best = sp; bestX = p.ps.origin[0]; bestY = p.ps.origin[1]; }
			}
			/* The remaining rows can only raise the score by what the
			 * physics can add: 64 ups a tick covers ground accel with
			 * haste (33), gravity and a rocket (5), plus one push's set
			 * velocity. If even that cannot reach the elite cutoff,
			 * the candidate cannot be an elite. */
			if ( threshold < 1e299 ) {
				float rem = ( float )( ctx->base->count - 1 - t );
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
		r->bestX = bestX;
		r->bestY = bestY;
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
	for ( t = 0; t < ctx->base->count; t++ ) {
		const planRow *row = &ctx->base->rows[t];
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		float f;
		int i0, i1;
		cmd.forward = ( int )row->f0;
		cmd.right = ( int )row->r0;
		cmd.up = ( int )row->u0;
		/* linear interpolation between control points, clamped at the ends */
		if ( ctx->dims == 1 ) {
			cmd.yaw = row->yaw0 + clamped[0];
		} else {
			f = ( float )t * ( (float)(ctx->dims - 1) ) / ( float )ctx->base->count;
			i0 = ( int )f;
			i1 = i0 + 1 < ctx->dims ? i0 + 1 : ctx->dims - 1;
			cmd.yaw = row->yaw0 + clamped[i0] + ( clamped[i1] - clamped[i0] ) * ( f - (float)(i0) );
		}
		cmd.pitch = 0;
		simStep( ctx->w, &p, &cmd );
		if ( p.finished ) {
			r->cost = (double)(( float )( ( p.finishStep - p.startStep ) ));
			r->finished = 1;
			return;
		}
		if ( p.dead ) break;
		/* a run that is already longer than the cutoff cannot finish
		 * faster: the timer has run at least this many ticks */
		if ( p.started && threshold < 1e299
			&& ( double )( p.steps - p.startStep ) > threshold ) {
			r->cost = ( double )( p.steps - p.startStep );
			r->pruned = 1;
			return;
		}
	}
	/* unfinished: distance to the finish center keeps a gradient */
	{
		float dx = p.ps.origin[0] - ctx->w->finishMins[0] * 0.5f - ctx->w->finishMaxs[0] * 0.5f;
		float dy = p.ps.origin[1] - ctx->w->finishMins[1] * 0.5f - ctx->w->finishMaxs[1] * 0.5f;
		r->cost = 1e6 + (double)(sqrtf( dx * dx + dy * dy )) * 0.01;
	}
}

/* Fold one result into the shared context, in the order the population
 * was evaluated. */
static void globalEvalMerge( globalCtx *ctx, const globalEvalResult *r ) {
	if ( r->pruned ) return;
	if ( ctx->windMode ) {
		if ( r->bestSpeed > ctx->bestSpeed ) {
			ctx->bestSpeed = r->bestSpeed;
			ctx->bestX = r->bestX;
			ctx->bestY = r->bestY;
			ctx->windHaste = r->mask;
		}
	} else if ( r->finished && r->cost < (double)(ctx->best) ) {
		ctx->best = ( float )r->cost;
	}
}

/* the serial entry, used by the base evaluation and by CMA-ES, whose
 * library calls the objective one candidate at a time */
static double globalEvalRaw( globalCtx *ctx, const double *x ) {
	globalEvalResult r;
	globalEvalCompute( ctx, x, 1e300, &r );
	pthread_mutex_lock( &ctx->lock );
	globalEvalMerge( ctx, &r );
	ctx->evals++;
	pthread_mutex_unlock( &ctx->lock );
	return r.cost;
}

static void globalEvalRange( void *arg, int tid, int from, int to ) {
	globalEvalJob *j = ( globalEvalJob * )arg;
	int k;
	( void )tid;
	for ( k = from; k < to; k++ ) {
		int i = j->offset + k;
		globalEvalCompute( j->ctx, &j->samples[( size_t )i * (unsigned long)(j->dims)],
			j->threshold, &j->results[i] );
	}
}

static void globalCtxInit( globalCtx *ctx, const simWorld *w, plan *pl, int cpEvery,
	float lipX, float lipY, int windMode ) {
	int k;
	memset( ctx, 0, sizeof( *ctx ) );
	ctx->w = w;
	ctx->base = pl;
	ctx->cpEvery = cpEvery;
	ctx->dims = pl->count / cpEvery + 1;
	ctx->windMode = windMode;
	ctx->lipX = lipX;
	ctx->lipY = lipY;
	ctx->best = 1e9f;
	for ( k = 0; k < w->nPushes; k++ ) {
		float s = VectorLength( w->pushes[k].launch );
		if ( s > ctx->maxPushSpeed ) ctx->maxPushSpeed = s;
	}
	pthread_mutex_init( &ctx->lock, NULL );
}

/* ---- CEM ---- */

static float rngNormal( void ) {
	static unsigned long long s = 0x2545F4914F6CDD1Dull;
	float sum = 0;
	int i;
	for ( i = 0; i < 4; i++ ) {
		s ^= s << 13; s ^= s >> 7; s ^= s << 17;
		sum += ( float )( ( s >> 40 ) & 0xFFFFFF ) / ( float )0xFFFFFF;
	}
	return ( sum - 2.0f ) * 1.732f;
}

/* k-th smallest fit among the merged samples so far: the elite cutoff.
 * At least k final candidates are at or below it, so a candidate whose
 * cost lower bound is above it cannot be an elite. */
static double kthFit( const float *fits, int count, int k, float *scratch ) {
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

static float runCEM( globalCtx *ctx, double *x0, int pop, int elites, int iters ) {
	float *mean = calloc( (unsigned long)(ctx->dims), sizeof( float ) );
	float *std = malloc( (unsigned long)(ctx->dims) * sizeof( float ) );
	double *samples = malloc( ( size_t )pop * (unsigned long)(ctx->dims) * sizeof( double ) );
	double *bestX = malloc( (unsigned long)(ctx->dims) * sizeof( double ) );
	float *fits = malloc( (unsigned long)(pop) * sizeof( float ) );
	int *order = malloc( (unsigned long)(pop) * sizeof( int ) );
	globalEvalResult *results = malloc( ( size_t )pop * sizeof( *results ) );
	float *scratch = malloc( ( size_t )pop * sizeof( float ) );
	parPool *pool = parShared();
	globalEvalJob job;
	int d, i, it;
	float best = ( float )globalEvalRaw( ctx, x0 );

	memset( &job, 0, sizeof( job ) );
	job.ctx = ctx;
	job.samples = samples;
	job.results = results;
	job.dims = ctx->dims;
	memcpy( bestX, x0, ( size_t )ctx->dims * sizeof( double ) );
	for ( d = 0; d < ctx->dims; d++ ) std[d] = 4.0f;

	for ( it = 0; it < iters; it++ ) {
		int elbow = elites > 0 ? elites : 1;
		if ( elbow > pop ) elbow = pop;
		for ( i = 0; i < pop; i++ ) {
			for ( d = 0; d < ctx->dims; d++ ) {
				float v = mean[d] + std[d] * rngNormal();
				v = v < -12 ? -12 : v > 12 ? 12 : v;
				samples[( size_t )i * (unsigned long)(ctx->dims) + (unsigned long)(d)] = (double)(v);
			}
		}
		/* Evaluate in elite-sized waves. After each merge the cutoff is
		 * the k-th best fit so far, so k candidates are already provably
		 * better and a candidate whose cost lower bound is above it
		 * cannot reach the elites. Merging stays in sample order, which
		 * is what makes the series identical to the serial one. */
		for ( i = 0; i < pop; ) {
			int wave = elbow;
			int end;
			if ( wave > pop - i ) wave = pop - i;
			end = i + wave;
			job.offset = i;
			job.threshold = kthFit( fits, i, elbow, scratch );
			parRanges( pool, wave, globalEvalRange, &job );
			for ( ; i < end; i++ ) {
				if ( results[i].pruned ) ctx->pruned++;
				globalEvalMerge( ctx, &results[i] );
				fits[i] = ( float )results[i].cost;
				if ( !results[i].pruned && fits[i] < best ) {
					best = fits[i];
					memcpy( bestX, &samples[( size_t )i * ( size_t )ctx->dims], ( size_t )ctx->dims * sizeof( double ) );
				}
			}
		}
		ctx->evals += pop;
		/* rank, take the elites, refit the gaussian */
		for ( i = 0; i < pop; i++ ) order[i] = i;
		for ( i = 0; i < pop; i++ ) {
			int j;
			for ( j = i + 1; j < pop; j++ ) {
				if ( fits[order[j]] < fits[order[i]] ) {
					int tmp = order[i]; order[i] = order[j]; order[j] = tmp;
				}
			}
		}
		for ( d = 0; d < ctx->dims; d++ ) {
			float m = 0, s2 = 0;
			for ( i = 0; i < elites; i++ )
				m += ( float )samples[( size_t )order[i] * (unsigned long)(ctx->dims) + (unsigned long)(d)];
			m /= (float)(elites);
			for ( i = 0; i < elites; i++ ) {
				float v = ( float )samples[( size_t )order[i] * (unsigned long)(ctx->dims) + (unsigned long)(d)] - m;
				s2 += v * v;
			}
			s2 /= (float)(elites);
			mean[d] = m;
			std[d] = sqrtf( s2 + 1e-3f );
			if ( std[d] < 0.25f ) std[d] = 0.25f;
			if ( std[d] > 6.0f ) std[d] = 6.0f;
		}
	}

	memcpy( x0, bestX, ( size_t )ctx->dims * sizeof( double ) );
	free( mean ); free( std ); free( samples ); free( bestX ); free( fits ); free( order );
	free( results );
	free( scratch );
	return best;
}

/* ---- the shared driver ---- */

int refineGlobal( const simWorld *w, plan *pl, int cpEvery, int pop, int iters, const char *method ) {
	globalCtx ctx;
	double *x0;
	int d, t;
	float baseMs, ms;
	clock_t start;

	globalCtxInit( &ctx, w, pl, cpEvery, 0.0f, 0.0f, 0 );
	if ( ctx.dims > 512 ) {
		fprintf( stderr, "puffling: too many control points (%d), raise cpEvery\n", ctx.dims );
		return -1;
	}
	x0 = calloc( (unsigned long)(ctx.dims), sizeof( double ) );
	baseMs = ( float )globalEvalRaw( &ctx, x0 );
	printf( "global: %d dims (cp every %d ticks), base run %.0f ticks\n", ctx.dims, cpEvery, (double)(baseMs) );

	ctx.evals = 0;
	start = clock();
	if ( !strcmp( method, "cem" ) ) {
		ms = runCEM( &ctx, x0, pop, pop / 5, iters );
	}
#ifdef PUFFLING_HAVE_CMAES
	else if ( !strcmp( method, "cmaes" ) ) {
		void *h = cmaNew( ctx.dims, x0, 4.0, iters, globalEvalShim, &ctx );
		if ( h ) {
			for ( d = 0; d < ctx.dims; d++ ) x0[d] = ( ( double * )h )[d];
			cmaFree( h );
		}
		ms = ctx.best;
	}
#endif
#ifdef PUFFLING_HAVE_NLOPT
	else if ( !strcmp( method, "nlopt" ) ) {
		nlopt_opt opt = nlopt_create( NLOPT_LN_BOBYQA, ( unsigned )ctx.dims );
		double lb[512], ub[512];
		double bestMs = 0;
		for ( d = 0; d < ctx.dims; d++ ) { lb[d] = -12; ub[d] = 12; }
		nlopt_set_lower_bounds( opt, lb );
		nlopt_set_upper_bounds( opt, ub );
		nlopt_set_min_objective( opt, globalEvalNlopt, &ctx );
		nlopt_set_maxeval( opt, pop * iters );
		nlopt_set_xtol_rel( opt, 1e-4 );
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wfloat-equal"
		/* Zero is nlopt's failure sentinel here. */
		if ( nlopt_optimize( opt, x0, &bestMs ) < 0 && bestMs == 0 )
#pragma clang diagnostic pop
			printf( "global: nlopt reported failure\n" );
		ms = ( float )bestMs;
		nlopt_destroy( opt );
	}
#endif
	else {
		fprintf( stderr, "puffling: unknown method %s (built with cmaes=%d nlopt=%d)\n",
			method,
#ifdef PUFFLING_HAVE_CMAES
			1,
#else
			0,
#endif
#ifdef PUFFLING_HAVE_NLOPT
			1
#else
			0
#endif
		);
		free( x0 );
		return -1;
	}

	printf( "global[%s]: %.0f -> %.0f ticks in %d evals, %.1fs\n",
		method, (double)(baseMs), (double)(ms), ctx.evals, ( double )( clock() - start ) / CLOCKS_PER_SEC );
	if ( getenv( "PUFFLING_DEBUG_PRUNE" ) )
		fprintf( stderr, "cem: %d of %d candidates pruned\n", ctx.pruned, ctx.evals - 1 );

	if ( ms < baseMs ) {
		/* bake the winning deltas into the plan */
		for ( t = 0; t < pl->count; t++ ) {
			float f, v;
			int i0, i1;
			if ( ctx.dims == 1 ) {
				v = ( float )x0[0];
			} else {
				f = ( float )t * ( float )( ctx.dims - 1 ) / ( float )pl->count;
				i0 = ( int )f;
				i1 = i0 + 1 < ctx.dims ? i0 + 1 : ctx.dims - 1;
				v = ( float )( x0[i0] + ( x0[i1] - x0[i0] ) * ( (double)(f - (float)(i0)) ) );
			}
			if ( v < -12 ) v = -12;
			if ( v > 12 ) v = 12;
			pl->rows[t].yaw0 += v;
		}
		printf( "global: applied to plan\n" );
	}
	free( x0 );
	return ( int )( ms * 8 );
}

/* Maximize the grounded takeoff speed in the last 400 units before a lip.
 * Same control points and optimizers as refineGlobal, different objective:
 * a start straight's launch speed, not the run time. */
int refineWindupSpeed( const simWorld *w, plan *pl, int cpEvery, int pop, int iters,
	float lipX, float lipY, const char *method, float *speed, float *px, float *py, int *haste ) {
	globalCtx ctx;
	double *x0, *zero;
	int d, t;
	clock_t start;

	globalCtxInit( &ctx, w, pl, cpEvery, lipX, lipY, 1 );
	if ( ctx.dims > 512 ) {
		fprintf( stderr, "puffling: too many control points (%d), raise cpEvery\n", ctx.dims );
		return -1;
	}
	x0 = calloc( (unsigned long)(ctx.dims), sizeof( double ) );
	zero = calloc( (unsigned long)(ctx.dims), sizeof( double ) );
	globalEvalRaw( &ctx, x0 );
	printf( "windspeed: %d dims (cp every %d ticks), base grounded %.0f ups\n",
		ctx.dims, cpEvery, (double)(ctx.bestSpeed) );
	{
		float baseBest = ctx.bestSpeed;
		ctx.evals = 0;
		start = clock();
		if ( !strcmp( method, "cem" ) ) {
			runCEM( &ctx, x0, pop, pop / 5, iters );
		}
#ifdef PUFFLING_HAVE_CMAES
		else if ( !strcmp( method, "cmaes" ) ) {
			void *h = cmaNew( ctx.dims, x0, 4.0, iters, globalEvalShim, &ctx );
			if ( h ) {
				for ( d = 0; d < ctx.dims; d++ ) x0[d] = ( ( double * )h )[d];
				cmaFree( h );
			}
		}
#endif
#ifdef PUFFLING_HAVE_NLOPT
		else if ( !strcmp( method, "nlopt" ) ) {
			nlopt_opt opt = nlopt_create( NLOPT_LN_BOBYQA, ( unsigned )ctx.dims );
			double lb[512], ub[512], bestCost = 0;
			for ( d = 0; d < ctx.dims; d++ ) { lb[d] = -12; ub[d] = 12; }
			nlopt_set_lower_bounds( opt, lb );
			nlopt_set_upper_bounds( opt, ub );
			nlopt_set_min_objective( opt, globalEvalNlopt, &ctx );
			nlopt_set_maxeval( opt, pop * iters );
			nlopt_set_xtol_rel( opt, 1e-4 );
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wfloat-equal"
			/* Zero is nlopt's failure sentinel here. */
			if ( nlopt_optimize( opt, x0, &bestCost ) < 0 && bestCost == 0 )
#pragma clang diagnostic pop
				printf( "windspeed: nlopt reported failure\n" );
			nlopt_destroy( opt );
		}
#endif
		else {
			fprintf( stderr, "puffling: unknown method %s\n", method );
			free( x0 ); free( zero );
			return -1;
		}
		printf( "windspeed[%s]: %.0f -> %.0f ups in %d evals, %.1fs\n",
			method, (double)(baseBest), (double)(ctx.bestSpeed), ctx.evals, ( double )( clock() - start ) / CLOCKS_PER_SEC );
		if ( getenv( "PUFFLING_DEBUG_PRUNE" ) )
			fprintf( stderr, "cem: %d of %d candidates pruned\n", ctx.pruned, ctx.evals - 1 );
		/* bake the winning deltas, then measure the plan that is written */
		for ( t = 0; t < pl->count; t++ ) {
			float f, v;
			int i0, i1;
			if ( ctx.dims == 1 ) {
				v = ( float )x0[0];
			} else {
				f = ( float )t * ( float )( ctx.dims - 1 ) / ( float )pl->count;
				i0 = ( int )f;
				i1 = i0 + 1 < ctx.dims ? i0 + 1 : ctx.dims - 1;
				v = ( float )( x0[i0] + ( x0[i1] - x0[i0] ) * ( (double)(f - (float)(i0)) ) );
			}
			if ( v < -12 ) v = -12;
			if ( v > 12 ) v = 12;
			pl->rows[t].yaw0 += v;
		}
		pthread_mutex_destroy( &ctx.lock );
		globalCtxInit( &ctx, w, pl, cpEvery, lipX, lipY, 1 );
		globalEvalRaw( &ctx, zero );
	}
	if ( speed ) *speed = ctx.bestSpeed;
	if ( px ) *px = ctx.bestX;
	if ( py ) *py = ctx.bestY;
	if ( haste ) *haste = ctx.windHaste;
	free( x0 );
	free( zero );
	return ( int )ctx.bestSpeed;
}
