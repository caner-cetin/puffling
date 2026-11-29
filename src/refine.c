/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Continuous refinement of a stitched plan (Phase 3): per-segment
 * cross-entropy method over yaw control points with checkpoint targets,
 * then a global pass on the full course time. The plan's key and jump
 * choices come from the stitch; only yaw is refined, with linear
 * interpolation between control points, so the search space stays small
 * enough for population methods. */
#include "search.h"
#include "refine.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* deterministic xorshift so every refinement run is reproducible */
static unsigned long long rngState = 0x9E3779B97F4A7C15ull;

static float rngNormal( void ) {
	/* Irwin-Hall approximation of a normal, cheap and good enough */
	float s = 0.0f;
	int i;
	for ( i = 0; i < 4; i++ ) {
		rngState ^= rngState << 13;
		rngState ^= rngState >> 7;
		rngState ^= rngState << 17;
		s += ( float )( ( rngState >> 40 ) & 0xFFFFFF ) / ( float )0xFFFFFF;
	}
	return ( s - 2.0f ) * 1.732f;
}

/* hot leaf: the refiner clamps every sample; already inlined, pinned. */
static inline __attribute__(( always_inline )) float clampf( float v, float lo, float hi ) {
	return v < lo ? lo : v > hi ? hi : v;
}

/* yaw delta at tick t given control points every cpEvery ticks; clamped
 * so the last control point holds past the segment end */
static float deltaAt( const float *deltas, int dims, [[maybe_unused]] int cpEvery, int t, int segLen ) {
	float f;
	int i0, i1;
	if ( dims <= 0 ) return 0;
	if ( dims == 1 ) return deltas[0];
	if ( t >= segLen ) return deltas[dims - 1];
	f = ( float )t * ( (float)(dims - 1) ) / ( float )segLen;
	i0 = ( int )f;
	i1 = i0 + 1 < dims ? i0 + 1 : dims - 1;
	return deltas[i0] + ( deltas[i1] - deltas[i0] ) * ( f - (float)(i0) );
}

/* Segment objective with overlap: reach the first checkpoint fast, then
 * keep rolling the base plan's rows and reach the second checkpoint too.
 * The second target keeps a segment from shaving ticks in ways that break
 * the chain's continuation, which is how greedy per-segment acceptance
 * destroyed the stitched plan before. Speed pays, capped, so one tick of
 * time always outweighs it. */
static float segmentFitness( const simWorld *w, const plan *pl, const simPlayer *entry,
	int from, int len, const float *deltas, int dims, int cpEvery,
	const float t1[2], const float t2[2], float radius ) {
	simPlayer p = *entry;
	int t, reached1 = -1, reached2 = -1;
	for ( t = 0; t < len && from + t < pl->count; t++ ) {
		const planRow *r = &pl->rows[from + t];
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		float dx, dy;
		cmd.forward = ( int )r->f0;
		cmd.right = ( int )r->r0;
		cmd.up = ( int )r->u0;
		cmd.yaw = r->yaw0 + deltaAt( deltas, dims, cpEvery, t, len );
		cmd.pitch = 0;
		simStep( w, &p, &cmd );
		if ( reached1 < 0 ) {
			dx = p.ps.origin[0] - t1[0];
			dy = p.ps.origin[1] - t1[1];
			if ( t > 3 && dx * dx + dy * dy < radius * radius ) reached1 = t;
		} else {
			dx = p.ps.origin[0] - t2[0];
			dy = p.ps.origin[1] - t2[1];
			if ( dx * dx + dy * dy < radius * radius ) { reached2 = t; break; }
		}
		if ( p.dead ) return 1e6f;
	}
	if ( reached1 < 0 ) return 1e5f + 1000; /* never reached the checkpoint */
	if ( reached2 < 0 ) return 1e5f + 500;  /* broke the continuation */
	{
		float speed = sqrtf( p.ps.velocity[0] * p.ps.velocity[0] + p.ps.velocity[1] * p.ps.velocity[1] );
		float bonus = speed * 0.02f;
		if ( bonus > 30.0f ) bonus = 30.0f;
		return ( float )reached2 - bonus;
	}
}

/* one CEM run over the segment; returns the best delta vector through out
 * and its fitness (baseFit is the fitness of zero deltas) */
static float cemSegment( const simWorld *w, const plan *pl, const simPlayer *entry,
	int from, int len, const float t1[2], const float t2[2], float radius,
	int dims, int cpEvery, int pop, int elites, int iters,
	float *outDeltas, float baseFit ) {
	float *mean = calloc( (unsigned long)(dims), sizeof( float ) );
	float *std = malloc( (unsigned long)(dims) * sizeof( float ) );
	float *samples = malloc( ( size_t )pop * (unsigned long)(dims) * sizeof( float ) );
	float *fits = malloc( (unsigned long)(pop) * sizeof( float ) );
	int *order = malloc( (unsigned long)(pop) * sizeof( int ) );
	int d, i, it;
	float bestFit = baseFit;

	for ( d = 0; d < dims; d++ ) std[d] = 2.5f;

	for ( it = 0; it < iters; it++ ) {
		for ( i = 0; i < pop; i++ ) {
			fits[i] = 0;
			for ( d = 0; d < dims; d++ ) {
				float v = mean[d] + std[d] * rngNormal();
				samples[( size_t )i * (unsigned long)(dims) + (unsigned long)(d)] = clampf( v, -10.0f, 10.0f );
			}
			fits[i] = segmentFitness( w, pl, entry, from, len,
				&samples[( size_t )i * (unsigned long)(dims)], dims, cpEvery, t1, t2, radius );
		}
		/* rank and take the elites */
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
			for ( i = 0; i < elites; i++ ) m += samples[( size_t )order[i] * (unsigned long)(dims) + (unsigned long)(d)];
			m /= (float)(elites);
			for ( i = 0; i < elites; i++ ) {
				float v = samples[( size_t )order[i] * (unsigned long)(dims) + (unsigned long)(d)] - m;
				s2 += v * v;
			}
			s2 /= (float)(elites);
			mean[d] = m;
			std[d] = clampf( sqrtf( s2 + 1e-3f ), 0.25f, 4.0f );
		}
		if ( fits[order[0]] < bestFit ) {
			bestFit = fits[order[0]];
			memcpy( outDeltas, &samples[( size_t )order[0] * ( size_t )dims], ( size_t )dims * sizeof( float ) );
		}
	}

	free( mean ); free( std ); free( samples ); free( fits ); free( order );
	return bestFit;
}

/* the full plan's run state after rolling every row */
static int rollFull( const simWorld *w, const plan *pl, simPlayer *p ) {
	int t;
	simInitPlayer( w, p );
	for ( t = 0; t < pl->count; t++ ) {
		const planRow *r = &pl->rows[t];
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		cmd.forward = ( int )r->f0;
		cmd.right = ( int )r->r0;
		cmd.up = ( int )r->u0;
		cmd.yaw = r->yaw0;
		cmd.pitch = 0;
		simStep( w, p, &cmd );
		if ( p->finished ) return t + 1;
		if ( p->dead ) break;
	}
	return pl->count;
}

int refineSegments( const simWorld *w, plan *pl, const refineCfg *cfg ) {
	simPlayer entry;
	int s, used = 0, before, after;
	float *deltas;
	int dims = cfg->segTicks / cfg->cpEvery + 1;

	{
		simPlayer p;
		rollFull( w, pl, &p );
		before = simRunTimeMs( &p );
		printf( "refine: base run %d ms, %d ticks\n", before, pl->count );
	}

	deltas = malloc( (unsigned long)(dims) * sizeof( float ) );

	for ( s = 0; s + cfg->segTicks / 2 < pl->count; s += cfg->segTicks / 2 ) {
		int len = cfg->segTicks;
		float t1[2], t2[2];
		float baseFit, fit;
		if ( s + len > pl->count ) len = pl->count - s;

		/* entry state and checkpoint target from the current plan */
		{
			simPlayer p;
			int t;
			simInitPlayer( w, &p );
			for ( t = 0; t < s; t++ ) {
				const planRow *r = &pl->rows[t];
				simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
				cmd.forward = ( int )r->f0;
				cmd.right = ( int )r->r0;
				cmd.up = ( int )r->u0;
				cmd.yaw = r->yaw0;
				cmd.pitch = 0;
				simStep( w, &p, &cmd );
			}
			entry = p;
			for ( t = s; t < s + len && t < pl->count; t++ ) {
				const planRow *r = &pl->rows[t];
				simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
				cmd.forward = ( int )r->f0;
				cmd.right = ( int )r->r0;
				cmd.up = ( int )r->u0;
				cmd.yaw = r->yaw0;
				cmd.pitch = 0;
				simStep( w, &p, &cmd );
				if ( p.finished ) break;
			}
			t1[0] = p.ps.origin[0];
			t1[1] = p.ps.origin[1];
			/* the overlap target: where the plan goes after this segment */
			for ( t = 0; t < cfg->segTicks / 2 && s + len + t < pl->count; t++ ) {
				const planRow *r = &pl->rows[s + len + t];
				simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
				cmd.forward = ( int )r->f0;
				cmd.right = ( int )r->r0;
				cmd.up = ( int )r->u0;
				cmd.yaw = r->yaw0;
				cmd.pitch = 0;
				simStep( w, &p, &cmd );
			}
			t2[0] = p.ps.origin[0];
			t2[1] = p.ps.origin[1];
		}

		memset( deltas, 0, ( size_t )dims * sizeof( float ) );
		baseFit = segmentFitness( w, pl, &entry, s, len, deltas, dims, cfg->cpEvery, t1, t2, cfg->radius );
		fit = cemSegment( w, pl, &entry, s, len, t1, t2, cfg->radius,
			dims, cfg->cpEvery, cfg->pop, cfg->elites, cfg->iters, deltas, baseFit );
		if ( fit < baseFit - 0.01f ) {
			/* accept only against the full chain: the overlap target
			 * already guards the continuation, so a win here is real */
			int t;
			for ( t = 0; t < len && s + t < pl->count; t++ )
				pl->rows[s + t].yaw0 += deltaAt( deltas, dims, cfg->cpEvery, t, len );
			printf( "  segment %d-%d: %.1f -> %.1f\n", s, s + len, (double)(baseFit), (double)(fit) );
		}
	}

	{
		simPlayer p;
		used = rollFull( w, pl, &p );
		after = simRunTimeMs( &p );
		printf( "refine: run %d ms (was %d), %d ticks, finished %d\n", after, before, used, p.finished );
	}
	free( deltas );
	return after;
}
