/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The continuous platform chain: the platform route flown from the state
 * the previous flight really left.
 *
 * The route search in platroute.c prices each edge from a standing site at
 * a speed and heading it invents: a strong guide, but not a plan. This
 * file keeps the route's geometry (its waypoint line) and rolls every edge
 * from the live player state, so position, velocity, pm_time and the
 * ground flag carry from one landing into the next. Nothing is ever reset
 * to standing and no speed is set.
 *
 * The chain is a beam over whole hops. A node is a real state plus its
 * place on the route line; an edge rolls one hop from that state, aiming
 * at the next waypoints with the analytic strafe law the hop controller
 * uses, and ends on a landing. Every command in the output plan is one
 * real 32 ms pmove, so replaying the plan from the spawn reproduces the
 * chain move for move.
 *
 * The start is the platform route's own line: the route begins at the
 * start trigger, so a real beam windup from the spawn crosses it
 * (searchPrestart) and its crossing state is the chain's root. The
 * windup's rows go in front of the chain. A checked-in plan can seed the
 * root instead, for experiments; that is what --chain-seed does. */
#include "platpriv.h"
#include "search.h"
#include "nav.h"
#include "verify.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

#define CHAIN_TICK_CAP   160
#define CHAIN_RUN_TICKS  8      /* a grounded edge rolls this many ticks */
#define CHAIN_HSPEED     1200.0f /* the value's top speed, ups */
#define CHAIN_MAX_EDGES  256
#define CHAIN_MAX_NODES  600000

typedef struct {
	float x, y, z;
	float arc;
	int cell;               /* -1 for the finish centre */
	int plat;               /* -1 when the point is not a floor cell */
} chainWp;

typedef struct {
	int8_t f, r, u;
	float yaw;
} chainCmd;

typedef struct { float value; int idx; } chainItem;

static int chainItemCmp( const void *a, const void *b ) {
	const chainItem *x = a, *y = b;
	if ( x->value < y->value ) return -1;
	if ( x->value > y->value ) return 1;
	return x->idx - y->idx;
}

typedef struct {
	simPlayer state;
	int wp;                 /* the next waypoint to aim at */
	float value;
	int parent;
	chainCmd *cmds;         /* the edge's commands, owned */
	int nCmds;
	int standPlat;          /* the floor the state stands on, -1 mid-air */
	int landPlat;           /* where the edge came down, -1 for the root */
	int walls;
	float wallLoss;
	unsigned char finished;
} chainNode;

typedef struct {
	platWorld *pw;
	chainWp *wp;
	int nWp;
	int width;
	int maxEdges;
	int maxTicks;
	int partialEdges;
	int verbose;
	chainNode *nodes;
	int nNodes, capNodes;
	int *cur, *next;        /* layer ids */
	float leg1Start;
	const char *ruler;
	int sweep;
	int goalPlat;
	float goalPoint[3];
	int hasGoalPoint;
	float maxSpeed;
	int seedPlat;
	float seedPos[3];
} chain;

static float chainAngNorm( float a ) {
	while ( a > 180.0f ) a -= 360.0f;
	while ( a <= -180.0f ) a += 360.0f;
	return a;
}

/* ---- the route line ---- */

static int wpSame( const chainWp *a, const chainWp *b ) {
	return hypotf( a->x - b->x, a->y - b->y ) < 2.0f && fabsf( a->z - b->z ) < 2.0f;
}

/* The swept platform edges as the chain's line. The route's A* prices a
 * flight at a speed rung and can dead-end; the sweep already holds every
 * platform pair a real pmove flight connected, with its quickest flight's
 * ends. A Dijkstra over the pairs gives the line; the chain still flies
 * the pmove, so the line is only geometry. */
static int chainBuildSwept( chain *c ) {
	platWorld *pw = c->pw;
	const simWorld *w = pw->w;
	int n = pw->nPlats, i, e, start = c->seedPlat, goal = c->goalPlat;
	float *dist;
	int *prev, *pe, *done, *ids;
	int m = 0, nw = 0, cap = 0, v;
	chainWp *wp = NULL;
	if ( start < 0 || start >= n ) return 0;
	printf( "chain: swept path start %d goal %d, %d edges, maxSpeed %.0f\n",
		start, goal, pw->nEdges, (double)( c->maxSpeed ) );
	if ( goal < 0 ) {
		float fc[3], best = 1e30f;
		if ( c->hasGoalPoint ) {
			for ( i = 0; i < 3; i++ ) fc[i] = c->goalPoint[i];
		} else {
			for ( i = 0; i < 3; i++ ) fc[i] = ( w->finishMins[i] + w->finishMaxs[i] ) * 0.5f;
		}
		for ( i = 0; i < n; i++ ) {
			const platform *p = &pw->plats[i];
			float dx = 0, dy = 0, dz = 0, d;
			if ( fc[0] < p->mins[0] ) dx = p->mins[0] - fc[0];
			else if ( fc[0] > p->maxs[0] ) dx = fc[0] - p->maxs[0];
			if ( fc[1] < p->mins[1] ) dy = p->mins[1] - fc[1];
			else if ( fc[1] > p->maxs[1] ) dy = fc[1] - p->maxs[1];
			if ( fc[2] < p->mins[2] ) dz = p->mins[2] - fc[2];
			else if ( fc[2] > p->maxs[2] ) dz = fc[2] - p->maxs[2];
			d = sqrtf( dx * dx + dy * dy + dz * dz );
			if ( d < best ) { best = d; goal = i; }
		}
	}
	dist = malloc( ( size_t )n * sizeof( float ) );
	prev = malloc( ( size_t )n * sizeof( int ) );
	pe = malloc( ( size_t )n * sizeof( int ) );
	done = malloc( ( size_t )n * sizeof( int ) );
	ids = malloc( ( size_t )( CHAIN_MAX_EDGES + 8 ) * sizeof( int ) );
	if ( !dist || !prev || !pe || !done || !ids ) {
		free( dist ); free( prev ); free( pe ); free( done ); free( ids );
		return 0;
	}
	for ( i = 0; i < n; i++ ) { dist[i] = 1e30f; prev[i] = -1; pe[i] = -1; done[i] = 0; }
	dist[start] = 0.0f;
	for ( ;; ) {
		int u = -1;
		float bd = 1e30f;
		for ( i = 0; i < n; i++ )
			if ( !done[i] && dist[i] < bd ) { bd = dist[i]; u = i; }
		if ( u < 0 ) break;
		done[u] = 1;
		for ( e = 0; e < pw->nEdges; e++ ) {
			const platEdge *ed = &pw->edges[e];
			float nd;
			if ( ed->from != u || ed->to < 0 || ed->to >= n ) continue;
			if ( ed->minSpeed > c->maxSpeed ) continue;
			nd = dist[u] + ed->minTicks * ( float )simStepMs;
			if ( nd < dist[ed->to] ) {
				dist[ed->to] = nd;
				prev[ed->to] = u;
				pe[ed->to] = e;
			}
		}
	}
	if ( goal < 0 || dist[goal] >= 1e29f ) {
		int closePlat = -1;
		float closeD = 1e30f, fc[3];
		if ( c->hasGoalPoint ) {
			for ( i = 0; i < 3; i++ ) fc[i] = c->goalPoint[i];
		} else {
			for ( i = 0; i < 3; i++ ) fc[i] = ( w->finishMins[i] + w->finishMaxs[i] ) * 0.5f;
		}
		for ( i = 0; i < n; i++ ) {
			const platform *p = &pw->plats[i];
			float dx = 0, dy = 0, dz = 0, d;
			if ( dist[i] >= 1e29f ) continue;
			if ( fc[0] < p->mins[0] ) dx = p->mins[0] - fc[0];
			else if ( fc[0] > p->maxs[0] ) dx = fc[0] - p->maxs[0];
			if ( fc[1] < p->mins[1] ) dy = p->mins[1] - fc[1];
			else if ( fc[1] > p->maxs[1] ) dy = fc[1] - p->maxs[1];
			if ( fc[2] < p->mins[2] ) dz = p->mins[2] - fc[2];
			else if ( fc[2] > p->maxs[2] ) dz = fc[2] - p->maxs[2];
			d = sqrtf( dx * dx + dy * dy + dz * dz );
			if ( d < closeD ) { closeD = d; closePlat = i; }
		}
		if ( closePlat >= 0 ) {
			const platform *cp = &pw->plats[closePlat];
			printf( "chain: no swept path to platform %d; closest reachable is %d (%s) at %.0f %.0f %.0f, %.0f units from the goal\n",
				goal, closePlat, cp->kind,
				(double)( ( cp->mins[0] + cp->maxs[0] ) * 0.5f ),
				(double)( ( cp->mins[1] + cp->maxs[1] ) * 0.5f ),
				(double)( cp->mins[2] ),
				(double)( closeD ) );
		} else {
			printf( "chain: no swept path from platform %d to the goal\n", start );
		}
		free( dist ); free( prev ); free( pe ); free( done ); free( ids );
		return 0;
	}
	for ( v = goal; v != start; v = prev[v] ) {
		if ( v < 0 || prev[v] < 0 || m >= CHAIN_MAX_EDGES ) {
			free( dist ); free( prev ); free( pe ); free( done ); free( ids );
			return 0;
		}
		ids[m++] = pe[v];
	}
	for ( i = 0; i < m / 2; i++ ) { int t = ids[i]; ids[i] = ids[m - 1 - i]; ids[m - 1 - i] = t; }
	free( dist ); free( prev ); free( pe ); free( done );
	{
		int k;
		for ( k = -1; k < m; k++ ) {
			float x, y, z;
			int plat;
			if ( k < 0 ) {
				x = c->seedPos[0]; y = c->seedPos[1]; z = c->seedPos[2]; plat = start;
			} else {
				const platEdge *ed = &pw->edges[ids[k]];
				/* the launch point first, then the landing, but keep the
				 * previous waypoint's lane: the quickest flight's site may
				 * sit on the platform's far edge, and a diagonal hop to it
				 * dies before the flight */
				x = ed->launch[0]; y = ed->launch[1]; z = ed->launch[2]; plat = ed->from;
				if (nw > 0) {
					x = wp[nw - 1].x; y = wp[nw - 1].y;
					if (x < ed->lmins[0]) x = ed->lmins[0];
					else if (x > ed->lmaxs[0]) x = ed->lmaxs[0];
					if (y < ed->lmins[1]) y = ed->lmins[1];
					else if (y > ed->lmaxs[1]) y = ed->lmaxs[1];
					z = ed->launch[2];
				}
				if ( nw == 0 || !wpSame( &wp[nw - 1], &( chainWp ){ .x = x, .y = y, .z = z } ) || wp[nw - 1].plat != plat ) {
					if ( nw == cap ) { cap = cap ? cap * 2 : 64; wp = realloc( wp, ( size_t )cap * sizeof( *wp ) ); }
					memset( &wp[nw], 0, sizeof( wp[nw] ) );
					wp[nw].x = x; wp[nw].y = y; wp[nw].z = z; wp[nw].cell = -1; wp[nw].plat = plat; nw++;
				}
				x = ed->land[0]; y = ed->land[1]; z = ed->land[2]; plat = ed->to;
			}
			if ( nw == 0 || !wpSame( &wp[nw - 1], &( chainWp ){ .x = x, .y = y, .z = z } ) || wp[nw - 1].plat != plat ) {
				if ( nw == cap ) { cap = cap ? cap * 2 : 64; wp = realloc( wp, ( size_t )cap * sizeof( *wp ) ); }
				memset( &wp[nw], 0, sizeof( wp[nw] ) );
				wp[nw].x = x; wp[nw].y = y; wp[nw].z = z; wp[nw].cell = -1; wp[nw].plat = plat; nw++;
			}
		}
	}
	free( ids );
	if ( nw < 2 ) { free( wp ); return 0; }
	{
		float arc = 0.0f;
		for ( i = 1; i < nw; i++ ) {
			float dx = wp[i].x - wp[i - 1].x, dy = wp[i].y - wp[i - 1].y;
			arc += sqrtf( dx * dx + dy * dy );
			wp[i].arc = arc;
		}
	}
	c->wp = wp;
	c->nWp = nw;
	printf( "chain: swept line of %d waypoints over %d platform edges\n", nw, m );
	return 1;
}

/* A tool-generated line (the nav ruler) as the chain's waypoints. The
 * platform route prices edges at a speed rung, and a rung can straddle the
 * speed a landing really carries; the chain flies the pmove, so it only
 * needs the line's geometry. */
static int chainLoadRuler( const char *path, chainWp **outWp, int *outN ) {
	FILE *f = fopen( path, "r" );
	char line[512];
	chainWp *wp;
	int cap = 1024, n = 0, i;
	float arc = 0.0f;
	if ( !f ) return 0;
	wp = malloc( ( size_t )cap * sizeof( *wp ) );
	if ( !wp ) { fclose( f ); return 0; }
	while ( fgets( line, sizeof( line ), f ) ) {
		float x, y, z;
		if ( line[0] == '#' || line[0] == '\n' || line[0] == '\r' ) continue;
		if ( sscanf( line, "%f %f %f", &x, &y, &z ) != 3 ) continue;
		if ( n > 0 && wpSame( &wp[n - 1], &( chainWp ){ .x = x, .y = y, .z = z, .cell = -1, .plat = -1 } ) ) continue;
		if ( n == cap ) {
			chainWp *grown;
			cap *= 2;
			grown = realloc( wp, ( size_t )cap * sizeof( *wp ) );
			if ( !grown ) { free( wp ); fclose( f ); return 0; }
			wp = grown;
		}
		memset( &wp[n], 0, sizeof( wp[n] ) );
		wp[n].x = x; wp[n].y = y; wp[n].z = z;
		wp[n].cell = -1; wp[n].plat = -1;
		n++;
	}
	fclose( f );
	if ( n < 2 ) { free( wp ); return 0; }
	for ( i = 1; i < n; i++ ) {
		float dx = wp[i].x - wp[i - 1].x, dy = wp[i].y - wp[i - 1].y;
		arc += sqrtf( dx * dx + dy * dy );
		wp[i].arc = arc;
	}
	*outWp = wp;
	*outN = n;
	return 1;
}

static int chainBuildWaypoints( chain *c ) {
	platWorld *pw = c->pw;
	const simWorld *w = pw->w;
	int i, n = 0, cap;
	chainWp *wp;
	float arc = 0.0f;
	if ( c->ruler ) {
		if ( !chainLoadRuler( c->ruler, &c->wp, &c->nWp ) ) {
			fprintf( stderr, "platforms: cannot read the chain ruler %s\n", c->ruler );
			return 0;
		}
		return c->nWp > 1;
	}
	if ( c->sweep ) {
		if ( !chainBuildSwept( c ) ) {
			fprintf( stderr, "platforms: no swept path from the seed platform\n" );
			return 0;
		}
		return c->nWp > 1;
	}
	cap = pw->routeLen + 8;
	wp = malloc( ( size_t )cap * sizeof( chainWp ) );
	if ( !wp ) return 0;
	memset( wp, 0, ( size_t )cap * sizeof( chainWp ) );
	for ( i = 0; i < pw->routeLen && n < cap; i++ ) {
		const platStep *s = &pw->route[i];
		chainWp p;
		if ( !( s->type == PLAT_STEP_START || s->type == PLAT_STEP_RUN
			|| s->type == PLAT_STEP_FLIGHT || s->type == PLAT_STEP_WALL
			|| ( s->type == PLAT_STEP_FINISH && s->flight >= 0 ) ) )
			continue;
		if ( i == 0 ) {
			memset( &p, 0, sizeof( p ) );
			p.x = s->from[0]; p.y = s->from[1]; p.z = s->from[2];
			p.cell = s->fromCell >= 0 ? s->fromCell : -1;
			p.plat = p.cell >= 0 ? pw->cells[p.cell].plat : -1;
			if ( n == 0 || !wpSame( &wp[n - 1], &p ) ) wp[n++] = p;
		}
		memset( &p, 0, sizeof( p ) );
		p.x = s->to[0]; p.y = s->to[1]; p.z = s->to[2];
		p.cell = s->toCell >= 0 ? s->toCell : -1;
		p.plat = p.cell >= 0 ? pw->cells[p.cell].plat : -1;
		if ( n == 0 || !wpSame( &wp[n - 1], &p ) ) wp[n++] = p;
	}
	/* the finish centre closes the line even when the route's last step
	 * is a flight that stops on the trigger */
	{
		chainWp p;
		memset( &p, 0, sizeof( p ) );
		p.x = ( w->finishMins[0] + w->finishMaxs[0] ) * 0.5f;
		p.y = ( w->finishMins[1] + w->finishMaxs[1] ) * 0.5f;
		p.z = ( w->finishMins[2] + w->finishMaxs[2] ) * 0.5f;
		p.cell = -1;
		p.plat = -1;
		if ( n == 0 || !wpSame( &wp[n - 1], &p ) ) wp[n++] = p;
	}
	for ( i = 1; i < n; i++ ) {
		float dx = wp[i].x - wp[i - 1].x, dy = wp[i].y - wp[i - 1].y;
		arc += sqrtf( dx * dx + dy * dy );
		wp[i].arc = arc;
	}
	c->wp = wp;
	c->nWp = n;
	return n > 1;
}

/* The nearest point on the route line between segment `from` and `to`,
 * in the horizontal plane. Returns the arc there, or < 0 when the window
 * is empty. */
static float chainProject( const chain *c, int from, int to, const float *pos, int *segOut ) {
	int i, bestSeg = -1;
	float bestD = 1e18f, bestArc = -1.0f;
	if ( from < 0 ) from = 0;
	if ( to > c->nWp - 2 ) to = c->nWp - 2;
	for ( i = from; i <= to; i++ ) {
		float ax = c->wp[i].x, ay = c->wp[i].y;
		float bx = c->wp[i + 1].x, by = c->wp[i + 1].y;
		float dx = bx - ax, dy = by - ay;
		float len2 = dx * dx + dy * dy, t, px, py, d;
		if ( len2 < 1e-3f ) t = 0.0f;
		else {
			t = ( ( pos[0] - ax ) * dx + ( pos[1] - ay ) * dy ) / len2;
			if ( t < 0.0f ) t = 0.0f;
			if ( t > 1.0f ) t = 1.0f;
		}
		px = ax + dx * t;
		py = ay + dy * t;
		d = ( pos[0] - px ) * ( pos[0] - px ) + ( pos[1] - py ) * ( pos[1] - py );
		if ( d < bestD ) {
			bestD = d;
			bestSeg = i;
			bestArc = c->wp[i].arc + sqrtf( dx * dx + dy * dy ) * t;
		}
	}
	if ( segOut ) *segOut = bestSeg;
	return bestArc;
}

static int chainStandPlat( const chain *c, const simPlayer *p ) {
	int cell;
	if ( !simGrounded( &p->ps ) ) return -1;
	cell = platLocate( c->pw, p->ps.origin );
	return cell >= 0 ? c->pw->cells[cell].plat : -1;
}

/* ---- the hop controller ---- */

static float chainWishSpeed( const playerState_t *ps, int upKey ) {
	float up = upKey ? 127.0f : 0.0f;
	float total = sqrtf( 127.0f * 127.0f + 127.0f * 127.0f + up * up );
	return ps->speed * sqrtf( 2.0f ) * 127.0f / total;
}

/* The clamp-boundary air yaw on the chosen strafe side: the view angle
 * that puts wishdir on the speed-gain boundary at this 32 ms step. */
static float chainBoundaryYaw( const playerState_t *ps, int side, float aimHeading, int upKey ) {
	float vx = ps->velocity[0], vy = ps->velocity[1];
	float spd = sqrtf( vx * vx + vy * vy );
	float wishspeed, a, c, delta;
	if ( spd < 1.0f ) return aimHeading - side * 45.0f;
	wishspeed = chainWishSpeed( ps, upKey );
	a = wishspeed * ( simStepMs / 1000.0f );
	c = ( wishspeed - a ) / spd;
	if ( c > 1.0f ) c = 1.0f;
	if ( c < -1.0f ) c = -1.0f;
	delta = acosf( c ) * 180.0f / ( float )M_PI;
	return atan2f( vy, vx ) * 180.0f / ( float )M_PI + side * ( delta - 45.0f );
}

/* ---- one edge: a small tick beam ----
 *
 * The edge is the unit the chain reasons about, but the control inside an
 * edge is not a single guess: each tick keeps a few steering choices (both
 * strafe sides, three aim biases, the snap yaw, and jump or ride on the
 * floor), steps the real pmove, and scores the children by the same v^2
 * growth estimate the route uses for its runs. The best landing over the
 * whole window wins, so an edge can run a few ticks before jumping, jump
 * at the last moment, or ride a slope, without any of those being a flag. */

#define EDGE_WIDTH 8
#define EDGE_OFFS 5
#define EDGE_ACTIONS ( 2 * EDGE_OFFS * 2 + 4 )

typedef struct {
	simPlayer p;
	int parent;             /* absolute pool index of the state before this tick */
	int8_t f, r, u;
	float yaw;
	int airSeen;
	float value;
	uint64_t key;
} edgeState;

static float chainGrowthMs( float d, float v ) {
	float k = 200000.0f;
	if ( d < 0.0f ) d = 0.0f;
	if ( v < 320.0f ) v = 320.0f;
	return ( powf( 1.5f * k * d + v * v * v, 2.0f / 3.0f ) - v * v ) / k * 1000.0f;
}

/* The edge's local score: the time spent plus the growth-model time to the
 * aim from where the child is, with its own speed. A landing 50 units short
 * at 800 ups beats one 200 short at 900; both beat standing still. */
static float chainLocalValue( const chain *c, int aimIdx, const simPlayer *p, int ticks ) {
	float a = chainProject( c, aimIdx - 2, aimIdx + 20, p->ps.origin, NULL );
	float d;
	if ( a < 0.0f ) a = c->wp[aimIdx].arc;
	d = c->wp[aimIdx].arc - a;
	return ticks * ( float )simStepMs + chainGrowthMs( d, simXY( &p->ps ) );
}

static uint64_t edgeKey( const simPlayer *p ) {
	const playerState_t *ps = &p->ps;
	float spd = simXY( ps );
	float hd = atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f / ( float )M_PI + 360.0f;
	uint64_t k = 0;
	k = k * 4099u + ( uint64_t )( int64_t )floorf( ps->origin[0] / 12.0f );
	k = k * 4099u + ( uint64_t )( int64_t )floorf( ps->origin[1] / 12.0f );
	k = k * 1031u + ( uint64_t )( int64_t )floorf( ps->origin[2] / 16.0f );
	k = k * 521u + ( uint64_t )( spd / 6.0f );
	k = k * 257u + ( uint64_t )( hd / 2.0f );
	k = k * 67u + ( uint64_t )( int64_t )floorf( ps->velocity[2] / 16.0f );
	k = k * 3u + ( uint64_t )( simGrounded( ps ) ? 1 : 0 );
	return k;
}

static int edgeItemCmp( const void *a, const void *b ) {
	const chainItem *x = a, *y = b;
	if ( x->value < y->value ) return -1;
	if ( x->value > y->value ) return 1;
	return x->idx - y->idx;
}

/* A landing the chain accepts: the aim's floor, the floor the edge
 * launched from, or a floor the near waypoints name. The mini-beam prices
 * a landing off that set as a divergence, so an edge that falls to the
 * canyon floor does not look fast just because it flew far. */
static int chainPlatOk( const chain *c, const chainNode *from, int aimIdx, int plat ) {
	int k;
	if ( plat < 0 ) return 0;
	if ( aimIdx >= c->nWp ) return 1;
	if ( c->wp[aimIdx].plat < 0 ) return 1;
	if ( plat == c->wp[aimIdx].plat ) return 1;
	if ( plat == from->standPlat ) return 1;
	for ( k = aimIdx; k < c->nWp && k < aimIdx + 12; k++ )
		if ( c->wp[k].plat == plat ) return 1;
	return 0;
}

/* The mini-beam: returns 2 when the edge reached the finish, 1 on a
 * landing, 0 when no hop came down on a floor. */
static int chainRollBeam( const chain *c, const chainNode *from, float aimX, float aimY,
	int aimIdx, chainNode *out ) {
	const simWorld *w = c->pw->w;
	edgeState *pool, *scratch;
	int blockStart[CHAIN_TICK_CAP + 2];
	int prevCount, t, i;
	edgeState bestLand, bestTerm;
	int haveLand = 0, haveTerm = 0;
	int termMs = -1;
	int maxT = CHAIN_TICK_CAP;
	static int dbgRoll;
	int dbg = getenv( "PUFFLING_CHAIN_DEBUG" ) != NULL && dbgRoll < 6;

	if ( from->standPlat >= 0 && from->standPlat < c->pw->nPlats )
		__builtin_prefetch( &c->pw->plats[from->standPlat], 0, 1 );
	if ( from->wp >= 0 && from->wp < c->nWp )
		__builtin_prefetch( &c->wp[from->wp], 0, 1 );
	__builtin_prefetch( &c->pw->edges[0], 0, 1 );
	if ( dbg ) {
		printf( "edge roll from %.0f %.0f %.0f spd %.0f aim %.0f %.0f idx %d stand %d\n",
			from->state.ps.origin[0], from->state.ps.origin[1], from->state.ps.origin[2],
			simXY( &from->state.ps ), aimX, aimY, aimIdx, from->standPlat );
	}
	out->cmds = NULL;
	out->nCmds = 0;
	out->finished = 0;
	out->landPlat = -1;
	out->walls = 0;
	out->wallLoss = 0.0f;
	pool = malloc( sizeof( edgeState ) * ( CHAIN_TICK_CAP + 1 ) * EDGE_WIDTH );
	scratch = malloc( sizeof( edgeState ) * ( EDGE_WIDTH * EDGE_ACTIONS + 4 ) );
	if ( !pool || !scratch ) {
		free( pool );
		free( scratch );
		return 0;
	}
	memset( &bestLand, 0, sizeof( bestLand ) );
	memset( &bestTerm, 0, sizeof( bestTerm ) );
	memset( &pool[0], 0, sizeof( pool[0] ) );
	pool[0].p = from->state;
	pool[0].parent = -1;
	pool[0].airSeen = !simGrounded( &from->state.ps );
	blockStart[0] = 0;
	prevCount = 1;

	for ( t = 0; t < maxT && prevCount > 0; t++ ) {
		int qn = 0, kept = 0;
		int nextStart = blockStart[t] + prevCount;
		for ( i = 0; i < prevCount; i++ ) {
			edgeState *s = &pool[blockStart[t] + i];
			const playerState_t *ps = &s->p.ps;
			float bearing = atan2f( aimY - ps->origin[1], aimX - ps->origin[0] ) * 180.0f / ( float )M_PI;
			float spd = simXY( ps );
			float vhd = spd > 1.0f ? atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f / ( float )M_PI
				: bearing;
			int grounded = simGrounded( ps );
			int jumpOk = 0, presOk = 0;
			int side, oi, jv, nJv;
			static const float offs[EDGE_OFFS] = { -45.0f, -22.0f, 0.0f, 22.0f, 45.0f };
			if ( grounded ) {
				vec3_t n;
				jumpOk = !( ps->pm_flags & PMF_JUMP_HELD );
				if ( jumpOk && searchGroundPlane( w, ps, n ) && searchSlopeRedirect( ps, n ) > 270.0f )
					jumpOk = 0;
			} else if ( ps->velocity[2] < 0.0f ) {
				vec3_t n;
				if ( searchLandingPlane( w, ps, 3, n ) && searchSlopeRedirect( ps, n ) <= 270.0f )
					presOk = 1;
			}
			for ( side = -1; side <= 1; side += 2 )
				for ( oi = 0; oi < EDGE_OFFS; oi++ )
					for ( jv = 0; jv < 2; jv++ ) {
						{
							const char *fs = getenv( "PUFFLING_CHAIN_SIDE" );
							const char *fo = getenv( "PUFFLING_CHAIN_OFF" );
							if ( fs && atoi( fs ) != side ) continue;
							if ( fo && fabsf( ( float )atof( fo ) - offs[oi] ) > 1.0f ) continue;
						}
						edgeState *kid = &scratch[qn];
						simCmd cmd;
						float heading, err, yaw;
						int up;
						if ( jv == 1 && !( grounded ? jumpOk : presOk ) ) continue;
						heading = bearing + side * offs[oi];
						err = chainAngNorm( heading - vhd );
						if ( grounded ) {
							up = jv ? 127 : 0;
							if ( fabsf( err ) > 35.0f ) yaw = heading - side * 45.0f;
							else yaw = searchAnalyticYaw( ps, side, heading );
						} else {
							up = jv ? 127 : 0;
							if ( spd < 340.0f || fabsf( err ) > 60.0f ) yaw = heading - side * 45.0f;
							else yaw = chainBoundaryYaw( ps, side, heading, up != 0 );
						}
						/* the bias is on the view, the way the tick beam
						 * spends it: a held heading is a bias opposite the
						 * gain angle, and a sweep is one tick's bias */
						yaw += side * offs[oi];
						*kid = *s;
						kid->parent = blockStart[t] + i;
						kid->f = 127;
						kid->r = ( int8_t )( -side * 127 );
						kid->u = ( int8_t )up;
						kid->yaw = yaw;
						memset( &cmd, 0, sizeof( cmd ) );
						cmd.forward = 127;
						cmd.right = -side * 127;
						cmd.up = up;
						cmd.yaw = yaw;
						simStep( w, &kid->p, &cmd );
						if ( kid->p.dead ) continue;
						if ( kid->p.finished ) {
							int run = simRunTimeMs( &kid->p );
							if ( run > 0 && ( !haveTerm || run < termMs ) ) {
								haveTerm = 1;
								termMs = run;
								bestTerm = *kid;
							}
							continue;
						}
						if ( !simGrounded( &kid->p.ps ) ) kid->airSeen = 1;
						if ( kid->airSeen && t >= 1 && simGrounded( &kid->p.ps ) ) {
							float v = chainLocalValue( c, aimIdx, &kid->p, t + 1 );
							if ( dbg ) printf( "  aim %.0f %.0f t %2d land plat %2d %.0f %.0f %.0f spd %.0f v %.0f ok %d\n", aimX, aimY, t + 1,
								chainStandPlat( c, &kid->p ), kid->p.ps.origin[0], kid->p.ps.origin[1],
								kid->p.ps.origin[2], simXY( &kid->p.ps ), v,
								chainPlatOk( c, from, aimIdx, chainStandPlat( c, &kid->p ) ) );
							if ( !chainPlatOk( c, from, aimIdx, chainStandPlat( c, &kid->p ) ) )
								v += 1000000.0f;
							if ( !haveLand || v < bestLand.value ) {
								haveLand = 1;
								bestLand = *kid;
								bestLand.value = v;
								bestLand.key = edgeKey( &kid->p );
							}
							continue;
						}
						if ( !kid->airSeen && grounded && t >= CHAIN_RUN_TICKS * 3 - 1 && !jv ) {
							float v = chainLocalValue( c, aimIdx, &kid->p, t + 1 );
							if ( !chainPlatOk( c, from, aimIdx, chainStandPlat( c, &kid->p ) ) )
								v += 1000000.0f;
							if ( !haveLand || v < bestLand.value ) {
								haveLand = 1;
								bestLand = *kid;
								bestLand.value = v;
								bestLand.key = edgeKey( &kid->p );
							}
							continue;
						}
						{
							float dx = kid->p.ps.origin[0] - aimX, dy = kid->p.ps.origin[1] - aimY;
							if ( !kid->airSeen && grounded && dx * dx + dy * dy < 40.0f * 40.0f && !jv ) {
								float v = chainLocalValue( c, aimIdx, &kid->p, t + 1 );
								if ( !chainPlatOk( c, from, aimIdx, chainStandPlat( c, &kid->p ) ) )
									v += 1000000.0f;
								if ( !haveLand || v < bestLand.value ) {
									haveLand = 1;
									bestLand = *kid;
									bestLand.value = v;
									bestLand.key = edgeKey( &kid->p );
								}
								continue;
							}
						}
						kid->value = chainLocalValue( c, aimIdx, &kid->p, t + 1 );
						kid->key = edgeKey( &kid->p );
						qn++;
					}
		}
		if ( qn == 0 ) break;
		{
			chainItem *items = malloc( ( size_t )qn * sizeof( chainItem ) );
			for ( i = 0; i < qn; i++ ) {
				items[i].value = scratch[i].value;
				items[i].idx = i;
			}
			qsort( items, ( size_t )qn, sizeof( chainItem ), edgeItemCmp );
			blockStart[t + 1] = nextStart;
			for ( i = 0; i < qn && kept < EDGE_WIDTH; i++ ) {
				edgeState *kid = &scratch[items[i].idx];
				int dup = 0, k;
				for ( k = 0; k < kept; k++ )
					if ( pool[nextStart + k].key == kid->key ) { dup = 1; break; }
				if ( dup ) continue;
				pool[nextStart + kept] = *kid;
				kept++;
			}
			free( items );
		}
		prevCount = kept;
		if ( dbg && t < 26 ) {
			int k;
			printf( "  t %2d kept:", t + 1 );
			for ( k = 0; k < kept; k++ ) {
				const edgeState *e = &pool[nextStart + k];
				printf( " [%.0f %.0f %.0f %.0f v%.0f]", e->p.ps.origin[0], e->p.ps.origin[1],
					e->p.ps.origin[2], simXY( &e->p.ps ), e->value );
			}
			printf( "\n" );
		}
	}
	free( scratch );
	dbgRoll++;
	if ( haveTerm ) {
		/* the finish wins over any landing in this edge */
		edgeState at = bestTerm;
		int n = 0, k;
		chainCmd *rev = malloc( sizeof( chainCmd ) * ( CHAIN_TICK_CAP + 1 ) );
		while ( at.parent >= 0 ) {
			rev[n].f = at.f;
			rev[n].r = at.r;
			rev[n].u = at.u;
			rev[n].yaw = at.yaw;
			n++;
			at = pool[at.parent];
		}
		out->cmds = malloc( sizeof( chainCmd ) * ( n ? n : 1 ) );
		for ( k = 0; k < n; k++ ) out->cmds[k] = rev[n - 1 - k];
		out->nCmds = n;
		out->state = bestTerm.p;
		out->finished = 1;
		out->value = ( float )termMs;
		free( rev );
		free( pool );
		return 2;
	}
	if ( haveLand ) {
		edgeState at = bestLand;
		int n = 0, k;
		if ( dbg ) {
			int ids[CHAIN_TICK_CAP + 2], pn = 0, j;
			int atIdx = ( int )( &bestLand - &bestLand );
			(void)atIdx;
			{
				edgeState q = bestLand;
				ids[pn++] = -1;   /* the landing itself */
				while ( q.parent >= 0 && pn < CHAIN_TICK_CAP + 1 ) {
					ids[pn++] = q.parent;
					q = pool[q.parent];
				}
			}
			printf( "  path (%d steps):", pn - 1 );
			for ( j = pn - 1; j >= 0; j-- ) {
				const simPlayer *q = ids[j] < 0 ? &bestLand.p : &pool[ids[j]].p;
				if ( ( ( pn - 1 - j ) % 4 ) != 0 && j != 0 ) continue;
				printf( " [%.0f %.0f %.0f %.0f]", q->ps.origin[0], q->ps.origin[1],
					q->ps.origin[2], simXY( &q->ps ) );
			}
			printf( "\n" );
		}
		chainCmd *rev = malloc( sizeof( chainCmd ) * ( CHAIN_TICK_CAP + 1 ) );
		while ( at.parent >= 0 ) {
			rev[n].f = at.f;
			rev[n].r = at.r;
			rev[n].u = at.u;
			rev[n].yaw = at.yaw;
			n++;
			at = pool[at.parent];
		}
		out->cmds = malloc( sizeof( chainCmd ) * ( n ? n : 1 ) );
		for ( k = 0; k < n; k++ ) out->cmds[k] = rev[n - 1 - k];
		out->nCmds = n;
		out->state = bestLand.p;
		out->landPlat = chainStandPlat( c, &bestLand.p );
		out->value = bestLand.value;
		free( rev );
		free( pool );
		return out->landPlat >= 0 ? 1 : 0;
	}
	free( pool );
	return 0;
}


/* A fixed-policy hop: one side, the clamp boundary, jump on the floor and
 * a pre-press before a landing. The mini-beam prunes by value a few ticks
 * in, and on a 16-unit catwalk a state that is one unit behind at tick 5
 * can still be the only one that lands on it; these deterministic paths
 * are kept as candidates beside the beam, so the reference line is never
 * lost to a near-tie. */
static int chainRollFixed( const chain *c, const chainNode *from, float aimX, float aimY,
	int sideFixed, chainNode *out ) {
	const simWorld *w = c->pw->w;
	simPlayer p = from->state;
	int t, airSeen = !simGrounded( &p.ps );
	int n = 0;
	out->cmds = malloc( ( size_t )CHAIN_TICK_CAP * sizeof( chainCmd ) );
	out->nCmds = 0;
	out->finished = 0;
	out->landPlat = -1;
	if ( !out->cmds ) return 0;
	for ( t = 0; t < CHAIN_TICK_CAP; t++ ) {
		const playerState_t *ps = &p.ps;
		float bearing = atan2f( aimY - ps->origin[1], aimX - ps->origin[0] ) * 180.0f / ( float )M_PI;
		float spd = simXY( ps );
		float vhd = spd > 1.0f ? atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f / ( float )M_PI
			: bearing;
		float err = chainAngNorm( bearing - vhd );
		int grounded = simGrounded( ps );
		int up, press;
		float yaw;
		simCmd cmd;
		if ( grounded ) {
			up = ( ps->pm_flags & PMF_JUMP_HELD ) ? 0 : 127;
			if ( up ) {
				vec3_t nn;
				if ( searchGroundPlane( w, ps, nn ) && searchSlopeRedirect( ps, nn ) > 270.0f )
					up = 0;
			}
			if ( fabsf( err ) > 35.0f ) yaw = bearing - sideFixed * 45.0f;
			else yaw = searchAnalyticYaw( ps, sideFixed, bearing );
		} else {
			vec3_t nn;
			int near = searchLandingPlane( w, ps, 3, nn );
			int ride = near && searchSlopeRedirect( ps, nn ) > 270.0f;
			press = ps->velocity[2] < 0.0f && near && !ride ? 1 : 0;
			up = press ? 127 : 0;
			if ( spd < 340.0f || fabsf( err ) > 60.0f ) yaw = bearing - sideFixed * 45.0f;
			else yaw = chainBoundaryYaw( ps, sideFixed, bearing, press );
		}
		memset( &cmd, 0, sizeof( cmd ) );
		cmd.forward = 127;
		cmd.right = -sideFixed * 127;
		cmd.up = up;
		cmd.yaw = yaw;
		simStep( w, &p, &cmd );
		out->cmds[n].f = 127;
		out->cmds[n].r = ( int8_t )( -sideFixed * 127 );
		out->cmds[n].u = ( int8_t )up;
		out->cmds[n].yaw = yaw;
		n++;
		if ( p.dead ) {
			free( out->cmds );
			out->cmds = NULL;
			out->nCmds = 0;
			return 0;
		}
		if ( p.finished ) {
			out->state = p;
			out->nCmds = n;
			out->finished = 1;
			return 2;
		}
		if ( !simGrounded( &p.ps ) ) airSeen = 1;
		if ( airSeen && t >= 1 && simGrounded( &p.ps ) ) {
			out->state = p;
			out->nCmds = n;
			out->landPlat = chainStandPlat( c, &p );
			return out->landPlat >= 0 ? 1 : 0;
		}
		if ( p.ps.origin[2] < from->state.ps.origin[2] - 4000.0f ) break;
	}
	free( out->cmds );
	out->cmds = NULL;
	out->nCmds = 0;
	return 0;
}

/* The edge: the mini-beam plus the fixed-side reference hops. The best
 * landing by the local value wins, with the platform check priced in. */
static int chainRoll( const chain *c, const chainNode *from, float aimX, float aimY,
	int aimIdx, chainNode *out ) {
	chainNode beam, fix;
	int rb, rf, s;
	memset( &beam, 0, sizeof( beam ) );
	memset( &fix, 0, sizeof( fix ) );
	rb = chainRollBeam( c, from, aimX, aimY, aimIdx, &beam );
	rf = 0;
	for ( s = -1; s <= 1; s += 2 ) {
		chainNode f;
		int r;
		memset( &f, 0, sizeof( f ) );
		r = chainRollFixed( c, from, aimX, aimY, s, &f );
		if ( !f.cmds ) continue;
		if ( r == 2 ) {
			if ( rf != 2 || simRunTimeMs( &f.state ) < simRunTimeMs( &fix.state ) ) {
				if ( fix.cmds ) free( fix.cmds );
				fix = f;
				rf = 2;
			} else free( f.cmds );
			continue;
		}
		if ( r == 1 ) {
			float v = chainLocalValue( c, aimIdx, &f.state, f.nCmds );
			if ( !chainPlatOk( c, from, aimIdx, f.landPlat ) ) v += 1000000.0f;
			if ( f.cmds ) {
				if ( rf != 1 || v < fix.value ) {
					if ( fix.cmds ) free( fix.cmds );
					fix = f;
					fix.value = v;
					rf = 1;
				} else free( f.cmds );
			}
			continue;
		}
		free( f.cmds );
	}
	if ( getenv( "PUFFLING_CHAIN_DEBUG" ) )
		printf( "roll aim %.0f %.0f idx %d: beam r%d v%.0f land%d  fixed r%d v%.0f land%d\n",
			aimX, aimY, aimIdx, rb, beam.value, beam.landPlat, rf, fix.value, fix.landPlat );
	/* a finish beats a landing; between two finishes the earlier one wins */
	if ( rb == 2 || rf == 2 ) {
		chainNode *term = NULL;
		if ( rb == 2 && rf == 2 )
			term = simRunTimeMs( &beam.state ) <= simRunTimeMs( &fix.state ) ? &beam : &fix;
		else term = rb == 2 ? &beam : &fix;
		if ( term != &beam && beam.cmds ) free( beam.cmds );
		if ( term != &fix && fix.cmds ) free( fix.cmds );
		*out = *term;
		if ( term == &beam ) fix.cmds = NULL; else beam.cmds = NULL;
		return 2;
	}
	if ( rb == 1 || rf == 1 ) {
		chainNode *best = NULL;
		if ( rb == 1 && rf == 1 ) best = beam.value <= fix.value ? &beam : &fix;
		else best = rb == 1 ? &beam : &fix;
		if ( best != &beam && beam.cmds ) free( beam.cmds );
		if ( best != &fix && fix.cmds ) free( fix.cmds );
		*out = *best;
		return 1;
	}
	if ( beam.cmds ) free( beam.cmds );
	if ( fix.cmds ) free( fix.cmds );
	return 0;
}

/* ---- the beam ---- */

static chainNode *chainAlloc( chain *c ) {
	if ( c->nNodes == c->capNodes ) {
		if ( c->nNodes >= CHAIN_MAX_NODES ) return NULL;
		c->capNodes = c->capNodes ? c->capNodes * 2 : 4096;
		c->nodes = realloc( c->nodes, ( size_t )c->capNodes * sizeof( chainNode ) );
		if ( !c->nodes ) {
			fprintf( stderr, "platforms: out of memory for the chain\n" );
			exit( 1 );
		}
	}
	memset( &c->nodes[c->nNodes], 0, sizeof( chainNode ) );
	return &c->nodes[c->nNodes++];
}

static uint64_t chainKey( const chainNode *n ) {
	const playerState_t *ps = &n->state.ps;
	float spd = simXY( ps );
	float hd = atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f / ( float )M_PI + 360.0f;
	uint64_t k = 0;
	k = k * 4099u + ( uint64_t )n->wp;
	k = k * 4099u + ( uint64_t )( int64_t )floorf( ps->origin[0] / 12.0f );
	k = k * 4099u + ( uint64_t )( int64_t )floorf( ps->origin[1] / 12.0f );
	k = k * 1031u + ( uint64_t )( int64_t )floorf( ps->origin[2] / 16.0f );
	k = k * 521u + ( uint64_t )( spd / 6.0f );
	k = k * 257u + ( uint64_t )( hd / 2.0f );
	k = k * 67u + ( uint64_t )( int64_t )floorf( ps->velocity[2] / 16.0f );
	k = k * 3u + ( uint64_t )( simGrounded( ps ) ? 1 : 0 );
	return k;
}

/* The remaining time uses the same v^2 growth model the tick beam and
 * the route's run cost use: a state at 300 ups is not worth the same as
 * one at 900 even when they stand in the same place, which a plain
 * distance-to-go cannot see. */
static float chainValue( const chain *c, const chainNode *n ) {
	float t = 0.0f, d = -1.0f, v, k = 200000.0f, rem;
	if ( n->state.started )
		t = ( float )( n->state.steps - n->state.startStep ) * simStepMs;
	if ( c->pw->nav ) {
		d = navCostToGo( ( const navGraph * )c->pw->nav, n->state.started ? 1 : 0,
			n->state.ps.origin );
		if ( d >= 0.0f && !n->state.started ) d += c->leg1Start;
	}
	if ( d < 0.0f ) {
		float a = chainProject( c, n->wp - 2, n->wp + 16, n->state.ps.origin, NULL );
		if ( a < 0.0f ) a = c->wp[n->wp].arc;
		d = c->wp[c->nWp - 1].arc - a;
		if ( d < 0.0f ) d = 0.0f;
	}
	v = simXY( &n->state.ps );
	if ( v < 320.0f ) v = 320.0f;
	rem = ( powf( 1.5f * k * d + v * v * v, 2.0f / 3.0f ) - v * v ) / k;
	return t + rem * 1000.0f;
}

/* The aim points a hop may use: the waypoint, the next two when they are
 * on the same floor (a lookahead along a long floor), points beside the
 * waypoint on that floor, and the waypoint across a gap once the runner
 * stands at the launch point. Aiming past a floor transition from far
 * away is what sent the first ramp run into the y 7424 wall: the runner
 * flew to the next floor's landing point while still high above it. */
static int chainAims( const chain *c, const chainNode *n, float *aims, int cap ) {
	int wp = n->wp, nAims = 0, k;
	float px = n->state.ps.origin[0], py = n->state.ps.origin[1];
	if ( wp >= c->nWp ) return 0;
	aims[nAims * 2] = c->wp[wp].x;
	aims[nAims * 2 + 1] = c->wp[wp].y;
	nAims++;
	for ( k = 1; k <= 2 && wp + k < c->nWp && nAims < cap; k++ ) {
		if ( c->wp[wp + k].plat != c->wp[wp].plat ) break;
		aims[nAims * 2] = c->wp[wp + k].x;
		aims[nAims * 2 + 1] = c->wp[wp + k].y;
		nAims++;
	}
	if ( wp + 1 < c->nWp && c->wp[wp + 1].plat != c->wp[wp].plat
		&& n->standPlat >= 0 && c->wp[wp].plat == n->standPlat ) {
		float dx = px - c->wp[wp].x, dy = py - c->wp[wp].y;
		if ( dx * dx + dy * dy < 140.0f * 140.0f && nAims < cap ) {
			aims[nAims * 2] = c->wp[wp + 1].x;
			aims[nAims * 2 + 1] = c->wp[wp + 1].y;
			nAims++;
		}
	}
	{
		/* aim points a little past the waypoint along the route's own
		 * direction: a short ledge or a thin catwalk is hit by keeping
		 * the heading, and aiming exactly at the near edge turns the
		 * runner early and lands short of it */
		int nx = wp + 1 < c->nWp ? wp + 1 : wp;
		float dx = c->wp[nx].x - c->wp[wp].x, dy = c->wp[nx].y - c->wp[wp].y;
		float len = sqrtf( dx * dx + dy * dy );
		if ( len > 1.0f ) {
			static const float ahead[] = { 70.0f, 160.0f };
			int q;
			for ( q = 0; q < 2 && nAims < cap; q++ ) {
				aims[nAims * 2] = c->wp[wp].x + dx / len * ahead[q];
				aims[nAims * 2 + 1] = c->wp[wp].y + dy / len * ahead[q];
				nAims++;
			}
		}
	}
	{
		int nx = wp + 1 < c->nWp ? wp + 1 : wp;
		float dx = c->wp[nx].x - c->wp[wp].x, dy = c->wp[nx].y - c->wp[wp].y;
		float len = sqrtf( dx * dx + dy * dy );
		if ( len > 1.0f ) {
			float sx = -dy / len * 56.0f, sy = dx / len * 56.0f;
			float probes[4];
			int q;
			probes[0] = c->wp[wp].x + sx; probes[1] = c->wp[wp].y + sy;
			probes[2] = c->wp[wp].x - sx; probes[3] = c->wp[wp].y - sy;
			for ( q = 0; q < 2 && nAims < cap; q++ ) {
				int cell = platLocate( c->pw, probes + q * 2 );
				if ( cell >= 0 && c->wp[wp].plat >= 0
					&& c->pw->cells[cell].plat == c->wp[wp].plat ) {
					aims[nAims * 2] = probes[q * 2];
					aims[nAims * 2 + 1] = probes[q * 2 + 1];
					nAims++;
				}
			}
		}
	}
	return nAims;
}

/* Where the next hop aims after a landing. Waypoints on the landing's own
 * floor that are already behind advance the aim; the first waypoint on the
 * next floor is kept as the gap target, and waypoints on another floor that
 * are behind are not crossed: the floor transition has to be flown, not
 * walked past on a different floor. */
static int chainNextWp( const chain *c, const chainNode *from, const chainNode *kid ) {
	int next = from->wp, seg = 0;
	float caught;
	if ( kid->landPlat < 0 ) return from->wp;
	caught = chainProject( c, from->wp - 2, from->wp + 16, kid->state.ps.origin, &seg );
	if ( caught < 0.0f ) return from->wp;
	while ( next + 1 < c->nWp && c->wp[next].arc <= caught + 24.0f )
		next++;
	return next;
}

/* Does the landing belong to the chain at this point? A landing on the
 * waypoint's floor, on the floor the hop launched from, or on any floor
 * the next waypoints mention is progress; anything else (the canyon floor
 * under the ledges, a hazard shelf, a wrong hall) is a divergence.
 * Before the timer starts the windup is free to touch whatever it likes. */
static int chainLands( const chain *c, const chainNode *from, int wp, int landPlat ) {
	int k;
	if ( !from->state.started ) return 1;
	if ( landPlat < 0 ) return 0;
	if ( wp >= c->nWp ) return 1;
	if ( c->wp[wp].plat < 0 ) return 1;                 /* the finish */
	if ( landPlat == c->wp[wp].plat ) return 1;
	if ( landPlat == from->standPlat ) return 1;
	for ( k = wp; k < c->nWp && k < wp + 12; k++ )
		if ( c->wp[k].plat == landPlat ) return 1;
	return 0;
}

/* Drop every node with no kept descendant, remap the parent links and
 * write the new layer's ids. Keeps the node array at the beam's size
 * instead of every roll it ever made. */
static void chainCompact( chain *c, const int *kept, int keptN ) {
	unsigned char *keep = calloc( ( size_t )c->nNodes, 1 );
	int *map = malloc( ( size_t )c->nNodes * sizeof( int ) );
	int i, nn = 0;
	for ( i = 0; i < keptN; i++ ) {
		int at;
		for ( at = kept[i]; at >= 0; at = c->nodes[at].parent ) keep[at] = 1;
	}
	for ( i = 0; i < c->nNodes; i++ ) map[i] = -1;
	for ( i = 0; i < c->nNodes; i++ ) {
		if ( !keep[i] ) {
			free( c->nodes[i].cmds );
			c->nodes[i].cmds = NULL;
			continue;
		}
		c->nodes[nn] = c->nodes[i];
		map[i] = nn;
		if ( c->nodes[nn].parent >= 0 ) c->nodes[nn].parent = map[c->nodes[nn].parent];
		nn++;
	}
	c->nNodes = nn;
	for ( i = 0; i < keptN; i++ ) c->next[i] = map[kept[i]];
	free( keep );
	free( map );
}

static int chainBest( chain *c, const plan *windup, simPlayer *entry, plan *out,
	int *outMs, int *outEdges ) {
	chainNode *root;
	int *kept = NULL, *items = NULL;
	int bestTerm = -1, bestRun = -1, layer = 0, i;
	chainItem *queue = NULL;
	int queueCap = 0;

	c->capNodes = 4096;
	c->nodes = malloc( ( size_t )c->capNodes * sizeof( chainNode ) );
	c->cur = malloc( ( size_t )( c->width + 1 ) * sizeof( int ) );
	c->next = malloc( ( size_t )( c->width * 64 + 1 ) * sizeof( int ) );
	kept = malloc( ( size_t )( c->width * 64 + 1 ) * sizeof( int ) );
	items = malloc( ( size_t )( c->width * 64 + 1 ) * sizeof( int ) );
	if ( !c->nodes || !c->cur || !c->next || !kept || !items ) {
		fprintf( stderr, "platforms: out of memory for the chain beam\n" );
		exit( 1 );
	}
	root = chainAlloc( c );
	root->state = *entry;
	root->standPlat = chainStandPlat( c, entry );
	root->landPlat = root->standPlat;
	root->parent = -1;
	{
		int seg = 0;
		float a = chainProject( c, 0, 16, entry->ps.origin, &seg );
		root->wp = 0;
		if ( a >= 0.0f )
			while ( root->wp + 1 < c->nWp && c->wp[root->wp].arc <= a + 32.0f ) root->wp++;
	}
	root->value = chainValue( c, root );
	c->cur[0] = 0;
	{
		int curCount = 1;
		if ( c->verbose )
			printf( "chain: root at %.0f %.0f %.0f, %.0f ups (%s), waypoint %d (%.0f %.0f)\n",
				entry->ps.origin[0], entry->ps.origin[1], entry->ps.origin[2], simXY( &entry->ps ),
				entry->started ? "timed" : "before the line", root->wp,
				c->wp[root->wp].x, c->wp[root->wp].y );
		for ( layer = 0; layer < c->maxEdges && curCount > 0; layer++ ) {
			int keptN = 0, qn = 0;
			if ( c->verbose > 1 )
				printf( "chain: expanding layer %d, %d nodes\n", layer, curCount );
			for ( i = 0; i < curCount; i++ ) {
				chainNode *from = &c->nodes[c->cur[i]];
				float aims[8];
				int nAims = chainAims( c, from, aims, 6 );
				int a;
				if ( from->finished ) {
					int run = simRunTimeMs( &from->state );
					if ( run > 0 && ( bestRun < 0 || run < bestRun ) ) {
						bestRun = run;
						bestTerm = c->cur[i];
					}
					continue;
				}
				for ( a = 0; a < nAims; a++ ) {
					chainNode *kid;
					int r;
					kid = chainAlloc( c );
					if ( !kid ) break;
					r = chainRoll( c, from, aims[a * 2], aims[a * 2 + 1], from->wp, kid );
					if ( !kid->cmds ) continue;
					if ( r == 0 ) {
						free( kid->cmds );
						kid->cmds = NULL;
						continue;
					}
					kid->parent = c->cur[i];
					kid->standPlat = chainStandPlat( c, &kid->state );
					kid->wp = chainNextWp( c, from, kid );
					if ( r == 1 && !chainLands( c, from, from->wp, kid->landPlat ) ) {
						free( kid->cmds );
						kid->cmds = NULL;
						continue;
					}
					kid->value = chainValue( c, kid );
					if ( kid->finished ) {
						int run = simRunTimeMs( &kid->state );
						if ( run > 0 && ( bestRun < 0 || run < bestRun ) ) {
							bestRun = run;
							bestTerm = ( int )( kid - c->nodes );
						}
						free( kid->cmds );
						kid->cmds = NULL;
						continue;
					}
					if ( qn == queueCap ) {
						queueCap = queueCap ? queueCap * 2 : 8192;
						queue = realloc( queue, ( size_t )queueCap * sizeof( chainItem ) );
					}
					queue[qn].value = kid->value;
					queue[qn].idx = ( int )( kid - c->nodes );
					qn++;
				}
			}
			if ( qn == 0 ) {
				if ( getenv( "PUFFLING_CHAIN_DEBUG" ) ) {
					for ( i = 0; i < curCount; i++ ) {
						chainNode *from = &c->nodes[c->cur[i]];
						float aims[8];
						int nAims = chainAims( c, from, aims, 6 );
						printf( "chain debug: node %d wp %d plat %d stand %d pos %.0f %.0f %.0f spd %.0f, %d aims\n",
							c->cur[i], from->wp, c->wp[from->wp].plat, from->standPlat,
							from->state.ps.origin[0], from->state.ps.origin[1],
							from->state.ps.origin[2], simXY( &from->state.ps ), nAims );
						{
							int a;
							for ( a = 0; a < nAims; a++ ) {
								chainNode kid;
								int r;
								memset( &kid, 0, sizeof( kid ) );
								r = chainRoll( c, from, aims[a * 2], aims[a * 2 + 1], from->wp, &kid );
								printf( "  aim %d (%.0f %.0f): r %d land %d",
									a, aims[a * 2], aims[a * 2 + 1], r, kid.landPlat );
							if ( r ) printf( " land %.0f %.0f %.0f spd %.0f ticks %d accept %d",
								kid.state.ps.origin[0], kid.state.ps.origin[1], kid.state.ps.origin[2],
								simXY( &kid.state.ps ), kid.nCmds,
								r == 2 ? 1 : chainLands( c, from, from->wp, kid.landPlat ) );
								printf( "\n" );
								free( kid.cmds );
							}
						}
					}
				}
				break;
			}
			qsort( queue, ( size_t )qn, sizeof( chainItem ), chainItemCmp );
			{
				uint64_t *seen = malloc( ( size_t )( c->width * 64 ) * sizeof( uint64_t ) );
				int seenN = 0;
				for ( i = 0; i < qn && keptN < c->width * 64; i++ ) {
					chainNode *kid = &c->nodes[queue[i].idx];
					uint64_t key = chainKey( kid );
					int dup = 0, s;
					if ( !kid->cmds ) continue;
					for ( s = 0; s < seenN; s++ )
						if ( seen[s] == key ) { dup = 1; break; }
					if ( dup ) { free( kid->cmds ); kid->cmds = NULL; continue; }
					seen[seenN++] = key;
					kept[keptN++] = queue[i].idx;
					if ( keptN >= c->width ) break;
				}
				free( seen );
			}
			if ( keptN == 0 ) break;
			chainCompact( c, kept, keptN );
			memcpy( c->cur, c->next, ( size_t )keptN * sizeof( int ) );
			curCount = keptN;
			if ( c->partialEdges > 0 && layer + 1 >= c->partialEdges ) {
				bestTerm = c->cur[0];
				break;
			}
			if ( c->verbose )
				printf( "chain: edge %d, %d kept, best %.0f ms at %.0f %.0f %.0f %.0f ups, wp %d/%d, run %d\n",
					layer + 1, keptN, queue[0].value,
					c->nodes[c->cur[0]].state.ps.origin[0], c->nodes[c->cur[0]].state.ps.origin[1],
					c->nodes[c->cur[0]].state.ps.origin[2], simXY( &c->nodes[c->cur[0]].state.ps ),
					c->nodes[c->cur[0]].wp, c->nWp, bestRun );
			if ( bestRun > 0 ) {
				int liveOk = 0;
				for ( i = 0; i < keptN; i++ )
					if ( c->nodes[c->cur[i]].value < ( float )bestRun ) { liveOk = 1; break; }
				if ( !liveOk ) break;
			}
		}
	}
	free( queue );
	free( kept );
	free( items );
	if ( bestTerm < 0 ) return 0;
	{
		int ids[CHAIN_MAX_EDGES + 8], n = 0, at = bestTerm;
		plan chainPlan;
		memset( &chainPlan, 0, sizeof( chainPlan ) );
		while ( at >= 0 && n < ( int )( sizeof( ids ) / sizeof( ids[0] ) ) ) {
			ids[n++] = at;
			at = c->nodes[at].parent;
		}
		for ( i = n - 1; i >= 0; i-- ) {
			chainNode *nd = &c->nodes[ids[i]];
			int k;
			for ( k = 0; k < nd->nCmds; k++ )
				planPush( &chainPlan, 1, nd->cmds[k].f, nd->cmds[k].r, nd->cmds[k].u,
					nd->cmds[k].yaw, 0.0f, 0 );
		}
		{
			int r, k;
			for ( r = 0; r < windup->count; r++ )
				for ( k = 0; k < windup->rows[r].ticks; k++ ) {
					simCmd cmd;
					planRowCmd( &windup->rows[r], k, &cmd );
					planPush( out, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, cmd.pitch, cmd.attack );
				}
		}
		for ( i = 0; i < chainPlan.count; i++ )
			planPush( out, 1, ( int )chainPlan.rows[i].f0, ( int )chainPlan.rows[i].r0,
				( int )chainPlan.rows[i].u0, chainPlan.rows[i].yaw0, 0.0f, 0 );
		planFree( &chainPlan );
		*outMs = bestRun;
		*outEdges = n - 1;
	}
	return 1;
}

void platChainDefaults( platChainCfg *c ) {
	memset( c, 0, sizeof( *c ) );
	c->width = 48;
	c->maxEdges = 96;
	c->maxTicks = 4000;
	c->windupTicks = 250;
	c->partialEdges = 0;
	c->seed = NULL;
	c->seedTicks = 0;
	c->ruler = NULL;
	c->sweep = 0;
	c->goalPlat = -1;
	c->hasGoalPoint = 0;
	c->maxSpeed = 1600.0f;
	c->verbose = 1;
}

int platChain( platWorld *pw, const platChainCfg *cfg, const char *planOut, const char *reportOut ) {
	chain c;
	plan windup, out;
	simPlayer entry;
	int i, ms = -1, edges = 0;
	int ok;

	(void )reportOut;
	memset( &windup, 0, sizeof( windup ) );
	memset( &out, 0, sizeof( out ) );
	platCacheAdvise( pw, 1 );
	simInitPlayer( pw->w, &entry );
	if ( cfg->seed && cfg->seedTicks > 0 ) {
		plan sp = planParse( cfg->seed );
		int done = 0, r, k;
		for ( r = 0; r < sp.count && done < cfg->seedTicks; r++ )
			for ( k = 0; k < sp.rows[r].ticks && done < cfg->seedTicks; k++, done++ ) {
				simCmd cmd;
				planRowCmd( &sp.rows[r], k, &cmd );
				simStep( pw->w, &entry, &cmd );
				planPush( &windup, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, cmd.pitch, cmd.attack );
			}
		planFree( &sp );
		printf( "chain: seeded from %s after %d ticks at %.0f %.0f, %.0f ups, started %d\n",
			cfg->seed, done, entry.ps.origin[0], entry.ps.origin[1], simXY( &entry.ps ), entry.started );
		if ( !pw->hasRouteFrom ) {
			pw->hasRouteFrom = 1;
			pw->routeFrom[0] = entry.ps.origin[0];
			pw->routeFrom[1] = entry.ps.origin[1];
			pw->routeFromSpeed = simXY( &entry.ps );
			pw->routeFromZ = entry.ps.origin[2];
			pw->hasRouteFromZ = 1;
			pw->hasRouteFromHeading = pw->routeFromSpeed > 1.0f;
			pw->routeFromHeading = ( float )( atan2f( entry.ps.velocity[1], entry.ps.velocity[0] ) * 180.0 / M_PI );
		}
	} else if ( cfg->windupTicks > 0 ) {
		float dirX, dirY, gateX, gateY;
		float cx = ( pw->w->startMins[0] + pw->w->startMaxs[0] ) * 0.5f;
		float cy = ( pw->w->startMins[1] + pw->w->startMaxs[1] ) * 0.5f;
		dirX = cx - pw->w->spawnOrigin[0];
		dirY = cy - pw->w->spawnOrigin[1];
		{
			float l = sqrtf( dirX * dirX + dirY * dirY );
			if ( l < 1.0f ) { dirX = 0.0f; dirY = 1.0f; }
			else { dirX /= l; dirY /= l; }
		}
		gateX = cx + dirX * 140.0f;
		gateY = cy + dirY * 140.0f;
		if ( searchPrestart( pw->w, gateX, gateY, 0.0f, 0.0f, dirX, dirY, 96,
			cfg->windupTicks, &windup, &entry ) > 0 ) {
			printf( "chain: windup crosses at %.0f ups, %.0f %.0f, %d ticks\n",
				simXY( &entry.ps ), entry.ps.origin[0], entry.ps.origin[1], windup.count );
		} else {
			fprintf( stderr, "chain: no windup crossed the start line; chaining from the spawn\n" );
			memset( &windup, 0, sizeof( windup ) );
			simInitPlayer( pw->w, &entry );
		}
		if ( !pw->hasRouteFrom ) {
			pw->hasRouteFrom = 1;
			pw->routeFrom[0] = entry.ps.origin[0];
			pw->routeFrom[1] = entry.ps.origin[1];
			pw->routeFromSpeed = simXY( &entry.ps );
			pw->routeFromZ = entry.ps.origin[2];
			pw->hasRouteFromZ = 1;
			pw->routeFromHeading = ( float )( atan2f( entry.ps.velocity[1], entry.ps.velocity[0] ) * 180.0 / M_PI );
			pw->hasRouteFromHeading = pw->routeFromSpeed > 1.0f;
		}
	}

	if ( !cfg->ruler && !cfg->sweep && ( !pw->route || pw->routeLen <= 0 ) ) {
		if ( platRoute( pw, NULL, NULL ) < 0 ) {
			fprintf( stderr, "platforms: the chain needs a route and the route search failed\n" );
			return -1;
		}
	}
	memset( &c, 0, sizeof( c ) );
	c.pw = pw;
	c.width = cfg->width > 0 ? cfg->width : 48;
	c.maxEdges = cfg->maxEdges > 0 ? cfg->maxEdges : 96;
	c.maxTicks = cfg->maxTicks > 0 ? cfg->maxTicks : 4000;
	c.partialEdges = cfg->partialEdges;
	c.verbose = cfg->verbose;
	c.ruler = cfg->ruler;
	c.sweep = cfg->sweep;
	c.goalPlat = cfg->goalPlat;
	for ( i = 0; i < 3; i++ ) c.goalPoint[i] = cfg->goalPoint[i];
	c.hasGoalPoint = cfg->hasGoalPoint;
	c.maxSpeed = cfg->maxSpeed > 0.0f ? cfg->maxSpeed : 1600.0f;
	c.seedPlat = chainStandPlat( &c, &entry );
	for ( i = 0; i < 3; i++ ) c.seedPos[i] = entry.ps.origin[i];
	if ( !chainBuildWaypoints( &c ) ) {
		fprintf( stderr, "platforms: the route line is too short to chain\n" );
		free( c.wp );
		return -1;
	}
	if ( pw->prm.useNav && !pw->nav ) {
		navParams np;
		navDefaults( &np );
		np.threads = pw->prm.threads;
		pw->nav = navOpen( pw->w, pw->w->name, &np );
		if ( pw->nav && navSolve( pw->nav, pw->w ) < 2 ) {
			navFree( pw->nav );
			pw->nav = NULL;
		}
	}
	if ( pw->nav ) {
		float center[3];
		for ( i = 0; i < 3; i++ )
			center[i] = i == 2 ? 0.0f
				: ( pw->w->startMins[i] + pw->w->startMaxs[i] ) * 0.5f;
		c.leg1Start = navCostToGo( ( const navGraph * )pw->nav, 1, center );
		if ( c.leg1Start < 0.0f ) c.leg1Start = 0.0f;
	}

	if ( !entry.started ) printf( "chain: the root is before the start line\n" );

	ok = chainBest( &c, &windup, &entry, &out, &ms, &edges );
	if ( ok ) {
		simPlayer q;
		int counts[SIM_CONTACT_CLASSES];
		simPlanInitPlayer( pw->w, &out, &q );
		simRunPlan( pw->w, &out, &q, NULL, NULL, NULL, 0 );
		{
			int run = simRunTimeMs( &q );
			simContactCounts( pw->w, &out, counts, NULL );
			printf( "chain: %d edges, %d rows, %d ms rolled", edges, out.count, run );
			if ( run != ms ) printf( " (the beam priced %d ms)", ms );
			printf( "\nchain: contacts" );
			for ( i = 0; i < SIM_CONTACT_CLASSES; i++ )
				if ( counts[i] ) printf( " %s %d", i == 0 ? "none" : i == 1 ? "floor" :
					i == 2 ? "ceiling" : i == 3 ? "step" : i == 4 ? "entity" :
					i == 5 ? "wall" : "graze", counts[i] );
			printf( "\n" );
			if ( run > 0 ) ms = run;
		}
		if ( planOut ) {
			planWrite( &out, planOut );
			printf( "chain: wrote %s (%d rows)\n", planOut, out.count );
		}
	} else {
		printf( "chain: no complete chain from the root to the finish\n" );
	}
	planFree( &windup );
	planFree( &out );
	for ( i = 0; i < c.nNodes; i++ ) free( c.nodes[i].cmds );
	free( c.nodes );
	free( c.cur );
	free( c.next );
	free( c.wp );
	return ok ? ms : -1;
}
