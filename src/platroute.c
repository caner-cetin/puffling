/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Flights and the route over the platform graph.
 *
 * A flight is the real movement code: the runner stands on a site's cell
 * with a horizontal speed along a heading, jumps (or, in the fall modes,
 * is already a unit in the air, the way a hop chain crosses an edge) and
 * strafes toward a target heading until it lands. The landing is
 * whatever cell the pmove came down on, with the speed and heading the
 * pmove left; walls and ceilings it touched on the way are counted and
 * their speed loss is in the arrival speed. Nothing here models a jump.
 *
 * The route is A* over (site, speed, heading) with game time as cost.
 * Two kinds of move:
 *   flight  the memoized pmove arc from the site, at the state's heading
 *           and speed (or slower: ground ticks brake 19% each), or at
 *           320 in any direction after braking on the ground
 *   run     a straight hop chain across the same platform, priced the
 *           way the tick beam prices distance (v^2 grows by k per second
 *           in the air); a turn sharper than the air turn radius allows
 *           at that speed brakes first, and low headroom caps it at 320
 * The heuristic is the Recast cost-to-go divided by a top speed, so the
 * search knows the course's shape without a ruler. */
#include "platpriv.h"
#include "search.h"
#include "nav.h"
#include "xalloc.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <pthread.h>

extern thread_local int cmStamp;

static const float speedLadder[] = {
	320, 400, 480, 560, 640, 720, 800, 900, 1000, 1100, 1200, 1350, 1500, 1650, 1800, 2000, 2250, 2500
};
#define NSPEED ( int )( sizeof( speedLadder ) / sizeof( speedLadder[0] ) )
#define FLIGHT_HEADINGS 32
#define STATE_HEADINGS 16
static const float steerOff[] = { 0.0f, 45.0f, -45.0f, 90.0f, -90.0f };
#define NSTEER 5
#define NMODE ( 2 * NSTEER )
#define FLIGHT_TICKS 160
#define TICK ( simStepMs / 1000.0f )
#define FRICTION_KEEP 0.808f      /* 1 - 6 * 0.032: a ground tick above stopspeed */

static int headBucket( float hd, int n );

int platSpeedCount( void ) { return NSPEED; }
float platSpeed( int i ) { return speedLadder[i]; }
int platModeCount( void ) { return NMODE; }
int platFlightHeadings( void ) { return FLIGHT_HEADINGS; }
const char *platModeName( int mode ) {
	static const char *names[NMODE] = {
		"jump", "jump left45", "jump right45", "jump left90", "jump right90",
		"fall", "fall left45", "fall right45", "fall left90", "fall right90"
	};
	return mode >= 0 && mode < NMODE ? names[mode] : "?";
}

static float angNorm( float a ) {
	while ( a > 180.0f ) a -= 360.0f;
	while ( a <= -180.0f ) a += 360.0f;
	return a;
}

static float velHeading( const playerState_t *ps ) {
	return atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f / ( float )M_PI;
}

void platFly( const platWorld *pw, int site, int heading, int speedIdx, int mode, platFlight *out,
	float (*track)[3], int trackCap, int *trackCount ) {	const platCell *c = &pw->cells[pw->sites[site].cell];
	float H = heading * 360.0f / FLIGHT_HEADINGS, v = speedLadder[speedIdx];
	float rad = H * ( float )M_PI / 180.0f, target;
	int jump = mode < NSTEER, k, alt = 1, n = 0;
	simPlayer p;
	memset( out, 0, sizeof( *out ) );
	out->site = site;
	out->heading = ( short )heading;
	out->speedIdx = ( short )speedIdx;
	out->mode = ( short )mode;
	out->landCell = -1;
	out->finishTick = -1;
	out->wallFace = -1;
	target = H + steerOff[mode % NSTEER];
	memset( &p, 0, sizeof( p ) );
	p.ps.pm_type = PM_NORMAL;
	p.ps.origin[0] = c->x;
	p.ps.origin[1] = c->y;
	p.ps.origin[2] = c->z + ( jump ? 0.0f : 1.0f );
	p.ps.velocity[0] = cosf( rad ) * v;
	p.ps.velocity[1] = sinf( rad ) * v;
	p.ps.speed = 320;
	p.ps.gravity = 800;
	p.ps.stats[STAT_HEALTH] = 100;
	p.ps.groundEntityNum = jump ? ENTITYNUM_WORLD : ENTITYNUM_NONE;
	p.ps.viewangles[YAW] = H;
	p.trigSteps = -1;
	p.started = qtrue;
	p.startStep = 0;
	for ( k = 0; k < FLIGHT_TICKS; k++ ) {
		simCmd cmd;
		float err = angNorm( target - velHeading( &p.ps ) );
		int side = fabsf( err ) < 1.0f ? alt : err > 0 ? 1 : -1;
		alt = -alt;
		memset( &cmd, 0, sizeof( cmd ) );
		cmd.yaw = searchAnalyticYaw( &p.ps, side, H );
		cmd.forward = 127;
		cmd.right = -side * 127;
		cmd.up = jump && k == 0 ? 127 : 0;
		simStep( pw->w, &p, &cmd );
		if ( track && n < trackCap ) {
			VectorCopy( p.ps.origin, track[n] );
			n++;
		}
		if ( simStepContact.hit ) {
			if ( simStepContact.cls == SIM_CONTACT_WALL ) {
				out->walls++;
				out->wallLoss += simStepContact.loss;
			} else if ( simStepContact.cls == SIM_CONTACT_CEILING ) out->ceilings++;
		}
		if ( p.dead ) {
			out->dead = 1;
			out->ticks = ( short )( k + 1 );
			break;
		}
		if ( p.finished ) {
			out->finishTick = k + 1;
			out->ticks = ( short )( k + 1 );
			VectorCopy( p.ps.origin, out->landPos );
			out->landSpeed = simXY( &p.ps );
			out->landHeading = velHeading( &p.ps );
			break;
		}
		if ( ( k >= 1 || !jump ) && p.ps.groundEntityNum != ENTITYNUM_NONE ) {
			out->ticks = ( short )( k + 1 );
			VectorCopy( p.ps.origin, out->landPos );
			out->landSpeed = simXY( &p.ps );
			out->landHeading = velHeading( &p.ps );
			out->landCell = platLocate( pw, p.ps.origin );
			break;
		}
		if ( p.ps.origin[2] < c->z - 4000.0f ) break;
	}
	if ( trackCount ) *trackCount = n;
}

/* ---- wall turns ---- */

/* The face contact is at the runner's box side: the origin sits 15 units
 * along the face normal from the surface. */
#define WALL_BOX 15.0f

/* The flight core: any live state, steering at a point on the face, then
 * riding the tangent after the contact. `jump` presses jump on the first
 * command, for a launch off the floor; a mid-air state leaves it off. */
int platFlyWallFrom( const platWorld *pw, simPlayer start, int face, float aimT, int jump,
	platFlight *out, platWallTurn *wt, float (*track)[3], int trackCap, int *trackCount ) {
	const platFace *F = &pw->faces[face];
	float H = velHeading( &start.ps );
	float aimX = F->p0[0] + F->t[0] * aimT, aimY = F->p0[1] + F->t[1] * aimT;
	float outHeading = H;
	int k, alt = 1, n = 0, contacted = 0;
	simPlayer p = start;

	memset( out, 0, sizeof( *out ) );
	out->site = -1;
	out->speedIdx = -1;
	out->heading = ( short )headBucket( H, FLIGHT_HEADINGS );
	out->mode = 0;
	out->landCell = -1;
	out->finishTick = -1;
	out->wallFace = -1;
	memset( wt, 0, sizeof( *wt ) );
	wt->face = face;
	wt->aimT = aimT;
	wt->launchHeading = H;
	out->wallAimT = aimT;
	out->wallLaunchHeading = H;
	p.trigSteps = -1;
	for ( k = 0; k < FLIGHT_TICKS; k++ ) {
		simCmd cmd;
		float target = contacted ? outHeading : atan2f( aimY - p.ps.origin[1], aimX - p.ps.origin[0] ) * 180.0f / ( float )M_PI;
		float err = angNorm( target - velHeading( &p.ps ) );
		int side = fabsf( err ) < 1.0f ? alt : err > 0 ? 1 : -1;
		alt = -alt;
		memset( &cmd, 0, sizeof( cmd ) );
		cmd.yaw = searchAnalyticYaw( &p.ps, side, target );
		cmd.forward = 127;
		cmd.right = -side * 127;
		cmd.up = jump && k == 0 ? 127 : 0;
		simStep( pw->w, &p, &cmd );
		if ( track && n < trackCap ) {
			VectorCopy( p.ps.origin, track[n] );
			n++;
		}
		if ( simStepContact.hit ) {
			int cls = simStepContact.cls;
			if ( !contacted ) {
				if ( cls == SIM_CONTACT_WALL || cls == SIM_CONTACT_GRAZE ) {
					float nd = simStepContact.normal[0] * F->n[0] + simStepContact.normal[1] * F->n[1];
					if ( nd < 0.985f ) return 0;       /* a different wall first */
					if ( cls != SIM_CONTACT_WALL ) return 0;  /* too shallow to be a hit */
					{
						vec3_t surf;
						float h, ts, pre = simStepContact.preSpeed;
						surf[0] = simStepContact.origin[0] - F->n[0] * WALL_BOX;
						surf[1] = simStepContact.origin[1] - F->n[1] * WALL_BOX;
						surf[2] = simStepContact.origin[2];
						h = F->n[0] * surf[0] + F->n[1] * surf[1] - F->d;
						ts = ( surf[0] - F->p0[0] ) * F->t[0] + ( surf[1] - F->p0[1] ) * F->t[1];
						if ( getenv( "PUFFLING_WALL_DEBUG" ) )
							fprintf( stderr, "wall face %d tick %d: h %.1f ts %.1f z %.1f (face %.1f..%.1f) pre %.0f closing %.0f loss %.0f\n",
								face, k + 1, h, ts, surf[2], F->zmin, F->zmax, pre, simStepContact.closing, simStepContact.loss );
						if ( fabsf( h ) > 10.0f ) return 0;
						if ( ts < -24.0f || ts > F->span + 24.0f ) return 0;
						if ( surf[2] < F->zmin - 32.0f || surf[2] > F->zmax + 32.0f ) return 0;
						if ( k < 1 || pre < 250.0f ) return 0;
						contacted = 1;
						out->walls++;
						out->wallLoss += simStepContact.loss;
						out->wallFace = ( short )face;
						out->wallTick = ( short )( k + 1 );
						out->wallPmTime = ( short )simStepContact.pmTime;
						out->wallGrounded = ( short )( p.ps.groundEntityNum != ENTITYNUM_NONE );
						VectorCopy( simStepContact.origin, out->wallPos );
						VectorCopy( p.ps.velocity, out->wallVel );
						out->wallSpeed = simXY( &p.ps );
						out->wallHeading = velHeading( &p.ps );
						out->wallNormalSpeed = simStepContact.closing;
						{
							float share = simStepContact.closing / ( pre > 1.0f ? pre : 1.0f );
							if ( share > 1.0f ) share = 1.0f;
							if ( share < -1.0f ) share = -1.0f;
							out->wallAngle = asinf( share ) * 180.0f / ( float )M_PI;
						}
						wt->normalSpeed = simStepContact.closing;
						wt->loss = simStepContact.loss;
						wt->tick = k + 1;
						wt->pmTime = simStepContact.pmTime;
						wt->grounded = out->wallGrounded;
						VectorCopy( simStepContact.origin, wt->contactPos );
						VectorCopy( p.ps.velocity, wt->contactVel );
						wt->contactSpeed = out->wallSpeed;
						wt->contactHeading = out->wallHeading;
						{
							float share = simStepContact.closing / ( pre > 1.0f ? pre : 1.0f );
							if ( share > 1.0f ) share = 1.0f;
							if ( share < -1.0f ) share = -1.0f;
							wt->contactAngle = asinf( share ) * 180.0f / ( float )M_PI;
						}
						/* ride the tangent: the heading the wall left */
						outHeading = out->wallHeading;
						/* an outgoing state that is a stop is not a turn */
						{
							float tx = p.ps.velocity[0] - F->n[0] * ( p.ps.velocity[0] * F->n[0] + p.ps.velocity[1] * F->n[1] );
							float ty = p.ps.velocity[1] - F->n[1] * ( p.ps.velocity[0] * F->n[0] + p.ps.velocity[1] * F->n[1] );
							float tang = hypotf( tx, ty );
							if ( getenv( "PUFFLING_WALL_DEBUG" ) )
								fprintf( stderr, "  outgoing tangent %.0f (need %.0f), speed %.0f -> %.0f heading %.1f\n",
									tang, 0.2f * pre, pre, out->wallSpeed, out->wallHeading );
							if ( tang < 180.0f || tang < 0.2f * pre ) return 0;
						}
					}
				} else if ( cls == SIM_CONTACT_CEILING || cls == SIM_CONTACT_ENTITY ) {
					return 0;
				} else if ( cls == SIM_CONTACT_FLOOR || cls == SIM_CONTACT_STEP ) {
					if ( k >= 1 && p.ps.groundEntityNum != ENTITYNUM_NONE ) return 0;
				}
			} else if ( cls == SIM_CONTACT_WALL ) {
				out->walls++;
				out->wallLoss += simStepContact.loss;
			} else if ( cls == SIM_CONTACT_CEILING ) {
				out->ceilings++;
			}
		}
		if ( p.dead ) return 0;
		if ( p.finished ) {
			if ( !contacted ) return 0;
			out->finishTick = k + 1;
			out->ticks = ( short )( k + 1 );
			VectorCopy( p.ps.origin, out->landPos );
			out->landSpeed = simXY( &p.ps );
			out->landHeading = velHeading( &p.ps );
			if ( trackCount ) *trackCount = n;
			return 1;
		}
		if ( ( k >= 1 || !jump ) && p.ps.groundEntityNum != ENTITYNUM_NONE ) {
			out->ticks = ( short )( k + 1 );
			VectorCopy( p.ps.origin, out->landPos );
			out->landSpeed = simXY( &p.ps );
			out->landHeading = velHeading( &p.ps );
			out->landCell = platLocate( pw, p.ps.origin );
			if ( trackCount ) *trackCount = n;
			return contacted;
		}
		if ( p.ps.origin[2] < start.ps.origin[2] - 4000.0f ) break;
	}
	if ( trackCount ) *trackCount = n;
	return 0;
}

/* A deliberate wall turn from a standing site: jump and steer at the
 * face, keep the tangent after the contact. Returns 1 only when the
 * decisive contact was the face, the contact point is on its span and in
 * its height, the tangent survived, and the runner came down. */
int platFlyWall( const platWorld *pw, int site, int face, int speedIdx, float headingDeg, float aimT,
	platFlight *out, platWallTurn *wt, float (*track)[3], int trackCap, int *trackCount ) {
	const platCell *c = &pw->cells[pw->sites[site].cell];
	float rad = headingDeg * ( float )M_PI / 180.0f;
	float v = speedLadder[speedIdx];
	simPlayer p;
	int r;
	memset( &p, 0, sizeof( p ) );
	p.ps.pm_type = PM_NORMAL;
	p.ps.origin[0] = c->x;
	p.ps.origin[1] = c->y;
	p.ps.origin[2] = c->z;
	p.ps.velocity[0] = cosf( rad ) * v;
	p.ps.velocity[1] = sinf( rad ) * v;
	p.ps.speed = 320;
	p.ps.gravity = 800;
	p.ps.stats[STAT_HEALTH] = 100;
	p.ps.groundEntityNum = ENTITYNUM_WORLD;
	p.ps.viewangles[YAW] = headingDeg;
	p.started = qtrue;
	p.startStep = 0;
	r = platFlyWallFrom( pw, p, face, aimT, 1, out, wt, track, trackCap, trackCount );
	out->site = site;
	out->speedIdx = ( short )speedIdx;
	return r;
}

static long long flightKey( int site, int heading, int speedIdx, int mode ) {
	return ( ( ( long long )site * FLIGHT_HEADINGS + heading ) * NSPEED + speedIdx ) * NMODE + mode;
}

static void flightRehash( platWorld *pw, int cap ) {
	long long *keys = xmallocarray( ( size_t )cap, sizeof( long long ) );
	int *vals = xmallocarray( ( size_t )cap, sizeof( int ) ), i;
	for ( i = 0; i < cap; i++ ) keys[i] = -1;
	for ( i = 0; i < pw->fCap; i++ ) {
		if ( pw->fKeys[i] < 0 ) continue;
		{
			unsigned long long h = ( unsigned long long )pw->fKeys[i] * 0x9E3779B97F4A7C15ULL;
			int s = ( int )( h >> 24 ) & ( cap - 1 );
			while ( keys[s] >= 0 ) s = ( s + 1 ) & ( cap - 1 );
			keys[s] = pw->fKeys[i];
			vals[s] = pw->fVals[i];
		}
	}
	free( pw->fKeys );
	free( pw->fVals );
	pw->fKeys = keys;
	pw->fVals = vals;
	pw->fCap = cap;
}

int platLookupFlight( platWorld *pw, int site, int heading, int speedIdx, int mode ) {
	long long key = flightKey( site, heading, speedIdx, mode );
	unsigned long long h;
	int s;
	if ( pw->fCap == 0 || pw->nFlights * 2 >= pw->fCap ) flightRehash( pw, pw->fCap ? pw->fCap * 2 : 1 << 16 );
	h = ( unsigned long long )key * 0x9E3779B97F4A7C15ULL;
	s = ( int )( h >> 24 ) & ( pw->fCap - 1 );
	while ( pw->fKeys[s] >= 0 ) {
		if ( pw->fKeys[s] == key ) return pw->fVals[s];
		s = ( s + 1 ) & ( pw->fCap - 1 );
	}
	if ( pw->nFlights == pw->capFlights ) {
		pw->capFlights = pw->capFlights ? pw->capFlights * 2 : 4096;
		pw->flights = xreallocarray( pw->flights, ( size_t )pw->capFlights, sizeof( platFlight ) );
	}
	platFly( pw, site, heading, speedIdx, mode, &pw->flights[pw->nFlights], NULL, 0, NULL );
	pw->fKeys[s] = key;
	pw->fVals[s] = pw->nFlights;
	return pw->nFlights++;
}

/* ---- the sweep: the platform graph for the report and the picture ---- */

static const int sweepSpeeds[] = { 0, 4, 8, 12 };      /* 320, 640, 1000, 1500 */
static const int sweepModes[] = { 0, NSTEER };          /* jump, fall; straight */
#define SWEEP_PER_HEADING ( int )( ( sizeof( sweepSpeeds ) / sizeof( int ) ) * ( sizeof( sweepModes ) / sizeof( int ) ) )

typedef struct {
	platWorld *pw;
	int tid, threads;
	const int *sites;
	int nSites;
	platFlight *out;          /* nSites * FLIGHT_HEADINGS * SWEEP_PER_HEADING */
} sweepJob;

/* a heading leaves the platform when the floor 40 units along it is
 * not the same platform */
static int outward( const platWorld *pw, const platCell *c, int heading ) {
	float rad = heading * 2.0f * ( float )M_PI / FLIGHT_HEADINGS, o[3];
	int at;
	o[0] = c->x + cosf( rad ) * 40.0f;
	o[1] = c->y + sinf( rad ) * 40.0f;
	o[2] = c->z;
	at = platLocate( pw, o );
	return at < 0 || pw->cells[at].region != c->region;
}

static void *sweepWorker( void *arg ) {
	sweepJob *j = arg;
	int i, h, a, b;
	if ( j->tid > 0 ) cmStamp = ( j->tid + 1 ) << 28;
	for ( i = j->tid; i < j->nSites; i += j->threads ) {
		const platCell *c = &j->pw->cells[j->pw->sites[j->sites[i]].cell];
		for ( h = 0; h < FLIGHT_HEADINGS; h++ ) {
			int ok = outward( j->pw, c, h ), q = 0;
			for ( a = 0; a < ( int )( sizeof( sweepSpeeds ) / sizeof( int ) ); a++ )
				for ( b = 0; b < ( int )( sizeof( sweepModes ) / sizeof( int ) ); b++, q++ ) {
					platFlight *f = &j->out[( ( size_t )i * FLIGHT_HEADINGS + ( size_t )h ) * SWEEP_PER_HEADING + ( size_t )q];
					if ( !ok ) {
						memset( f, 0, sizeof( *f ) );
						f->landCell = -1;
						f->finishTick = -1;
						f->site = -1;
						continue;
					}
					platFly( j->pw, j->sites[i], h, sweepSpeeds[a], sweepModes[b], f, NULL, 0, NULL );
				}
		}
	}
	return NULL;
}

static int cmpEdge( const void *a, const void *b ) {
	const platEdge *x = a, *y = b;
	if ( x->from != y->from ) return x->from - y->from;
	return x->to - y->to;
}

/* the highest cell at or below a teleport destination; the destination
 * origin floats above the floor the game drops the player onto */
static int platCellBelow( const platWorld *pw, const float *o ) {
	int ix = ( int )floorf( ( o[0] - pw->x0 ) / pw->prm.cell );
	int iy = ( int )floorf( ( o[1] - pw->y0 ) / pw->prm.cell );
	int dx, dy, best = -1;
	float bz = -1e9f;
	for ( dy = -1; dy <= 1; dy++ )
		for ( dx = -1; dx <= 1; dx++ ) {
			int x = ix + dx, y = iy + dy, k;
			if ( x < 0 || y < 0 || x >= pw->nx || y >= pw->ny ) continue;
			for ( k = pw->colStart[y * pw->nx + x]; k < pw->colStart[y * pw->nx + x + 1]; k++ ) {
				const platCell *c = &pw->cells[k];
				if ( c->z <= o[2] + 8.0f && c->z > bz ) { bz = c->z; best = k; }
			}
		}
	return best;
}

void platSweep( platWorld *pw ) {
	int *sites, n = 0, i, t, threads = pw->prm.threads > 0 ? pw->prm.threads : 1;
	size_t total;
	platFlight *out;
	sweepJob jobs[64];
	pthread_t tid[64];
	int cap = 1 << 12;
	long long *keys;
	int *vals;
	if ( threads > 64 ) threads = 64;
	sites = xmallocarray( ( size_t )pw->nSites, sizeof( int ) );
	for ( i = 0; i < pw->nSites; i++ )
		if ( pw->sites[i].launch ) sites[n++] = i;
	total = ( size_t )n * FLIGHT_HEADINGS * SWEEP_PER_HEADING;
	out = xmallocarray( total ? total : 1, sizeof( platFlight ) );
	for ( t = 0; t < threads; t++ ) {
		jobs[t].pw = pw;
		jobs[t].tid = t;
		jobs[t].threads = threads;
		jobs[t].sites = sites;
		jobs[t].nSites = n;
		jobs[t].out = out;
	}
	for ( t = 1; t < threads; t++ ) pthread_create( &tid[t], NULL, sweepWorker, &jobs[t] );
	sweepWorker( &jobs[0] );
	for ( t = 1; t < threads; t++ ) pthread_join( tid[t], NULL );

	/* aggregate in launch order: deterministic whatever the threads did */
	keys = xmallocarray( ( size_t )cap, sizeof( long long ) );
	vals = xmallocarray( ( size_t )cap, sizeof( int ) );
	for ( i = 0; i < cap; i++ ) keys[i] = -1;
	free( pw->edges );
	pw->edges = NULL;
	pw->nEdges = 0;
	pw->swept = 0;
	{
		int edgeCap = 0;
		size_t q;
		for ( q = 0; q < total; q++ ) {
			const platFlight *f = &out[q];
			const platCell *lc, *sc;
			long long key;
			unsigned long long h;
			int s, e, from, to;
			float gap, hd;
			if ( f->site < 0 ) continue;
			pw->swept++;
			if ( f->dead || f->landCell < 0 ) continue;
			sc = &pw->cells[pw->sites[f->site].cell];
			lc = &pw->cells[f->landCell];
			from = sc->plat;
			to = lc->plat;
			if ( from == to ) continue;
			key = ( ( long long )from << 32 ) | ( unsigned )to;
			if ( pw->nEdges * 2 >= cap ) {
				/* grow and rehash */
				int nc = cap * 2, k;
				long long *nk = xmallocarray( ( size_t )nc, sizeof( long long ) );
				int *nv = xmallocarray( ( size_t )nc, sizeof( int ) );
				for ( k = 0; k < nc; k++ ) nk[k] = -1;
				for ( k = 0; k < cap; k++ ) {
					if ( keys[k] < 0 ) continue;
					h = ( unsigned long long )keys[k] * 0x9E3779B97F4A7C15ULL;
					s = ( int )( h >> 24 ) & ( nc - 1 );
					while ( nk[s] >= 0 ) s = ( s + 1 ) & ( nc - 1 );
					nk[s] = keys[k];
					nv[s] = vals[k];
				}
				free( keys );
				free( vals );
				keys = nk;
				vals = nv;
				cap = nc;
			}
			h = ( unsigned long long )key * 0x9E3779B97F4A7C15ULL;
			s = ( int )( h >> 24 ) & ( cap - 1 );
			while ( keys[s] >= 0 && keys[s] != key ) s = ( s + 1 ) & ( cap - 1 );
			gap = hypotf( f->landPos[0] - sc->x, f->landPos[1] - sc->y );
			hd = f->heading * 360.0f / FLIGHT_HEADINGS;
			if ( keys[s] < 0 ) {
				platEdge *ed;
				if ( pw->nEdges == edgeCap ) {
					edgeCap = edgeCap ? edgeCap * 2 : 1024;
					pw->edges = xreallocarray( pw->edges, ( size_t )edgeCap, sizeof( platEdge ) );
				}
				keys[s] = key;
				vals[s] = pw->nEdges;
				ed = &pw->edges[pw->nEdges++];
				memset( ed, 0, sizeof( *ed ) );
				ed->from = from;
				ed->to = to;
				ed->minSpeed = 1e9f;
				ed->minTicks = 1e9f;
				ed->gapMin = 1e9f;
				ed->headingMin = 1e9f;
				ed->headingMax = -1e9f;
				ed->lmins[0] = ed->lmins[1] = 1e9f;
				ed->lmaxs[0] = ed->lmaxs[1] = -1e9f;
			}
			e = vals[s];
			{
				platEdge *ed = &pw->edges[e];
				float sp = speedLadder[f->speedIdx];
				ed->flights++;
				if ( sp < ed->minSpeed ) ed->minSpeed = sp;
				if ( f->ticks < ed->minTicks ) {
					ed->minTicks = f->ticks;
					ed->drop = sc->z - f->landPos[2];
					ed->walls = f->walls;
					ed->launch[0] = sc->x; ed->launch[1] = sc->y; ed->launch[2] = sc->z;
					VectorCopy( f->landPos, ed->land );
				}
				if ( f->landSpeed > ed->bestArrive ) ed->bestArrive = f->landSpeed;
				if ( gap < ed->gapMin ) ed->gapMin = gap;
				if ( gap > ed->gapMax ) ed->gapMax = gap;
				if ( hd < ed->headingMin ) ed->headingMin = hd;
				if ( hd > ed->headingMax ) ed->headingMax = hd;
				if ( sc->x < ed->lmins[0] ) ed->lmins[0] = sc->x;
				if ( sc->y < ed->lmins[1] ) ed->lmins[1] = sc->y;
				if ( sc->x > ed->lmaxs[0] ) ed->lmaxs[0] = sc->x;
				if ( sc->y > ed->lmaxs[1] ) ed->lmaxs[1] = sc->y;
			}
		}
	}
	/* teleport nets: a trigger volume joins the floor under it to the
	 * destination floor, independent of speed and heading */
	if ( pw->w->nTeleports > 0 ) {
		int tcap = pw->nEdges + pw->w->nTeleports + 8;
		pw->edges = xreallocarray( pw->edges, ( size_t )tcap, sizeof( platEdge ) );
	}
	for ( int ti = 0; ti < pw->w->nTeleports; ti++ ) {
		const simTeleport *tp = &pw->w->teleports[ti];
		float o[3], d[3];
		int tc, dc, from, to;
		platEdge *ed;
		o[0] = ( tp->mins[0] + tp->maxs[0] ) * 0.5f;
		o[1] = ( tp->mins[1] + tp->maxs[1] ) * 0.5f;
		o[2] = tp->boxMaxs[0][2];
		/* the player drops into the trigger from the lowest platform
		 * above it; that platform is the edge's from side, and a reset
		 * back onto the same platform is a valid self edge */
		{
			int ix = ( int )floorf( ( o[0] - pw->x0 ) / pw->prm.cell );
			int iy = ( int )floorf( ( o[1] - pw->y0 ) / pw->prm.cell );
			int col, k, fc = -1;
			if ( ix >= 0 && iy >= 0 && ix < pw->nx && iy < pw->ny ) {
				col = iy * pw->nx + ix;
				for ( k = pw->colStart[col]; k < pw->colStart[col + 1]; k++ )
					if ( pw->cells[k].z > tp->boxMaxs[0][2]
						&& ( fc < 0 || pw->cells[k].z < pw->cells[fc].z ) )
						fc = k;
			}
			tc = fc;
		}
		VectorCopy( tp->dest, d );
		dc = platCellBelow( pw, d );
		if ( tc < 0 || dc < 0 ) continue;
		from = pw->cells[tc].plat;
		to = pw->cells[dc].plat;
		ed = &pw->edges[pw->nEdges++];
		memset( ed, 0, sizeof( *ed ) );
		ed->from = from;
		ed->to = to;
		ed->flights = 1;
		ed->minSpeed = 0.0f;
		ed->minTicks = 0.0f;
		ed->bestArrive = 400.0f;
		ed->gapMin = ed->gapMax = hypotf( d[0] - o[0], d[1] - o[1] );
		ed->drop = o[2] - d[2];
		VectorCopy( o, ed->launch );
		VectorCopy( d, ed->land );
		ed->headingMin = ed->headingMax = tp->angles[1];
		ed->lmins[0] = ed->lmaxs[0] = o[0];
		ed->lmins[1] = ed->lmaxs[1] = o[1];
		if ( getenv( "PUFFLING_VERBOSE" ) )
			printf( "teleport edge %d: from %d to %d cells %d %d\n", ti, from, to, tc, dc );
	}
	qsort( pw->edges, ( size_t )pw->nEdges, sizeof( platEdge ), cmpEdge );
	printf( "platforms: swept %d flights from %d launch sites, %d platform pairs connected\n",
		pw->swept, n, pw->nEdges );
	free( keys );
	free( vals );
	free( out );
	free( sites );
}

/* ---- runs ---- */

#define RUN_STEP 16.0f
#define RUN_MAX_STEPS 64
#define RUN_DIRS 32
static const int runLengths[] = { 2, 4, 8, 16, 32, 64 };
#define NRUNLEN 6

typedef struct {
	int cell[NRUNLEN + 1];       /* end cell per length, last entry the farthest */
	int steps[NRUNLEN + 1];
	float minHead[NRUNLEN + 1];  /* lowest head along the way */
	int slickAll[NRUNLEN + 1];
	int finishStep;              /* the step whose box touches the finish, -1 */
	int finishCell;
	int last;                    /* steps walked before the floor ended */
} runMemo;

static int boxInFinish( const simWorld *w, const float *o ) {
	return w->hasFinish
		&& o[0] + 15 > w->finishMins[0] && o[0] - 15 < w->finishMaxs[0]
		&& o[1] + 15 > w->finishMins[1] && o[1] - 15 < w->finishMaxs[1]
		&& o[2] + 32 > w->finishMins[2] && o[2] - 24 < w->finishMaxs[2];
}

/* the cell of the same platform in the column under (x, y), nearest z */
static int platCellNear( const platWorld *pw, int region, float x, float y, float z ) {
	int ix = ( int )floorf( ( x - pw->x0 ) / pw->prm.cell );
	int iy = ( int )floorf( ( y - pw->y0 ) / pw->prm.cell );
	int k, best = -1, col;
	float bd = PLAT_STEP + 0.5f;
	if ( ix < 0 || iy < 0 || ix >= pw->nx || iy >= pw->ny ) return -1;
	col = iy * pw->nx + ix;
	for ( k = pw->colStart[col]; k < pw->colStart[col + 1]; k++ ) {
		float d;
		if ( pw->cells[k].region != region ) continue;
		d = fabsf( pw->cells[k].z - z );
		if ( d <= bd ) { bd = d; best = k; }
	}
	return best;
}

static void walkRun( const platWorld *pw, int site, int dir, runMemo *m ) {
	const platCell *c0 = &pw->cells[pw->sites[site].cell];
	float rad = dir * 2.0f * ( float )M_PI / RUN_DIRS, dx = cosf( rad ), dy = sinf( rad );
	float z = c0->z, head = c0->head;
	int i, li = 0, cur = pw->sites[site].cell, slick = c0->slick;
	memset( m, 0, sizeof( *m ) );
	m->finishStep = -1;
	m->finishCell = -1;
	for ( i = 0; i <= NRUNLEN; i++ ) m->cell[i] = -1;
	for ( i = 1; i <= RUN_MAX_STEPS; i++ ) {
		float x = c0->x + dx * RUN_STEP * i, y = c0->y + dy * RUN_STEP * i;
		int at = platCellNear( pw, c0->region, x, y, z );
		if ( at < 0 ) break;
		/* a strip cell may sit up to 13 units off its column: off the
		 * line by more than that, the run is sliding along a wall */
		if ( hypotf( pw->cells[at].x - x, pw->cells[at].y - y ) > 14.0f ) break;
		cur = at;
		z = pw->cells[at].z;
		if ( pw->cells[at].head < head ) head = pw->cells[at].head;
		if ( !pw->cells[at].slick ) slick = 0;
		m->last = i;
		if ( boxInFinish( pw->w, &pw->cells[at].x ) ) {
			m->finishStep = i;
			m->finishCell = at;
			break;
		}
		while ( li < NRUNLEN && runLengths[li] == i ) {
			m->cell[li] = at;
			m->steps[li] = i;
			m->minHead[li] = head;
			m->slickAll[li] = slick;
			li++;
		}
	}
	m->cell[NRUNLEN] = m->last > 0 ? cur : -1;
	m->steps[NRUNLEN] = m->last;
	m->minHead[NRUNLEN] = head;
	m->slickAll[NRUNLEN] = slick;
}

/* ---- the search ---- */

typedef struct {
	float g, v, hd;
	int site;
	int parent;
	int how;            /* 0 start, 1 run, 2 flight, 3 finish, 4 wall, 5 wall finish */
	int data;           /* run: end cell; flight: flight index */
	int wFace;          /* how 4/5: the face, speed, aim and launch heading */
	int wSpeed;
	float wAimT, wHeading;
	int closed;
} rState;

typedef struct { float f; int idx; } heapItem;

typedef struct {
	heapItem *a;
	int n, cap;
} heap;

static int heapLess( const heapItem *x, const heapItem *y ) {
	return x->f < y->f || ( x->f == y->f && x->idx < y->idx );
}

static void heapPush( heap *h, float f, int idx ) {
	int i;
	if ( h->n == h->cap ) {
		h->cap = h->cap ? h->cap * 2 : 1 << 16;
		h->a = xreallocarray( h->a, ( size_t )h->cap, sizeof( heapItem ) );
	}
	i = h->n++;
	h->a[i].f = f;
	h->a[i].idx = idx;
	while ( i > 0 ) {
		int p = ( i - 1 ) / 2;
		heapItem t;
		if ( !heapLess( &h->a[i], &h->a[p] ) ) break;
		t = h->a[i]; h->a[i] = h->a[p]; h->a[p] = t;
		i = p;
	}
}

static heapItem heapPop( heap *h ) {
	heapItem top = h->a[0];
	int i = 0;
	h->a[0] = h->a[--h->n];
	for ( ;; ) {
		int l = 2 * i + 1, r = l + 1, m = i;
		heapItem t;
		if ( l < h->n && heapLess( &h->a[l], &h->a[m] ) ) m = l;
		if ( r < h->n && heapLess( &h->a[r], &h->a[m] ) ) m = r;
		if ( m == i ) break;
		t = h->a[i]; h->a[i] = h->a[m]; h->a[m] = t;
		i = m;
	}
	return top;
}

typedef struct {
	platWorld *pw;
	rState *st;
	int nSt, capSt;
	int *index;              /* site * NSPEED * STATE_HEADINGS ... -> state, -1 */
	float *h;                /* heuristic per site */
	heap open;
	runMemo *runs;
	int *runIndex;           /* site * RUN_DIRS -> runs, -1 */
	int nRuns, capRuns;
	int goal;
	float goalG;
} search;

static int speedBucket( float v ) {
	int i = 0;
	while ( i + 1 < NSPEED && speedLadder[i + 1] <= v ) i++;
	return i;
}

static int headBucket( float hd, int n ) {
	int b = ( int )floorf( ( hd < 0 ? hd + 360.0f : hd ) / ( 360.0f / n ) + 0.5f );
	return ( ( b % n ) + n ) % n;
}

static float brakeTime( float v, float target ) {
	if ( v <= target ) return 0.0f;
	return ceilf( logf( target / v ) / logf( FRICTION_KEEP ) ) * TICK;
}

static int relax( search *s, int site, float v, float hd, float g, int parent, int how, int data ) {
	int key, idx;
	rState *r;
	/* the next site and its cell are a random 500 MB walk */
	if ( site >= 0 && site < s->pw->nSites ) {
		__builtin_prefetch( &s->pw->sites[site], 0, 1 );
		__builtin_prefetch( &s->pw->cells[s->pw->sites[site].cell], 0, 1 );
	}
	if ( how == 3 ) {
		if ( g < s->goalG ) {
			if ( s->nSt == s->capSt ) {
				s->capSt *= 2;
				s->st = xreallocarray( s->st, ( size_t )s->capSt, sizeof( rState ) );
			}
			idx = s->nSt++;
			r = &s->st[idx];
			r->g = g; r->v = v; r->hd = hd; r->site = site; r->parent = parent;
			r->how = how; r->data = data; r->closed = 0;
			r->wFace = -1; r->wSpeed = 0; r->wAimT = 0; r->wHeading = 0;
			s->goal = idx;
			s->goalG = g;
			heapPush( &s->open, g, idx );
			return idx;
		}
		return -1;
	}
	key = ( site * NSPEED + speedBucket( v ) ) * STATE_HEADINGS + headBucket( hd, STATE_HEADINGS );
	idx = s->index[key];
	if ( idx >= 0 ) {
		r = &s->st[idx];
		if ( g >= r->g ) return -1;
		if ( r->closed ) return -1;     /* weighted A*: no reopening */
	} else {
		if ( s->nSt == s->capSt ) {
			s->capSt *= 2;
			s->st = xreallocarray( s->st, ( size_t )s->capSt, sizeof( rState ) );
		}
		idx = s->nSt++;
		s->index[key] = idx;
		r = &s->st[idx];
		r->closed = 0;
	}
	r->g = g; r->v = v; r->hd = hd; r->site = site; r->parent = parent;
	r->how = how; r->data = data;
	r->wFace = -1; r->wSpeed = 0; r->wAimT = 0; r->wHeading = 0;
	heapPush( &s->open, g + s->h[site], idx );
	return idx;
}

static const runMemo *getRun( search *s, int site, int dir ) {
	int *slot = &s->runIndex[( size_t )site * RUN_DIRS + ( size_t )dir];
	if ( *slot < 0 ) {
		if ( s->nRuns == s->capRuns ) {
			s->capRuns = s->capRuns ? s->capRuns * 2 : 4096;
			s->runs = xreallocarray( s->runs, ( size_t )s->capRuns, sizeof( runMemo ) );
		}
		walkRun( s->pw, site, dir, &s->runs[s->nRuns] );
		*slot = s->nRuns++;
	}
	return &s->runs[*slot];
}

/* hop chain along a straight: the tick beam's v^2 gain, or the ground's
 * 320 under a low ceiling */
static void runCost( const platParams *prm, float v, float L, float head, int slick, float *T, float *vOut ) {
	if ( head >= PLAT_JUMP_RISE || slick ) {
		float k = prm->k;
		*T = ( powf( 1.5f * k * L + v * v * v, 2.0f / 3.0f ) - v * v ) / k;
		*vOut = sqrtf( v * v + k * *T );
	} else if ( v > 320.0f ) {
		*T = L / ( ( v + 320.0f ) * 0.5f );
		*vOut = 320.0f;
	} else {
		*T = L / 320.0f;
		*vOut = 320.0f;
	}
}

static void expandWalls( search *s, int idx ) {
	platWorld *pw = s->pw;
	const platParams *prm = &pw->prm;
	rState cur = s->st[idx];
	const platCell *c0 = &pw->cells[pw->sites[cur.site].cell];
	float rad = cur.hd * ( float )M_PI / 180.0f;
	float dx = cosf( rad ), dy = sinf( rad );
	float aims[8];
	int nAims, f, a, si, speeds[2], nSpeeds = 0, b;

	if ( cur.v < 250.0f ) return;
	b = speedBucket( cur.v );
	speeds[nSpeeds++] = b;
	if ( b - 2 >= 0 ) speeds[nSpeeds++] = b - 2;

	for ( f = pw->siteFaceStart[cur.site]; f < pw->siteFaceStart[cur.site + 1]; f++ ) {
		const platFace *F = &pw->faces[pw->siteFaces[f]];
		float h = F->n[0] * c0->x + F->n[1] * c0->y - F->d;
		float denom, L, hitx, hity, thit;
		int nSpread;
		if ( h < 20.0f || h > prm->wallRange ) continue;
		denom = dx * F->n[0] + dy * F->n[1];
		if ( denom > -0.05f ) continue;           /* the heading does not close on it */
		L = h / -denom;
		if ( L > prm->wallRange + 240.0f ) continue;
		hitx = c0->x + dx * L;
		hity = c0->y + dy * L;
		thit = ( hitx - F->p0[0] ) * F->t[0] + ( hity - F->p0[1] ) * F->t[1];
		if ( thit < -64.0f || thit > F->span + 64.0f ) continue;

		nAims = 0;
		aims[nAims++] = thit < 0.0f ? 0.0f : thit > F->span ? F->span : thit;
		nSpread = prm->wallAims > 0 ? prm->wallAims : 1;
		if ( nSpread > 6 ) nSpread = 6;
		for ( a = 0; a < nSpread; a++ ) {
			float at = F->span * ( a + 0.5f ) / nSpread;
			int dup = 0, k;
			for ( k = 0; k < nAims; k++ )
				if ( fabsf( aims[k] - at ) < 0.05f * F->span + 8.0f ) dup = 1;
			if ( !dup && nAims < 8 ) aims[nAims++] = at;
		}
		for ( a = 0; a < nAims; a++ )
			for ( si = 0; si < nSpeeds; si++ ) {
				platFlight fl;
				platWallTurn wt;
				float g;
				int landSite, gi;
				if ( !platFlyWall( pw, cur.site, pw->siteFaces[f], speeds[si], cur.hd, aims[a],
					&fl, &wt, NULL, 0, NULL ) ) continue;
				g = cur.g + brakeTime( cur.v, speedLadder[speeds[si]] ) + fl.ticks * TICK;
				if ( fl.finishTick > 0 ) {
					gi = relax( s, cur.site, fl.landSpeed, fl.landHeading, g, idx, 3, -1 );
					if ( gi >= 0 ) {
						s->st[gi].how = 5;
						s->st[gi].wFace = pw->siteFaces[f];
						s->st[gi].wSpeed = speeds[si];
						s->st[gi].wAimT = aims[a];
						s->st[gi].wHeading = cur.hd;
					}
					continue;
				}
				if ( fl.landCell < 0 ) continue;
				landSite = pw->cells[fl.landCell].site;
				if ( landSite == cur.site ) continue;
				gi = relax( s, landSite, fl.landSpeed, fl.landHeading, g, idx, 4, speeds[si] );
				if ( gi >= 0 ) {
					s->st[gi].wFace = pw->siteFaces[f];
					s->st[gi].wSpeed = speeds[si];
					s->st[gi].wAimT = aims[a];
					s->st[gi].wHeading = cur.hd;
				}
			}
	}
}

static void expand( search *s, int idx ) {
	platWorld *pw = s->pw;
	const platParams *prm = &pw->prm;
	rState cur = s->st[idx];
	const platSite *site = &pw->sites[cur.site];
	const platCell *c0 = &pw->cells[site->cell];
	static const float turns[] = { 0, 11.25f, -11.25f, 22.5f, -22.5f, 45, -45, 67.5f, -67.5f, 90, -90, 135, -135, 180 };
	int t, li;

	if ( boxInFinish( pw->w, &c0->x ) ) {
		relax( s, cur.site, cur.v, cur.hd, cur.g, idx, 3, site->cell );
		return;
	}

	/* runs */
	for ( t = 0; t < ( int )( sizeof( turns ) / sizeof( turns[0] ) ); t++ ) {
		float phi = cur.hd + turns[t];
		int dir = headBucket( phi, RUN_DIRS );
		float dirDeg = dir * 360.0f / RUN_DIRS;
		float delta = fabsf( angNorm( dirDeg - cur.hd ) ) * ( float )M_PI / 180.0f;
		const runMemo *m = getRun( s, cur.site, dir );
		if ( m->finishStep > 0 ) {
			float L = m->finishStep * RUN_STEP, T, vo, vr = cur.v;
			float vt = delta > 0.01f ? sqrtf( prm->turnAccel * L / delta ) : 1e9f;
			if ( vt < vr ) vr = vt < 320.0f ? ( cur.v < 320.0f ? cur.v : 320.0f ) : vt;
			runCost( prm, vr, L, m->minHead[NRUNLEN], m->slickAll[NRUNLEN], &T, &vo );
			relax( s, cur.site, vo, dirDeg, cur.g + brakeTime( cur.v, vr ) + T, idx, 3, m->finishCell );
		}
		for ( li = 0; li <= NRUNLEN; li++ ) {
			int end = m->cell[li];
			float L, vr = cur.v, vt, T, vo;
			if ( end < 0 ) continue;
			if ( li < NRUNLEN && m->steps[li] == m->steps[NRUNLEN] ) continue;  /* the last covers it */
			if ( pw->cells[end].site == cur.site ) continue;
			L = hypotf( pw->cells[end].x - c0->x, pw->cells[end].y - c0->y );
			if ( L < 1.0f ) continue;
			vt = delta > 0.01f ? sqrtf( prm->turnAccel * L / delta ) : 1e9f;
			if ( vt < vr ) vr = vt < 320.0f ? ( cur.v < 320.0f ? cur.v : 320.0f ) : vt;
			runCost( prm, vr, L, m->minHead[li], m->slickAll[li], &T, &vo );
			relax( s, pw->cells[end].site, vo, dirDeg, cur.g + brakeTime( cur.v, vr ) + T, idx, 1, end );
		}
	}

	/* flights */
	{   /* every site launches: a hop leaves a floor anywhere, not only at its edge */
		int b = speedBucket( cur.v ), hb = headBucket( cur.hd, FLIGHT_HEADINGS );
		int tries[4], nt = 0, k, mode, h;
		tries[nt++] = b;
		if ( b - 2 > 0 ) tries[nt++] = b - 2;
		if ( b - 4 > 0 ) tries[nt++] = b - 4;
		for ( k = 0; k < nt; k++ )
			for ( mode = 0; mode < NMODE; mode++ ) {
				int fi = platLookupFlight( pw, cur.site, hb, tries[k], mode );
				const platFlight *f = &pw->flights[fi];
				float g = cur.g + brakeTime( cur.v, speedLadder[tries[k]] ) + f->ticks * TICK;
				if ( f->dead ) continue;
				if ( f->finishTick > 0 ) {
					relax( s, cur.site, f->landSpeed, f->landHeading, g, idx, 3, -1 - fi );
					continue;
				}
				if ( f->landCell < 0 ) continue;
				if ( pw->cells[f->landCell].site == cur.site ) continue;
				relax( s, pw->cells[f->landCell].site, f->landSpeed, f->landHeading, g, idx, 2, fi );
			}
		/* brake to the ground's 320 and jump any way: a turn on the floor */
		for ( h = 0; h < FLIGHT_HEADINGS; h += 2 ) {
			float turn = fabsf( angNorm( h * 360.0f / FLIGHT_HEADINGS - cur.hd ) );
			float extra = brakeTime( cur.v, 320.0f ) + ( turn > 45.0f ? 0.1f : 0.0f );
			if ( b == 0 && h == ( hb & ~1 ) ) continue;
			for ( mode = 0; mode < NMODE; mode += NSTEER ) {
				int fi = platLookupFlight( pw, cur.site, h, 0, mode );
				const platFlight *f = &pw->flights[fi];
				float g = cur.g + extra + f->ticks * TICK;
				if ( f->dead ) continue;
				if ( f->finishTick > 0 ) {
					relax( s, cur.site, f->landSpeed, f->landHeading, g, idx, 3, -1 - fi );
					continue;
				}
				if ( f->landCell < 0 ) continue;
				if ( pw->cells[f->landCell].site == cur.site ) continue;
				relax( s, pw->cells[f->landCell].site, f->landSpeed, f->landHeading, g, idx, 2, fi );
			}
		}
	}

	if ( prm->wallTurns ) expandWalls( s, idx );
}

static void writeRuler( platWorld *pw, const char *path ) {
	FILE *f = fopen( path, "w" );
	int i, k;
	const simWorld *w = pw->w;
	if ( !f ) {
		fprintf( stderr, "platforms: cannot write %s\n", path );
		return;
	}
	fprintf( f, "# platform route ruler from %s: spawn, then the landing chain to the finish\n", w->name );
	fprintf( f, "# columns: x y z clear. z is the runner's origin height; clear the floor-to-solid\n" );
	fprintf( f, "# height under the point (open air on flight samples). No demo, no ruler input.\n" );
	fprintf( f, "%.1f %.1f %.1f %.1f\n", w->spawnOrigin[0], w->spawnOrigin[1], w->spawnOrigin[2] - 8.0f, 200.0f );
	for ( i = 0; i < pw->routeLen; i++ ) {
		const platStep *s = &pw->route[i];
		if ( s->type == PLAT_STEP_START ) {
			fprintf( f, "%.1f %.1f %.1f %.1f\n", s->to[0], s->to[1], s->to[2],
				pw->cells[s->toCell].head + 56.0f );
		} else if ( s->type == PLAT_STEP_RUN ) {
			float L = hypotf( s->to[0] - s->from[0], s->to[1] - s->from[1] );
			int n = ( int )( L / 128.0f );
			for ( k = 1; k <= n; k++ ) {
				float a = ( float )k / ( n + 1 );
				fprintf( f, "%.1f %.1f %.1f %.1f\n", s->from[0] + ( s->to[0] - s->from[0] ) * a,
					s->from[1] + ( s->to[1] - s->from[1] ) * a, s->from[2] + ( s->to[2] - s->from[2] ) * a,
					pw->cells[s->toCell].head + 56.0f );
			}
			fprintf( f, "%.1f %.1f %.1f %.1f\n", s->to[0], s->to[1], s->to[2], pw->cells[s->toCell].head + 56.0f );
		} else if ( s->type == PLAT_STEP_FLIGHT || s->type == PLAT_STEP_WALL
			|| ( s->type == PLAT_STEP_FINISH && s->flight >= 0 ) ) {
			float tr[FLIGHT_TICKS][3];
			int n = 0;
			platFlight again;
			const platFlight *fl = &pw->flights[s->flight];
			if ( fl->wallFace >= 0 ) {
				platWallTurn wt;
				platFlyWall( pw, fl->site, fl->wallFace, fl->speedIdx, fl->wallLaunchHeading, fl->wallAimT,
					&again, &wt, tr, FLIGHT_TICKS, &n );
			} else
				platFly( pw, fl->site, fl->heading, fl->speedIdx, fl->mode, &again, tr, FLIGHT_TICKS, &n );
			/* every 64 units of the arc, so the aim follows its bend */
			{
				float acc = 0.0f;
				for ( k = 1; k < n; k++ ) {
					acc += hypotf( tr[k][0] - tr[k - 1][0], tr[k][1] - tr[k - 1][1] );
					if ( acc >= 64.0f || k == n - 1 ) {
						fprintf( f, "%.1f %.1f %.1f %.1f\n", tr[k][0], tr[k][1], tr[k][2], 400.0f );
						acc = 0.0f;
					}
				}
			}
		}
	}
	fclose( f );
	printf( "platforms: wrote the route ruler %s\n", path );
}

static void writeLandings( const platWorld *pw, const char *path ) {
	FILE *f = fopen( path, "w" );
	int i;
	static const char *types[] = { "start", "run", "flight", "finish", "wall" };
	if ( !f ) {
		fprintf( stderr, "platforms: cannot write %s\n", path );
		return;
	}
	fprintf( f, "# platform route from %s: one line per step\n", pw->w->name );
	fprintf( f, "# type t_ms from_x from_y from_z to_x to_y to_z platform_from platform_to speed_in speed_out heading launch_ups mode walls\n" );
	for ( i = 0; i < pw->routeLen; i++ ) {
		const platStep *s = &pw->route[i];
		const platFlight *fl = s->flight >= 0 ? &pw->flights[s->flight] : NULL;
		fprintf( f, "%s %.0f %.1f %.1f %.1f %.1f %.1f %.1f %d %d %.0f %.0f %.1f %.0f %s %d\n",
			types[s->type], s->t * 1000.0f, s->from[0], s->from[1], s->from[2], s->to[0], s->to[1], s->to[2],
			s->fromPlat, s->toPlat, s->speedIn, s->speedOut, s->heading,
			fl ? platSpeed( fl->speedIdx ) : 0.0f,
			fl ? ( fl->wallFace >= 0 ? "wall" : platModeName( fl->mode ) ) : "-", fl ? fl->walls : 0 );
	}
	fclose( f );
	printf( "platforms: wrote the landing chain %s\n", path );
}

/* re-roll a route wall turn and append it to the flight array the
 * outputs read. The route stores (site, face, speed, aim, heading), so
 * the flight is the same pmove the search priced. */
static int appendWallFlight( platWorld *pw, int site, int face, int speed, float aimT, float heading,
	platFlight *out ) {
	platWallTurn wt;
	if ( !platFlyWall( pw, site, face, speed, heading, aimT, out, &wt, NULL, 0, NULL ) ) return -1;
	if ( pw->nFlights == pw->capFlights ) {
		pw->capFlights = pw->capFlights ? pw->capFlights * 2 : 4096;
		pw->flights = xreallocarray( pw->flights, ( size_t )pw->capFlights, sizeof( platFlight ) );
	}
	pw->flights[pw->nFlights] = *out;
	return pw->nFlights++;
}

int platRoute( platWorld *pw, const char *rulerOut, const char *landingsOut ) {
	search s;
	const simWorld *w = pw->w;
	size_t nKeys = ( size_t )pw->nSites * NSPEED * STATE_HEADINGS;
	int i, expanded = 0, starts = 0;
	float fc[3];

	if ( !w->hasStart || !w->hasFinish ) {
		fprintf( stderr, "platforms: the map has no start or finish trigger\n" );
		return -1;
	}
	platCacheAdvise( pw, 1 );
	memset( &s, 0, sizeof( s ) );
	s.pw = pw;
	s.capSt = 1 << 16;
	s.st = xmallocarray( ( size_t )s.capSt, sizeof( rState ) );
	s.index = xmallocarray( nKeys, sizeof( int ) );
	memset( s.index, 0xff, nKeys * sizeof( int ) );
	s.runIndex = xmallocarray( ( size_t )pw->nSites * RUN_DIRS, sizeof( int ) );
	memset( s.runIndex, 0xff, ( size_t )pw->nSites * RUN_DIRS * sizeof( int ) );
	s.goal = -1;
	s.goalG = 1e9f;

	/* the heuristic: the Recast cost-to-go over a top speed */
	s.h = xmallocarray( ( size_t )pw->nSites, sizeof( float ) );
	if ( pw->prm.useNav && !pw->nav ) {
		navParams np;
		navDefaults( &np );
		np.threads = pw->prm.threads;
		pw->nav = navOpen( w, w->name, &np );
		if ( pw->nav && navSolve( pw->nav, w ) < 2 ) {
			navFree( pw->nav );
			pw->nav = NULL;
		}
	}
	for ( i = 0; i < 3; i++ ) fc[i] = ( w->finishMins[i] + w->finishMaxs[i] ) * 0.5f;
	for ( i = 0; i < pw->nSites; i++ ) {
		const platCell *c = &pw->cells[pw->sites[i].cell];
		float d = -1.0f;
		if ( pw->nav ) d = navCostToGo( pw->nav, 1, &c->x );
		if ( d < 0 ) d = hypotf( c->x - fc[0], c->y - fc[1] );
		s.h[i] = d / pw->prm.hSpeed * pw->prm.epsilon;
	}

	/* a route given a point (the chain's seed) starts at the nearest site;
	 * otherwise the free windup crosses the start line at startSpeed */
	if ( pw->hasRouteFrom ) {
		int best = -1, hb, seedPlat = -1;
		float bestD = 1e30f;
		if ( pw->hasRouteFromZ ) {
			/* the cell under the seed, so the route starts on its own
			 * platform: the nearest site may be a 16-unit catwalk next
			 * door with no run-off for the seed's speed */
			int ix = ( int )floorf( ( pw->routeFrom[0] - pw->x0 ) / pw->prm.cell );
			int iy = ( int )floorf( ( pw->routeFrom[1] - pw->y0 ) / pw->prm.cell );
			if ( ix >= 0 && iy >= 0 && ix < pw->nx && iy < pw->ny ) {
				int col = iy * pw->nx + ix, k, seedCell = -1;
				float bd = 32.0f;
				for ( k = pw->colStart[col]; k < pw->colStart[col + 1]; k++ ) {
					float d = fabsf( pw->cells[k].z - pw->routeFromZ );
					if ( d <= bd ) { bd = d; seedCell = k; }
				}
				if ( seedCell >= 0 ) seedPlat = pw->cells[seedCell].plat;
			}
		}
		for ( i = 0; i < pw->nSites; i++ ) {
			const platCell *c = &pw->cells[pw->sites[i].cell];
			float d;
			if ( seedPlat >= 0 && c->plat != seedPlat ) continue;
			d = hypotf( c->x - pw->routeFrom[0], c->y - pw->routeFrom[1] );
			if ( d < bestD ) { bestD = d; best = i; }
		}
		if ( best < 0 ) {
			/* no site on the platform (a sliver): fall back to nearest */
			for ( i = 0; i < pw->nSites; i++ ) {
				const platCell *c = &pw->cells[pw->sites[i].cell];
				float d = hypotf( c->x - pw->routeFrom[0], c->y - pw->routeFrom[1] );
				if ( d < bestD ) { bestD = d; best = i; }
			}
		}
		if ( best >= 0 ) {
			float rsp = pw->routeFromSpeed > 0.0f ? pw->routeFromSpeed : pw->prm.startSpeed;
			if ( pw->hasRouteFromHeading )
				relax( &s, best, rsp, pw->routeFromHeading, 0.0f, -1, 0, pw->sites[best].cell );
			else
				for ( hb = 0; hb < STATE_HEADINGS; hb++ )
					relax( &s, best, rsp, hb * 360.0f / STATE_HEADINGS, 0.0f, -1, 0, pw->sites[best].cell );
			starts++;
		}
	}
	if ( !starts ) {
		for ( i = 0; i < pw->nSites; i++ ) {
			const platCell *c = &pw->cells[pw->sites[i].cell];
			int hb;
			if ( c->x + 15 < w->startMins[0] || c->x - 15 > w->startMaxs[0] ) continue;
			if ( c->y + 15 < w->startMins[1] - 16 || c->y - 15 > w->startMaxs[1] + 16 ) continue;
			if ( c->z + 32 < w->startMins[2] || c->z - 24 > w->startMaxs[2] ) continue;
			for ( hb = 0; hb < STATE_HEADINGS; hb++ )
				relax( &s, i, pw->prm.startSpeed, hb * 360.0f / STATE_HEADINGS, 0.0f, -1, 0, pw->sites[i].cell );
			starts++;
		}
	}
	if ( !starts ) {
		fprintf( stderr, "platforms: no site at the start trigger\n" );
		return -1;
	}

	while ( s.open.n > 0 && expanded < pw->prm.maxExpand ) {
		heapItem it = heapPop( &s.open );
		rState *r = &s.st[it.idx];
		if ( r->closed ) continue;
		if ( r->how == 3 || r->how == 5 ) {
			if ( it.idx == s.goal ) break;
			continue;
		}
		if ( it.f > r->g + s.h[r->site] + 1e-6f ) continue;   /* stale entry */
		r->closed = 1;
		expand( &s, it.idx );
		expanded++;
		if ( pw->prm.verbose && expanded % 200000 == 0 )
			printf( "platforms: %d expanded, %d states, %d flights rolled, best finish %.3f\n",
				expanded, s.nSt, pw->nFlights, s.goal >= 0 ? s.goalG : -1.0f );
	}
	pw->routeExpanded = expanded;
	printf( "platforms: route search %d expansions, %d states, %d flights rolled, %d runs walked, %d start sites\n",
		expanded, s.nSt, pw->nFlights, s.nRuns, starts );	if ( s.goal < 0 ) {
		/* the honest refusal: where the search got to */
		int best = -1;
		for ( i = 0; i < s.nSt; i++ )
			if ( s.st[i].closed && ( best < 0 || s.h[s.st[i].site] < s.h[s.st[best].site] ) ) best = i;
		fprintf( stderr, "platforms: no route to the finish\n" );
		if ( best >= 0 ) {
			const platCell *c = &pw->cells[pw->sites[s.st[best].site].cell];
			fprintf( stderr, "platforms: closest reached (%.0f %.0f %.0f) on platform %d at %.0f ups heading %.0f, t %.3f\n",
				c->x, c->y, c->z - 24.0f, c->plat, s.st[best].v, s.st[best].hd, s.st[best].g );
		}
		free( s.st ); free( s.index ); free( s.h ); free( s.open.a ); free( s.runs ); free( s.runIndex );
		return -1;
	}

	/* reconstruct */
	{
		int n = 0, at, k;
		int *chain;
		pw->routeWallTurns = 0;
		for ( at = s.goal; at >= 0; at = s.st[at].parent ) n++;
		chain = xmallocarray( ( size_t )n, sizeof( int ) );
		k = n;
		for ( at = s.goal; at >= 0; at = s.st[at].parent ) chain[--k] = at;
		free( pw->route );
		pw->route = xcalloc( ( size_t )n, sizeof( platStep ) );
		pw->routeLen = n;
		for ( k = 0; k < n; k++ ) {
			const rState *r = &s.st[chain[k]];
			const rState *p = r->parent >= 0 ? &s.st[r->parent] : NULL;
			platStep *st = &pw->route[k];
			int fromCell = p ? pw->sites[p->site].cell : pw->sites[r->site].cell;
			st->flight = -1;
			st->fromCell = fromCell;
			st->from[0] = pw->cells[fromCell].x;
			st->from[1] = pw->cells[fromCell].y;
			st->from[2] = pw->cells[fromCell].z;
			st->fromPlat = pw->cells[fromCell].plat;
			st->speedIn = p ? p->v : r->v;
			st->speedOut = r->v;
			st->heading = r->hd;
			st->t = r->g;
			st->cost = p ? r->g - p->g : 0.0f;
			if ( r->how == 0 ) {
				st->type = PLAT_STEP_START;
				st->toCell = r->data;
			} else if ( r->how == 1 ) {
				st->type = PLAT_STEP_RUN;
				st->toCell = r->data;
			} else if ( r->how == 2 ) {
				st->type = PLAT_STEP_FLIGHT;
				st->flight = r->data;
				st->toCell = pw->flights[r->data].landCell;
				st->heading = pw->flights[r->data].heading * 360.0f / FLIGHT_HEADINGS;
			} else if ( r->how == 4 || r->how == 5 ) {
				int launchSite = p ? p->site : r->site;
				platFlight wf;
				int fi = appendWallFlight( pw, launchSite, r->wFace, r->wSpeed, r->wAimT, r->wHeading, &wf );
				if ( fi < 0 ) {
					/* the pmove no longer agrees with the search: keep going,
					 * but say so; this has never fired on a deterministic rerun */
					fprintf( stderr, "platforms: the wall turn at site %d face %d re-rolled differently\n",
						launchSite, r->wFace );
					st->flight = -1;
					st->type = PLAT_STEP_RUN;
					st->toCell = pw->sites[r->site].cell;
				} else {
					st->flight = fi;
					st->type = r->how == 5 ? PLAT_STEP_FINISH : PLAT_STEP_WALL;
					st->toCell = r->how == 5 ? -1 : wf.landCell;
					st->heading = r->wHeading;
					st->speedIn = speedLadder[r->wSpeed];
					pw->routeWallTurns++;
				}
			} else {
				st->type = PLAT_STEP_FINISH;
				if ( r->data < 0 ) {
					st->flight = -1 - r->data;
					st->toCell = -1;
					st->heading = pw->flights[st->flight].heading * 360.0f / FLIGHT_HEADINGS;
				} else st->toCell = r->data;
			}
			if ( st->flight >= 0 ) {
				VectorCopy( pw->flights[st->flight].landPos, st->to );
				st->toPlat = st->toCell >= 0 ? pw->cells[st->toCell].plat : -1;
			} else {
				st->to[0] = pw->cells[st->toCell].x;
				st->to[1] = pw->cells[st->toCell].y;
				st->to[2] = pw->cells[st->toCell].z;
				st->toPlat = pw->cells[st->toCell].plat;
			}
		}
		free( chain );
		pw->routeTime = s.goalG;
	}

	{
		int flights = 0, runs = 0, walls = 0;
		float path = 0.0f;
		for ( i = 0; i < pw->routeLen; i++ ) {
			const platStep *st = &pw->route[i];
			if ( st->type == PLAT_STEP_FLIGHT ) {
				flights++;
				walls += pw->flights[st->flight].walls;
			}
			if ( st->type == PLAT_STEP_WALL ) {
				walls += pw->flights[st->flight].walls;
			}
			if ( st->type == PLAT_STEP_RUN ) runs++;
			path += hypotf( st->to[0] - st->from[0], st->to[1] - st->from[1] );
		}
		printf( "platforms: route %d steps (%d flights, %d runs, %d wall contacts), %.0f units, estimate %.3f s (%.0f ups average)\n",
			pw->routeLen, flights, runs, walls, path, pw->routeTime, path / ( pw->routeTime > 0 ? pw->routeTime : 1 ) );
		if ( pw->routeWallTurns > 0 ) {
			int wi, turns = 0;
			float lost = 0.0f;
			for ( wi = 0; wi < pw->routeLen; wi++ ) {
				const platStep *st = &pw->route[wi];
				if ( st->type != PLAT_STEP_WALL ) continue;
				turns++;
				lost += pw->flights[st->flight].wallLoss;
			}
			printf( "platforms: %d wall turns, %.0f ups lost along the faces\n", turns, lost );
		}
	}
	if ( rulerOut ) writeRuler( pw, rulerOut );
	if ( landingsOut ) writeLandings( pw, landingsOut );
	free( s.st );
	free( s.index );
	free( s.h );
	free( s.open.a );
	free( s.runs );
	free( s.runIndex );
	return pw->routeLen;
}
