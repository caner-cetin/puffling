/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The jump envelope and the route step check.
 *
 *   puffling envelope <bsp> [--route R] [--speed V] [--window W]
 *                        [--nav-out R] [--quiet]
 *
 * A step on a route is a floor rise of more than STEPSIZE (18) over the
 * highest floor in the `window` units of route before it: walking cannot
 * take it, so a jump has to bring the runner's pre-move origin high enough
 * for PM_StepSlideMove to lift the box onto the lip. For each step this
 * measures, with the linked pmove at simStepMs:
 *
 *   threshold  the lowest pre-move origin that steps onto the top, with
 *              the box touching the face, no vertical speed and `speed`
 *              ups into it: the most lenient arrival there is;
 *   apex       the highest origin a jump from the takeoff floor reaches;
 *   margin     takeoff rest + apex - threshold. Negative is FAIL.
 *
 * A failing step can still be taken with a CPM double jump (+100) if the
 * approach has a floor the runner can land on within 400 ms of a first
 * jump; the tool lists the band of rises that allow it and whether the
 * approach has one. Slopes in the approach are reported too: a ramp gives
 * vertical speed on the ground, which this check does not model.
 *
 * Without --route, the route comes from the nav graph (nav.cpp) built at
 * the measured apex. When that graph cannot reach the finish, the apex is
 * raised by bisection until it can: that apex is what the easiest route
 * needs, and its route is the one the steps are read from. */
#include "envelope.h"
#include "nav.h"
#include "stitch.h"
#include "launch.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define ENV_STEPSIZE 18.0f
#define ENV_SAMPLE 4.0f
#define ENV_DJ_MS 400
/* route height over the floor beyond which a sample is airborne */
#define ENV_GAP 30.0f

static const vec3_t envMins = { -15, -15, -24 }, envMaxs = { 15, 15, 32 };

/* the floor under (x, y), as the rest origin of a standing box, searching
 * from fromZ and climbing out of solid in 8 unit steps */
static int envFloorAt( float x, float y, float fromZ, float *restZ, float *normalZ ) {
	trace_t tr;
	vec3_t a, b;
	int k;
	for ( k = 0; k < 12; k++ ) {
		VectorSet( a, x, y, fromZ + 2.0f + 8.0f * (float)k );
		VectorSet( b, x, y, fromZ - 4096.0f );
		simTraceBox( &tr, a, b, envMins, envMaxs, MASK_PLAYERSOLID );
		if ( tr.startsolid || tr.allsolid ) continue;
		if ( tr.fraction >= 1.0f ) return 0;
		*restZ = tr.endpos[2];
		if ( normalZ ) *normalZ = tr.plane.normal[2];
		return 1;
	}
	return 0;
}

float envJumpApex( const simWorld *w, const float *at, int jumpTime,
	float *profile, int maxProfile, int *profileCount ) {
	simPlayer p;
	simCmd cmd;
	vec3_t origin;
	float restZ, best = -1.0f;
	int i, left = 0;

	if ( at ) VectorCopy( at, origin );
	else VectorCopy( w->spawnOrigin, origin );
	if ( profileCount ) *profileCount = 0;
	simPlacePlayer( w, &p, origin, 0.0f );
	memset( &cmd, 0, sizeof( cmd ) );
	for ( i = 0; i < 2000 / simStepMs; i++ ) simStep( w, &p, &cmd );
	if ( !simGrounded( &p.ps ) ) return -1.0f;
	restZ = p.ps.origin[2];
	p.ps.stats[SIM_STAT_JUMPTIME] = jumpTime;
	for ( i = 0; i < 4000 / simStepMs; i++ ) {
		float rise;
		cmd.up = i == 0 ? 127 : 0;
		simStep( w, &p, &cmd );
		rise = p.ps.origin[2] - restZ;
		if ( profile && profileCount && *profileCount < maxProfile ) profile[( *profileCount )++] = rise;
		if ( rise > best ) best = rise;
		if ( !simGrounded( &p.ps ) ) left = 1;
		else if ( left ) break;
	}
	return left ? best : -1.0f;
}

/* one placed attempt: does a runner at z end up standing at topRest? */
static int envStepsUp( const simWorld *w, float x, float y, float z, float dx, float dy,
	float speed, float topRest ) {
	simPlayer p;
	simCmd cmd;
	vec3_t o;
	float yaw = atan2f( dy, dx ) * ( 180.0f / ( float )M_PI );
	int i;
	VectorSet( o, x, y, z );
	simPlacePlayer( w, &p, o, yaw );
	p.ps.groundEntityNum = ENTITYNUM_NONE;
	VectorSet( p.ps.velocity, dx * speed, dy * speed, 0.0f );
	memset( &cmd, 0, sizeof( cmd ) );
	cmd.forward = 127;
	cmd.yaw = yaw;
	for ( i = 0; i < 4; i++ ) {
		simStep( w, &p, &cmd );
		if ( p.ps.origin[2] >= topRest - 0.5f
			&& ( p.ps.origin[0] - x ) * dx + ( p.ps.origin[1] - y ) * dy > 1.0f )
			return 1;
	}
	return 0;
}

float envStepThreshold( const simWorld *w, float x, float y, float dx, float dy,
	float speed, float lowZ, float topRest ) {
	float lo = lowZ, hi = topRest + 2.0f;
	if ( envStepsUp( w, x, y, lo, dx, dy, speed, topRest ) ) return lo;
	if ( !envStepsUp( w, x, y, hi, dx, dy, speed, topRest ) ) return 1e9f;
	while ( hi - lo > 0.01f ) {
		float mid = 0.5f * ( lo + hi );
		if ( envStepsUp( w, x, y, mid, dx, dy, speed, topRest ) ) hi = mid;
		else lo = mid;
	}
	return hi;
}

/* ---- the route ---- */

typedef struct {
	float x, y, s;        /* position and arclength */
	float rest, nz;       /* floor rest origin under it and its normal */
	int ok;
	int barrier;          /* first sample after a launch flight, a teleport
	                       * or a push: no takeoff before it counts */
} envSample;

typedef struct {
	float s, x, y;        /* where the rise is read */
	float takeoffRest, topRest, rise;
	float tx, ty;         /* the takeoff floor's sample */
	float fx, fy, dx, dy; /* the face contact and the approach direction */
	float threshold, apex, margin;
	float djApex, djMargin;
	int djCandidates;     /* approach floors in the double-jump band */
	float djLo, djHi;     /* that band: rises over a first jump's floor */
	float takeoffNz;
	int slopes;           /* sloped floor samples in the approach */
	int blocked;          /* no origin gets on the top */
	int launch;           /* takes off from a slope: a ramp launch */
} envStep;

/* the points after which the route file says the game moves the runner
 * ("# teleport" and "# push" lines nav writes), in stitchLoadLine's
 * numbering of the data rows */
static int *envCuts( const char *path, int n ) {
	FILE *f = fopen( path, "r" );
	int *cut = calloc( n > 0 ? (unsigned long)(n) : 1, sizeof( int ) );
	char line[256];
	int idx = -1;
	if ( !f ) return cut;
	while ( fgets( line, sizeof( line ), f ) ) {
		float x, y;
		if ( !strncmp( line, "# teleport", 10 ) || !strncmp( line, "# push", 6 ) ) {
			if ( idx >= 0 && idx < n ) cut[idx] = 1;
			continue;
		}
		if ( line[0] != '#' && sscanf( line, "%f %f", &x, &y ) == 2 ) idx++;
	}
	fclose( f );
	return cut;
}

/* the launches nav wrote ("# launch at N ups"): the slowest speed its
 * flight found reaching the landing, before data row idx */
typedef struct { int idx; float ups, yaw; } envLaunch;

static int envLaunches( const char *path, envLaunch *out, int cap ) {
	FILE *f = fopen( path, "r" );
	char line[256];
	int idx = -1, count = 0;
	if ( !f ) return 0;
	while ( fgets( line, sizeof( line ), f ) ) {
		float x, y, ups, yaw = 0.0f;
		if ( sscanf( line, "# launch at %f ups yaw %f", &ups, &yaw ) >= 1 ) {
			if ( count < cap ) { out[count].idx = idx; out[count].ups = ups; out[count].yaw = yaw; count++; }
			continue;
		}
		if ( line[0] != '#' && sscanf( line, "%f %f", &x, &y ) == 2 ) idx++;
	}
	fclose( f );
	return count;
}

static int envSampleRoute( const refPoint *refs, const int *cut, int n, envSample **out ) {
	int cap = 1024, count = 0, i, barrier = 0;
	envSample *s = malloc( (unsigned long)(cap) * sizeof( *s ) );
	float arc = 0.0f, lastRest = refs[0].z;
	for ( i = 0; i + 1 < n; i++ ) {
		float dx = refs[i + 1].x - refs[i].x, dy = refs[i + 1].y - refs[i].y;
		float len = sqrtf( dx * dx + dy * dy );
		int k, parts = ( int )(float)(ceilf( len / ENV_SAMPLE ));
		if ( refs[i].air || refs[i + 1].air || cut[i] ) {
			/* a launch flight or a trigger move is no floor: skip to
			 * its end, and judge no step across it */
			if ( !cut[i] ) arc += len;
			barrier = 1;
			continue;
		}
		if ( parts < 1 ) parts = 1;
		for ( k = 0; k < parts; k++ ) {
			float f = ( float )k / (float)(parts);
			envSample e;
			float z = refs[i].z + ( refs[i + 1].z - refs[i].z ) * f;
			if ( refs[i].z == 0.0f && refs[i + 1].z == 0.0f ) z = lastRest;
			e.x = refs[i].x + dx * f;
			e.y = refs[i].y + dy * f;
			e.s = arc + len * f;
			e.ok = envFloorAt( e.x, e.y, z, &e.rest, &e.nz );
			/* a floor far under the route's own height is a pit the
			 * route flies over (a nav jump edge, a demo arc), not a
			 * place the runner stands */
			if ( e.ok && z - e.rest > ENV_GAP ) e.ok = 0;
			if ( e.ok ) lastRest = e.rest;
			e.barrier = barrier;
			barrier = 0;
			if ( count == cap ) { cap *= 2; s = realloc( s, (unsigned long)(cap) * sizeof( *s ) ); }
			s[count++] = e;
		}
		arc += len;
	}
	*out = s;
	return count;
}

/* the rise band a first jump can land on within the CPM window: on the
 * way down (no landing while rising: PM_GroundTrace kicks a rising box
 * off the floor) at or before 400 ms, standing on a top it falls onto
 * or one PM_StepSlideMove lifts it onto */
static void envDjBand( const float *profile, int count, float stepRise, float *lo, float *hi ) {
	int k;
	*lo = 1e9f;
	*hi = -1e9f;
	for ( k = 1; k < count && ( k + 1 ) * simStepMs <= ENV_DJ_MS; k++ ) {
		if ( profile[k] > profile[k - 1] ) continue;   /* still rising */
		if ( profile[k] < *lo ) *lo = profile[k];
		if ( profile[k] + stepRise > *hi ) *hi = profile[k] + stepRise;
	}
}

static int envFindSteps( const simWorld *w, const envSample *s, int n, float window,
	float speed, envStep **out ) {
	int cap = 16, count = 0, i, j;
	envStep *st = malloc( (unsigned long)(cap) * sizeof( *st ) );
	float profile[256], djLo, djHi, stepRise;
	int profileCount = 0;
	for ( i = 1; i < n; i++ ) {
		int best = -1;
		float takeoff = -1e9f;
		envStep e;
		if ( !s[i].ok ) continue;
		/* the highest floor in the window, and always the last floor
		 * stood on: a long jump takes off further back than any window */
		for ( j = i - 1; j >= 0 && ( s[i].s - s[j].s <= window || best < 0 ); j-- ) {
			if ( s[j + 1].barrier ) break;
			if ( !s[j].ok ) continue;
			if ( s[j].rest > takeoff ) { takeoff = s[j].rest; best = j; }
		}
		if ( best < 0 || s[i].rest - takeoff <= ENV_STEPSIZE + 0.5f ) continue;
		/* only the first sample of a rise: the next ones are on the top */
		if ( s[i - 1].ok && s[i - 1].rest >= s[i].rest - 0.5f ) continue;
		memset( &e, 0, sizeof( e ) );
		e.s = s[i].s;
		e.x = s[i].x;
		e.y = s[i].y;
		e.takeoffRest = takeoff;
		e.topRest = s[i].rest;
		e.rise = s[i].rest - takeoff;
		e.tx = s[best].x;
		e.ty = s[best].y;
		/* the face: run the box at the takeoff height along the route
		 * from the last sample before the rise until it stops */
		{
			int k = i - 1;
			float ddx, ddy, len;
			trace_t tr;
			vec3_t a, b;
			while ( k > 0 && s[i].s - s[k].s < 16.0f ) k--;
			ddx = s[i].x - s[k].x;
			ddy = s[i].y - s[k].y;
			len = sqrtf( ddx * ddx + ddy * ddy );
			if ( len < 1e-3f ) continue;
			e.dx = ddx / len;
			e.dy = ddy / len;
			VectorSet( a, s[k].x, s[k].y, takeoff + 0.25f );
			VectorSet( b, s[i].x + e.dx * 64.0f, s[i].y + e.dy * 64.0f, takeoff + 0.25f );
			simTraceBox( &tr, a, b, envMins, envMaxs, MASK_PLAYERSOLID );
			if ( tr.startsolid ) continue;
			e.fx = tr.endpos[0];
			e.fy = tr.endpos[1];
			e.threshold = envStepThreshold( w, e.fx, e.fy, e.dx, e.dy, speed, takeoff, e.topRest );
			/* a diagonal arrival can meet the lip at a corner; the
			 * square approach along the face normal is the lenient one */
			if ( tr.fraction < 1.0f && tr.plane.normal[2] < 0.7f ) {
				float nx = -tr.plane.normal[0], ny = -tr.plane.normal[1];
				float nl = sqrtf( nx * nx + ny * ny );
				if ( nl > 1e-3f ) {
					float t2 = envStepThreshold( w, e.fx, e.fy, nx / nl, ny / nl, speed, takeoff, e.topRest );
					if ( t2 < e.threshold ) {
						e.threshold = t2;
						e.dx = nx / nl;
						e.dy = ny / nl;
					}
				}
			}
		}
		e.launch = s[best].nz < 0.999f;
		e.takeoffNz = s[best].nz;
		e.blocked = e.threshold > 1e8f;
		{
			vec3_t at;
			VectorSet( at, e.tx, e.ty, takeoff + 1.0f );
			profileCount = 0;
			e.apex = envJumpApex( w, at, 0, profile, 256, &profileCount );
			if ( e.apex < 0.0f ) {
				/* no standing jump there (a slope, a lip): the open-floor
				 * apex is the same pmove, so use the spawn's */
				profileCount = 0;
				e.apex = envJumpApex( w, NULL, 0, profile, 256, &profileCount );
			}
			e.margin = e.blocked ? -1e9f : takeoff + e.apex - e.threshold;
			/* how far the step-up lifts past the pre-move origin */
			stepRise = e.blocked ? 0.0f : e.topRest - e.threshold;
			envDjBand( profile, profileCount, stepRise, &djLo, &djHi );
			e.djLo = djLo;
			e.djHi = djHi;
			e.djApex = envJumpApex( w, at, ENV_DJ_MS, NULL, 0, NULL );
			e.djMargin = e.blocked ? -1e9f : takeoff + e.djApex - e.threshold;
		}
		/* the approach: floors before the takeoff that a first jump
		 * lands on in time, and sloped floors */
		for ( j = i - 1; j >= 0 && s[i].s - s[j].s <= window + 512.0f; j-- ) {
			float d;
			if ( s[j + 1].barrier ) break;
			if ( !s[j].ok ) continue;
			if ( s[j].nz < 0.999f && s[j].nz >= 0.7f ) e.slopes++;
			d = takeoff - s[j].rest;
			if ( d >= djLo && d <= djHi ) e.djCandidates++;
		}
		if ( count == cap ) { cap *= 2; st = realloc( st, (unsigned long)(cap) * sizeof( *st ) ); }
		st[count++] = e;
	}
	*out = st;
	return count;
}

static float samplesNz( const envStep *e ) { return e->takeoffNz; }

static int envNavRoute( const simWorld *w, const char *bsp, float apex, const char *out ) {
	navParams np;
	navGraph *g;
	int pts;
	navDefaults( &np );
	np.jumpApex = apex;
	g = navOpen( w, bsp, &np );
	if ( !g ) return -1;
	if ( navLegs( g ) < 2 ) { navFree( g ); return -1; }
	pts = navWriteRuler( g, w, out, NULL );
	navFree( g );
	return pts;
}

int envelopeMain( const simWorld *w, int argc, char **argv ) {
	const char *route = NULL, *navOut = NULL;
	float speed = 900.0f, window = 256.0f;
	float apex32, needApex = -1.0f, routeLen;
	int i, n, ns, nsteps, nav32 = -1, fails = 0, sweep = 0;
	refPoint *refs = NULL;
	envSample *samples = NULL;
	envStep *steps = NULL;
	char tmp[256];
	float worst = 1e9f, maxLaunch = 0.0f, maxLaunchArc = 0.0f;
	int worstIdx = -1, launchSteps = 0;

	for ( i = 3; i < argc; i++ ) {
		if ( !strcmp( argv[i], "--route" ) && i + 1 < argc ) route = argv[++i];
		else if ( !strcmp( argv[i], "--speed" ) && i + 1 < argc ) speed = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--window" ) && i + 1 < argc ) window = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--nav-out" ) && i + 1 < argc ) navOut = argv[++i];
		else if ( !strcmp( argv[i], "--launches" ) ) sweep = 1;
		else {
			fprintf( stderr, "envelope: unknown option %s\n", argv[i] );
			return 2;
		}
	}

	{
		float profile[256];
		int pc = 0, k;
		apex32 = envJumpApex( w, NULL, 0, profile, 256, &pc );
		printf( "envelope: %s, cpm, %d ms\n", w->name, simStepMs );
		printf( "envelope: jump apex %.2f over the spawn floor (", (double)(apex32) );
		for ( k = 0; k < pc && k < 24; k++ ) printf( "%s%.2f", k ? " " : "", (double)(profile[k]) );
		printf( ")\n" );
		printf( "envelope: double-jump apex %.2f (window open)\n",
			(double)(envJumpApex( w, NULL, ENV_DJ_MS, NULL, 0, NULL )) );
	}

	/* the 8 ms nav graph: is there any route at the real apex? */
	{
		snprintf( tmp, sizeof( tmp ), "%s", navOut ? navOut : "/tmp/puffling-envelope-nav.txt" );
		nav32 = envNavRoute( w, w->name, apex32, tmp ) > 0;
		printf( "envelope: nav at apex %.2f: %s\n", (double)(apex32), nav32 ? "the finish is reachable" : "no route to the finish" );
		if ( !nav32 ) {
			float lo = apex32, hi = 160.0f;
			if ( envNavRoute( w, w->name, hi, tmp ) <= 0 ) {
				printf( "envelope: nav finds no route even at apex %.0f\n", (double)(hi) );
			} else {
				while ( hi - lo > 0.25f ) {
					float mid = 0.5f * ( lo + hi );
					if ( envNavRoute( w, w->name, mid, tmp ) > 0 ) hi = mid;
					else lo = mid;
				}
				needApex = hi;
				envNavRoute( w, w->name, hi, tmp );
				printf( "envelope: nav needs apex %.2f (%.2f over this tick's)\n", (double)(needApex), (double)(needApex - apex32) );
			}
		}
		if ( !route && ( nav32 || needApex > 0 ) ) route = tmp;
	}
	if ( !route ) {
		/* nav cannot express every route: weapon jumps, gaps over its
		 * speed cap. That is unknown, not a failed envelope */
		printf( "envelope: no route to check\n" );
		printf( "envelope: summary map=%s route=0 steps=0 largest=0.00 threshold=0.00 apex=%.2f margin=+0.00 nav32=no needApex=-1.00 launch=0@0 verdict=UNKNOWN\n",
			w->name, (double)(apex32) );
		return 3;
	}

	n = stitchLoadLine( route, w, &refs );
	if ( n < 2 ) {
		fprintf( stderr, "envelope: cannot load route %s\n", route );
		return 2;
	}
	{
		int *cut = envCuts( route, n );
		ns = envSampleRoute( refs, cut, n, &samples );
		free( cut );
	}
	routeLen = ns ? samples[ns - 1].s : 0.0f;
	nsteps = envFindSteps( w, samples, ns, window, speed, &steps );
	printf( "envelope: route %s, %d points, %.0f units, %d steps over %.0f\n",
		route, n, (double)(routeLen), nsteps, (double)(ENV_STEPSIZE) );
	for ( i = 0; i < nsteps; i++ ) {
		const envStep *e = &steps[i];
		int pass = !e->blocked && e->margin >= 0.0f;
		if ( e->launch ) {
			launchSteps++;
			printf( "  step %d at arc %.0f (%.0f %.0f): rise %.2f from a sloped floor (rest %.2f, normal z %.3f): a ramp launch, not judged by the step test\n",
				i + 1, (double)(e->s), (double)(e->x), (double)(e->y), (double)(e->rise), (double)(e->takeoffRest), (double)(samplesNz( e )) );
			continue;
		}
		if ( !pass ) fails++;
		if ( e->margin < worst ) { worst = e->margin; worstIdx = i; }
		printf( "  step %d at arc %.0f (%.0f %.0f): rise %.2f (rest %.2f -> %.2f), face %.2f %.2f dir %.2f %.2f\n",
			i + 1, (double)(e->s), (double)(e->x), (double)(e->y), (double)(e->rise), (double)(e->takeoffRest), (double)(e->topRest), (double)(e->fx), (double)(e->fy), (double)(e->dx), (double)(e->dy) );
		if ( e->blocked )
			printf( "    threshold: none (no origin gets onto the top)\n" );
		else
			printf( "    threshold %.2f, apex origin %.2f (rise %.2f), margin %+.2f  %s\n",
				(double)(e->threshold), (double)(e->takeoffRest + e->apex), (double)(e->apex), (double)(e->margin), pass ? "PASS" : "FAIL" );
		if ( !pass && !e->blocked )
			printf( "    double jump: apex origin %.2f, margin %+.2f; needs a first jump landing %.2f..%.2f below the takeoff within %d ms: %d approach floors in that band%s\n",
				(double)(e->takeoffRest + e->djApex), (double)(e->djMargin), (double)(e->djLo), (double)(e->djHi), ENV_DJ_MS, e->djCandidates,
				e->djCandidates ? " (candidate)" : "" );
		if ( e->slopes )
			printf( "    %d sloped floor samples in the approach: a ramp jump is not modeled here\n", e->slopes );
	}
	{
		envLaunch launches[64];
		int nl = envLaunches( route, launches, 64 ), k;
		float a = 0.0f;
		int seg = 0;
		for ( k = 0; k < nl; k++ ) {
			/* the arc of the takeoff point */
			while ( seg < launches[k].idx && seg + 1 < n ) {
				if ( !refs[seg].air && !refs[seg + 1].air )
					a += hypotf( refs[seg + 1].x - refs[seg].x, refs[seg + 1].y - refs[seg].y );
				seg++;
			}
			{
				float need = launches[k].ups;
				printf( "  launch %d at arc %.0f (%.0f %.0f %.0f) yaw %.0f: nav's ladder lands at %.0f ups",
					k + 1, (double)(a), (double)(refs[seg].x), (double)(refs[seg].y), (double)(refs[seg].z), (double)(launches[k].yaw), (double)(launches[k].ups) );
				if ( sweep ) {
					/* the landing: the first floor point after the flight */
					int m = seg + 1;
					while ( m < n && refs[m].air ) m++;
					if ( m < n ) {
						float from[3] = { refs[seg].x, refs[seg].y, refs[seg].z };
						float to[3] = { refs[m].x, refs[m].y, refs[m].z };
						float v = launchSlowest( w, from, launches[k].yaw, to, 64.0f, 320.0f,
							launches[k].ups, 25.0f, 45.0f, 5.0f, 12, 0, NULL, NULL );
						if ( v > 0.0f ) {
							printf( "; swept, the slowest landing is %.0f ups", (double)(v) );
							need = v;
						} else
							printf( "; the sweep finds no landing up to it" );
					}
				}
				printf( "\n" );
				if ( need > maxLaunch ) { maxLaunch = need; maxLaunchArc = a; }
			}
		}
	}
	if ( worstIdx >= 0 ) {
		const envStep *e = &steps[worstIdx];
		printf( "envelope: largest need: step %d, rise %.2f, threshold %.2f, apex origin %.2f, margin %+.2f\n",
			worstIdx + 1, (double)(e->rise), (double)(e->threshold), (double)(e->takeoffRest + e->apex), (double)(e->margin) );
	}
	printf( "envelope: summary map=%s route=%.0f steps=%d largest=%.2f threshold=%.2f apex=%.2f margin=%+.2f nav32=%s needApex=%.2f launch=%.0f@%.0f verdict=%s\n",
		w->name, (double)(routeLen), nsteps - launchSteps,
		worstIdx >= 0 ? (double)(steps[worstIdx].rise) : (double)(0.0f),
		worstIdx >= 0 ? (double)(steps[worstIdx].threshold) : (double)(0.0f),
		worstIdx >= 0 ? (double)(steps[worstIdx].takeoffRest + steps[worstIdx].apex) : (double)(0.0f),
		worstIdx >= 0 ? (double)(steps[worstIdx].margin) : (double)(0.0f),
		nav32 < 0 ? "skipped" : nav32 ? "yes" : "no", (double)(needApex), (double)(maxLaunch), (double)(maxLaunchArc),
		fails || nav32 == 0 ? "FAIL" : "PASS" );
	free( refs );
	free( samples );
	free( steps );
	return fails || nav32 == 0 ? 1 : 0;
}
