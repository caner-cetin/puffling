/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Demo-trajectory stitching: given the world-record run's positions and
 * velocities, reconstruct an open-loop input plan that follows it. The
 * runner is projected onto the reference polyline; each window of constant
 * commands is chosen by simulation to maximize along-line progress while
 * holding the cross-track small and the velocity near the recorded
 * profile, so the plan keeps the record's pace instead of zigzagging
 * point to point. This is the demo-import half of Phase 3: the engine's
 * own cl_tasDump can produce the reference file from any recorded demo. */
#include "stitch.h"
#include "nav.h"
#include "search.h"
#include "cpmact.h"
#include "xalloc.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* the window grid: yaw sweeping around the aim heading, all key pairs,
 * and jump press patterns within the window, including the landing-aware
 * auto hop (release in the air, press again just before the landing tick,
 * so the jump is held exactly when ground arrives). The grid also
 * carries the pure side strafe at its own gain yaw: an aim-relative grid
 * misses it whenever the aim is more than 30 degrees off the velocity,
 * which is every sharp corner of the cpm_1 line. */
int stitchBuildActions( [[maybe_unused]] const simWorld *w, const simPlayer *p, const refPoint *aim, stitchAction *out, int cap ) {
	int n = 0, side, k;
	/* four jump shapes: never, held from the window's first tick, pressed
	 * on its last tick, and the landing-aware hop (jumpFrom 2: press the
	 * tick ground arrives, then release and re-press just before the
	 * landing). */
	static const int jumpPatterns[][2] = {
		{ 0, 0 }, { 1, 1 }, { 0, 1 }, { 2, 0 },
	};
	static const int jumpCount = ( int )( sizeof( jumpPatterns ) / sizeof( jumpPatterns[0] ) );
	float toAim = (float)((double)(atan2f( aim->y - p->ps.origin[1], aim->x - p->ps.origin[0] ) * 180.0f) / M_PI);
	{
		static const float cpmOffsets[] = { 0.0f, 4.0f, 10.0f, 20.0f, 35.0f, 50.0f, 70.0f };
		static const float aimOffsets[] = { -20.0f, -10.0f, 0.0f, 10.0f, 20.0f };
		float vhd = 90.0f;
		int j;
		if ( p->ps.velocity[0] * p->ps.velocity[0] + p->ps.velocity[1] * p->ps.velocity[1] > 1.0f )
			vhd = (float)((double)(atan2f( p->ps.velocity[1], p->ps.velocity[0] ) * 180.0f) / M_PI);
		#define STITCH_PUSH( f, r, y ) do { \
			for ( j = 0; j < jumpCount && n < cap; j++ ) { \
				out[n].forward = ( f ); out[n].right = ( r ); \
				out[n].jumpFrom = jumpPatterns[j][0]; out[n].jumpLen = jumpPatterns[j][1]; \
				out[n].yaw = ( y ); n++; \
			} } while ( 0 )
		for ( side = -1; side <= 1; side += 2 ) {
			float gain = searchAnalyticYaw( &p->ps, side, vhd );
			for ( k = 0; k < ( int )( sizeof( cpmOffsets ) / sizeof( cpmOffsets[0] ) ); k++ )
				STITCH_PUSH( 0, -side * 127, gain + (float)side * cpmOffsets[k] );
			for ( k = 0; k < ( int )( sizeof( cpmOffsets ) / sizeof( cpmOffsets[0] ) ); k++ )
				STITCH_PUSH( 0, -side * 127, toAim - (float)side * 90.0f + (float)side * cpmOffsets[k] );
			/* the diagonal keeps accel 1 at wishspeed ps.speed: the
			 * straight-line gainer */
			gain = cpmActDiagonalYaw( &p->ps, side, 0, vhd );
			STITCH_PUSH( 127, -side * 127, gain - (float)side * 4.0f );
			STITCH_PUSH( 127, -side * 127, gain );
			STITCH_PUSH( 127, -side * 127, gain + (float)side * 4.0f );
		}
		/* forward-only air control, and the ground/diagonal aim moves */
		for ( k = 0; k < ( int )( sizeof( aimOffsets ) / sizeof( aimOffsets[0] ) ); k++ )
			STITCH_PUSH( 127, 0, toAim + aimOffsets[k] );
		for ( k = -2; k <= 2; k++ )
			STITCH_PUSH( 127, -127, toAim + 45.0f + ( float ) k * 10.0f );
		for ( k = -2; k <= 2; k++ )
			STITCH_PUSH( 127, 127, toAim - 45.0f + ( float ) k * 10.0f );
		STITCH_PUSH( 127, 0, vhd );
		STITCH_PUSH( 0, 0, toAim );
		STITCH_PUSH( -127, 0, toAim );
		#undef STITCH_PUSH
	}
	return n;
}

void stitchApplyAction( const simWorld *w, simPlayer *p, const stitchAction *a,
	const stitchCfg *cfg, plan *out ) {
	int t;
	for ( t = 0; t < cfg->windowTicks; t++ ) {
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		cmd.forward = a->forward;
		cmd.right = a->right;
		if ( a->jumpFrom == 2 ) {
			/* landing-aware hop: press on the ground and again just
			 * before the landing tick, release otherwise, the cl_tas
			 * controller's timing rule */
			cmd.up = simGrounded( &p->ps ) ? ( ( p->ps.pm_flags & PMF_JUMP_HELD ) ? 0 : 127 )
				: ( p->ps.velocity[2] < 0 && searchLandingNear( w, &p->ps, 3 ) ) ? 127 : 0;
		} else {
			cmd.up = ( t >= cfg->windowTicks - 1 || a->jumpFrom ) && a->jumpLen ? 127 : 0;
		}
		cmd.yaw = a->yaw;
		cmd.pitch = 0;
		simStep( w, p, &cmd );
		if ( out ) planPush( out, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, 0, cmd.attack );
	}
}

/* ---- reference polyline ---- */

/* cumulative arclength at each ref, so projection gives one number.
 * After the refCount arclengths the array carries lookup tables the hot
 * loops use (a hop asks for the projection, the aim and a dozen
 * clearance points every tick, and linear scans of a 182-point ruler were
 * 30% of the kragle lattice's time):
 *   [n, 5n)   each segment's x/y bounding box: x0 x1 y0 y1
 *   [5n, 6n)  the first air point at or after each index (n: none)
 *   [6n, 7n)  the first warp point at or after each index (n: none)
 *   [7n]      n itself, so a caller passing another count gets the scans */
#define ARC_TABLES( n ) ( 7 * ( n ) + 1 )
float *stitchBuildArc( const refPoint *refs, int refCount ) {
	float *arc = xmallocarray( ( size_t )ARC_TABLES( refCount ), sizeof( float ) );
	int i, nextAir, nextWarp;
	arc[0] = 0;
	for ( i = 1; i < refCount; i++ ) {
		float dx = refs[i].x - refs[i-1].x, dy = refs[i].y - refs[i-1].y;
		/* a teleport covers its chord in no time: counting it as distance
		 * left makes the heuristic overprice every state before the pad,
		 * and the next segment's arc runs on from the trigger */
		arc[i] = refs[i].warp ? arc[i-1] : arc[i-1] + sqrtf( dx * dx + dy * dy );
	}
	for ( i = 0; i < refCount; i++ ) {
		float *b = arc + refCount + 4 * i;
		int j = i + 1 < refCount ? i + 1 : i;
		b[0] = fminf( refs[i].x, refs[j].x );
		b[1] = fmaxf( refs[i].x, refs[j].x );
		b[2] = fminf( refs[i].y, refs[j].y );
		b[3] = fmaxf( refs[i].y, refs[j].y );
	}
	nextAir = nextWarp = refCount;
	for ( i = refCount - 1; i >= 0; i-- ) {
		if ( refs[i].air ) nextAir = i;
		if ( refs[i].warp ) nextWarp = i;
		arc[5 * refCount + i] = ( float )nextAir;
		arc[6 * refCount + i] = ( float )nextWarp;
	}
	arc[7 * refCount] = ( float )refCount;
	return arc;
}

static int arcHasTables( const float *arc, int refCount ) {
	return refCount > 0 && ( int )arc[7 * refCount] == refCount;
}

/* the first index in [lo, n) whose arclength is >= s (strict: > s), n if
 * none: arclengths never decrease, so this is the linear scan's answer */
static int arcLowerBound( const float *arc, int lo, int n, float s, int strict ) {
	int hi = n;
	while ( lo < hi ) {
		int mid = lo + ( hi - lo ) / 2;
		if ( strict ? arc[mid] > s : arc[mid] >= s ) hi = mid;
		else lo = mid + 1;
	}
	return lo;
}

/* A ruler written by `puffling nav` brings its cost-to-go field: progress
 * along it is the field's remaining distance to the finish, scaled to
 * the ruler's arc, instead of the nearest point on the polyline. The
 * field follows every floor, level and gap of the map, so a runner above
 * an earlier part of the route (cpm_1 returns over its own outbound
 * corridor) is scored by where it actually is. The polyline still gives
 * the cross-track distance and the aim points. */
static const refPoint *g_navRefs;
static navGraph *g_nav;
static float g_navSpawnCost;
float stitchNavMaxLaunch;
int stitchNavPads;
int stitchNavFieldOff;
/* a demo line can carry z as well as x/y; the chase then keeps the
 * outbound and return corridors of a stacked map apart. The nav field
 * uses the wider 160-unit jump slack; a demo line uses 24. */
static int g_demoZAware;
static float g_demoZSlack = 160.0f;

/* Four segments at a time: stitchProjectLine's local window is fifteen
 * segments wide and every projection evaluates it (a hop roll asks for
 * one, and the lattice rolls many hops). The lanes carry the same
 * ex/ey, len2, t, px/py and d arithmetic as projectSeg. The expressions
 * are written in projectSeg's association order, so the compiler
 * contracts each lane to the same fma; the scan below still compares
 * lanes in index order (the strict minimum), and the winner's arclength
 * gets one scalar sqrtf. A warp chord or a degenerate segment is marked
 * far in its own lane; it can never win and its s is never taken. */
typedef float v4f __attribute__((ext_vector_type(4)));
typedef int v4i __attribute__((ext_vector_type(4)));
#define STITCH_WARP_REACH 600.0f

/* a lane-wise select without the warning a vector ?: raises; ext_vector
 * comparison masks are all-ones, so this is the bsl the backend wants */
static inline v4f stitchSelect( v4i mask, v4f yes, v4f no ) {
	v4i y = __builtin_bit_cast( v4i, yes );
	v4i n = __builtin_bit_cast( v4i, no );
	return __builtin_bit_cast( v4f, ( y & mask ) | ( n & ~mask ) );
}

static inline void projectSeg4( const refPoint *refs, int i, const float *origin,
	int zAware, float slack, v4f *dOut, v4f *tOut, v4f *len2Out ) {
	v4f x0 = { refs[i].x, refs[i+1].x, refs[i+2].x, refs[i+3].x };
	v4f y0 = { refs[i].y, refs[i+1].y, refs[i+2].y, refs[i+3].y };
	v4f x1 = { refs[i+1].x, refs[i+2].x, refs[i+3].x, refs[i+4].x };
	v4f y1 = { refs[i+1].y, refs[i+2].y, refs[i+3].y, refs[i+4].y };
	v4f ex = x1 - x0;
	v4f ey = y1 - y0;
	v4f len2 = ex * ex + ey * ey;
	v4f dx = origin[0] - x0;
	v4f dy = origin[1] - y0;
	v4f t = ( dx * ex + dy * ey ) / len2;
	v4f px, py, d;
	v4i special = len2 < 1e-6f;
	v4i warp = { refs[i+1].warp, refs[i+2].warp, refs[i+3].warp, refs[i+4].warp };
	v4i zone = { refs[i].zone, refs[i+1].zone, refs[i+2].zone, refs[i+3].zone };
	v4i far;

	t = __builtin_elementwise_max( t, (v4f){ 0.0f, 0.0f, 0.0f, 0.0f } );
	t = __builtin_elementwise_min( t, (v4f){ 1.0f, 1.0f, 1.0f, 1.0f } );
	px = x0 + ex * t - origin[0];
	py = y0 + ey * t - origin[1];
	d = px * px + py * py;
	if ( zAware ) {
		v4f z0 = { refs[i].z, refs[i+1].z, refs[i+2].z, refs[i+3].z };
		v4f z1 = { refs[i+1].z, refs[i+2].z, refs[i+3].z, refs[i+4].z };
		v4f dz = __builtin_elementwise_abs( origin[2] - ( z0 + t * ( z1 - z0 ) ) ) - slack;
		d = stitchSelect( dz > 0, __builtin_elementwise_fma( 4.0f * dz, dz, d ), d );
	}
	special |= warp != 0;
	d = stitchSelect( special, (v4f){ 1e30f, 1e30f, 1e30f, 1e30f }, d );
	far = ( zone > 0 ) & ( d > STITCH_WARP_REACH * STITCH_WARP_REACH );
	d = stitchSelect( far, (v4f){ 1e30f, 1e30f, 1e30f, 1e30f }, d );
	*dOut = d;
	*tOut = t;
	*len2Out = len2;
}

/* hot leaf: the segment projection is the body of stitchProjectLine's
 * timed loops. It is already inlined at all three call sites; pin it so
 * the per-tick projection can never become a call. */
__attribute__(( hot, always_inline ))
static inline float projectSeg( const refPoint *refs, const float *arc, int i, const float *origin, int zAware, float *s ) {
	float t, px, py, dx, dy, ex, ey, len2, d;
	/* the chord into a teleport destination is no place on the route:
	 * a runner beside it (kragle's 78 north bar beside the t3-to-t7
	 * chord) would score the far side of the map as progress */
	if ( refs[i+1].warp ) return 1e30f;
	/* past a teleport the line only counts near itself: a teleported
	 * runner stands at the destination, so a runner still before the
	 * pad that happens to be nearer the far section's line (kragle's 78
	 * north bar, 3,000 units from 89) has made no progress there */
	ex = refs[i+1].x - refs[i].x;
	ey = refs[i+1].y - refs[i].y;
	len2 = ex * ex + ey * ey;
	if ( len2 < 1e-6f ) return 1e30f;
	dx = origin[0] - refs[i].x;
	dy = origin[1] - refs[i].y;
	t = ( dx * ex + dy * ey ) / len2;
	if ( t < 0 ) t = 0;
	if ( t > 1 ) t = 1;
	px = refs[i].x + ex * t - origin[0];
	py = refs[i].y + ey * t - origin[1];
	d = px * px + py * py;
	if ( zAware ) {
		/* a level above or below the line is far from it: jumps and
		 * launches stay within the slack, stacked corridors do not */
		float slack = refs == g_navRefs ? 160.0f : g_demoZSlack;
		float dz = fabsf( origin[2] - ( refs[i].z + t * ( refs[i+1].z - refs[i].z ) ) ) - slack;
		if ( dz > 0 ) d += 4.0f * dz * dz;
	}
	*s = arc[i] + t * sqrtf( len2 );
	if ( refs[i].zone > 0 && d > STITCH_WARP_REACH * STITCH_WARP_REACH ) return 1e30f;
	return d;
}

/* project origin onto the polyline near segment *seg; returns the
 * arclength, the cross-track distance through *cross, and updates *seg.
 * Far off the line the tracker may have lost the runner, so re-scan all
 * segments instead of trusting the local window. */
/* The arclength to aim at from sNow: the lookahead, clamped so that a
 * launch flight is never a place to run to. The ruler's flight samples are
 * airborne and the floor only returns at the landing, so a lookahead that
 * runs into them aims the runner off the floor and across the void (cpm_1:
 * the aim led west over the bowl that throws it, and 200,599 states never
 * got past the bowl's edge). Before a flight, aim at its launch site;
 * inside it, at its landing. */
float stitchAimArc( const refPoint *refs, const float *arc, int refCount, float sNow, float look,
	int airborne, float *yawOut ) {
	float lineLen = arc[refCount - 1];
	float target = sNow + look, site, land;
	int i, a0 = -1, a1;

	if ( target > lineLen ) target = lineLen;
	if ( arcHasTables( arc, refCount ) ) {
		/* the same first matches as the scans below, by table */
		int first = arcLowerBound( arc, 1, refCount, sNow, 1 );
		if ( first < refCount ) {
			int wi = ( int )arc[6 * refCount + first];
			if ( wi < refCount && target > arc[wi] ) target = arc[wi];
			i = ( int )arc[5 * refCount + first];
			if ( i + 1 < refCount ) a0 = i;
		}
	} else {
		/* never aim through a teleport: the destination is not in front */
		for ( i = 1; i < refCount; i++ )
			if ( refs[i].warp && sNow < arc[i] && target > arc[i] ) { target = arc[i]; break; }
		for ( i = 1; i + 1 < refCount; i++ ) {
			if ( arc[i] <= sNow || !refs[i].air ) continue;
			a0 = i;
			break;
		}
	}
	if ( a0 < 0 ) return target;
	for ( a1 = a0; a1 + 1 < refCount && refs[a1 + 1].air; a1++ );
	site = arc[a0 - 1];
	land = a1 + 1 < refCount ? arc[a1 + 1] : arc[a1];
	if ( airborne ) return land < target ? land : target;
	/* on the floor: the launch's own heading. Its flight turns back over
	 * the runner (a ramp throws you up and around), so the flight samples
	 * give no usable direction and the site does not either once the
	 * runner stands on the slope it points at. */
	if ( site - sNow <= look && refs[a0].hasLaunchYaw ) {
		*yawOut = refs[a0].launchYaw;
		return -1.0f;
	}
	if ( sNow < site )
		return site < target ? site : target;
	return land < target ? land : target;
}

/* The polyline projection: the position's arclength on the ruler itself.
 * Aiming must use this and never the nav field's progress. The field's
 * value is scaled to the route's cost-to-go, not to the polyline, and the
 * two diverge by hundreds of units wherever the ruler chords a pad flight
 * (cpm_1: 469 at the first pad's landing). Pointing the lookahead at a
 * field-derived arclength therefore aims the runner at a point behind
 * itself, and the search orbits the spot: cpm_1's frontier sat on that
 * landing for 44,670 states with the aim 173 degrees from the velocity. */
/* hot: called for every tick of stitch, tbeam's value and the hop key;
 * the profile shows its scan at the top of the search's own work. */
__attribute__(( hot ))
float stitchProjectLine( const refPoint *refs, const float *arc, int refCount,
	int *seg, const float *origin, float *cross ) {
	int i, zAware = refs == g_navRefs || g_demoZAware;
	float best = 1e30f, bestS = 0, s;
	int bestSeg = *seg;
	float slack = refs == g_navRefs ? 160.0f : g_demoZSlack;

	i = *seg - 3;
	if ( i < 0 ) i = 0;
	{
		int end = *seg + 12;
		if ( end > refCount - 1 ) end = refCount - 1;
		for ( ; i + 3 < end; i += 4 ) {
			v4f d4, t4, len24;
			int k;
			projectSeg4( refs, i, origin, zAware, slack, &d4, &t4, &len24 );
			for ( k = 0; k < 4; k++ ) {
				float d = d4[k];
				if ( d < best ) {
					best = d;
					bestS = arc[i+k] + t4[k] * sqrtf( len24[k] );
					bestSeg = i + k;
				}
			}
		}
		for ( ; i < end; i++ ) {
			float d;
			d = projectSeg( refs, arc, i, origin, zAware, &s );
			if ( d < best ) { best = d; bestS = s; bestSeg = i; }
		}
	}
	if ( best > 300 * 300 ) {
		/* the full rescan, pruned: a segment whose bounding box is
		 * farther than a known distance cannot be the minimum (the
		 * projection lies inside the box, and the z and warp terms only
		 * add), so skipping it leaves the index-order strict minimum,
		 * and with it the result, unchanged. The last answer on this
		 * thread usually gives that bound. */
		static thread_local int hint;
		float bound = best;
		int fast = arcHasTables( arc, refCount );
		if ( fast && hint >= 0 && hint + 1 < refCount ) {
			float hs, hd = projectSeg( refs, arc, hint, origin, zAware, &hs );
			if ( hd < bound ) bound = hd;
		}
		for ( i = 0; i + 1 < refCount; i++ ) {
			float d;
			if ( fast && bound < 1e29f ) {
				const float *b = arc + refCount + 4 * i;
				float ex = origin[0] < b[0] ? b[0] - origin[0] : origin[0] > b[1] ? origin[0] - b[1] : 0.0f;
				float ey = origin[1] < b[2] ? b[2] - origin[1] : origin[1] > b[3] ? origin[1] - b[3] : 0.0f;
				float lb = ex * ex + ey * ey;
				/* a margin for float rounding between the two formulas */
				if ( lb > bound + 0.02f * sqrtf( bound ) + 1.0f ) continue;
			}
			d = projectSeg( refs, arc, i, origin, zAware, &s );
			if ( d < best ) { best = d; bestS = s; bestSeg = i; }
		}
		hint = bestSeg;
	}
	*seg = bestSeg;
	*cross = sqrtf( best );
	return bestS;
}

float stitchProject( const refPoint *refs, const float *arc, int refCount,
	int *seg, const float *origin, float *cross ) {
	float s = stitchProjectLine( refs, arc, refCount, seg, origin, cross );
	if ( refs == g_navRefs && g_nav && g_navSpawnCost > 0 ) {
		float c = navCostToGo( g_nav, 1, origin );
		if ( c >= 0 ) {
			float total = arc[refCount - 1], f = 1.0f - c / g_navSpawnCost;
			if ( f < 0 ) f = 0;
			if ( f > 1 ) f = 1;
			return total * f;
		}
	}
	return s;
}

/* position and recorded velocity at an arclength. z and clear come from
 * the z-aware ruler files (4-column); two- and three-column files leave
 * z at 0 and clear wide open, which every existing consumer ignores. */
void stitchPointAt( const refPoint *refs, const float *arc, int refCount,
	float s, refPoint *out ) {
	int i;
	if ( s <= 0 ) { *out = refs[0]; return; }
	i = arcHasTables( arc, refCount ) ? arcLowerBound( arc, 1, refCount, s, 0 ) : 1;
	for ( ; i < refCount; i++ ) {
		if ( arc[i] >= s ) {
			float t = arc[i] > arc[i-1] ? ( s - arc[i-1] ) / ( arc[i] - arc[i-1] ) : 0.0f;
			out->x = refs[i-1].x + t * ( refs[i].x - refs[i-1].x );
			out->y = refs[i-1].y + t * ( refs[i].y - refs[i-1].y );
			out->z = refs[i-1].z + t * ( refs[i].z - refs[i-1].z );
			out->clear = refs[i-1].clear + t * ( refs[i].clear - refs[i-1].clear );
			out->vx = refs[i-1].vx + t * ( refs[i].vx - refs[i-1].vx );
			out->vy = refs[i-1].vy + t * ( refs[i].vy - refs[i-1].vy );
			out->air = refs[i-1].air;
			return;
		}
	}
	*out = refs[refCount-1];
}


/* the nav graph behind a nav ruler: rebuilt from the map (well under a
 * second), the same graph `puffling nav` drew the ruler from. PUFFLING_NAV_FIELD=0
 * keeps the plain polyline projection for comparison. */
static void loadNavField( const simWorld *w, [[maybe_unused]] const refPoint *refs ) {
	navParams np;
	const char *env = getenv( "PUFFLING_NAV_FIELD" );
	if ( env && !strcmp( env, "0" ) ) return;
	if ( stitchNavFieldOff ) return;
	if ( g_nav ) { navFree( g_nav ); g_nav = NULL; }
	navDefaults( &np );
	if ( stitchNavMaxLaunch > 0.0f ) np.maxLaunchSpeed = stitchNavMaxLaunch;
	np.pads = stitchNavPads ? qtrue : qfalse;
	g_nav = navOpen( w, w->name, &np );
	if ( !g_nav || navLegs( g_nav ) < 2 ) {
		fprintf( stderr, "stitch: no nav field for %s, using the polyline\n", w->name );
		return;
	}
	g_navSpawnCost = navCostToGo( g_nav, 1, w->spawnOrigin );
	if ( g_navSpawnCost <= 0 )
		fprintf( stderr, "stitch: the spawn has no route to the finish in the nav field\n" );
	else
		printf( "stitch: nav field progress, %.0f units from the spawn to the finish\n", (double)(g_navSpawnCost) );
}

/* load the reference line, extending it to the finish trigger */
int stitchLoadLine( const char *path, const simWorld *w, refPoint **outRefs ) {
	FILE *f = fopen( path, "r" );
	refPoint *refs;
	char line[128];
	int refCount = 0, refCap = 1024;
	int isNav = 0, isDemo = 0, warpNext = 0, extend = 1;
	float launchYaw = 0.0f;
	int launchYawSet = 0;
	if ( !f ) return -1;
	stitchNavMaxLaunch = 0.0f;
	stitchNavPads = 0;
	refs = xmallocarray( ( size_t )refCap, sizeof( *refs ) );
	while ( fgets( line, sizeof( line ), f ) ) {
		refPoint r;
		float airFlag = 0.0f;
		int cols;
		if ( !strncmp( line, "# nav ruler", 11 ) ) isNav = 1;
		/* a demo line declares itself: x y z vx vy would otherwise
		 * collide with the nav ruler's x y z clear [air] shape */
		if ( !strncmp( line, "# demo line", 11 ) ) isDemo = 1;
		if ( !strncmp( line, "# nav max-launch-speed", 22 ) ) {
			float ups;
			if ( sscanf( line, "# nav max-launch-speed %f", &ups ) == 1 )
				stitchNavMaxLaunch = ups;
			continue;
		}
		if ( !strncmp( line, "# nav pads", 10 ) ) {
			int on;
			if ( sscanf( line, "# nav pads %d", &on ) == 1 ) stitchNavPads = on != 0;
			continue;
		}
		if ( !strncmp( line, "# warp", 6 ) ) {
			/* the next ground point is a teleport destination */
			warpNext = 1;
			continue;
		}
		if ( !strncmp( line, "# end", 5 ) ) {
			/* the line stops here: no chord to the finish trigger, which
			 * would cross whatever lies between (a segment search) */
			extend = 0;
			continue;
		}
		if ( !strncmp( line, "# teleport", 10 ) ) {
			/* a pad's approach heading: the air samples after it are its
			 * flight to the trigger, and the landing is the destination */
			float yaw;
			warpNext = 1;
			if ( sscanf( line, "# teleport yaw %f", &yaw ) == 1 ) {
				launchYaw = yaw;
				launchYawSet = 1;
			}
			continue;
		}
		if ( !strncmp( line, "# launch", 8 ) ) {
			float ups;
			if ( sscanf( line, "# launch at %f ups yaw %f", &ups, &launchYaw ) == 2 )
				launchYawSet = 1;
			continue;
		}
		r.vx = r.vy = 0;
		r.z = 0.0f;
		r.clear = 1e9f;
		r.air = 0;
		r.launchYaw = 0.0f;
		r.hasLaunchYaw = 0;
		r.warp = 0;
		if ( isDemo ) {
			if ( sscanf( line, "%f %f %f %f %f", &r.x, &r.y, &r.z, &r.vx, &r.vy ) != 5 )
				continue;
		} else {
			cols = sscanf( line, "%f %f %f %f %f", &r.x, &r.y, &r.z, &r.clear, &airFlag );
			if ( cols == 5 ) {
				/* a launch flight sample: x y z clear 1, airborne */
				r.air = airFlag > 0.5f;
				/* the "# launch at N ups yaw Y" line above it is the
				 * heading to take on the approach */
				if ( r.air && launchYawSet ) {
					r.launchYaw = launchYaw;
					r.hasLaunchYaw = 1;
				}
			} else if ( cols == 4 ) {
				/* a z-aware ruler: x y z clear */
			} else if ( sscanf( line, "%f %f %f", &r.x, &r.y, &r.z ) == 3 ) {
				/* x y z, no clearance recorded */
			} else if ( sscanf( line, "%f %f", &r.x, &r.y ) == 2 ) {
				/* a demo-less ruler: waypoints only, no recorded pace */
			} else continue;
		}
		if ( !r.air ) launchYawSet = 0;
		if ( !r.air && warpNext && refCount ) { r.warp = 1; warpNext = 0; }
		r.zone = ( refCount ? refs[refCount-1].zone : 0 ) + r.warp;
		if ( refCount == refCap ) {
			refCap *= 2;
			refs = xreallocarray( refs, ( size_t )refCap, sizeof( *refs ) );
		}
		refs[refCount++] = r;
	}
	fclose( f );
	if ( isNav && refCount ) loadNavField( w, refs );
	if ( w->hasFinish && refCount && extend ) {
		refPoint ext;
		ext.x = ( w->finishMins[0] + w->finishMaxs[0] ) * 0.5f;
		ext.y = ( w->finishMins[1] + w->finishMaxs[1] ) * 0.5f;
		ext.z = refs[refCount-1].z;
		ext.vx = refs[refCount-1].vx;
		ext.vy = refs[refCount-1].vy;
		ext.z = refs[refCount-1].z;
		ext.clear = refs[refCount-1].clear;
		ext.air = 0;
		ext.launchYaw = 0.0f;
		ext.hasLaunchYaw = 0;
		ext.warp = 0;
		ext.zone = refs[refCount-1].zone;
		if ( refCount == refCap ) {
			refCap *= 2;
			refs = xreallocarray( refs, ( size_t )refCap, sizeof( *refs ) );
		}
		refs[refCount++] = ext;
	}
	*outRefs = refs;
	if ( isNav ) g_navRefs = refs;   /* after the realloc above: the final array */
	/* a demo line is z-aware: the outbound and return corridors of a
	 * course share x/y, so a projection that ignores z snaps the runner
	 * onto the wrong pass. A nav ruler keeps the wider 160-unit slack. */
	g_demoZAware = isDemo ? 1 : 0;
	g_demoZSlack = isDemo ? 24.0f : 160.0f;
	return refCount;
}

/* Cut corner apexes inward: the reference line is a human line, and a
 * tighter racing line may exist. Points where the direction turns sharper
 * than a threshold shift toward the inside of the turn (the bisector of
 * reversed incoming and outgoing directions), scaled by the turn angle;
 * their immediate neighbors shift at half weight so the curve stays
 * smooth. The velocities ride along unchanged. */
static void shiftApexes( refPoint *refs, int refCount, float cut ) {
	int i;
	if ( cut <= 0 ) return;
	for ( i = 2; i < refCount - 2; i++ ) {
		float d1x = refs[i].x - refs[i-1].x, d1y = refs[i].y - refs[i-1].y;
		float d2x = refs[i+1].x - refs[i].x, d2y = refs[i+1].y - refs[i].y;
		float l1 = sqrtf( d1x * d1x + d1y * d1y );
		float l2 = sqrtf( d2x * d2x + d2y * d2y );
		float dot, angle, ex, ey, el, t;
		if ( l1 < 1 || l2 < 1 ) continue;
		dot = ( d1x * d2x + d1y * d2y ) / ( l1 * l2 );
		angle = (float)((double)(acosf( dot < -1 ? -1 : dot > 1 ? 1 : dot ) * 180.0f) / M_PI);
		if ( angle < 15.0f ) continue;
		ex = -d1x / l1 + d2x / l2;
		ey = -d1y / l1 + d2y / l2;
		el = sqrtf( ex * ex + ey * ey );
		if ( el < 1e-3f ) continue;
		ex /= el; ey /= el;
		t = cut * angle / 90.0f;
		if ( t > cut * 1.5f ) t = cut * 1.5f;
		refs[i].x += ex * t;
		refs[i].y += ey * t;
		if ( i > 2 ) { refs[i-1].x += ex * t * 0.5f; refs[i-1].y += ey * t * 0.5f; }
		if ( i + 1 < refCount - 2 ) { refs[i+1].x += ex * t * 0.5f; refs[i+1].y += ey * t * 0.5f; }
	}
}

static int stitchBody( const simWorld *w, const stitchCfg *cfg, const simPlayer *entry, plan *out ) {
	FILE *f = fopen( cfg->refPath, "r" );
	refPoint *refs;
	float *arc;
	char line[128];
	int refCount = 0, refCap = 1024, seg = 0, windows = 0, total = 0, guard;
	simPlayer p;
	float worstCross = 0, lineLen, lookahead = 400.0f;
	int lookK = cfg->look > 0 ? ( cfg->look > 12 ? 12 : cfg->look ) : 0;
	float velW = cfg->velW > 0 ? cfg->velW : 0.05f;

	if ( !f ) {
		fprintf( stderr, "puffling: cannot open refs %s\n", cfg->refPath );
		return -1;
	}
	g_demoZAware = 0;
	g_demoZSlack = 160.0f;
	refs = xmallocarray( ( size_t )refCap, sizeof( *refs ) );
	while ( fgets( line, sizeof( line ), f ) ) {
		refPoint r;
		r.vx = r.vy = 0;
		r.z = 0.0f;
		r.air = 0;
		r.launchYaw = 0.0f;
		r.hasLaunchYaw = 0;
		r.warp = 0;
		r.zone = 0;
		if ( sscanf( line, "%f %f %f %f %f", &r.x, &r.y, &r.z, &r.vx, &r.vy ) == 5 ) {
			g_demoZAware = 1;
			g_demoZSlack = 24.0f;
		} else if ( sscanf( line, "%f %f %f %f", &r.x, &r.y, &r.vx, &r.vy ) == 4 ) {
		} else if ( sscanf( line, "%f %f", &r.x, &r.y ) == 2 ) {
			/* a demo-less ruler: waypoints only, no recorded pace */
		} else continue;
		if ( refCount == refCap ) {
			refCap *= 2;
			refs = xreallocarray( refs, ( size_t )refCap, sizeof( *refs ) );
		}
		refs[refCount++] = r;
	}
	fclose( f );
	/* the references end before the finish trigger: extend the line to it,
	 * so the last stretch is guided too */
	if ( w->hasFinish && refCount ) {
		refPoint ext;
		ext.x = ( w->finishMins[0] + w->finishMaxs[0] ) * 0.5f;
		ext.y = ( w->finishMins[1] + w->finishMaxs[1] ) * 0.5f;
		ext.z = refs[refCount-1].z;
		ext.vx = refs[refCount-1].vx;
		ext.vy = refs[refCount-1].vy;
		if ( refCount == refCap ) {
			refCap *= 2;
			refs = xreallocarray( refs, ( size_t )refCap, sizeof( *refs ) );
		}
		refs[refCount++] = ext;
	}
	/* the other ruler users reject an empty line before indexing it; this
	 * chase used to read arc[-1] when the file held no valid points. */
	if ( refCount <= 0 ) {
		fprintf( stderr, "stitch: no reference points in %s\n", cfg->refPath );
		return -1;
	}
	__builtin_assume( refCount > 0 );
	printf( "stitch: %d reference points\n", refCount );
	shiftApexes( refs, refCount, cfg->apexCut );
	if ( cfg->apexCut > 0 ) printf( "stitch: apex cut %.0f\n", (double)(cfg->apexCut) );
	arc = stitchBuildArc( refs, refCount );
	__builtin_assume( arc != NULL );
	lineLen = arc[refCount-1];

	if ( entry )
		p = *entry;
	else
		simInitPlayer( w, &p );

	guard = 0;
	while ( guard++ < 8192 ) {
		stitchAction acts[1600];
		refPoint aim, vel;
		float cross, sNow, bestScore = -1e30f;
		int n, best = -1, a;
		simPlayer s;

		if ( p.finished || p.dead ) break;
		sNow = stitchProject( refs, arc, refCount, &seg, p.ps.origin, &cross );
		stitchPointAt( refs, arc, refCount, sNow + lookahead < lineLen ? sNow + lookahead : lineLen, &aim );
		stitchPointAt( refs, arc, refCount, sNow, &vel );

		n = stitchBuildActions( w, &p, &aim, acts, 1600 );
		{
			/* pass 1: score every action over this window, keep the best
			 * lookK for a deeper look (or just the single best) */
			int topIdx[12];
			float topScore[12];
			int topCount = 0, k;
			for ( a = 0; a < n; a++ ) {
				float score;
				int tseg = seg;   /* candidates must not move the tracker */
				s = p;
				stitchApplyAction( w, &s, &acts[a], cfg, NULL );
				{
					float cEnd, sEnd, dvx, dvy;
					sEnd = stitchProject( refs, arc, refCount, &tseg, s.ps.origin, &cEnd );
					/* the record's velocity profile is pacing, not a cap:
					 * matching it both steers and times the run, measured
					 * 2.5 s better than any faster-but-off-profile chase */
					dvx = s.ps.velocity[0] - vel.vx;
					dvy = s.ps.velocity[1] - vel.vy;
					score = ( sEnd - sNow ) - 1.0f * cEnd
						- velW * sqrtf( dvx * dvx + dvy * dvy );
				}
				if ( lookK == 0 ) {
					if ( score > bestScore ) { bestScore = score; best = a; }
					continue;
				}
				if ( topCount < lookK ) {
					topIdx[topCount] = a;
					topScore[topCount] = score;
					topCount++;
				} else {
					int worst = 0;
					for ( k = 1; k < topCount; k++ )
						if ( topScore[k] < topScore[worst] ) worst = k;
					if ( score > topScore[worst] ) {
						topIdx[worst] = a;
						topScore[worst] = score;
					}
				}
			}
			if ( lookK > 0 && topCount > 0 ) {
				/* pass 2: roll each top candidate through the following
				 * window as well, with that window's own aim and velocity
				 * profile, and commit the candidate with the best total.
				 * This is the beam's lookahead wearing the stitcher's
				 * scoring, and it is what recovers hop timing chains a
				 * single greedy window cannot see. */
				float bestTotal = -1e30f;
				best = topIdx[0];
				for ( k = 0; k < topCount; k++ ) {
					simPlayer q = p;
					float totalScore = topScore[k], sAfter, cAfter;
					int qseg = seg;
					refPoint aim2, vel2;
					stitchApplyAction( w, &q, &acts[topIdx[k]], cfg, NULL );
					sAfter = stitchProject( refs, arc, refCount, &qseg, q.ps.origin, &cAfter );
					stitchPointAt( refs, arc, refCount,
						sAfter + lookahead < lineLen ? sAfter + lookahead : lineLen, &aim2 );
					stitchPointAt( refs, arc, refCount, sAfter, &vel2 );
					{
						stitchAction acts2[1600];
						int n2 = stitchBuildActions( w, &q, &aim2, acts2, 1600 ), a2;
						float bestNext = -1e30f;
						for ( a2 = 0; a2 < n2; a2++ ) {
							simPlayer r = q;
							float cEnd2, sEnd2, dvx, dvy, sc;
							int rseg = qseg;
							stitchApplyAction( w, &r, &acts2[a2], cfg, NULL );
							sEnd2 = stitchProject( refs, arc, refCount, &rseg, r.ps.origin, &cEnd2 );
							dvx = r.ps.velocity[0] - vel2.vx;
							dvy = r.ps.velocity[1] - vel2.vy;
							sc = ( sEnd2 - sAfter ) - cEnd2 - velW * sqrtf( dvx * dvx + dvy * dvy );
							if ( sc > bestNext ) bestNext = sc;
						}
						totalScore += bestNext;
					}
					if ( totalScore > bestTotal ) { bestTotal = totalScore; best = topIdx[k]; }
				}
			}
		}
		if ( best < 0 ) break;
		stitchApplyAction( w, &p, &acts[best], cfg, out );
		total += cfg->windowTicks;
		windows++;

		{
			float c;
			stitchProject( refs, arc, refCount, &seg, p.ps.origin, &c );
			if ( c > worstCross ) worstCross = c;
		}
		if ( windows % 128 == 0 ) {
			float c;
			float sNow2 = stitchProject( refs, arc, refCount, &seg, p.ps.origin, &c );
			printf( "  window %d: arc %.0f/%.0f cross %.0f speed %.1f\n",
				windows, (double)(sNow2), (double)(lineLen), (double)(c),
				(double)(sqrtf( p.ps.velocity[0] * p.ps.velocity[0] + p.ps.velocity[1] * p.ps.velocity[1] )) );
		}
	}

	printf( "stitch: %d commands (%d windows), worst cross-track %.1f\n", total, windows, (double)(worstCross) );
	printf( "stitch: pos %.1f %.1f speed %.1f started %d finished %d dead %d run %d ms\n",
		(double)(p.ps.origin[0]), (double)(p.ps.origin[1]),
		(double)(sqrtf( p.ps.velocity[0] * p.ps.velocity[0] + p.ps.velocity[1] * p.ps.velocity[1] )),
		p.started, p.finished, p.dead, simRunTimeMs( &p ) );
	g_demoZAware = 0;
	g_demoZSlack = 160.0f;
	free( refs );
	free( arc );
	return simRunTimeMs( &p );
}

int searchStitch( const simWorld *w, const stitchCfg *cfg, plan *out ) {
	return stitchBody( w, cfg, NULL, out );
}

int stitchFromCfg( const simWorld *w, const stitchCfg *cfg, const simPlayer *entry, plan *out ) {
	return stitchBody( w, cfg, entry, out );
}

int stitchFrom( const simWorld *w, const char *refPath, const simPlayer *entry, plan *out ) {
	stitchCfg cfg;
	memset( &cfg, 0, sizeof( cfg ) );
	cfg.windowTicks = 2;
	cfg.tol = 64.0f;
	cfg.refPath = refPath;
	cfg.outPlan = "";
	return stitchBody( w, &cfg, entry, out );
}
