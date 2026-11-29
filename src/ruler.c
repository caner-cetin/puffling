/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Automatic ruler generation: A* over (cell, floor-level) states probed
 * through the engine's own collision model, from the spawn to the finish
 * trigger. The ruler is the polyline the hop controller aims at and the
 * planners measure progress along; until now it came from a demo or a
 * hand sketch, and the sketch's coarseness cost ~3 s on corners.
 *
 * Each cell stores several floor levels, found by tracing down and then
 * re-entering below each surface: courses carved through terrain (Lava
 * Ledges runs beneath overhangs) make the topmost surface the wrong
 * answer, so the search tracks which floor the route is actually on and
 * follows it under ceilings. Jump edges span unwalkable gaps; drops of
 * any depth connect (a runner falls), climbs above jump height do not. */
#include "sim.h"
#include "stitch.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define RULER_CELL 48.0f
#define RULER_LEVELS 8
/* the highest ledge a standing jump reaches: the 8 ms apex is 48.5
 * (Q_SnapVector rounds vz each command, above the continuous 45.6),
 * and PM_StepSlideMove lifts the box another STEPSIZE 18 onto the
 * lip. cpm_1's 64-unit blocks sit exactly at the old 64 cutoff, and
 * the float rest heights put them a hair over it. */
#define RULER_CLIMB 66.0f
#define RULER_MAX_CELLS 65536

typedef struct {
	float z[8];              /* walkable floor levels, descending */
	int nLevels;
	float g[8], f[8];
	int cameFrom[8];         /* packed state: cell * LEVELS + level */
	char closed[8];
	float clear[8];          /* floor-to-first-solid distance with the
	                          * runner's box at that level; a jump arc's
	                          * box top needs ~102, so levels under beams
	                          * read low and the route can prefer away */
} rulerCell;

typedef struct { float x, y, z; } rulerPt;

static float r_traceBottom = -600.0f;
/* The probe starts at the map's own ceiling, not a fixed z 600: an
 * elevated course (kragle-funrun's spawn is z 2472) has no cell under a
 * 600-high trace at all. Cached per map checksum so `floors`, `sweep`
 * and the ruler all use it. */
static float r_traceTop = 0.0f;
static int r_traceTopChecksum = -1;
static const simWorld *r_world;
static rulerCell *r_cells;
static int *r_cellKey;
static int *r_table;
static int r_cellCount, r_originX, r_originY;
#define RULER_TABLE 262144

/* collect up to RULER_LEVELS walkable floors at (x, y): trace down, then
 * re-enter below each hit until the window closes. The player box makes
 * headroom checks automatic: no room, startsolid. */
int rulerFloorsAt( const simWorld *w, float x, float y, float *zOut, int maxOut ) {
	trace_t tr;
	vec3_t start, end;
	vec3_t mins = { -12, -12, -24 }, maxs = { 12, 12, 32 };
	int found = 0;
	static float dbgX = -1e30f, dbgY = -1e30f;
	static int dbgInit = 0;
	if ( r_traceTopChecksum != w->checksum ) {
		vec3_t wmins, wmaxs;
		CM_ModelBounds( CM_InlineModel( 0 ), wmins, wmaxs );
		r_traceTop = wmaxs[2] + 64.0f;
		r_traceTopChecksum = w->checksum;
	}
	float window = r_traceTop;
	if ( getenv( "RULER_DEBUG_BOUNDS" ) )
		printf( "ruler: top %.0f bottom %.0f checksum %d\n", (double)(r_traceTop), (double)(r_traceBottom), w->checksum );
	if ( !dbgInit && getenv( "RULER_DEBUG_XY" ) ) {
		sscanf( getenv( "RULER_DEBUG_XY" ), "%f %f", &dbgX, &dbgY );
		dbgInit = 1;
	}
	/* narrow corridors do not run through cell centers: probe five
	 * offsets within the cell and take the first that fits a runner's
	 * box, so a winding passage offset from the 48-unit grid still
	 * reads as walkable */
	static const float offs[5][2] = { { 0, 0 }, { 14, 0 }, { -14, 0 }, { 0, 14 }, { 0, -14 } };
	int off = 0;
	[[maybe_unused]] int noff = -1;
	while ( found < maxOut && window > r_traceBottom ) {
		float step;
		for ( off = 0; off < 5; off++ ) {
			VectorSet( start, x + offs[off][0], y + offs[off][1], window );
			VectorSet( end, x + offs[off][0], y + offs[off][1], r_traceBottom );
			simTraceBox( &tr, start, end, mins, maxs, MASK_PLAYERSOLID | CONTENTS_LAVA );
			if ( !tr.startsolid ) break;
		}
		noff = off;
		if ( dbgInit && fabsf( x - dbgX ) < 24.0f && fabsf( y - dbgY ) < 24.0f )
			printf( "  dbg %.0f %.0f window %.0f: off %d solid %d frac %.3f endz %.0f\n",
				(double)(x), (double)(y), (double)(window), noff, tr.startsolid, (double)(tr.fraction), (double)(tr.endpos[2]) );
		if ( tr.startsolid ) {
			/* every offset boxed in at this window: slide down until
			 * some offset has headroom */
			step = 8.0f;
			while ( tr.startsolid && window > r_traceBottom ) {
				window -= step;
				for ( off = 0; off < 5; off++ ) {
					VectorSet( start, x + offs[off][0], y + offs[off][1], window );
					VectorSet( end, x + offs[off][0], y + offs[off][1], r_traceBottom );
					simTraceBox( &tr, start, end, mins, maxs, MASK_PLAYERSOLID | CONTENTS_LAVA );
					if ( !tr.startsolid ) break;
				}
			}
			if ( window <= r_traceBottom ) break;
		}
		if ( tr.fraction >= 1.0f ) break;               /* void below */
		/* steep surfaces are ramps: a runner jumps up and over them, so
		 * they count as floors for the ruler (rejecting them sent the
		 * search into pits when a ramp was the route's connection) */
		zOut[found++] = tr.endpos[2];
		/* re-enter just under the hit: the startsolid slide clears the
		 * floor brush itself, so the next trace lands on whatever floor
		 * is below it, however small the step. A fixed 72-unit jump
		 * skipped route floors that descend in smaller steps, which is
		 * exactly how these courses are built. */
		window = tr.endpos[2] - 8.0f;
	}
	return found;
}

/* single-floor convenience for the smoothing line test: a floor within
 * [zRef - below, zRef + tol] at (x, y). With `wide` set the floor must
 * also stand the RUNNER's box (±15, not the ±12 the cell probes use:
 * the route's cells only prove a ±12 column fits, and the five-offset
 * probing can slide a corridor the runner is actually too wide for).
 * The loose mode calls it without `wide`: its straights deliberately
 * fly over floor-less sections, and the floors the test finds are
 * witnesses at endpoint height, not places the runner ever stands. */
static int rulerFloorNear( const simWorld *w, float x, float y, float zRef, float tol, float below, int wide ) {
	float z[RULER_LEVELS];
	int n = rulerFloorsAt( w, x, y, z, RULER_LEVELS ), i;
	static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
	for ( i = 0; i < n; i++ ) {
		float d = z[i] - zRef;
		if ( d <= tol && d > -below ) {   /* near-level or below */
			if ( wide ) {
				static const float offs[5][2] = { { 0, 0 }, { 14, 0 }, { -14, 0 }, { 0, 14 }, { 0, -14 } };
				vec3_t start, end;
				trace_t tr;
				int oi, fits = 0;
				/* the runner's box must actually stand here, but the
				 * cell centers only promise that SOME offset
				 * column fits (the five-offset probing), so try the
				 * offsets before rejecting the sample: a corridor
				 * passable at its offset is a corridor the route
				 * can use, a pocket no offset fits is not */
				for ( oi = 0; oi < 5 && !fits; oi++ ) {
					VectorSet( start, x + offs[oi][0], y + offs[oi][1], z[i] + 96.0f );
					VectorSet( end, x + offs[oi][0], y + offs[oi][1], z[i] - 4.0f );
					simTraceBox( &tr, start, end, mins, maxs, MASK_PLAYERSOLID | CONTENTS_LAVA );
					if ( !tr.startsolid && fabsf( tr.endpos[2] - z[i] ) <= 4.0f ) fits = 1;
				}
				if ( !fits ) continue;
			}
			return 1;
		}
	}
	return 0;
}

/* the minimum clearance above the floor along a straight segment, sampled
 * with the runner's box: what a hop arc has to fit under */
static float rulerSegClear( [[maybe_unused]] const simWorld *w, float x0, float y0, float z0, float x1, float y1, float z1 ) {
	static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
	float dx = x1 - x0, dy = y1 - y0, len = sqrtf( dx * dx + dy * dy );
	float worst = 1e9f;
	int st, steps = ( int )( len / ( RULER_CELL * 0.5f ) ) + 1;
	for ( st = 0; st <= steps; st++ ) {
		float t = ( float )st / (float)(steps);
		vec3_t start, end;
		trace_t tr;
		VectorSet( start, x0 + dx * t, y0 + dy * t, z0 + ( z1 - z0 ) * t );
		VectorSet( end, x0 + dx * t, y0 + dy * t, start[2] + 1024.0f );
		simTraceBox( &tr, start, end, mins, maxs, MASK_PLAYERSOLID );
		if ( tr.startsolid ) return 0.0f;
		{
			float c = tr.fraction >= 1.0f ? 1080.0f : 56.0f + 1024.0f * tr.fraction;
			if ( c < worst ) worst = c;
		}
	}
	return worst;
}

/* ---- edge honesty ------------------------------------------------------
 * The relax used to connect any two standable columns regardless of the
 * solid between them, which routed the marathon (df_vq3x-5) straight
 * through a tower: the floors on both sides of a sheer wall read as one
 * flat walk, and the smoothing blessed the same line because its samples
 * each had a floor at the right height and nothing asked whether the
 * box fits along the path. Every accepted (cell, level) edge is now a
 * move the box can physically make, traced through the engine's own
 * collision. The traces use the ruler's own ±12 probe box, the same box
 * that measured every level, so a chord between two recorded heights
 * grazes the same floor the probe rested on; the stances themselves stay
 * governed by the ±15 wide test in the smoothing. Walls still block a
 * ±12 box everywhere it matters (the marathon's tower spans the whole
 * runway).
 *
 *   the flat chord: a level walk or slide-hop between equal floors, run
 *   a quarter unit above rest height because adjacent floor brush tops
 *   jitter by up to an eighth unit and a chord grazing at exact rest
 *   height reads that jitter as a wall (PM_StepSlideMove steps over it
 *   without noticing). A wall, or an intervening floor above the chord,
 *   still blocks it. Level gap edges over a void pass: the void is
 *   empty air.
 *
 *   the step chord (climb <= 18): PM_StepSlideMove retries the move
 *   from a raised origin, so a small rise crosses at the raised height
 *   and settles onto the landing. The straight chord between resting
 *   origins would clip the landing's lip, which the step move lifts
 *   the box over.
 *
 *   the jump arc: two chords through an apex 46 over the higher end,
 *   traced end to end so the path is always real air. For climbs
 *   above a standing jump's reach (a takeoff alone rises 45.6) the
 *   arc stands for a crossing made at speed: a ride up a steep face
 *   or an air chain, which the hop search must then find along the
 *   line (measured: tatmt-s3's pit maze wall is ridden up exactly
 *   this way, and fresh searches through the honest line land in the
 *   known band). No model at all passes the marathon's tower, which
 *   is the point.
 *
 *   the walk-fall (descents): walk the ground east sample by sample.
 *   Each sample slides the box out horizontally a hair above rest
 *   height, then drops it onto whatever is below: while any part of the
 *   box still overlaps the floor it was on, the drop lands it right
 *   back, so a ledge lip holds the box exactly the way the ground trace
 *   does, and a step down is crossed by sliding out until the box is
 *   past the lip and only then falling. Where the ground vanishes
 *   entirely the box walks off and a falling chord to the landing
 *   follows, crossing a gap's empty air and never the intervening
 *   floor. The descent models also cover level edges the flat chord
 *   cannot make; a wall stops the walk's traces alike. */
static const vec3_t r_mins = { -12, -12, -24 }, r_maxs = { 12, 12, 32 };

static int rBoxOpen( float x0, float y0, float z0, float x1, float y1, float z1 ) {
	trace_t tr;
	vec3_t a, b;
	VectorSet( a, x0, y0, z0 );
	VectorSet( b, x1, y1, z1 );
	simTraceBox( &tr, a, b, r_mins, r_maxs, MASK_PLAYERSOLID | CONTENTS_LAVA );
	return !tr.startsolid && tr.fraction >= 1.0f;
}

static int rJumpArc( float x0, float y0, float z0, float x1, float y1, float z1 ) {
	float mx = ( x0 + x1 ) * 0.5f, my = ( y0 + y1 ) * 0.5f;
	float apex = ( z0 > z1 ? z0 : z1 ) + 46.0f;
	return rBoxOpen( x0, y0, z0, mx, my, apex ) && rBoxOpen( mx, my, apex, x1, y1, z1 );
}

static int rStepChord( float x0, float y0, float z0, float x1, float y1, float z1 ) {
	float r = ( z1 - z0 ) + 2.0f;
	if ( r > 18.0f ) r = 18.0f;
	return rBoxOpen( x0, y0, z0 + r, x1, y1, z1 + r );
}

static int rWalkOpen( float x0, float y0, float z0, float x1, float y1, float z1 ) {
	return rBoxOpen( x0, y0, z0 + 0.25f, x1, y1, z1 + 0.25f );
}

static int rWalkFall( float x0, float y0, float z0, float x1, float y1, float z1 ) {
	float dx = x1 - x0, dy = y1 - y0;
	float len = sqrtf( dx * dx + dy * dy );
	int steps = ( int )( len / 8.0f ) + 1, i;
	float z = z0, px = x0, py = y0;
	trace_t tr;
	for ( i = 1; i <= steps; i++ ) {
		float t = ( float )i / (float)(steps);
		float x = x0 + dx * t, y = y0 + dy * t;
		vec3_t a, b;
		/* slide out horizontally a hair above rest height */
		VectorSet( a, px, py, z + 0.25f );
		VectorSet( b, x, y, z + 0.25f );
		simTraceBox( &tr, a, b, r_mins, r_maxs, MASK_PLAYERSOLID | CONTENTS_LAVA );
		if ( tr.startsolid || tr.fraction < 1.0f ) return 0;   /* a wall or a rise */
		/* then drop onto whatever is below the new position */
		VectorSet( a, x, y, z + 0.25f );
		VectorSet( b, x, y, r_traceBottom );
		simTraceBox( &tr, a, b, r_mins, r_maxs, MASK_PLAYERSOLID | CONTENTS_LAVA );
		if ( tr.fraction >= 1.0f ) {
			/* the ground is gone under the whole box: walk off and
			 * fall from here to the landing */
			return rBoxOpen( x, y, z, x1, y1, z1 );
		}
		px = x; py = y; z = tr.endpos[2];
	}
	/* the ground walked all the way to B: the edge is a walk only if
	 * B's level is where the walk settled */
	return fabsf( z - z1 ) <= 1.0f;
}

static qboolean r_traceOff;   /* set while relaxing a game trigger's own edge:
                              * the QVM performs that move, nothing to trace */

static int rEdgeOpen( float x0, float y0, float z0, float x1, float y1, float z1 ) {
	float dz = z1 - z0;
	if ( r_traceOff ) return 1;   /* the game performs this move */
	if ( dz > 0.0f ) {
		if ( dz <= 18.0f && rStepChord( x0, y0, z0, x1, y1, z1 ) ) return 1;
		return rJumpArc( x0, y0, z0, x1, y1, z1 );
	}
	if ( rWalkOpen( x0, y0, z0, x1, y1, z1 ) ) return 1;
	return rWalkFall( x0, y0, z0, x1, y1, z1 ) || rJumpArc( x0, y0, z0, x1, y1, z1 );
}

/* ---- game-trigger edges -------------------------------------------------
 * The crossing the qagame QVM owns (id's g_trigger.c, inherited by the
 * pinned DeFRaG QVM; the sim applies it per command after Pmove). A
 * cell whose runner box touches a teleport or push trigger brush is
 * transient: the game moves the runner the same command, so no walk
 * edge leaves it. Routing through one would draw a line straight
 * across a pad the runner cannot stand on, or along the under-floor
 * respawn brushes that reset them to the spawn. The only exit is the
 * trigger's own edge, and there is nothing to trace: the game performs
 * the move. */
static struct { int cell, level; } r_tEdge[8], r_pEdge[8];

static int rTouchesTeleport( const simWorld *w, float x, float y, float z ) {
	int i;
	for ( i = 0; i < w->nTeleports; i++ ) {
		const simTeleport *t = &w->teleports[i];
		if ( x + 15 > t->mins[0] && x - 15 < t->maxs[0]
			&& y + 15 > t->mins[1] && y - 15 < t->maxs[1]
			&& z + 32 > t->mins[2] && z - 24 < t->maxs[2] ) return 1;
	}
	return 0;
}

static int rTouchesPush( const simWorld *w, float x, float y, float z ) {
	int i;
	for ( i = 0; i < w->nPushes; i++ ) {
		const simPush *s = &w->pushes[i];
		if ( x + 15 > s->mins[0] && x - 15 < s->maxs[0]
			&& y + 15 > s->mins[1] && y - 15 < s->maxs[1]
			&& z + 32 > s->mins[2] && z - 24 < s->maxs[2] ) return 1;
	}
	return 0;
}

/* the push edge's far end: walk the pad's own arc from a stand on the
 * trigger brush (AimAtTarget's launch, gravity 800) to where it lands,
 * and take that cell and level. The launch is a SET, so every runner
 * flies the same arc; the entry point shifts it a little and the map
 * builds the landing wide. When the pure arc finds no walkable
 * landing (the marathon's pad needs rocket boosts mid-flight to reach
 * the platform), fall back to the next walkable floor past the
 * target_position in the arc's heading: the aim line still points
 * where the boosted runner goes. */
static qboolean rPushLanding( const simWorld *w, const simPush *s, float *ox, float *oy, float *oz ) {
	vec3_t pos, v, a, b;
	trace_t tr;
	int t;
	float dirx, diry, len;
	VectorSet( a, ( s->mins[0] + s->maxs[0] ) * 0.5f, ( s->mins[1] + s->maxs[1] ) * 0.5f, s->maxs[2] + 120.0f );
	VectorSet( b, a[0], a[1], s->mins[2] - 40.0f );
	simTraceBox( &tr, a, b, r_mins, r_maxs, MASK_PLAYERSOLID | CONTENTS_LAVA );
	if ( tr.fraction >= 1.0f || tr.startsolid ) return qfalse;
	VectorCopy( tr.endpos, pos );
	VectorCopy( s->launch, v );
	dirx = s->launch[0];
	diry = s->launch[1];
	len = sqrtf( dirx * dirx + diry * diry );
	if ( len < 1.0f ) { dirx = 1.0f; diry = 0.0f; len = 1.0f; }
	dirx /= len; diry /= len;
	for ( t = 0; t < 600; t++ ) {
		VectorSet( a, pos[0], pos[1], pos[2] );
		pos[0] += v[0] * 0.008f;
		pos[1] += v[1] * 0.008f;
		pos[2] += v[2] * 0.008f;
		v[2] -= 800 * 0.008f;
		simTraceBox( &tr, a, pos, r_mins, r_maxs, MASK_PLAYERSOLID | CONTENTS_LAVA );
		if ( tr.startsolid ) return qfalse;
		if ( tr.fraction < 1.0f && tr.plane.normal[2] >= 0.7f ) {
			*ox = tr.endpos[0];
			*oy = tr.endpos[1];
			*oz = tr.endpos[2];
			return qtrue;
		}
	}
	/* the pure arc found no walkable landing: scan east from the
	 * arc's apex for the next floor in the heading direction. With
	 * rocket boosts mid-flight the runner goes further than the bare
	 * arc, so the aim points at where they will land, not where the
	 * ballistic arc alone dies. */
	{
		float apexx = ( s->mins[0] + s->maxs[0] ) * 0.5f + s->launch[0] * s->launch[2] / 800.0f;
		float apexy = ( s->mins[1] + s->maxs[1] ) * 0.5f + s->launch[1] * s->launch[2] / 800.0f;
		float x = apexx, y = apexy;
		float z[RULER_LEVELS];
		int step;
		for ( step = 0; step < 40; step++ ) {
			int n = rulerFloorsAt( w, x, y, z, RULER_LEVELS ), i;
			for ( i = 0; i < n; i++ ) {
				if ( z[i] > 0.0f && z[i] < 800.0f ) {
					*ox = x;
					*oy = y;
					*oz = z[i];
					return qtrue;
				}
			}
			x += dirx * 48.0f;
			y += diry * 48.0f;
		}
	}
	return qfalse;
}

typedef struct { int idx; float f; } heapItem;
static void heapPush( heapItem *heap, int *size, int idx, float f ) {
	int i = ( *size )++;
	heap[i].idx = idx; heap[i].f = f;
	while ( i > 0 ) {
		int p = ( i - 1 ) / 2;
		if ( heap[p].f <= heap[i].f ) break;
		{ heapItem t = heap[p]; heap[p] = heap[i]; heap[i] = t; }
		i = p;
	}
}
static int heapPop( heapItem *heap, int *size ) {
	int top = heap[0].idx;
	( *size )--;
	heap[0] = heap[*size];
	int i = 0;
	for ( ;; ) {
		int l = 2 * i + 1, r = l + 1, best = i;
		if ( l < *size && heap[l].f < heap[best].f ) best = l;
		if ( r < *size && heap[r].f < heap[best].f ) best = r;
		if ( best == i ) break;
		{ heapItem t = heap[best]; heap[best] = heap[i]; heap[i] = t; }
		i = best;
	}
	return top;
}

static rulerPt rCellPt( int idx ) {
	int cx = r_cellKey[idx] >> 16, cy = r_cellKey[idx] & 0xffff;
	rulerPt p;
	if ( cx & 0x8000 ) cx -= 65536;
	if ( cy & 0x8000 ) cy -= 65536;
	p.x = (float)(cx) * RULER_CELL + (float)(r_originX) + RULER_CELL * 0.5f;
	p.y = (float)(cy) * RULER_CELL + (float)(r_originY) + RULER_CELL * 0.5f;
	p.z = r_cells[idx].nLevels ? r_cells[idx].z[0] : -1e30f;
	return p;
}

/* greedy shortcut smoothing in one acceptance mode: from each kept
 * point, take the farthest raw point whose connecting line passes the
 * mode's floor test at every sample */
static int rulerSmooth( const simWorld *w, const rulerPt *raw, int rawCount,
	rulerPt *smooth, int loose ) {	int smoothCount = 0, at = 0;
	smooth[smoothCount++] = raw[0];
	while ( at < rawCount - 1 ) {
		int far = at + 1, k;
		for ( k = rawCount - 1; k > at + 1; k-- ) {
			int ok = 1, steps, st;
			float dx = raw[k].x - raw[at].x, dy = raw[k].y - raw[at].y;
			float len = sqrtf( dx * dx + dy * dy );
			steps = ( int )( len / ( RULER_CELL * 0.5f ) ) + 1;
			if ( !loose ) {
				/* the strict line: samples on floors that track the
				 * interpolated height between the endpoints, and the
				 * runner's box traced along every sample-to-sample
				 * stretch. The floor test alone blessed a line whose
				 * samples each had a floor at the right height while
				 * the wall between them stood in the box's way (the
				 * marathon's tower). */
				float prevX = raw[at].x, prevY = raw[at].y, prevZ = raw[at].z;
				for ( st = 1; st <= steps && ok; st++ ) {
					float t = ( float )st / (float)(steps);
					float px = raw[at].x + dx * t, py = raw[at].y + dy * t;
					float zLine = raw[at].z + ( raw[k].z - raw[at].z ) * t;
					if ( st < steps && !rulerFloorNear( w, px, py, zLine, 64.0f, 96.0f, 1 ) ) ok = 0;
					if ( ok && !rWalkOpen( prevX, prevY, prevZ, px, py, zLine ) ) ok = 0;
					prevX = px; prevY = py; prevZ = zLine;
				}
			} else {
				for ( st = 1; st < steps && ok; st++ ) {
					float t = ( float )st / (float)(steps);
					float px = raw[at].x + dx * t, py = raw[at].y + dy * t;
					if ( !rulerFloorNear( w, px, py, raw[at].z, 96.0f, 400.0f, 0 )
						&& !rulerFloorNear( w, px, py, raw[k].z, 96.0f, 400.0f, 0 ) ) ok = 0;
				}
			}
			if ( ok ) { far = k; break; }
		}
		smooth[smoothCount++] = raw[far];
		at = far;
	}
	return smoothCount;
}

/* any turn past 135 degrees along the line: a switchback, which the
 * hop search cannot follow because its edges never reverse heading */


static int rFindCell( int cx, int cy, int create ) {
	int key = ( ( ( cx & 0xffff ) << 16 ) | ( cy & 0xffff ) );
	int h = key & ( RULER_TABLE - 1 );
	while ( r_table[h] >= 0 ) {
		if ( r_cellKey[r_table[h]] == key ) return r_table[h];
		h = ( h + 1 ) & ( RULER_TABLE - 1 );
	}
	if ( !create ) return -1;
	if ( r_cellCount == RULER_MAX_CELLS ) return -1;
	{
		int idx = r_cellCount++, li;
		r_cellKey[idx] = key;
		r_table[h] = idx;
		for ( li = 0; li < RULER_LEVELS; li++ ) r_cells[idx].g[li] = -1e30f;
		r_cells[idx].nLevels = rulerFloorsAt( r_world,
			(float)(cx) * RULER_CELL + (float)(r_originX) + RULER_CELL * 0.5f,
			(float)(cy) * RULER_CELL + (float)(r_originY) + RULER_CELL * 0.5f,
			r_cells[idx].z, RULER_LEVELS );
		/* clearance per level: how far the runner's box can rise
		 * from that floor before hitting something. The five-offset
		 * probe reads floors through ±12, so the ±15 trace here is
		 * what makes beam forests visible to the route: the
		 * marathon's ceiling beams sit 130-165 over the lane and a
		 * ±12 probe column slips between them, while the runner's
		 * wide box touches one. A full jump arc raises the box top
		 * 45.6 above its resting height, so ~102 floor-to-solid is
		 * the minimum for uninterrupted hopping. */
		{
			static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
			vec3_t start, end;
			float cxp = (float)(cx) * RULER_CELL + (float)(r_originX) + RULER_CELL * 0.5f;
			float cyp = (float)(cy) * RULER_CELL + (float)(r_originY) + RULER_CELL * 0.5f;
			int lv;
			for ( lv = 0; lv < r_cells[idx].nLevels; lv++ ) {
				trace_t tr;
				r_cells[idx].clear[lv] = 1e9f;
				VectorSet( start, cxp, cyp, r_cells[idx].z[lv] );
				VectorSet( end, cxp, cyp, r_cells[idx].z[lv] + 1024.0f );
				simTraceBox( &tr, start, end, mins, maxs, MASK_PLAYERSOLID );
				if ( tr.startsolid ) r_cells[idx].clear[lv] = 0.0f;
				else if ( tr.fraction < 1.0f )
					r_cells[idx].clear[lv] = 56.0f + 1024.0f * tr.fraction;
			}
		}
		return idx;
	}
}

static int rCellX( int idx ) { int cx = r_cellKey[idx] >> 16; if ( cx & 0x8000 ) cx -= 65536; return cx; }
static int rCellY( int idx ) { int cy = r_cellKey[idx] & 0xffff; if ( cy & 0x8000 ) cy -= 65536; return cy; }

#define STATE( cell, level ) ( ( cell ) * RULER_LEVELS + ( level ) )
#define STATE_CELL( s ) ( ( s ) / RULER_LEVELS )
#define STATE_LEVEL( s ) ( ( s ) % RULER_LEVELS )

/* a level counts as the finish only when the runner box standing
 * there (or jumping from it, apex 48.5) reaches the trigger's height:
 * cpm_1's finish hangs 630 units over the spawn room's floor, and an
 * x/y match alone ended the route at the spawn. */
static int rLevelInFinish( const simWorld *w, float z ) {
	return z + 32.0f + 48.5f > w->finishMins[2] && z - 24.0f < w->finishMaxs[2];
}

int rulerGenerate( const simWorld *w, const char *outPath, [[maybe_unused]] float sampleEvery, const char *rawPath, int loose ) {
	int heapSize = 0;
	heapItem *heap = malloc( RULER_MAX_CELLS * 4 * 16 * sizeof( heapItem ) );
	float spawnX = w->spawnOrigin[0], spawnY = w->spawnOrigin[1], spawnZ = w->spawnOrigin[2];
	float finX = ( w->finishMins[0] + w->finishMaxs[0] ) * 0.5f;
	float finY = ( w->finishMins[1] + w->finishMaxs[1] ) * 0.5f;
	int i, startCell, startLevel = 0, finishState = -1, bestState = -1;
	float bestDist = 1e30f;

	r_world = w;
	{
		float finBottom = w->hasFinish ? w->finishMins[2] - 300.0f : -600.0f;
		r_traceBottom = finBottom < -600.0f ? finBottom : -600.0f;
	}
	r_cells = calloc( RULER_MAX_CELLS, sizeof( rulerCell ) );
	r_cellKey = calloc( RULER_MAX_CELLS, sizeof( int ) );
	r_table = malloc( RULER_TABLE * sizeof( int ) );
	for ( i = 0; i < RULER_TABLE; i++ ) r_table[i] = -1;
	r_cellCount = 0;
	r_originX = ( int )(float)(floorf( spawnX / RULER_CELL )) * ( int )RULER_CELL - 2048 * ( int )RULER_CELL;
	r_originY = ( int )(float)(floorf( spawnY / RULER_CELL )) * ( int )RULER_CELL - 2048 * ( int )RULER_CELL;

	startCell = rFindCell( ( int )(float)(floorf( spawnX / RULER_CELL )) - r_originX / ( int )RULER_CELL,
		( int )(float)(floorf( spawnY / RULER_CELL )) - r_originY / ( int )RULER_CELL, 1 );
	if ( startCell < 0 || r_cells[startCell].nLevels == 0 ) {
		fprintf( stderr, "ruler: spawn cell not walkable\n" );
		return -1;
	}
	/* start on the level nearest the spawn z */
	{
		float best = 1e30f;
		if ( getenv( "PUFFLING_VERBOSE" ) ) {
			printf( "ruler: spawn cell %d levels:", r_cells[startCell].nLevels );
			for ( i = 0; i < r_cells[startCell].nLevels; i++ ) printf( " %.0f", (double)(r_cells[startCell].z[i]) );
			printf( "\n" );
		}
		for ( i = 0; i < r_cells[startCell].nLevels; i++ ) {
			float d = fabsf( r_cells[startCell].z[i] - spawnZ );
			if ( d < best ) { best = d; startLevel = i; }
		}
	}
	r_cells[startCell].g[startLevel] = 0.0f;
	r_cells[startCell].f[startLevel] = 0.0f;
	heapPush( heap, &heapSize, STATE( startCell, startLevel ), 0.0f );

	/* trigger edge far ends: the teleport's destination cell at the
	 * level nearest its origin, and the push pad's landing cell, found
	 * by walking the pad's own arc. Invalid entries keep level -1. */
	{
		int ti;
		memset( r_tEdge, -1, sizeof( r_tEdge ) );
		memset( r_pEdge, -1, sizeof( r_pEdge ) );
		for ( ti = 0; ti < w->nTeleports; ti++ ) {
			const simTeleport *t = &w->teleports[ti];
			int cx = ( int )(float)(floorf( t->dest[0] / RULER_CELL )) - r_originX / ( int )RULER_CELL;
			int cy = ( int )(float)(floorf( t->dest[1] / RULER_CELL )) - r_originY / ( int )RULER_CELL;
			int cell = rFindCell( cx, cy, 1 ), li, best = -1;
			float bd = 1e30f;
			if ( cell < 0 || !r_cells[cell].nLevels ) continue;
			for ( li = 0; li < r_cells[cell].nLevels; li++ ) {
				float d = fabsf( r_cells[cell].z[li] - t->dest[2] );
				if ( d < bd ) { bd = d; best = li; }
			}
			r_tEdge[ti].cell = cell;
			r_tEdge[ti].level = best;
		}
		for ( ti = 0; ti < w->nPushes; ti++ ) {
			float lx, ly, lz;
			if ( !rPushLanding( w, &w->pushes[ti], &lx, &ly, &lz ) ) continue;
			{
				int cx = ( int )(float)(floorf( lx / RULER_CELL )) - r_originX / ( int )RULER_CELL;
				int cy = ( int )(float)(floorf( ly / RULER_CELL )) - r_originY / ( int )RULER_CELL;
				int cell = rFindCell( cx, cy, 1 ), li, best = -1;
				float bd = 1e30f;
				if ( cell < 0 || !r_cells[cell].nLevels ) continue;
				for ( li = 0; li < r_cells[cell].nLevels; li++ ) {
					float d = fabsf( r_cells[cell].z[li] - lz );
					if ( d < bd ) { bd = d; best = li; }
				}
				r_pEdge[ti].cell = cell;
				r_pEdge[ti].level = best;
				if ( getenv( "PUFFLING_VERBOSE" ) )
					printf( "ruler: push landing cell %d level %d at %.0f %.0f z %.1f\n", cell, best, (double)(lx), (double)(ly), (double)(lz) );
			}
		}
	}

	/* the state relax: from (cur, level) to the neighbor's level closest
	 * in height among those reachable (any drop, climbs <= jump) */
	{
		#define RELAX( ncell, nlevel, cost ) \
			do { \
				rulerCell *nc = &r_cells[ncell]; \
				if ( !nc->closed[nlevel] ) { \
					float ng = r_cells[STATE_CELL( curS )].g[STATE_LEVEL( curS )] + ( cost ); \
					if ( ng < nc->g[nlevel] - 1e-6f || nc->g[nlevel] < -1e9f ) { \
						rulerPt c; float h; \
						/* edge honesty: trace the move before committing it, \
						 * so no accepted edge passes through solid */ \
						if ( !rEdgeOpen( curX, curY, curZ, nX, nY, nc->z[nlevel] ) ) { \
						static int r_dbgN = 0; \
						if ( getenv( "PUFFLING_EDGE_DEBUG" ) && r_dbgN++ < atoi( getenv( "PUFFLING_EDGE_DEBUG" ) ) ) \
							printf( "edge blocked: (%.0f,%.0f,%.1f) -> (%.0f,%.0f,%.1f)\n", (double)(curX), (double)(curY), (double)(curZ), (double)(nX), (double)(nY), (double)(nc->z[nlevel]) ); \
						break; \
					} \
						nc->g[nlevel] = ng; \
						nc->cameFrom[nlevel] = curS; \
						c = rCellPt( ncell ); \
						h = sqrtf( ( c.x - finX ) * ( c.x - finX ) + ( c.y - finY ) * ( c.y - finY ) ) / RULER_CELL; \
						nc->f[nlevel] = ng + h; \
						heapPush( heap, &heapSize, STATE( ncell, nlevel ), nc->f[nlevel] ); \
					} \
				} \
			} while ( 0 )

		int closedCount[8] = { 0 };
		while ( heapSize > 0 ) {
			int curS = heapPop( heap, &heapSize );
			int curCell = STATE_CELL( curS ), curLevel = STATE_LEVEL( curS );
			float curZ = r_cells[curCell].z[curLevel];
			float curX, curY;
			closedCount[curLevel]++;
			int cx, cy;
			float nX, nY;
			if ( r_cells[curCell].closed[curLevel] ) continue;
			r_cells[curCell].closed[curLevel] = 1;
			{
				rulerPt c = rCellPt( curCell );
				float d = sqrtf( ( c.x - finX ) * ( c.x - finX ) + ( c.y - finY ) * ( c.y - finY ) );
				if ( d < bestDist ) { bestDist = d; bestState = curS; }
			}
			cx = rCellX( curCell );
			cy = rCellY( curCell );
			curX = (float)(cx) * RULER_CELL + (float)(r_originX) + RULER_CELL * 0.5f;
			curY = (float)(cy) * RULER_CELL + (float)(r_originY) + RULER_CELL * 0.5f;
			if ( getenv( "PUFFLING_CLOSE_DEBUG" ) ) {
				static int r_dbgN = 0;
				if ( r_dbgN++ < atoi( getenv( "PUFFLING_CLOSE_DEBUG" ) ) )
					printf( "close #%d: (%.0f,%.0f,%.1f) g %.1f\n", r_dbgN, (double)(curX), (double)(curY), (double)(curZ), (double)(r_cells[curCell].g[curLevel]) );
			}
			/* a cell whose runner box touches a game trigger is
			 * transient: the game moves the runner the same command.
			 * Its only way out is the trigger's own edge, so the walk
			 * neighbors below never run for it (no line across a pad,
			 * none along the respawn floor that resets the runner). */
			if ( rTouchesTeleport( w, curX, curY, curZ ) || rTouchesPush( w, curX, curY, curZ ) ) {
				int ti;
				r_traceOff = qtrue;
				for ( ti = 0; ti < w->nTeleports; ti++ ) {
					const simTeleport *t = &w->teleports[ti];
					rulerPt tp;
					if ( !( curX + 15 > t->mins[0] && curX - 15 < t->maxs[0]
						&& curY + 15 > t->mins[1] && curY - 15 < t->maxs[1]
						&& curZ + 32 > t->mins[2] && curZ - 24 < t->maxs[2] ) ) continue;
					if ( r_tEdge[ti].level < 0 ) continue;
					tp = rCellPt( r_tEdge[ti].cell );
					nX = tp.x; nY = tp.y;
					RELAX( r_tEdge[ti].cell, r_tEdge[ti].level, 1.0f );
				}
				for ( ti = 0; ti < w->nPushes; ti++ ) {
					const simPush *s = &w->pushes[ti];
					rulerPt tp;
					if ( !( curX + 15 > s->mins[0] && curX - 15 < s->maxs[0]
						&& curY + 15 > s->mins[1] && curY - 15 < s->maxs[1]
						&& curZ + 32 > s->mins[2] && curZ - 24 < s->maxs[2] ) ) continue;
					if ( r_pEdge[ti].level < 0 ) continue;
					tp = rCellPt( r_pEdge[ti].cell );
					nX = tp.x; nY = tp.y;
					RELAX( r_pEdge[ti].cell, r_pEdge[ti].level, 1.0f );
				}
				r_traceOff = qfalse;
				continue;
			}
			/* walking edges and jump edges share the level choice. The
			 * full circular neighborhood within 10 cells, not just 8
			 * directional lines: the marathon's plaza-to-runway water
			 * crossing is a (7,2) cell offset no 8-direction line
			 * reaches. The 8 lines are a subset of this loop, so the
			 * corridor courses keep their short edges; long edges at
			 * intermediate angles are new. */
			{
				int dx, dy;
				for ( dx = -10; dx <= 10; dx++ ) {
					for ( dy = -10; dy <= 10; dy++ ) {
						float cost;
						int nx, ny, ncell;
						int li;
						if ( dx == 0 && dy == 0 ) continue;
						if ( dx * dx + dy * dy > 100 ) continue;   /* 10-cell radius */
						cost = sqrtf( ( float )( dx * dx + dy * dy ) );
						nx = cx + dx;
						ny = cy + dy;
						ncell = rFindCell( nx, ny, 1 );
						if ( ncell < 0 ) continue;
						if ( r_cells[ncell].nLevels == 0 ) continue;
						nX = (float)(nx) * RULER_CELL + (float)(r_originX) + RULER_CELL * 0.5f;
						nY = (float)(ny) * RULER_CELL + (float)(r_originY) + RULER_CELL * 0.5f;
						/* relax every reachable level: any drop, climb at
						 * most jump height. Cells with clearance under
						 * a full jump arc's box top (~102 floor-to-solid)
						 * cost extra: the route prefers a lane it can hop
						 * through over a beam forest it would slam into. */
						for ( li = 0; li < r_cells[ncell].nLevels; li++ ) {
							float dz = r_cells[ncell].z[li] - curZ;
							if ( dz > RULER_CLIMB ) continue;
							RELAX( ncell, li, cost + ( r_cells[ncell].clear[li] < 104.0f ? 1.0f : 0.0f ) );
						}
					}
				}
			}
		}
		#undef RELAX
		if ( getenv( "PUFFLING_VERBOSE" ) ) {
			printf( "ruler: closed per level:" );
			for ( i = 0; i < 8; i++ ) printf( " %d", closedCount[i] );
			printf( "\n" );
		}
		/* Walk-reachable big-drop census (PUFFLING_LEDGE_MIN set): the
		 * closed A* set is exactly the (cell, level) pairs a runner
		 * can stand on coming from the spawn under the route rules
		 * (climbs up to a jump, drops of any depth). A ledge
		 * candidate is a reachable level whose side neighbor's
		 * topmost floor below it sits LEDGE_MIN..LEDGE_MAX under it:
		 * walking off that edge falls that many units onto the
		 * neighbor floor. Levels are trace endpos (floor + 24), the
		 * offset cancels in the difference. */
		if ( getenv( "PUFFLING_LEDGE_MIN" ) ) {
			float lo = (float)(atof( getenv( "PUFFLING_LEDGE_MIN" ) ));
			float hi = (float)(atof( getenv( "PUFFLING_LEDGE_MAX" ) ? getenv( "PUFFLING_LEDGE_MAX" ) : "400" ));
			static const int dirs[4][2] = { { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 } };
			int ci, d;
			int found = 0;
			for ( ci = 0; ci < r_cellCount; ci++ ) {
				int li;
				for ( li = 0; li < r_cells[ci].nLevels; li++ ) {
					float top = r_cells[ci].z[li];
					if ( r_cells[ci].g[li] < -1e9f ) continue;   /* unreachable from spawn */
					for ( d = 0; d < 4; d++ ) {
						int ncell = rFindCell( rCellX( ci ) + dirs[d][0], rCellY( ci ) + dirs[d][1], 0 );
						float land = -1e30f;
						int nl;
						if ( ncell < 0 ) continue;
						for ( nl = 0; nl < r_cells[ncell].nLevels; nl++ ) {
							float z = r_cells[ncell].z[nl];
							if ( z < top - 18.0f && z > land ) land = z;
						}
						if ( land < -1e29f ) continue;
						{
							float drop = top - land;
							if ( drop >= lo && drop <= hi ) {
								rulerPt a = rCellPt( ci ), b = rCellPt( ncell );
								printf( "ledge: top %.0f %.0f z %.2f, land %.0f %.0f z %.2f, drop %.2f\n",
									(double)(a.x), (double)(a.y), (double)(top - 24.0f), (double)(b.x), (double)(b.y), (double)(land - 24.0f), (double)(drop) );
								found++;
							}
						}
					}
				}
			}
			printf( "ruler: %d ledge candidates %.0f..%.0f\n", found, (double)(lo), (double)(hi) );
			/* PUFFLING_LEDGE_TRACE="x y z": print the cameFrom chain of
			 * the nearest state, to see how the route rules reach it */
			if ( getenv( "PUFFLING_LEDGE_TRACE" ) ) {
				float tx, ty, tz;
				int tcell = -1, tl = -1;
				[[maybe_unused]] rulerPt tp;
				sscanf( getenv( "PUFFLING_LEDGE_TRACE" ), "%f %f %f", &tx, &ty, &tz );
				{
					int tci, tli;
					float tbest = 1e30f;
					for ( tci = 0; tci < r_cellCount; tci++ ) {
						rulerPt a = rCellPt( tci );
						float tdist = ( a.x - tx ) * ( a.x - tx ) + ( a.y - ty ) * ( a.y - ty );
						if ( tdist > 48 * 48 ) continue;
						for ( tli = 0; tli < r_cells[tci].nLevels; tli++ ) {
							float dz = fabsf( r_cells[tci].z[tli] - 24.0f - tz );
							if ( r_cells[tci].g[tli] < -1e9f ) continue;
							if ( tdist + dz * dz < tbest ) { tbest = tdist + dz * dz; tcell = tci; tl = tli; }
						}
					}
				}
				if ( tcell < 0 ) { printf( "ruler: no reachable state near %.0f %.0f %.0f\n", (double)(tx), (double)(ty), (double)(tz) ); }
				else {
					int s = STATE( tcell, tl ), hops = 0;
					while ( s != STATE( startCell, startLevel ) && hops++ < 4096 ) {
						rulerPt a = rCellPt( STATE_CELL( s ) );
						int ns = r_cells[STATE_CELL( s )].cameFrom[STATE_LEVEL( s )];
						rulerPt b = rCellPt( STATE_CELL( ns ) );
						printf( "  hop: (%.0f %.0f z %.2f) <- (%.0f %.0f z %.2f), g %.1f\n",
							(double)(a.x), (double)(a.y), (double)(r_cells[STATE_CELL( s )].z[STATE_LEVEL( s )] - 24.0f),
							(double)(b.x), (double)(b.y), (double)(r_cells[STATE_CELL( ns )].z[STATE_LEVEL( ns )] - 24.0f),
							(double)(r_cells[STATE_CELL( s )].g[STATE_LEVEL( s )]) );
						if ( ns == s ) break;
						s = ns;
					}
				}
			}
		}
	}

	/* the finish cell: reached, or the closest approach. The
	 * trigger is a volume and the finish hall's floor is often a
	 * drop into it, so the cell holding the trigger's center can
	 * be overhang or void with no standable level at all; accept
	 * any cell whose area overlaps the trigger box (a runner's
	 * box standing there touches the trigger). */
	{
		int fcell = rFindCell( ( int )(float)(floorf( finX / RULER_CELL )) - r_originX / ( int )RULER_CELL,
			( int )(float)(floorf( finY / RULER_CELL )) - r_originY / ( int )RULER_CELL, 1 );
		int reached = 0;
		if ( fcell >= 0 && r_cells[fcell].nLevels > 0 ) {
			for ( i = 0; i < r_cells[fcell].nLevels; i++ ) {
				if ( r_cells[fcell].g[i] > 1e-6f && rLevelInFinish( w, r_cells[fcell].z[i] ) ) { finishState = STATE( fcell, i ); reached = 1; break; }
			}
		}
		if ( !reached ) {
			int cx0 = ( int )(float)(floorf( ( w->finishMins[0] - 24.0f ) / RULER_CELL )) - r_originX / ( int )RULER_CELL;
			int cx1 = ( int )(float)(floorf( ( w->finishMaxs[0] + 24.0f ) / RULER_CELL )) - r_originX / ( int )RULER_CELL;
			int cy0 = ( int )(float)(floorf( ( w->finishMins[1] - 24.0f ) / RULER_CELL )) - r_originY / ( int )RULER_CELL;
			int cy1 = ( int )(float)(floorf( ( w->finishMaxs[1] + 24.0f ) / RULER_CELL )) - r_originY / ( int )RULER_CELL;
			int cxi, cyi, li;
			for ( cxi = cx0; cxi <= cx1 && !reached; cxi++ )
			for ( cyi = cy0; cyi <= cy1 && !reached; cyi++ ) {
				int cc = rFindCell( cxi, cyi, 0 );
				if ( cc < 0 ) continue;
				for ( li = 0; li < r_cells[cc].nLevels; li++ ) {
					if ( r_cells[cc].g[li] > 1e-6f && rLevelInFinish( w, r_cells[cc].z[li] ) ) {
						finishState = STATE( cc, li );
						reached = 1;
						break;
					}
				}
			}
		}
		if ( finishState < 0 ) finishState = bestState;
		if ( finishState < 0 ) {
			fprintf( stderr, "ruler: no path found (closest %f)\n", (double)(bestDist) );
			return -1;
		}
		{
			rulerPt bp = rCellPt( STATE_CELL( bestState >= 0 ? bestState : finishState ) );
			printf( "ruler: %d cells traced, finish offset %.0f, closest %.0f %.0f\n",
				r_cellCount, (double)(bestDist), (double)(bp.x), (double)(bp.y) );
			/* a closest-approach finish means the A* never reached the
			 * finish cell at all: the trigger sits somewhere the climb
			 * rules cannot route (a tower, a weapon-only ascent). Such a
			 * ruler points the hop search at a goal it never reaches,
			 * and the whole budget is spent saturating the wrong place,
			 * so refuse loudly instead */
			if ( !reached ) {
				fprintf( stderr, "ruler: no route to the finish (closest %.0f %.0f, offset %.0f)\n",
					(double)(bp.x), (double)(bp.y), (double)(bestDist) );
				free( r_cells ); free( r_cellKey ); free( r_table ); free( heap );
				return -1;
			}
		}
	}

	/* walk the chain back, then smooth into the ruler */
	{
		int chain[8192], depth = 0, s = finishState;
		rulerPt *raw;
		int rawCount;
		rulerPt *smooth;
		int smoothCount = 0;
		FILE *f;

		while ( s != STATE( startCell, startLevel ) && depth < 8192 ) {
			chain[depth++] = s;
			s = r_cells[STATE_CELL( s )].cameFrom[STATE_LEVEL( s )];
		}
		chain[depth++] = STATE( startCell, startLevel );
		raw = malloc( (unsigned long)(depth) * sizeof( rulerPt ) );
		for ( i = 0; i < depth; i++ ) {
			int st = chain[depth - 1 - i];
			rulerPt p = rCellPt( STATE_CELL( st ) );
			p.z = r_cells[STATE_CELL( st )].z[STATE_LEVEL( st )];
			raw[i] = p;
			if ( getenv( "PUFFLING_VERBOSE" ) && ( i % 8 == 0 ) )
				printf( "  raw %d: %.0f %.0f z %.0f\n", i, (double)(p.x), (double)(p.y), (double)(p.z) );
		}
		rawCount = depth;

		/* greedy shortcut smoothing. The strict mode keeps only
		 * shortcuts whose samples sit on floors that track the height
		 * interpolation between the endpoints: the original
		 * either-endpoint window spans about 500 units on descending
		 * courses, which cut the tatmt-s3 ruler straight through a pit
		 * maze the A* had routed around. But some courses (Lava
		 * Ledges runs its straights over descents beneath overhangs)
		 * have no height-tracking shortcut at all, and the strict line
		 * then degenerates into the A* chain's switchback weave,
		 * which the closed-form hop search cannot follow: those
		 * courses keep the original test, selected with --loose */
		smooth = malloc( (unsigned long)(rawCount) * sizeof( rulerPt ) );
		smoothCount = rulerSmooth( w, raw, rawCount, smooth, loose );

		f = fopen( outPath, "w" );
		if ( f ) {
			fprintf( f, "# auto ruler from %s: spawn to finish\n", w->name );
			fprintf( f, "# columns: x y z clear. z is the floor the point sits on;\n" );
			fprintf( f, "# clear is the tightest floor-to-solid distance along the\n" );
			fprintf( f, "# segment starting at this point (a hop arc needs ~102).\n" );
			for ( i = 0; i < smoothCount; i++ ) {
				float seg = 1e9f;
				if ( i + 1 < smoothCount )
					seg = rulerSegClear( w, smooth[i].x, smooth[i].y, smooth[i].z,
						smooth[i + 1].x, smooth[i + 1].y, smooth[i + 1].z );
				fprintf( f, "%.1f %.1f %.1f %.1f\n", (double)(smooth[i].x), (double)(smooth[i].y), (double)(smooth[i].z), (double)(seg) );
			}
			fclose( f );
			printf( "ruler: %d raw -> %d smooth points, wrote %s\n", rawCount, smoothCount, outPath );
		}
		/* the unsimplified A* chain, for trying the raw line as a ruler */
		if ( rawPath ) {
			FILE *rf = fopen( rawPath, "w" );
			if ( rf ) {
				for ( i = 0; i < rawCount; i++ )
					fprintf( rf, "%.1f %.1f %.1f\n", (double)(raw[i].x), (double)(raw[i].y), (double)(raw[i].z) );
				fclose( rf );
				printf( "ruler: %d raw points, wrote %s\n", rawCount, rawPath );
			}
		}
		free( raw );
		free( smooth );
	}
	free( r_cells ); free( r_cellKey ); free( r_table ); free( heap );
	return 0;
}
