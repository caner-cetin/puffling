/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Hop-graph search: contact-event-level trajectory optimization. The
 * decision space is per hop, not per tick: within a flight the
 * closed-form analytic strafe controller is speed-optimal for whatever
 * heading it chases, so the only real decision each hop is the heading
 * to steer toward. This search rolls one hop per edge (analytic control,
 * jump pressed on the landing tick, landing-aware press before ground),
 * and the lattice layers are hops: about thirty decisions per course
 * instead of sixty thousand tick decisions, which is why it runs in
 * seconds instead of tens of minutes. The ruler (demo line or hand
 * waypoints) supplies the heading reference; no recorded velocities
 * are used, so maps without demos work. */
#include "prof.h"
#include "search.h"
#include "stitch.h"
#include "cpmact.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <pthread.h>

#define HOP_MAX_STATES 512
#define HOP_TABLE 65536
#define HOP_LAYERS 256
#define HOP_TICK_CAP 120

/* ---- the certified overbounce bands ----
 * A walk-off leaves the runner's origin at ledge_floor+24 with vz 0,
 * so the fall's phase is frac(drop) and the band table is a function
 * of the drop alone: one lazily scanned list serves every ledge. The
 * scan is the survey's method: a static fall per candidate height,
 * the two-tick detector (the fall tick ends grounded-unclipped, the
 * next tick's PM_WalkMove slope redirect turns the fall speed into
 * new velocity). Engine-certified per move: see the README's
 * Overbounce section. */
typedef struct { float lo, hi; } obBand;
static obBand *obBandsList;
static int obBandsCount;
static int obBandsScanned;

static void obBandsInit( const simWorld *w ) {
	static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
	vec3_t start, end;
	trace_t tr;
	float floorZ, drop;
	if ( obBandsScanned ) return;
	obBandsScanned = 1;
	/* any flat column works: the bands are drop-only */
	VectorSet( start, 0, 0, 600 );
	VectorSet( end, 0, 0, -2048 );
	simTraceBox( &tr, start, end, mins, maxs, MASK_PLAYERSOLID );
	floorZ = tr.endpos[2];
	obBandsList = malloc( 4200 * sizeof( obBand ) );
	for ( drop = 1.0f; drop <= 400.0f; drop += 0.1f ) {
		simPlayer p;
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		int t, bounced = 0;
		memset( &p, 0, sizeof( p ) );
		p.ps.pm_type = PM_NORMAL;
		VectorSet( p.ps.origin, 0, 0, floorZ + drop );
		p.ps.speed = 320;
		p.ps.gravity = 800;
		p.ps.stats[STAT_HEALTH] = 100;
		memset( &cmd, 0, sizeof( cmd ) );
		for ( t = 0; t < 300; t++ ) {
			simStep( w, &p, &cmd );
			if ( !simGrounded( &p.ps ) && p.ps.velocity[2] > 0.0f ) { bounced = 1; break; }
			if ( simGrounded( &p.ps ) && fabsf( p.ps.velocity[2] ) < 10.0f ) break;
		}
		if ( bounced ) {
			if ( obBandsCount && obBandsList[obBandsCount-1].hi >= drop - 0.11f )
				obBandsList[obBandsCount-1].hi = drop;
			else {
				obBandsList[obBandsCount].lo = drop - 0.1f;
				obBandsList[obBandsCount].hi = drop;
				obBandsCount++;
			}
		}
	}
	printf( "hop walkoff: %d overbounce bands in 1..400 (drop feet-fall units)\n",
		obBandsCount );
}

/* the drop into the next landing level dead ahead, or -1 when the
 * ground simply continues (no ledge within the probe) */
static float obLedgeDrop( [[maybe_unused]] const simWorld *w, const playerState_t *ps, float headingDeg ) {
	static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
	vec3_t start, end;
	trace_t tr;
	float rad = headingDeg * ( float )M_PI / 180.0f;
	float dx = cosf( rad ), dy = sinf( rad );
	VectorSet( start, ps->origin[0] + dx * 44.0f, ps->origin[1] + dy * 44.0f, ps->origin[2] + 4.0f );
	VectorSet( end, start[0], start[1], start[2] - 420.0f );
	simTraceBox( &tr, start, end, mins, maxs, MASK_PLAYERSOLID );
	if ( tr.startsolid || tr.fraction >= 1.0f ) return -1.0f;
	return ps->origin[2] - tr.endpos[2];
}

static int obInBands( float drop ) {
	int i;
	/* small step-downs are densely banded but bounce almost nothing
	 * (the redirect adds at most the fall speed, ~113 ups at a drop of
	 * 8) while breaking the hop chain's rhythm; the walk-off is for
	 * real ledges where the fall is worth folding in */
	if ( drop < 24.0f || drop > 400.0f ) return 0;
	for ( i = 0; i < obBandsCount; i++ )
		if ( drop > obBandsList[i].lo && drop <= obBandsList[i].hi ) return 1;
	return 0;
}

/* one up-trace from the grounded state: the room the box needs for a
 * full jump arc (the origin rises 45.6). Under a ceiling that will
 * not fit the arc, the hop controller must not jump at all: the ramp
 * rides and walk-offs keep working, the slam does not happen. */
static int hopHeadroomFits( [[maybe_unused]] const simWorld *w, const playerState_t *ps ) {
	static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
	vec3_t start, end;
	trace_t tr;
	VectorCopy( ps->origin, start );
	VectorSet( end, ps->origin[0], ps->origin[1], ps->origin[2] + 52.0f );
	simTraceBox( &tr, start, end, mins, maxs, MASK_PLAYERSOLID );
	if ( tr.startsolid ) return 0;
	return tr.fraction >= 1.0f || 52.0f * tr.fraction >= 46.0f;
}

typedef struct {
	simPlayer state;
	int parent;               /* index into the previous hop layer */
	int action;               /* heading choice id */
	int rows;                 /* plan rows consumed so far */
} hopState;

/* one closed-form hop: analytic strafe toward `heading`,
 * chaining jumps, until the tick after the next landing (or tickCap) */
static thread_local int lastCrash;
static thread_local int lastSlamCount;
static thread_local float lastSlamLoss;

/* The environment switches, read once: getenv in the per-tick loop was 5%
 * of the kragle lattice, and the lattice rolls hops on several threads. */
typedef struct {
	int sideHold, sideLatch, yawHold, squash, rockets, walkoff;
	int hasSideHold, hasSideLatch;
	float yawCap;
	int traceSkim, traceClear, traceWalkoff, traceHops;  /* traceHops 2: every tick */
	int sideOnly;   /* PUFFLING_SIDE_ONLY: the old pure side-strafe air law */
	int rocketMode; /* PUFFLING_ROCKETS: 1 fire while descending, "jump" fire
	                 * on each takeoff, aimed behind the runner */
	float rocketPitch; /* PUFFLING_ROCKET_PITCH: the takeoff shot's pitch (70) */
	int rampJump;   /* PUFFLING_RAMP_JUMP: jump on an up-slope instead of
	                 * riding it (CPM's jump adds to the redirect) */
} hopEnvFlags;
static hopEnvFlags hopEnv;
static pthread_once_t hopEnvOnce = PTHREAD_ONCE_INIT;

static void hopEnvRead( void ) {
	const char *v;
	if ( ( v = getenv( "PUFFLING_SIDE_HOLD" ) ) ) { hopEnv.hasSideHold = 1; hopEnv.sideHold = atoi( v ); }
	if ( ( v = getenv( "PUFFLING_SIDE_LATCH" ) ) ) { hopEnv.hasSideLatch = 1; hopEnv.sideLatch = atoi( v ); }
	if ( ( v = getenv( "PUFFLING_YAW_CAP" ) ) ) hopEnv.yawCap = ( float )atof( v );
	if ( ( v = getenv( "PUFFLING_YAW_HOLD" ) ) ) hopEnv.yawHold = atoi( v );
	hopEnv.squash = getenv( "PUFFLING_SQUASH" ) != NULL;
	hopEnv.rockets = getenv( "PUFFLING_ROCKETS" ) != NULL;
	if ( ( v = getenv( "PUFFLING_ROCKETS" ) ) ) hopEnv.rocketMode = strcmp( v, "jump" ) ? 1 : 2;
	hopEnv.rocketPitch = ( v = getenv( "PUFFLING_ROCKET_PITCH" ) ) ? ( float )atof( v ) : 70.0f;
	hopEnv.walkoff = getenv( "PUFFLING_WALKOFF" ) != NULL;
	hopEnv.traceSkim = getenv( "PUFFLING_TRACE_SKIM" ) != NULL;
	hopEnv.traceClear = getenv( "PUFFLING_TRACE_CLEAR" ) != NULL;
	hopEnv.traceWalkoff = getenv( "PUFFLING_TRACE_WALKOFF" ) != NULL;
	if ( ( v = getenv( "PUFFLING_TRACE_HOPTICKS" ) ) ) hopEnv.traceHops = v[0] == '2' ? 2 : 1;
	hopEnv.sideOnly = getenv( "PUFFLING_SIDE_ONLY" ) != NULL;
	hopEnv.rampJump = getenv( "PUFFLING_RAMP_JUMP" ) != NULL;
}

/* Whether the air branch below will pre-press the jump key this command. */
static int hopAirPress( const simWorld *w, const playerState_t *ps, int jumpMode ) {
	vec3_t n;
	if ( ps->velocity[2] >= 0.0f || jumpMode == 2 ) return 0;
	if ( !searchLandingPlane( w, ps, 3, n ) ) return 0;
	/* the ride rule compares the slope's redirect with a fixed 270, the
	 * VQ3 jump. CPM adds the 270 (and the 100 double) to a rising vz,
	 * so on a CPM up-slope the jump keeps the redirect and skips the
	 * ride's friction ticks: the 18.544 bull-highway ramp double */
	return jumpMode == 1 || hopEnv.rampJump || searchSlopeRedirect( ps, n ) <= 270.0f;
}

/* read the switches and, with the walk-off on, scan the overbounce bands
 * before any worker thread rolls a hop */
void hopPrepare( const simWorld *w ) {
	pthread_once( &hopEnvOnce, hopEnvRead );
	if ( hopEnv.walkoff ) obBandsInit( w );
}

int hopGraphCrashed( void ) {
	return lastCrash;
}

/* slams the last hopGraphRollMode call counted: the lattice prices them */
int hopGraphSlamCount( void ) {
	return lastSlamCount;
}

/* the speed those slams removed along their normals: a 794-ups clip costs
 * the run about 0.8 s, so the search prices what it measures */
float hopGraphSlamLoss( void ) {
	return lastSlamLoss;
}

/* ---- the PMF_TIME_LAND skim ----
 * A landing faster than 200 ups down sets PMF_TIME_LAND and pm_time 250,
 * and while the timer runs PM_SlideMove restores the pre-collision
 * velocity: a wall stops the box but takes no speed. The window is 7 moves
 * at 32 ms. A wall that ends inside it can be ridden at full speed; one
 * that outlives it clips the normal component the moment the timer
 * expires. The record's west-doorway move is the first kind: pinned at
 * x -113 for 0.16 s while vx grows from -410 to -449, then out through
 * the opening at full speed. Without the window the same run read 599 to
 * 263 on the north wall.
 *
 * hopSkimFace finds that wall: a non-walkable world face the window
 * reaches in time, with a free run along its tangent for the rest of the
 * window. aimOut is the tangent direction, sideOut puts the air command
 * against the face, so the pmove restores the normal component while the
 * tangent keeps its speed. A face that continues past the window returns
 * zero: committing to it would only defer the clip. */
static int hopSkimFace( [[maybe_unused]] const simWorld *w, const playerState_t *ps, float remain,
	float courseHeading, vec3_t aimOut, int *sideOut ) {
	static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
	vec3_t start, stop, dir, n, t, probeFrom, probeTo;
	trace_t tr;
	float vx = ps->velocity[0], vy = ps->velocity[1];
	float spd = sqrtf( vx * vx + vy * vy );
	float reach, toWall, probe, tl, sign;
	float chRad = courseHeading * ( float )M_PI / 180.0f;
	if ( spd < 180.0f || remain < 2.0f * ( float )simStepMs / 1000.0f ) return 0;
	reach = spd * remain + 48.0f;
	VectorSet( dir, vx / spd, vy / spd, 0.0f );
	VectorCopy( ps->origin, start );
	start[2] += 2.0f;
	VectorMA( start, reach, dir, stop );
	simTraceBox( &tr, start, stop, mins, maxs, MASK_PLAYERSOLID );
	if ( tr.startsolid || tr.fraction >= 1.0f ) return 0;
	if ( tr.plane.normal[2] >= SIM_WALK_NORMAL || tr.plane.normal[2] <= -0.5f ) return 0;
	if ( tr.entityNum != ENTITYNUM_WORLD ) return 0;
	toWall = tr.fraction * reach / spd;
	/* the contact needs at least one tick of window left to ride it */
	if ( toWall > remain - ( float )simStepMs / 1000.0f ) return 0;
	VectorCopy( tr.plane.normal, n );
	t[0] = vx - ( vx * n[0] + vy * n[1] ) * n[0];
	t[1] = vy - ( vx * n[0] + vy * n[1] ) * n[1];
	t[2] = 0.0f;
	tl = sqrtf( t[0] * t[0] + t[1] * t[1] );
	if ( tl < spd * 0.2f ) return 0;   /* head-on: nothing to slide along */
	t[0] /= tl;
	t[1] /= tl;
	/* the face has to lead toward the course: riding a wall sideways
	 * ends at a corner pointing away from the ruler, which the beam
	 * value reads as a longer path. 65 degrees is the widest the
	 * doorway's northward slide is off the west-north aim. */
	if ( t[0] * cosf( chRad ) + t[1] * sinf( chRad ) < 0.42f ) return 0;
	/* slide the box along the face: a clear trace to the end of the
	 * window means the face ends first (a doorway or a cut corner) */
	probe = spd * ( remain - toWall ) + 24.0f;
	VectorCopy( tr.endpos, probeFrom );
	probeFrom[0] += t[0] * 24.0f;
	probeFrom[1] += t[1] * 24.0f;
	probeFrom[2] = ps->origin[2];
	VectorMA( probeFrom, probe, t, probeTo );
	simTraceBox( &tr, probeFrom, probeTo, mins, maxs, MASK_PLAYERSOLID );
	if ( tr.startsolid || tr.fraction < 1.0f ) return 0;
	VectorCopy( t, aimOut );
	sign = -( vx * n[1] - vy * n[0] );
	*sideOut = sign >= 0.0f ? 1 : -1;
	return 1;
}

static int hopGraphRollModeBody( const simWorld *w, const refPoint *refs, const float *arc,
	int refCount, float look, simPlayer *p, float offset, int sideForce,
	int jumpMode, int tickCap, plan *out, int *tookOff );

/* hot: one zone per hop, the lattice's unit of work; each call rolls one
 * hop and spends its time inside simStep, so the hot flag puts the whole
 * hop chain in the hot text group. */
__attribute__(( hot ))
int hopGraphRollMode( const simWorld *w, const refPoint *refs, const float *arc,
	int refCount, float look, simPlayer *p, float offset, int sideForce,
	int jumpMode, int tickCap, plan *out, int *tookOff ) {
	int used;
	/* every caller (the lattice, optim and the hop searches) loads the
	 * ruler first and rejects refCount <= 0; the per-tick aim test below
	 * is therefore always on. */
	__builtin_assume( refs != NULL );
	__builtin_assume( arc != NULL );
	__builtin_assume( refCount > 0 );
	PROF_ZONE( zone, "hop roll" );
	used = hopGraphRollModeBody( w, refs, arc, refCount, look, p, offset, sideForce,
		jumpMode, tickCap, out, tookOff );
	PROF_END( zone );
	return used;
}

/* hot: the per-tick loop of a hop, called tickCap times per expansion. */
__attribute__(( hot ))
static int hopGraphRollModeBody( const simWorld *w, const refPoint *refs, const float *arc,
	int refCount, float look, simPlayer *p, float offset, int sideForce,
	int jumpMode, int tickCap, plan *out, int *tookOff ) {
	int t, air = 0, jumpedHere = 0, lastFireTick = -1000;
	int sideHold = 1, sideLatchTicks = 8, sideLatched = 0;   /* 8 ticks = 0.26 s at 32 ms */
	int skimSide = 0;
	float skimHeading = 0.0f;
	qboolean skimHere = qfalse;
	float latchedSide = 1.0f;
	float yawCap = 0.0f, lastYaw = p->ps.viewangles[YAW];
	int yawHold = 0, heldValid = 0;
	float heldOff = 0.0f;
	pthread_once( &hopEnvOnce, hopEnvRead );
	if ( hopEnv.hasSideHold ) { sideHold = hopEnv.sideHold; if ( sideHold < 1 ) sideHold = 1; }
	if ( hopEnv.hasSideLatch ) { sideLatchTicks = hopEnv.sideLatch; if ( sideLatchTicks < 0 ) sideLatchTicks = 0; }
	/* PUFFLING_YAW_CAP: degrees the commanded view may move per 8 ms
	 * tick (0 = uncapped, the old behavior). The record turns at about
	 * 50 deg/s, a third of a degree per tick, where the plan swings
	 * 500-1200 deg/s. PUFFLING_YAW_HOLD: re-solve the steering yaw only
	 * every N ticks and hold its angle relative to the velocity in
	 * between (0 = solve every tick, the old behavior). */
	yawCap = hopEnv.yawCap;
	yawHold = hopEnv.yawHold;
	int squashOn = hopEnv.squash;
	int rocketOn = p->hasRL && hopEnv.rockets;
	/* the plan carries the weapon selection so the engine's PM_Weapon
	 * can switch to the launcher before the first fire */
	float l = look > 0.0f ? look : 420.0f;
	*tookOff = 0;
	lastCrash = 0;
	lastSlamCount = 0;
	lastSlamLoss = 0.0f;
	for ( t = 0; t < tickCap; t++ ) {
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		const playerState_t *ps = &p->ps;
		float heading = offset;
		float spd = sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] );
		float pre = spd;
		float vhd, err, side;
		float aimClear = 1e9f;
		skimHere = qfalse;
		/* the rocket boost: fire whenever descending, subject to the
		 * refire rate (800 ms = 100 ticks). The explosion's knockback
		 * pushes the runner up and forward, extending the arc. The
		 * pad's flight is 2.3 s: one boost at the descent shifts the
		 * landing about 60 units east. Longer gaps chain multiple
		 * boosts — the marathon's 3176-unit water crossing needs
		 * sustained fire, the classic rocket-running technique. */
		if ( rocketOn ) cmd.weapon = WP_ROCKET_LAUNCHER;
		if ( rocketOn && hopEnv.rocketMode == 1 && !p->rocketInFlight
			&& !simGrounded( ps ) && ps->velocity[2] < 0
			&& ( t - lastFireTick ) >= 100 ) {
			cmd.attack = 1;
			cmd.pitch = 89.0f;   /* nearly straight down */
			lastFireTick = t;
		}
		if ( refs && arc && refCount > 0 ) {
			refPoint aim;
			float cross;
			float sNow = stitchProjectLine( refs, arc, refCount, &( int ){ 0 }, ps->origin, &cross );
			float effOff = offset;
			float aimYaw = 0.0f;
			float sEnd = stitchAimArc( refs, arc, refCount, sNow, l,
				!simGrounded( ps ), &aimYaw );
			if ( sEnd >= 0.0f ) stitchPointAt( refs, arc, refCount, sEnd, &aim );
			aimClear = aim.clear;
			/* the flight crosses every ruler segment between here and
			 * the aim: a jump decided at open sky can still fly INTO a
			 * low ceiling ahead (measured: hops launched 80 units west
			 * of the marathon's tower clipped the shelves mid-flight
			 * and the frontier died at the shelf edge), so the
			 * headroom gate needs the WORST clearance along the
			 * stretch, not the clearance at the aim */
			if ( sEnd >= 0.0f ) {
				float s;
				for ( s = sNow; s < sEnd; s += 48.0f ) {
					refPoint probe;
					stitchPointAt( refs, arc, refCount, s, &probe );
					if ( probe.clear < aimClear ) aimClear = probe.clear;
				}
			}
			if ( squashOn ) {
				float squash = cross <= 64.0f ? 1.0f : cross >= 256.0f ? 0.0f
					: 1.0f - ( cross - 64.0f ) / 192.0f;
				effOff *= squash;
			}
			heading = sEnd < 0.0f ? aimYaw
				: atan2f( aim.y - ps->origin[1], aim.x - ps->origin[0] ) * 180.0f / ( float )M_PI;
			heading += effOff;
		}
		/* the skim window: a hard landing within the last 250 ms restores
		 * velocity through wall contacts, so aim along a face that ends
		 * before the window does. The aim has to stay near the course
		 * heading; the tangent test in hopSkimFace enforces that. */
		if ( jumpMode == HOP_JUMP_SKIM && !simGrounded( ps )
			&& ( ps->pm_flags & PMF_TIME_LAND ) && ps->pm_time > 0 ) {
			vec3_t skimAim;
			if ( hopSkimFace( w, ps, (float)(ps->pm_time) * 0.001f, heading, skimAim, &skimSide ) ) {
				skimHere = qtrue;
				skimHeading = atan2f( skimAim[1], skimAim[0] ) * 180.0f / ( float )M_PI;
				if ( hopEnv.traceSkim )
					printf( "  skim: at %.0f %.0f %.0f speed %.0f pm %d, face aim %.0f\n",
						(double)(ps->origin[0]), (double)(ps->origin[1]), (double)(ps->origin[2]), (double)(spd), ps->pm_time, (double)(skimHeading) );
			}
		}
		if ( skimHere ) heading = skimHeading;
		vhd = spd > 1 ? (float)((double)(atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f) / M_PI) : heading;
		err = heading - vhd;
		while ( err > 180 ) err -= 360;
		while ( err < -180 ) err += 360;
		side = err > 0 ? 1.0f : -1.0f;
		/* PUFFLING_SIDE_LATCH: re-derive the strafe side only every N ticks
		 * (0 = every tick). The record holds one diagonal about 0.6 s and
		 * switches ~1.7 times a second; the plan re-solves from the aim
		 * error every 8-32 ms, so it flips 30-47 times a second. The input
		 * mix is otherwise identical (42% fwd+right, 38% fwd+left in
		 * both), which makes the switch rate the only difference left. */
		if ( sideLatchTicks > 0 && !sideForce ) {
			if ( !sideLatched || ( t % sideLatchTicks ) == 0 ) { latchedSide = side; sideLatched = 1; }
			side = latchedSide;
		}
		/* once aligned, alternate sides to hold the heading while still
		 * gaining speed: the half-beat. Below the analytic threshold
		 * the alternation cancels the wishdir saturation and the speed
		 * never grows past the low regime (measured: a marathon
		 * frontier stuck at 261 ups before a gap), so hold one side
		 * until the fast regime arrives */
		/* the half-beat alternation: above 320 ups the wish direction is
		 * flipped every tick, which keeps the projection onto the velocity
		 * near zero and lets the pair cancel. The record holds one side for
		 * most of a second instead (measured: 0.5-1.7 flips/s against our
		 * 30-47), so the hold length is a knob: PUFFLING_SIDE_HOLD ticks per
		 * side, 1 is the per-tick alternation. */
		if ( fabsf( err ) < 3 && spd > 320.0f ) side = ( ( t / sideHold ) & 1 ) ? 1.0f : -1.0f;
		/* a skimmed face needs the wishdir on the wall's side: the pmove
		 * restores the normal component, and the tangent component is
		 * what carries the runner to the face's end */
		if ( skimHere ) side = ( float )skimSide;
		/* a forced side lets the search choose the half-beat instead of
		 * deriving it from the aim error. The extremal values of the
		 * strafe dimension are the two sides, never the middle. */
		if ( sideForce ) side = ( float )sideForce;
		cmd.forward = 127;
		cmd.right = (int)(-side * 127);
		/* the pure side strafe turns: its 70 accel pushes 16.8 ups a
		 * move across the velocity, about 120 deg/s at 1,000 ups. It
		 * barely gains: its wish speed is 30, so above a few hundred ups
		 * it adds 0.36 ups a move at 1,000. The W+strafe diagonal keeps
		 * accel 1 at the full wish speed and adds 1.4 a move there with
		 * haste. Using only the side strafe held every kragle search near
		 * 1,000-1,300 ups (34 ups/s gained on the 78 hall against 140 for
		 * the diagonal). In the air, take whichever leaves more velocity
		 * along the aim: the side strafe in a turn, the diagonal on a
		 * straight. */
		searchAirKeys( ( int )side, &cmd.forward, &cmd.right );
		cmd.yaw = searchAnalyticYaw( ps, ( int )side, heading );
		if ( !simGrounded( ps ) && !hopEnv.sideOnly && spd > 1.0f ) {
			float hr = heading * ( float )M_PI / 180.0f, hx = cosf( hr ), hy = sinf( hr );
			float sx, sy, dx, dy;
			float dyaw = cpmActDiagonalYaw( ps, ( int )side, 0, heading );
			cpmActStrafeVelocity( ps, ( int )side, cmd.yaw, &sx, &sy );
			cpmActDiagonalVelocity( ps, ( int )side, 0, dyaw, &dx, &dy );
			if ( dx * hx + dy * hy > sx * hx + sy * hy ) {
				cmd.forward = 127;
				cmd.right = (int)(-side * 127);
				cmd.yaw = dyaw;
			}
		}
		if ( yawHold > 0 ) {
			if ( !heldValid || ( t % yawHold ) == 0 ) {
				float d = cmd.yaw - vhd;
				while ( d > 180.0f ) d -= 360.0f;
				while ( d < -180.0f ) d += 360.0f;
				heldOff = d;
				heldValid = 1;
			}
			cmd.yaw = vhd + heldOff;
		}
		if ( yawCap > 0.0f ) {
			float d = cmd.yaw - lastYaw;
			while ( d > 180.0f ) d -= 360.0f;
			while ( d < -180.0f ) d += 360.0f;
			if ( d > yawCap ) d = yawCap;
			if ( d < -yawCap ) d = -yawCap;
			cmd.yaw = lastYaw + d;
		}
		lastYaw = cmd.yaw;
		cmd.pitch = 0;
		{
			/* the overbounce walk-off and the headroom mirror are
			 * opt-in (PUFFLING_WALKOFF): the corridor courses' engine
			 * stays byte-stable without it */
			int obMode = hopEnv.walkoff;
			if ( obMode && !obBandsScanned ) obBandsInit( w );
			if ( simGrounded( ps ) ) {
				if ( jumpMode == HOP_JUMP_RIDE || jumpMode == HOP_JUMP_WALK ) {
					cmd.up = 0;
				} else {
					cmd.up = ( ps->pm_flags & PMF_JUMP_HELD ) ? 0 : 127;
					if ( cmd.up && jumpMode == 1 ) {
						if ( !hopHeadroomFits( w, ps ) ) cmd.up = 0;
					} else if ( cmd.up ) {
						if ( obMode ) {
							if ( aimClear < 104.0f )
								cmd.up = 0;
							if ( hopEnv.traceClear && simGrounded( ps ) )
								printf( "  clear gate at x %.0f: aimClear %.1f -> up %d\n",
									(double)(ps->origin[0]), (double)(aimClear), cmd.up );
							if ( cmd.up && obInBands( obLedgeDrop( w, ps, heading ) ) ) {
								cmd.up = 0;
								if ( hopEnv.traceWalkoff )
									printf( "  walkoff released at %.0f %.0f z %.0f, drop %.1f, spd %.0f\n",
										(double)(ps->origin[0]), (double)(ps->origin[1]), (double)(ps->origin[2]),
										(double)(obLedgeDrop( w, ps, heading )),
										(double)(sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] )) );
							}
						}
						if ( cmd.up ) {
							vec3_t n;
							if ( !hopEnv.rampJump && searchGroundPlane( w, ps, n )
								&& searchSlopeRedirect( ps, n ) > 270.0f )
								cmd.up = 0;
						}
					}
				}
				/* a state handed over mid-air is the tail of the previous
				 * hop: ride its remaining flight out first, and end the
				 * hop at the re-jump after this hop's own takeoff */
				if ( cmd.up ) jumpedHere = 1;
				if ( cmd.up && air && jumpedHere ) { *tookOff = 1; }   /* landing re-jump ends the hop */
			} else {
				air = 1;
				/* pre-press only when the landing wants the jump: on a
				 * slope whose redirect beats 270, stay released so the
				 * landing tick's clip and the first walk move do the
				 * redirect, and the grounded branch rides it up. A walk
				 * hop never presses, so it stays on foot when it steps
				 * off a lip. */
				if ( jumpMode == HOP_JUMP_WALK )
					cmd.up = 0;
				else
					cmd.up = hopAirPress( w, ps, jumpMode ) ? 127 : 0;
			}
		}
		/* the descent shot's pitch: the steering above resets it to 0,
		 * which fired the old descent mode straight ahead */
		if ( cmd.attack ) cmd.pitch = 89.0f;
		/* the takeoff shot: fired on the jump tick, behind and below,
		 * so the blast sits just behind the feet. The push is the jump's
		 * own direction plus up: a rocket jump along the route rather
		 * than the straight-up boost of a shot at the feet. One per
		 * rocket the runner carries. */
		if ( rocketOn && hopEnv.rocketMode == 2 && simGrounded( ps ) && cmd.up
			&& !p->rocketInFlight && ps->weapon == WP_ROCKET_LAUNCHER
			&& ps->ammo[WP_ROCKET_LAUNCHER] > 0 && ps->weaponstate == WEAPON_READY ) {
			cmd.attack = 1;
			cmd.pitch = hopEnv.rocketPitch;
			cmd.yaw = vhd + 180.0f;
		}
		simStep( w, p, &cmd );
		{
			/* The classifier reads the collision the move made. A wall
			 * is world geometry whose plane removed speed along its
			 * normal; a floor or ramp landing (normal.z >= 0.7) and a
			 * stair the step move resolved are legitimate, and a
			 * PMF_TIME_LAND skim is a contact the pmove undid, with
			 * zero loss. PUFFLING_CRASH=speed keeps the old pre/post
			 * heuristic; off disables the filter. A game trigger is
			 * never a contact: it sets the velocity after the move. */
			if ( simCrashMode == SIM_CRASH_NORMAL ) {
				if ( simStepContact.hit && simStepContact.cls == SIM_CONTACT_WALL ) {
					lastCrash = 1;
					lastSlamCount++;
					lastSlamLoss += simStepContact.loss;
				}
			} else if ( simCrashMode == SIM_CRASH_SPEED && p->steps != p->trigSteps ) {
				float post = sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] );
				if ( pre - post > 300.0f && post < pre * 0.5f ) {
					lastCrash = 1;
					lastSlamCount++;
					lastSlamLoss += pre - post;
				}
			}
		}
		if ( out ) planPushW( out, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, 0, cmd.attack, cmd.weapon );
		if ( hopEnv.traceHops && ( ( t & 7 ) == 0 || hopEnv.traceHops == 2 ) )
			printf( "    t%03d x %.0f y %.0f z %.0f spd %.0f vz %.0f up %d grounded %d head %.0f pm %d%s\n",
				t, (double)(ps->origin[0]), (double)(ps->origin[1]), (double)(ps->origin[2]),
				(double)(sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] )),
				(double)(ps->velocity[2]), cmd.up, simGrounded( ps ), (double)(heading),
				( ps->pm_flags & PMF_TIME_LAND ) ? ps->pm_time : 0,
				skimHere ? " SKIM" : "" );
		if ( p->dead || p->finished ) return t + 1;
		if ( *tookOff ) return t + 1;
	}
	return tickCap;
}

int hopGraphRollSide( const simWorld *w, const refPoint *refs, const float *arc,
	int refCount, float look, simPlayer *p, float offset, int sideForce,
	int tickCap, plan *out, int *tookOff ) {
	return hopGraphRollMode( w, refs, arc, refCount, look, p, offset, sideForce,
		0, tickCap, out, tookOff );
}

/* the analytic-side hop, the original interface */
int hopGraphRoll( const simWorld *w, const refPoint *refs, const float *arc,
	int refCount, float look, simPlayer *p, float offset,
	int tickCap, plan *out, int *tookOff ) {
	return hopGraphRollSide( w, refs, arc, refCount, look, p, offset, 0,
		tickCap, out, tookOff );
}

static long long hopKey( const simPlayer *p, const refPoint *refs,
	const float *arc, int refCount ) {
	float cross;
	float s = stitchProject( refs, arc, refCount, &( int ){ 0 }, p->ps.origin, &cross );
	float spd = sqrtf( p->ps.velocity[0] * p->ps.velocity[0] + p->ps.velocity[1] * p->ps.velocity[1] );
	float hd = (float)((double)(atan2f( p->ps.velocity[1], p->ps.velocity[0] ) * 180.0f) / M_PI);
	long long key = 0;
	if ( hd < 0 ) hd += 360;
	key += ( long long )( s / 64.0f );
	key <<= 11;
	key += ( long long )( cross / 128.0f );
	key <<= 9;
	key += ( long long )( spd / 64.0f );
	key <<= 5;
	key += ( long long )( hd / 22.5f );
	key <<= 1;
	key += simGrounded( &p->ps ) ? 1 : 0;
	key <<= 1;
	key += simJumpActive( &p->ps ) ? 1 : 0;
	key <<= 3;
	key += ( p->waterlevel & 3 );
	key <<= 1;
	key += ( p->ps.pm_flags & PMF_TIME_WATERJUMP ) ? 1 : 0;
	return key;
}

/* per bucket: latest start crossing wins, then speed */
static int hopBetter( const hopState *a, const hopState *b ) {
	if ( a->state.started != b->state.started ) return a->state.started > b->state.started;
	if ( a->state.startStep != b->state.startStep ) return a->state.startStep > b->state.startStep;
	{
		float sa = sqrtf( a->state.ps.velocity[0] * a->state.ps.velocity[0] + a->state.ps.velocity[1] * a->state.ps.velocity[1] );
		float sb = sqrtf( b->state.ps.velocity[0] * b->state.ps.velocity[0] + b->state.ps.velocity[1] * b->state.ps.velocity[1] );
		return sa > sb;
	}
}

typedef struct { float score; int idx; } hopRank;

int searchHops( const simWorld *w, const char *refPath, int layerCap,
	float look, int headings, plan *out ) {
	refPoint *refs;
	float *arc;
	int refCount;
	hopState *cur, *kid;
	long long *curKeys, *kidKeys;
	int *kidHash;
	int curCount;
	simPlayer root;
	int bestRun = -1, bestLayer = -1, bestIdx = -1;
	int *parentMap[HOP_LAYERS];    /* per layer: kept index -> parent index */
	int *actionMap[HOP_LAYERS];    /* per layer: kept index -> action id */
	int layer;
	int headingStep;

	if ( headings < 3 ) headings = 7;
	headingStep = 60 / ( headings - 1 );
	if ( layerCap <= 0 || layerCap > HOP_MAX_STATES ) layerCap = 256;
	if ( look <= 0 ) look = 420.0f;
	__builtin_assume( headings >= 3 );
	__builtin_assume( layerCap >= 1 && layerCap <= HOP_MAX_STATES );

	refCount = stitchLoadLine( refPath, w, &refs );
	if ( refCount <= 0 ) {
		fprintf( stderr, "puffling: cannot load ruler %s\n", refPath );
		return -1;
	}
	/* the check above and the checked allocators make refs/arc valid and
	 * refCount a positive index for every projection below. */
	__builtin_assume( refCount > 0 );
	__builtin_assume( refs != NULL );
	arc = stitchBuildArc( refs, refCount );
	__builtin_assume( arc != NULL );

	cur = malloc( HOP_MAX_STATES * sizeof( hopState ) );
	kid = malloc( ( size_t )HOP_MAX_STATES * 8 * sizeof( hopState ) );
	curKeys = malloc( HOP_MAX_STATES * sizeof( long long ) );
	kidKeys = malloc( ( size_t )HOP_MAX_STATES * 8 * sizeof( long long ) );
	kidHash = malloc( HOP_TABLE * sizeof( int ) );
	if ( !cur || !kid || !curKeys || !kidKeys || !kidHash ) {
		fprintf( stderr, "puffling: out of memory for hop search\n" );
		exit( 1 );
	}

	simInitPlayer( w, &root );
	/* PUFFLING_SPAWN="x y z yaw": start the search from an explicit
	 * state instead of the map spawn, for demos and experiments */
	{
		const char *sp = getenv( "PUFFLING_SPAWN" );
		if ( sp ) {
			float sx, sy, sz, syaw = 180.0f;
			sscanf( sp, "%f %f %f %f", &sx, &sy, &sz, &syaw );
			simInitPlayerAt( w, &root, ( float[3] ) { sx, sy, sz }, syaw );
			printf( "hop search: spawn override %.0f %.0f %.0f yaw %.0f\n", (double)(sx), (double)(sy), (double)(sz), (double)(syaw) );
		}
	}
	curCount = 1;
	cur[0].state = root;
	cur[0].parent = -1;
	cur[0].action = -1;
	cur[0].rows = 0;
	curKeys[0] = hopKey( &root, refs, arc, refCount );

	for ( layer = 0; layer + 1 < HOP_LAYERS && curCount > 0; layer++ ) {
		int kidCount = 0, i, h, j;
		for ( i = 0; i < HOP_TABLE; i++ ) kidHash[i] = -1;

		for ( i = 0; i < curCount; i++ ) {
			hopState s = cur[i];
			if ( s.state.finished ) {
				int run = ( s.state.finishStep - s.state.startStep ) * 8;
				if ( bestRun < 0 || run < bestRun ) {
					bestRun = run;
					bestLayer = layer;
					bestIdx = i;
				}
				continue;
			}
			if ( s.state.dead ) continue;
			for ( h = 0; h < headings; h++ ) {
				float offset = ( float )( ( h - headings / 2 ) * headingStep );
				hopState cand = s;
				int tookOff = 0;
				int used = hopGraphRoll( w, refs, arc, refCount, look, &cand.state, offset, HOP_TICK_CAP, NULL, &tookOff );
				cand.parent = i;
				cand.action = h;
				cand.rows = s.rows + used;
				if ( cand.state.dead ) continue;
				{
					long long key = hopKey( &cand.state, refs, arc, refCount );
					int slot = ( int )( ( unsigned long long )key % HOP_TABLE );
					int existing = -1;
					while ( kidHash[slot] >= 0 ) {
						if ( kidKeys[kidHash[slot]] == key ) { existing = kidHash[slot]; break; }
						slot = ( slot + 1 ) % HOP_TABLE;
					}
					if ( existing >= 0 ) {
						if ( hopBetter( &cand, &kid[existing] ) ) kid[existing] = cand;
					} else if ( kidCount < HOP_MAX_STATES * 8 ) {
						kid[kidCount] = cand;
						kidKeys[kidCount] = key;
						kidHash[slot] = kidCount;
						kidCount++;
					}
				}
			}
		}

		/* prune by arc and speed; the kept set's (parent, action) maps
		 * are what the chain reconstruction walks */
		{
			hopRank *rank = malloc( ( size_t )( kidCount > 0 ? kidCount : 1 ) * sizeof( hopRank ) );
			int keep = kidCount < layerCap ? kidCount : layerCap, kept = 0;
			parentMap[layer + 1] = malloc( ( size_t )( keep > 0 ? keep : 1 ) * sizeof( int ) );
			actionMap[layer + 1] = malloc( ( size_t )( keep > 0 ? keep : 1 ) * sizeof( int ) );
			for ( j = 0; j < kidCount; j++ ) {
				float cross, sNow, spd;
				sNow = stitchProject( refs, arc, refCount, &( int ){ 0 }, kid[j].state.ps.origin, &cross );
				spd = sqrtf( kid[j].state.ps.velocity[0] * kid[j].state.ps.velocity[0]
					+ kid[j].state.ps.velocity[1] * kid[j].state.ps.velocity[1] );
				rank[j].score = sNow + 0.25f * spd;
				rank[j].idx = j;
			}
			/* selection sort over the top `keep` slots: kidCount is at
			 * most a few thousand, and this keeps the code flat */
			for ( j = 0; j < keep; j++ ) {
				int best = j, b;
				for ( b = j + 1; b < kidCount; b++ )
					if ( rank[b].score > rank[best].score ) best = b;
				{
					hopRank tmp = rank[j]; rank[j] = rank[best]; rank[best] = tmp;
				}
			}
			for ( j = 0; j < keep; j++ ) {
				int src = rank[j].idx;
				kid[kept] = kid[src];
				kidKeys[kept] = kidKeys[src];
				parentMap[layer + 1][kept] = kid[src].parent;
				actionMap[layer + 1][kept] = kid[src].action;
				kept++;
			}
			free( rank );
			memcpy( cur, kid, ( size_t )kept * sizeof( hopState ) );
			memcpy( curKeys, kidKeys, ( size_t )kept * sizeof( long long ) );
			curCount = kept;
		}
		if ( layer % 8 == 0 ) {
			float cross;
			float sTop = stitchProject( refs, arc, refCount, &( int ){ 0 }, cur[0].state.ps.origin, &cross );
			printf( "  hop layer %d: %d states, arc %.0f/%.0f, best %d\n",
				layer, curCount, (double)(sTop), (double)(arc[refCount-1]), bestRun );
		}
	}

	if ( bestRun < 0 ) {
		printf( "hop search: no finish\n" );
		free( refs ); free( arc );
		free( cur ); free( kid ); free( curKeys ); free( kidKeys ); free( kidHash );
		return -1;
	}
	printf( "hop search: best run %d ms\n", bestRun );

	/* reconstruct: walk the winning state's (parent, action) chain back
	 * to the root, then replay forward — each hop re-derives its aim
	 * from the replayed state, which reproduces the search's trajectory
	 * exactly because the hop control is closed form */
	{
		int chainAction[256], depth = 0;
		int L = bestLayer, idx = bestIdx;
		simPlayer p = root;
		int d;
		while ( L >= 1 && depth < 256 ) {
			chainAction[depth++] = actionMap[L][idx];
			idx = parentMap[L][idx];
			L--;
		}
		for ( d = depth - 1; d >= 0; d-- ) {
			float offset;
			int tookOff = 0;
			if ( chainAction[d] < 0 ) break;
			offset = ( float )( ( chainAction[d] - headings / 2 ) * headingStep );
			hopGraphRoll( w, refs, arc, refCount, look, &p, offset, HOP_TICK_CAP, out, &tookOff );
		}
		printf( "hop replay: finished %d, run %d ms, %d rows\n",
			p.finished, simRunTimeMs( &p ), out->count );
	}

	free( refs ); free( arc );
	free( cur ); free( kid ); free( curKeys ); free( kidKeys ); free( kidHash );
	return bestRun;
}
