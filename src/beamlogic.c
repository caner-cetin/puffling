/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "beamlogic.h"
#include "cpmact.h"

#include <math.h>
#include <stdint.h>

static float beamSpeedXY( const playerState_t *ps ) {
	return sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] );
}

static float beamHeading( const playerState_t *ps, float fallback ) {
	if ( beamSpeedXY( ps ) < 1.0f ) return fallback;
	return ( float )( ( double )( atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f ) / M_PI );
}

/* PM_ClipVelocity with the walk move's overclip, then the renormalize
 * PM_WalkMove does to keep slope rides speed-neutral */
float searchSlopeRedirect( const playerState_t *ps, const vec3_t normal ) {
	vec3_t out;
	float len, dot = DotProduct( ps->velocity, normal ) * 1.001f;
	int i;
	for ( i = 0; i < 3; i++ )
		out[i] = ps->velocity[i] - dot * normal[i];
	len = sqrtf( out[0] * out[0] + out[1] * out[1] + out[2] * out[2] );
	if ( len < 1.0f ) return 0.0f;
	return VectorLength( ps->velocity ) * out[2] / len;
}

/* The per-tick analytic strafe yaw. CPM's accelerating pattern is the
 * pure side strafe: 30 ups of wishspeed at 70 accel, so 16.8 ups per 8 ms
 * and a 13.2 ups clamp. */
float searchAnalyticYaw( const playerState_t *ps, int side, float fallbackYaw ) {
	return cpmActStrafeYaw( ps, side, fallbackYaw );
}

void searchAirKeys( int side, int *forward, int *right ) {
	/* the side-only branch is the one with 70 accel and 30 wishspeed */
	*forward = 0;
	*right = -side * 127;
}

/* gates reward any crossing, in any order: a line that legitimately cuts
 * corners lands inside a later gate circle and the index jumps past the
 * ones it skipped, instead of freezing the score */
int searchAdvanceGates( const beamCfg *cfg, int gateIdx, const playerState_t *ps ) {
	int k, best = gateIdx;
	const float *origin = ps->origin;
	if ( cfg->groundedGates && !simGrounded( ps ) ) return gateIdx;
	/* a windup loop's gates are a lap: skipping one skips the lap */
	if ( cfg->loopGates ) {
		if ( gateIdx < cfg->gateCount ) {
			float dx = cfg->gates[gateIdx][0] - origin[0];
			float dy = cfg->gates[gateIdx][1] - origin[1];
			if ( dx * dx + dy * dy < SEARCH_GATE_RADIUS * SEARCH_GATE_RADIUS ) return gateIdx + 1;
		}
		return gateIdx;
	}
	for ( k = gateIdx; k < cfg->gateCount; k++ ) {
		float dx = cfg->gates[k][0] - origin[0];
		float dy = cfg->gates[k][1] - origin[1];
		if ( dx * dx + dy * dy < SEARCH_GATE_RADIUS * SEARCH_GATE_RADIUS ) best = k + 1;
	}
	return best;
}

long long searchBucketKey( const simPlayer *state, int gateIdx, const beamCfg *cfg ) {
	const playerState_t *p = &state->ps;
	float hd = beamHeading( p, 0 );
	long long key = 0;
	if ( hd < 0 ) hd += 360;
	if ( cfg->gateCount > 0 ) {
		float dx = cfg->gates[gateIdx < cfg->gateCount ? gateIdx : cfg->gateCount - 1][0] - p->origin[0];
		float dy = cfg->gates[gateIdx < cfg->gateCount ? gateIdx : cfg->gateCount - 1][1] - p->origin[1];
		key += gateIdx;
		key <<= 13;
		/* cross-track offset from the next gate keeps several lines alive */
		key += ( long long )( sqrtf( dx * dx + dy * dy ) / 64.0f );
		key <<= 8;
		key += ( long long )( beamSpeedXY( p ) / 32.0f );
		key <<= 2;
		key += simGrounded( p ) ? 1 : 0;
		return key;
	}
	key += ( long long )( ( p->origin[0] * cfg->dir[0] + p->origin[1] * cfg->dir[1] ) / 48.0f );
	key <<= 12;
	key += ( long long )( beamSpeedXY( p ) / 32.0f );
	key <<= 6;
	key += ( long long )( hd / 22.5f );
	key <<= 2;
	key += simGrounded( p ) ? 1 : 0;
	return key;
}

float searchGateDistance( const simPlayer *state, int gateIdx, const beamCfg *cfg ) {
	const float *g = cfg->gates[gateIdx < cfg->gateCount ? gateIdx : cfg->gateCount - 1];
	float dx = g[0] - state->ps.origin[0];
	float dy = g[1] - state->ps.origin[1];
	return sqrtf( dx * dx + dy * dy );
}

float searchNodeScore( const simPlayer *state, int gateIdx, qboolean finished,
	const beamCfg *cfg ) {
	const playerState_t *p = &state->ps;
	/* -1e9 becomes INT_MIN in the int score, and cmpNode's subtraction
	 * overflows against any score >= 0, sorting the dead first. The loop
	 * windup keeps its dead at -1e8 (-1.6e9, still culled) so its sort
	 * holds; the default keeps -1e9 so older searches stay byte-identical */
	if ( state->dead ) return cfg->loopGates ? -1.0e8f : -1e9f;
	if ( finished ) return 1.0e8f - ( float )( state->finishStep ) * 8.0f;
	if ( cfg->loopGates ) {
		/* the record's bull-highway windup laps the spawn room before it
		 * crosses: a greedy beam never starts a lap, so the gates force
		 * it, and the line only counts after the last one. -1e8 scores
		 * below the beam's cull (int score <= -1e9 after the 16x) */
		if ( gateIdx < cfg->gateCount ) {
			if ( state->started ) return -1.0e8f;
			return ( float )( gateIdx ) * 10000.0f - searchGateDistance( state, gateIdx, cfg ) + 0.5f * beamSpeedXY( p );
		}
		/* the crossing's vz picks the phase of the hop chain after the
		 * line (where the next landings fall): one windup per vz band
		 * hands the lattice one root per phase */
		if ( state->started ) {
			float vz = simGrounded( p ) ? 0.0f : p->velocity[2];
			if ( vz <= cfg->loopCrossVzLo || vz > cfg->loopCrossVzHi ) return -1.0e8f;
		}
		{
			float ax = cfg->crossAim[0] - p->origin[0], ay = cfg->crossAim[1] - p->origin[1];
			float al = sqrtf( ax * ax + ay * ay );
			return 5.0e5f + ( al > 1.0f ? 4.0f * ( p->velocity[0] * ax + p->velocity[1] * ay ) / al : 0.0f );
		}
	}
	if ( cfg->crossHandover && cfg->hasCrossAim ) {
		/* before the line, rank by what the crossing will be scored on:
		 * the velocity toward the corner. Gate distance would reward
		 * a beeline over a windup */
		float ax = cfg->crossAim[0] - p->origin[0], ay = cfg->crossAim[1] - p->origin[1];
		float al = sqrtf( ax * ax + ay * ay );
		return al > 1.0f ? 4.0f * ( p->velocity[0] * ax + p->velocity[1] * ay ) / al : 0.0f;
	}
	/* crossing the timer line while already facing down the course is
	 * worth real points: it lets a windup beam prefer the line-dodge
	 * start (bypass the trigger off-axis, wind up, cross eastbound
	 * already on course) over the plain westbound crossing that needs
	 * a U-turn after the timer. A wrong-way touch, in the other hand,
	 * starts the clock on a state the course must turn around: the
	 * dodge beam punishes it, or the first touch in any direction
	 * crowns itself and the dodge never gets built */
	if ( state->started && cfg->gateCount > 0 && !cfg->groundedGates ) {
		float along = p->velocity[0] * cfg->dir[0] + p->velocity[1] * cfg->dir[1];
		/* a dodge only pays when it crosses FAST: the timer is
		 * already running at the touch, so a slow touch starts the
		 * clock on a state the course must accelerate anyway (the
		 * marathon's beam crowned a 118 ups touch and its free-run
		 * handover was 68 degrees off the aim, beyond what the
		 * closed form can bend) */
		if ( along > 0.0f && beamSpeedXY( p ) > 380.0f )
			return ( float )( gateIdx ) * 10000.0f + 5000.0f
				- searchGateDistance( state, gateIdx, cfg ) + 0.5f * beamSpeedXY( p );
		if ( cfg->dodgeLine )
			return -5000.0f - searchGateDistance( state, gateIdx, cfg ) + 0.5f * beamSpeedXY( p );
	}
	if ( cfg->gateCount > 0 ) {
		/* past the last gate: pure speed (the pre-start chase wants to
		 * cross the line as fast as physics allows, not to park on it) */
		if ( cfg->speedPastGates && gateIdx >= cfg->gateCount )
			return 1.0e5f + 16.0f * beamSpeedXY( p );
		/* approaching a gate: approach first, speed second. The speed
		 * term must not dominate the distance (a fast orbit outscored
		 * an honest line that slows down for the gate) but it must
		 * exist, or the beam strolls to the gate and hands over a
		 * walking state. Half a point of speed per unit of detour:
		 * arriving fast beats walking in, detours beyond ~450 units
		 * never pay */
		if ( gateIdx < cfg->gateCount )
			return ( float )( gateIdx ) * 10000.0f - searchGateDistance( state, gateIdx, cfg ) + 0.5f * beamSpeedXY( p );
		return ( float )( gateIdx ) * 10000.0f - searchGateDistance( state, gateIdx, cfg ) + 4.0f * beamSpeedXY( p );
	}
	return p->origin[0] * cfg->dir[0] + p->origin[1] * cfg->dir[1] + 0.25f * beamSpeedXY( p );
}

/* the horizontal speed one air move at this view yaw leaves, rounded the
 * way pmove ends. pattern picks the CPM air move: the pure side strafe
 * (30/70) or the diagonal (accel 1 at ps.speed, haste aware). */
static double snapSpeedAt( const playerState_t *ps, int side, float yaw, int pattern ) {
	double vx, vy;
	if ( pattern == SEARCH_PATTERN_CPM_DIAG ) {
		float fvx, fvy;
		cpmActDiagonalVelocity( ps, side, 0, yaw, &fvx, &fvy );
		vx = ( double )( fvx );
		vy = ( double )( fvy );
	} else {
		/* the pure side strafe: wishspeed 30 at 70 accel, and the
		 * strafe branch overrides the air-stop accel, so the push is
		 * 16.8 ups whatever the projection's sign */
		float fvx, fvy;
		cpmActStrafeVelocity( ps, side, yaw, &fvx, &fvy );
		vx = ( double )( fvx );
		vy = ( double )( fvy );
	}
	{
		/* a near tie rounds by its last bits, which the engine may not
		 * share: never pick one */
		double fx = fabs( vx - trunc( vx ) ), fy = fabs( vy - trunc( vy ) );
		if ( fabs( fx - 0.5 ) < ( double )( simSnapMargin ) || fabs( fy - 0.5 ) < ( double )( simSnapMargin ) )
			return -1.0;
	}
	/* trap_SnapVector's float floor/ceil is what the CPM pmove uses */
	vx = ( float ) vx < 0.0f ? ceil( vx - 0.5 ) : floor( vx + 0.5 );
	vy = ( float ) vy < 0.0f ? ceil( vy - 0.5 ) : floor( vy + 0.5 );
	return sqrt( vx * vx + vy * vy );
}

float searchSnapYaw( const playerState_t *ps, int side, float fallbackYaw ) {
	return searchSnapYawSpeed( ps, side, fallbackYaw, NULL );
}

float searchSnapYawPattern( const playerState_t *ps, int side, float fallbackYaw,
	int pattern, double *speedOut ) {
	float base;
	float best, d;
	double bestSpeed;
	if ( pattern == SEARCH_PATTERN_CPM_DIAG )
		base = cpmActDiagonalYaw( ps, side, 0, fallbackYaw );
	else
		base = cpmActStrafeYaw( ps, side, fallbackYaw );
	best = base;
	bestSpeed = snapSpeedAt( ps, side, base, pattern );
	/* the analytic yaw sits at the continuous optimum plus a degree; the
	 * rounding zones are about 15 degrees wide, so a coarse scan of the
	 * side's useful arc and a fine pass around the winner find the edge */
	for ( d = -20.0f; d <= 40.0f; d += 1.0f ) {
		float y = base + ( float )( side ) * d;
		double sp = snapSpeedAt( ps, side, y, pattern );
		if ( sp > bestSpeed + 1e-6 ) {
			bestSpeed = sp;
			best = y;
		}
	}
	{
		float center = best;
		for ( d = -1.0f; d <= 1.0f; d += 0.1f ) {
			float y = center + d;
			double sp = snapSpeedAt( ps, side, y, pattern );
			if ( sp > bestSpeed + 1e-6 ) {
				bestSpeed = sp;
				best = y;
			}
		}
	}
	if ( speedOut ) *speedOut = bestSpeed;
	{
		/* the engine truncates yaw to a 16-bit angle, and the winner can
		 * sit on a step boundary: hand back the step's center so a plan
		 * written with four decimals reads back as the same step */
		int st;
		while ( best < 0.0f ) best += 360.0f;
		while ( best >= 360.0f ) best -= 360.0f;
		st = ANGLE2SHORT( best );
		return ( ( float )st + 0.5f ) * ( 360.0f / 65536.0f );
	}
}

float searchSnapYawSpeed( const playerState_t *ps, int side, float fallbackYaw, double *speedOut ) {
	return searchSnapYawPattern( ps, side, fallbackYaw, SEARCH_PATTERN_CPM_SIDE, speedOut );
}
