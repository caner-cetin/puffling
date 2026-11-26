/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "followcost.h"
#include "cpmact.h"
#include "search.h"

#include <math.h>

static float followDeg( float rad ) {
	return rad * 180.0f / ( float ) M_PI;
}

float followYawStep( float yaw ) {
	int s = ANGLE2SHORT( yaw ) & 0xffff;
	return ( ( float ) s + 0.5f ) * ( 360.0f / 65536.0f );
}

static void followPush( followCand *out, int *n, int cap, int f, int r, int u, float yaw ) {
	int i, s;
	if ( *n >= cap ) return;
	yaw = followYawStep( yaw );
	s = ANGLE2SHORT( yaw );
	for ( i = 0; i < *n; i++ )
		if ( out[i].forward == f && out[i].right == r && out[i].up == u
			&& ANGLE2SHORT( out[i].yaw ) == s )
			return;
	out[*n].forward = f;
	out[*n].right = r;
	out[*n].up = u;
	out[*n].yaw = yaw;
	( *n )++;
}

float followWishYaw( float heading, int forward, int right ) {
	return heading - followDeg( atan2f( -( float ) right, ( float ) forward ) );
}

int followCandidates( const simPlayer *p, const followPt *t, followCand *out, int cap ) {
	const playerState_t *ps = &p->ps;
	int grounded = simGrounded( ps );
	float vx = ps->velocity[0], vy = ps->velocity[1];
	float spd = sqrtf( vx * vx + vy * vy );
	float vhd = spd > 1.0f ? followDeg( atan2f( vy, vx ) ) : 90.0f;
	float dx = t->x - ps->origin[0], dy = t->y - ps->origin[1];
	float th = ( fabsf( dx ) + fabsf( dy ) > 0.01f ) ? followDeg( atan2f( dy, dx ) ) : vhd;
	float tvh = ( fabsf( t->vx ) + fabsf( t->vy ) > 0.5f )
		? followDeg( atan2f( t->vy, t->vx ) ) : th;
	float dv[2];
	float dvl, dvh;
	int n = 0, side, k, j;
	int ups[2], nup;

	dv[0] = t->vx - vx;
	dv[1] = t->vy - vy;
	dvl = sqrtf( dv[0] * dv[0] + dv[1] * dv[1] );
	dvh = dvl > 0.5f ? followDeg( atan2f( dv[1], dv[0] ) ) : tvh;

	/* The jump key on the ground decides the jump; in the air it only
	 * changes PM_CmdScale (the 45 degree diagonal's wish speed drops from
	 * ps.speed to 0.816 of it) and holds PMF_JUMP_HELD, which blocks the
	 * next landing's jump. So the air command never presses. On the
	 * ground the press is a candidate when the line is rising or above
	 * the runner (a bhop re-entry). Suppressing it on steep slopes was
	 * measured worse: the lower hall's re-entry press is what keeps its
	 * 350 ups launch (the slope rule left it at 813 failed ticks), so the
	 * press stays on every grounded tick the line asks for. */
	nup = 1;
	ups[0] = 0;
	if ( grounded && ( t->vz > 50.0f || t->z > ps->origin[2] + 4.0f ) ) {
		ups[1] = 127;
		nup = 2;
	}

	if ( grounded ) {
		/* on the floor the wishdir is the steering: every full-deflection
		 * pattern, pointed at the next point, plus a few degrees each way */
		static const int groundKeys[][2] = {
			{ 127, 0 }, { 127, -127 }, { 127, 127 }, { 0, -127 }, { 0, 127 }, { -127, 0 }
		};
		for ( k = 0; k < ( int )( sizeof( groundKeys ) / sizeof( groundKeys[0] ) ); k++ ) {
			float base = followWishYaw( th, groundKeys[k][0], groundKeys[k][1] );
			for ( j = -20; j <= 20; j += 20 )
				for ( side = 0; side < nup; side++ )
					followPush( out, &n, cap, groundKeys[k][0], groundKeys[k][1], ups[side], base + ( float )( j ) );
		}
	} else {
		/* pure side strafe: the gain yaw, the exact velocity-delta
		 * direction, and the push toward the target's velocity heading;
		 * the diagonal keeps accel 1 at wishspeed ps.speed (haste
		 * included), and both have their own snapping zone */
		for ( side = -1; side <= 1; side += 2 ) {
			float gain = searchAnalyticYaw( ps, side, th );
			for ( k = 0; k < nup; k++ ) {
				float diag = cpmActDiagonalYaw( ps, side, ups[k], th );
				followPush( out, &n, cap, 0, -side * 127, ups[k], gain );
				followPush( out, &n, cap, 0, -side * 127, ups[k],
					cpmActStrafeYawToward( side, dv, th ) );
				followPush( out, &n, cap, 0, -side * 127, ups[k], tvh - ( float )( side ) * 90.0f );
				followPush( out, &n, cap, 0, -side * 127, ups[k], followWishYaw( th, 0, -side * 127 ) );
				followPush( out, &n, cap, 127, -side * 127, ups[k], diag );
				followPush( out, &n, cap, 127, -side * 127, ups[k], dvh - ( float )( side ) * 45.0f );
				followPush( out, &n, cap, 127, -side * 127, ups[k], tvh - ( float )( side ) * 45.0f );
			}
		}
		for ( k = 0; k < nup; k++ ) {
			followPush( out, &n, cap, 127, 0, ups[k], dvh );
			followPush( out, &n, cap, 127, 0, ups[k], tvh );
			followPush( out, &n, cap, 127, 0, ups[k], th );
			followPush( out, &n, cap, -127, 0, ups[k], vhd + 180.0f );
			followPush( out, &n, cap, 0, 0, ups[k], th );
		}
	}
	return n;
}

float followClampPenalty( const followSegment *cfg, const playerState_t *ps, const followCand *c ) {
	float proj, margin, spd;
	int side;
	if ( c->forward != 0 || c->right == 0 ) return 0.0f;
	/* Above about 600 ups the snap dominates the vector and the clamp
	 * boundary's two-ups flip is a tenth of a percent; below it the flip
	 * is the move (the return's 4016). Only price the low-speed case, so
	 * the lower hall's 1400-ups gain line keeps the exact optimum. */
	spd = sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] );
	if ( spd > 600.0f ) return 0.0f;
	side = c->right < 0 ? 1 : -1;
	proj = cpmActStrafeProjection( ps, side, c->yaw );
	margin = ( CPM_ACT_WISHSPEED - proj ) - cpmActStrafePush( simStepMs );
	if ( margin < 0.0f ) margin = -margin;
	return margin < 2.0f ? cfg->clampPenalty : 0.0f;
}

float followCost( const followPt *t, const simPlayer *p,
	const followSegment *cfg, float *posOut, float *velOut ) {
	float ex = p->ps.origin[0] - t->x;
	float ey = p->ps.origin[1] - t->y;
	float dz = p->ps.origin[2] - t->z;
	float evx = p->ps.velocity[0] - t->vx;
	float evy = p->ps.velocity[1] - t->vy;
	float along = ex * t->dx + ey * t->dy;
	float cross = ex * t->dy - ey * t->dx;
	float velAlong = evx * t->dx + evy * t->dy;
	float velCross = evx * t->dy - evy * t->dx;
	float corr = cross;
	float dead = cfg->crossDeadzone;
	/* A sideways offset cannot be closed by matching the line's velocity:
	 * the line is tangent, so the error would stay for the rest of the
	 * corridor (measured on the prefix: 25 units at tick 745 grew to 56
	 * by tick 1050, then hit the final straight's wall and lost 700 ups).
	 * Ask for the lateral velocity that closes the offset in crossTime,
	 * so the one-step cost can see the correction. */
	if ( fabsf( corr ) <= dead ) corr = 0.0f;
	else corr -= corr > 0.0f ? dead : -dead;
	float velCrossWanted = cfg->crossTime > 0.0f ? -corr / cfg->crossTime : 0.0f;
	if ( posOut ) *posOut = sqrtf( ex * ex + ey * ey ) + fabsf( dz );
	if ( velOut ) *velOut = sqrtf( evx * evx + evy * evy );
	return cfg->crossWeight * fabsf( cross ) + cfg->alongWeight * fabsf( along )
		+ cfg->posZWeight * fabsf( dz )
		+ cfg->velCrossWeight * fabsf( velCross - velCrossWanted )
		+ cfg->velWeight * fabsf( velAlong )
		+ cfg->velZWeight * fabsf( p->ps.velocity[2] - t->vz );
}

float followEndCost( const simPlayer *p, const followPt *end ) {
	float ex = p->ps.origin[0] - end->x;
	float ey = p->ps.origin[1] - end->y;
	float ez = p->ps.origin[2] - end->z;
	float evx = p->ps.velocity[0] - end->vx;
	float evy = p->ps.velocity[1] - end->vy;
	float evz = p->ps.velocity[2] - end->vz;
	if ( p->dead ) return 1.0e18f;
	return sqrtf( ex * ex + ey * ey ) + 4.0f * fabsf( ez )
		+ 0.05f * sqrtf( evx * evx + evy * evy ) + 0.5f * fabsf( evz );
}

long long followTermKey( const simPlayer *p ) {
	float spd = sqrtf( p->ps.velocity[0] * p->ps.velocity[0] + p->ps.velocity[1] * p->ps.velocity[1] );
	float hd = atan2f( p->ps.velocity[1], p->ps.velocity[0] ) * 180.0f / ( float ) M_PI;
	long long k;
	if ( hd < 0.0f ) hd += 360.0f;
	k = ( long long )( p->ps.origin[0] / 2.0f );
	k = k * 8191 + ( long long )( p->ps.origin[1] / 2.0f );
	k = k * 1031 + ( long long )( p->ps.origin[2] / 2.0f );
	k = k * 521 + ( long long )( spd / 4.0f );
	k = k * 257 + ( long long )( hd / 3.75f );
	k = k * 3 + ( simGrounded( &p->ps ) ? 1 : 0 );
	return k;
}

int followTickFailed( const followSegment *cfg, float pos, float vel ) {
	return pos > cfg->failPos || vel > cfg->failVel;
}

int followTargetAdvance( const followPt *a, const followPt *b, const simPlayer *p,
	int stalled, float radius ) {
	float cdx0 = p->ps.origin[0] - a->x;
	float cdy0 = p->ps.origin[1] - a->y;
	float cdx1 = p->ps.origin[0] - b->x;
	float cdy1 = p->ps.origin[1] - b->y;
	float d0 = cdx0 * cdx0 + cdy0 * cdy0;
	float d1 = cdx1 * cdx1 + cdy1 * cdy1;
	float r2 = radius * radius;
	return d1 <= d0 || ( stalled && d0 <= r2 );
}
