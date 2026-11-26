/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "cpmact.h"
#include <math.h>

/* The pmove quantizes the command yaw to a 16-bit angle and adds the
 * player's delta_angles before building the view vectors. The analytic
 * laws work in float degrees and must use the same view the pmove will. */
static float cpmActViewYaw( const playerState_t *ps, float yaw ) {
	int s = ANGLE2SHORT( yaw );
	return (float)(SHORT2ANGLE( ( s + ps->delta_angles[YAW] ) & 65535 ));
}

float cpmActStrafePush( int stepMs ) {
	return CPM_ACT_STRAFE_ACCEL * CPM_ACT_WISHSPEED * ( ( float ) stepMs / 1000.0f );
}

float cpmActStrafeClamp( int stepMs ) {
	return CPM_ACT_WISHSPEED - cpmActStrafePush( stepMs );
}

float cpmActStrafeYaw( const playerState_t *ps, int side, float fallbackYaw ) {
	float vx = ps->velocity[0], vy = ps->velocity[1];
	float spd = sqrtf( vx * vx + vy * vy );
	float clampUps = cpmActStrafeClamp( simStepMs );
	float c, eps;
	float heading;
	if ( spd < 1.0f ) return fallbackYaw - (float)(side) * 90.0f;
	heading = atan2f( vy, vx ) * 180.0f / ( float ) M_PI;
	/* The push is min(a, wishspeed - v.wishdir): full while the
	 * projection stays under wishspeed - a (13.2 ups at 8 ms), and the
	 * new speed at that boundary is the largest the move can leave. */
	c = clampUps / spd;
	if ( c >= 1.0f ) {
		/* slower than the clamp: push straight down the velocity */
		eps = 90.0f;
	} else if ( c <= 0.0f ) {
		eps = 0.0f;
	} else {
		eps = asinf( c ) * 180.0f / ( float ) M_PI;
	}
	return heading - (float)(side) * eps;
}

float cpmActStrafeYawToward( int side, const float dv[2], float fallbackYaw ) {
	float l = sqrtf( dv[0] * dv[0] + dv[1] * dv[1] );
	if ( l < 1e-3f ) return fallbackYaw - (float)(side) * 90.0f;
	/* wishdir is the view rotated by side*90, so put wishdir on dv */
	return atan2f( dv[1], dv[0] ) * 180.0f / ( float ) M_PI - (float)(side) * 90.0f;
}

float cpmActStrafeProjection( const playerState_t *ps, int side, float yaw ) {
	float view = cpmActViewYaw( ps, yaw ) * ( float ) M_PI / 180.0f;
	float wx = (float)(-side) * sinf( view );
	float wy = (float)(side) * cosf( view );
	return ps->velocity[0] * wx + ps->velocity[1] * wy;
}

void cpmActStrafeVelocity( const playerState_t *ps, int side, float yaw,
	float *vx, float *vy ) {
	float view = cpmActViewYaw( ps, yaw ) * ( float ) M_PI / 180.0f;
	/* rightmove = -side*127; right = (sin view, -cos view) */
	float wx = (float)(-side) * sinf( view );
	float wy = (float)(side) * cosf( view );
	float wishspeed = CPM_ACT_WISHSPEED;
	float current = ps->velocity[0] * wx + ps->velocity[1] * wy;
	float add, a;
	*vx = ps->velocity[0];
	*vy = ps->velocity[1];
	add = wishspeed - current;
	if ( add <= 0.0f ) return;
	/* QVM PM_AirMove: the strafe branch sets accel 70 after the air-stop
	 * check, so the push never falls to 2.5 */
	a = cpmActStrafePush( simStepMs );
	if ( a > add ) a = add;
	*vx += a * wx;
	*vy += a * wy;
}

float cpmActWishSpeed( const playerState_t *ps, int upKey ) {
	float up = upKey ? 127.0f : 0.0f;
	float total = sqrtf( 2.0f * 127.0f * 127.0f + up * up );
	return ( float ) ps->speed * sqrtf( 2.0f ) * 127.0f / total;
}

float cpmActDiagonalYaw( const playerState_t *ps, int side, int upKey,
	float fallbackYaw ) {
	float vx = ps->velocity[0], vy = ps->velocity[1];
	float spd = sqrtf( vx * vx + vy * vy );
	float wishspeed = cpmActWishSpeed( ps, upKey );
	float a = CPM_ACT_AIR_ACCEL * wishspeed * ( ( float ) simStepMs / 1000.0f );
	float c, delta;
	if ( spd < 1.0f ) return fallbackYaw - (float)(side) * 45.0f;
	c = ( wishspeed - a ) / spd;
	if ( c > 1.0f ) c = 1.0f;
	if ( c < -1.0f ) c = -1.0f;
	delta = acosf( c ) * 180.0f / ( float ) M_PI;
	/* W+strafe puts wishdir 45 degrees off the view */
	return atan2f( vy, vx ) * 180.0f / ( float ) M_PI + (float)(side) * ( delta - 45.0f );
}

void cpmActDiagonalVelocity( const playerState_t *ps, int side, int upKey,
	float yaw, float *vx, float *vy ) {
	float view = cpmActViewYaw( ps, yaw ) * ( float ) M_PI / 180.0f;
	float fm = 127.0f, rm = (float)(-side) * 127.0f, up = upKey ? 127.0f : 0.0f;
	float total = sqrtf( fm * fm + rm * rm + up * up );
	float maxv = fabsf( fm ) > fabsf( rm ) ? fabsf( fm ) : fabsf( rm );
	float scale, wishspeed;
	float wx, wy, wl, current, add, a;
	/* PM_CmdScale then the 2D wishvel */
	scale = ( float ) ps->speed * maxv / ( 127.0f * total );
	wx = cosf( view ) * fm + sinf( view ) * rm;
	wy = sinf( view ) * fm - cosf( view ) * rm;
	wl = sqrtf( wx * wx + wy * wy );
	if ( wl < 1e-6f ) { *vx = ps->velocity[0]; *vy = ps->velocity[1]; return; }
	wx /= wl;
	wy /= wl;
	wishspeed = wl * scale;
	current = ps->velocity[0] * wx + ps->velocity[1] * wy;
	*vx = ps->velocity[0];
	*vy = ps->velocity[1];
	add = wishspeed - current;
	if ( add <= 0.0f ) return;
	a = ( current < 0.0f ? CPM_ACT_AIRSTOP_ACCEL : CPM_ACT_AIR_ACCEL )
		* ( ( float ) simStepMs / 1000.0f ) * wishspeed;
	if ( a > add ) a = add;
	*vx += a * wx;
	*vy += a * wy;
}

float cpmActAirControlYaw( const playerState_t *ps, float targetHeading,
	float *turnOut ) {
	float vx = ps->velocity[0], vy = ps->velocity[1];
	float spd = sqrtf( vx * vx + vy * vy );
	float view = cpmActViewYaw( ps, targetHeading );
	float wx = cosf( view * ( float ) M_PI / 180.0f );
	float wy = sinf( view * ( float ) M_PI / 180.0f );
	float heading = spd > 1.0f ? atan2f( vy, vx ) : view * ( float ) M_PI / 180.0f;
	float dot, k, along, add, newHeading;
	if ( turnOut ) *turnOut = 0.0f;
	if ( spd < 1.0f ) {
		if ( turnOut ) *turnOut = targetHeading;
		return targetHeading;
	}
	/* PM_Accelerate runs first with accel 1 and wishspeed ps.speed. */
	along = vx * wx + vy * wy;
	add = (float)(ps->speed) - along;
	if ( add > 0.0f ) {
		float a = CPM_ACT_AIR_ACCEL * ( ( float ) simStepMs / 1000.0f ) * (float)(ps->speed);
		if ( a > add ) a = add;
		vx += a * wx;
		vy += a * wy;
	}
	/* CPM_PM_Aircontrol: k = 32 * 150 * dot^2 * dt, only for dot > 0. */
	spd = sqrtf( vx * vx + vy * vy );
	dot = ( vx * wx + vy * wy ) / spd;
	k = 32.0f * CPM_ACT_AIRCONTROL * dot * dot * ( ( float ) simStepMs / 1000.0f );
	if ( dot > 0.0f ) {
		float nx = vx * spd + wx * k;
		float ny = vy * spd + wy * k;
		float nl = sqrtf( nx * nx + ny * ny );
		if ( nl > 1e-6f ) { vx = nx / nl; vy = ny / nl; }
	}
	newHeading = atan2f( vy, vx ) * 180.0f / ( float ) M_PI;
	if ( turnOut ) {
		float d = newHeading - heading * 180.0f / ( float ) M_PI;
		while ( d > 180.0f ) d -= 360.0f;
		while ( d < -180.0f ) d += 360.0f;
		*turnOut = d;
	}
	return targetHeading;
}
