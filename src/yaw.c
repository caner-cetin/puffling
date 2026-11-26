/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The analytic-yaw measurement: one placed airborne state, one pmove per
 * candidate view yaw, and the speed the move leaves. It exists so the
 * planners' closed-form yaw laws are checked against the pmove they model
 * instead of against each other.
 *
 *   puffling yaw <bsp> --from x y z vx vy vz yaw [--haste]
 *   puffling yaw <bsp> --speed 1000 --side 1
 *
 * The two accelerating air moves the pinned QVM has are measured apart:
 *
 *   side   pure side strafe, movementDir 2/6, wishspeed 30, accel 70.
 *   diag   W+strafe, accel pm_airaccelerate = 1, wishspeed ps.speed
 *          (320, or 416 with haste), 45 degrees off the view.
 */
#include "sim.h"

int yawMain( const simWorld *w, int argc, char **argv );
#include "cpmact.h"
#include "search.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static float yawTestHeading( const playerState_t *ps, float fallback ) {
	float spd = sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] );
	if ( spd < 1.0f ) return fallback;
	return atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f / ( float ) M_PI;
}

static float yawTestMove( const simWorld *w, const simPlayer *base, int forward,
	int right, float yaw, float *headingOut ) {
	simPlayer p = *base;
	simCmd cmd;
	memset( &cmd, 0, sizeof( cmd ) );
	cmd.forward = forward;
	cmd.right = right;
	cmd.yaw = yaw;
	cmd.pitch = 0;
	simStep( w, &p, &cmd );
	if ( headingOut )
		*headingOut = yawTestHeading( &p.ps, yaw );
	return sqrtf( p.ps.velocity[0] * p.ps.velocity[0] + p.ps.velocity[1] * p.ps.velocity[1] );
}

/* the fastest view yaw over the whole 16-bit angle circle */
static float yawTestScan( const simWorld *w, const simPlayer *base, int forward,
	int right, float *speedOut, float *headingOut ) {
	int best = 0;
	float bestSpeed = -1.0f, bestHeading = 0.0f;
	int a;
	for ( a = 0; a < 65536; a++ ) {
		float yaw = ( ( float ) a + 0.5f ) * ( 360.0f / 65536.0f );
		float hd, sp = yawTestMove( w, base, forward, right, yaw, &hd );
		if ( sp > bestSpeed + 1e-5f ) {
			bestSpeed = sp;
			bestHeading = hd;
			best = a;
		}
	}
	*speedOut = bestSpeed;
	if ( headingOut ) *headingOut = bestHeading;
	return ( ( float ) best + 0.5f ) * ( 360.0f / 65536.0f );
}

static float yawTestDegDelta( float a, float b ) {
	float d = a - b;
	while ( d > 180.0f ) d -= 360.0f;
	while ( d < -180.0f ) d += 360.0f;
	return d;
}

int yawMain( const simWorld *w, int argc, char **argv ) {
	simPlayer base;
	vec3_t origin;
	float velocity[3] = { 500.0f, 0.0f, 0.0f };
	float yaw = 0.0f, speed = 500.0f;
	int side = 1, fromSet = 0, i, haste = 0;
	float heading, speedNow, law, measureYaw, measureSpeed, measureHeading;

	VectorCopy( w->spawnOrigin, origin );
	origin[2] += 128.0f;
	for ( i = 3; i < argc; i++ ) {
		if ( !strcmp( argv[i], "--from" ) && i + 7 < argc ) {
			fromSet = 1;
			origin[0] = (float)(atof( argv[++i] ));
			origin[1] = (float)(atof( argv[++i] ));
			origin[2] = (float)(atof( argv[++i] ));
			velocity[0] = (float)(atof( argv[++i] ));
			velocity[1] = (float)(atof( argv[++i] ));
			velocity[2] = (float)(atof( argv[++i] ));
			yaw = (float)(atof( argv[++i] ));
		} else if ( !strcmp( argv[i], "--speed" ) && i + 1 < argc ) {
			speed = (float)(atof( argv[++i] ));
		} else if ( !strcmp( argv[i], "--side" ) && i + 1 < argc ) {
			side = atoi( argv[++i] ) < 0 ? -1 : 1;
		} else if ( !strcmp( argv[i], "--haste" ) ) {
			haste = 1;
		} else if ( !strcmp( argv[i], "--gravity" ) && i + 1 < argc ) {
			i++;
		}
	}
	if ( !fromSet ) {
		VectorSet( velocity, speed, 0.0f, 0.0f );
	}
	simPlacePlayer( w, &base, origin, yaw );
	VectorCopy( velocity, base.ps.velocity );
	if ( haste ) {
		base.hasHaste = qtrue;
		base.ps.speed = 416;
	}
	/* a 60 ups rise keeps the box off any floor directly below it during
	 * the one measured move, so every candidate is a clean air move */
	base.ps.velocity[2] = 60.0f;
	base.ps.commandTime = 0;
	heading = yawTestHeading( &base.ps, yaw );
	speedNow = sqrtf( velocity[0] * velocity[0] + velocity[1] * velocity[1] );
	printf( "yaw test: physics cpm, step %d ms, %.0f ups at heading %.3f, side %d, ps.speed %d%s\n",
		simStepMs, (double)(speedNow), (double)(heading), side, base.ps.speed,
		haste ? " (haste)" : "" );

	/* the side-only acceleration */
	law = searchAnalyticYaw( &base.ps, side, heading );
	printf( "  side law %9.3f  speed %9.3f\n", (double)(law),
		(double)(yawTestMove( w, &base, 0, -side * 127, law, NULL )) );
	measureYaw = yawTestScan( w, &base, 0, -side * 127, &measureSpeed, &measureHeading );
	printf( "  side scan %8.3f  speed %9.3f  delta %+7.3f  (wishspeed 30, accel 70)\n",
		(double)(measureYaw), (double)(measureSpeed), (double)(yawTestDegDelta( law, measureYaw )) );

	/* the diagonal */
	law = cpmActDiagonalYaw( &base.ps, side, 0, heading );
	printf( "  diag law %9.3f  speed %9.3f  (wishspeed %6.1f, accel 1)\n",
		(double)(law), (double)(yawTestMove( w, &base, 127, -side * 127, law, NULL )),
		(double)(cpmActWishSpeed( &base.ps, 0 )) );
	measureYaw = yawTestScan( w, &base, 127, -side * 127, &measureSpeed, &measureHeading );
	printf( "  diag scan %8.3f  speed %9.3f  delta %+7.3f\n",
		(double)(measureYaw), (double)(measureSpeed), (double)(yawTestDegDelta( law, measureYaw )) );
	return 0;
}
