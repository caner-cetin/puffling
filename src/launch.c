/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The launch check: the slowest speed at which a runner leaving a floor
 * lands on a target floor, flown with the linked pmove at simStepMs.
 *
 *   puffling launch <bsp> --from x y z --yaw Y --to x y z [--radius R]
 *                      [--min V] [--max V] [--step V] [--spread D] [--yaw-step D]
 *                      [--jump-ticks N] [--out plan.tas]
 *   puffling launch <bsp> --from x y z --yaw Y --speed V --steer N --pre 0|1
 *                      [--ticks N] [--to x y z] [--trace] [--out plan.tas]
 *
 * The second form replays the policy nav stored on a launch edge: the
 * steer offset of the air-control view and the jump pre (one ground tick
 * before the press). It flies one takeoff, prints the landing, and can
 * write the exact plan. Without it a nav launch annotation cannot be
 * checked, and an edge the pmove never flies must not enter a route.
 *
 * nav's launch edges come from a ladder of eight speeds, a jump on the
 * first tick at one yaw, and four air controls, so the speed a route file
 * names is "the next rung that worked", not a requirement. This sweeps the
 * speed in `step` ups, the approach yaw within `spread` degrees, the tick
 * of the jump press (or none: riding the slope), and the air control after
 * takeoff (none, forward, back, and forward with either strafe key). The
 * runner starts grounded at `from`, moving at the speed along its yaw, with
 * forward held. A flight lands when the runner is on the ground again
 * within `radius` of `to` (horizontally) and within 8 units of its height.
 * The slowest landing flight is written as a plan with a spawn row, which
 * the gate replays with --place. */
#include "launch.h"
#include "plan.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define LAUNCH_TICKS 160
#define LAUNCH_NEVER -1


static const char *launchAirNames[] = { "none", "forward", "back", "forward+left", "forward+right" };

/* the command at tick k of a policy: forward on the ground, the air
 * control once airborne */
static void launchCmd( const launchPolicy *pol, int k, int airborne, simCmd *cmd ) {
	memset( cmd, 0, sizeof( *cmd ) );
	cmd->yaw = pol->yaw;
	cmd->up = k == pol->jumpTick ? 127 : 0;
	if ( !airborne ) {
		cmd->forward = 127;
		return;
	}
	switch ( pol->air ) {
	case 1: cmd->forward = 127; break;
	case 2: cmd->forward = 127; cmd->yaw = pol->yaw + 180.0f; break;
	case 3: cmd->forward = 127; cmd->right = -127; break;
	case 4: cmd->forward = 127; cmd->right = 127; break;
	default: break;
	}
}

static void launchPlace( const simWorld *w, simPlayer *p, const float *from, float yaw, float speed ) {
	float rad = yaw * ( float )M_PI / 180.0f;
	simPlacePlayer( w, p, from, yaw );
	p->ps.groundEntityNum = ENTITYNUM_WORLD;
	p->ps.velocity[0] = cosf( rad ) * speed;
	p->ps.velocity[1] = sinf( rad ) * speed;
}

/* fly one policy; returns the tick it landed on the target, or -1. The
 * closest grounded miss is reported through *missOut */
static int launchFly( const simWorld *w, const float *from, const float *to, float radius,
	float speed, const launchPolicy *pol, float *peakZ ) {
	simPlayer p;
	simCmd cmd;
	int k, airborne = 0, wasAir = 0;
	launchPlace( w, &p, from, pol->yaw, speed );
	*peakZ = p.ps.origin[2];
	for ( k = 0; k < LAUNCH_TICKS; k++ ) {
		airborne = !simGrounded( &p.ps );
		launchCmd( pol, k, airborne, &cmd );
		simStep( w, &p, &cmd );
		if ( p.dead ) return -1;
		if ( p.ps.origin[2] > *peakZ ) *peakZ = p.ps.origin[2];
		if ( !simGrounded( &p.ps ) ) wasAir = 1;
		/* on the target: the floor there, near enough. A ride up a slope
		 * never leaves the ground, so it counts from its first tick */
		if ( simGrounded( &p.ps ) && ( wasAir || pol->jumpTick == LAUNCH_NEVER )
			&& hypotf( p.ps.origin[0] - to[0], p.ps.origin[1] - to[1] ) <= radius
			&& fabsf( p.ps.origin[2] - to[2] ) <= 8.0f )
			return k + 1;
		/* a touchdown elsewhere does not end the attempt: the runner
		 * keeps forward held, the way it would keep running up a ramp */
		if ( p.ps.origin[2] < from[2] - 2000.0f ) return -1;
	}
	return -1;
}

static void launchWritePlan( const char *path, const float *from, float speed,
	const launchPolicy *pol, int ticks, const simWorld *w ) {
	simPlayer p;
	simCmd cmd;
	FILE *f = fopen( path, "w" );
	float rad = pol->yaw * ( float )M_PI / 180.0f;
	int k;
	if ( !f ) {
		fprintf( stderr, "launch: cannot write %s\n", path );
		return;
	}
	fprintf( f, "# puffling launch: %.0f ups, yaw %.2f, jump %s%d, air %s, %d moves\n",
		(double)(speed), (double)(pol->yaw), pol->jumpTick == LAUNCH_NEVER ? "never" : "tick ",
		pol->jumpTick == LAUNCH_NEVER ? 0 : pol->jumpTick, launchAirNames[pol->air], ticks );
	/* x y z yaw vx vy vz haste jumptime pmflags pmtime ground */
	fprintf( f, "spawn %.3f %.3f %.3f %.3f %.3f %.3f 0 0 0 0 0 1\n", (double)(from[0]), (double)(from[1]), (double)(from[2]), (double)(pol->yaw),
		(double)(cosf( rad ) * speed), (double)(sinf( rad ) * speed) );
	/* replay to learn when the runner leaves the ground: the air control
	 * starts there, and a plan row must hold exact inputs */
	launchPlace( w, &p, from, pol->yaw, speed );
	for ( k = 0; k < ticks; k++ ) {
		launchCmd( pol, k, !simGrounded( &p.ps ), &cmd );
		fprintf( f, "input 1 %d %d %d %.3f 0\n", cmd.forward, cmd.right, cmd.up, (double)(cmd.yaw) );
		simStep( w, &p, &cmd );
	}
	fclose( f );
}

/* ---- the nav launch policy, replayed exactly ----
 *
 * nav's launchFly stores the steer offset and the jump pre in the edge,
 * but its ruler used to print only the speed and yaw. The policy is:
 * the first ground move has no forward input; after it the jump press is
 * applied (pre 1) or was already applied on the first move (pre 0), and
 * from then on the view is the site yaw plus the steer offset with
 * forward held. That is why an edge can land where a straight arc from
 * the same site cannot. This replay is move-for-move the same loop, so a
 * nav edge can be checked before a route uses it. */
static float launchSteerOffset( int steer ) {
	switch ( steer ) {
	case 1: return 180.0f;
	case 2: return 90.0f;
	case 3: return -90.0f;
	case 4: return 0.0f;
	default: return 0.0f;
	}
}

static int launchEdgeFly( const simWorld *w, const float *from, float yaw, float speed,
	int steer, int pre, int ticks, int trace, plan *rec, float *peakZ,
	float *landing, float *landingSpeed ) {
	simPlayer p;
	simCmd cmd;
	float rad = yaw * ( float )M_PI / 180.0f;
	int k;
	simPlacePlayer( w, &p, from, yaw );
	p.ps.groundEntityNum = ENTITYNUM_WORLD;
	p.ps.velocity[0] = cosf( rad ) * speed;
	p.ps.velocity[1] = sinf( rad ) * speed;
	p.ps.velocity[2] = 0.0f;
	p.trigSteps = -1;
	if ( rec ) {
		rec->hasSpawnOverride = qtrue;
		VectorCopy( from, rec->spawnOrigin );
		rec->spawnYaw = yaw;
		rec->spawnVelocity[0] = p.ps.velocity[0];
		rec->spawnVelocity[1] = p.ps.velocity[1];
		rec->spawnVelocity[2] = 0.0f;
		rec->spawnGround = 1;
		rec->spawnJumpTime = 0;
		rec->spawnFlags = 0;
		rec->spawnPmTime = 0;
		rec->spawnStarted = 0;
		rec->spawnStartStep = 0;
		rec->spawnSteps = 0;
	}
	memset( &cmd, 0, sizeof( cmd ) );
	cmd.yaw = yaw;
	cmd.up = pre ? 0 : 127;
	*peakZ = p.ps.origin[2];
	for ( k = 0; k < ticks; k++ ) {
		if ( rec ) planPushW( rec, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, cmd.pitch, cmd.attack, cmd.weapon );
		if ( trace && k % 6 == 0 )
			printf( "  %4d  %9.1f %9.1f %8.1f  sp %6.1f  vz %7.1f  %s\n",
				k, (double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
				(double)(simXY( &p.ps )), (double)(p.ps.velocity[2]), simGrounded( &p.ps ) ? "ground" : "air" );
		simStep( w, &p, &cmd );
		if ( p.dead ) return -1;
		if ( p.ps.origin[2] > *peakZ ) *peakZ = p.ps.origin[2];
		if ( k == 0 ) {
			cmd.up = pre ? 127 : 0;
			if ( steer ) {
				cmd.forward = 127;
				cmd.yaw = yaw + launchSteerOffset( steer );
			}
		}
		if ( k == 1 && pre ) cmd.up = 0;
		if ( k >= 3 && simGrounded( &p.ps ) ) {
			VectorCopy( p.ps.origin, landing );
			*landingSpeed = simXY( &p.ps );
			if ( trace )
				printf( "  %4d  %9.1f %9.1f %8.1f  sp %6.1f  vz %7.1f  ground (landing)\n",
					k, (double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
					(double)(*landingSpeed), (double)(p.ps.velocity[2]) );
			return k + 1;
		}
		if ( p.ps.origin[2] < from[2] - 2000.0f ) return -1;
	}
	return -1;
}


float launchSlowest( const simWorld *w, const float *from, float yaw, const float *to,
	float radius, float vmin, float vmax, float vstep, float spread, float yawStep,
	int jumpTicks, int verbose, launchPolicy *bestOut, int *landedOut ) {
	float speed;
	for ( speed = vmin; speed <= vmax + 0.01f; speed += vstep ) {
		launchPolicy pol, best = { 0 };
		float off, peak, bestPeak = -1e9f;
		int j, a, landed = -1, tried = 0;
		for ( off = -spread; off <= spread + 0.01f && landed < 0; off += yawStep )
		for ( j = LAUNCH_NEVER; j < jumpTicks && landed < 0; j++ )
		for ( a = 0; a < 5 && landed < 0; a++ ) {
			if ( j == LAUNCH_NEVER && a ) continue;   /* no flight, no air control */
			pol.yaw = yaw + off;
			pol.jumpTick = j;
			pol.air = a;
			tried++;
			landed = launchFly( w, from, to, radius, speed, &pol, &peak );
			if ( peak > bestPeak ) bestPeak = peak;
			if ( landed >= 0 ) best = pol;
		}
		if ( landed < 0 ) {
			if ( verbose )
				printf( "  %5.0f ups: no landing in %d flights (highest origin %.1f, target %.1f)\n",
					(double)(speed), tried, (double)(bestPeak), (double)(to[2]) );
			continue;
		}
		if ( verbose )
			printf( "  %5.0f ups: LANDS on move %d, yaw %.1f, jump %s%d, air %s\n",
				(double)(speed), landed, (double)(best.yaw), best.jumpTick == LAUNCH_NEVER ? "never" : "tick ",
				best.jumpTick == LAUNCH_NEVER ? 0 : best.jumpTick, launchAirNames[best.air] );
		if ( bestOut ) *bestOut = best;
		if ( landedOut ) *landedOut = landed;
		return speed;
	}
	return -1.0f;
}

int launchMain( const simWorld *w, int argc, char **argv ) {
	float from[3] = { 0 }, to[3] = { 0 }, yaw = 0.0f;
	float radius = 64.0f, vmin = 320.0f, vmax = 2000.0f, vstep = 25.0f;
	float spread = 30.0f, yawStep = 5.0f;
	int jumpTicks = 12, haveFrom = 0, haveTo = 0, haveYaw = 0, i;
	const char *out = NULL;
	float speed = 0.0f;
	int haveSpeed = 0, steer = -1, pre = -1, ticks = 240, trace = 0;
	launchPolicy best;
	int landed = 0;

	for ( i = 3; i < argc; i++ ) {
		if ( !strcmp( argv[i], "--from" ) && i + 3 < argc ) {
			from[0] = (float)(atof( argv[i + 1] )); from[1] = (float)(atof( argv[i + 2] )); from[2] = (float)(atof( argv[i + 3] ));
			i += 3; haveFrom = 1;
		} else if ( !strcmp( argv[i], "--to" ) && i + 3 < argc ) {
			to[0] = (float)(atof( argv[i + 1] )); to[1] = (float)(atof( argv[i + 2] )); to[2] = (float)(atof( argv[i + 3] ));
			i += 3; haveTo = 1;
		} else if ( !strcmp( argv[i], "--yaw" ) && i + 1 < argc ) { yaw = (float)(atof( argv[++i] )); haveYaw = 1; }
		else if ( !strcmp( argv[i], "--radius" ) && i + 1 < argc ) radius = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--min" ) && i + 1 < argc ) vmin = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--max" ) && i + 1 < argc ) vmax = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--step" ) && i + 1 < argc ) vstep = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--spread" ) && i + 1 < argc ) spread = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--yaw-step" ) && i + 1 < argc ) yawStep = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--jump-ticks" ) && i + 1 < argc ) jumpTicks = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--steer" ) && i + 1 < argc ) steer = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--pre" ) && i + 1 < argc ) pre = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--speed" ) && i + 1 < argc ) { speed = (float)(atof( argv[++i] )); haveSpeed = 1; }
		else if ( !strcmp( argv[i], "--ticks" ) && i + 1 < argc ) ticks = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--trace" ) ) trace = 1;
		else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) out = argv[++i];
		else {
			fprintf( stderr, "launch: unknown option %s\n", argv[i] );
			return 2;
		}
	}

	/* --steer/--pre select the nav policy replay: one takeoff from the
	 * site, not a speed sweep. The nav edge's speed and heading are the
	 * inputs, so a ruler edge can be checked move for move. */
	if ( steer >= 0 || pre >= 0 ) {
		plan rec;
		float peak = 0.0f, landing[3] = { 0 }, landSpeed = 0.0f;
		int moves;
		if ( steer < 0 ) steer = 0;
		if ( pre < 0 ) pre = 0;
		if ( !haveFrom || !haveYaw || !haveSpeed || speed <= 0.0f || ticks <= 0
			|| steer > 4 || pre > 1 ) {
			fprintf( stderr, "launch --steer needs --from x y z --yaw Y --speed V [--pre 0|1] [--ticks N]\n" );
			return 2;
		}
		printf( "launch-edge: %s, cpm, %d ms, from %.3f %.3f %.3f yaw %.3f speed %.3f steer %d pre %d\n",
			w->name, simStepMs, (double)(from[0]), (double)(from[1]), (double)(from[2]),
			(double)(yaw), (double)(speed), steer, pre );
		memset( &rec, 0, sizeof( rec ) );
		moves = launchEdgeFly( w, from, yaw, speed, steer, pre, ticks, trace, out ? &rec : NULL,
			&peak, landing, &landSpeed );
		if ( moves < 0 ) {
			printf( "launch-edge: no landing in %d moves, peak %.3f\n", ticks, (double)(peak) );
			planFree( &rec );
			return 1;
		}
		printf( "launch-edge: landing move %d at %.3f %.3f %.3f, speed %.3f ups, peak %.3f\n",
			moves, (double)(landing[0]), (double)(landing[1]), (double)(landing[2]),
			(double)(landSpeed), (double)(peak) );
		if ( haveTo ) {
			float miss = hypotf( landing[0] - to[0], landing[1] - to[1] );
			int on = miss <= radius && fabsf( landing[2] - to[2] ) <= 8.0f;
			printf( "launch-edge: target %.3f %.3f %.3f, horizontal miss %.3f, vertical %.3f%s\n",
				(double)(to[0]), (double)(to[1]), (double)(to[2]), (double)(miss),
				(double)(landing[2] - to[2]), on ? "  ON TARGET" : "" );
			if ( !on ) {
				planFree( &rec );
				return 1;
			}
		}
		if ( out ) {
			planWriteExact( &rec, out );
			printf( "launch-edge: wrote %s (%d rows)\n", out, rec.count );
		}
		planFree( &rec );
		return 0;
	}

	if ( !haveFrom || !haveTo || vstep <= 0.0f || yawStep <= 0.0f ) {
		fprintf( stderr, "launch needs --from x y z --to x y z\n" );
		return 2;
	}
	printf( "launch: %s, cpm, %d ms, from %.1f %.1f %.1f yaw %.1f to %.1f %.1f %.1f (radius %.0f)\n",
		w->name, simStepMs,
		(double)(from[0]), (double)(from[1]), (double)(from[2]), (double)(yaw), (double)(to[0]), (double)(to[1]), (double)(to[2]), (double)(radius) );

	speed = launchSlowest( w, from, yaw, to, radius, vmin, vmax, vstep, spread, yawStep,
		jumpTicks, 1, &best, &landed );
	if ( speed > 0.0f ) {
		printf( "launch: slowest landing %.0f ups\n", (double)(speed) );
		if ( out ) {
			launchWritePlan( out, from, speed, &best, landed, w );
			printf( "launch: wrote %s\n", out );
		}
		return 0;
	}
	printf( "launch: no landing from %.0f to %.0f ups\n", (double)(vmin), (double)(vmax) );
	return 1;
}
