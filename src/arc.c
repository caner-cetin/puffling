/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The arc: one takeoff from a point on the map, flown through the linked
 * pmove, with the jump schedule as a parameter.
 *
 *   puffling arc <bsp> --from x y z --yaw Y --speed S [--jump1 N]
 *                    [--jump2 M] [--air 0..4] [--ticks T] [--trace]
 *                    [--box x0 x1 y0 y1 z0 z1]
 *   puffling arc <bsp> --from ... --yaw Y --min V --max V --step V
 *                    [--jump-ticks N] [--ticks T]
 *
 * --from is the player origin, the point 24.125 units above the floor, the
 * same convention as nav's launch sites. --jump1 and --jump2 are tick
 * numbers; -1 means no press. The pmove ignores a press in the air, so a
 * second press only fires when the runner has landed on something inside
 * the 400 ms window. The sweep reports the slowest entry speed whose best
 * policy lands in --box, which is the requirement the route has to pay.
 *
 * The flight runs 600 ticks (4.8 s) by default. The old launch tool cut
 * off at 160 ticks (1.28 s), which is shorter than a 1,000-ups ramp jump
 * and made every long launch read as "no landing". */
#include "arc.h"
#include "cpm.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define ARC_TICKS 600
#define ARC_NEVER -1

typedef struct {
	int valid;
	int tick;
	float x, y, z, speed, vz;
} arcPoint;

typedef struct {
	float x0, x1, y0, y1, z0, z1;
	int set;
} arcBox;

static void arcCmd( float yaw, int air, int grounded, int up, simCmd *cmd ) {
	memset( cmd, 0, sizeof( *cmd ) );
	cmd->yaw = yaw;
	cmd->up = up;
	if ( grounded ) {
		cmd->forward = 127;
		return;
	}
	switch ( air ) {
	case 1: cmd->forward = 127; break;
	case 2: cmd->forward = 127; cmd->yaw = yaw + 180.0f; break;
	case 3: cmd->forward = 127; cmd->right = -127; break;
	case 4: cmd->forward = 127; cmd->right = 127; break;
	default: break;
	}
}

static float arcDist( const arcBox *b, const arcPoint *p ) {
	float dx = 0, dy = 0, dz = 0;
	if ( p->x < b->x0 ) dx = b->x0 - p->x;
	else if ( p->x > b->x1 ) dx = p->x - b->x1;
	if ( p->y < b->y0 ) dy = b->y0 - p->y;
	else if ( p->y > b->y1 ) dy = p->y - b->y1;
	if ( p->z < b->z0 ) dz = b->z0 - p->z;
	else if ( p->z > b->z1 ) dz = p->z - b->z1;
	return sqrtf( dx * dx + dy * dy + dz * dz );
}

static int arcOnBox( const arcBox *b, const arcPoint *p ) {
	return arcDist( b, p ) == 0.0f;
}

/* Fly one policy. Returns the landing tick, or -1. */
static int arcFlight( const simWorld *w, const float *from, float yaw, float speed,
	int jump1, int jump2, int air, int ticks, int trace,
	arcPoint *takeoff, arcPoint *landing, float *peakZ, float *maxSpeed ) {
	simPlayer p;
	simCmd cmd;
	float rad = yaw * ( float )M_PI / 180.0f;
	int k, leftGround = 0;
	simPlacePlayer( w, &p, from, yaw );
	p.ps.groundEntityNum = ENTITYNUM_WORLD;
	p.ps.velocity[0] = cosf( rad ) * speed;
	p.ps.velocity[1] = sinf( rad ) * speed;
	p.ps.velocity[2] = 0.0f;
	p.ps.stats[SIM_STAT_JUMPTIME] = 0;
	memset( takeoff, 0, sizeof( *takeoff ) );
	memset( landing, 0, sizeof( *landing ) );
	*peakZ = p.ps.origin[2];
	*maxSpeed = speed;
	for ( k = 0; k < ticks; k++ ) {
		int grounded = simGrounded( &p.ps );
		int up = ( k == jump1 || k == jump2 ) ? 127 : 0;
		arcCmd( yaw, air, grounded, up, &cmd );
		simStep( w, &p, &cmd );
		if ( p.dead ) return -1;
		if ( p.ps.origin[2] > *peakZ ) *peakZ = p.ps.origin[2];
		float sp = hypotf( p.ps.velocity[0], p.ps.velocity[1] );
		if ( sp > *maxSpeed ) *maxSpeed = sp;
		if ( trace && ( k % 3 == 0 || k == jump1 || k == jump2 ) )
			printf( "  %4d  %9.1f %9.1f %8.1f  sp %6.1f  vz %7.1f  %s  jt %d\n",
				k, (double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
				(double)(sp), (double)(p.ps.velocity[2]), simGrounded( &p.ps ) ? "ground" : "air",
				p.ps.stats[SIM_STAT_JUMPTIME] );
		if ( !leftGround && !simGrounded( &p.ps ) ) {
			leftGround = 1;
			takeoff->valid = 1;
			takeoff->tick = k;
			takeoff->x = p.ps.origin[0];
			takeoff->y = p.ps.origin[1];
			takeoff->z = p.ps.origin[2];
			takeoff->speed = sp;
			takeoff->vz = p.ps.velocity[2];
		}
		if ( leftGround && simGrounded( &p.ps ) ) {
			landing->valid = 1;
			landing->tick = k;
			landing->x = p.ps.origin[0];
			landing->y = p.ps.origin[1];
			landing->z = p.ps.origin[2];
			landing->speed = sp;
			landing->vz = p.ps.velocity[2];
			return k;
		}
		if ( p.ps.origin[2] < from[2] - 2000.0f ) return -1;
	}
	return -1;
}

static const char *arcAirNames[] = { "none", "forward", "back", "forward+left", "forward+right" };

static void arcPolicyName( char *buf, size_t n, int jump1, int jump2, int air ) {
	if ( jump2 == ARC_NEVER )
		snprintf( buf, n, "jump %s%d, air %s", jump1 == ARC_NEVER ? "never" : "tick ",
			jump1 == ARC_NEVER ? 0 : jump1, arcAirNames[air] );
	else
		snprintf( buf, n, "jump %d then %d, air %s", jump1, jump2, arcAirNames[air] );
}

int arcMain( const simWorld *w, int argc, char **argv ) {
	float from[3] = { 0 }, yaw = 0.0f, speed = 0.0f;
	float vmin = 0.0f, vmax = 0.0f, vstep = 25.0f;
	int tickCap = ARC_TICKS, jumpTicks = 60, jump1 = 0, jump2 = ARC_NEVER, air = 0;
	int haveFrom = 0, sweep = 0, trace = 0, i;
	arcBox box;
	memset( &box, 0, sizeof( box ) );

	for ( i = 3; i < argc; i++ ) {
		if ( !strcmp( argv[i], "--from" ) && i + 3 < argc ) {
			from[0] = (float)(atof( argv[i + 1] )); from[1] = (float)(atof( argv[i + 2] )); from[2] = (float)(atof( argv[i + 3] ));
			i += 3; haveFrom = 1;
		} else if ( !strcmp( argv[i], "--yaw" ) && i + 1 < argc ) yaw = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--speed" ) && i + 1 < argc ) speed = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--min" ) && i + 1 < argc ) { vmin = (float)(atof( argv[++i] )); sweep = 1; }
		else if ( !strcmp( argv[i], "--max" ) && i + 1 < argc ) vmax = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--step" ) && i + 1 < argc ) vstep = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--jump1" ) && i + 1 < argc ) jump1 = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--jump2" ) && i + 1 < argc ) jump2 = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--jump-ticks" ) && i + 1 < argc ) jumpTicks = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--air" ) && i + 1 < argc ) air = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--ticks" ) && i + 1 < argc ) tickCap = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--trace" ) ) trace = 1;
		else if ( !strcmp( argv[i], "--box" ) && i + 6 < argc ) {
			box.x0 = (float)(atof( argv[i + 1] )); box.x1 = (float)(atof( argv[i + 2] ));
			box.y0 = (float)(atof( argv[i + 3] )); box.y1 = (float)(atof( argv[i + 4] ));
			box.z0 = (float)(atof( argv[i + 5] )); box.z1 = (float)(atof( argv[i + 6] ));
			box.set = 1; i += 6;
		} else {
			fprintf( stderr, "arc: unknown option %s\n", argv[i] );
			return 2;
		}
	}
	if ( !haveFrom ) {
		fprintf( stderr, "arc needs --from x y z\n" );
		return 2;
	}
	if ( air < 0 || air > 4 || tickCap <= 0 || jumpTicks <= 0 ) {
		fprintf( stderr, "arc: bad air, ticks or jump-ticks\n" );
		return 2;
	}
	printf( "arc: %s, cpm, %d ms, from %.1f %.1f %.1f yaw %.1f\n",
		w->name, simStepMs, (double)(from[0]), (double)(from[1]), (double)(from[2]), (double)(yaw) );

	if ( !sweep ) {
		arcPoint takeoff, landing;
		float peak, maxSpeed;
		char name[128];
		int landed;
		printf( "arc: speed %.1f, %s\n", (double)(speed), "" );
		arcPolicyName( name, sizeof( name ), jump1, jump2, air );
		printf( "arc: %s\n", name );
		landed = arcFlight( w, from, yaw, speed, jump1, jump2, air, tickCap, trace,
			&takeoff, &landing, &peak, &maxSpeed );
		if ( takeoff.valid )
			printf( "arc: takeoff tick %d at %.1f %.1f %.1f, speed %.1f, vz %.1f\n",
				takeoff.tick, (double)(takeoff.x), (double)(takeoff.y), (double)(takeoff.z),
				(double)(takeoff.speed), (double)(takeoff.vz) );
		printf( "arc: peak %.1f, max speed %.1f\n", (double)(peak), (double)(maxSpeed) );
		if ( landed < 0 ) {
			printf( "arc: no landing in %d ticks\n", tickCap );
			return 1;
		}
		printf( "arc: lands tick %d at %.1f %.1f %.1f, speed %.1f, vz %.1f%s\n",
			landing.tick, (double)(landing.x), (double)(landing.y), (double)(landing.z),
			(double)(landing.speed), (double)(landing.vz),
			box.set ? ( arcOnBox( &box, &landing ) ? "  ON BOX" : "  off box" ) : "" );
		if ( box.set && !arcOnBox( &box, &landing ) )
			printf( "arc: miss by %.1f units\n", (double)(arcDist( &box, &landing )) );
		return arcOnBox( &box, &landing ) || !box.set ? 0 : 1;
	}

	if ( vmin <= 0.0f || vmax < vmin || vstep <= 0.0f ) {
		fprintf( stderr, "arc: sweep needs --min, --max and --step\n" );
		return 2;
	}
	printf( "arc: sweep %.0f..%.0f step %.0f, jump ticks 0..%d, %d ticks",
		(double)(vmin), (double)(vmax), (double)(vstep), jumpTicks - 1, tickCap );
	if ( box.set )
		printf( ", box x %.0f..%.0f y %.0f..%.0f z %.0f..%.0f",
			(double)(box.x0), (double)(box.x1), (double)(box.y0), (double)(box.y1),
			(double)(box.z0), (double)(box.z1) );
	printf( "\n" );

	for ( float s = vmin; s <= vmax + 0.01f; s += vstep ) {
		int found = 0, bestAir = 0, bestJump = 0, bestTick = 0;
		arcPoint bestLanding, bestTakeoff;
		float bestPeak = 0, bestDist = 1e30f;
		int haveMiss = 0;
		for ( int j = 0; j < jumpTicks && !found; j++ )
		for ( int a = 0; a < 5 && !found; a++ ) {
			arcPoint takeoff, landing;
			float peak, maxSpeed;
			int landed = arcFlight( w, from, yaw, s, j, jump2, a, tickCap, 0,
				&takeoff, &landing, &peak, &maxSpeed );
			if ( landed < 0 ) continue;
			if ( box.set ) {
				float d = arcDist( &box, &landing );
				if ( d < bestDist ) {
					bestDist = d; bestAir = a; bestJump = j; bestTick = landed;
					bestLanding = landing; bestTakeoff = takeoff;
					bestPeak = peak; haveMiss = 1;
				}
				if ( d == 0.0f ) {
					found = 1;
					bestAir = a; bestJump = j; bestTick = landed;
					bestLanding = landing; bestTakeoff = takeoff;
					bestPeak = peak;
				}
			} else {
				found = 1;
				bestAir = a; bestJump = j; bestTick = landed;
				bestLanding = landing; bestTakeoff = takeoff;
				bestPeak = peak;
			}
		}
		if ( found && box.set ) {
			char name[128];
			arcPolicyName( name, sizeof( name ), bestJump, jump2, bestAir );
			printf( "  %5.0f ups: LANDS on tick %d at %.1f %.1f %.1f, speed %.1f, vz %.1f, peak %.1f, %s\n",
				(double)(s), bestTick, (double)(bestLanding.x), (double)(bestLanding.y),
				(double)(bestLanding.z), (double)(bestLanding.speed), (double)(bestLanding.vz),
				(double)(bestPeak), name );
			printf( "arc: slowest landing %.0f ups\n", (double)(s) );
			printf( "arc: takeoff tick %d at %.1f %.1f %.1f, speed %.1f, vz %.1f\n",
				bestTakeoff.tick, (double)(bestTakeoff.x), (double)(bestTakeoff.y),
				(double)(bestTakeoff.z), (double)(bestTakeoff.speed), (double)(bestTakeoff.vz) );
			return 0;
		}
		if ( found ) {
			printf( "  %5.0f ups: LANDS tick %d at %.1f %.1f %.1f, speed %.1f, vz %.1f\n",
				(double)(s), bestTick, (double)(bestLanding.x), (double)(bestLanding.y),
				(double)(bestLanding.z), (double)(bestLanding.speed), (double)(bestLanding.vz) );
			return 0;
		}
		if ( haveMiss ) {
			char name[128];
			arcPolicyName( name, sizeof( name ), bestJump, jump2, bestAir );
			printf( "  %5.0f ups: miss %.0f at %.1f %.1f %.1f (tick %d), %s\n",
				(double)(s), (double)(bestDist), (double)(bestLanding.x), (double)(bestLanding.y),
				(double)(bestLanding.z), bestTick, name );
		} else
			printf( "  %5.0f ups: no landing in %d ticks\n", (double)(s), tickCap );
	}
	printf( "arc: no landing in the box from %.0f to %.0f ups\n", (double)(vmin), (double)(vmax) );
	return 1;
}
