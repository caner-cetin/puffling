/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The arc: one takeoff from a point on the map, flown through the linked
 * pmove, with the jump schedule as a parameter.
 *
 *   puffling arc <bsp> --from x y z --yaw Y --speed S [--jump1 N]
 *                    [--jump2 M] [--air 0..4] [--ticks T] [--trace]
 *                    [--box x0 x1 y0 y1 z0 z1]
 *   puffling arc <bsp> --from ... --yaw Y --min V --max V --step V
 *                    [--jump-ticks N] [--ticks T]
 *   puffling arc <bsp> --prefix plan.tas --prefix-ticks N --yaw Y
 *                    [--prefix-weapon WP --prefix-weapon-from T]
 *                    [--policies --jump-ticks N --jump2-ticks N]
 *                    [--require-double] [--csv F] [--out full-plan.tas]
 *
 * --from is the player origin, the point 24.125 units above the floor, the
 * same convention as nav's launch sites. --jump1 and --jump2 are tick
 * numbers; -1 means no press. The pmove ignores a press in the air, so a
 * second press only fires when the runner has landed on something inside
 * the 400 ms window. The sweep reports the slowest entry speed whose best
 * policy lands in --box, which is the requirement the route has to pay.
 *
 * --prefix replays N input commands, excluding spawn settling, and keeps
 * velocity, haste, held jump and timers. --policies enumerates jump ticks
 * and air controls at that real state and maximizes grounded landing speed
 * inside --box. --require-double accepts only a fired CPM double, not an
 * air press. Prefix outputs include the prefix and serialize floats exactly.
 *
 * The flight runs 600 ticks (4.8 s) by default. The old launch tool cut
 * off at 160 ticks (1.28 s), which is shorter than a 1,000-ups ramp jump
 * and made every long launch read as "no landing". */
#include "arc.h"
#include "cpm.h"
#include "plan.h"
#include "beamlogic.h"
#include "cpmact.h"
#include "verify.h"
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
	int jumpTime;
	int doubles;
} arcPoint;

typedef struct {
	float x0, x1, y0, y1, z0, z1;
	int set;
} arcBox;

static float arcNorm( float a ) {
	while ( a > 180.0f ) a -= 360.0f;
	while ( a < -180.0f ) a += 360.0f;
	return a;
}

static float arcVelHeading( const playerState_t *ps ) {
	if ( hypotf( ps->velocity[0], ps->velocity[1] ) < 1.0f ) return 0.0f;
	return ( float )( atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f / (float)M_PI );
}

static void arcCmd( float yaw, float yawRate, int tick, int air, int grounded, int up, int standTicks, simCmd *cmd ) {
	memset( cmd, 0, sizeof( *cmd ) );
	cmd->yaw = grounded ? yaw : yaw + yawRate * ( float )( tick );
	cmd->up = up;
	if ( grounded ) {
		cmd->forward = tick < standTicks ? 0 : 127;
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

/* --hop: press jump on every landing after the first takeoff, so one
 * policy is a bunny-hop chain to the box instead of a single flight (the
 * kragle hall's north edge needs 1,100 ups that one flight cannot build) */
static int arcHopAll;

/* Fly one policy. Returns the landing tick, or -1. */
static int arcFlight( const simWorld *w, const simPlayer *initial, const float *from, float yaw, float yawRate, float speed,
	int jump1, int jump2, int air, int ticks, int trace, int strafe, int bounce,
	int fireTick, int standTicks, const arcBox *box, plan *rec, arcPoint *takeoff, arcPoint *landing, float *peakZ, float *maxSpeed ) {
	simPlayer p;
	simCmd cmd;
	float rad = yaw * ( float )M_PI / 180.0f;
	int k, leftGround = 0, alt = 1, doubles = 0;
	if ( initial ) p = *initial;
	else {
		simPlacePlayer( w, &p, from, yaw );
		p.ps.groundEntityNum = ENTITYNUM_WORLD;
		p.ps.velocity[0] = cosf( rad ) * speed;
		p.ps.velocity[1] = sinf( rad ) * speed;
		p.ps.velocity[2] = 0.0f;
		p.ps.stats[SIM_STAT_JUMPTIME] = 0;
	}
	memset( takeoff, 0, sizeof( *takeoff ) );
	memset( landing, 0, sizeof( *landing ) );
	*peakZ = p.ps.origin[2];
	*maxSpeed = speed;
	for ( k = 0; k < ticks; k++ ) {
		int grounded = simGrounded( &p.ps );
		int up = ( k == jump1 || k == jump2 || ( arcHopAll && leftGround == 0 && k > jump1 && grounded && takeoff->tick >= 0 && landing->valid ) ) ? 127 : 0;
		if ( !grounded && strafe ) {
			/* platroute's air law: the analytic strafe yaw on the side
			 * that turns the velocity toward the launch heading, the
			 * side alternating when the error is inside a degree */
			float err = arcNorm( yaw - arcVelHeading( &p.ps ) );
			int side = fabsf( err ) < 1.0f ? alt : err > 0.0f ? 1 : -1;
			alt = -alt;
			memset( &cmd, 0, sizeof( cmd ) );
			if ( arcHopAll ) {
				/* the hop chain runs fast: the W+strafe diagonal keeps
				 * air accel 1 at the full wish speed, where the side
				 * strafe's 30-ups wish gains nothing above 400 ups */
				cmd.yaw = cpmActDiagonalYaw( &p.ps, side, 0, arcVelHeading( &p.ps ) );
				cmd.forward = 127;
			} else {
				cmd.yaw = searchAnalyticYaw( &p.ps, side, yaw );
				cmd.forward = 0;
			}
			cmd.right = -side * 127;
			cmd.up = up;
		} else {
			arcCmd( yaw, yawRate, k, air, grounded, up, standTicks, &cmd );
		}
		if ( fireTick >= 0 ) {
			/* hold the launcher from the first tick so PM_Weapon's
			 * 450 ms raise finishes before the jump, then fire down */
			cmd.weapon = WP_ROCKET_LAUNCHER;
			if ( k == fireTick ) {
				cmd.attack = 1;
				cmd.pitch = 89.0f;
			}
		}
		if ( rec ) planPushW( rec, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, cmd.pitch, cmd.attack, cmd.weapon );
		int jumpTime = p.ps.stats[SIM_STAT_JUMPTIME];
		simStep( w, &p, &cmd );
		if ( p.dead || p.finished ) return -1;
		if ( cmd.up >= 10 && p.ps.stats[SIM_STAT_JUMPTIME] == 400 && jumpTime > simStepMs ) doubles++;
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
			landing->jumpTime = p.ps.stats[SIM_STAT_JUMPTIME];
			landing->doubles = doubles;
			if ( box && arcOnBox( box, landing ) ) return k;
			if ( !bounce && !arcHopAll ) return k;
			/* a bounce keeps rolling: the next takeoff overwrites the
			 * record, so the report shows the final launch and landing */
			leftGround = 0;
			takeoff->valid = 0;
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

/* Replay rather than reconstructing a CSV state: haste, held jump, landing
 * flags and the double window all affect the next command. Expand prefix
 * commands before recording, including a partially consumed ramp. A
 * prefix weapon (WP_*; 5 is the rocket launcher) may be selected from a
 * chosen tick so the launcher is already raised at the cut: a rocket jump
 * off a ledge has to fire while the runner is still over the floor, and a
 * weapon selected on the flight's first tick is still in its raise. */
static int arcPrefix( const simWorld *w, const char *path, int ticks,
	int prefixWeapon, int prefixWeaponFrom, simPlayer *p, plan *rec ) {
	plan pl = planParse( path );
	int n = 0;
	if ( !pl.count || ticks < 0 ) { planFree( &pl ); return 0; }
	simPlanInitPlayer( w, &pl, p );
	for ( int i = 0; i < pl.count && n < ticks; i++ ) {
		for ( int t = 0; t < pl.rows[i].ticks && n < ticks; t++, n++ ) {
			simCmd cmd;
			planRowCmd( &pl.rows[i], t, &cmd );
			if ( prefixWeapon > 0 && n >= prefixWeaponFrom ) cmd.weapon = prefixWeapon;
			simStep( w, p, &cmd );
			if ( rec ) planPushW( rec, 1, cmd.forward, cmd.right, cmd.up,
				cmd.yaw, cmd.pitch, cmd.attack, cmd.weapon );
			if ( p->dead || p->finished ) { planFree( &pl ); return 0; }
		}
	}
	if ( rec ) {
		rec->hasSpawnOverride = pl.hasSpawnOverride;
		VectorCopy( pl.spawnOrigin, rec->spawnOrigin );
		rec->spawnYaw = pl.spawnYaw;
		VectorCopy( pl.spawnVelocity, rec->spawnVelocity );
		rec->spawnHaste = pl.spawnHaste;
		rec->spawnJumpTime = pl.spawnJumpTime;
		rec->spawnFlags = pl.spawnFlags;
		rec->spawnPmTime = pl.spawnPmTime;
		rec->spawnGround = pl.spawnGround;
		rec->spawnStarted = pl.spawnStarted;
		rec->spawnStartStep = pl.spawnStartStep;
		rec->spawnSteps = pl.spawnSteps;
	}
	planFree( &pl );
	return n == ticks && simGrounded( &p->ps );
}

/* Enumerate policies at the replayed entry velocity, never a speed ladder.
 * The box is a grounded handover, not an airborne crossing. */
static int arcPolicies( const simWorld *w, const simPlayer *initial,
	const float *from, float yaw, int jumpTicks, int jump2Ticks, int jump2,
	int ticks, int strafe, int bounce, int requireDouble, const arcBox *box, const char *csvPath,
	const char *prefixPath, int prefixTicks, const char *outPath ) {
	float bestSpeed = -1.0f;
	int bestJ = 0, bestJ2 = -1, bestAir = 0, count = 0, hits = 0;
	arcPoint bestLanding = { 0 };
	FILE *csv = csvPath ? fopen( csvPath, "w" ) : NULL;
	if ( csvPath && !csv ) { perror( csvPath ); return 2; }
	if ( csv ) fprintf( csv, "jump1,jump2,air,landed,tick,x,y,z,speed,vz,jumptime,onbox,doubles\n" );
	for ( int j = 0; j < jumpTicks; j++ )
	for ( int j2 = jump2Ticks > 0 ? j + 1 : jump2;
		j2 <= ( jump2Ticks > 0 ? j + jump2Ticks : jump2 ); j2++ )
	for ( int a = 0; a < ( strafe ? 1 : 5 ); a++ ) {
		arcPoint takeoff, landing;
		float peak, maxSpeed;
		int landed = arcFlight( w, initial, from, yaw, 0, simXY( &initial->ps ),
			j, j2, a, ticks, 0, strafe, bounce, -1, 0, box, NULL,
			&takeoff, &landing, &peak, &maxSpeed );
		int hit = landed >= 0 && arcOnBox( box, &landing ) && ( !requireDouble || landing.doubles > 0 );
		count++;
		if ( csv ) fprintf( csv, "%d,%d,%d,%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%d,%d\n",
			j, j2, a, landed >= 0, landing.tick, (double)landing.x, (double)landing.y,
			(double)landing.z, (double)landing.speed, (double)landing.vz, landing.jumpTime, hit, landing.doubles );
		if ( !hit ) continue;
		hits++;
		if ( landing.speed > bestSpeed ) {
			bestSpeed = landing.speed; bestJ = j; bestJ2 = j2; bestAir = a;
			bestLanding = landing;
		}
	}
	if ( csv ) fclose( csv );
	printf( "arc: policies %d, on box %d\n", count, hits );
	if ( !hits ) return 1;
	printf( "arc: best jump %d then %d air %d, lands tick %d at %.5f %.5f %.5f speed %.5f vz %.5f jt %d doubles %d\n",
		bestJ, bestJ2, bestAir, bestLanding.tick, (double)bestLanding.x,
		(double)bestLanding.y, (double)bestLanding.z, (double)bestSpeed,
		(double)bestLanding.vz, bestLanding.jumpTime, bestLanding.doubles );
	if ( outPath ) {
		plan rec = { 0 };
		simPlayer p;
		arcPoint takeoff, landing;
		float peak, maxSpeed;
		if ( !arcPrefix( w, prefixPath, prefixTicks, 0, 0, &p, &rec ) ) { planFree( &rec ); return 2; }
		arcFlight( w, initial, from, yaw, 0, simXY( &initial->ps ), bestJ, bestJ2,
			bestAir, ticks, 0, strafe, bounce, -1, 0, box, &rec,
			&takeoff, &landing, &peak, &maxSpeed );
		planWriteExact( &rec, outPath );
		planFree( &rec );
	}
	return 0;
}
int arcMain( const simWorld *w, int argc, char **argv ) {
	float from[3] = { 0 }, yaw = 0.0f, speed = 0.0f;
	float vmin = 0.0f, vmax = 0.0f, vstep = 25.0f;
	float yawRate = 0.0f, rateMin = 0.0f, rateMax = 0.0f, rateStep = 0.0f;
	int yawSweep = 0;
	int tickCap = ARC_TICKS, jumpTicks = 60, jump1 = 0, jump2 = ARC_NEVER, air = 0;
	int fireTick = ARC_NEVER, standTicks = 0;
	const char *outPath = NULL;
	int haveFrom = 0, sweep = 0, trace = 0, strafe = 0, bounce = 0, i;
	int jump2Ticks = 0;
	arcBox box;
	const char *prefixPath = NULL, *csvPath = NULL;
	int prefixTicks = -1, policies = 0, entryOverride = 0, requireDouble = 0;
	int prefixWeapon = 0, prefixWeaponFrom = 0;
	simPlayer initial;
	const simPlayer *entry = NULL;
	memset( &box, 0, sizeof( box ) );

	for ( i = 3; i < argc; i++ ) {
		if ( !strcmp( argv[i], "--from" ) && i + 3 < argc ) {
			entryOverride = 1;
			from[0] = (float)(atof( argv[i + 1] )); from[1] = (float)(atof( argv[i + 2] )); from[2] = (float)(atof( argv[i + 3] ));
			i += 3; haveFrom = 1;
		} else if ( !strcmp( argv[i], "--yaw" ) && i + 1 < argc ) yaw = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--speed" ) && i + 1 < argc ) { speed = (float)(atof( argv[++i] )); entryOverride = 1; }
		else if ( !strcmp( argv[i], "--min" ) && i + 1 < argc ) { vmin = (float)(atof( argv[++i] )); sweep = 1; }
		else if ( !strcmp( argv[i], "--max" ) && i + 1 < argc ) vmax = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--step" ) && i + 1 < argc ) vstep = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--jump1" ) && i + 1 < argc ) jump1 = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--jump2" ) && i + 1 < argc ) jump2 = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--jump-ticks" ) && i + 1 < argc ) jumpTicks = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--air" ) && i + 1 < argc ) air = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--ticks" ) && i + 1 < argc ) tickCap = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--trace" ) ) trace = 1;
		else if ( !strcmp( argv[i], "--strafe" ) ) strafe = 1;
		else if ( !strcmp( argv[i], "--bounce" ) ) bounce = 1;
		else if ( !strcmp( argv[i], "--hop" ) ) arcHopAll = 1;
		else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) outPath = argv[++i];
		else if ( !strcmp( argv[i], "--prefix" ) && i + 1 < argc ) prefixPath = argv[++i];
		else if ( !strcmp( argv[i], "--prefix-ticks" ) && i + 1 < argc ) prefixTicks = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--prefix-weapon" ) && i + 1 < argc ) prefixWeapon = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--prefix-weapon-from" ) && i + 1 < argc ) prefixWeaponFrom = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--policies" ) ) policies = 1;
		else if ( !strcmp( argv[i], "--require-double" ) ) requireDouble = 1;
		else if ( !strcmp( argv[i], "--csv" ) && i + 1 < argc ) csvPath = argv[++i];
		else if ( !strcmp( argv[i], "--fire" ) && i + 1 < argc ) fireTick = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--stand" ) && i + 1 < argc ) standTicks = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--jump2-ticks" ) && i + 1 < argc ) jump2Ticks = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--yaw-rate" ) && i + 1 < argc ) yawRate = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--yaw-sweep" ) && i + 3 < argc ) {
			rateMin = (float)(atof( argv[++i] )); rateMax = (float)(atof( argv[++i] )); rateStep = (float)(atof( argv[++i] ));
			yawSweep = 1;
		}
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
	if ( prefixPath ) {
		if ( entryOverride || sweep || !arcPrefix( w, prefixPath, prefixTicks, prefixWeapon, prefixWeaponFrom, &initial, NULL ) ) {
			fprintf( stderr, "arc: prefix needs an alive grounded cut and no --from/--speed/speed sweep\n" );
			return 2;
		}
		entry = &initial;
		VectorCopy( initial.ps.origin, from );
		speed = simXY( &initial.ps );
		haveFrom = 1;
		printf( "arc: prefix %d ticks at %.5f %.5f %.5f velocity %.5f %.5f %.5f speed %.5f jt %d\n",
			prefixTicks, (double)from[0], (double)from[1], (double)from[2],
			(double)initial.ps.velocity[0], (double)initial.ps.velocity[1],
			(double)initial.ps.velocity[2], (double)speed, initial.ps.stats[SIM_STAT_JUMPTIME] );
	} else if ( prefixTicks >= 0 || policies || csvPath ) {
		fprintf( stderr, "arc: --prefix required for --prefix-ticks/--policies/--csv\n" );
		return 2;
	}
	if ( !haveFrom ) {
		fprintf( stderr, "arc needs --from x y z\n" );
		return 2;
	}
	if ( air < 0 || air > 4 || tickCap <= 0 || jumpTicks <= 0 ) {
		fprintf( stderr, "arc: bad air, ticks or jump-ticks\n" );
		return 2;
	}
	if ( requireDouble && !policies ) {
		fprintf( stderr, "arc: --require-double needs --policies\n" );
		return 2;
	}
	printf( "arc: %s, cpm, %d ms, from %.1f %.1f %.1f yaw %.1f\n",
		w->name, simStepMs, (double)(from[0]), (double)(from[1]), (double)(from[2]), (double)(yaw) );

	if ( policies ) {
		if ( !box.set || jump2Ticks < 0 ) return 2;
		return arcPolicies( w, entry, from, yaw, jumpTicks, jump2Ticks, jump2,
			tickCap, strafe, bounce, requireDouble, &box, csvPath, prefixPath, prefixTicks, outPath );
	}
	if ( !sweep ) {
		arcPoint takeoff, landing;
		float peak, maxSpeed;
		char name[128];
		plan rec;
		int landed;
		printf( "arc: speed %.1f, yaw rate %.2f deg/tick\n", (double)(speed), (double)(yawRate) );
		arcPolicyName( name, sizeof( name ), jump1, jump2, air );
		printf( "arc: %s\n", name );
		memset( &rec, 0, sizeof( rec ) );
		if ( prefixPath && outPath && !arcPrefix( w, prefixPath, prefixTicks, prefixWeapon, prefixWeaponFrom, &initial, &rec ) ) {
			planFree( &rec ); return 2;
		}
		landed = arcFlight( w, entry, from, yaw, yawRate, speed, jump1, jump2, air, tickCap, trace, strafe, bounce,
			fireTick, standTicks, box.set ? &box : NULL, outPath ? &rec : NULL,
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
		if ( outPath ) {
			if ( prefixPath ) planWriteExact( &rec, outPath );
			else planWrite( &rec, outPath );
			printf( "arc: wrote %s (%d rows)\n", outPath, rec.count );
		}
		planFree( &rec );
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
		int found = 0, bestAir = 0, bestJump = 0, bestJump2 = jump2, bestTick = 0;
		float bestRate = 0.0f;
		arcPoint bestLanding, bestTakeoff;
		float bestPeak = 0, bestDist = 1e30f;
		int haveMiss = 0;
		float r0 = yawSweep ? rateMin : 0.0f;
		float r1 = yawSweep ? rateMax : 0.0f;
		float rs = yawSweep ? rateStep : 1.0f;
		for ( float rate = r0; rate <= r1 + 0.001f && !found; rate += rs )
		for ( int j = 0; j < jumpTicks && !found; j++ )
		for ( int j2 = jump2Ticks > 0 ? j + 1 : jump2;
			j2 <= ( jump2Ticks > 0 ? j + jump2Ticks : jump2 ) && !found; j2++ )
		for ( int a = 0; a < 5 && !found; a++ ) {
			arcPoint takeoff, landing;
			float peak, maxSpeed;
			int landed = arcFlight( w, NULL, from, yaw, rate, s, j, j2, a, tickCap, 0, strafe, bounce,
				fireTick, standTicks, box.set ? &box : NULL, NULL,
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
					bestAir = a; bestJump = j; bestJump2 = j2; bestTick = landed;
					bestLanding = landing; bestTakeoff = takeoff;
					bestPeak = peak; bestRate = rate;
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
			arcPolicyName( name, sizeof( name ), bestJump, bestJump2, bestAir );
			printf( "  %5.0f ups: LANDS on tick %d at %.1f %.1f %.1f, speed %.1f, vz %.1f, peak %.1f, yaw rate %.2f, %s\n",
				(double)(s), bestTick, (double)(bestLanding.x), (double)(bestLanding.y),
				(double)(bestLanding.z), (double)(bestLanding.speed), (double)(bestLanding.vz),
				(double)(bestPeak), (double)(bestRate), name );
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
			printf( "  %5.0f ups: miss %.0f at %.1f %.1f %.1f (tick %d), yaw rate %.2f, %s\n",
				(double)(s), (double)(bestDist), (double)(bestLanding.x), (double)(bestLanding.y),
				(double)(bestLanding.z), bestTick, (double)(bestRate), name );
		} else
			printf( "  %5.0f ups: no landing in %d ticks\n", (double)(s), tickCap );
	}
	printf( "arc: no landing in the box from %.0f to %.0f ups\n", (double)(vmin), (double)(vmax) );
	return 1;
}
