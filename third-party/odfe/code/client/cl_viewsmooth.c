/* Demo-playback camera easing, the partial follow camera and the capture-only
 * view model override. The VQ3 hop plans alternate strafe sides every
 * command, so the recorded view snaps tens of degrees at command rate, and a
 * first-person capture of it judders hard enough to cause motion sickness.
 * The demo, the timer and the per-frame statistics stay exact: this only
 * writes the snapshot copy handed to cgame.
 *
 * cl_demoViewSmooth is a low-pass toward the target viewangles, per snapshot
 * arrival. cl_demoViewFollow turns the camera toward the player's horizontal
 * velocity instead of the recorded aim; 1 is full follow, 0 keeps the raw
 * aim, and the useful middle is around 0.7, where the strafe still reads.
 * cl_demoViewMaxRate caps the yaw change per second, so a turn is a short
 * camera move, not a snap. cl_demoForceWeapon replaces the recorded view
 * model for content captures; it never touches the demo or the timer. Off
 * unless the cvars are set (0 or unset is upstream behavior). The capture
 * statistics read cl.snap directly, so the burned overlay still sees the
 * commanded values while the view rides smooth on top of them. */
#include "client.h"

static int	smoothLastNumber = -1;
static int	smoothLastTime;
static vec3_t	smoothLast;

static float clamp01( float v ) {
	return v < 0 ? 0 : v > 1 ? 1 : v;
}

static float shortest_angle( float d ) {
	while ( d > 180.0f ) d -= 360.0f;
	while ( d < -180.0f ) d += 360.0f;
	return d;
}

/* The demo records the run's own weapon. A content capture can show one
 * chosen view model instead; this only changes the player state handed to
 * cgame, so the demo, timer and leaderboard are untouched. */
static void demo_force_weapon( playerState_t *ps ) {
	int weapon = Cvar_VariableIntegerValue( "cl_demoForceWeapon" );
	if ( weapon <= WP_NONE || weapon >= WP_NUM_WEAPONS )
		return;
	ps->weapon = weapon;
	ps->weaponstate = WEAPON_READY;
	ps->weaponTime = 0;
	ps->stats[STAT_WEAPONS] |= 1 << weapon;
	ps->ammo[weapon] = 999;
}

void CL_DemoSmoothView( int snapshotNumber, playerState_t *ps ) {
	float blend = Cvar_VariableValue( "cl_demoViewSmooth" );
	float follow = Cvar_VariableValue( "cl_demoViewFollow" );
	float minSpeed = Cvar_VariableValue( "cl_demoViewFollowMinSpeed" );
	float maxRate = Cvar_VariableValue( "cl_demoViewMaxRate" );
	vec3_t target;
	int i;

	if ( !clc.demoplaying ) return;

	demo_force_weapon( ps );

	if ( follow <= 0.0f && ( blend <= 0.0f || blend >= 1.0f ) && maxRate <= 0.0f ) {
		smoothLastNumber = -1;
		return;
	}

	if ( snapshotNumber == smoothLastNumber ) {
		/* repeated polls for the same snapshot hand out the same eased
		 * angles, so cgame's own interpolation stays smooth */
		for ( i = 0; i < 3; i++ ) ps->viewangles[i] = smoothLast[i];
		return;
	}

	/* The target is the recorded view, except that the yaw may be pulled
	 * toward the direction of travel. A backward move would flip the
	 * camera, so only follow headings within 140 degrees of the aim. */
	VectorCopy( ps->viewangles, target );
	if ( follow > 0.0f ) {
		float hspeed = sqrtf( ps->velocity[0] * ps->velocity[0]
			+ ps->velocity[1] * ps->velocity[1] );
		float ramp = minSpeed > 1.0f ? minSpeed : 1.0f;
		float weight = follow * clamp01( ( hspeed - minSpeed ) / ramp );
		if ( weight > 0.0f ) {
			float velocityYaw = atan2f( ps->velocity[1], ps->velocity[0] )
				* 57.29577951308232f;
			float delta = shortest_angle( velocityYaw - ps->viewangles[YAW] );
			if ( fabsf( delta ) < 140.0f )
				target[YAW] = ps->viewangles[YAW] + delta * weight;
		}
	}

	int dt = 16;
	if ( smoothLastNumber >= 0 && ps->commandTime > smoothLastTime )
		dt = ps->commandTime - smoothLastTime;
	if ( dt < 1 ) dt = 1;
	if ( dt > 100 ) dt = 100;

	if ( smoothLastNumber < 0 || snapshotNumber < smoothLastNumber ) {
		/* demo start or restart: no swing-in from a stale heading */
		VectorCopy( target, smoothLast );
	} else {
		for ( i = 0; i < 3; i++ ) {
			float delta = target[i] - smoothLast[i];
			if ( i == YAW )
				delta = shortest_angle( delta );
			if ( blend > 0.0f && blend < 1.0f )
				delta *= blend;
			if ( i == YAW && maxRate > 0.0f ) {
				float limit = maxRate * (float)dt / 1000.0f;
				if ( delta > limit ) delta = limit;
				else if ( delta < -limit ) delta = -limit;
			}
			smoothLast[i] += delta;
		}
	}

	smoothLastNumber = snapshotNumber;
	smoothLastTime = ps->commandTime;
	for ( i = 0; i < 3; i++ ) ps->viewangles[i] = smoothLast[i];
}
