/* SPDX-License-Identifier: GPL-2.0-or-later */
/* CPM air movement as closed-form arithmetic: the 30/70 pure side strafe,
 * the diagonal, the air-control turn and the wish speed. Every input is a
 * hand-built playerState_t; no world and no pmove step. */
#include "unity.h"

#include "support.h"
#include "cpmact.h"

#include <math.h>
#include <string.h>

static void testStrafePushClampAndWishSpeed( void ) {
	playerState_t ps;

	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 16.8, ( double ) cpmActStrafePush( 8 ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 13.2, ( double ) cpmActStrafeClamp( 8 ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 4.2, ( double ) cpmActStrafePush( 2 ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 25.8, ( double ) cpmActStrafeClamp( 2 ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 0.0, ( double ) cpmActStrafePush( 0 ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 30.0, ( double ) cpmActStrafeClamp( 0 ) );
	/* the clamp is always one push below the wish speed */
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 30.0,
		( double ) ( cpmActStrafeClamp( 8 ) + cpmActStrafePush( 8 ) ) );

	memset( &ps, 0, sizeof( ps ) );
	ps.speed = 320;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 320.0, ( double ) cpmActWishSpeed( &ps, 0 ) );
	/* W+strafe+jump: 320 * sqrt(2) * 127 / (127 * sqrt(3)) */
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 320.0 * sqrt( 2.0 / 3.0 ),
		( double ) cpmActWishSpeed( &ps, 1 ) );
	ps.speed = 416;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 416.0, ( double ) cpmActWishSpeed( &ps, 0 ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 416.0 * sqrt( 2.0 / 3.0 ),
		( double ) cpmActWishSpeed( &ps, 1 ) );
}

static void testStrafeYawAndProjection( void ) {
	simPlayer p;
	playerState_t ps;
	double eps320;

	testPlayer( &p, 0, 0, 0, 320, 0, 0, 320, 0 );
	ps = p.ps;
	eps320 = asin( 13.2 / 320.0 ) * 180.0 / M_PI;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, -eps320,
		( double ) cpmActStrafeYaw( &ps, 1, 123.0f ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, eps320,
		( double ) cpmActStrafeYaw( &ps, -1, 123.0f ) );
	/* side symmetry: the two yaws mirror around the heading */
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0,
		( double ) ( cpmActStrafeYaw( &ps, 1, 0.0f )
			+ cpmActStrafeYaw( &ps, -1, 0.0f ) ) );
	{
		playerState_t fast;
		memset( &fast, 0, sizeof( fast ) );
		fast.velocity[0] = 1000.0f;
		TEST_ASSERT_DOUBLE_WITHIN( 1e-4, -asin( 13.2 / 1000.0 ) * 180.0 / M_PI,
			( double ) cpmActStrafeYaw( &fast, 1, 0.0f ) );
	}

	testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 0 );
	ps = p.ps;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 33.0,
		( double ) cpmActStrafeYaw( &ps, 1, 123.0f ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 213.0,
		( double ) cpmActStrafeYaw( &ps, -1, 123.0f ) );

	/* wishdir for side 1 is (-sin view, cos view): at yaw 0 it is +y,
	 * at yaw 90 it is -x. side -1 flips it. */
	testPlayer( &p, 0, 0, 0, 100, 200, 0, 320, 0 );
	ps = p.ps;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 200.0,
		( double ) cpmActStrafeProjection( &ps, 1, 0.0f ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, -100.0,
		( double ) cpmActStrafeProjection( &ps, 1, 90.0f ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 100.0,
		( double ) cpmActStrafeProjection( &ps, -1, 90.0f ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0,
		( double ) cpmActStrafeProjection( &ps, 1, 0.0f )
			- ( double ) cpmActStrafeProjection( &ps, 1, 0.0f ) );
	/* A teleport delta does not rotate an absolute TAS heading. */
	ps.delta_angles[YAW] = ANGLE2SHORT( 90.0f );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 200.0,
		( double ) cpmActStrafeProjection( &ps, 1, 0.0f ) );
	ps.delta_angles[YAW] = 0;

	/* the inversion puts wishdir on the wanted velocity change */
	{
		float dv[2] = { 0.0f, 10.0f };
		TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0,
			( double ) cpmActStrafeYawToward( 1, dv, 123.0f ) );
		TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 180.0,
			( double ) cpmActStrafeYawToward( -1, dv, 123.0f ) );
		dv[0] = 10.0f;
		dv[1] = 0.0f;
		TEST_ASSERT_DOUBLE_WITHIN( 1e-4, -90.0,
			( double ) cpmActStrafeYawToward( 1, dv, 123.0f ) );
		TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 90.0,
			( double ) cpmActStrafeYawToward( -1, dv, 123.0f ) );
		dv[0] = 1.0e-4f;
		dv[1] = 0.0f;
		TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 33.0,
			( double ) cpmActStrafeYawToward( 1, dv, 123.0f ) );
	}
}

static void testStrafeVelocityAndClamp( void ) {
	simPlayer p;
	playerState_t ps;
	float vx, vy;

	testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 0 );
	ps = p.ps;
	cpmActStrafeVelocity( &ps, 1, 0.0f, &vx, &vy );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 0.0, ( double ) vx );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 16.8, ( double ) vy );
	cpmActStrafeVelocity( &ps, -1, 0.0f, &vx, &vy );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 0.0, ( double ) vx );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, -16.8, ( double ) vy );

	/* the projection clamps the push: 20 of 30 already there leaves 10,
	 * 30 leaves nothing, 40 leaves the velocity alone */
	testPlayer( &p, 0, 0, 0, 0, 20, 0, 320, 0 );
	ps = p.ps;
	cpmActStrafeVelocity( &ps, 1, 0.0f, &vx, &vy );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 0.0, ( double ) vx );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 30.0, ( double ) vy );
	testPlayer( &p, 0, 0, 0, 0, 30, 0, 320, 0 );
	ps = p.ps;
	cpmActStrafeVelocity( &ps, 1, 0.0f, &vx, &vy );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 0.0, ( double ) vx );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 30.0, ( double ) vy );
	testPlayer( &p, 0, 0, 0, 0, 40, 0, 320, 0 );
	ps = p.ps;
	cpmActStrafeVelocity( &ps, 1, 0.0f, &vx, &vy );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 0.0, ( double ) vx );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 40.0, ( double ) vy );

	/* wishdir already down the velocity: the projection is over the
	 * wish speed, so the move adds nothing */
	testPlayer( &p, 0, 0, 0, 320, 0, 0, 320, 0 );
	ps = p.ps;
	cpmActStrafeVelocity( &ps, 1, -90.0f, &vx, &vy );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 320.0, ( double ) vx );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0, ( double ) vy );
}

static void testDiagonalLawAndVelocity( void ) {
	simPlayer p;
	playerState_t ps;
	double slow, fast;
	float vx, vy;

	testPlayer( &p, 0, 0, 0, 1000, 0, 0, 320, 0 );
	ps = p.ps;
	slow = acos( ( 320.0 - 1.0 * 320.0 * 0.008 ) / 1000.0 ) * 180.0 / M_PI - 45.0;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, slow,
		( double ) cpmActDiagonalYaw( &ps, 1, 0, 0.0f ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, -slow,
		( double ) cpmActDiagonalYaw( &ps, -1, 0, 0.0f ) );
	/* the recorded 8 ms haste and non-haste numbers */
	TEST_ASSERT_DOUBLE_WITHIN( 0.05, 26.5, ( double ) cpmActDiagonalYaw( &ps, 1, 0, 0.0f ) );
	ps.speed = 416;
	fast = acos( ( 416.0 - 1.0 * 416.0 * 0.008 ) / 1000.0 ) * 180.0 / M_PI - 45.0;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, fast,
		( double ) cpmActDiagonalYaw( &ps, 1, 0, 0.0f ) );
	TEST_ASSERT_DOUBLE_WITHIN( 0.05, 20.6, ( double ) cpmActDiagonalYaw( &ps, 1, 0, 0.0f ) );

	testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 0 );
	ps = p.ps;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, -45.0, ( double ) cpmActDiagonalYaw( &ps, 1, 0, 0.0f ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 45.0, ( double ) cpmActDiagonalYaw( &ps, -1, 0, 0.0f ) );
	/* below the wish speed the clamp tops the cosine at 1: a 100 ups
	 * runner still gets the full 45 degree diagonal */
	testPlayer( &p, 0, 0, 0, 100, 0, 0, 320, 0 );
	ps = p.ps;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, -45.0, ( double ) cpmActDiagonalYaw( &ps, 1, 0, 0.0f ) );

	testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 0 );
	ps = p.ps;
	cpmActDiagonalVelocity( &ps, 1, 0, 0.0f, &vx, &vy );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 2.56 / sqrt( 2.0 ), ( double ) vx );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 2.56 / sqrt( 2.0 ), ( double ) vy );
	ps.speed = 416;
	cpmActDiagonalVelocity( &ps, 1, 0, 0.0f, &vx, &vy );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 3.328 / sqrt( 2.0 ), ( double ) vx );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 3.328 / sqrt( 2.0 ), ( double ) vy );

	/* a negative projection takes the air-stop accel 2.5 */
	testPlayer( &p, 0, 0, 0, -100, -100, 0, 320, 0 );
	ps = p.ps;
	cpmActDiagonalVelocity( &ps, 1, 0, 0.0f, &vx, &vy );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, -100.0 + 6.4 / sqrt( 2.0 ), ( double ) vx );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, -100.0 + 6.4 / sqrt( 2.0 ), ( double ) vy );
}

static void testAirControl( void ) {
	simPlayer p;
	playerState_t ps;
	float turn, yaw;

	testPlayer( &p, 0, 0, 0, 320, 0, 0, 320, 0 );
	ps = p.ps;
	yaw = cpmActAirControlYaw( &ps, 0.0f, &turn );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 0.0, ( double ) yaw );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 0.0, ( double ) turn );
	yaw = cpmActAirControlYaw( &ps, 90.0f, &turn );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 90.0, ( double ) yaw );
	TEST_ASSERT_TRUE( turn > 0.0f );
	TEST_ASSERT_TRUE( turn < 5.0f );
	TEST_ASSERT_DOUBLE_WITHIN( 0.01, 0.4583, ( double ) turn );
	yaw = cpmActAirControlYaw( &ps, -90.0f, &turn );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, -90.0, ( double ) yaw );
	TEST_ASSERT_TRUE( turn < 0.0f );
	TEST_ASSERT_DOUBLE_WITHIN( 0.01, -0.4583, ( double ) turn );
	/* symmetry of the turn around the velocity heading */
	{
		float left, right;
		cpmActAirControlYaw( &ps, 35.0f, &left );
		cpmActAirControlYaw( &ps, -35.0f, &right );
		TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0, ( double ) ( left + right ) );
	}

	testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 0 );
	ps = p.ps;
	yaw = cpmActAirControlYaw( &ps, 45.0f, &turn );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 45.0, ( double ) yaw );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 45.0, ( double ) turn );
	/* a pure function: the same state gives the same answer */
	yaw = cpmActAirControlYaw( &ps, -30.0f, &turn );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, -30.0, ( double ) yaw );
}

void trap_SnapVector( float *v );

/* The engine snaps velocity with rint (ties to even) on this build. The
 * model rounded ties away from zero once and a kragle plan diverged by one
 * ups at an exact -2246.5. */
static void testSnapTiesToEven( void ) {
	float v[3] = { -2246.5f, 2.5f, 3.5f };
	float w[3] = { -2246.49f, 703.51f, -0.5f };
	trap_SnapVector( v );
	TEST_ASSERT_EQUAL_FLOAT( -2246.0f, v[0] );
	TEST_ASSERT_EQUAL_FLOAT( 2.0f, v[1] );
	TEST_ASSERT_EQUAL_FLOAT( 4.0f, v[2] );
	trap_SnapVector( w );
	TEST_ASSERT_EQUAL_FLOAT( -2246.0f, w[0] );
	TEST_ASSERT_EQUAL_FLOAT( 704.0f, w[1] );
	TEST_ASSERT_TRUE( w[2] == 0.0f );
}

void testCpm( void ) {
	RUN_TEST( testSnapTiesToEven );
	RUN_TEST( testStrafePushClampAndWishSpeed );
	RUN_TEST( testStrafeYawAndProjection );
	RUN_TEST( testStrafeVelocityAndClamp );
	RUN_TEST( testDiagonalLawAndVelocity );
	RUN_TEST( testAirControl );
}
