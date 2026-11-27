/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Plan rows as constructed data: the ramp interpolation, the input row
 * fields and the movement rounding. The file parser and writer are not
 * exercised. */
#include "unity.h"

#include "support.h"
#include "plan.h"

#include <string.h>
#include <stdio.h>

static void testSpawnRowParse( void ) {
	const char *path = "/tmp/puffling-spawn-row.tas";
	FILE *f = fopen( path, "w" );
	plan p;
	TEST_ASSERT_NOT_NULL( f );
	fputs( "spawn 1.5 2.5 3.5 90 100 200 0 1 4 2 0 1 7 12 34\n", f );
	fputs( "input 2 127 0 0 45 0\n", f );
	fclose( f );
	p = planParse( path );
	TEST_ASSERT_TRUE( p.hasSpawnOverride );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 1.5, ( double ) p.spawnOrigin[0] );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 3.5, ( double ) p.spawnOrigin[2] );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 200.0, ( double ) p.spawnVelocity[1] );
	TEST_ASSERT_TRUE( p.spawnHaste );
	TEST_ASSERT_EQUAL_INT( 4, p.spawnJumpTime );
	TEST_ASSERT_EQUAL_INT( 2, p.spawnFlags );
	TEST_ASSERT_EQUAL_INT( 12, p.spawnStartStep );
	TEST_ASSERT_EQUAL_INT( 34, p.spawnSteps );
	TEST_ASSERT_EQUAL_INT( 1, p.count );
	planFree( &p );
	remove( path );
}

static void testRampInterpolation( void ) {
	planRow r;
	simCmd cmd;

	memset( &r, 0, sizeof( r ) );
	r.ticks = 5;
	r.ramp = 1;
	r.f0 = 0.0f;
	r.f1 = 127.0f;
	r.r0 = 127.0f;
	r.r1 = -127.0f;
	r.u0 = 0.0f;
	r.u1 = 127.0f;
	r.yaw0 = 0.0f;
	r.yaw1 = 90.0f;
	r.pitch0 = -45.0f;
	r.pitch1 = 45.0f;

	planRowCmd( &r, 0, &cmd );
	TEST_ASSERT_EQUAL_INT( 0, cmd.forward );
	TEST_ASSERT_EQUAL_INT( 127, cmd.right );
	TEST_ASSERT_EQUAL_INT( 0, cmd.up );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 0.0, ( double ) cmd.yaw );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, -45.0, ( double ) cmd.pitch );
	TEST_ASSERT_EQUAL_INT( 0, cmd.attack );
	TEST_ASSERT_EQUAL_INT( 0, cmd.weapon );

	planRowCmd( &r, 1, &cmd );
	TEST_ASSERT_EQUAL_INT( 32, cmd.forward );
	TEST_ASSERT_EQUAL_INT( 64, cmd.right );
	TEST_ASSERT_EQUAL_INT( 32, cmd.up );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 22.5, ( double ) cmd.yaw );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, -22.5, ( double ) cmd.pitch );

	planRowCmd( &r, 2, &cmd );
	TEST_ASSERT_EQUAL_INT( 64, cmd.forward );
	TEST_ASSERT_EQUAL_INT( 0, cmd.right );
	TEST_ASSERT_EQUAL_INT( 64, cmd.up );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 45.0, ( double ) cmd.yaw );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 0.0, ( double ) cmd.pitch );

	planRowCmd( &r, 3, &cmd );
	TEST_ASSERT_EQUAL_INT( 95, cmd.forward );
	TEST_ASSERT_EQUAL_INT( -64, cmd.right );
	TEST_ASSERT_EQUAL_INT( 95, cmd.up );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 67.5, ( double ) cmd.yaw );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 22.5, ( double ) cmd.pitch );

	planRowCmd( &r, 4, &cmd );
	TEST_ASSERT_EQUAL_INT( 127, cmd.forward );
	TEST_ASSERT_EQUAL_INT( -127, cmd.right );
	TEST_ASSERT_EQUAL_INT( 127, cmd.up );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 90.0, ( double ) cmd.yaw );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 45.0, ( double ) cmd.pitch );

	/* one tick means fraction zero: the row's start values */
	r.ticks = 1;
	planRowCmd( &r, 0, &cmd );
	TEST_ASSERT_EQUAL_INT( 0, cmd.forward );
	TEST_ASSERT_EQUAL_INT( 127, cmd.right );
	TEST_ASSERT_EQUAL_INT( 0, cmd.up );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 0.0, ( double ) cmd.yaw );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, -45.0, ( double ) cmd.pitch );

	/* endpoints are hit exactly even when both are the same */
	r.ticks = 3;
	r.f0 = 127.0f;
	r.f1 = 127.0f;
	planRowCmd( &r, 0, &cmd );
	TEST_ASSERT_EQUAL_INT( 127, cmd.forward );
	planRowCmd( &r, 2, &cmd );
	TEST_ASSERT_EQUAL_INT( 127, cmd.forward );
}

static void testRowCommands( void ) {
	plan p;
	simCmd cmd;

	memset( &p, 0, sizeof( p ) );
	planPush( &p, 3, 127, 0, 0, 10.0f, -10.0f, 0 );
	TEST_ASSERT_EQUAL_INT( 1, p.count );
	TEST_ASSERT_EQUAL_INT( 3, p.rows[0].ticks );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 127.0, ( double ) p.rows[0].f0 );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 0.0, ( double ) p.rows[0].r0 );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 10.0, ( double ) p.rows[0].yaw0 );
	planRowCmd( &p.rows[0], 2, &cmd );
	TEST_ASSERT_EQUAL_INT( 127, cmd.forward );
	TEST_ASSERT_EQUAL_INT( 0, cmd.right );
	TEST_ASSERT_EQUAL_INT( 0, cmd.up );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 10.0, ( double ) cmd.yaw );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, -10.0, ( double ) cmd.pitch );
	TEST_ASSERT_EQUAL_INT( 0, cmd.attack );
	TEST_ASSERT_EQUAL_INT( 0, cmd.weapon );

	planPushW( &p, 1, 0, -127, 5, 20.0f, 0.0f, 1, 7 );
	TEST_ASSERT_EQUAL_INT( 2, p.count );
	planRowCmd( &p.rows[1], 0, &cmd );
	TEST_ASSERT_EQUAL_INT( 0, cmd.forward );
	TEST_ASSERT_EQUAL_INT( -127, cmd.right );
	TEST_ASSERT_EQUAL_INT( 5, cmd.up );
	TEST_ASSERT_EQUAL_INT( 1, cmd.attack );
	TEST_ASSERT_EQUAL_INT( 7, cmd.weapon );

	planPushRamp( &p, 5, 0, 127, 127, -127, 0, 127,
		0.0f, 90.0f, -45.0f, 45.0f );
	TEST_ASSERT_EQUAL_INT( 3, p.count );
	TEST_ASSERT_EQUAL_INT( 1, p.rows[2].ramp );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 127.0, ( double ) p.rows[2].f1 );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, -127.0, ( double ) p.rows[2].r1 );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 90.0, ( double ) p.rows[2].yaw1 );
	planRowCmd( &p.rows[2], 4, &cmd );
	TEST_ASSERT_EQUAL_INT( 127, cmd.forward );
	TEST_ASSERT_EQUAL_INT( -127, cmd.right );
	TEST_ASSERT_EQUAL_INT( 127, cmd.up );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 90.0, ( double ) cmd.yaw );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 45.0, ( double ) cmd.pitch );
	TEST_ASSERT_EQUAL_INT( 0, cmd.attack );
	TEST_ASSERT_EQUAL_INT( 0, cmd.weapon );

	planFree( &p );
	TEST_ASSERT_EQUAL_INT( 0, p.count );
	TEST_ASSERT_NULL( p.rows );

	TEST_ASSERT_EQUAL_INT( 0, planRoundMove( 0.49f ) );
	TEST_ASSERT_EQUAL_INT( 1, planRoundMove( 0.5f ) );
	TEST_ASSERT_EQUAL_INT( 0, planRoundMove( -0.49f ) );
	TEST_ASSERT_EQUAL_INT( -1, planRoundMove( -0.5f ) );
	TEST_ASSERT_EQUAL_INT( 3, planRoundMove( 2.5f ) );
	TEST_ASSERT_EQUAL_INT( -3, planRoundMove( -2.5f ) );
	TEST_ASSERT_EQUAL_INT( 127, planRoundMove( 127.0f ) );
}

void testPlan( void ) {
	RUN_TEST( testRampInterpolation );
	RUN_TEST( testRowCommands );
	RUN_TEST( testSpawnRowParse );
}
