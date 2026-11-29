/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Plan interpolation, command channels and replay-exact serialization. */
#include "unity.h"

#include "support.h"
#include "plan.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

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

static void testExactRoundTrip( void ) {
	char path[] = "/tmp/puffling-plan-XXXXXX";
	int fd = mkstemp( path );
	plan p = { 0 }, q;
	simCmd before, after;
	TEST_ASSERT_TRUE( fd >= 0 );
	close( fd );
	p.hasSpawnOverride = qtrue;
	VectorSet( p.spawnOrigin, 1.234567f, -2.345678f, 3.456789f );
	VectorSet( p.spawnVelocity, 1234.5678f, -98.76543f, 0.0001234f );
	p.spawnYaw = 0.00545f;
	p.spawnHaste = qtrue;
	p.spawnJumpTime = 376;
	p.spawnFlags = 32;
	p.spawnPmTime = 250;
	p.spawnGround = 1;
	p.spawnStarted = 1;
	p.spawnStartStep = 344;
	p.spawnSteps = 740;
	/* Four-decimal output would cross the first ANGLE2SHORT boundary. */
	planPushW( &p, 1, 127, -127, 127, 0.00545f, -0.00545f, 1, 5 );
	planPushRamp( &p, 9, 0, 127, 127, -127, 0, 127,
		0.00545f, 0.1234567f, -0.00545f, -0.1234567f );
	planWriteExact( &p, path );
	q = planParse( path );
	unlink( path );
	TEST_ASSERT_EQUAL_INT( p.count, q.count );
	for ( int i = 0; i < 3; i++ ) {
		TEST_ASSERT_EQUAL_FLOAT( p.spawnOrigin[i], q.spawnOrigin[i] );
		TEST_ASSERT_EQUAL_FLOAT( p.spawnVelocity[i], q.spawnVelocity[i] );
	}
	TEST_ASSERT_EQUAL_FLOAT( p.spawnYaw, q.spawnYaw );
	TEST_ASSERT_EQUAL_INT( p.spawnHaste, q.spawnHaste );
	TEST_ASSERT_EQUAL_INT( p.spawnJumpTime, q.spawnJumpTime );
	TEST_ASSERT_EQUAL_INT( p.spawnFlags, q.spawnFlags );
	TEST_ASSERT_EQUAL_INT( p.spawnPmTime, q.spawnPmTime );
	TEST_ASSERT_EQUAL_INT( p.spawnGround, q.spawnGround );
	TEST_ASSERT_EQUAL_INT( p.spawnStarted, q.spawnStarted );
	TEST_ASSERT_EQUAL_INT( p.spawnStartStep, q.spawnStartStep );
	TEST_ASSERT_EQUAL_INT( p.spawnSteps, q.spawnSteps );
	for ( int i = 0; i < p.count; i++ ) {
		for ( int k = 0; k < p.rows[i].ticks; k++ ) {
			planRowCmd( &p.rows[i], k, &before );
			planRowCmd( &q.rows[i], k, &after );
			TEST_ASSERT_EQUAL_FLOAT( before.yaw, after.yaw );
			TEST_ASSERT_EQUAL_FLOAT( before.pitch, after.pitch );
			TEST_ASSERT_EQUAL_INT( ANGLE2SHORT( before.yaw ), ANGLE2SHORT( after.yaw ) );
			TEST_ASSERT_EQUAL_INT( before.forward, after.forward );
			TEST_ASSERT_EQUAL_INT( before.right, after.right );
			TEST_ASSERT_EQUAL_INT( before.up, after.up );
			TEST_ASSERT_EQUAL_INT( before.attack, after.attack );
			TEST_ASSERT_EQUAL_INT( before.weapon, after.weapon );
		}
	}
	planFree( &p );
	planFree( &q );
}
/* A written plan records the replay switches and gravity it was made
 * under, and a file without the marker is a legacy plan. */
static void testEnvHeader( void ) {
	char path[] = "/tmp/puffling-env-XXXXXX";
	int fd = mkstemp( path );
	plan p = { 0 };
	planEnv e;
	char sig[256];
	FILE *f;
	TEST_ASSERT_TRUE( fd >= 0 );
	close( fd );
	setenv( "PUFFLING_RAMP_JUMP", "1", 1 );
	setenv( "PUFFLING_POWERUPS", "1", 1 );
	planGravity = 750;
	planPush( &p, 2, 127, 0, 0, 1.0f, 0.0f, 0 );
	planWriteExact( &p, path );
	unsetenv( "PUFFLING_RAMP_JUMP" );
	unsetenv( "PUFFLING_POWERUPS" );
	planGravity = 800;
	TEST_ASSERT_TRUE( planEnvRead( path, &e ) );
	TEST_ASSERT_TRUE( e.recorded );
	TEST_ASSERT_EQUAL_INT( 750, e.gravity );
	TEST_ASSERT_EQUAL_STRING( "1", e.values[0] );   /* PUFFLING_POWERUPS */
	TEST_ASSERT_EQUAL_STRING( "1", e.values[3] );   /* PUFFLING_RAMP_JUMP */
	TEST_ASSERT_NULL( e.values[1] );
	/* the archive key leaves the hop-controller switches out */
	planEnvSignature( &e, sig, sizeof( sig ) );
	TEST_ASSERT_EQUAL_STRING( "PUFFLING_POWERUPS=1;g750", sig );
	{
		/* the rows still parse; the header is comments */
		plan q = planParse( path );
		TEST_ASSERT_EQUAL_INT( 1, q.count );
		planFree( &q );
	}
	f = fopen( path, "w" );
	fprintf( f, "input 1 127 0 0 0 0\n" );
	fclose( f );
	TEST_ASSERT_TRUE( planEnvRead( path, &e ) );
	TEST_ASSERT_FALSE( e.recorded );
	TEST_ASSERT_EQUAL_INT( 800, e.gravity );
	unlink( path );
	planFree( &p );
}

void testPlan( void ) {
	RUN_TEST( testEnvHeader );
	RUN_TEST( testRampInterpolation );
	RUN_TEST( testRowCommands );
	RUN_TEST( testExactRoundTrip );
}
