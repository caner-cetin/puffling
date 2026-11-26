/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The follower's pure rules: the line cost and its tracks, the terminal
 * score, the duplicate key, the candidate set and the acceptance
 * thresholds. The pmove loop in follow.c is not exercised. */
#include "unity.h"

#include "support.h"
#include "followcost.h"
#include "cpmact.h"

#include <math.h>
#include <string.h>

static followPt lineAt( float x, float y, float z, float vx, float vy,
	float vz, float dx, float dy ) {
	followPt t;
	memset( &t, 0, sizeof( t ) );
	t.x = x; t.y = y; t.z = z;
	t.vx = vx; t.vy = vy; t.vz = vz;
	t.dx = dx; t.dy = dy;
	return t;
}

static void testCostTerms( void ) {
	followSegment cfg;
	followPt t = lineAt( 0, 0, 0, 0, 0, 0, 1, 0 );
	simPlayer p;
	float cost, pos, vel;

	testFollowConfig( &cfg );
	cfg.crossWeight = 2.0f;
	cfg.alongWeight = 5.0f;
	cfg.posZWeight = 7.0f;
	cfg.velWeight = 3.0f;
	cfg.velCrossWeight = 11.0f;
	cfg.velZWeight = 13.0f;

	testPlayer( &p, 3, 4, 0, 0, 0, 0, 320, 0 );
	cost = followCost( &t, &p, &cfg, &pos, &vel );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 23.0, ( double ) cost );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 5.0, ( double ) pos );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0, ( double ) vel );

	/* height adds posZWeight per unit and is part of the reported
	 * position error */
	testPlayer( &p, 3, 4, 2, 0, 0, 0, 320, 0 );
	cost = followCost( &t, &p, &cfg, &pos, &vel );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 37.0, ( double ) cost );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 7.0, ( double ) pos );

	/* velocity terms are separate: along, cross and vertical */
	testPlayer( &p, 0, 0, 0, 10, 0, 0, 320, 0 );
	cost = followCost( &t, &p, &cfg, NULL, NULL );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 30.0, ( double ) cost );
	testPlayer( &p, 0, 0, 0, 0, 10, 0, 320, 0 );
	cost = followCost( &t, &p, &cfg, NULL, NULL );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 110.0, ( double ) cost );
	testPlayer( &p, 0, 0, 0, 0, 0, 2, 320, 0 );
	cost = followCost( &t, &p, &cfg, &pos, &vel );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 26.0, ( double ) cost );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0, ( double ) pos );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0, ( double ) vel );

	/* reported velocity is horizontal only */
	testPlayer( &p, 0, 0, 0, 3, 4, 12, 320, 0 );
	cost = followCost( &t, &p, &cfg, &pos, &vel );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 5.0, ( double ) vel );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0, ( double ) pos );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0 + 9.0 + 44.0 + 156.0,
		( double ) cost );
}

static void testCostCorrectionAndMonotonicity( void ) {
	followSegment cfg;
	followPt t = lineAt( 0, 0, 0, 0, 0, 0, 1, 0 );
	simPlayer p;
	float base, corrected, dead, last;
	int i;

	testFollowConfig( &cfg );
	cfg.crossWeight = 1.0f;
	cfg.alongWeight = 1.0f;
	cfg.posZWeight = 1.0f;
	cfg.velCrossWeight = 1.0f;
	cfg.velWeight = 1.0f;
	cfg.velZWeight = 1.0f;
	cfg.crossTime = 2.0f;
	cfg.crossDeadzone = 2.0f;

	/* 10 units sideways: 8 after the deadzone, so the wanted cross
	 * velocity is 4 ups toward the line */
	testPlayer( &p, 0, 10, 0, 0, 0, 0, 320, 0 );
	base = followCost( &t, &p, &cfg, NULL, NULL );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 14.0, ( double ) base );
	testPlayer( &p, 0, 10, 0, 0, -4, 0, 320, 0 );
	corrected = followCost( &t, &p, &cfg, NULL, NULL );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 10.0, ( double ) corrected );
	TEST_ASSERT_TRUE( corrected < base );

	/* inside the deadzone no correction is wanted */
	testPlayer( &p, 0, 1, 0, 0, 0, 0, 320, 0 );
	dead = followCost( &t, &p, &cfg, NULL, NULL );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 1.0, ( double ) dead );

	/* each term grows with its error and only with its error */
	last = -1.0f;
	for ( i = 0; i <= 20; i += 10 ) {
		float cost;
		testPlayer( &p, ( float ) i, 0, 0, 0, 0, 0, 320, 0 );
		cost = followCost( &t, &p, &cfg, NULL, NULL );
		TEST_ASSERT_TRUE( cost > last );
		last = cost;
	}
	last = -1.0f;
	for ( i = 0; i <= 20; i += 10 ) {
		float cost;
		testPlayer( &p, 0, 0, ( float ) i, 0, 0, 0, 320, 0 );
		cost = followCost( &t, &p, &cfg, NULL, NULL );
		TEST_ASSERT_TRUE( cost > last );
		last = cost;
	}
	last = -1.0f;
	for ( i = 0; i <= 20; i += 10 ) {
		float cost;
		testPlayer( &p, 0, 0, 0, ( float ) i, 0, 0, 320, 0 );
		cost = followCost( &t, &p, &cfg, NULL, NULL );
		TEST_ASSERT_TRUE( cost > last );
		last = cost;
	}
	/* the same state always scores the same */
	testPlayer( &p, 7, -3, 2, 5, -6, 1, 320, 0 );
	base = followCost( &t, &p, &cfg, NULL, NULL );
	TEST_ASSERT_DOUBLE_WITHIN( 0.0, ( double ) base,
		( double ) followCost( &t, &p, &cfg, NULL, NULL ) );
}

static void testEndCostAndTermKey( void ) {
	followPt end = lineAt( 0, 0, 0, 0, 0, 0, 1, 0 );
	simPlayer p;
	long long key;

	testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 0 );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 0.0, ( double ) followEndCost( &p, &end ) );
	testPlayer( &p, 3, 4, 0, 0, 0, 0, 320, 0 );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 5.0, ( double ) followEndCost( &p, &end ) );
	testPlayer( &p, 3, 4, 1, 0, 0, 0, 320, 0 );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 9.0, ( double ) followEndCost( &p, &end ) );
	testPlayer( &p, 3, 4, 1, 20, 0, 0, 320, 0 );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 10.0, ( double ) followEndCost( &p, &end ) );
	testPlayer( &p, 3, 4, 1, 0, 0, 2, 320, 0 );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 10.0, ( double ) followEndCost( &p, &end ) );
	p.dead = qtrue;
	TEST_ASSERT_TRUE( followEndCost( &p, &end ) > 1.0e17f );

	testPlayer( &p, 100, 50, 10, 30, 0, 0, 320, 0 );
	key = followTermKey( &p );
	TEST_ASSERT_TRUE( key == followTermKey( &p ) );
	testPlayer( &p, 101, 50, 10, 30, 0, 0, 320, 0 );
	TEST_ASSERT_TRUE( key == followTermKey( &p ) );
	testPlayer( &p, 103, 50, 10, 30, 0, 0, 320, 0 );
	TEST_ASSERT_TRUE( key != followTermKey( &p ) );
	testPlayer( &p, 100, 153, 10, 30, 0, 0, 320, 0 );
	TEST_ASSERT_TRUE( key != followTermKey( &p ) );
	testPlayer( &p, 100, 50, 13, 30, 0, 0, 320, 0 );
	TEST_ASSERT_TRUE( key != followTermKey( &p ) );
	testPlayer( &p, 100, 50, 10, 34, 0, 0, 320, 0 );
	TEST_ASSERT_TRUE( key != followTermKey( &p ) );
	testPlayer( &p, 100, 50, 10, 30, 0, 0, 320, 1 );
	TEST_ASSERT_TRUE( key != followTermKey( &p ) );
	testPlayer( &p, 100, 50, 10, 30, 0, 0, 320, 0 );
	p.ps.stats[SIM_STAT_JUMPTIME] = 100;
	TEST_ASSERT_TRUE( key == followTermKey( &p ) );
}

static void testSegmentRules( void ) {
	followSegment cfg;
	simPlayer p;
	followCand c;
	followPt a, b;
	int f, r;

	testFollowConfig( &cfg );
	cfg.clampPenalty = 7.0f;
	cfg.failPos = 10.0f;
	cfg.failVel = 20.0f;

	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 0.0, ( double ) followWishYaw( 0.0f, 127, 0 ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, -45.0, ( double ) followWishYaw( 0.0f, 127, -127 ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 45.0, ( double ) followWishYaw( 0.0f, 127, 127 ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, -90.0, ( double ) followWishYaw( 0.0f, 0, -127 ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-5, 90.0, ( double ) followWishYaw( 0.0f, 0, 127 ) );

	TEST_ASSERT_EQUAL_INT( ANGLE2SHORT( 90.0f ), ANGLE2SHORT( followYawStep( 90.0f ) ) );
	TEST_ASSERT_EQUAL_INT( ANGLE2SHORT( -0.5f ) & 0xffff,
		ANGLE2SHORT( followYawStep( -0.5f ) ) );
	TEST_ASSERT_DOUBLE_WITHIN( 360.0 / 65536.0, 0.0,
		( double ) ( followYawStep( 90.0f ) - 90.0f ) );

	testPlayer( &p, 0, 0, 0, 100, 0, 0, 320, 0 );
	c.forward = 0;
	c.right = -127;
	c.up = 0;
	c.yaw = cpmActStrafeYaw( &p.ps, 1, 0.0f );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 7.0,
		( double ) followClampPenalty( &cfg, &p.ps, &c ) );
	c.yaw = 0.0f;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 0.0,
		( double ) followClampPenalty( &cfg, &p.ps, &c ) );
	c.forward = 127;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 0.0,
		( double ) followClampPenalty( &cfg, &p.ps, &c ) );
	c.forward = 0;
	c.yaw = cpmActStrafeYaw( &p.ps, 1, 0.0f );
	testPlayer( &p, 0, 0, 0, 700, 0, 0, 320, 0 );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 0.0,
		( double ) followClampPenalty( &cfg, &p.ps, &c ) );

	TEST_ASSERT_TRUE( !followTickFailed( &cfg, 10.0f, 20.0f ) );
	TEST_ASSERT_TRUE( followTickFailed( &cfg, 10.001f, 0.0f ) );
	TEST_ASSERT_TRUE( followTickFailed( &cfg, 0.0f, 20.001f ) );

	a = lineAt( 0, 0, 0, 0, 0, 0, 1, 0 );
	b = lineAt( 10, 0, 0, 0, 0, 0, 1, 0 );
	testPlayer( &p, 6, 0, 0, 0, 0, 0, 320, 0 );
	TEST_ASSERT_TRUE( followTargetAdvance( &a, &b, &p, 0, 5.0f ) );
	testPlayer( &p, 4, 0, 0, 0, 0, 0, 320, 0 );
	TEST_ASSERT_TRUE( !followTargetAdvance( &a, &b, &p, 0, 5.0f ) );
	TEST_ASSERT_TRUE( followTargetAdvance( &a, &b, &p, 1, 5.0f ) );
	TEST_ASSERT_TRUE( !followTargetAdvance( &a, &b, &p, 1, 3.0f ) );

	/* candidate sets: the air set has the pure side strafe and the
	 * diagonal on both sides; the ground set presses jump only when the
	 * line asks for it */
	{
		followPt t = lineAt( 1000, 0, 0, 320, 0, 0, 1, 0 );
		followCand cands[FOLLOW_MAX_CAND];
		int n, i, j, hasSide = 0, hasDiag = 0, hasUp = 0;
		testPlayer( &p, 0, 0, 0, 320, 0, 0, 320, 0 );
		n = followCandidates( &p, &t, cands, FOLLOW_MAX_CAND );
		TEST_ASSERT_TRUE( n > 0 );
		TEST_ASSERT_TRUE( n < FOLLOW_MAX_CAND );
		for ( i = 0; i < n; i++ ) {
			if ( cands[i].forward == 0 && cands[i].right != 0 ) hasSide = 1;
			if ( cands[i].forward == 127 && cands[i].right != 0 ) hasDiag = 1;
			for ( j = 0; j < i; j++ )
				TEST_ASSERT_TRUE( !( cands[i].forward == cands[j].forward
					&& cands[i].right == cands[j].right
					&& cands[i].up == cands[j].up
					&& ANGLE2SHORT( cands[i].yaw ) == ANGLE2SHORT( cands[j].yaw ) ) );
		}
		TEST_ASSERT_TRUE( hasSide );
		TEST_ASSERT_TRUE( hasDiag );

		testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 1 );
		n = followCandidates( &p, &t, cands, FOLLOW_MAX_CAND );
		for ( i = 0; i < n; i++ )
			if ( cands[i].up == 127 ) hasUp = 1;
		TEST_ASSERT_TRUE( !hasUp );
		t.z = 100.0f;
		n = followCandidates( &p, &t, cands, FOLLOW_MAX_CAND );
		for ( i = 0; i < n; i++ )
			if ( cands[i].up == 127 ) hasUp = 1;
		TEST_ASSERT_TRUE( hasUp );

		/* a small cap is respected and still returns distinct rows */
		n = followCandidates( &p, &t, cands, 3 );
		TEST_ASSERT_EQUAL_INT( 3, n );
		for ( i = 0; i < n; i++ )
			for ( j = 0; j < i; j++ )
				TEST_ASSERT_TRUE( !( cands[i].forward == cands[j].forward
					&& cands[i].right == cands[j].right
					&& cands[i].up == cands[j].up
					&& ANGLE2SHORT( cands[i].yaw ) == ANGLE2SHORT( cands[j].yaw ) ) );

		TEST_ASSERT_DOUBLE_WITHIN( 0.0,
			( double ) searchAnalyticYaw( &p.ps, 1, 0.0f ),
			( double ) searchAnalyticYaw( &p.ps, 1, 0.0f ) );
		searchAirKeys( 1, &f, &r );
		TEST_ASSERT_EQUAL_INT( 0, f );
		TEST_ASSERT_EQUAL_INT( -127, r );
		searchAirKeys( -1, &f, &r );
		TEST_ASSERT_EQUAL_INT( 0, f );
		TEST_ASSERT_EQUAL_INT( 127, r );
	}
}

void testFollow( void ) {
	RUN_TEST( testCostTerms );
	RUN_TEST( testCostCorrectionAndMonotonicity );
	RUN_TEST( testEndCostAndTermKey );
	RUN_TEST( testSegmentRules );
}
