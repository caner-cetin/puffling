/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The search's pure arithmetic: gate and windup scoring, the beam and
 * lattice bucket keys, the contact thresholds, the slope redirect and the
 * snapped yaw. No world is loaded. */
#include "unity.h"

#include "support.h"
#include "beamlogic.h"
#include "contactclass.h"
#include "latticekey.h"
#include "cpmact.h"

#include <math.h>
#include <string.h>

static void testGateScoring( void ) {
	beamCfg cfg;
	simPlayer p;
	float gates[2][2] = { { 300.0f, 400.0f }, { 300.0f, 400.0f } };

	testBeamConfig( &cfg );
	cfg.gateCount = 2;
	cfg.gates = gates;
	testPlayer( &p, 0, 0, 0, 100, 0, 0, 320, 0 );

	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 500.0,
		( double ) searchGateDistance( &p, 0, &cfg ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, -500.0 + 50.0,
		( double ) searchNodeScore( &p, 0, qfalse, &cfg ) );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 10000.0 - 500.0 + 50.0,
		( double ) searchNodeScore( &p, 1, qfalse, &cfg ) );
	/* past the last gate the pre-start chase scores pure speed */
	cfg.speedPastGates = qtrue;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-2, 1.0e5 + 1600.0,
		( double ) searchNodeScore( &p, 2, qfalse, &cfg ) );
	cfg.speedPastGates = qfalse;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 20000.0 - 500.0 + 400.0,
		( double ) searchNodeScore( &p, 2, qfalse, &cfg ) );

	cfg.gateCount = 0;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 25.0,
		( double ) searchNodeScore( &p, 0, qfalse, &cfg ) );

	testPlayer( &p, 100, 50, 10, 0, 0, 0, 320, 0 );
	p.finishStep = 10;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-2, 1.0e8 - 80.0,
		( double ) searchNodeScore( &p, 0, qtrue, &cfg ) );
	p.dead = qtrue;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-3, -1.0e9,
		( double ) searchNodeScore( &p, 0, qfalse, &cfg ) );

	/* gate advance: a later gate inside the radius wins, so a corner
	 * cut skips the ones it missed; the radius is strict at 140 */
	{
		float many[3][2] = { { 1000.0f, 0.0f }, { 500.0f, 0.0f }, { 0.0f, 0.0f } };
		beamCfg gatesCfg;
		simPlayer q;
		testBeamConfig( &gatesCfg );
		gatesCfg.gateCount = 3;
		gatesCfg.gates = many;
		testPlayer( &q, 20, 0, 0, 0, 0, 0, 320, 0 );
		TEST_ASSERT_EQUAL_INT( 3, searchAdvanceGates( &gatesCfg, 0, &q.ps ) );
		testPlayer( &q, 141, 0, 0, 0, 0, 0, 320, 0 );
		TEST_ASSERT_EQUAL_INT( 0, searchAdvanceGates( &gatesCfg, 0, &q.ps ) );
		testPlayer( &q, 861, 0, 0, 0, 0, 0, 320, 0 );
		TEST_ASSERT_EQUAL_INT( 1, searchAdvanceGates( &gatesCfg, 0, &q.ps ) );
		testPlayer( &q, 0, 0, 0, 0, 0, 0, 320, 1 );
		gatesCfg.groundedGates = qtrue;
		TEST_ASSERT_EQUAL_INT( 3, searchAdvanceGates( &gatesCfg, 0, &q.ps ) );
		testPlayer( &q, 0, 0, 0, 0, 0, 0, 320, 0 );
		TEST_ASSERT_EQUAL_INT( 0, searchAdvanceGates( &gatesCfg, 0, &q.ps ) );
	}
}

static void testWindupScoring( void ) {
	beamCfg cfg;
	simPlayer p;
	float gates[1][2] = { { 0.0f, 500.0f } };

	testBeamConfig( &cfg );
	cfg.gateCount = 1;
	cfg.gates = gates;
	cfg.dir[0] = 1.0f;

	/* fast crossing already facing down the course: gate points plus a
	 * crossing bonus, then distance and speed */
	testPlayer( &p, 0, 0, 0, 400, 0, 0, 320, 0 );
	p.started = qtrue;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-3, 5000.0 - 500.0 + 200.0,
		( double ) searchNodeScore( &p, 0, qfalse, &cfg ) );

	/* wrong way on the dodge line is punished */
	testPlayer( &p, 0, 0, 0, -400, 0, 0, 320, 0 );
	p.started = qtrue;
	cfg.dodgeLine = qtrue;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-3, -5000.0 - 500.0 + 200.0,
		( double ) searchNodeScore( &p, 0, qfalse, &cfg ) );
	cfg.dodgeLine = qfalse;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-3, -500.0 + 200.0,
		( double ) searchNodeScore( &p, 0, qfalse, &cfg ) );

	/* a slow touch is not a crossing bonus, even on the dodge line */
	testPlayer( &p, 0, 0, 0, 300, 0, 0, 320, 0 );
	p.started = qtrue;
	cfg.dodgeLine = qtrue;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-3, -5000.0 - 500.0 + 150.0,
		( double ) searchNodeScore( &p, 0, qfalse, &cfg ) );

	/* grounded gates never take the dodge branch */
	testPlayer( &p, 0, 0, 0, 400, 0, 0, 320, 0 );
	p.started = qtrue;
	cfg.groundedGates = qtrue;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-3, -500.0 + 200.0,
		( double ) searchNodeScore( &p, 0, qfalse, &cfg ) );

	/* the cross-handover aim scores velocity toward the corner */
	{
		float aim[2] = { 100.0f, 0.0f };
		cfg.groundedGates = qfalse;
		cfg.crossHandover = qtrue;
		cfg.hasCrossAim = qtrue;
		cfg.crossAim[0] = aim[0];
		cfg.crossAim[1] = aim[1];
		testPlayer( &p, 0, 0, 0, 10, 0, 0, 320, 0 );
		TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 40.0,
			( double ) searchNodeScore( &p, 0, qfalse, &cfg ) );
		testPlayer( &p, 0, 0, 0, 0, 10, 0, 320, 0 );
		TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0,
			( double ) searchNodeScore( &p, 0, qfalse, &cfg ) );
		testPlayer( &p, 100, 0, 0, 10, 0, 0, 320, 0 );
		TEST_ASSERT_DOUBLE_WITHIN( 1e-4, 0.0,
			( double ) searchNodeScore( &p, 0, qfalse, &cfg ) );
	}
}

static void testBeamBucketKey( void ) {
	beamCfg cfg;
	simPlayer p;

	testBeamConfig( &cfg );
	cfg.gateCount = 0;

	/* origin 96 along dir: floor(96/48) = 2, shifted 20 */
	testPlayer( &p, 96, 0, 0, 0, 0, 0, 320, 0 );
	TEST_ASSERT_EQUAL_INT( ( int ) ( 2 << 20 ), ( int ) searchBucketKey( &p, 0, &cfg ) );
	testPlayer( &p, 100, 0, 0, 0, 0, 0, 320, 0 );
	TEST_ASSERT_EQUAL_INT( ( int ) ( 2 << 20 ), ( int ) searchBucketKey( &p, 0, &cfg ) );
	testPlayer( &p, 143, 0, 0, 0, 0, 0, 320, 0 );
	TEST_ASSERT_EQUAL_INT( ( int ) ( 2 << 20 ), ( int ) searchBucketKey( &p, 0, &cfg ) );
	testPlayer( &p, 144, 0, 0, 0, 0, 0, 320, 0 );
	TEST_ASSERT_EQUAL_INT( ( int ) ( 3 << 20 ), ( int ) searchBucketKey( &p, 0, &cfg ) );

	/* speed buckets at 32 and heading buckets at 22.5 degrees */
	testPlayer( &p, 96, 0, 0, 32, 0, 0, 320, 0 );
	TEST_ASSERT_EQUAL_INT( ( int ) ( ( 2 << 20 ) + ( 1 << 8 ) ),
		( int ) searchBucketKey( &p, 0, &cfg ) );
	testPlayer( &p, 96, 0, 0, 0, 32, 0, 320, 0 );
	TEST_ASSERT_EQUAL_INT( ( int ) ( ( 2 << 20 ) + ( 1 << 8 ) + ( 4 << 2 ) ),
		( int ) searchBucketKey( &p, 0, &cfg ) );
	testPlayer( &p, 96, 0, 0, 0, 0, 0, 320, 1 );
	TEST_ASSERT_EQUAL_INT( ( int ) ( ( 2 << 20 ) + 1 ),
		( int ) searchBucketKey( &p, 0, &cfg ) );

	/* the gate form packs gate index, distance, speed and ground */
	{
		float gates[1][2] = { { 1000.0f, 0.0f } };
		cfg.gateCount = 1;
		cfg.gates = gates;
		testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 0 );
		TEST_ASSERT_EQUAL_INT( ( int ) ( ( ( 0 << 13 ) + 15 ) << 10 ),
			( int ) searchBucketKey( &p, 0, &cfg ) );
		TEST_ASSERT_EQUAL_INT( ( int ) ( ( ( 1 << 13 ) + 15 ) << 10 ),
			( int ) searchBucketKey( &p, 1, &cfg ) );
		gates[0][0] = 63.0f;
		TEST_ASSERT_EQUAL_INT( 0, ( int ) searchBucketKey( &p, 0, &cfg ) );
		gates[0][0] = 64.0f;
		TEST_ASSERT_EQUAL_INT( 1 << 10, ( int ) searchBucketKey( &p, 0, &cfg ) );
		testPlayer( &p, 0, 0, 0, 32, 0, 0, 320, 0 );
		TEST_ASSERT_EQUAL_INT( ( 1 << 10 ) + ( 1 << 2 ),
			( int ) searchBucketKey( &p, 0, &cfg ) );
	}
}

static void testLatticeBucketKey( void ) {
	simPlayer p;
	uint64_t key;
	const uint64_t base = ( uint64_t ) 32768 << 48;

	testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 0 );
	key = latticeStateKey( 0.0f, 0.0f, &p, 1.0f );
	TEST_ASSERT_EQUAL_UINT64( base, key );
	TEST_ASSERT_EQUAL_UINT64( key, latticeStateKey( 0.0f, 0.0f, &p, 1.0f ) );

	testPlayer( &p, 0, 0, 0, 64, 0, 0, 320, 0 );
	TEST_ASSERT_EQUAL_UINT64( base | ( ( uint64_t ) 1 << 30 ),
		latticeStateKey( 0.0f, 0.0f, &p, 1.0f ) );
	testPlayer( &p, 0, 0, 0, 0, 64, 0, 320, 0 );
	TEST_ASSERT_EQUAL_UINT64( base | ( ( uint64_t ) 1 << 30 ) | ( ( uint64_t ) 4 << 24 ),
		latticeStateKey( 0.0f, 0.0f, &p, 1.0f ) );
	testPlayer( &p, 0, 0, 0, 2.0f * cosf( 22.5f * ( float ) M_PI / 180.0f ),
		2.0f * sinf( 22.5f * ( float ) M_PI / 180.0f ), 0, 320, 0 );
	TEST_ASSERT_EQUAL_UINT64( base | ( ( uint64_t ) 1 << 24 ),
		latticeStateKey( 0.0f, 0.0f, &p, 1.0f ) );
	testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 0 );
	TEST_ASSERT_EQUAL_UINT64( base | ( ( uint64_t ) 1 << 38 ),
		latticeStateKey( 0.0f, 128.0f, &p, 1.0f ) );
	TEST_ASSERT_EQUAL_UINT64( ( uint64_t ) 32769 << 48,
		latticeStateKey( 64.0f, 0.0f, &p, 1.0f ) );
	{
		simPlayer down;
		testPlayer( &down, 0, 0, 0, 0, 0, -64, 320, 0 );
		TEST_ASSERT_EQUAL_UINT64( base | ( ( uint64_t ) 127 << 17 ),
			latticeStateKey( 0.0f, 0.0f, &down, 1.0f ) );
	}

	/* flags and the water mask */
	testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 1 );
	p.hasHaste = qtrue;
	p.started = qtrue;
	p.ps.stats[SIM_STAT_JUMPTIME] = 1;
	p.waterlevel = 3;
	p.ps.pm_flags |= PMF_TIME_WATERJUMP;
	TEST_ASSERT_EQUAL_UINT64( base | 127u,
		latticeStateKey( 0.0f, 0.0f, &p, 1.0f ) );
	p.waterlevel = 4;
	TEST_ASSERT_EQUAL_UINT64( base | 79u,
		latticeStateKey( 0.0f, 0.0f, &p, 1.0f ) );

	/* bucket boundaries and clamps */
	testPlayer( &p, 0, 0, 0, 0, 0, 0, 320, 0 );
	TEST_ASSERT_EQUAL_UINT64( base, latticeStateKey( 63.9f, 127.9f, &p, 1.0f ) );
	TEST_ASSERT_EQUAL_UINT64( base | ( ( uint64_t ) 1 << 38 ),
		latticeStateKey( 0.0f, 128.0f, &p, 1.0f ) );
	TEST_ASSERT_TRUE( latticeStateKey( 64.0f, 0.0f, &p, 1.0f )
		!= latticeStateKey( 63.9f, 0.0f, &p, 1.0f ) );
	TEST_ASSERT_EQUAL_UINT64( base | ( ( uint64_t ) 1023 << 38 ),
		latticeStateKey( 0.0f, 128.0f * 2000.0f, &p, 1.0f ) );
	testPlayer( &p, 0, 0, 0, 64.0f * 300.0f, 0, 0, 320, 0 );
	TEST_ASSERT_EQUAL_UINT64( base | ( ( uint64_t ) 255 << 30 ),
		latticeStateKey( 0.0f, 0.0f, &p, 1.0f ) );
	testPlayer( &p, 0, 0, 0, 0, 0, 64.0f * 300.0f, 320, 0 );
	TEST_ASSERT_EQUAL_UINT64( base | ( ( uint64_t ) 63 << 17 ),
		latticeStateKey( 0.0f, 0.0f, &p, 1.0f ) );
	testPlayer( &p, 0, 0, 0, 0, 0, -64.0f * 300.0f, 320, 0 );
	TEST_ASSERT_EQUAL_UINT64( base | ( ( uint64_t ) 64 << 17 ),
		latticeStateKey( 0.0f, 0.0f, &p, 1.0f ) );
}

static void testContactAndHelpers( void ) {
	playerState_t ps;
	vec3_t flat = { 0, 0, 1 }, slope = { 0, -0.70710678f, 0.70710678f };
	float redirect, expected;
	float yaw, yaw2;
	double sideSpeed, diagSpeed;

	TEST_ASSERT_EQUAL_INT( SIM_CONTACT_ENTITY,
		simContactClassify( 1, 0, 0.9f, 0.0f, 0.0f, 150.0f ) );
	TEST_ASSERT_EQUAL_INT( SIM_CONTACT_ENTITY,
		simContactClassify( ENTITYNUM_WORLD, CONTENTS_BODY, 0.9f, 0.0f, 0.0f, 150.0f ) );
	TEST_ASSERT_EQUAL_INT( SIM_CONTACT_FLOOR,
		simContactClassify( ENTITYNUM_WORLD, 0, SIM_WALK_NORMAL, 1000.0f, 0.0f, 150.0f ) );
	TEST_ASSERT_EQUAL_INT( SIM_CONTACT_WALL,
		simContactClassify( ENTITYNUM_WORLD, 0, 0.6999f, 150.0f, 0.0f, 150.0f ) );
	TEST_ASSERT_EQUAL_INT( SIM_CONTACT_GRAZE,
		simContactClassify( ENTITYNUM_WORLD, 0, 0.6999f, 149.9f, 0.0f, 150.0f ) );
	TEST_ASSERT_EQUAL_INT( SIM_CONTACT_CEILING,
		simContactClassify( ENTITYNUM_WORLD, 0, -0.5f, 1000.0f, 0.0f, 150.0f ) );
	TEST_ASSERT_EQUAL_INT( SIM_CONTACT_WALL,
		simContactClassify( ENTITYNUM_WORLD, 0, -0.499f, 150.0f, 0.0f, 150.0f ) );
	TEST_ASSERT_EQUAL_INT( SIM_CONTACT_STEP,
		simContactClassify( ENTITYNUM_WORLD, 0, 0.0f, 0.0f, 2.0f, 150.0f ) );
	TEST_ASSERT_EQUAL_INT( SIM_CONTACT_GRAZE,
		simContactClassify( ENTITYNUM_WORLD, 0, 0.0f, 0.0f, 1.999f, 150.0f ) );

	/* PM_ClipVelocity's overclip on a flat floor, then the walk move's
	 * renormalize: a 100 ups rise loses a hair to the 1.001 overclip */
	memset( &ps, 0, sizeof( ps ) );
	ps.velocity[0] = 100.0f;
	ps.velocity[2] = 100.0f;
	expected = 100.0f * sqrtf( 2.0f ) * ( -0.1f ) / sqrtf( 100.0f * 100.0f + 0.1f * 0.1f );
	TEST_ASSERT_DOUBLE_WITHIN( 1e-3, ( double ) expected,
		( double ) searchSlopeRedirect( &ps, flat ) );
	ps.velocity[0] = 0.0f;
	ps.velocity[2] = 0.0f;
	TEST_ASSERT_DOUBLE_WITHIN( 1e-6, 0.0,
		( double ) searchSlopeRedirect( &ps, slope ) );
	ps.velocity[2] = 100.0f;
	redirect = searchSlopeRedirect( &ps, slope );
	TEST_ASSERT_TRUE( redirect > 0.0f );
	{
		double dot = 100.0 * 0.70710678 * 1.001;
		double oz = 100.0 - dot * 0.70710678;
		double len = sqrt( 0.0 + ( dot * 0.70710678 ) * ( dot * 0.70710678 ) + oz * oz );
		expected = ( float ) ( 100.0 * oz / len );
	}
	TEST_ASSERT_DOUBLE_WITHIN( 1e-3, ( double ) expected, ( double ) redirect );

	TEST_ASSERT_DOUBLE_WITHIN( 0.0,
		( double ) cpmActStrafeYaw( &ps, 1, 0.0f ),
		( double ) searchAnalyticYaw( &ps, 1, 0.0f ) );

	/* the snapped scan never loses speed and keeps the yaw on a step */
	{
		simPlayer snap;
		testPlayer( &snap, 0, 0, 0, 320, 0, 0, 320, 0 );
		ps = snap.ps;
	}
	yaw = searchSnapYawPattern( &ps, 1, 0.0f, SEARCH_PATTERN_CPM_SIDE, &sideSpeed );
	TEST_ASSERT_TRUE( sideSpeed > 320.0 );
	TEST_ASSERT_TRUE( sideSpeed <= 320.0 + 16.8 );
	TEST_ASSERT_TRUE( yaw >= 0.0f );
	TEST_ASSERT_TRUE( yaw < 360.0f );
	TEST_ASSERT_EQUAL_INT( ANGLE2SHORT( yaw ),
		ANGLE2SHORT( ( ( float ) ANGLE2SHORT( yaw ) + 0.5f ) * ( 360.0f / 65536.0f ) ) );
	yaw2 = searchSnapYawPattern( &ps, 1, 0.0f, SEARCH_PATTERN_CPM_SIDE, &diagSpeed );
	TEST_ASSERT_DOUBLE_WITHIN( 0.0, ( double ) yaw, ( double ) yaw2 );
	TEST_ASSERT_DOUBLE_WITHIN( 0.0, sideSpeed, diagSpeed );
	TEST_ASSERT_DOUBLE_WITHIN( 0.0, ( double ) yaw, ( double ) searchSnapYaw( &ps, 1, 0.0f ) );
	yaw2 = searchSnapYawPattern( &ps, 1, 0.0f, SEARCH_PATTERN_CPM_DIAG, &diagSpeed );
	TEST_ASSERT_TRUE( diagSpeed > 320.0 );
	TEST_ASSERT_TRUE( diagSpeed < 324.0 );
	TEST_ASSERT_EQUAL_INT( ANGLE2SHORT( yaw2 ),
		ANGLE2SHORT( ( ( float ) ANGLE2SHORT( yaw2 ) + 0.5f ) * ( 360.0f / 65536.0f ) ) );
}

void testSearch( void ) {
	RUN_TEST( testGateScoring );
	RUN_TEST( testWindupScoring );
	RUN_TEST( testBeamBucketKey );
	RUN_TEST( testLatticeBucketKey );
	RUN_TEST( testContactAndHelpers );
}
