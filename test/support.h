/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Shared construction helpers for the puffling Unity suites. Every input
 * is built in memory; nothing here reads, writes or spawns. */
#ifndef PUFFLING_TEST_SUPPORT_H
#define PUFFLING_TEST_SUPPORT_H

#include "sim.h"
#include "follow.h"
#include "search.h"

/* The suite entry points, called from main.c. */
void testCpm( void );
void testFollow( void );
void testSearch( void );
void testPlan( void );
void testXalloc( void );

/* A zeroed player with the given origin, velocity, ps.speed and ground
 * flag. The rest of playerState_t stays at zero. */
void testPlayer( simPlayer *p, float x, float y, float z,
	float vx, float vy, float vz, int speed, int grounded );

/* Zeroed follower and beam configurations; tests set only the fields they
 * compare. */
void testFollowConfig( followSegment *cfg );
void testBeamConfig( beamCfg *cfg );

#endif
