/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "support.h"

#include <string.h>

/* The globals the pure modules expect from a running simulator. The tests
 * never step the pmove or load a world, so these are the only definitions
 * they need. */
int simStepMs = SIM_STEP_MS;
float simSnapMargin = 0.02f;

int simGrounded( const playerState_t *ps ) {
	return ps->groundEntityNum != ENTITYNUM_NONE;
}

void testPlayer( simPlayer *p, float x, float y, float z,
	float vx, float vy, float vz, int speed, int grounded ) {
	memset( p, 0, sizeof( *p ) );
	p->ps.origin[0] = x;
	p->ps.origin[1] = y;
	p->ps.origin[2] = z;
	p->ps.velocity[0] = vx;
	p->ps.velocity[1] = vy;
	p->ps.velocity[2] = vz;
	p->ps.speed = speed;
	p->ps.groundEntityNum = grounded ? ENTITYNUM_WORLD : ENTITYNUM_NONE;
}

void testFollowConfig( followSegment *cfg ) {
	memset( cfg, 0, sizeof( *cfg ) );
}

void testBeamConfig( beamCfg *cfg ) {
	memset( cfg, 0, sizeof( *cfg ) );
	cfg->dir[0] = 1.0f;
}
