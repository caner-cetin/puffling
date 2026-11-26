/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Plans are .tas scripts, the same rows the engine's cl_tas.c runs, so a
 * plan file is directly replayable by the real engine:
 *
 *   input <ticks> <forward> <right> <up> <yaw> <pitch>
 *   ramp <ticks> <f0> <f1> <r0> <r1> <u0> <u1> <yaw0> <yaw1> [<pitch0> <pitch1>]
 *   # comment
 *   spawn <x> <y> <z> <yaw>     (sim only; the engine spawns itself)
 *
 * input holds exact values for ticks 8 ms commands. ramp interpolates
 * linearly: command k of the row uses fraction k/(ticks-1) (ticks>1), so
 * both endpoints are hit exactly; movement values round half away from
 * zero like the engine's TAS_RoundMove. Both advance per command, so a
 * plan replays move for move identically in the simulator and the engine. */
#ifndef PUFFLING_PLAN_H
#define PUFFLING_PLAN_H

#include "sim.h"

typedef struct {
	int ticks, ramp;
	float f0, r0, u0, yaw0, pitch0, a0, w0;
	float f1, r1, u1, yaw1, pitch1;
} planRow;

typedef struct {
	planRow *rows;
	int count, cap;
	qboolean hasSpawnOverride;
	vec3_t spawnOrigin;
	float spawnYaw;
	vec3_t spawnVelocity;     /* optional, sim-only experiments */
	qboolean spawnHaste;
	/* the rest of an imported mid-run state. A spawn row written by a
	 * suffix search carries these so the plan replays from the state it
	 * was searched from, not only from its position. */
	int spawnJumpTime;        /* the CPM double-jump window, ms left */
	int spawnFlags;           /* playerState_t pm_flags */
	int spawnPmTime;          /* playerState_t pm_time */
	int spawnGround;          /* groundEntityNum != ENTITYNUM_NONE */
	int spawnStarted, spawnStartStep, spawnSteps;
} plan;

void planFree( plan *p );
plan planParse( const char *path );
void planPush( plan *p, int ticks, int forward, int right, int up, float yaw, float pitch, int attack );
/* the same with a weapon selection (0 keeps the current weapon) */
void planPushW( plan *p, int ticks, int forward, int right, int up, float yaw, float pitch, int attack, int weapon );
/* append a ramp row */
void planPushRamp( plan *p, int ticks,
	float f0, float f1, float r0, float r1, float u0, float u1,
	float yaw0, float yaw1, float pitch0, float pitch1 );
void planWrite( const plan *p, const char *path );
/* Nine significant digits preserve float commands and imported states. */
void planWriteExact( const plan *p, const char *path );
/* the k-th command of row r, k in [0, r->ticks) */
void planRowCmd( const planRow *r, int k, simCmd *out );
int planRoundMove( float v );

#endif
