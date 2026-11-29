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

/* The switches that change what a plan replays or what its hops re-roll
 * to. Every plan writer records the ones set in the process, and the
 * gravity, under a "# puffling env v1" marker:
 *
 *   # puffling env v1
 *   # env PUFFLING_RAMP_JUMP=1
 *   # gravity 750
 *
 * The engine skips comment rows, so the header costs the gate nothing. */
#define PLAN_ENV_MAX 16
extern const char *const planEnvNames[];
typedef struct {
	int recorded;                 /* the file has the marker */
	int gravity;                  /* 800 when the file names none */
	const char *values[PLAN_ENV_MAX]; /* per planEnvNames entry; NULL unset */
	char store[PLAN_ENV_MAX][128];
} planEnv;
/* the gravity planWrite records; main sets it after --gravity */
extern int planGravity;
/* read a plan file's header; returns 0 when the file cannot be opened */
int planEnvRead( const char *path, planEnv *out );
/* the process's own switches and planGravity, in the same shape */
void planEnvCurrent( planEnv *out );
/* Make the process match every recorded plan named on the command line:
 * a switch the plan set and the process lacks is set, with a note on
 * stderr. A switch set differently, set in the process but not in the
 * plan, or a different gravity is an error: returns nonzero after
 * printing what to change. PUFFLING_ENV_ANY=1 skips the check, for a
 * deliberate replay under other rules. `gravity` is the --gravity value
 * on the command line (800 without one). */
int planEnvApply( int argc, char **argv, int gravity );
/* "NAME=VALUE,NAME=VALUE;g800" over the switches that change a recorded
 * command's replay (powerups, lockstep, settle) and the gravity: the key
 * an archive stores per state. Hop-controller switches are left out. */
void planEnvSignature( const planEnv *e, char *buf, int size );

#endif
