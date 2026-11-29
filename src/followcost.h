/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The follower's pure parts: the line state, the candidate set, the tick
 * cost and the acceptance thresholds. follow.c keeps the pmove loop; these
 * live here so the unit suite can call them with a hand-built state. */
#ifndef PUFFLING_FOLLOWCOST_H
#define PUFFLING_FOLLOWCOST_H

#include "sim.h"
#include "plan.h"

typedef struct {
	float x, y, z, vx, vy, vz;
	float dx, dy;             /* the line's local unit direction */
} followPt;

typedef struct {
	int forward, right, up;
	float yaw;
} followCand;

[[maybe_unused]] constexpr int FOLLOW_MAX_CAND = 256;
static_assert( FOLLOW_MAX_CAND > 0, "the follower needs at least one candidate" );

typedef struct {
	const char *refPath;        /* five-column x y z vx vy line, one segment */
	const char *outPlan;
	const char *statePrefix;    /* <prefix>-<segment>.state handover files */
	float velWeight;            /* cost per ups of along-track velocity error */
	float velCrossWeight;       /* cost per ups of cross-track velocity error */
	float velZWeight;           /* cost per ups of vertical velocity error */
	float crossWeight;          /* cost per unit off the line sideways */
	float crossTime;            /* seconds to close a sideways offset (0 = no correction) */
	float crossDeadzone;        /* sideways offset the correction leaves alone */
	int terminalTicks;          /* re-solve the last N ticks as a beam to the exact end state (0 = off) */
	int terminalWidth;          /* beam width for that pass */
	float alongWeight;          /* cost per unit behind/ahead of the line */
	float posZWeight;           /* cost per unit of height error */
	float failPos;              /* position error that counts as a failed tick */
	float failVel;              /* velocity error that counts as a failed tick */
	int firstSample;            /* the line index the first input targets; -1 = the closest of the first 64 to the handover state */
	int progressIndex;          /* advance the target by the runner's own progress (1, default) or by one sample per tick (0, --time) */
	float advanceRadius;        /* a target this close is passed; the index then rolls forward */
	float clampPenalty;         /* cost added to a side strafe on the 30/70 clamp boundary */
	float snapMargin;           /* velocity rounding tie margin the follower avoids */
	int trace;                  /* print every tick */
} followSegment;

/* yaw at the centre of its 16-bit angle step, which is what the plan file
 * must carry for the pmove to read back the same command. */
float followYawStep( float yaw );

/* Put the wishdir on a heading: wishdir = view + atan2(-right, forward). */
float followWishYaw( float heading, int forward, int right );

/* The candidate commands for one tick, from the analytic CPM models and
 * the target. w is gone: the set depends only on the state and the point. */
int followCandidates( const simPlayer *p, const followPt *t, followCand *out, int cap );

/* The cost added to a side strafe sitting on the 30/70 clamp boundary. */
float followClampPenalty( const followSegment *cfg, const playerState_t *ps, const followCand *c );

/* The next line state's error: cross-track and along-track position,
 * height and the three velocity terms. posOut and velOut may be NULL. */
float followCost( const followPt *t, const simPlayer *p,
	const followSegment *cfg, float *posOut, float *velOut );

/* The terminal pass's score against a segment's final sample. */
float followEndCost( const simPlayer *p, const followPt *end );

/* The terminal beam's duplicate key: position, speed, heading, grounded. */
long long followTermKey( const simPlayer *p );

/* A tick counts as failed when either error exceeds its threshold. */
int followTickFailed( const followSegment *cfg, float pos, float vel );

/* Whether the target index rolls from a to b: the runner is closer to b,
 * or has stalled within the advance radius. */
int followTargetAdvance( const followPt *a, const followPt *b, const simPlayer *p,
	int stalled, float radius );

#endif
