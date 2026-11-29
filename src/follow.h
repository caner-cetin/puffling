/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The per-tick trajectory follower.
 *
 * The demo line is a state trajectory: x y z vx vy every 8 ms. It carries
 * no usercmds, so the only way to turn it into a plan is to invert the
 * pmove one tick at a time. The stitcher tries a grid of constant commands
 * per 4-tick window, which is the wrong resolution and the wrong decision
 * space for an 8 ms CPM line (at 1400 ups one tick is 11 units and the
 * velocity moves by up to 16.8). This follower solves every tick on its
 * own: it builds a candidate set from the CPM air models (the
 * analytic gain yaw, the velocity-delta inversion, the air-control turn,
 * the ground wishdir), steps the real pmove for each, and keeps the one
 * whose resulting state is closest to the next line sample in position
 * and velocity. A fine yaw pass around the winner recovers the exact
 * 16-bit angle, and the chosen yaw is written as the centre of its step
 * so the plan file replays the same command.
 *
 * Segments are followed one at a time. The exact simPlayer state at a
 * segment's end is written and read back for the next segment, so a chain
 * of split lines replays bit for bit from the map spawn. */
#ifndef PUFFLING_FOLLOW_H
#define PUFFLING_FOLLOW_H

#include "sim.h"
#include "plan.h"
#include "followcost.h"

typedef struct {
	int ticks;
	int failed;
	float maxPosErr, maxVelErr;
	double sumPosErr;
	float endPosErr, endVelErr;
	simPlayer end;
	qboolean finished;
	int lineCount;
} followResult;

/* Follow one segment from `start`, appending its rows to `out`. The state
 * at the segment end is written to statePath when it is not NULL and
 * returned in res->end. Returns 0 on success. */
[[nodiscard]] int followSegmentRun( const simWorld *w, const followSegment *cfg,
	const simPlayer *start, plan *out, followResult *res );

/* puffling follow <bsp> --refs LINE [--refs LINE ...]: chain segments, hand
 * the exact state over between them, and write one plan. */
int followMain( const simWorld *w, int argc, char **argv );

#endif
