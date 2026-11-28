/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The tick beam: a per-tick beam search over strafe inputs, ranked by the
 * estimated finish time. Every state in a layer has run the same number
 * of ticks, so the estimate only has to price what is left: the Recast
 * cost-to-go distance d and the horizontal speed v. In the air, CPM's
 * side strafe adds a fixed amount to v squared per tick whatever the
 * speed, so covering d from v takes T = ((1.5 k d + v^3)^(2/3) - v^2) / k
 * seconds, k the v-squared gain per second. That prices path against
 * speed without any reference run: a wide line keeps speed and loses
 * distance, a wall contact loses speed, and the corners are where the
 * hop search, which holds one aim for a whole hop, measured 1100 units
 * of extra path on Stone Halls. */
#ifndef PUFFLING_TBEAM_H
#define PUFFLING_TBEAM_H

#include "sim.h"
#include "plan.h"
#include "stitch.h"

typedef struct {
	const simWorld *w;
	const void *nav;          /* navGraph: the cost-to-go field */
	const refPoint *refs;     /* the ruler, for the end arc and fallbacks */
	const float *arc;
	int refCount;
	float leg1Start;          /* nav cost from the start line to the finish */
	int width;                /* states kept per tick */
	int maxTicks;
	float endArc;             /* stop at this ruler arc (0: run to the finish) */
	float k;                  /* v-squared gain per second */
	float lookSeconds;        /* how far ahead a wall is priced, 0: off */
	float aheadSeconds;       /* judge states where their velocity takes them, 0: off */
	int aheadSteps;           /* most traces that flight may take */
	float aimUnits;           /* ruler lookahead for the heading term, 0: off */
	float aimWeight;          /* share of the speed the heading term scales */
	float aimDeadzone;        /* degrees of heading error the term ignores */
	float crossWeight;        /* ms per unit of distance from the ruler; 0: off */
	float crossDeadzone;      /* units of cross-track distance the weight ignores */
	int rejectHurt;           /* drop a falling state whose landing is in a hurt volume */
	float turnAccel;          /* sideways ups per second the air turn has */
	int pressTicks;           /* fall ticks the jump is pre-pressed on; the
	                           * single tick can miss a slope landing and
	                           * then costs a ground-friction tick */
	int threads;
	int windupPool;           /* 0: off. Else the pre-start is searched
	                           * for this many ticks without a timer, every
	                           * line crossing is pooled, and the timed
	                           * beam starts from the best `width` of them */
	int windupGrounded;       /* with windupPool: pool only crossings that
	                           * are still on the floor, so the timed run can
	                           * jump off the line like the default windup */
	float windupXMin;         /* with windupPool: keep only crossings at or
	                           * east of this x, -1e9 to keep all */
	float windupXMax;         /* and at or west of this x */
	/* frontier dump: the first layer whose leader reaches dumpArc is
	 * written out as dumpCount plans, so a suffix search can start from
	 * any of the beam's best states, not only the winning plan */
	float dumpArc;
	int dumpCount;
	const char *dumpDir;
	/* with endArc: price the terminal state by estimate - bonus * speed,
	 * because the suffix search charges speed more steeply than the
	 * distance field does (Stone Halls: about 8 ms per ups at the east
	 * wall's exit, against the field's 3.6) */
	float endSpeedBonus;
} tbeamCfg;

/* Searches from `start`, appends the winning inputs to `out` and leaves
 * the state it ends on in `end`. Returns the run in ms when the finish
 * was reached, 0 when it stopped at endArc, -1 when nothing survived. */
int tbeamRun( const tbeamCfg *cfg, const simPlayer *start, plan *out, simPlayer *end );

#endif
