/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Shared plan replay and engine-truth comparison.
 *
 * `puffling rollout` and `puffling compare` use these, and the engine gate
 * (gate.c) uses the same replay so the sim time and the per-move verdict a
 * gate reports are the ones the standalone commands print. */
#ifndef PUFFLING_VERIFY_H
#define PUFFLING_VERIFY_H

#include "sim.h"
#include "plan.h"
#include <stdio.h>

typedef struct {
	float x, y, z, vx, vy, vz;
} simState6;

typedef struct {
	int csvRows, matched, skipped, dups, divergent, tail, firstBad;
	int simStates, engineMove;
	int pass;
} simCompareResult;

/* Per-component state tolerance for engine comparison, in game units.
 * The default 0.01 is the competition check; a placement run starts from
 * placeplayer and may differ by one hundredth before physics runs. */
extern float simCompareTolerance;

/* the plan's sim-only spawn row, if any: position after the settle,
 * then the optional velocity and haste of a mid-run experiment */
void simPlanInitPlayer( const simWorld *w, const plan *pl, simPlayer *p );

/* Replay every row. `states` receives one state per move (the initial
 * state is state 0), `csv` optionally gets the per-move trace. */
void simRunPlan( const simWorld *w, const plan *pl, simPlayer *p,
	simState6 **outStates, int *outCount, FILE *csv, int maxMs );

/* The CSV's arc and cross columns project each row onto this line; with
 * no line they stay empty. The caller keeps the arrays alive. */
void simCsvRuler( const void *refs, const float *arc, int count );

/* Replays the plan and aligns it with the engine's per-command trace
 * (defrag/tas-inputs.csv). Prints the same report `puffling compare` always
 * has and fills `out`; returns 1 when every engine row matched. */
int simCompareEngine( const simWorld *w, const plan *pl, const char *csvPath,
	simCompareResult *out );
/* explicit settle skip: drop the engine rows of the first plan row (a
 * placement run logs its settle commands there) and start the sim at the
 * first command of the second row */
extern int simCompareSkipFirstRow;
extern int simCompareStartMove;

/* Replays the plan and counts the collision classes, stopping at the
 * finish or death like `puffling contacts`. */
void simContactCounts( const simWorld *w, const plan *pl,
	int counts[SIM_CONTACT_CLASSES], simPlayer *out );

#endif
