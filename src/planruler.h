/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef PUFFLING_PLANRULER_H
#define PUFFLING_PLANRULER_H

#include "sim.h"
#include "plan.h"

/* Replay a finished plan and write its line as a ruler, one point every
 * sampleMs from the start crossing to the finish, a "# warp" before each
 * teleport destination. withSpawn puts the spawn first, for a lattice
 * that runs its own windup. Returns 0, or -1 when the plan does not
 * finish. */
int rulerFromPlan( const simWorld *w, const char *planPath, const char *outPath,
	int sampleMs, int withSpawn );

#endif
