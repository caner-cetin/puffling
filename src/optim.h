/* SPDX-License-Identifier: GPL-2.0-or-later */
/* `optim`: a hill climber over a lattice plan's hop list, after bxt-rs's
 * TAS optimizer (Half-Life). See optim.c. */
#ifndef PUFFLING_OPTIM_H
#define PUFFLING_OPTIM_H

#include "sim.h"
#include "plan.h"

typedef struct {
	double seconds;      /* budget; stops earlier at maxRounds */
	int maxRounds;       /* rounds of `batch` mutants (0 = until seconds) */
	int batch;           /* mutants tried in parallel per round */
	unsigned seed;       /* RNG seed: the same seed and inputs give the same plan */
	int fromHop, toHop;  /* mutate hops in [fromHop, toHop) (toHop 0 = all) */
	int minHealth;       /* reject runs that end with less */
	qboolean hasGoal;    /* end at a grounded landing in goalBox, not the finish */
	float goalBox[6];
	float goalSpeed;     /* ...at this horizontal speed or more */
	int goalHealth;      /* ...with this much health or more */
	int goalAmmo;        /* ...with this many rockets or more */
	qboolean skim;       /* allow the wall-skim jump mode in mutations */
	int atTick;          /* > 0: maximize ruler progress at this move
	                      * instead of minimizing the time (bxt-rs's fixed-
	                      * frame objective). A wall hit then costs distance,
	                      * where a time-to-box goal can reward it */
	qboolean toTeleport; /* end at the next teleport and minimize its move:
	                      * a teleport fixes the movement state, so a prefix
	                      * that reaches it sooner splices onto any tail */
	float maxDrop;       /* progress mode: reject a state this far below the
	                      * lower end of its ruler segment (0 = off): a run
	                      * that cuts a corner over the void scores well and
	                      * then falls into a reset net */
	float floorDepth;    /* progress mode: reject a state with no floor
	                      * within this far below it (0 = off): beside the
	                      * kragle ramp a run sat at floor height over the
	                      * void and scored well while falling */
	float maxCross;      /* progress mode: reject a state farther than this
	                      * from the ruler (a fall projects onto a far
	                      * segment and scores as progress) */
} optimCfg;

void optimDefaults( optimCfg *c );

/* Improve planPath, whose hop list is hopsPath (written by `lattice`).
 * Writes outPath and outPath.hops. Returns the best run time in ms (or the
 * goal tick time for a goal run), or -1. */
int runOptim( const simWorld *w, const char *planPath, const char *hopsPath,
	const char *outPath, const optimCfg *cfg );

#endif
