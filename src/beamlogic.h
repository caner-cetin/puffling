/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The beam search's pure helpers: gate scoring, state bucket packing and
 * the snapped yaw scan. They are separated from search.c so the unit suite
 * can call them without a loaded world. */
#ifndef PUFFLING_BEAMLOGIC_H
#define PUFFLING_BEAMLOGIC_H

#include "search.h"

/* A gate counts when the runner is inside this radius in XY. */
#define SEARCH_GATE_RADIUS 140.0f

/* The highest gate passed at this state. A later gate inside the radius
 * wins, so a corner cut jumps past the gates it skipped. groundedGates
 * only counts gate touches on the floor. */
int searchAdvanceGates( const beamCfg *cfg, int gateIdx, const playerState_t *ps );

/* One node's state bucket: gate progress, distance to the next gate,
 * speed and the grounded flag, packed into one integer. */
long long searchBucketKey( const simPlayer *state, int gateIdx, const beamCfg *cfg );

/* XY distance from the state to its next gate. */
float searchGateDistance( const simPlayer *state, int gateIdx, const beamCfg *cfg );

/* One node's rank. gateIdx is the highest gate passed and finished says
 * the run crossed the finish; the caller keeps both outside simPlayer. */
float searchNodeScore( const simPlayer *state, int gateIdx, qboolean finished,
	const beamCfg *cfg );

#endif
