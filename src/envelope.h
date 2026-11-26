/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The jump envelope at the competition tick, measured with the linked
 * pmove, and the route check built on it: which steps a route needs, what
 * pre-move origin each step-up takes, and whether a jump reaches it.
 * See envelope.c. */
#ifndef PUFFLING_ENVELOPE_H
#define PUFFLING_ENVELOPE_H

#include "sim.h"

#ifdef __cplusplus
extern "C" {
#endif

/* The rise of a standing jump's highest origin over its takeoff rest
 * origin, one SIM_STEP_MS move at a time. at NULL jumps at the spawn.
 * jumpTime opens the CPM double-jump window (ms) before the jump; 0 is a
 * plain jump. profile, when not NULL, receives the rise after each move
 * (up to maxProfile entries) and *profileCount how many. Returns < 0 when
 * the runner does not settle on a floor there. */
float envJumpApex( const simWorld *w, const float *at, int jumpTime,
	float *profile, int maxProfile, int *profileCount );

/* The lowest pre-move origin z from which a runner at (x, y), touching a
 * face in direction (dx, dy) at horizontal speed `speed` with no vertical
 * speed, ends on the floor at topRest within four moves. Bisected to
 * 0.01. Returns lowZ when the floor needs no jump and a value above 1e8
 * when even topRest + 2 does not get on (a wall or ceiling above). */
float envStepThreshold( const simWorld *w, float x, float y, float dx, float dy,
	float speed, float lowZ, float topRest );

int envelopeMain( const simWorld *w, int argc, char **argv );

#ifdef __cplusplus
}
#endif

#endif
