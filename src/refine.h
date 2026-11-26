/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef PUFFLING_REFINE_H
#define PUFFLING_REFINE_H

#include "sim.h"
#include "plan.h"

typedef struct {
	int segTicks;      /* ticks per segment */
	int cpEvery;       /* control points every this many ticks */
	float radius;      /* checkpoint reach radius */
	int pop, elites, iters;
} refineCfg;

/* in-place CEM refinement over checkpoint segments; returns the new
 * DeFRaG run ms, -1 if the plan no longer finishes */
int refineSegments( const simWorld *w, plan *pl, const refineCfg *cfg );

/* Beam-optimized segment splicing: each segment is re-searched from its
 * live entry state by the gate-chasing beam (keys, jumps and yaw jointly,
 * with lookahead), spliced into the plan, and kept only if the whole
 * course still finishes faster. Where the per-window stitcher bled speed
 * (corners, the middle room) this is what recovers it. */
int refineBeamSegments( const simWorld *w, plan *pl, const refineCfg *cfg );

/* Hop-phase refinement: per-flight release delay and press-before-landing
 * ticks, optimized by CEM against the real run time. Returns run ms. */
int refineHops( const simWorld *w, plan *pl, int pop, int iters );

/* Global continuous refinement (Phase 3.1): yaw control points refined by
 * CEM, libcmaes (CMA-ES) or NLopt (BOBYQA) against the real run time. */
int refineGlobal( const simWorld *w, plan *pl, int cpEvery, int pop, int iters, const char *method );

/* The same control points and optimizers, maximizing the grounded takeoff
 * speed in the last 400 units before a lip. Returns the speed. */
int refineWindupSpeed( const simWorld *w, plan *pl, int cpEvery, int pop, int iters,
	float lipX, float lipY, const char *method, float *speed, float *px, float *py, int *haste );

/* Per-flight jump hold, landing press and yaw bias, scored by the fastest
 * grounded state before the lip. The speed-build primitive. */
int refineWindupHops( const simWorld *w, plan *pl, float lipX, float lipY,
	int pop, int iters, float *speed, float *px, float *py, int *haste );

#endif
