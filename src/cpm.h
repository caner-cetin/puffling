/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The CPM jump state that the DeFRaG QVM keeps in two playerState stats.
 *
 * stats[10] is the 400 ms window that makes a jump taken within it a
 * double jump (+100 ups) and lets PM_StepSlideMove step up while rising.
 * stats[11] marks a runner who took that double jump; PM_StepSlideMove
 * clips only x and y for them, so the step keeps its vertical speed.
 *
 * The simulator keeps the counters in the same two slots the QVM uses.
 * They have no engine header dependency so the pmove copy can include this
 * after bg_public.h. */
#ifndef PUFFLING_CPM_H
#define PUFFLING_CPM_H

#define SIM_STAT_JUMPTIME 10
#define SIM_STAT_DOUBLEJUMP 11

/* The pmove debug counter is per thread: the beam and the optimizers run
 * pmoves on all workers at once. */
extern _Thread_local int cpmMoveCount;

#endif
