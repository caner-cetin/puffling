/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The lattice's state bucket key, separated from lattice.c so the unit
 * suite can pin its packing without a loaded world. */
#ifndef PUFFLING_LATTICEKEY_H
#define PUFFLING_LATTICEKEY_H

#include <stdint.h>

#include "sim.h"

/* Pack the state at arc s and cross-track offset cross into a bucket.
 * Every field is clamped to its bit width, so far-away states collide
 * instead of wrapping into a neighbouring field. */
uint64_t latticeStateKey( float s, float cross, const simPlayer *p, float bucket );

#endif
