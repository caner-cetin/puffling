/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The exact simPlayer state at a trajectory handover.
 *
 * A stitched or followed plan is a pure input list, so replaying it from
 * its start reproduces every intermediate state bit for bit. A handover
 * between two separately searched segments still needs the state itself:
 * the next segment's search starts from it, and a diagnostic can prove
 * the two agree. This is every field the pmove reads that the plan rows
 * do not carry (the jump window, pm_flags, pm_time, the ground flag, the
 * clock, the view deltas, haste and the item state), written as one line
 * with enough digits to round-trip a float.
 *
 * The first fourteen fields are the format tbeam has always written, so
 * older state files still load; the rest were appended. */
#ifndef PUFFLING_SIMSTATE_H
#define PUFFLING_SIMSTATE_H

#include "sim.h"

int simStateWrite( const simPlayer *p, const char *path );
/* Returns 1 when a state line was read. A 14-field line from the older
 * writer leaves the appended fields at their defaults. */
int simStateRead( const char *path, simPlayer *p );

#endif
