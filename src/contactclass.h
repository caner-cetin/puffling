/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The contact classifier's pure part: one trace contact to its class.
 *
 * The step classifier keeps the contact that removed the most speed and
 * classifies each candidate with these thresholds. Keeping the thresholds
 * here lets the unit suite pin them without a loaded world. */
#ifndef PUFFLING_CONTACTCLASS_H
#define PUFFLING_CONTACTCLASS_H

#include "sim.h"

/* simContactClass of one trace contact. entityNum is the trace's owner,
 * contents its CONTENTS_* bits, normalZ the plane normal's vertical
 * component, loss the speed removed along that normal and zDelta the
 * origin rise across the step. slamSpeed is simSlamSpeed. */
int simContactClassify( int entityNum, int contents, float normalZ,
	float loss, float zDelta, float slamSpeed );

#endif
