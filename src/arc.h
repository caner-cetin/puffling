/* SPDX-License-Identifier: GPL-2.0-or-later */
/* A single grounded takeoff flown through the linked pmove, with an
 * optional second jump press. See arc.c. */
#ifndef PUFFLING_ARC_H
#define PUFFLING_ARC_H

#include "sim.h"

int arcMain( const simWorld *w, int argc, char **argv );

#endif
