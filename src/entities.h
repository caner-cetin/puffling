/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The map's game entities, read from the BSP and the engine's collision
 * model, not from a readme or a route note. The table is the input to the
 * entity-aware route graph: every teleport net and its destination, the
 * bobbing movers and their phase, the water and liquid volumes, every
 * weapon and item spawn, and the damage and push triggers. */
#ifndef PUFFLING_ENTITIES_H
#define PUFFLING_ENTITIES_H

#include "sim.h"

/* Prints the entity table. --json writes the same data as JSON. */
int entitiesMain( const simWorld *w, int argc, char **argv );

#endif
