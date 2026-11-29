/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The navigation graph: every floor a runner can stand on (Recast's
 * voxelized walkable spans, filtered to the map's playable air), linked
 * by walks, steps, jumps, drops and game triggers, with a cost-to-go
 * field per leg of the course (spawn to the start trigger, start to the
 * finish). See nav.cpp. */
#ifndef PUFFLING_NAV_H
#define PUFFLING_NAV_H

#include "sim.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct navGraph navGraph;

typedef struct {
	float cellSize;        /* horizontal voxel size, units (default 8) */
	float cellHeight;      /* vertical voxel size (default 2) */
	float maxGapSpeed;     /* gap edges needing more horizontal speed are dropped */
	float maxLaunchSpeed;  /* fastest launch tried (default 1600, the fastest
	                        * a legal line reaches); 0 skips launch edges */
	qboolean pads;         /* fly into floating teleport volumes that no floor's
	                        * standing box touches (kragle-funrun's nets); off
	                        * by default so existing rulers stay byte-stable */
	qboolean nohurt;       /* keep floors under a trigger_hurt volume, for
	                        * checking whether the pruning hid a route */
	qboolean movers;       /* parse func_bobbing movers and report whether
	                        * any top surface can be boarded; off by default */
	int threads;
	int verbose;
	int quiet;             /* no build summary lines */
	float jumpApex;        /* jump rise over the takeoff floor; default 48.5,
	                        * the 8 ms value the checked-in rulers use; 0
	                        * measures it with the linked pmove at
	                        * SIM_STEP_MS (48.5 at 8 ms) */
} navParams;

void navDefaults( navParams *p );
navGraph *navBuild( const simWorld *w, const char *bspPath, const navParams *p );
void navFree( navGraph *g );

/* Open the graph puffling nav --build wrote for these parameters, or build
 * and solve it when the cache is missing or stale. */
navGraph *navOpen( const simWorld *w, const char *bspPath, const navParams *p );

/* How many legs the graph's fields hold (0, 1 or 2); -1 for a null graph. */
int navLegs( const navGraph *g );

/* Write the solved graph to puffling/.cache/nav atomically. Returns 0 on
 * success. Only puffling nav --build calls this. */
[[nodiscard]] int navCacheWrite( const navGraph *g, const simWorld *w, const char *bspPath, const navParams *p );

/* Legs: 0 spawn to the start trigger, 1 start trigger to the finish.
 * Returns the number of legs solved, < 0 when a goal has no floor. */
int navSolve( navGraph *g, const simWorld *w );

/* Remaining cost to the leg's goal from a runner origin, in units;
 * negative when the origin cannot be placed on the graph. */
float navCostToGo( const navGraph *g, int leg, const float *origin );

/* PUFFLING_NAV_EDGES="x y z": print that floor's fields and edges, after
 * navSolve. PUFFLING_NAV_PAIR prints one jump test to a second origin. */
void navDebugEdges( const navGraph *g, const simWorld *w );

/* PUFFLING_NAV_COMPONENT="x y z": print the floor's walk-connected room, the
 * pads it touches and every edge that leaves it. */
void navDebugComponent( const navGraph *g, const simWorld *w );

/* With --movers: for each func_bobbing, print the z range of its top surface
 * and whether any floor can board, ride or leave it. It prints "0 boardable"
 * when the tops are out of jump reach, which is why the graph has no mover
 * edges to add. */
void navMoverReport( const navGraph *g, const simWorld *w );

/* The cheapest route spawn -> start -> finish as a ruler file (x y z
 * clear, origin heights). With from set, the route starts at that point
 * and goes straight to the finish (leg 1). Returns the point count, < 0
 * when unreachable. */
[[nodiscard]] int navWriteRuler( const navGraph *g, const simWorld *w, const char *path, const float *from );

/* A top view of the leg's field: floors colored by cost-to-go, black
 * where the goal is unreachable. */
[[nodiscard]] int navWriteFieldPng( const navGraph *g, int leg, const char *path, float zmin, float zmax );

#ifdef __cplusplus
}
#endif

#endif
