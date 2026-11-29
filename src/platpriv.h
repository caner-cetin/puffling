/* SPDX-License-Identifier: GPL-2.0-or-later */
/* platforms.c and platroute.c share the platform world's layout. */
#ifndef PUFFLING_PLATPRIV_H
#define PUFFLING_PLATPRIV_H

#include "platforms.h"
#include <stddef.h>

[[maybe_unused]] constexpr int PLAT_MAX_LEVELS = 12;
static_assert( PLAT_MAX_LEVELS > 0, "a column needs at least one level" );
#define PLAT_BOX_HALF 15.0f
#define PLAT_STEP 18.0f
#define PLAT_JUMP_RISE 45.0f     /* 270 vz against 800 gravity: 45.6 */
#define PLAT_HEAD_CAP 256.0f

/* one route step, for the outputs */
typedef struct {
	int type;                /* PLAT_STEP_* */
	int fromCell, toCell;
	float from[3], to[3];
	float speedIn, speedOut; /* horizontal, ups */
	float heading;           /* degrees, the direction taken */
	float t;                 /* route time at the step's end, seconds */
	float cost;              /* its own time */
	int flight;              /* flight index for PLAT_STEP_FLIGHT, else -1 */
	int fromPlat, toPlat;
} platStep;

#define PLAT_STEP_START  0
#define PLAT_STEP_RUN    1
#define PLAT_STEP_FLIGHT 2
#define PLAT_STEP_FINISH 3
#define PLAT_STEP_WALL   4     /* a flight that aims at a wall and turns on it */

/* a platform-to-platform summary of the flights that connect them */
typedef struct {
	int from, to;
	int flights;             /* successful flights */
	float minSpeed;          /* slowest launch that made it */
	float minTicks;          /* quickest */
	float bestArrive;        /* fastest arrival speed */
	float gapMin, gapMax;    /* horizontal launch-to-landing distance */
	float drop;              /* launch z - landing z of the quickest */
	int walls;               /* of the quickest flight */
	float launch[3], land[3];/* the quickest flight's ends */
	float headingMin, headingMax; /* launch headings that made it, degrees */
	float lmins[2], lmaxs[2];  /* where the successful launches stood: the approach width */
} platEdge;

struct platWorld {
	const simWorld *w;
	platParams prm;
	float x0, y0, zTop, zBottom;
	int nx, ny;
	int *colStart;           /* nx*ny+1 offsets into cells */
	platCell *cells;
	int nCells;
	int (*nb)[PLAT_DIRS];    /* the connected neighbor per side, -1 none */
	platform *plats;
	int nPlats;
	int nRegions;
	platSite *sites;
	int nSites;
	/* wall faces, extracted from the PLAT_SIDE_WALL sides */
	platFace *faces;
	int nFaces;
	platFaceSample *faceSamples;
	int nFaceSamples;
	int *siteFaceStart;      /* nSites+1 offsets into siteFaces */
	int *siteFaces;
	/* hazard floors (lava, slime) by column, for the pictures */
	float *hazardZ;          /* nx*ny, -1e9 none */
	/* flights, memoized by key */
	platFlight *flights;
	int nFlights, capFlights;
	long long *fKeys;        /* open addressing: key, -1 empty */
	int *fVals;
	int fCap;
	/* the swept platform graph (platSweep) */
	platEdge *edges;
	int nEdges;
	int swept;               /* flights the sweep rolled */
	/* the route */
	platStep *route;
	int routeLen;
	float routeTime;
	int routeExpanded;
	int routeWallTurns;
	void *nav;
	/* a route may start at a point instead of the start trigger */
	int hasRouteFrom;
	float routeFrom[2];
	float routeFromSpeed, routeFromHeading, routeFromZ;
	int hasRouteFromHeading, hasRouteFromZ;
	/* the build and sweep cache is mmapped read-only; the flights are
	 * copied so a later lookup can still append one */
	void *cacheMap;
	size_t cacheSize;
	int cached;
};

int platLookupFlight( platWorld *pw, int site, int heading, int speedIdx, int mode );
void platSweep( platWorld *pw );
void platExtractFaces( platWorld *pw );

#endif
