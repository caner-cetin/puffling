/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The platform graph: every floor a runner can stand on, clustered into
 * platforms, with real pmove flights between them and a time-cost route
 * search over the result. It reads the map, not a demo or a ruler: the
 * output is a landing chain and a ruler the hop lattice and the tick beam
 * can follow.
 *
 *   cells      a grid of standing origins (the runner's box rests there),
 *              several levels per column, each with its floor normal and
 *              the open height above the box
 *   platforms  cells joined where a walk or an 18-unit step crosses
 *   sites      one cell per platform per 2x2 cell bucket, the route nodes
 *   flights    real pmove arcs launched from a site at a heading, a speed
 *              and an air steering mode; they land on some cell, die in a
 *              hazard, touch the finish, or never come down
 *   route      A* over (site, speed, heading) with the game time as cost */
#ifndef PUFFLING_PLATFORMS_H
#define PUFFLING_PLATFORMS_H

#include "sim.h"

/* the four grid directions, in this order: +x +y -x -y */
#define PLAT_DIRS 4
#define PLAT_SIDE_INNER 0   /* the same platform continues */
#define PLAT_SIDE_LEDGE 1   /* the floor drops away (or a hazard, or void) */
#define PLAT_SIDE_WALL  2   /* solid or a rise the step move cannot take */
#define PLAT_SIDE_STEP  3   /* another platform within a jump's rise */

typedef struct {
	float x, y, z;          /* standing origin (box -15 -15 -24 .. 15 15 32) */
	float nz;               /* the floor normal's z under the box */
	float head;             /* open height above the origin, units, capped */
	int ix, iy;
	int plat;               /* platform id: a planar facet */
	int region;             /* walk-connected component: runs cross facets */
	int site;               /* route node id */
	unsigned char side[PLAT_DIRS];
	float drop[PLAT_DIRS];  /* ledge: fall to the next floor, -1 none */
	unsigned char slick, edge;
} platCell;

typedef struct {
	int id, nCells;
	float area;
	float mins[3], maxs[3];
	float zMean, nzMin, nzMean;
	float headMin, headMedian;
	float width;            /* median narrow run across the platform */
	float length;           /* longest straight run along x or y */
	int ledgeCells, wallCells, stepCells, slickCells;
	float dropMin, dropMax; /* over its ledge sides with a floor below */
	int hazardBelow;        /* ledge sides over lava, slime or void */
	char kind[12];          /* floor, hall, ramp, catwalk, chute, ledge, sliver */
	int region;             /* the walk-connected component it is part of */
	int firstCell;
} platform;

typedef struct {
	int cell;               /* representative cell (an edge cell if any) */
	int plat;
	int launch;             /* has an edge: flights start here */
} platSite;

/* one real pmove flight */
typedef struct {
	int site;               /* launch site */
	short heading;          /* bucket of PLAT_FLIGHT_HEADINGS */
	short speedIdx;         /* index into the speed ladder */
	short mode;             /* jump/fall x steering, see platroute.c */
	short ticks;            /* commands until the landing (or the finish) */
	int landCell;           /* -1 none */
	int finishTick;         /* the tick the finish trigger fired, -1 none */
	float landSpeed, landHeading;
	float landPos[3];
	float wallLoss;         /* speed removed by wall contacts, ups */
	short walls, ceilings;
	short dead;
	/* a wall-turn flight: the face it aimed at and the state it left */
	short wallFace;         /* face id, -1 for an ordinary flight */
	short wallTick;         /* tick of the decisive contact, 1-based */
	short wallPmTime, wallGrounded;
	float wallAimT;         /* aim point along the face */
	float wallLaunchHeading;/* velocity heading at the launch, degrees */
	float wallPos[3];       /* standing origin at the contact */
	float wallVel[3];       /* velocity after the contact */
	float wallSpeed, wallHeading, wallAngle;
	float wallNormalSpeed;  /* inbound speed along the face normal, ups */
} platFlight;

/* what a wall-turn flight found: the face, the aim, and the contact */
typedef struct {
	int face;
	float aimT;             /* tangent coordinate of the aim point */
	float launchHeading;    /* the velocity heading at the launch, degrees */
	float contactAngle;     /* between the incoming velocity and the face, degrees */
	float normalSpeed;      /* inbound velocity along the normal, ups */
	float contactPos[3], contactVel[3];
	float contactSpeed, contactHeading;
	float loss;
	int tick, pmTime, grounded;
} platWallTurn;

/* A wall face the flights can touch: one plane, the span along it, and
 * the height over which a probe found it solid. The cells and platform
 * ids are the standing places on the open side that found it. */
typedef struct {
	vec3_t n;                /* plane normal, horizontal, faces the open side */
	float d;                 /* n . x = d */
	vec3_t p0;               /* the span's start, on the plane at zmin */
	vec3_t t;                /* unit tangent along the span */
	float span;              /* p1 = p0 + t * span */
	float zmin, zmax;        /* vertical extent the probes found */
	int sampleStart, sampleCount;
	int cells, plats;        /* distinct standing cells and platforms */
	int repCell;             /* first sample's cell */
} platFace;

typedef struct {
	int cell;
	unsigned char dir;       /* the cell side that found it */
	float z;                 /* probe height (origin z) */
	vec3_t hit;              /* point on the plane */
} platFaceSample;

typedef struct {
	float cell;             /* grid size, units */
	int threads;
	float k;                /* air strafe v^2 gain per second, for runs */
	float turnAccel;        /* sideways air acceleration, ups per second */
	float epsilon;          /* A* heuristic inflation */
	float hSpeed;           /* speed the distance heuristic divides by */
	int maxExpand;          /* A* expansion cap */
	float startSpeed;       /* speed the free windup crosses the line at */
	int useNav;
	int wallTurns;          /* add the chosen-wall-turn edge (off by default) */
	float wallRange;        /* farthest wall a turn aims at, units */
	int wallAims;           /* hit points tried along a face (odd is best) */
	int verbose;
} platParams;

typedef struct platWorld platWorld;

/* The continuous chain: the route's waypoint line flown from the live
 * state of every landing, no standing reset and no invented speed. */
typedef struct {
	int width;              /* partial chains kept per edge */
	int maxEdges;           /* expansion layers */
	int maxTicks;           /* plan tick cap */
	int windupTicks;        /* beam windup budget to the start line (0: none) */
	int partialEdges;       /* write the best chain after this many edges (0: all) */
	const char *seed;       /* a plan to resume from instead of a windup */
	int seedTicks;
	const char *ruler;      /* a tool-generated line to guide the chain */
	int sweep;              /* build the line from the swept platform edges */
	int goalPlat;           /* stop the swept path at this platform, -1 finish */
	float goalPoint[3];     /* or at the platform nearest this point */
	int hasGoalPoint;
	float maxSpeed;         /* ignore swept edges slower than this */
	int verbose;
} platChainCfg;

void platChainDefaults( platChainCfg *c );
/* Runs the route if it is not built, then the chain. Returns the measured
 * run in ms, -1 when no chain reached the finish. */
int platChain( platWorld *pw, const platChainCfg *cfg, const char *planOut,
	const char *reportOut );

void platDefaults( platParams *p );
platWorld *platBuild( const simWorld *w, const platParams *p );
/* Open the build and sweep cache for these parameters, or NULL. */
platWorld *platCacheLoad( const simWorld *w, const platParams *p, int sweep );
/* Write the built world and, when sweep is set, its swept edges. */
[[nodiscard]] int platCacheWrite( platWorld *pw, int sweep );
/* Release an mmapped world; platFree calls this for a cached one. */
void platCacheFree( platWorld *pw );
/* Tell the kernel whether the next pass is a random search or linear. */
void platCacheAdvise( platWorld *pw, int random );
void platFree( platWorld *pw );

int platCellCount( const platWorld *pw );
int platCount( const platWorld *pw );
const platCell *platCellAt( const platWorld *pw, int i );
const platform *platAt( const platWorld *pw, int i );
/* the cell a standing origin is on, -1 none */
int platLocate( const platWorld *pw, const float *origin );

/* a single flight, rolled now (not memoized): for probes and verification */
void platFly( const platWorld *pw, int site, int heading, int speedIdx, int mode, platFlight *out,
	float (*track)[3], int trackCap, int *trackCount );
/* a wall turn: fly at the face at this speed and heading, steer at the
 * aim point, then keep the tangent after the contact. Returns 1 when the
 * contact was on the face and the runner landed. */
int platFlyWall( const platWorld *pw, int site, int face, int speedIdx, float headingDeg, float aimT,
	platFlight *out, platWallTurn *wt, float (*track)[3], int trackCap, int *trackCount );
/* the same from a live state (a cut on a plan), mid-air or on the floor */
int platFlyWallFrom( const platWorld *pw, simPlayer start, int face, float aimT, int jump,
	platFlight *out, platWallTurn *wt, float (*track)[3], int trackCap, int *trackCount );
int platSiteCount( const platWorld *pw );
const platSite *platSiteAt( const platWorld *pw, int i );
int platFaceCount( const platWorld *pw );
const platFace *platFaceAt( const platWorld *pw, int i );
const platFaceSample *platFaceSampleAt( const platWorld *pw, int i );
int platSpeedCount( void );
float platSpeed( int idx );
int platModeCount( void );
const char *platModeName( int mode );
int platFlightHeadings( void );

/* the route: returns the number of steps, < 0 when no route */
int platRoute( platWorld *pw, const char *rulerOut, const char *landingsOut );

/* outputs */
int platWriteJson( const platWorld *pw, const char *path );
int platWriteTop( const platWorld *pw, const char *path, float scale );
int platWriteSide( const platWorld *pw, const char *path, float scale );
int platWriteReport( const platWorld *pw, const char *path );

/* puffling platforms <bsp> [options] */
int platformsMain( const simWorld *w, int argc, char **argv );

#endif
