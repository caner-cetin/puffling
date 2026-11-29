/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef PUFFLING_STITCH_H
#define PUFFLING_STITCH_H

#include "sim.h"
#include "plan.h"

typedef struct {
	float x, y, z, clear, vx, vy;
	int air;              /* a launch flight sample: airborne, no floor */
	float launchYaw;      /* the launch's approach heading, when air */
	int hasLaunchYaw;
	int warp;             /* a teleport destination: the game moves the
	                       * runner here from the point before, so the
	                       * segment between them has no arc and no floor */
	int zone;             /* warps up to and including this point */
} refPoint;

typedef struct {
	int forward, right, jumpFrom, jumpLen;
	float yaw;
} stitchAction;

typedef struct {
	int windowTicks;        /* commands per stitch window */
	float tol;              /* re-anchor radius around a reference point */
	int look;               /* top-K candidates re-checked one window ahead */
	float velW;              /* weight of the recorded velocity profile in scoring */
	float vmul;              /* scale of the record's speed profile in the chase */
	float defW;              /* opt-in weight of the one-sided speed deficit */
	float apexCut;           /* shift sharp corners inward by up to this many units */
	const char *refPath;   /* "x y vx vy" lines, the world-record line */
	const char *outPlan;
} stitchCfg;

/* Reconstruct an input plan that follows a recorded trajectory (the world
 * record demo's positions and velocities), greedily per window: each window
 * tries a grid of constant commands and re-anchors at the furthest
 * reference point it reaches, so the plan never drifts off the recorded
 * line. Returns the DeFRaG run ms, -1 if unfinished. */
int searchStitch( const simWorld *w, const stitchCfg *cfg, plan *out );

/* The same chase starting from a live mid-run state instead of the spawn:
 * used to re-stitch a plan suffix after a segment has been re-searched. */
int stitchFrom( const simWorld *w, const char *refPath, const simPlayer *entry, plan *out );

/* stitchFrom with a full config, for callers that want apex cuts or
 * other chase settings on the re-stitched suffix */
int stitchFromCfg( const simWorld *w, const stitchCfg *cfg, const simPlayer *entry, plan *out );

/* Pre-start circle jump combined with a course re-stitch; returns run ms. */
int prestartRun( const simWorld *w, const char *refPath, int beamWidth,
	int ticks, float apexCut, float gatePast, plan *out );

/* Whole-course window-lattice DP; returns run ms, -1 if no finish. */
/* the DP's merge key for a state; heightKey 1 adds the height bucket and
 * the jump window, 0 is the flat key, -1 defaults to 1 (CPM) */
long long dpStateKey( const simWorld *w, const simPlayer *p, const refPoint *refs,
	const float *arc, int refCount, int heightKey );
int searchDP( const simWorld *w, const char *refPath, int maxTicks, int layerCap, int threads, float speedW, int diverse, int fine, plan *out );

/* shared polyline machinery, for searches that use the demo line as a
 * progress ruler rather than a target */
int stitchLoadLine( const char *path, const simWorld *w, refPoint **outRefs );
/* A nav ruler's declared launch cap (# nav max-launch-speed), 0 when it
 * says nothing. The search rebuilds the field from the same graph the
 * ruler came from, so a 1600-ups route must not grow 2700-ups edges
 * again. */
extern float stitchNavMaxLaunch;
/* A nav ruler's pad switch (# nav pads 1): the field must include the
 * floating teleport volumes the ruler was drawn through. */
extern int stitchNavPads;
/* the lattice never reads the ruler's field (its hops and keys use the
 * polyline projection), so it sets this to skip loading one */
extern int stitchNavFieldOff;
float *stitchBuildArc( const refPoint *refs, int refCount );
float stitchProject( const refPoint *refs, const float *arc, int refCount,
	int *seg, const float *origin, float *cross );
/* the polyline projection alone, for aiming: the lookahead point must be
 * an arclength on the ruler, not the nav field's progress */
float stitchProjectLine( const refPoint *refs, const float *arc, int refCount,
	int *seg, const float *origin, float *cross );
/* the arclength to aim at from sNow. A launch flight is never a place to
 * run to: on the floor near one, aim *yawOut is the heading to take and
 * the return is -1; airborne, the aim is the flight's landing. */
float stitchAimArc( const refPoint *refs, const float *arc, int refCount,
	float sNow, float look, int airborne, float *yawOut );
void stitchPointAt( const refPoint *refs, const float *arc, int refCount,
	float s, refPoint *out );
int stitchBuildActions( const simWorld *w, const simPlayer *p, const refPoint *aim,
	stitchAction *out, int cap );
void stitchApplyAction( const simWorld *w, simPlayer *p, const stitchAction *a,
	const stitchCfg *cfg, plan *out );

#endif

/* Hop-graph search: one closed-form hop per edge, heading choice per
 * layer; ruler only, no recorded velocities needed. Returns run ms. */
int searchHops( const simWorld *w, const char *refPath, int layerCap,
	float look, int headings, plan *out );

/* one closed-form hop: analytic strafe toward the ruler aim plus `offset`
 * (re-aimed each tick), jump chained, until the tick after the next
 * landing (or tickCap). Returns rows used. Exposed for the lattice A*. */
int hopGraphRoll( const simWorld *w, const refPoint *refs, const float *arc,
	int refCount, float look, simPlayer *p, float offset, int tickCap,
	plan *out, int *tookOff );
/* the same hop with a forced strafe side (-1 or +1); 0 keeps the
 * analytic side choice */
int hopGraphRollSide( const simWorld *w, const refPoint *refs, const float *arc,
	int refCount, float look, simPlayer *p, float offset, int sideForce,
	int tickCap, plan *out, int *tookOff );
/* the explicit jump modes the hop graph can sample */
#define HOP_JUMP_AUTO 0   /* jump on the landing tick when the arc fits */
#define HOP_JUMP_FORCE 1  /* always jump when headroom fits */
#define HOP_JUMP_RIDE 2   /* never jump: ride the floor */
#define HOP_JUMP_SKIM 3   /* a hard landing opens the 250 ms PMF_TIME_LAND
                           * window; ride a wall that ends inside it, aiming
                           * along the face, and leave the wall at speed */
#define HOP_JUMP_WALK 4   /* never jump, no air pre-press: a short ground
                           * run along the ruler, for a lip that must be
                           * rounded on foot (the lattice's --walk-hop) */
/* the same hop with an explicit jump mode (HOP_JUMP_* constants).
 * refs and arc are the loaded ruler (stitchLoadLine/stitchBuildArc), and
 * every caller rejects refCount <= 0 before rolling: the aim path is live
 * on every tick. */
int hopGraphRollMode( const simWorld *w, const refPoint *refs, const float *arc,
	int refCount, float look, simPlayer *p, float offset, int sideForce,
	int jumpMode, int tickCap, plan *out, int *tookOff );
/* true when the last hopGraphRoll lost a wall-slam of speed (several
 * hundred ups in one tick); the caller may treat that hop's end state
 * as junk before it enters the search tree */
int hopGraphCrashed( void );
/* slams the last hopGraphRoll counted; the lattice prices each one */
int hopGraphSlamCount( void );
/* read the hop env switches (and scan overbounce bands) before threads */
void hopPrepare( const simWorld *w );
/* the speed those slams removed along their own normals, ups */
float hopGraphSlamLoss( void );

/* all walkable floor levels at a point, topmost first */
int rulerFloorsAt( const simWorld *w, float x, float y, float *zOut, int maxOut );

/* A* ruler generation from the map's own collision model. rawPath, when
 * not NULL, also receives the unsimplified A* chain. loose selects the
 * original either-endpoint shortcut test over the height-tracking one
 * (Lava Ledges needs it: its straights fly over floor-less sections). */
int rulerGenerate( const simWorld *w, const char *outPath, float sampleEvery, const char *rawPath, int loose );
