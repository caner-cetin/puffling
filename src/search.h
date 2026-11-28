/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Movement search: scripted baselines, beam search over discrete movement
 * keys and yaw choices (Phase 2), CEM and CMA-ES refinement (Phase 3).
 * Every candidate is a full player state stepped through the real pmove;
 * diversity is kept by state buckets, not by score alone. */
#ifndef PUFFLING_SEARCH_H
#define PUFFLING_SEARCH_H

#include "sim.h"
#include "plan.h"

typedef enum {
    BASE_WALK,          /* hold forward, no jumps */
    BASE_HOP,            /* hold forward, hold jump */
    BASE_FIXED_STRAFE,   /* fixed-yaw W+strafe, hold jump */
    BASE_ANALYTIC        /* per-tick analytic strafe yaw, the cl_tas rule */
} baselineKind;

/* One decision of the beam search: movement keys, yaw policy and jump
 * policy held for macroTicks commands. */
typedef struct {
    int forward, right;          /* -127..127 */
    int yawOff;                  /* offset in degrees from the policy base */
    int jump;                    /* 0 release, 1 press */
} beamAction;

typedef struct {
    int beamWidth;               /* candidates kept per decision */
    int macroTicks;              /* commands per decision */
    int totalTicks;             /* search horizon, 8 ms commands */
    vec3_t dir;                  /* progress direction (unit, XY plane) */
    float startX, startY, startZ, startYaw;
    /* gates: ordered waypoints along the course. Reaching gate k scores k.
     * The reference line comes from the archived world-record demo. */
    float ( *gates )[2];
    int gateCount;
    qboolean spawnAtWorldStart;   /* use the map spawn instead of startX..Z */
    const simPlayer *entryState;  /* start from this live state instead of a spawn */
    qboolean speedPastGates;      /* score pure speed once every gate is passed */
    qboolean groundedGates;       /* a gate counts only on the floor: a start
                                   * line over a pit hands over at the last
                                   * ground before it, not in the air */
    qboolean stopAtLastGate;      /* freeze the fastest grounded state that
                                   * reaches the last gate: the launch lip's
                                   * takeoff speed, not the air after it */
    qboolean dodgeLine;           /* the line must be crossed facing cfg->dir;
                                   * a wrong-way touch starts the clock on a
                                   * state the course then has to turn around */
    qboolean crossHandover;       /* the line crossing is terminal, scored by
                                   * its velocity along dir, or toward
                                   * crossAim when hasCrossAim */
    qboolean hasCrossAim;
    float crossAim[2];
    float loopCrossVzLo, loopCrossVzHi; /* the loop crossing's vz band (grounded: 0) */
    qboolean loopGates;           /* the gates are a windup loop before the
                                   * line: a touch of the line before the
                                   * last gate is discarded, and after it the
                                   * beam ranks by velocity toward crossAim */
    const char *outPlan;
} beamCfg;

/* Run a scripted baseline; writes the plan and returns xy speed. */
float searchBaseline( const simWorld *w, baselineKind kind, const beamCfg *cfg, plan *out );

/* Beam search; writes the best plan into cfg->outPlan and returns the
 * projected progress along cfg->dir. Prints its own report. */
float searchBeam( const simWorld *w, const beamCfg *cfg, plan *out );

/* The analytic strafe yaw: the view yaw that leaves the most speed after
 * one air move. CPM's pure side strafe (wishspeed 30, accel 70) sits at
 * 90 - asin(13.2/speed), see cpmact.h. */
float searchAnalyticYaw( const playerState_t *ps, int side, float fallbackYaw );

/* Which air pattern a snap yaw belongs to. The QVM's two accelerating
 * moves are not interchangeable: the pure side strafe's push is at most
 * 16.8 ups, the diagonal's at most accel*ps.speed*dt (3.328 with haste). */
#define SEARCH_PATTERN_CPM_SIDE 1   /* side only, wishspeed 30, accel 70 */
#define SEARCH_PATTERN_CPM_DIAG 2   /* W+strafe, ps.speed, accel 1 */

/* The yaw on this pattern whose snapped one-step speed is the highest,
 * scanned around the pattern's own analytic law. */
float searchSnapYawPattern( const playerState_t *ps, int side,
	float fallbackYaw, int pattern, double *speedOut );

/* The air keys the analytic yaw belongs to: CPM holds the strafe key alone
 * (wishdir 90 degrees off, the 30/70 strafe branch). */
void searchAirKeys( int side, int *forward, int *right );

/* The yaw on the same strafe side that leaves the most horizontal speed
 * after the engine rounds the velocity: pmove ends by rounding every
 * component to an integer, so the 16.8 ups air push lands as (17,0),
 * (16,5), (15,8)... by its direction, and near the edge of a rounding
 * zone it points far more along the velocity than the continuous optimum
 * (q3df-doc section 3, "snap manipulation"). Air moves only: the strafe
 * key alone, no jump key. Returns the analytic yaw when nothing beats it. */
float searchSnapYaw( const playerState_t *ps, int side, float fallbackYaw );
float searchSnapYawSpeed( const playerState_t *ps, int side, float fallbackYaw, double *speedOut );
extern int searchBeamNoSlams;  /* beam drops candidates that slam a wall */

/* True if walkable ground is within the next ticks of free fall; used to
 * press jump just before the landing tick. The plane variant also hands
 * back the landing surface's normal. */
qboolean searchLandingNear( const simWorld *w, const playerState_t *ps, int ticks );
qboolean searchLandingPlane( const simWorld *w, const playerState_t *ps, int ticks, vec3_t normal );

/* The ground plane under the player's feet, one short trace down. */
qboolean searchGroundPlane( const simWorld *w, const playerState_t *ps, vec3_t normal );

/* The vz a first grounded move on this plane gives the current velocity:
 * PM_WalkMove clips it onto the plane and renormalizes it to the
 * pre-clip length, so an up-slope ridden to its top edge launches with
 * this vz and the whole speed preserved, while a jump would replace
 * the vz with a flat 270. Riding pays above JUMP_VELOCITY. */
float searchSlopeRedirect( const playerState_t *ps, const vec3_t normal );

/* Circle-jump windup for course starts: a beam chase from the spawn
 * through one gate past the start line, scoring pure speed past it
 * (the timer only starts at the line, so speed built before it is
 * free). The beam's own action set turns on the ground to build
 * speed: the circle jump. The handover is not the line crossing but
 * the align gate, further along the course line: a windup that
 * crosses fast but facing the wrong way hands the hop search a state
 * it spends its whole budget turning around (the marathon's U-turn
 * start measured exactly that). Falls back to the crossing state
 * when the beam never reaches the align gate. */
int searchPrestart( const simWorld *w, float gateX, float gateY,
	float alignX, float alignY, float dirX, float dirY, int beamWidth,
	int totalTicks, plan *out, simPlayer *entry );

/* A start line that hangs over a pit cannot be stood in. Hand over on
 * the last floor before it instead, on the fastest grounded state the
 * beam finds there; the hop search's first jump then crosses the line
 * and the pit in one move. */
int searchPrestartGrounded( const simWorld *w, float gateX, float gateY,
	float dirX, float dirY, int beamWidth, int totalTicks, plan *out, simPlayer *entry );
/* Cross gate 1, then gate 2, and hand over the fastest grounded state at
 * gate 2 (the start straight's launch lip). */
int searchPrestartGroundedTo( const simWorld *w, float gateX, float gateY,
	float toX, float toY, float dirX, float dirY, int beamWidth, int totalTicks,
	qboolean full, plan *out, simPlayer *entry );

/* The windup that hands over at the line crossing with the most
 * velocity along (dirX, dirY): the beam approaches the gate, and a
 * candidate that crosses leaves the beam as a finished windup. */
int searchWindupCross( const simWorld *w, float gateX, float gateY,
	float dirX, float dirY, int beamWidth, int totalTicks, plan *out, simPlayer *entry );
/* the same, scored by the velocity toward a point (the first corner):
 * a crossing pointed at the corner from where it crosses */
int searchWindupLoop( const simWorld *w, const float ( *gates )[2], int gateCount,
	float crossVzLo, float crossVzHi, float aimX, float aimY, int beamWidth, int totalTicks, plan *out, simPlayer *entry );
int searchWindupAim( const simWorld *w, float aimX, float aimY,
	int beamWidth, int totalTicks, plan *out, simPlayer *entry );

/* Gate-based beam over a course: minimizes the DeFRaG run time between the
 * map's start and finish triggers. Returns the run ms, -1 if no finish. */
int searchCourse( const simWorld *w, const beamCfg *cfg, plan *out );

/* Reconstruct an input plan that follows a recorded trajectory (the world
 * record demo's positions and velocities), greedily per window: each window
 * tries a grid of constant commands and re-anchors at the furthest
 * reference point it reaches. Returns the DeFRaG run ms, -1 if unfinished. */

#endif
