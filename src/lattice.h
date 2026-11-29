/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The hop-lattice A*: a deterministic best-first search over the same
 * closed-form hop edges the rest of the tool uses. The state is the full
 * player state, the cost is the game time the hop really consumed, and
 * the Recast cost-to-go field supplies the heuristic. No sampling, no
 * seeds: one run is reproducible. */
#ifndef PUFFLING_LATTICE_H
#define PUFFLING_LATTICE_H

#include "sim.h"
#include "plan.h"

typedef struct {
	double seconds;      /* search budget after the ruler and prestart */
	float weight;        /* initial ARA* heuristic inflation; 1.0 is plain A* */
	float look;          /* aim lookahead along the ruler, units */
	float hSpeed;        /* speed the distance heuristic is divided by */
	qboolean hSpeedAuto; /* --h-speed auto: main reruns the search above
	                      * the fastest state it saw (latticeSpeedSeen) */
	int recordMs;        /* a known run time: an h-speed below the ruler
	                      * over it overestimates even a human's pace.
	                      * Raises the h-speed in auto mode, warns
	                      * otherwise; never lowers it (0 = off) */
	float bucket;        /* bucket scale; 0.5 is twice as fine, 2.0 half */
	float midBucket;     /* coarse bucket scale in the middle (0 = use bucket) */
	float endBand;       /* arc distance from start/finish using fine bucket */
	int maxHops;         /* roll 1..maxHops hops per edge (default 1) */
	qboolean jumpModes;  /* sample jump modes (1 force jump, 2 ride) vs 0 auto */
	qboolean skimModes;  /* also sample the PMF_TIME_LAND wall skim (3); with
	                      * jumpModes off, sample auto and skim */
	qboolean reopt;      /* per-hop 1-D heading re-optimization after search */
	int maxStates;       /* arena cap, states */
	int headings;        /* heading offsets sampled per hop (odd is best) */
	float headingRange;  /* half-width of the heading fan, degrees; 30 is the
	                      * old fixed fan, a corner that needs a U-turn
	                      * wants 90 or more */
	qboolean sides;      /* try both strafe sides per heading */
	int walkHop;         /* extra no-jump edge: ticks the walk may run (0 = off) */
	int tickCap;         /* most ticks one hop may roll */
	const char *hopsOut; /* write the chosen hop list here for `optim`
	                      * (NULL = do not write it) */
	const char *rulerPath; /* the ruler, recorded in the hop list */
	qboolean prestart;   /* run the circle-jump windup first */
	qboolean crashJunk;  /* discard wall-slam survivors */
	float crashPrice;    /* ms charged per slam (0 = free); steers without
	                      * rejecting a route that must scrape a wall */
	float crashLossPrice; /* ms charged per ups of measured normal loss
	                       * (0 = off): a 794-ups clip costs about 0.8 s */
	float coarse;        /* cell size of the heuristic field, units; the
	                      * ruler stays at the nav default 8. 0 and 8 load
	                      * the fine field */
	float maxLaunchSpeed; /* nav launch cap; 0 uses the nav default (1600)
	                       * or the ruler's declared cap */
	qboolean pads;       /* include the floating teleport volumes in the nav */
	float maxCross;      /* prune children farther than this from the ruler
	                      * (0 = off) */
	qboolean noNav;
	qboolean hasGoal;    /* a grounded landing in goalBox ends a route like the
	                      * finish does, so a search to a point before the
	                      * finish converges instead of burning its budget */
	float goalBox[6];    /* x0 x1 y0 y1 z0 z1 */
	qboolean goalNeedsRL; /* the goal counts only with the rocket launcher held,
	                       * for a handover to a rocket jump */
	int goalAmmo;         /* ...and only with this many rockets or more */
	int goalHealth;       /* ...and only with this much health or more: the
	                       * handover before a rocket jump needs the health
	                       * the rest of the run spends */
	float goalSpeed;      /* ...and only at this horizontal speed or more: a
	                       * goal priced by time alone hands over standing */
	float stallSeconds;  /* stop once the best route has not improved for this
	                      * long (0 = run to the time limit): the 77 search
	                      * found 65,712 ms at 7 s and spent 46 s on 72 ms */
	float fanSpeed;      /* above this speed narrow the heading fan to
	                      * range * fanSpeed / speed (0 = the full fan) */      /* order the frontier by ruler arc even when a nav
	                      * cache exists: a teleport route the Recast field
	                      * cannot see needs the ruler's own progress */
	qboolean windupFan;  /* fan the windup over crossing directions and
	                      * search each in its own process */
	qboolean cornerWindup; /* hand the windup over at the first corner past
	                        * the line, not at the line itself: the beam
	                        * crosses turned and rides the corner face */
	int windup;          /* with the fan, search only this windup (-1: all) */
	qboolean hasWindupTo; /* hand over after a second grounded gate, the
	                       * launch lip, rather than at the start line */
	float windupTo[2];   /* that lip's x y */
	int windupLoopCount;      /* --windup-loop: gates the windup laps */
	float windupLoop[16][2];  /* before it crosses the line (0: off) */
	int windupLoopTicks;      /* its beam horizon (default 900) */
	int windupLoopWidth;      /* its beam width (default 256) */
	int windupLoopBands;      /* one windup root per crossing-vz band (default 1) */
	const char *prefix;  /* a plan to hand over from instead of windups: each
	                      * cut along it becomes a root */
	float cutFrom, cutStep;  /* ruler arcs of the first cut and the spacing */
	int cutTick;         /* exact prefix tick to hand over at (-1: use arcs) */
	int cutOffset;       /* ticks to roll past the cut landing before the
	                      * handover, so the root keeps the plan's jump */
	qboolean cutAir;     /* cut on the first airborne tick past each arc
	                      * instead of waiting for a landing */
	qboolean firstJump;  /* the root's first edge must jump, never ride */
	const char *archivePath; /* merge goals: a state within mergePos and
	                      * mergeVel of an archived run's state replays that
	                      * run's remaining commands, and a verified finish
	                      * counts like any other (NULL = off) */
	float mergePos;      /* units, xy and z (default 24) */
	float mergeVel;      /* ups, velocity difference (default 40) */
} latticeCfg;

void latticeDefaults( latticeCfg *c );

/* The fastest horizontal speed of any state the last runLattice made,
 * windups and fan children included. The heuristic divides the
 * remaining distance by hSpeed, so a state faster than hSpeed means the
 * estimate was pessimistic there and the search pruned toward that
 * pace. It is not a cap on the runner. */
extern float latticeSpeedSeen;
/* the h-speed the last runLattice used, after --record-ms */
extern float latticeSpeedUsed;

/* Runs the search and appends the windup (when enabled) and the winning
 * hops to `out`. Returns the DeFRaG run in ms, -1 when no run finished. */
[[nodiscard]] int runLattice( const simWorld *w, const char *ruler, const latticeCfg *cfg, plan *out );

#endif
