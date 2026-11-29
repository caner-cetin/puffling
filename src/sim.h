/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Deterministic movement simulator: the engine's own collision model
 * (cm_*.c) and the DeFRaG CPM pmove (bg_pmove_cpm.c/bg_slidemove_cpm.c),
 * stepped one competition pmove at a time. The DeFRaG server quantizes
 * every usercmd to exactly one move at SIM_STEP_MS (8 ms, 125 fps,
 * verified against engine traces), so state here advances exactly like
 * the real game. */
#ifndef PUFFLING_SIM_H
#define PUFFLING_SIM_H

#include "q_shared.h"
#include "cm_public.h"
#include "bg_public.h"
#include "cpm.h"
#include <limits.h>
#include <math.h>

/* The simulator writes engine structures and reads QVM-shaped state; these
 * are the layout assumptions its byte-level state files and traces rely on. */
static_assert( sizeof( float ) == 4, "the simulator assumes 32-bit floats" );
static_assert( sizeof( int ) == 4, "the simulator assumes 32-bit ints" );
static_assert( CHAR_BIT == 8, "the simulator assumes 8-bit bytes" );

#ifndef SIM_STEP_MS
#define SIM_STEP_MS 8
#endif

/* Historical name retained for existing plans. The QVM uses 0x8000 as
 * its CPM selector, including in dry air (see bg_slidemove_cpm.c). */
#define SIM_PMF_WATER 0x8000

/* The move length. CPM runs the community 8 ms tick (125 fps, pmove_msec
 * 8); every search step uses it. */
extern int simStepMs;

/* The CPM double-jump window, in the playerState stat the CPM pmove owns. */
static inline int simJumpActive( const playerState_t *ps ) {
	return ps->stats[SIM_STAT_JUMPTIME] > 0;
}

/* A game-side trigger the movement code alone cannot express. The qagame
 * QVM owns these (id's g_trigger.c, inherited by DeFRaG); the sim applies
 * them per command, the way the engine's G_TouchTriggers does: right
 * after Pmove, a zero-length box overlap against the trigger brush.
 *
 * A teleport can be several brushes with a gap between them (df_cpma3x-4's
 * south upper-level pad has east and west brushes and an open centre over
 * the ramp), so keep each brush box and test them separately. mins/maxs
 * is the union, for reporting and for the push aim. */
#define SIM_TRIGGER_BOXES 8
#define SIM_MAX_HURTS 32
typedef struct {
	vec3_t mins, maxs;   /* union of the trigger brush boxes */
	int boxCount;
	vec3_t boxMins[SIM_TRIGGER_BOXES], boxMaxs[SIM_TRIGGER_BOXES];
	vec3_t dest;          /* the target_teleporter's origin */
	vec3_t angles;        /* its s.angles: "angle" yaw, zero when absent */
	int handle;           /* the inline model's clip handle: the touch test is
	                       * the engine's own zero-length box trace against it */
} simTeleport;

typedef struct {
	vec3_t mins, maxs;   /* union of the trigger brush boxes */
	int boxCount;
	vec3_t boxMins[SIM_TRIGGER_BOXES], boxMaxs[SIM_TRIGGER_BOXES];
	vec3_t launch;       /* AimAtTarget's origin2: velocity is SET to this */
} simPush;

typedef struct {
	vec3_t mins, maxs;   /* union of the trigger brush boxes */
	int boxCount;
	vec3_t boxMins[SIM_TRIGGER_BOXES], boxMaxs[SIM_TRIGGER_BOXES];
	int damage;          /* the "dmg" key; kragle-funrun's pit is 9999 */
} simHurt;

typedef struct {
	vec3_t mins, maxs;         /* the brush's bounds at its spawn position */
	vec3_t boxMins[8], boxMaxs[8];
	int boxCount;
	float speed;              /* seconds for one bob cycle (default 4) */
	float height;             /* amplitude either side of spawn (default 32) */
	float phase;
	int axis;                 /* 0 z, 1 x, 2 y (spawnflags 1 and 2) */
} simMover;

typedef struct {
	char name[MAX_QPATH];
	int checksum;
	vec3_t spawnOrigin;
	float spawnYaw;
	qboolean hasStart, hasFinish;
	clipHandle_t startHandle, finishHandle;
	vec3_t startMins, startMaxs, finishMins, finishMaxs;
	int startWaitMs;         /* trigger_multiple rearm interval */
	simTeleport teleports[16];
	int nTeleports;
	simPush pushes[8];
	int nPushes;
	simHurt hurts[SIM_MAX_HURTS];  /* bull-highway has 12 */
	int nHurts;
	simMover movers[8];
	int nMovers;
	vec3_t rlOrigins[8];       /* weapon_rocketlauncher pickups; kragle has three */
	int rlCount[8];            /* ammo each gives: the entity's count, else 10 */
	int rlRespawnMs[8];        /* the entity's wait, else g_weaponRespawn's 5 s;
	                            * -1 never */
	int nRL;
	/* item_health* pickups: the item's own quantity decides the cap (5
	 * and 100 go to 200, the rest to 100); count overrides the amount */
	struct { vec3_t origin; int quantity, amount, respawnMs; } healths[16];
	int nHealth;
	vec3_t enviroOrigin;      /* item_enviro pickup, if any */
	qboolean hasEnviroSpawn;
	vec3_t hasteOrigins[8];   /* item_haste pickups (cpm_1 has four) */
	int nHaste;
	/* Opt-in timed powerups and repeated stations (PUFFLING_POWERUPS=1). */
	qboolean timedPowerups;
	struct { vec3_t origin; int tag, durationMs, respawnMs; } powerups[24];
	int nPowerups;
	/* every timer trigger in entity order: 'S' start, 'C' checkpoint,
	 * 'F' finish. Checkpoints sharing a target are one checkpoint
	 * crossed in either of its brushes (cpm_1 passes t3 and t4 twice). */
	struct { vec3_t mins, maxs; char kind; char target[64]; } timers[32];
	int nTimers;
} simWorld;

typedef struct {
	qboolean active, prestep;
	vec3_t pos, velocity, start;
	int damage, age;
} simRocket;

typedef struct {
	playerState_t ps;
	int steps;              /* SIM_STEP_MS moves since simInitPlayer */
	qboolean started, finished, dead;
	int startStep, finishStep;
	int startNextTouch;
	int lastTeleport;       /* teleport index the last simStep fired, -1 none.
	                         * The nav's pad flights read it to know which
	                         * destination the game really sent the runner to. */
	int teleportCount;      /* teleports fired since simInitPlayer */
	int teleportStep;       /* steps after the last of them */
	int teleportIndex;      /* which teleport that was */
	int hasteMask;          /* item_haste pickups touched, bit i = world haste i */
	int rlNext[8];          /* step each launcher is back from its respawn; 0 = there */
	int powerupNext[24];
	int rocketDamage;        /* damage captured when the missile is fired */
	int rocketAge;
	simRocket pendingRockets[32];
	int healthNext[16];     /* the same for each health item */
	int healthMs;           /* ClientTimerActions' residual: health over 100
	                         * decays one point a second */
	int waterlevel, watertype; /* the pmove's PM_SetWaterLevel result; the
	                            * search key must not merge a swimmer with
	                            * the same position and speed in air */
	int trigSteps;          /* steps when a game trigger last fired; -1
	                         * never. Consumers that pattern-match on
	                         * velocity jumps (wall-slam detectors) must
	                         * skip this tick: the trigger set the
	                         * velocity, the world did not eat it. */
	/* weapon state: the rocket launcher and envirosuit pickups, and
	 * one projectile in flight (the refire rate is 800 ms, so one at
	 * a time covers the legacy hop search). The opt-in powerup path also
	 * retains up to 32 older projectiles in pendingRockets. The
	 * explosion applies id's G_RadiusDamage knockback: up to 500 ups
	 * of impulse from a point-blank hit, mostly upward because the
	 * push direction is raised 24 units above the explosion-to-runner
	 * line (g_combat.c: "push the center of mass higher than the
	 * origin so players get knocked into the air more"). */
	qboolean hasRL, hasEnviro;
	qboolean hasHaste;      /* item_haste taken: ps.speed 416 from the next command */
	qboolean rocketInFlight;
	qboolean rocketPrestep;   /* the next move is fire_rocket's 50 ms prestep */
	vec3_t rocketPos, rocketVel;
	vec3_t rocketStart;     /* the missile's trBase, for the impact snap */
} simPlayer;

typedef struct {
	int forward, right, up;   /* -127..127 */
	float yaw, pitch;         /* degrees; quantized to SHORT like the engine */
	int attack;               /* 1 = hold the attack button this command */
	int weapon;               /* 0 = keep the current weapon, else WP_* */
} simCmd;

/* ---- collision contacts ----
 * Every pmove trace is a candidate: the movement code makes a ground
 * probe at the start and end of each step and up to two slide moves plus
 * the step-up sequence in between. The LAST trace is always the closing
 * ground probe, so classifying a step from "the last trace" would see a
 * floor under a wall slam. The step instead keeps the contact that
 * removed the most speed along its own plane: only that one explains the
 * velocity change, and a trace the move resolves elsewhere (a stair riser
 * restored by PM_StepSlideMove, a wall inside a PMF_TIME_LAND skim) can
 * be told apart because it removes nothing. */
typedef enum {
	SIM_CONTACT_NONE = 0,
	SIM_CONTACT_FLOOR,     /* normal.z >= MIN_WALK_NORMAL: floor or ramp */
	SIM_CONTACT_CEILING,   /* normal.z <= -0.5: head bump */
	SIM_CONTACT_STEP,      /* a stair/ledge the step move resolved */
	SIM_CONTACT_ENTITY,    /* another player or entity, not world geometry */
	SIM_CONTACT_WALL,      /* a world face that took speed along its normal */
	SIM_CONTACT_GRAZE      /* a world contact that cost little */
} simContactClass;
#define SIM_CONTACT_CLASSES 7

/* bg_local.h's MIN_WALK_NORMAL: a contact with normal.z at or above this
 * is surface the runner can stand on, so a landing there is never a wall */
#define SIM_WALK_NORMAL 0.7f

typedef struct {
	qboolean hit;          /* at least one blocking contact this step */
	int cls;               /* simContactClass of the decisive contact */
	int steps;             /* p->steps after the step */
	float fraction;        /* trace fraction of the decisive contact */
	vec3_t normal;         /* its plane normal */
	qboolean startsolid;   /* the move started inside the surface */
	qboolean allsolid;
	int contents;          /* CONTENTS_* of the surface hit */
	int surfaceFlags;      /* SURF_* of the surface hit */
	int entityNum;         /* ENTITYNUM_WORLD for a map brush */
	float closing;         /* -(v . n) at the trace, ups */
	float loss;            /* speed removed along n over the step, ups */
	float preSpeed, postSpeed;   /* horizontal, across the step */
	float zDelta;          /* origin rise across the step, units */
	int pmTime;            /* ps.pm_time after the step: a nonzero value is
	                        * a PMF_TIME_LAND skim window still running */
	vec3_t origin;         /* origin at the end of the step */
} simContact;

/* the decisive contact of the last simStep, and the last blocking trace
 * it made (which the decisive one usually is not). Thread-local: dp.c,
 * tbeam.c and the parallel sims each step their own runner. */
extern thread_local simContact simStepContact;
extern thread_local simContact simLastContact;

/* PUFFLING_CRASH: 1 normal (default, the contact classifier), 2 speed (the
 * old pre/post horizontal speed heuristic), 0 off. Read once at
 * simLoadWorld. */
extern int simCrashMode;
#define SIM_CRASH_OFF 0
#define SIM_CRASH_NORMAL 1
#define SIM_CRASH_SPEED 2
/* speed a world face must remove along its normal to count as a slam,
 * PUFFLING_SLAM_SPEED, default 150 ups: about the 160-180 ups/s clean air
 * steering adds, so a contact that costs a second of steering is a slam */
extern float simSlamSpeed;

/* ps.gravity for a freshly placed player. The QVM's df_promode sets
 * g_gravity 800 (the mod default); the 25.904 cpm_1 demo's arcs fit 750,
 * and the gate's --gravity reproduces that server. A state imported from a
 * file keeps its own ps.gravity. */
extern int simGravity;
void simSetGravity( int value );

void simLoadWorld( simWorld *w, const char *bspPath );
/* The CPM pmove entry, linked from bg_pmove_cpm.c. */
void Pmove( pmove_t *pmove );
/* Spawn at the map's info_player_start and let the fall settle, mirroring
 * the engine's one-second script settle. */
void simInitPlayer( const simWorld *w, simPlayer *p );
/* The same, from an explicit state: replay experiments and search seeds. */
void simInitPlayerAt( const simWorld *w, simPlayer *p, const vec3_t origin, float yaw );
/* An explicit mid-run state with no settle. A settle would drop a runner
 * that is airborne at the state's origin to the floor before the first
 * command, so a state imported from a demo or a search frontier is placed
 * exactly where it was. */
void simPlacePlayer( const simWorld *w, simPlayer *p, const vec3_t origin, float yaw );

/* One SIM_STEP_MS move. The player state is a plain struct: save and
 * restore are memcpy of simPlayer. */
void simStep( const simWorld *w, simPlayer *p, const simCmd *cmd );

/* BG_PlayerTouchesItem: the game's item pickup test against an item's
 * resting origin. Asymmetric in x (-50..+44), +/-36 in y and z. */
int simTouchesItem( const vec3_t player, const vec3_t item );

/* DeFRaG run time between the start and finish trigger touches, in ms. */
int simRunTimeMs( const simPlayer *p );
/* set by a move whose velocity came within simSnapMargin of a .5 rounding
 * tie: the engine may round it the other way. Searches clear it before a
 * step and refuse the move when it is set. Per thread */
extern thread_local int simSnapFragile;
extern float simSnapMargin;

/* hot leaf: the horizontal speed test runs in every hop, beam and lattice
 * booking. The out-of-line call showed up 46 times in the linked binary;
 * always_inline folds it into those callers so the square root stays in
 * their own instruction stream. The expression is unchanged (two
 * multiplies, an add and sqrtf), and every caller here builds with the
 * same contraction flags as sim.c, so the floating-point result is the
 * same as the out-of-line definition. */
static inline __attribute__(( always_inline )) float simXY( const playerState_t *ps ) {
	return sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] );
}

/* box trace against the world, engine sv_world semantics (entityNum set) */
void simTraceBox( trace_t *tr, const vec3_t start, const vec3_t end,
	const vec3_t mins, const vec3_t maxs, int mask );
/* The trigger brush boxes of a brush model: its trigger-content brushes
 * in the world list when the BSP model leaf holds a different brush, else
 * the model header as one box. Returns the box count. */
int simLiquidBoxes( vec3_t *mins, vec3_t *maxs, int max );
int simNearLiquid( const vec3_t point );
int simModelTriggerBoxes( clipHandle_t handle, vec3_t *mins, vec3_t *maxs, int max );
/* Engine traps the movement code calls; shim.c provides them. */
void trap_SnapVector( float *v );
void BotDrawDebugPolygons( void ( *drawPoly )( int color, int numPoints, float *points ), int value );
/* hot leaf: a one-field predicate called at every state check in the
 * searches and stitches. The baseline linked binary kept 63 out-of-line
 * calls to it; always_inline makes each one a load and test. */
static inline __attribute__(( always_inline )) int simGrounded( const playerState_t *ps ) {
	return ps->groundEntityNum != ENTITYNUM_NONE;
}

#endif
