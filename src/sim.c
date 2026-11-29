/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "prof.h"
#include "sim.h"
#include "contactclass.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static simWorld *s_world;

int simStepMs = SIM_STEP_MS;

int simGravity = 800;

void simSetGravity( int value ) {
	if ( value > 0 && value < 4000 ) simGravity = value;
}

int simCrashMode = SIM_CRASH_NORMAL;
float simSlamSpeed = 150.0f;

/* the pmove's velocity during the trace callback: read for the closing
 * speed, never written. NULL means the trace is not a pmove move (a
 * probe from the tool, the rocket flight), so it records no contact. */
static thread_local const playerState_t *simTracePs;

/* every blocking trace of the last step, in call order. The pmove makes
 * at most about eleven per step (ground, four slide bumps, three step-up
 * probes, four slide bumps again, step-down); sixteen is a safe cap and
 * a step that somehow makes more keeps the first sixteen, which is the
 * conservative choice: it can only miss a later contact, never invent
 * one. */
typedef struct {
	float fraction;
	vec3_t normal;
	qboolean startsolid, allsolid;
	int contents, surfaceFlags, entityNum;
	float closing;
} simCand;
constexpr int SIM_CAND_MAX = 16;
static_assert( SIM_CAND_MAX > 0, "the contact buffer needs at least one slot" );
static thread_local simCand simCands[SIM_CAND_MAX];
static thread_local int simCandCount;

thread_local simContact simStepContact;
thread_local simContact simLastContact;

static void simRecordContact( const trace_t *tr ) {
	simCand *c;
	float closing;
	if ( !simTracePs ) return;
	if ( tr->fraction >= 1.0f && !tr->startsolid && !tr->allsolid ) return;
	if ( simCandCount >= SIM_CAND_MAX ) return;
	c = &simCands[simCandCount++];
	c->fraction = tr->fraction;
	VectorCopy( tr->plane.normal, c->normal );
	c->startsolid = tr->startsolid;
	c->allsolid = tr->allsolid;
	c->contents = tr->contents;
	c->surfaceFlags = tr->surfaceFlags;
	c->entityNum = tr->entityNum;
	closing = -( simTracePs->velocity[0] * c->normal[0]
		+ simTracePs->velocity[1] * c->normal[1]
		+ simTracePs->velocity[2] * c->normal[2] );
	c->closing = closing > 0.0f ? closing : 0.0f;
}

static void simFillContact( simContact *out, const simCand *c ) {
	out->hit = qtrue;
	out->fraction = c->fraction;
	VectorCopy( c->normal, out->normal );
	out->startsolid = c->startsolid;
	out->allsolid = c->allsolid;
	out->contents = c->contents;
	out->surfaceFlags = c->surfaceFlags;
	out->entityNum = c->entityNum;
	out->closing = c->closing;
}

/* Classify the step from its contacts. loss is the speed the step really
 * removed along the contact's normal, capped by the closing speed the
 * trace saw: a clip the pmove undoes (PM_StepSlideMove restores start_v,
 * PM_SlideMove restores primal_velocity while pm_time runs) leaves zero,
 * which is exactly the difference between a wall and a skim. */
static void simClassifyStep( simPlayer *p, const vec3_t preOrigin, const vec3_t preVelocity,
	float preSpeed ) {
	vec3_t dv;
	int i, bestWall = -1;
	float bestLoss = -1.0f, bestWallLoss = 0.0f;
	float zDelta;
	simContact wallBest;
	memset( &simStepContact, 0, sizeof( simStepContact ) );
	memset( &simLastContact, 0, sizeof( simLastContact ) );
	memset( &wallBest, 0, sizeof( wallBest ) );
	simStepContact.steps = p->steps;
	simLastContact.steps = p->steps;
	if ( !simCandCount ) return;
	VectorSubtract( p->ps.velocity, preVelocity, dv );
	zDelta = p->ps.origin[2] - preOrigin[2];
	for ( i = 0; i < simCandCount; i++ ) {
		const simCand *c = &simCands[i];
		float loss = dv[0] * c->normal[0] + dv[1] * c->normal[1] + dv[2] * c->normal[2];
		simContact k;
		if ( loss < 0.0f ) loss = 0.0f;
		if ( loss > c->closing ) loss = c->closing;
		memset( &k, 0, sizeof( k ) );
		simFillContact( &k, c );
		k.steps = p->steps;
		k.loss = loss;
		k.preSpeed = preSpeed;
		k.postSpeed = simXY( &p->ps );
		k.zDelta = zDelta;
		k.pmTime = ( p->ps.pm_flags & PMF_TIME_LAND ) ? p->ps.pm_time : 0;
		VectorCopy( p->ps.origin, k.origin );
		k.cls = simContactClassify( c->entityNum, c->contents, c->normal[2],
			loss, zDelta, simSlamSpeed );
		simLastContact = k;
		/* the most speed removed along a plane: the contact that
		 * explains the step. A tie means nothing was clipped, and then
		 * the wall-like contact is the informative one (a stair riser
		 * over the probes around it). */
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wfloat-equal"
		/* Equal loss is the deliberate normal-direction tie-break. */
		if ( !simStepContact.hit || k.loss > bestLoss
			|| ( k.loss == bestLoss
				&& fabsf( k.normal[2] ) < fabsf( simStepContact.normal[2] ) ) ) {
#pragma clang diagnostic pop
			bestLoss = k.loss;
			simStepContact = k;
		}
		/* a floor's loss is the fall the landing always spends, and a
		 * ceiling's is vertical: neither is a wall. A classified wall
		 * stays decisive even when a landing in the same step removed
		 * more. */
		if ( k.cls == SIM_CONTACT_WALL && k.loss > bestWallLoss ) {
			bestWall = i;
			bestWallLoss = k.loss;
			wallBest = k;
		}
	}
	if ( bestWall >= 0 )
		simStepContact = wallBest;
}

/* ---- pmove glue: the world through the same calls qagame makes ---- */

/* func_bobbing is a brush entity in the engine, so SV_Trace clips its
 * brush model. The sim's world trace did not, and the notes' "the pmove
 * never collides with them" was this gap. The current model is the brush
 * box shifted by the bob phase at the sim's own clock. */
static thread_local int simNowSteps;

static void simMoverOffset( const simMover *m, int steps, vec3_t ofs ) {
	float t = ( float )steps * ( float )simStepMs * 0.001f;
	float v = sinf( t * m->speed + m->phase ) * m->height;
	VectorClear( ofs );
	ofs[m->axis] = v;
}

static float simSweepBox( const vec3_t start, const vec3_t end,
	const vec3_t emin, const vec3_t emax, vec3_t normal, qboolean *startsolid ) {
	float t0 = 0.0f, t1 = 1.0f;
	int i, axis = -1;
	*startsolid = qfalse;
	for ( i = 0; i < 3; i++ ) {
		float d = end[i] - start[i];
		float a, b;
		if ( start[i] >= emin[i] && start[i] <= emax[i] ) {
			/* inside this slab at the start */
		}
		if ( fabsf( d ) < 1.0e-6f ) {
			if ( start[i] < emin[i] || start[i] > emax[i] ) return 2.0f;
			continue;
		}
		a = ( emin[i] - start[i] ) / d;
		b = ( emax[i] - start[i] ) / d;
		if ( a > b ) { float t = a; a = b; b = t; }
		if ( a > t0 ) { t0 = a; axis = i; }
		if ( b < t1 ) t1 = b;
		if ( t0 > t1 ) return 2.0f;
	}
	if ( axis < 0 ) {
		VectorClear( normal );
		*startsolid = qtrue;
		return 0.0f;
	}
	normal[0] = normal[1] = normal[2] = 0.0f;
	normal[axis] = ( end[axis] - start[axis] ) > 0.0f ? -1.0f : 1.0f;
	return t0;
}

static float simMoverClip( const simWorld *w, const vec3_t start, const vec3_t end,
	const vec3_t mins, const vec3_t maxs, vec3_t normal, qboolean *startsolid ) {
	float best = 2.0f;
	if ( !w ) return best;
	int i, b;
	for ( i = 0; i < w->nMovers; i++ ) {
		const simMover *m = &w->movers[i];
		vec3_t ofs, emin, emax, n;
		qboolean ss;
		float t;
		int k;
		/* broad phase: the three movers cover small corners of the
		 * 500 MB grid, so reject the trace before the box sweep */
		for ( k = 0; k < 3; k++ ) {
			float tmin = ( start[k] < end[k] ? start[k] : end[k] ) + mins[k];
			float tmax = ( start[k] < end[k] ? end[k] : start[k] ) + maxs[k];
			float lo = m->mins[k], hi = m->maxs[k];
			if ( k == m->axis ) { lo -= m->height; hi += m->height; }
			if ( tmax < lo || tmin > hi ) break;
		}
		if ( k < 3 ) continue;
		simMoverOffset( m, simNowSteps, ofs );
		for ( b = 0; b < ( m->boxCount > 0 ? m->boxCount : 1 ); b++ ) {
			const vec3_t *bmn = m->boxCount > 0 ? &m->boxMins[b] : &m->mins;
			const vec3_t *bmx = m->boxCount > 0 ? &m->boxMaxs[b] : &m->maxs;
			int c;
			for ( c = 0; c < 3; c++ ) {
				emin[c] = ( *bmn )[c] + ofs[c] - maxs[c];
				emax[c] = ( *bmx )[c] + ofs[c] - mins[c];
			}
			t = simSweepBox( start, end, emin, emax, n, &ss );
			if ( t < best ) {
				best = t;
				VectorCopy( n, normal );
				*startsolid = ss;
			}
		}
	}
	return best;
}

/* hot: the pmove calls the trace for every slide-move iteration, so this
 * indirect callback is on the same hot path as simStep; keep it out of
 * the cold tail of the text section. */
__attribute__(( hot ))
static void simTrace( trace_t *results, const vec3_t start, const vec3_t mins, const vec3_t maxs,
	const vec3_t end, [[maybe_unused]] int passEntityNum, int contentMask ) {
	vec3_t mnormal = { 0, 0, 0 };
	qboolean mstart = qfalse;
	float mfrac;
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wcast-qual"
	/* CM_BoxTrace's mins/maxs are not const, but it only reads them. */
	CM_BoxTrace( results, start, end, ( float * )mins, ( float * )maxs, 0, contentMask, qfalse );
#pragma clang diagnostic pop
	mfrac = simMoverClip( s_world, start, end, mins, maxs, mnormal, &mstart );
	if ( mfrac < results->fraction ) {
		results->fraction = mfrac;
		results->startsolid = mstart;
		VectorCopy( mnormal, results->plane.normal );
		results->endpos[0] = start[0] + mfrac * ( end[0] - start[0] );
		results->endpos[1] = start[1] + mfrac * ( end[1] - start[1] );
		results->endpos[2] = start[2] + mfrac * ( end[2] - start[2] );
		results->contents = CONTENTS_SOLID;
	}
	/* sv_world.c marks the hit after CM_BoxTrace; pmove reads entityNum */
	results->entityNum = results->fraction != 1.0f ? ENTITYNUM_WORLD : ENTITYNUM_NONE;
	simRecordContact( results );
}

/* The liquid brushes' bounds. CM_PointContents walks the whole tree and
 * was a third of the kragle lattice: PM_SetWaterLevel asks twice a move
 * and the lava check once, and the map has one small pool. Away from
 * every liquid brush the answer has no liquid bit, and those callers read
 * nothing else (PM_CheckWaterJump's solid test runs only in water). */
#define SIM_CPM_KNOCK_XY 1.2f
#define SIM_LIQUID_MAX 256
static vec3_t simLiquidMins[SIM_LIQUID_MAX], simLiquidMaxs[SIM_LIQUID_MAX];
static int simLiquidCount = -1;   /* -1: too many, always ask the tree */

int simNearLiquid( const vec3_t point ) {
	int i;
	if ( simLiquidCount < 0 ) return 1;
	for ( i = 0; i < simLiquidCount; i++ )
		if ( point[0] >= simLiquidMins[i][0] - 1.0f && point[0] <= simLiquidMaxs[i][0] + 1.0f
			&& point[1] >= simLiquidMins[i][1] - 1.0f && point[1] <= simLiquidMaxs[i][1] + 1.0f
			&& point[2] >= simLiquidMins[i][2] - 1.0f && point[2] <= simLiquidMaxs[i][2] + 1.0f )
			return 1;
	return 0;
}

static int simPointContents( const vec3_t point, [[maybe_unused]] int passEntityNum ) {
	if ( !simNearLiquid( point ) ) return 0;
	return CM_PointContents( point, 0 );
}

void simTraceBox( trace_t *tr, const vec3_t start, const vec3_t end,
	const vec3_t mins, const vec3_t maxs, int mask ) {
	vec3_t mnormal = { 0, 0, 0 };
	qboolean mstart = qfalse;
	float mfrac;
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wcast-qual"
	/* CM_BoxTrace's mins/maxs are not const, but it only reads them. */
	CM_BoxTrace( tr, start, end, ( float * )mins, ( float * )maxs, 0, mask, qfalse );
#pragma clang diagnostic pop
	mfrac = simMoverClip( s_world, start, end, mins, maxs, mnormal, &mstart );
	if ( mfrac < tr->fraction ) {
		tr->fraction = mfrac;
		tr->startsolid = mstart;
		VectorCopy( mnormal, tr->plane.normal );
		tr->endpos[0] = start[0] + mfrac * ( end[0] - start[0] );
		tr->endpos[1] = start[1] + mfrac * ( end[1] - start[1] );
		tr->endpos[2] = start[2] + mfrac * ( end[2] - start[2] );
		tr->contents = CONTENTS_SOLID;
	}
	tr->entityNum = tr->fraction != 1.0f ? ENTITYNUM_WORLD : ENTITYNUM_NONE;
}

int simGrounded( const playerState_t *ps ) {
	return ps->groundEntityNum != ENTITYNUM_NONE;
}

float simXY( const playerState_t *ps ) {
	return sqrtf( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] );
}

/* ---- entity string: spawn point and the timer triggers ---- */

typedef struct {
	char classname[64], targetname[64], target[64], model[32], origin[96];
	float angle;
	int spawnflags;
	int damage;
	int count;
	float wait;             /* items: respawn seconds; 0 = the default, -1 never */
	float speed, height, phase;   /* func_bobbing: cycle seconds, amplitude, offset */
} simEnt;

/* Parse "key" "value" pairs of one { ... } block into *e. */
static void simParseBlock( const char *block, simEnt *e ) {
	const char *p = block;
	memset( e, 0, sizeof( *e ) );
	while ( ( p = strchr( p, '"' ) ) != NULL ) {
		char key[64], value[128];
		const char *q;
		p++;
		q = strchr( p, '"' );
		if ( !q ) break;
		if ( ( size_t )( q - p ) >= sizeof( key ) ) { p = q + 1; continue; }
		memcpy( key, p, (size_t)( q - p ) );
		key[q - p] = '\0';
		p = q + 1;
		/* skip to the value's opening quote, then read to its closing one */
		q = strchr( p, '"' );
		if ( !q ) break;
		p = q + 1;
		q = strchr( p, '"' );
		if ( !q ) break;
		if ( ( size_t )( q - p ) >= sizeof( value ) ) { p = q + 1; continue; }
		memcpy( value, p, (size_t)( q - p ) );
		value[q - p] = '\0';
		p = q + 1;
		if ( !strcmp( key, "classname" ) ) Q_strncpyz( e->classname, value, sizeof( e->classname ) );
		else if ( !strcmp( key, "targetname" ) ) Q_strncpyz( e->targetname, value, sizeof( e->targetname ) );
		else if ( !strcmp( key, "target" ) ) Q_strncpyz( e->target, value, sizeof( e->target ) );
		else if ( !strcmp( key, "model" ) ) Q_strncpyz( e->model, value, sizeof( e->model ) );
		else if ( !strcmp( key, "origin" ) ) Q_strncpyz( e->origin, value, sizeof( e->origin ) );
		else if ( !strcmp( key, "angle" ) ) e->angle = (float)(atof( value ));
		else if ( !strcmp( key, "yaw" ) ) e->angle = (float)(atof( value ));
		else if ( !strcmp( key, "spawnflags" ) ) e->spawnflags = atoi( value );
		else if ( !strcmp( key, "dmg" ) ) e->damage = atoi( value );
		else if ( !strcmp( key, "count" ) ) e->count = atoi( value );
		else if ( !strcmp( key, "wait" ) ) e->wait = (float)(atof( value ));
		else if ( !strcmp( key, "speed" ) ) e->speed = (float)(atof( value ));
		else if ( !strcmp( key, "height" ) ) e->height = (float)(atof( value ));
		else if ( !strcmp( key, "phase" ) ) e->phase = (float)(atof( value ));
		if ( getenv( "PUFFLING_VERBOSE" ) )
			printf( "  pair key='%s' value='%s'\n", key, value );
	}
}

static void simParseOrigin( const char *text, vec3_t out ) {
	float x = 0, y = 0, z = 0;
	if ( sscanf( text ? text : "", "%f %f %f", &x, &y, &z ) != 3 ) {
		Com_Error( ERR_DROP, "unparsable entity origin: %s", text ? text : "(null)" );
	}
	VectorSet( out, x, y, z );
}

/* Where the game puts an item: g_items.c FinishSpawningItem traces a
 * 15-unit cube down from the map origin and rests the item on the floor,
 * unless spawnflag 1 (suspended) keeps it in the air. Pickups are measured
 * from that resting origin, not the map's. */
static void simItemOrigin( const simEnt *e, vec3_t out ) {
	static const vec3_t mins = { -15, -15, -15 }, maxs = { 15, 15, 15 };
	vec3_t dest;
	trace_t tr;
	simParseOrigin( e->origin, out );
	if ( e->spawnflags & 1 ) return;
	VectorSet( dest, out[0], out[1], out[2] - 4096 );
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wcast-qual"
	/* CM_BoxTrace's mins/maxs are not const, but it only reads them. */
	CM_BoxTrace( &tr, out, dest, ( float * )mins, ( float * )maxs, 0, MASK_SOLID, qfalse );
#pragma clang diagnostic pop
	if ( !tr.startsolid ) VectorCopy( tr.endpos, out );
}

/* Touch_Item's respawn: a nonzero wait overrides the item's default, and
 * -1 never respawns. Kragle's items all say wait 1. */
static int simItemRespawnMs( const simEnt *e, int defaultSeconds ) {
	if ( e->wait < 0.0f ) return -1;
	return ( int )( ( e->wait > 0.0f ? e->wait : (float)(defaultSeconds) ) * 1000.0f );
}

/* G_Damage on the runner: the health drops and at zero the runner dies
 * (player_die, pm_type PM_DEAD: no input, PM_DeadMove's extra friction).
 * The sim ends the run there, which is what the search needs. */
static void simTakeDamage( simPlayer *p, int take ) {
	p->ps.stats[STAT_HEALTH] -= take;
	if ( p->ps.stats[STAT_HEALTH] <= 0 ) p->dead = qtrue;
}

/* Fill world->start/finish from a trigger_multiple whose target is a
 * target_startTimer/target_stopTimer, bounds from the submodel CM gives. */
static void simFindTriggers( simWorld *w, const simEnt *ents, int count ) {
	int i, j;
	for ( i = 0; i < count; i++ ) {
		if ( strcmp( ents[i].classname, "trigger_multiple" ) ) continue;
		if ( !ents[i].model[0] || ents[i].model[0] != '*' ) continue;
		for ( j = 0; j < count; j++ ) {
			clipHandle_t handle;
			vec3_t mins, maxs;
			if ( strcmp( ents[j].targetname, ents[i].target ) ) continue;
			{
				char kind = !strcmp( ents[j].classname, "target_startTimer" ) ? 'S'
					: !strcmp( ents[j].classname, "target_stopTimer" ) ? 'F'
					: !strcmp( ents[j].classname, "target_checkpoint" ) ? 'C' : 0;
				if ( kind && w->nTimers < 32 ) {
					handle = CM_InlineModel( atoi( ents[i].model + 1 ) );
					CM_ModelBounds( handle, w->timers[w->nTimers].mins, w->timers[w->nTimers].maxs );
					w->timers[w->nTimers].kind = kind;
					Q_strncpyz( w->timers[w->nTimers].target, ents[i].target, sizeof( w->timers[0].target ) );
					w->nTimers++;
				}
			}
			if ( !strcmp( ents[j].classname, "target_startTimer" ) ) {
				handle = CM_InlineModel( atoi( ents[i].model + 1 ) );
				CM_ModelBounds( handle, mins, maxs );
				w->hasStart = qtrue;
				w->startWaitMs = ents[i].wait < 0 ? -1 : (int)((ents[i].wait > 0 ? ents[i].wait : 0.5f) * 1000);
				w->startHandle = handle;
				VectorCopy( mins, w->startMins );
				VectorCopy( maxs, w->startMaxs );
			} else if ( !strcmp( ents[j].classname, "target_stopTimer" ) ) {
				handle = CM_InlineModel( atoi( ents[i].model + 1 ) );
				CM_ModelBounds( handle, mins, maxs );
				w->hasFinish = qtrue;
				w->finishHandle = handle;
				VectorCopy( mins, w->finishMins );
				VectorCopy( maxs, w->finishMaxs );
			}
		}
	}
}

/* The movement-blocking game triggers: trigger_teleport -> target_teleporter
 * and trigger_push -> target_position. Semantics are id's qagame (inherited
 * by the pinned DeFRaG QVM), applied per command after Pmove exactly like
 * the engine's G_TouchTriggers. The per-move engine gate certifies them.
 *
 * TeleportPlayer (g_misc.c): origin := dest, +1 in z; velocity :=
 * AngleVectors(angles) * 400 ("spit the player out"); pm_time 160 with
 * PMF_TIME_KNOCKBACK; delta_angles := SHORT(angles) - the command's
 * angles, as in SetClientViewAngle. Later absolute TAS headings cancel
 * this delta in short space before pmove reconstructs the view.
 *
 * trigger_push: velocity := the brush's origin2, computed once at spawn
 * by AimAtTarget from the trigger's bounds center to the target_position:
 * time = sqrt(height / (gravity/2)), horizontal speed = dist/time,
 * vz = time * gravity. The touch fires every command the box overlaps,
 * and the SET is what the engine does (BG_TouchJumpPad). */
static void simFindGameTriggers( simWorld *w, const simEnt *ents, int count ) {
	int i, j;
	for ( i = 0; i < count; i++ ) {
		clipHandle_t handle;
		vec3_t mins, maxs, center;
		vec3_t boxMins[SIM_TRIGGER_BOXES], boxMaxs[SIM_TRIGGER_BOXES];
		int boxes, k;
		if ( ents[i].model[0] != '*' ) continue;
		handle = CM_InlineModel( atoi( ents[i].model + 1 ) );
		/* The BSP model header can be several units off the brushes the
		 * engine actually touches (df_cpma3x-4's pit pad header ends at
		 * z -751, its brush at -736). Keep each trigger brush box. */
		boxes = simModelTriggerBoxes( handle, boxMins, boxMaxs, SIM_TRIGGER_BOXES );
		ClearBounds( mins, maxs );
		for ( k = 0; k < boxes; k++ ) {
			AddPointToBounds( boxMins[k], mins, maxs );
			AddPointToBounds( boxMaxs[k], mins, maxs );
		}
		if ( getenv( "PUFFLING_VERBOSE" ) && !strcmp( ents[i].classname, "func_bobbing" ) ) {
			vec3_t bmn, bmx;
			CM_ModelBounds( handle, bmn, bmx );
			Com_Printf( "bobbing %s: header %.0f..%.0f %.0f..%.0f %.0f..%.0f\n", ents[i].model,
				(double)(bmn[0]), (double)(bmx[0]), (double)(bmn[1]), (double)(bmx[1]), (double)(bmn[2]), (double)(bmx[2]) );
		}

		if ( !strcmp( ents[i].classname, "func_bobbing" ) ) {
			simMover *m;
			if ( w->nMovers == 8 ) continue;
			m = &w->movers[w->nMovers++];
			memset( m, 0, sizeof( *m ) );
			CM_ModelBounds( handle, m->mins, m->maxs );
			m->boxCount = boxes;
			for ( k = 0; k < boxes; k++ ) {
				VectorCopy( boxMins[k], m->boxMins[k] );
				VectorCopy( boxMaxs[k], m->boxMaxs[k] );
			}
			m->speed = ents[i].speed > 0 ? ents[i].speed : 4.0f;
			m->height = ents[i].height > 0 ? ents[i].height : 32.0f;
			m->phase = ents[i].phase;
			m->axis = ( ents[i].spawnflags & 1 ) ? 1 : ( ents[i].spawnflags & 2 ) ? 2 : 0;
			if ( getenv( "PUFFLING_VERBOSE" ) )
				Com_Printf( "mover %s: %.0f..%.0f %.0f..%.0f %.0f..%.0f speed %.1f height %.0f axis %d\n",
					ents[i].model, (double)(m->mins[0]), (double)(m->maxs[0]), (double)(m->mins[1]), (double)(m->maxs[1]),
					(double)(m->mins[2]), (double)(m->maxs[2]), (double)(m->speed), (double)(m->height), m->axis );
		} else if ( !strcmp( ents[i].classname, "trigger_teleport" ) ) {
			simTeleport *t;
			if ( w->nTeleports == 16 ) continue;
			t = &w->teleports[w->nTeleports];
			memset( t, 0, sizeof( *t ) );
			t->handle = ( int )handle;
			t->boxCount = boxes;
			for ( k = 0; k < boxes; k++ ) {
				VectorCopy( boxMins[k], t->boxMins[k] );
				VectorCopy( boxMaxs[k], t->boxMaxs[k] );
			}
			VectorCopy( mins, t->mins );
			VectorCopy( maxs, t->maxs );
			for ( j = 0; j < count; j++ ) {
				if ( strcmp( ents[j].targetname, ents[i].target ) ) continue;
				/* trigger_teleport targets a misc_teleporter_dest (baseq3,
				 * OpenArena and DeFRaG); target_teleporter is the
				 * trigger_multiple's use-target variant. kragle-funrun
				 * uses the standard misc_teleporter_dest, and matching
				 * only target_teleporter left every destination at the
				 * origin. */
				if ( strcmp( ents[j].classname, "misc_teleporter_dest" ) &&
					strcmp( ents[j].classname, "target_teleporter" ) ) continue;
				simParseOrigin( ents[j].origin, t->dest );
				/* F_ANGLEHACK: "angle" is yaw only; absent leaves zero,
				 * which is why an unkeyed destination spits the runner
				 * down the +x course direction at 400 ups */
				t->angles[0] = 0;
				t->angles[1] = ents[j].angle;
				t->angles[2] = 0;
			}
			w->nTeleports++;
		} else if ( !strcmp( ents[i].classname, "trigger_push" ) ) {
			simPush *p;
			vec3_t to;
			float height, time, dist;
			if ( w->nPushes == 8 ) continue;
			p = &w->pushes[w->nPushes];
			memset( p, 0, sizeof( *p ) );
			p->boxCount = boxes;
			for ( k = 0; k < boxes; k++ ) {
				VectorCopy( boxMins[k], p->boxMins[k] );
				VectorCopy( boxMaxs[k], p->boxMaxs[k] );
			}
			VectorCopy( mins, p->mins );
			VectorCopy( maxs, p->maxs );
			for ( j = 0; j < count; j++ ) {
				if ( strcmp( ents[j].targetname, ents[i].target ) ) continue;
				if ( strcmp( ents[j].classname, "target_position" ) ) continue;
				simParseOrigin( ents[j].origin, to );
				VectorAdd( mins, maxs, center );
				VectorScale( center, 0.5f, center );
				height = to[2] - center[2];
				if ( height <= 0 ) break;   /* AimAtTarget frees itself */
				time = sqrtf( height / 400.0f );
				VectorSubtract( to, center, p->launch );
				p->launch[2] = 0;
				dist = VectorNormalize( p->launch );
				VectorScale( p->launch, dist / time, p->launch );
				p->launch[2] = time * 800.0f;
			}
			w->nPushes++;
		} else if ( !strcmp( ents[i].classname, "trigger_hurt" ) ) {
			simHurt *h;
			if ( w->nHurts == SIM_MAX_HURTS ) continue;
			h = &w->hurts[w->nHurts];
			memset( h, 0, sizeof( *h ) );
			h->boxCount = boxes;
			for ( k = 0; k < boxes; k++ ) {
				VectorCopy( boxMins[k], h->boxMins[k] );
				VectorCopy( boxMaxs[k], h->boxMaxs[k] );
			}
			VectorCopy( mins, h->mins );
			VectorCopy( maxs, h->maxs );
			h->damage = ents[i].damage > 0 ? ents[i].damage : 100;
			w->nHurts++;

		}
	}
}

void simLoadWorld( simWorld *w, const char *bspPath ) {
	const char *es;
	char *copy, *cursor;
	simEnt *ents;
	int count = 0, cap = 64;

	memset( w, 0, sizeof( *w ) );
	Q_strncpyz( w->name, bspPath, sizeof( w->name ) );
	s_world = w;

	/* classification knobs, read before any search thread forks */
	{
		const char *cm = getenv( "PUFFLING_CRASH" );
		simCrashMode = SIM_CRASH_NORMAL;
		if ( cm && ( !strcmp( cm, "off" ) || !strcmp( cm, "0" ) ) ) simCrashMode = SIM_CRASH_OFF;
		else if ( cm && !strcmp( cm, "speed" ) ) simCrashMode = SIM_CRASH_SPEED;
		{
			const char *ss = getenv( "PUFFLING_SLAM_SPEED" );
			simSlamSpeed = 150.0f;
			if ( ss ) {
				float v = ( float )atof( ss );
				if ( v > 0.0f ) simSlamSpeed = v;
			}
		}
	}

	CM_LoadMap( bspPath, qfalse, &w->checksum );
	simLiquidCount = simLiquidBoxes( simLiquidMins, simLiquidMaxs, SIM_LIQUID_MAX );

	es = CM_EntityString();
	copy = strdup( es );
	if ( !copy ) Com_Error( ERR_FATAL, "out of memory" );
	ents = malloc( (unsigned long)(cap) * sizeof( *ents ) );
	if ( getenv( "PUFFLING_VERBOSE" ) )
		Com_Printf( "entity string (%d chars): %.160s\n", ( int )strlen( es ), es );

	cursor = copy;
	while ( ( cursor = strchr( cursor, '{' ) ) != NULL ) {
		char *end = strchr( cursor, '}' );
		if ( !end ) break;
		*end = '\0';
		if ( count == cap ) {
			cap *= 2;
			ents = realloc( ents, (unsigned long)(cap) * sizeof( *ents ) );
		}
		simParseBlock( cursor, &ents[count++] );
		cursor = end + 1;
	}

	/* defrag course maps often carry only a placeholder
	 * info_player_start at the origin while the real pad is an
	 * info_player_deathmatch, the entity FFA spawn logic uses. With
	 * several deathmatch pads, the one nearest the start trigger is
	 * the course's own; the engine gate confirms the choice later. */
	simFindTriggers( w, ents, count );
	simFindGameTriggers( w, ents, count );
	w->timedPowerups = getenv( "PUFFLING_POWERUPS" ) && atoi( getenv( "PUFFLING_POWERUPS" ) );
	/* item pickups: the rocket launcher, envirosuit and haste origins,
	 * dropped to the floor the way the game spawns them */
	{
		int i;
		for ( i = 0; i < count; i++ ) {
			int tag = !strcmp( ents[i].classname, "item_quad" ) ? PW_QUAD
				: !strcmp( ents[i].classname, "item_enviro" ) ? PW_BATTLESUIT
				: !strcmp( ents[i].classname, "item_haste" ) ? PW_HASTE : 0;
			if ( w->timedPowerups && tag && w->nPowerups < 24 ) {
				int j = w->nPowerups++;
				simItemOrigin( &ents[i], w->powerups[j].origin );
				w->powerups[j].tag = tag;
				w->powerups[j].durationMs = ( ents[i].count ? ents[i].count : 30 ) * 1000;
				w->powerups[j].respawnMs = simItemRespawnMs( &ents[i], 120 );
			}
			if ( !strcmp( ents[i].classname, "weapon_rocketlauncher" ) && w->nRL < 8 ) {
				simItemOrigin( &ents[i], w->rlOrigins[w->nRL] );
				w->rlCount[w->nRL] = ents[i].count ? ents[i].count : 10;
				w->rlRespawnMs[w->nRL] = simItemRespawnMs( &ents[i], 5 );
				w->nRL++;
			} else if ( !strncmp( ents[i].classname, "item_health", 11 ) && w->nHealth < 16 ) {
				/* g_items.c: small 5, plain 25, large 50, mega 100 */
				const char *kind = ents[i].classname + 11;
				int q = !strcmp( kind, "_small" ) ? 5 : !strcmp( kind, "_large" ) ? 50
					: !strcmp( kind, "_mega" ) ? 100 : 25;
				simItemOrigin( &ents[i], w->healths[w->nHealth].origin );
				w->healths[w->nHealth].quantity = q;
				w->healths[w->nHealth].amount = ents[i].count ? ents[i].count : q;
				w->healths[w->nHealth].respawnMs = simItemRespawnMs( &ents[i], 35 );
				w->nHealth++;
			} else if ( !strcmp( ents[i].classname, "item_enviro" ) ) {
				simItemOrigin( &ents[i], w->enviroOrigin );
				w->hasEnviroSpawn = qtrue;
			} else if ( !strcmp( ents[i].classname, "item_haste" ) && w->nHaste < 8 ) {
				simItemOrigin( &ents[i], w->hasteOrigins[w->nHaste] );
				w->nHaste++;
			}
		}
		if ( getenv( "PUFFLING_VERBOSE" ) ) {
			for ( i = 0; i < w->nRL; i++ )
				Com_Printf( "item: rocket launcher at %.0f %.0f %.0f\n", (double)(w->rlOrigins[i][0]), (double)(w->rlOrigins[i][1]), (double)(w->rlOrigins[i][2]) );
			if ( w->hasEnviroSpawn )
				Com_Printf( "item: envirosuit at %.0f %.0f %.0f\n", (double)(w->enviroOrigin[0]), (double)(w->enviroOrigin[1]), (double)(w->enviroOrigin[2]) );
			for ( i = 0; i < w->nHaste; i++ )
				Com_Printf( "item: haste at %.2f %.2f %.2f\n", (double)(w->hasteOrigins[i][0]), (double)(w->hasteOrigins[i][1]), (double)(w->hasteOrigins[i][2]) );
		}
	}
	if ( getenv( "PUFFLING_VERBOSE" ) ) {
		int ti;
		for ( ti = 0; ti < w->nTeleports; ti++ )
			Com_Printf( "teleport %d: %.0f..%.0f %.0f..%.0f %.0f..%.0f -> %.0f %.0f %.0f yaw %.0f\n", ti,
				(double)(w->teleports[ti].mins[0]), (double)(w->teleports[ti].maxs[0]),
				(double)(w->teleports[ti].mins[1]), (double)(w->teleports[ti].maxs[1]),
				(double)(w->teleports[ti].mins[2]), (double)(w->teleports[ti].maxs[2]),
				(double)(w->teleports[ti].dest[0]), (double)(w->teleports[ti].dest[1]), (double)(w->teleports[ti].dest[2]),
				(double)(w->teleports[ti].angles[1]) );
		for ( ti = 0; ti < w->nPushes; ti++ )
			Com_Printf( "push %d: %.0f..%.0f %.0f..%.0f launch %.1f %.1f %.1f\n", ti,
				(double)(w->pushes[ti].mins[0]), (double)(w->pushes[ti].maxs[0]),
				(double)(w->pushes[ti].mins[1]), (double)(w->pushes[ti].maxs[1]),
				(double)(w->pushes[ti].launch[0]), (double)(w->pushes[ti].launch[1]), (double)(w->pushes[ti].launch[2]) );
		for ( ti = 0; ti < w->nHurts; ti++ )
			Com_Printf( "hurt %d: %.0f..%.0f %.0f..%.0f %.0f..%.0f dmg %d\n", ti,
				(double)(w->hurts[ti].mins[0]), (double)(w->hurts[ti].maxs[0]),
				(double)(w->hurts[ti].mins[1]), (double)(w->hurts[ti].maxs[1]),
				(double)(w->hurts[ti].mins[2]), (double)(w->hurts[ti].maxs[2]), w->hurts[ti].damage );
	}
	{
		qboolean hasRealStart = qfalse;
		vec3_t dmOrigin = { 0, 0, 0 };
		float dmYaw = 0, dmBest = 1e30f;
		qboolean hasDm = qfalse;
		for ( int i = 0; i < count; i++ ) {
			if ( !strcmp( ents[i].classname, "info_player_start" ) ) {
				vec3_t o;
				simParseOrigin( ents[i].origin, o );
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wfloat-equal"
				/* All-zero origin is the map's placeholder, not a spawn. */
				if ( o[0] == 0 && o[1] == 0 && o[2] == 0 ) continue;
#pragma clang diagnostic pop
				simParseOrigin( ents[i].origin, w->spawnOrigin );
				w->spawnYaw = ents[i].angle;
				hasRealStart = qtrue;
			}
		}
		if ( !hasRealStart ) {
			for ( int i = 0; i < count; i++ ) {
				vec3_t o;
				float d;
				if ( strcmp( ents[i].classname, "info_player_deathmatch" ) ) continue;
				simParseOrigin( ents[i].origin, o );
				d = 0;
				if ( w->hasStart ) {
					d = ( o[0] - ( w->startMins[0] + w->startMaxs[0] ) * 0.5f ) * ( o[0] - ( w->startMins[0] + w->startMaxs[0] ) * 0.5f )
						+ ( o[1] - ( w->startMins[1] + w->startMaxs[1] ) * 0.5f ) * ( o[1] - ( w->startMins[1] + w->startMaxs[1] ) * 0.5f );
				}
				if ( !hasDm || d < dmBest ) {
					hasDm = qtrue;
					dmBest = d;
					VectorCopy( o, dmOrigin );
					dmYaw = ents[i].angle;
				}
			}
			if ( hasDm ) {
				VectorCopy( dmOrigin, w->spawnOrigin );
				w->spawnYaw = dmYaw;
			}
		}
	}
	if ( getenv( "PUFFLING_VERBOSE" ) )
		for ( int i = 0; i < count; i++ )
			Com_Printf( "ent %d: %s target '%s' targetname '%s' model '%s' origin '%s'\n",
				i, ents[i].classname, ents[i].target, ents[i].targetname, ents[i].model, ents[i].origin );
	free( ents );
	free( copy );

	Com_Printf( "world %s checksum %d physics cpm spawn %.1f %.1f %.1f yaw %.1f\n",
		w->name, w->checksum,
		(double)(w->spawnOrigin[0]), (double)(w->spawnOrigin[1]), (double)(w->spawnOrigin[2]), (double)(w->spawnYaw) );
	if ( w->hasStart )
		Com_Printf( "start trigger %.1f..%.1f %.1f..%.1f %.1f..%.1f\n",
			(double)(w->startMins[0]), (double)(w->startMaxs[0]), (double)(w->startMins[1]), (double)(w->startMaxs[1]), (double)(w->startMins[2]), (double)(w->startMaxs[2]) );
	if ( w->hasFinish )
		Com_Printf( "finish trigger %.1f..%.1f %.1f..%.1f %.1f..%.1f\n",
			(double)(w->finishMins[0]), (double)(w->finishMaxs[0]), (double)(w->finishMins[1]), (double)(w->finishMaxs[1]), (double)(w->finishMins[2]), (double)(w->finishMaxs[2]) );
	if ( !w->hasStart || !w->hasFinish )
		Com_Printf( "warning: start or finish trigger missing; runs cannot be timed\n" );
}

/* ---- player ---- */

static void simZeroCmd( simCmd *cmd ) {
	memset( cmd, 0, sizeof( *cmd ) );
	cmd->yaw = s_world ? s_world->spawnYaw : 90.0f;
}

void simInitPlayer( const simWorld *w, simPlayer *p ) {
	simInitPlayerAt( w, p, w->spawnOrigin, w->spawnYaw );
}

void simPlacePlayer( [[maybe_unused]] const simWorld *w, simPlayer *p, const vec3_t origin, float yaw ) {
	memset( p, 0, sizeof( *p ) );
	p->ps.pm_type = PM_NORMAL;
	VectorCopy( origin, p->ps.origin );
	VectorSet( p->ps.velocity, 0, 0, 0 );
	p->ps.speed = 320;
	p->ps.gravity = simGravity;
	/* ClientSpawn: max health 100 plus 25 */
	p->ps.stats[STAT_HEALTH] = 125;
	p->ps.stats[STAT_MAX_HEALTH] = 100;
	p->ps.commandTime = 0;
	p->ps.viewangles[PITCH] = 0;
	p->ps.viewangles[YAW] = yaw;
	p->ps.viewangles[ROLL] = 0;
	VectorSet( p->ps.delta_angles, 0, 0, 0 );
	p->steps = 0;
	p->trigSteps = -1;
	p->lastTeleport = -1;
}

void simInitPlayerAt( const simWorld *w, simPlayer *p, const vec3_t origin, float yaw ) {
	simCmd cmd;
	int i;
	simPlacePlayer( w, p, origin, yaw );

	/* the engine sits still for the first script second before inputs:
	 * land the fall the same way so the first input starts from rest.
	 * The count is a second of engine time, so it follows the tick, and a
	 * replay that starts from a recorded state turns it off */
	simZeroCmd( &cmd );
	cmd.yaw = yaw;
	if ( !getenv( "PUFFLING_NO_SETTLE" ) )
		for ( i = 0; i < 1600 / simStepMs; i++ )
			simStep( w, p, &cmd );
}

static qboolean simBoxOverlap( const vec3_t origin, const vec3_t mins, const vec3_t maxs,
	const vec3_t tmins, const vec3_t tmaxs ) {
	int i;
	for ( i = 0; i < 3; i++ ) {
		if ( origin[i] + mins[i] > tmaxs[i] ) return qfalse;
		if ( origin[i] + maxs[i] < tmins[i] ) return qfalse;
	}
	return qtrue;
}

int simTouchesItem( const vec3_t player, const vec3_t item ) {
	/* bg_misc.c, "we are ignoring ducked differences here" */
	return player[0] - item[0] <= 44 && player[0] - item[0] >= -50
		&& player[1] - item[1] <= 36 && player[1] - item[1] >= -36
		&& player[2] - item[2] <= 36 && player[2] - item[2] >= -36;
}

/* DeFRaG QVM BG_PlayerTouchesItem (19138): CPM's 0x8000 flag
 * raises the upper z pickup bound from 36 to 66. Keep the legacy probe
 * unchanged; timed-powerup runs opt into the QVM bound for every item. */
static int simPlayerTouchesItem( const simWorld *w, const simPlayer *p, const vec3_t item ) {
	if ( !w->timedPowerups ) return simTouchesItem( p->ps.origin, item );
	return p->ps.origin[0] - item[0] <= 44 && p->ps.origin[0] - item[0] >= -50
		&& fabsf( p->ps.origin[1] - item[1] ) <= 36
		&& p->ps.origin[2] - item[2] <= 66 && p->ps.origin[2] - item[2] >= -36;
}

static void simSaveRocket( const simPlayer *p, simRocket *r ) {
	r->active = p->rocketInFlight; r->prestep = p->rocketPrestep;
	r->damage = p->rocketDamage; r->age = p->rocketAge;
	VectorCopy( p->rocketPos, r->pos ); VectorCopy( p->rocketVel, r->velocity );
	VectorCopy( p->rocketStart, r->start );
}
static void simRestoreRocket( simPlayer *p, const simRocket *r ) {
	p->rocketInFlight = r->active; p->rocketPrestep = r->prestep;
	p->rocketDamage = r->damage; p->rocketAge = r->age;
	VectorCopy( r->pos, p->rocketPos ); VectorCopy( r->velocity, p->rocketVel );
	VectorCopy( r->start, p->rocketStart );
}
static void simStepRocket( const simWorld *w, simPlayer *p ) {
	if ( w->timedPowerups && p->rocketInFlight && ++p->rocketAge >= 15000 / simStepMs ) {
		p->rocketInFlight = qfalse;
		return;
	}
	static const vec3_t playerMins = { -15, -15, -24 }, playerMaxs = { 15, 15, 32 };
	/* the projectile's flight and explosion. The knockback is id's
	 * G_RadiusDamage through G_Damage: the splash falls off linearly
	 * from the runner's bounding box edge (100 damage, 120 radius),
	 * the push direction is explosion-to-runner raised 24 units, and
	 * the impulse is g_knockback * points / mass = 1000 * kb / 200.
	 * Self-damage is halved AFTER the knockback is applied, so rocket
	 * jumping works with the full impulse (g_combat.c: "calculated
	 * after knockback, so rocket jumping works"). */
	if ( p->rocketInFlight ) {
		vec3_t old, new;
		trace_t tr;
		VectorCopy( p->rocketPos, old );
		if ( p->rocketPrestep ) {
			/* fire_rocket sets trTime = level.time - 50 ms, so the
			 * legacy first evaluation is 50 units along the path. The
			 * timed-powerup gate includes the following 8 ms server frame. */
			VectorMA( p->rocketPos, w->timedPowerups ? 0.058f : 0.05f, p->rocketVel, new );
			p->rocketPrestep = qfalse;
		} else {
			VectorMA( p->rocketPos, 0.008f, p->rocketVel, new );
		}
		/* fire_rocket leaves the G_Spawn-cleared mins/maxs at zero:
		 * rockets are point traces (QVM fn 140706), not 3-unit boxes. */
		simTraceBox( &tr, old, new, vec3_origin, vec3_origin, MASK_SHOT );
		if ( getenv( "PUFFLING_TRACE_ROCKET" ) )
			printf( "rocket: trace %.2f %.2f %.2f -> %.2f %.2f %.2f frac %.4f startsolid %d end %.2f %.2f %.2f\n",
				(double)old[0], (double)old[1], (double)old[2],
				(double)new[0], (double)new[1], (double)new[2],
				(double)tr.fraction, tr.startsolid,
				(double)tr.endpos[0], (double)tr.endpos[1], (double)tr.endpos[2] );
		if ( tr.fraction < 1.0f ) {
			vec3_t dir, kvel, v;
			float dist, points, knockback, preVz = 0.0f;
			int ax;
			vec3_t body;
			VectorCopy( tr.endpos, old );
			/* G_MissileImpact snaps the impact toward the missile's
			 * trBase before G_RadiusDamage: (int)v, plus one when the
			 * base is beyond it. (int) truncates toward zero, so on a
			 * negative axis the "+1" moves up to two units, not one.
			 * The kragle lip rocket's 13.8 ups horizontal miss was this
			 * snap: the engine's blast sat 1.3 units north of the sim's */
			for ( ax = 0; ax < 3; ax++ ) {
				if ( p->rocketStart[ax] <= old[ax] ) old[ax] = ( float )( int )old[ax];
				else old[ax] = ( float )( int )old[ax] + 1.0f;
			}
			/* the runner's own origin, unsnapped: the engine's push
			 * has a y part (-4.27 ups at the kragle lip, 0.35 units
			 * of y offset) that the snapped origin cannot produce */
			VectorCopy( p->ps.origin, body );
			/* G_RadiusDamage uses r.absmin/max, linked at the snapped
			 * entity-state origin and expanded by one unit in SV_LinkEntity.
			 * The push direction above uses the unsnapped currentOrigin. */
			for ( ax = 0; ax < 3; ax++ ) {
				float linked = ( float )( int )body[ax];
				float bmin = linked + playerMins[ax] - 1.0f;
				float bmax = linked + playerMaxs[ax] + 1.0f;
				if ( old[ax] < bmin ) v[ax] = bmin - old[ax];
				else if ( old[ax] > bmax ) v[ax] = old[ax] - bmax;
				else v[ax] = 0;
			}
			dist = VectorLength( v );
			points = (float)( p->rocketDamage ? p->rocketDamage : 100 ) * ( 1.0f - dist / 120.0f );
			if ( points > 0 ) {
				/* G_RadiusDamage hands G_Damage (int)points: the knockback
				 * is that integer, and the runner takes half of it
				 * ("always give half damage if hurting self", at least 1) */
				int damage = ( int )points, take = ( int )( (float)(damage) * 0.5f );
				knockback = ( float )damage;
				if ( knockback > 200.0f ) knockback = 200.0f;
				if ( !w->timedPowerups || !p->hasEnviro ) simTakeDamage( p, take < 1 ? 1 : take );
				VectorSubtract( body, old, dir );
				dir[2] += 24.0f;
				VectorNormalize( dir );
				VectorScale( dir, 1000.0f * knockback / 200.0f, kvel );
				/* CPM self rocket splash scales horizontal knockback after
				 * normalization, leaving z unchanged (QVM 131200..131239). */
				kvel[0] *= SIM_CPM_KNOCK_XY;
				kvel[1] *= SIM_CPM_KNOCK_XY;
				preVz = p->ps.velocity[2];
				VectorAdd( p->ps.velocity, kvel, p->ps.velocity );
				/* brief loss of air control, the way damage does */
				if ( !p->ps.pm_time ) {
					int t = ( int )( knockback * 2.0f );
					if ( t < 50 ) t = 50;
					if ( t > 200 ) t = 200;
					p->ps.pm_time = t;
					p->ps.pm_flags |= PMF_TIME_KNOCKBACK;
				}
			}
			if ( getenv( "PUFFLING_TRACE_ROCKET" ) )
				printf( "rocket: explode step %d at %.2f %.2f %.2f player %.2f %.2f %.2f vz before %.1f after %.1f\n",
					p->steps, (double)(old[0]), (double)(old[1]), (double)(old[2]),
					(double)(p->ps.origin[0]), (double)(p->ps.origin[1]), (double)(p->ps.origin[2]),
					(double)(preVz), (double)(p->ps.velocity[2]) );
			p->rocketInFlight = qfalse;
			p->trigSteps = p->steps;   /* not a wall slam either */
		} else {
			VectorCopy( new, p->rocketPos );
		}
	}

}

static void simStepBody( const simWorld *w, simPlayer *p, const simCmd *cmd );

/* hot: every hop, beam kid and rollout tick reaches Pmove through here,
 * and the profile is dominated by this call chain. Setting the hot flag
 * keeps simStep and its callees in the hot text group and lets the
 * inliner price the chain as hot when LTO compiles it. */
__attribute__(( hot ))
void simStep( const simWorld *w, simPlayer *p, const simCmd *cmd ) {
	PROF_HOT( zone, "simStep" );
	simStepBody( w, p, cmd );
	PROF_HOT_END( zone );
}

static void simStepBody( const simWorld *w, simPlayer *p, const simCmd *cmd ) {
	pmove_t pm;
	int i;
	static vec3_t playerMins = { -15, -15, -24 };
	static vec3_t playerMaxs = { 15, 15, 32 };
	vec3_t preOrigin, preVelocity;
	float preSpeed;

	memset( &pm, 0, sizeof( pm ) );
	pm.ps = &p->ps;
	pm.cmd.serverTime = p->ps.commandTime + simStepMs;
	/* TAS rows specify absolute view angles. Match cl_tas's short-space
	 * compensation so a teleporter's delta does not rotate later inputs. */
	pm.cmd.angles[PITCH] = ANGLE2SHORT( cmd->pitch ) - p->ps.delta_angles[PITCH];
	pm.cmd.angles[YAW] = ANGLE2SHORT( cmd->yaw ) - p->ps.delta_angles[YAW];
	pm.cmd.angles[ROLL] = -p->ps.delta_angles[ROLL];
	pm.cmd.forwardmove = ( signed char )cmd->forward;
	pm.cmd.rightmove = ( signed char )cmd->right;
	pm.cmd.upmove = ( signed char )cmd->up;
	/* the engine's PM_Weapon runs on these two: the attack button and
	 * the selected weapon (0 keeps the current one) */
	pm.cmd.buttons = cmd->attack ? BUTTON_ATTACK : 0;
	pm.cmd.weapon = ( cmd->weapon > 0 && cmd->weapon < WP_NUM_WEAPONS )
		? ( byte )cmd->weapon : (unsigned char)(p->ps.weapon);
	pm.trace = simTrace;
	pm.pointcontents = simPointContents;
	pm.tracemask = MASK_PLAYERSOLID;
	pm.pmove_fixed = 1;
	pm.pmove_msec = simStepMs;
	pm.noFootsteps = qtrue;
	/* g_active.c ClientThink_real sets the speed before every Pmove:
	 * g_speed, times 1.3 under haste. The pickup happens in
	 * G_TouchTriggers after the move, so it applies from the next
	 * command. Map haste carries a "count" of 200 s, longer than any
	 * run, so expiry is not modeled. */
	if ( w->timedPowerups ) {
		for ( i = 0; i < MAX_POWERUPS; i++ )
			if ( p->ps.powerups[i] <= p->ps.commandTime ) p->ps.powerups[i] = 0;
		p->hasHaste = p->ps.powerups[PW_HASTE] != 0;
		p->hasEnviro = p->ps.powerups[PW_BATTLESUIT] != 0;
	}
	p->ps.speed = p->hasHaste ? 416 : 320;

	/* the contact record: the run's pre-state, then every trace the
	 * move makes, classified before the game-side triggers touch the
	 * velocity (a teleporter or push pad sets it outright and would
	 * otherwise mask the contact that ended the move) */
	VectorCopy( p->ps.origin, preOrigin );
	VectorCopy( p->ps.velocity, preVelocity );
	preSpeed = simXY( &p->ps );
	int preEventSeq = p->ps.eventSequence;
	p->lastTeleport = -1;
	simCandCount = 0;
	simTracePs = &p->ps;
	simNowSteps = p->steps;

	Pmove( &pm );
	p->waterlevel = pm.waterlevel;
	p->watertype = pm.watertype;
	/* The opt-in path uses the QVM CPM selector even in dry air. The
	 * legacy path retains its historical water-based flag for old plans. */
	if ( w->timedPowerups || pm.waterlevel > 0 ) p->ps.pm_flags |= SIM_PMF_WATER;
	else p->ps.pm_flags &= ~SIM_PMF_WATER;
	simTracePs = NULL;
	p->steps++;
	simClassifyStep( p, preOrigin, preVelocity, preSpeed );

	/* item pickups, after the move like G_TouchTriggers. Items use
	 * BG_PlayerTouchesItem, not a box overlap: the player origin within
	 * x -50..+44 and y, z -36..+36 of the item's resting origin. The
	 * rocket launcher is the marathon's post-teleporter weapon; the
	 * envirosuit stops the splash damage but not the knockback. */
	/* Pickup_Weapon gives the entity's count as ammo whether or not the
	 * runner already holds the weapon (Add_Ammo, capped at 200), and the
	 * item is gone until it respawns, which no run waits for. Kragle's
	 * three launchers are count 1 each, 128 units apart in one row: one
	 * pickup was all the sim allowed, so every later fire had no ammo. */
	for ( i = 0; i < w->nRL; i++ ) {
		if ( p->rlNext[i] < 0 || p->rlNext[i] > p->steps ) continue;
		if ( !simPlayerTouchesItem( w, p, w->rlOrigins[i] ) ) continue;
		p->rlNext[i] = w->rlRespawnMs[i] < 0 ? -1 : p->steps + w->rlRespawnMs[i] / simStepMs;
		/* PM_Weapon's change check needs the STAT_WEAPONS bit before it
		 * will switch */
		p->ps.stats[STAT_WEAPONS] |= ( 1 << WP_ROCKET_LAUNCHER );
		p->ps.ammo[WP_ROCKET_LAUNCHER] = ( p->hasRL ? p->ps.ammo[WP_ROCKET_LAUNCHER] : 0 ) + w->rlCount[i];
		if ( p->ps.ammo[WP_ROCKET_LAUNCHER] > 200 ) p->ps.ammo[WP_ROCKET_LAUNCHER] = 200;
		p->hasRL = qtrue;
	}
	if ( w->timedPowerups ) {
		for ( i = 0; i < w->nPowerups; i++ ) {
			int tag = w->powerups[i].tag;
			if ( p->powerupNext[i] < 0 || p->powerupNext[i] > p->steps ) continue;
			if ( !simPlayerTouchesItem( w, p, w->powerups[i].origin ) ) continue;
			p->powerupNext[i] = w->powerups[i].respawnMs < 0 ? -1
				: p->steps + w->powerups[i].respawnMs / simStepMs;
			if ( !p->ps.powerups[tag] )
				p->ps.powerups[tag] = p->ps.commandTime - p->ps.commandTime % 1000;
			p->ps.powerups[tag] += w->powerups[i].durationMs;
		}
		p->hasHaste = p->ps.powerups[PW_HASTE] != 0;
		p->hasEnviro = p->ps.powerups[PW_BATTLESUIT] != 0;
	}
	/* health: BG_CanItemBeGrabbed and Pickup_Health. Small and mega go
	 * to twice the max, the rest only while under it */
	for ( i = 0; i < w->nHealth; i++ ) {
		int q = w->healths[i].quantity, cap = ( q == 5 || q == 100 ) ? 200 : 100;
		if ( p->healthNext[i] < 0 || p->healthNext[i] > p->steps ) continue;
		if ( p->ps.stats[STAT_HEALTH] >= cap ) continue;
		if ( !simPlayerTouchesItem( w, p, w->healths[i].origin ) ) continue;
		p->healthNext[i] = w->healths[i].respawnMs < 0 ? -1 : p->steps + w->healths[i].respawnMs / simStepMs;
		p->ps.stats[STAT_HEALTH] += w->healths[i].amount;
		if ( p->ps.stats[STAT_HEALTH] > cap ) p->ps.stats[STAT_HEALTH] = cap;
	}
	/* ClientEvents: falling damage, 5 for EV_FALL_MEDIUM and 10 for
	 * EV_FALL_FAR. The kragle runner died this way at a 978-ups landing
	 * after a rocket jump's 50: the engine then ran PM_DeadMove (friction
	 * plus 20 ups a move) and ignored the jump the sim took. */
	for ( i = preEventSeq; i < p->ps.eventSequence; i++ ) {
		int ev = p->ps.events[i & ( MAX_PS_EVENTS - 1 )];
		if ( w->timedPowerups && p->hasEnviro ) continue;
		if ( ev == EV_FALL_FAR ) simTakeDamage( p, 10 );
		else if ( ev == EV_FALL_MEDIUM ) simTakeDamage( p, 5 );
	}
	/* ClientTimerActions: over the max, one point a second */
	p->healthMs += simStepMs;
	while ( p->healthMs >= 1000 ) {
		p->healthMs -= 1000;
		if ( p->ps.stats[STAT_HEALTH] > p->ps.stats[STAT_MAX_HEALTH] ) p->ps.stats[STAT_HEALTH]--;
	}
	if ( !w->timedPowerups && w->hasEnviroSpawn && !p->hasEnviro && simPlayerTouchesItem( w, p, w->enviroOrigin ) )
		p->hasEnviro = qtrue;
	for ( i = 0; i < w->nHaste && !w->timedPowerups && !p->hasHaste; i++ )
		if ( simPlayerTouchesItem( w, p, w->hasteOrigins[i] ) )
			p->hasHaste = qtrue;
	for ( i = 0; i < w->nHaste; i++ )
		if ( simPlayerTouchesItem( w, p, w->hasteOrigins[i] ) )
			p->hasteMask |= 1 << i;

	/* fire: PM_Weapon emits EV_FIRE_WEAPON on the tick the selected
	 * weapon is ready, including the drop/raise delay of a weapon
	 * change. fire_rocket starts the missile at CalcMuzzlePoint, not
	 * the eye: currentOrigin + viewheight + 14 forward, snapped to
	 * integer coordinates. Its velocity is 1000*forward under
	 * df_promode, snapped the same way, and trTime is level.time -
	 * MISSILE_PRESTEP_TIME (50 ms). The opt-in private-gate path also includes the next 8 ms
	 * server frame in the first evaluation (58 units at 1000 ups). The kragle 77 jump sits at a ledge lip: the 14-forward
	 * muzzle and the integer snap decide which trace the floor stops
	 * first, so both must match the engine. */
	{
		qboolean fired = qfalse;
		for ( i = preEventSeq; i < p->ps.eventSequence; i++ )
			if ( p->ps.events[i & ( MAX_PS_EVENTS - 1 )] == EV_FIRE_WEAPON ) fired = qtrue;
	if ( fired && p->hasRL && p->ps.weapon == WP_ROCKET_LAUNCHER && ( !p->rocketInFlight || w->timedPowerups ) ) {
		vec3_t forward, muzzle;
		if ( p->rocketInFlight ) {
			for ( int j = 0; j < 32; j++ ) {
				if ( p->pendingRockets[j].active ) continue;
				simSaveRocket( p, &p->pendingRockets[j] );
				break;
			}
		}
		AngleVectors( p->ps.viewangles, forward, NULL, NULL );
		/* CalcMuzzlePoint starts from s.pos.trBase, which
		 * BG_PlayerStateToEntityState has already snapped */
		muzzle[0] = ( float )( int )p->ps.origin[0];
		muzzle[1] = ( float )( int )p->ps.origin[1];
		muzzle[2] = ( float )( int )p->ps.origin[2];
		muzzle[2] += ( float )p->ps.viewheight;
		VectorMA( muzzle, 14.0f, forward, muzzle );   /* CalcMuzzlePoint */
		muzzle[0] = ( float )( int )muzzle[0];          /* SnapVector */
		muzzle[1] = ( float )( int )muzzle[1];
		muzzle[2] = ( float )( int )muzzle[2];
		VectorCopy( muzzle, p->rocketPos );
		VectorCopy( muzzle, p->rocketStart );
		/* df_promode's fire_rocket uses 1000 ups (the QVM reads
		 * df_promode at instruction 6919 and branches to 1000). */
		VectorScale( forward, 1000.0f, p->rocketVel );
		p->rocketVel[0] = ( float )( int )p->rocketVel[0];
		p->rocketVel[1] = ( float )( int )p->rocketVel[1];
		p->rocketVel[2] = ( float )( int )p->rocketVel[2];
		p->rocketAge = 0;
		p->rocketDamage = w->timedPowerups && p->ps.powerups[PW_QUAD] ? 300 : 100;
		p->rocketInFlight = qtrue;
		p->rocketPrestep = qtrue;
		if ( getenv( "PUFFLING_TRACE_ROCKET" ) )
			printf( "rocket: fire step %d weapon %d origin %.2f %.2f %.2f vel %.1f %.1f %.1f viewheight %d\n",
				p->steps, p->ps.weapon, (double)(p->rocketPos[0]), (double)(p->rocketPos[1]), (double)(p->rocketPos[2]),
				(double)(p->rocketVel[0]), (double)(p->rocketVel[1]), (double)(p->rocketVel[2]), p->ps.viewheight );
	}
	}

	simStepRocket( w, p );
	if ( w->timedPowerups ) {
		simRocket current;
		simSaveRocket( p, &current );
		for ( i = 0; i < 32; i++ ) {
			simRocket *r = &p->pendingRockets[i];
			if ( !r->active ) continue;
			simRestoreRocket( p, r );
			simStepRocket( w, p );
			simSaveRocket( p, r );
		}
		simRestoreRocket( p, &current );
	}

	/* game-side triggers, applied the way the engine's G_TouchTriggers
	 * does: right after the move, a zero-length box overlap. Teleporters
	 * move the runner outright; push pads SET the velocity. Both fire
	 * every overlapping command, which is what the touch loop does. */
	{
		int ti;
		vec3_t forward;
		for ( ti = 0; ti < w->nTeleports; ti++ ) {
			const simTeleport *t = &w->teleports[ti];
			int b, touched = 0;
			for ( b = 0; b < t->boxCount; b++ ) {
				if ( simBoxOverlap( p->ps.origin, playerMins, playerMaxs,
					t->boxMins[b], t->boxMaxs[b] ) ) {
					touched = 1;
					break;
				}
			}
			if ( touched ) {
				/* the box overlap is only the broad phase. The engine's
				 * trap_EntityContact is a zero-length box trace against
				 * the trigger's brushes (SV_EntityContact); a box that
				 * grazes the brush bounds can still be outside it. On
				 * kragle the sim teleported into net 11 one move before
				 * the engine with 0.4 units of overlap. */
				trace_t tr;
				vec3_t mn, mx;
				VectorAdd( p->ps.origin, playerMins, mn );
				VectorAdd( p->ps.origin, playerMaxs, mx );
				CM_TransformedBoxTrace( &tr, vec3_origin, vec3_origin, mn, mx,
					( clipHandle_t )t->handle, -1, vec3_origin, vec3_origin, qfalse );
				touched = tr.startsolid ? 1 : 0;
			}
			if ( !touched ) continue;
			VectorCopy( t->dest, p->ps.origin );
			p->ps.origin[2] += 1;
			p->lastTeleport = ti;
			p->teleportCount++;
			p->teleportStep = p->steps;
			p->teleportIndex = ti;
			/* TeleportPlayer: spit the player out at 400 along the
			 * destination angles, and hold control for 160 ms */
			AngleVectors( t->angles, forward, NULL, NULL );
			VectorScale( forward, 400, p->ps.velocity );
			p->ps.pm_time = 160;
			p->ps.pm_flags |= PMF_TIME_KNOCKBACK;
			p->ps.eFlags ^= EF_TELEPORT_BIT;
			/* SetClientViewAngle records the teleport snap. simStep cancels
			 * this offset when encoding the next absolute TAS heading. */
			for ( i = 0; i < 3; i++ )
				p->ps.delta_angles[i] = ANGLE2SHORT( t->angles[i] ) - pm.cmd.angles[i];
			VectorCopy( t->angles, p->ps.viewangles );
			p->trigSteps = p->steps;
		}
		for ( ti = 0; ti < w->nPushes; ti++ ) {
			const simPush *s = &w->pushes[ti];
			int b, touched = 0;
			for ( b = 0; b < s->boxCount; b++ ) {
				if ( simBoxOverlap( p->ps.origin, playerMins, playerMaxs,
					s->boxMins[b], s->boxMaxs[b] ) ) {
					touched = 1;
					break;
				}
			}
			if ( !touched ) continue;
			VectorCopy( s->launch, p->ps.velocity );
			p->trigSteps = p->steps;
		}
		/* trigger_hurt: kragle-funrun's pit is a 9999-damage volume over
		 * the whole map below z -896. The optimizer must see a route
		 * through it end, not cross it. */
		for ( ti = 0; ti < w->nHurts && !p->dead; ti++ ) {
			const simHurt *h = &w->hurts[ti];
			int b, touched = 0;
			for ( b = 0; b < h->boxCount; b++ ) {
				if ( simBoxOverlap( p->ps.origin, playerMins, playerMaxs,
					h->boxMins[b], h->boxMaxs[b] ) ) {
					touched = 1;
					break;
				}
			}
			if ( !touched ) continue;
			p->ps.stats[STAT_HEALTH] -= h->damage;
			if ( p->ps.stats[STAT_HEALTH] <= 0 ) p->dead = qtrue;
			p->trigSteps = p->steps;
		}
	}

	/* death: lava or slime. DeFRaG kills on touch; the optimizer must
	 * see the run end here, even though no damage math runs in the sim. */
	{
		int contents = simNearLiquid( p->ps.origin ) ? CM_PointContents( p->ps.origin, 0 ) : 0;
		if ( contents & ( CONTENTS_LAVA | CONTENTS_SLIME ) )
			p->dead = qtrue;
	}

	/* timer triggers: the engine's touch test is a zero-length trace of the
	 * player box against the trigger brush, equivalent to bounds overlap */
	if ( w->hasStart && !p->finished && ( !p->started ||
		( w->timedPowerups && w->startWaitMs >= 0 && p->steps >= p->startNextTouch ) ) &&
		simBoxOverlap( p->ps.origin, playerMins, playerMaxs, w->startMins, w->startMaxs ) ) {
		p->started = qtrue;
		p->startStep = p->steps;
		p->startNextTouch = p->steps + ( w->startWaitMs + simStepMs - 1 ) / simStepMs;
	}
	if ( w->hasFinish && p->started && !p->finished && !p->dead &&
		simBoxOverlap( p->ps.origin, playerMins, playerMaxs, w->finishMins, w->finishMaxs ) ) {
		p->finished = qtrue;
		p->finishStep = p->steps;
	}
}

int simRunTimeMs( const simPlayer *p ) {
	if ( !p->started || !p->finished ) return -1;
	return ( p->finishStep - p->startStep ) * simStepMs;
}
