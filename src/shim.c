/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Engine-function shims so the real CM (collision) and bg_pmove (movement)
 * sources compile standalone. Everything here is I/O and memory only:
 * no physics, no game rules. Float behavior must match the engine binary,
 * so keep these as plain as the engine's own implementations. */
#include "q_shared.h"
#include "qcommon.h"
#include "cm_local.h"
#include "bg_public.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>

/* The engine shims this file provides and the simulator state it shares
 * with the search. Declared here because the engine's bg_public.h has no
 * include guard and cannot be pulled in beside this header. */
void trap_SnapVector( float *v );
void BotDrawDebugPolygons( void ( *drawPoly )( int color, int numPoints, float *points ), int value );
int simModelTriggerBoxes( clipHandle_t handle, vec3_t *mins, vec3_t *maxs, int max );
extern _Thread_local int simSnapFragile;
extern float simSnapMargin;

/* ---- hunk: bump allocator, never freed, matches engine usage in cm_load ---- */
#define SHIM_HUNK_BYTES (512 * 1024 * 1024)
static byte *shim_hunk;
static size_t shim_hunk_used;

void *Hunk_Alloc( size_t size, ha_pref preference ) {
	byte *p;
	( void ) preference;
	if ( !shim_hunk ) {
		shim_hunk = calloc( 1, SHIM_HUNK_BYTES );
		if ( !shim_hunk ) {
			fprintf( stderr, "shim: cannot allocate hunk\n" );
			exit( 1 );
		}
	}
	if ( size == 0 ) {
		size = 1;
	}
	size = ( size + 15 ) & ~( size_t )15;
	if ( shim_hunk_used + size > SHIM_HUNK_BYTES ) {
		Com_Error( ERR_FATAL, "shim: hunk overflow" );
	}
	p = shim_hunk + shim_hunk_used;
	shim_hunk_used += size;
	memset( p, 0, size );
	return p;
}

void *Hunk_AllocateTempMemory( size_t size ) {
	return malloc( size ? size : 1 );
}

void Hunk_FreeTempMemory( void *buf ) {
	free( buf );
}

/* ---- zone: plain malloc ---- */
void *Z_Malloc( size_t size ) {
	void *p = malloc( size ? size : 1 );
	if ( !p ) {
		Com_Error( ERR_FATAL, "shim: Z_Malloc(%zu)", size );
	}
	return p;
}
void Z_Free( void *ptr ) {
	free( ptr );
}

/* ---- cvars: fixed table, defaults are the engine's own ---- */
#define SHIM_MAX_CVARS 32
typedef struct {
	cvar_t c;
	char name[64];
	char def[64];
} shimCvar;
static shimCvar shim_cvars[SHIM_MAX_CVARS];
static int shim_numCvars;

cvar_t *Cvar_Get( const char *var_name, const char *var_value, int flags ) {
	int i;
	shimCvar *s;
	( void ) flags;
	for ( i = 0; i < shim_numCvars; i++ ) {
		if ( !strcmp( shim_cvars[i].name, var_name ) ) {
			return &shim_cvars[i].c;
		}
	}
	if ( shim_numCvars == SHIM_MAX_CVARS ) {
		Com_Error( ERR_FATAL, "shim: too many cvars" );
	}
	s = &shim_cvars[shim_numCvars++];
	Q_strncpyz( s->name, var_name, sizeof( s->name ) );
	Q_strncpyz( s->def, var_value ? var_value : "", sizeof( s->def ) );
	s->c.name = s->name;
	s->c.string = s->def;
	s->c.value = var_value ? (float)(atof( var_value )) : 0.0f;
	s->c.integer = ( int )s->c.value;
	s->c.modified = qfalse;
	return &s->c;
}

void Cvar_SetDescription( cvar_t *var, const char *var_description ) {
	( void ) var;
	( void ) var_description;
}

/* ---- filesystem: one plain path, no paks ---- */
int FS_ReadFile( const char *qpath, void **buffer ) {
	FILE *f;
	long len;
	void *data;
	*buffer = NULL;
	f = fopen( qpath, "rb" );
	if ( !f ) {
		return -1;
	}
	fseek( f, 0, SEEK_END );
	len = ftell( f );
	fseek( f, 0, SEEK_SET );
	data = malloc( len ? (unsigned long)(len) : 1 );
	if ( !data || fread( data, 1, (unsigned long)(len), f ) != ( size_t )len ) {
		fclose( f );
		free( data );
		return -1;
	}
	fclose( f );
	*buffer = data;
	return ( int )len;
}
void FS_FreeFile( void *buffer ) {
	free( buffer );
}

/* ---- console ---- */
void Com_Printf( const char *fmt, ... ) {
	va_list ap;
	va_start( ap, fmt );
	vfprintf( stdout, fmt, ap );
	va_end( ap );
}
void Com_DPrintf( const char *fmt, ... ) {
	va_list ap;
	if ( !getenv( "PUFFLING_VERBOSE" ) ) {
		return;
	}
	va_start( ap, fmt );
	vfprintf( stdout, fmt, ap );
	va_end( ap );
}
void Com_Error( errorParm_t code, const char *fmt, ... ) {
	va_list ap;
	( void ) code;
	fprintf( stderr, "puffling: " );
	va_start( ap, fmt );
	vfprintf( stderr, fmt, ap );
	va_end( ap );
	fprintf( stderr, "\n" );
	exit( 1 );
}

/* The engine's game syscall G_SNAPVECTOR calls Q_SnapVector; on non-SSE
 * platforms that is round() (half away from zero). This is the QVM velocity
 * snap pmove ends with, so it must match exactly. */
_Thread_local int simSnapFragile;
float simSnapMargin = 0.02f;   /* on by default: a plan that steps on a .5 tie is a coin flip in the engine */

void trap_SnapVector( float *v ) {
	/* a component this close to a .5 tie rounds by its last bits, and
	 * the engine's QVM arithmetic and this native build can disagree
	 * there (measured: vy 703 in the engine, 704 here, at Stone Halls'
	 * second corner). Searches that hunt rounding gains must avoid it */
	int i;
	for ( i = 0; i < 3; i++ ) {
		float f = fabsf( v[i] - truncf( v[i] ) );
		if ( fabsf( f - 0.5f ) < simSnapMargin ) simSnapFragile = 1;
	}
	/* The original id G_SnapVector, in float: the addition rounds the sum
	 * to float before the floor/ceil, so a value a hair under .5 goes up,
	 * the way the engine's snap does. round() in double does not. */
	v[0] = v[0] < 0.0f ? ceilf( v[0] - 0.5f ) : floorf( v[0] + 0.5f );
	v[1] = v[1] < 0.0f ? ceilf( v[1] - 0.5f ) : floorf( v[1] + 0.5f );
	v[2] = v[2] < 0.0f ? ceilf( v[2] - 0.5f ) : floorf( v[2] + 0.5f );
}

/* Copied verbatim from bg_misc.c: the only bg_pmove dependency outside
 * bg_pmove.c/bg_slidemove.c, so the real bg_misc.c (item tables, several
 * thousand lines) need not be linked. */
void BG_AddPredictableEventToPlayerstate( int newEvent, int eventParm, playerState_t *ps ) {
	ps->events[ps->eventSequence & (MAX_PS_EVENTS-1)] = newEvent;
	ps->eventParms[ps->eventSequence & (MAX_PS_EVENTS-1)] = eventParm;
	ps->eventSequence++;
}

/* bg_pmove.c reads bg_itemlist[ps->stats[STAT_HOLDABLE_ITEM]] and
 * [STAT_PERSISTANT_POWERUP]; the sim never holds items, so index 0 (the
 * null item) is all that is ever touched and a zeroed table is exact. */
gitem_t bg_itemlist[MAX_ITEMS];

/* cm_patch.c's debug surface hook; the sim never enables it. */
void BotDrawDebugPolygons( void ( *drawPoly )( int color, int numPoints, float *points ), int value ) {
	( void ) drawPoly;
	( void ) value;
}

/* A brush model's header bounds are not always its trigger brushes: the BSP
 * compiler can leave the trigger brushes in the world brush list and give
 * the model leaf a solid under-brush (df_cpma3x-4's pit pad header ends at
 * z -751, its trigger brush at -736). The engine's SV_EntityContact traces
 * the brushes, so the sim keeps each trigger-content brush that overlaps
 * the model header. Keep them separate: teleporter 2's east and west
 * brushes leave the centre over the south ramp open. */
int simModelBrushBoxes( clipHandle_t handle, vec3_t *mins, vec3_t *maxs, int max ) {
	vec3_t hmins, hmaxs;
	int found = 0;
	int first = 0, count = cm.numBrushes;
	CM_ModelBounds( handle, hmins, hmaxs );
	if ( handle > 0 && handle < cm.numSubModels ) {
		first = cm.cmodels[handle].leaf.firstLeafBrush;
		count = cm.cmodels[handle].leaf.numLeafBrushes;
	}
	for ( int i = 0; i < count && found < max; i++ ) {
		int bi = ( handle > 0 && handle < cm.numSubModels ) ? cm.leafbrushes[first + i] : i;
		const cbrush_t *b;
		if ( bi < 0 || bi >= cm.numBrushes ) continue;
		b = &cm.brushes[bi];
		VectorCopy( b->bounds[0], mins[found] );
		VectorCopy( b->bounds[1], maxs[found] );
		found++;
	}
	if ( !found ) {
		VectorCopy( hmins, mins[0] );
		VectorCopy( hmaxs, maxs[0] );
		found = 1;
	}
	return found;
}

int simModelTriggerBoxes( clipHandle_t handle, vec3_t *mins, vec3_t *maxs, int max ) {
	vec3_t hmins, hmaxs;
	int found = 0;
	int i, j;
	CM_ModelBounds( handle, hmins, hmaxs );
	/* Walk the model's own brush list. Scanning every brush in the map
	 * and keeping the ones that overlap the header also caught the
	 * neighboring brush that touches the header's edge: kragle-funrun's
	 * teleport floor *11 picked up the vertical wall at x -3712 that
	 * bounds its header, which made the pad a 9216-unit-tall box. The
	 * loader writes each inline model's brushes into a leaf brush list
	 * (cm_load.c CMod_LoadSubmodels), so this is the exact set. */
	int first = 0, count = cm.numBrushes;
	if ( handle > 0 && handle < cm.numSubModels ) {
		first = cm.cmodels[handle].leaf.firstLeafBrush;
		count = cm.cmodels[handle].leaf.numLeafBrushes;
	}
	for ( i = 0; i < count && found < max; i++ ) {
		int bi = ( handle > 0 && handle < cm.numSubModels ) ? cm.leafbrushes[first + i] : i;
		const cbrush_t *b;
		if ( bi < 0 || bi >= cm.numBrushes ) continue;
		b = &cm.brushes[bi];
		/* DeFRaG's trigger brushes are translucent water in the BSP
		 * (the game sets CONTENTS_TRIGGER on the entity, not the brush),
		 * so accept the non-solid trigger contents as well. */
		if ( !( b->contents & ( CONTENTS_TRIGGER | CONTENTS_TRANSLUCENT | CONTENTS_WATER ) ) ) continue;
		for ( j = 0; j < 3; j++ ) {
			float lo = b->bounds[0][j] > hmins[j] ? b->bounds[0][j] : hmins[j];
			float hi = b->bounds[1][j] < hmaxs[j] ? b->bounds[1][j] : hmaxs[j];
			if ( hi < lo ) break;
		}
		if ( j != 3 ) continue;
		VectorCopy( b->bounds[0], mins[found] );
		VectorCopy( b->bounds[1], maxs[found] );
		found++;
	}
	if ( !found ) {
		VectorCopy( hmins, mins[0] );
		VectorCopy( hmaxs, maxs[0] );
		found = 1;
	}
	return found;
}
