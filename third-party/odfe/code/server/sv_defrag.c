/* DeFRaG 1.91.25 timer adapter. Unknown game modules never produce records.
 * The pinned QVM's SYS_ClientTimer uses five ints per client: elapsed msec,
 * pending trigger, running, and two auxiliary fields. A completed stop
 * clears running and toggles playerState.stats[12] bit 8. Death, kill, and
 * respawn do not form that transition. No console or client text is read.
 * qagame.qvm SHA256: 0f0e21d163e496ff9b898fc9b70be0272d481a480f2700f4ecf5e63c7246459b
 */
#include "server.h"

#define DF_TIMER_BASE 1231712
#define DF_TIMER_STRIDE 20
#define DF_TIMER_STAT 12 /* pinned QVM playerState byte offset 232 */
#define DF_FINISH_BIT 8

static qboolean supported;
static qboolean tainted;
static struct { qboolean running; qboolean invalid; int finishBit; int commandTime; int spawn; } runners[MAX_CLIENTS];

void SV_DefragReady( void ) {
	void *bytes = NULL;
	int length;

	supported = qfalse;
	tainted = qfalse;
	Com_Memset( runners, 0, sizeof( runners ) );
	if ( !Cvar_VariableIntegerValue( "sv_recordMovement" ) || Cvar_VariableIntegerValue( "vm_game" ) == 0 ) return;
	length = FS_ReadFile( "vm/qagame.qvm", &bytes );
	if ( length == 542052 && (unsigned int)Com_BlockChecksum( bytes, length ) == 0x04fb401aU ) supported = qtrue;
	if ( bytes ) FS_FreeFile( bytes );
	if ( !supported ) Com_Printf( "Movement records disabled: unsupported game module\n" );
}

static qboolean DF_Rules( void ) {
	return !Cvar_VariableIntegerValue( "sv_cheats" )
		&& Cvar_VariableValue( "timescale" ) == 1.0f
		&& Cvar_VariableIntegerValue( "df_gametype" ) == 5
		&& Cvar_VariableIntegerValue( "df_promode" ) == 0
		&& Cvar_VariableIntegerValue( "df_mp_InterferenceOff" ) == 3
		&& Cvar_VariableIntegerValue( "g_speed" ) == 320
		&& Cvar_VariableIntegerValue( "g_gravity" ) == 800
		&& Cvar_VariableIntegerValue( "g_knockback" ) == 1000
		&& Cvar_VariableIntegerValue( "pmove_fixed" ) == 1
		&& Cvar_VariableIntegerValue( "pmove_msec" ) == 32;
}

void SV_DefragFrame( void ) {
	int i;
	if ( !supported ) return;
	if ( !DF_Rules() ) {
#if !defined(DEDICATED) && !defined(__EMSCRIPTEN__)
		if ( !tainted && *Cvar_VariableString("cl_tasScript") ) Com_Printf("TAS timer: rules invalid: cheats=%d timescale=%f gt=%d pro=%d interference=%d speed=%d gravity=%d knockback=%d fixed=%d msec=%d\n",
			Cvar_VariableIntegerValue("sv_cheats"), Cvar_VariableValue("timescale"), Cvar_VariableIntegerValue("df_gametype"), Cvar_VariableIntegerValue("df_promode"),
			Cvar_VariableIntegerValue("df_mp_InterferenceOff"), Cvar_VariableIntegerValue("g_speed"), Cvar_VariableIntegerValue("g_gravity"), Cvar_VariableIntegerValue("g_knockback"), Cvar_VariableIntegerValue("pmove_fixed"), Cvar_VariableIntegerValue("pmove_msec"));
#endif
		tainted = qtrue;
	}
	for ( i = 0; i < sv_maxclients->integer; i++ ) {
		playerState_t *ps;
		int *timer;
		qboolean running;
		int bit;
		if ( svs.clients[i].state != CS_ACTIVE ) {
			runners[i].running = qfalse;
			runners[i].invalid = qtrue;
			continue;
		}
		ps = SV_GameClientNum( i );
		timer = VM_ExplicitArgPtr( gvm, DF_TIMER_BASE + i * DF_TIMER_STRIDE );
		running = timer[2] != 0;
		if ( running && !runners[i].running ) runners[i].invalid = qfalse;
		if ( tainted || ps->stats[STAT_HEALTH] <= 0 || ps->pm_type != PM_NORMAL
			|| ( runners[i].running && ( ps->commandTime < runners[i].commandTime
				|| ps->persistant[PERS_SPAWN_COUNT] != runners[i].spawn ) ) ) runners[i].invalid = qtrue;
		bit = ps->stats[DF_TIMER_STAT] & DF_FINISH_BIT;
#if !defined(DEDICATED) && !defined(__EMSCRIPTEN__)
		if ( *Cvar_VariableString("cl_tasScript") && (running != runners[i].running || bit != runners[i].finishBit) )
			Com_Printf("TAS timer: slot=%d time=%d running=%d flags=%d invalid=%d tainted=%d pm=%d health=%d\n", i, timer[0], running, ps->stats[DF_TIMER_STAT], runners[i].invalid, tainted, ps->pm_type, ps->stats[STAT_HEALTH]);
#endif
		if ( runners[i].running && !running && !runners[i].invalid && bit != runners[i].finishBit
			&& ps->stats[STAT_HEALTH] > 0 && ps->pm_type == PM_NORMAL
			&& ps->commandTime >= runners[i].commandTime && timer[0] > 0 && timer[0] <= 3600000 ) {
			SV_EventsMovement( i, timer[0], Cvar_VariableString( "sv_mapChecksum" ) );
		}
		runners[i].running = running;
		runners[i].finishBit = bit;
		runners[i].commandTime = ps->commandTime;
		runners[i].spawn = ps->persistant[PERS_SPAWN_COUNT];
	}
}
