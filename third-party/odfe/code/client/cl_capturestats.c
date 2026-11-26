/* Per-frame run statistics for in-engine AVI capture. The DeFRaG HUD is
 * drawn by a pinned QVM that cannot be restyled without breaking the record
 * validation, so footage meant for content hides the HUD and burns a clean
 * overlay in afterwards. The overlay needs the numbers the HUD showed, once
 * per captured frame, so this writes one CSV line for every AVI frame
 * (cl_main.c calls it right beside CL_TakeVideoFrame, under the same
 * condition, keeping rows and frames in lockstep). Off unless cl_captureStats
 * is set, and demo playback only: the timer milliseconds live in the qagame
 * QVM's memory, which does not exist on a replaying client, so the elapsed
 * time is rebuilt downstream from the first moving frame; stats[12] is the
 * DeFRaG timer stat whose bit 8 marks a completed stop (sv_defrag.c).
 * The player origin rides along for the route strip: a stage progress line
 * projects it onto the course ruler downstream. Older captures keep their
 * eight columns; the renderer treats a missing origin as "no route".
 */
#include "client.h"

static fileHandle_t statsFile;
static int statsFrame;

void CL_CaptureStatsFrame( void ) {
	const playerState_t *ps = &cl.snap.ps;
	char line[256];
	int speed;

	if ( !clc.demoplaying || !Cvar_VariableIntegerValue( "cl_captureStats" ) ) return;
	if ( !statsFile ) {
		const char *header = "frame,realtime,servertime,timerstat,speed,movedir,jump,yaw,x,y,z\n";
		statsFile = FS_FOpenFileWrite( "capture-stats.csv" );
		if ( !statsFile ) return;
		FS_Write( header, strlen( header ), statsFile );
	}
	speed = ( int ) ( sqrt( ps->velocity[0] * ps->velocity[0] + ps->velocity[1] * ps->velocity[1] ) + 0.5f );
	/* movedir is the pressed-key compass (bg_pmove.c PM_SetMovementDir);
	 * 2 is PMF_JUMP_HELD (bg_public.h), spelled out because the client does
	 * not include the game headers; yaw feeds the mouse-turn indicator. */
	Com_sprintf( line, sizeof( line ), "%d,%d,%d,%d,%d,%d,%d,%.2f,%.1f,%.1f,%.1f\n",
		statsFrame++, cls.realtime, cl.serverTime, ps->stats[12], speed,
		ps->movementDir, ( ps->pm_flags & 2 ) ? 1 : 0, ps->viewangles[YAW],
		ps->origin[0], ps->origin[1], ps->origin[2] );
	FS_Write( line, strlen( line ), statsFile );
	FS_Flush( statsFile );
}

void CL_CaptureStatsShutdown( void ) {
	if ( statsFile ) FS_FCloseFile( statsFile );
	statsFile = 0;
	statsFrame = 0;
}
