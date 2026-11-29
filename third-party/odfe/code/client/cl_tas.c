/* Private native TAS authoring tool. Never runs in the browser or online.
 * Scripts contain walk/strafe waypoints or explicit input rows.
 * Walk steers using snapshots; input rows supply explicit 8 ms commands.
 * Normal collision, movement physics and DeFRaG timer triggers remain active.
 */
#include "client.h"
#include "../qcommon/cm_public.h"

#define TAS_MAX_ROWS 32768
typedef struct { int ticks, ramp, strafe, hop, follow, attack, weapon; float x, y, radius, yaw, pitch; 
	float f0, r0, u0, f1, r1, u1, yaw0, pitch0, yaw2, pitch2; } tasRow_t;
#define TAS_MAX_REFS 4096
typedef struct { float x, y, heading; } tasRef_t;
static tasRef_t refs[TAS_MAX_REFS];
static int refCount, refIndex;
static tasRow_t *rows;
static int rowCount, rowIndex, rowStart, rowCmds, startTime, finishTime;
static qboolean loaded, done;
static int jumps, strafeSide = 1, strafeStart, lastCmdTime;
static int tasStep, tasNextMs;
static float maxSpeed, lastVerticalSpeed;
static cvar_t *tasLook, *tasGain, *tasLead;
static fileHandle_t inputTrace;

/* Half away from zero, like the engine's own SnapVector on this platform:
 * the sim must bit-match this rounding when it replays ramp rows. */
static int TAS_RoundMove( float v ) {
	return ( int ) ( v < 0 ? v - 0.5f : v + 0.5f );
}

/* The trace row is written one command late: the input is the command
 * that was just sent, the state is the snapshot after it ran. The row
 * index and input are kept here until the next call proves a fresh
 * snapshot arrived. Writing cl.snap.ps at the command's own call records
 * the state before the move, and a stale snapshot then repeats a row and
 * shifts every later row by one. */
typedef struct {
	int time, row, forward, right, up;
	float yaw;
	int snapNum;
	int cmdTime;             /* ps.commandTime before the pending command */
	qboolean valid;
} tasPending;
static tasPending pendingTrace;

static void TAS_TraceFlush( void ) {
	char line[256];
	if ( !inputTrace || !pendingTrace.valid ) return;
	Com_sprintf(line, sizeof(line), "%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%.3f\n",
		pendingTrace.time, pendingTrace.row,
		cl.snap.ps.origin[0], cl.snap.ps.origin[1], cl.snap.ps.origin[2],
		cl.snap.ps.velocity[0], cl.snap.ps.velocity[1], cl.snap.ps.velocity[2],
		pendingTrace.forward, pendingTrace.right, pendingTrace.up, pendingTrace.yaw);
	FS_Write(line, strlen(line), inputTrace);
	pendingTrace.valid = qfalse;
}

static float TAS_Angle( float angle ) {
	while (angle > 180) angle -= 360;
	while (angle < -180) angle += 360;
	return angle;
}

/* Follow rows track a recorded line (ref rows): the heading of the
 * recorded velocity a few points ahead of the closest point, which turns
 * early enough for the slow VQ3 air turn, corrected toward the line by the
 * cross-track distance. */
static float TAS_FollowHeading( void ) {
	const float *o = cl.snap.ps.origin;
	float best = 1e30f, cross, heading;
	int i, end = refIndex + 40 < refCount ? refIndex + 40 : refCount, lead;
	for ( i = refIndex; i < end; i++ ) {
		float d = (refs[i].x - o[0]) * (refs[i].x - o[0]) + (refs[i].y - o[1]) * (refs[i].y - o[1]);
		if ( d < best ) { best = d; refIndex = i; }
	}
	lead = refIndex + tasLead->integer < refCount ? refIndex + tasLead->integer : refCount - 1;
	heading = refs[lead].heading;
	cross = ( o[0] - refs[refIndex].x ) * -sin( DEG2RAD( refs[refIndex].heading ) )
		+ ( o[1] - refs[refIndex].y ) * cos( DEG2RAD( refs[refIndex].heading ) );
	cross *= tasGain->value;
	if ( cross > 30 ) cross = 30;
	if ( cross < -30 ) cross = -30;
	return heading - cross;
}

/* True if the player touches walkable ground within the next few 8 ms
 * ticks of free fall. Jump is held only then: VQ3 counts upmove in
 * PM_CmdScale, so holding it through the air cuts the wish speed to 261
 * and the air acceleration with it. PM_WalkMove checks the jump before
 * friction, so a jump held on the landing tick keeps all the speed. */
static qboolean TAS_Landing( int ticks ) {
	static vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
	const playerState_t *ps = &cl.snap.ps;
	vec3_t end;
	trace_t trace;
	float t = ticks * 0.008f;
	if ( ps->velocity[2] > 0 ) return qfalse;
	end[0] = ps->origin[0] + ps->velocity[0] * t;
	end[1] = ps->origin[1] + ps->velocity[1] * t;
	end[2] = ps->origin[2] + ps->velocity[2] * t - 400 * t * t - 0.25f;
	CM_BoxTrace( &trace, ps->origin, end, mins, maxs, 0, CONTENTS_SOLID | CONTENTS_PLAYERCLIP, qfalse );
	return trace.fraction < 1 && trace.plane.normal[2] >= 0.7f;
}

/* VQ3 thrust is limited by the velocity projection onto wishdir. With
 * W+strafe the wishdir is 45 degrees from view. Choose the view from the
 * velocity vector and the 8 ms air-acceleration budget, then steer the
 * sign using heading error. No velocity or position is written.
 * The runner chases the corridor (sx,sy) to the row's point, not the point:
 * aim inside the runner's projection onto the segment with a lookahead, so a
 * fast pass never wraps around the end point and orbits it. */
static void TAS_Strafe( tasRow_t *r, usercmd_t *cmd, float dx, float dy, float sx, float sy ) {
	float speed = sqrt(cl.snap.ps.velocity[0]*cl.snap.ps.velocity[0] + cl.snap.ps.velocity[1]*cl.snap.ps.velocity[1]);
	float segLen = sqrt((r->x - sx)*(r->x - sx) + (r->y - sy)*(r->y - sy));
	if ( segLen > 10 ) {
		float ux = (r->x - sx) / segLen, uy = (r->y - sy) / segLen;
		float px = cl.snap.ps.origin[0] - sx, py = cl.snap.ps.origin[1] - sy;
		float t = px*ux + py*uy, look = speed * tasLook->value >= 200 ? speed * tasLook->value : 200;
		float ahead = t + look, ax, ay;
		int next = rowIndex;
		if ( ahead < 0 ) ahead = 0;
		ax = sx + ux * ( ahead < segLen ? ahead : segLen );
		ay = sy + uy * ( ahead < segLen ? ahead : segLen );
		/* The lookahead runs on through the following strafe rows, so the
		 * runner starts each turn before the corner instead of at it. */
		ahead -= segLen;
		while ( ahead > 0 && next + 1 < rowCount && rows[next + 1].strafe ) {
			float nx = rows[next + 1].x - rows[next].x, ny = rows[next + 1].y - rows[next].y;
			float len = sqrt(nx * nx + ny * ny);
			next++;
			if ( len < 1 ) continue;
			ax = rows[next - 1].x + nx * ( ahead < len ? ahead : len ) / len;
			ay = rows[next - 1].y + ny * ( ahead < len ? ahead : len ) / len;
			ahead -= len;
		}
		dx = ax - cl.snap.ps.origin[0];
		dy = ay - cl.snap.ps.origin[1];
	}
	float heading = atan2(dy, dx) * 180 / M_PI;
	if ( r->follow && refCount > 1 ) heading = TAS_FollowHeading();
	float velocityHeading = speed > 1 ? atan2(cl.snap.ps.velocity[1], cl.snap.ps.velocity[0]) * 180 / M_PI : heading;
	float error = TAS_Angle(heading - velocityHeading);
	/* Beyond ~25 degrees off heading, rotate the wish direction further
	 * into the turn: wishdir = view +/- 45, so a view angle closer to the
	 * perpendicular than 45 away steers a fast corner that the 45-degree
	 * setting would overshoot into the far wall. */
	float boost = error > 60 || error < -60 ? 5.0f : error > 25 || error < -25 ? 20.0f : 45.0f;
	float theta;
	int elapsed = cl.serverTime - strafeStart;
	qboolean ground = cl.snap.ps.groundEntityNum != ENTITYNUM_NONE;
	if (!strafeStart) { strafeStart = cl.serverTime; elapsed = 0; }
	if (speed < 250 && ground) {
		/* Ground circle: diagonal input and a rotating wish direction.
		 * Only from a slow start; arriving at run speed must jump at once,
		 * a ground circle would only bleed the speed into the turn. */
		/* After friction, choose a ground wishdir that uses the full 25.6
		 * UPS acceleration budget while rotating toward the runway. */
		theta = speed * 0.952f > 294.4f ? acos(294.4f / (speed * 0.952f)) * 180 / M_PI : 0;
		r->yaw = elapsed < 16 ? heading - 85 : velocityHeading + theta - 45;
		cmd->forwardmove = 127; cmd->rightmove = -127;
		cmd->upmove = elapsed > 240 ? 127 : 0;
		return;
	}
	if (error > (r->follow ? 0.5f : 3)) strafeSide = 1;
	else if (error < (r->follow ? -0.5f : -3)) strafeSide = -1;
	/* 320 wishspeed, 1 airaccelerate, 0.008 seconds => 2.56 UPS. */
	theta = speed > 317.44f ? acos(317.44f / speed) * 180 / M_PI + 1.0f : 0;
	r->yaw = velocityHeading + strafeSide * (theta - boost);
	cmd->forwardmove = 127;
	cmd->rightmove = -strafeSide * 127;
	/* Release in the air; press again just before the landing tick so the
	 * jump is held when it arrives. Chain through the whole row: stopping
	 * the hops short bleeds speed before every waypoint. */
	cmd->upmove = ground ? !(cl.snap.ps.pm_flags & PMF_JUMP_HELD) ? 127 : 0
		: TAS_Landing( 3 ) ? 127 : 0;
}

static void TAS_Load( const char *name ) {
	char *data, *line, *next;
	int length;
	length = FS_ReadFile( name, (void **)&data );
	if ( length <= 0 ) Com_Error( ERR_DROP, "TAS: script not found: %s", name );
	if ( !rows ) {
		/* outside the zones: a full-course script of one-tick rows is
		 * megabytes and the small zone is sized for tags, not buffers */
		rows = calloc( TAS_MAX_ROWS, sizeof( tasRow_t ) );
		if ( !rows ) Com_Error( ERR_DROP, "TAS: out of memory for %d rows", TAS_MAX_ROWS );
	}
	for ( line = data; line && *line; line = next ) {
		tasRow_t r;
		int fields;
		next = strchr( line, '\n' );
		if ( next ) *next++ = '\0';
		while ( *line == ' ' || *line == '\t' || *line == '\r' ) line++;
		if ( !*line || *line == '#' ) continue;
		Com_Memset( &r, 0, sizeof(r) );
		r.yaw = 90;
		if ( !strncmp( line, "walk ", 5 ) || !strncmp( line, "strafe ", 7 ) || !strncmp( line, "hop ", 4 ) ) {
			int prefix = !strncmp(line, "hop ", 4) ? 4 : ( !strncmp(line, "strafe ", 7) ? 7 : 5 );
			r.strafe = prefix == 7;
			r.hop = prefix == 4;
			fields = sscanf( line + prefix, "%f %f %f", &r.x, &r.y, &r.radius );
			if ( fields != 3 || !isfinite(r.x) || !isfinite(r.y) || !isfinite(r.radius) || fabs(r.x) > 131072 || fabs(r.y) > 131072 || r.radius < 4 || r.radius > 128 )
				Com_Error( ERR_DROP, "TAS: invalid walk row" );
		} else if ( !strncmp( line, "ref ", 4 ) ) {
			float vx, vy;
			if ( refCount == TAS_MAX_REFS ) Com_Error( ERR_DROP, "TAS: too many ref rows" );
			fields = sscanf( line + 4, "%f %f %f %f", &refs[refCount].x, &refs[refCount].y, &vx, &vy );
			if ( fields != 4 || !isfinite(refs[refCount].x) || !isfinite(refs[refCount].y) || !isfinite(vx) || !isfinite(vy)
				|| fabs(refs[refCount].x) > 131072 || fabs(refs[refCount].y) > 131072 ) Com_Error( ERR_DROP, "TAS: invalid ref row" );
			refs[refCount++].heading = atan2( vy, vx ) * 180 / M_PI;
			continue;
		} else if ( !strncmp( line, "follow ", 7 ) ) {
			r.strafe = r.follow = 1;
			fields = sscanf( line + 7, "%f %f %f", &r.x, &r.y, &r.radius );
			if ( fields != 3 || !isfinite(r.x) || !isfinite(r.y) || !isfinite(r.radius) || fabs(r.x) > 131072 || fabs(r.y) > 131072 || r.radius < 4 || r.radius > 128 )
				Com_Error( ERR_DROP, "TAS: invalid follow row" );
		} else if ( !strncmp( line, "input ", 6 ) ) {
			fields = sscanf( line + 6, "%d %f %f %f %f %f %d %d", &r.ticks, &r.f0, &r.r0, &r.u0, &r.yaw, &r.pitch, &r.attack, &r.weapon );
			if ( fields == 6 ) { r.attack = 0; r.weapon = 0; }   /* both columns are optional */
			else if ( fields == 7 ) r.weapon = 0;
			if ( ( fields != 6 && fields != 7 && fields != 8 ) || ( r.attack != 0 && r.attack != 1 )
				|| r.weapon < 0 || r.weapon >= WP_NUM_WEAPONS
				|| r.ticks < 1 || r.ticks > 22500 || r.f0 < -127 || r.f0 > 127 || r.r0 < -127 || r.r0 > 127 || r.u0 < -127 || r.u0 > 127
				|| !isfinite(r.yaw) || fabs(r.yaw) > 360000 || !isfinite(r.pitch) || fabs(r.pitch) > 89 ) Com_Error( ERR_DROP, "TAS: invalid input row" );
		} else if ( !strncmp( line, "ramp ", 5 ) ) {
			/* ramp <ticks> <f0> <f1> <r0> <r1> <u0> <u1> <yaw0> <yaw1> [<pitch0> <pitch1>]
			 * one row spans ticks 8 ms commands; tick k uses fraction
			 * k/(ticks-1), so both endpoints are hit exactly */
			fields = sscanf( line + 5, "%d %f %f %f %f %f %f %f %f %f %f",
				&r.ticks, &r.f0, &r.f1, &r.r0, &r.r1, &r.u0, &r.u1, &r.yaw, &r.yaw2, &r.pitch, &r.pitch2 );
			if ( fields == 9 ) {
				r.pitch = r.pitch2 = 0;
			} else if ( fields != 11 ) {
				Com_Error( ERR_DROP, "TAS: ramp row needs 9 or 11 fields" );
			}
			if ( r.ticks < 1 || r.ticks > 22500
				|| r.f0 < -127 || r.f0 > 127 || r.f1 < -127 || r.f1 > 127
				|| r.r0 < -127 || r.r0 > 127 || r.r1 < -127 || r.r1 > 127
				|| r.u0 < -127 || r.u0 > 127 || r.u1 < -127 || r.u1 > 127
				|| !isfinite(r.yaw) || fabs(r.yaw) > 360000 || !isfinite(r.yaw2) || fabs(r.yaw2) > 360000
				|| !isfinite(r.pitch) || fabs(r.pitch) > 89 || !isfinite(r.pitch2) || fabs(r.pitch2) > 89 )
				Com_Error( ERR_DROP, "TAS: invalid ramp row" );
			r.yaw0 = r.yaw;
			r.pitch0 = r.pitch;
			r.ramp = 1;
		} else Com_Error( ERR_DROP, "TAS: unknown row: %s", line );
		if ( rowCount == TAS_MAX_ROWS ) Com_Error( ERR_DROP, "TAS: too many rows" );
		rows[rowCount++] = r;
	}
	FS_FreeFile( data );
	if ( !rowCount ) Com_Error( ERR_DROP, "TAS: empty script" );
	loaded = qtrue;
	tasLook = Cvar_Get( "cl_tasLook", "0.6", 0 );
	tasGain = Cvar_Get( "cl_tasGain", "0.08", 0 );
	tasLead = Cvar_Get( "cl_tasLead", "3", 0 );
	startTime = cl.serverTime;
	/* One command per step of real time. The game's ClientThink clamps a
	 * command time that runs more than 200 ms ahead of level.time (its
	 * speedup guard), so a client that emits faster than the step makes the
	 * re-timed clock outrun the server's real clock and every command past
	 * the clamp runs at level.time's pace instead of the step. Emitting at
	 * the step rate keeps the two clocks together. */
	tasStep = Cvar_VariableIntegerValue( "sv_usercmdStep" );
	if ( tasStep < 1 ) tasStep = Cvar_VariableIntegerValue( "pmove_msec" );
	if ( tasStep < 1 ) tasStep = 8;
	if ( tasStep > 100 ) tasStep = 100;
	tasNextMs = Sys_Milliseconds();
	inputTrace = FS_FOpenFileWrite("tas-inputs.csv");
	if (inputTrace) {
		const char *header = "time,row,x,y,z,vx,vy,vz,forward,right,jump,yaw\n";
		FS_Write(header, strlen(header), inputTrace);
	}
	Cvar_Set( "cl_tasComplete", "0" );
	Cbuf_AddText( "record tas\n" );
	Com_Printf( "TAS: loaded %d rows, recording demos/tas\n", rowCount );
}


/* The rocket's entity in the snapshot, for calibrating the simulator's
 * projectile against the engine: the spawn origin and velocity, and the
 * command where it leaves the snapshot (the explosion). */
static int tasCmd;
static void TAS_MissileTrace( void ) {
	static int lastNum = -1;
	int i, present = 0;
	if ( !Cvar_VariableIntegerValue( "cl_tasTraceMissile" ) ) return;
	for ( i = 0; i < cl.snap.numEntities; i++ ) {
		const entityState_t *es = &cl.parseEntities[ ( cl.snap.parseEntitiesNum + i ) & ( MAX_PARSE_ENTITIES - 1 ) ];
		if ( es->eType != ET_MISSILE ) continue;
		if ( es->number != lastNum ) {
			Com_Printf( "TAS missile: spawn cmd %d row %d+%d time %d at %.2f %.2f %.2f vel %.1f %.1f %.1f viewheight %d pm_flags %x sv_fps %d ps.z %.2f\n",
				tasCmd, rowIndex, rowCmds, cl.serverTime,
				es->pos.trBase[0], es->pos.trBase[1], es->pos.trBase[2],
				es->pos.trDelta[0], es->pos.trDelta[1], es->pos.trDelta[2],
				cl.snap.ps.viewheight, cl.snap.ps.pm_flags,
				Cvar_VariableIntegerValue( "sv_fps" ), cl.snap.ps.origin[2] );
			lastNum = es->number;
		}
		present = 1;
		break;
	}
	if ( lastNum >= 0 && !present ) {
		Com_Printf( "TAS missile: gone cmd %d row %d+%d time %d\n",
			tasCmd, rowIndex, rowCmds, cl.serverTime );
		lastNum = -1;
	}
}

void CL_TASCommand( usercmd_t *cmd ) {
	const char *script = Cvar_VariableString( "cl_tasScript" );
	tasRow_t *r;
	float dx, dy, distance, scale, speed;
	if ( !*script || done || cls.state != CA_ACTIVE ) return;
	/* No remote server, network sockets, multiplayer or browser execution. */
	if ( !com_sv_running->integer || clc.serverAddress.type != NA_LOOPBACK
		|| Cvar_VariableIntegerValue("net_enabled") || Cvar_VariableIntegerValue("sv_maxclients") != 1 ) {
		Com_Error( ERR_DROP, "TAS requires a private, network-disabled, one-player listen server" );
	}
	tasCmd++;
	TAS_MissileTrace();
	if ( pendingTrace.valid ) TAS_TraceFlush();
	if ( !loaded ) TAS_Load( script );
	Com_Memset( cmd, 0, sizeof(*cmd) );
	/* Between steps, send the previous command's time again: the server
	 * drops any command whose time is not past the last executed one, so
	 * the plan advances one row per executed step and nothing else. */
	if ( !Cvar_VariableIntegerValue( "cl_tasLockstep" ) && Sys_Milliseconds() < tasNextMs ) {
		cmd->serverTime = lastCmdTime;
		return;
	}
	tasNextMs += tasStep;
	cmd->serverTime = cl.serverTime;
	/* Two frames can land in the same millisecond, and the client clock
	 * steps back when it re-syncs. The server drops any command whose time
	 * is not past the previous one, so one lost command shifts every later
	 * plan row by a move and no open-loop script survives it. Stamp
	 * strictly increasing times instead; a millisecond of drift is
	 * nothing next to the 400 ms window the server's re-timing allows. */
	if ( cmd->serverTime <= lastCmdTime ) {
		cmd->serverTime = lastCmdTime + 1;
	}
	lastCmdTime = cmd->serverTime;
	cmd->weapon = cl.snap.ps.weapon;
	speed = sqrt(cl.snap.ps.velocity[0]*cl.snap.ps.velocity[0] + cl.snap.ps.velocity[1]*cl.snap.ps.velocity[1]);
	if (speed > maxSpeed) maxSpeed = speed;
	if (lastVerticalSpeed <= 0 && cl.snap.ps.velocity[2] > 100) {
		jumps++;
		Com_Printf("TAS tech: jump=%d takeoffSpeed=%.1f\n", jumps, speed);
	}
	lastVerticalSpeed = cl.snap.ps.velocity[2];
	/* The DeFRaG finish sets cl_tasComplete. Scripts that end without
	 * finishing the course (validation runs, segment tests) set
	 * cl_tasQuitOnEnd to stop the same way instead of waiting out the
	 * 180 second limit. */
	if ( Cvar_VariableIntegerValue("cl_tasComplete")
		|| ( Cvar_VariableIntegerValue("cl_tasQuitOnEnd") && rowIndex >= rowCount ) ) {
		if ( !finishTime ) finishTime = cl.serverTime;
		if ( cl.serverTime - finishTime >= 1000 ) {
			done = qtrue;
			if (inputTrace) { FS_FCloseFile(inputTrace); inputTrace = 0; }
			Com_Printf("TAS tech summary: jumps=%d maxSpeed=%.1f\n", jumps, maxSpeed);
			Cbuf_AddText( "stoprecord\nquit\n" );
		}
		return;
	}
	if ( cl.serverTime - startTime > 180000 ) Com_Error( ERR_DROP, "TAS: no finish within 180 seconds" );
	/* Let recording and the initial snapshot settle before moving. */
	if ( cl.serverTime - startTime < 1000 ) return;
	while ( rowIndex < rowCount ) {
		r = &rows[rowIndex];
		if ( !rowStart ) rowStart = cl.serverTime;
		if ( r->ticks ) {
			/* Input rows advance per command, not per cl.serverTime: the
			 * server quantizes every command to exactly one 8 ms move, so
			 * counting commands keeps open-loop scripts deterministic
			 * against replay in the offline simulator. */
			if ( rowCmds >= r->ticks ) { rowIndex++; rowCmds = 0; rowStart = 0; strafeStart = 0; continue; }
			if ( r->ramp ) {
				float f = r->ticks > 1 ? ( float ) rowCmds / ( r->ticks - 1 ) : 0.0f;
				cmd->forwardmove = TAS_RoundMove( r->f0 + ( r->f1 - r->f0 ) * f );
				cmd->rightmove = TAS_RoundMove( r->r0 + ( r->r1 - r->r0 ) * f );
				cmd->upmove = TAS_RoundMove( r->u0 + ( r->u1 - r->u0 ) * f );
				r->yaw = r->yaw0 + ( r->yaw2 - r->yaw0 ) * f;
				r->pitch = r->pitch0 + ( r->pitch2 - r->pitch0 ) * f;
			} else {
				cmd->forwardmove = TAS_RoundMove( r->f0 );
				cmd->rightmove = TAS_RoundMove( r->r0 );
				cmd->upmove = TAS_RoundMove( r->u0 );
			}
			/* the optional attack column fires the selected weapon for
			 * this row's commands; every other row releases it. The
			 * optional weapon column selects it (0 leaves the current
			 * one), so a plan can raise the launcher before firing. */
			if ( r->attack ) cmd->buttons |= BUTTON_ATTACK;
			else cmd->buttons &= ~BUTTON_ATTACK;
			if ( r->weapon ) cmd->weapon = ( byte )r->weapon;
			rowCmds++;
		} else {
			dx = r->x - cl.snap.ps.origin[0]; dy = r->y - cl.snap.ps.origin[1];
			/* Catch the box, and also catch once the corridor toward this
			 * row's point has already been crossed: at speed the runner may
			 * pass through the arrival box while steering, and a stuck row
			 * would then chase a target behind it forever. */
			if ( fabs(dx) <= r->radius && fabs(dy) <= r->radius ) {
				Com_Printf("TAS: waypoint %d at %.0f %.0f %.0f\n", rowIndex + 1, cl.snap.ps.origin[0], cl.snap.ps.origin[1], cl.snap.ps.origin[2]);
				rowIndex++; rowCmds = 0; rowStart = 0; strafeStart = 0; continue;
			}
			if ( rowIndex > 0 && !rows[rowIndex - 1].ticks ) {
				float ux = r->x - rows[rowIndex - 1].x, uy = r->y - rows[rowIndex - 1].y;
				float segLen = sqrt(ux * ux + uy * uy);
				if ( segLen > 10 ) {
					ux /= segLen; uy /= segLen;
					float px = cl.snap.ps.origin[0] - rows[rowIndex - 1].x;
					float py = cl.snap.ps.origin[1] - rows[rowIndex - 1].y;
					if ( px*ux + py*uy >= segLen ) {
						Com_Printf("TAS: waypoint %d passed at %.0f %.0f %.0f\n", rowIndex + 1, cl.snap.ps.origin[0], cl.snap.ps.origin[1], cl.snap.ps.origin[2]);
						rowIndex++; rowCmds = 0; rowStart = 0; strafeStart = 0; continue;
					}
				}
			}
			/* Ease near each waypoint so a running client does not overshoot. */
			distance = sqrt(dx * dx + dy * dy);
			scale = distance < 100 ? 0.4f : 1.0f;
			/* Strafe until the target: the 500-unit window used to walk the
			 * final stretch, which bled every row's speed into the corners.
			 * The walking ease stays for the last row and for rows followed
			 * by a walk row, where the corner runs against the speed; inside
			 * a strafe chain it would only bleed the hops. */
			/* Every strafe row steers straight into its target box. Rows
			 * followed by a walk row ease over the last 150 units, where the
			 * next corner runs against the speed; inside a strafe chain that
			 * ease only bled the hops. */
			if (r->strafe && (distance > 150 || (rowIndex + 1 < rowCount && rows[rowIndex + 1].strafe))) {
				TAS_Strafe(r, cmd, dx, dy, rowIndex ? rows[rowIndex - 1].x : r->x, rowIndex ? rows[rowIndex - 1].y : r->y);
			} else {
				r->yaw = 90;
			cmd->forwardmove = fabs(dy) <= r->radius ? 0 : (dy > 0 ? 127 : -127) * scale;
			cmd->rightmove = fabs(dx) <= r->radius ? 0 : (dx > 0 ? 127 : -127) * scale;
			if ( r->hop ) cmd->upmove = 127;
			}
		}
		/* Send the angle the server will reconstruct as exactly the
		 * plan's short angle. The game adds ps->delta_angles to the
		 * command angles, so converting the plan yaw through
		 * (yaw - delta) and back truncates it a few short units off the
		 * simulator's ANGLE2SHORT(yaw). Subtracting the delta in short
		 * space makes the reconstructed angle identical. */
		cl.viewangles[YAW] = r->yaw;
		cl.viewangles[PITCH] = r->pitch;
		cl.viewangles[ROLL] = 0;
		cmd->angles[YAW] = ANGLE2SHORT(r->yaw) - cl.snap.ps.delta_angles[YAW];
		cmd->angles[PITCH] = ANGLE2SHORT(r->pitch) - cl.snap.ps.delta_angles[PITCH];
		cmd->angles[ROLL] = -cl.snap.ps.delta_angles[ROLL];
		pendingTrace.time = cmd->serverTime;
		pendingTrace.row = rowIndex;
		pendingTrace.forward = cmd->forwardmove;
		pendingTrace.right = cmd->rightmove;
		pendingTrace.up = cmd->upmove;
		pendingTrace.yaw = r->yaw;
		pendingTrace.snapNum = cl.snap.messageNum;
		pendingTrace.cmdTime = cl.snap.ps.commandTime;
		pendingTrace.valid = qtrue;
		return;
	}
}

/* Reading a demo, cl_tasDump writes each snapshot's player state, so a
 * route can be studied from a recorded run. */
void CL_TASSnapshot( void ) {
	static fileHandle_t dump;
	static int last;
	char line[512];
	const playerState_t *ps = &cl.snap.ps;
	if ( !clc.demoplaying || !*Cvar_VariableString( "cl_tasDump" ) ) return;
	if ( !dump ) {
		dump = FS_FOpenFileWrite( Cvar_VariableString( "cl_tasDump" ) );
		if ( !dump ) return;
		const char *header = "time,command,x,y,z,vx,vy,vz,pitch,yaw,ground,flags,movedir,weapon,weaponTime,ammo,health,quad,enviro,haste,eventSequence,event0,event1,eflags\n";
		FS_Write( header, strlen( header ), dump );
		fileHandle_t entities = FS_FOpenFileWrite( "tas-demo-entities.csv" );
		if ( entities ) {
			const char *eh = "number,type,model,x,y,z,trajectory\n";
			FS_Write( eh, strlen( eh ), entities );
			for ( int i = 0; i < cl.snap.numEntities; i++ ) {
				const entityState_t *es = &cl.parseEntities[( cl.snap.parseEntitiesNum + i ) & ( MAX_PARSE_ENTITIES - 1 )];
				Com_sprintf( line, sizeof( line ), "%d,%d,%d,%.3f,%.3f,%.3f,%d\n", es->number, es->eType, es->modelindex,
					es->pos.trBase[0], es->pos.trBase[1], es->pos.trBase[2], es->pos.trType );
				FS_Write( line, strlen( line ), entities );
			}
			FS_FCloseFile( entities );
		}
	}
	if ( ps->commandTime == last ) return;
	last = ps->commandTime;
	Com_sprintf( line, sizeof(line), "%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
		cl.snap.serverTime, ps->commandTime, ps->origin[0], ps->origin[1], ps->origin[2],
		ps->velocity[0], ps->velocity[1], ps->velocity[2], ps->viewangles[PITCH], ps->viewangles[YAW],
		ps->groundEntityNum != ENTITYNUM_NONE, ps->pm_flags, ps->movementDir,
		ps->weapon, ps->weaponTime, ps->ammo[ps->weapon], ps->stats[STAT_HEALTH],
		ps->powerups[PW_QUAD], ps->powerups[PW_BATTLESUIT], ps->powerups[PW_HASTE],
		ps->eventSequence, ps->events[0], ps->events[1], ps->eFlags );
	FS_Write( line, strlen(line), dump );
	FS_Flush( dump );
}
