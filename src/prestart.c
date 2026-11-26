/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Pre-start circle jump: the DeFRaG timer starts at the start-line
 * trigger, so everything before the crossing is free. The world record
 * enters the line at about 320 ups; a TAS can circle-jump to well above
 * that first. A beam runs from the spawn through a gate just past the
 * line, then switches to pure speed, and the course is re-stitched from
 * the beam's exit state, which carries the timer start tick with it. */
#include "search.h"
#include "stitch.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

int prestartRun( const simWorld *w, const char *refPath, int beamWidth,
	int ticks, float apexCut, float gatePast, plan *out ) {
	beamCfg bc;
	plan sub;
	simPlayer entry;
	float gates[1][2];
	int ms;

	/* one gate just past the start line: the beam must cross the line to
	 * score it, and the chase hands over to the stitcher while the
	 * runner is still on the approach, not deep into the first corner.
	 * The line is normally a thin box crossed along one horizontal axis;
	 * take the thin axis and the spawn side. Courses whose box is thin
	 * in y keep the original Stone Halls gate exactly. */
	{
		float ex = w->startMaxs[0] - w->startMins[0];
		float ey = w->startMaxs[1] - w->startMins[1];
		float cx = ( w->startMins[0] + w->startMaxs[0] ) * 0.5f;
		float cy = ( w->startMins[1] + w->startMaxs[1] ) * 0.5f;
		if ( ex < ey ) {
			float sign = w->spawnOrigin[0] < cx ? 1.0f : -1.0f;
			gates[0][0] = ( sign > 0 ? w->startMaxs[0] : w->startMins[0] ) + sign * gatePast;
			gates[0][1] = cy;
			VectorSet( bc.dir, sign, 0, 0 );
		} else {
			gates[0][0] = 60.0f;
			gates[0][1] = w->startMins[1] + gatePast;
			VectorSet( bc.dir, 0, 1, 0 );
		}
	}

	memset( &bc, 0, sizeof( bc ) );
	bc.beamWidth = beamWidth;
	bc.totalTicks = ticks;
	bc.gates = gates;
	bc.gateCount = 1;
	bc.spawnAtWorldStart = qtrue;
	bc.speedPastGates = qtrue;

	memset( &sub, 0, sizeof( sub ) );
	searchCourse( w, &bc, &sub );

	/* roll the beam's own plan to the exact tick the timer started: the
	 * crossing state is the handover, with the built speed and the
	 * heading the gate chase gave it; the beam's rows past the crossing
	 * are dropped, the stitcher takes over on the approach */
	simInitPlayer( w, &entry );
	{
		int t, crossedAt = -1;
		plan trimmed;
		memset( &trimmed, 0, sizeof( trimmed ) );
		for ( t = 0; t < sub.count; t++ ) {
			const planRow *r = &sub.rows[t];
			simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
			cmd.forward = ( int )r->f0;
			cmd.right = ( int )r->r0;
			cmd.up = ( int )r->u0;
			cmd.yaw = r->yaw0;
			cmd.pitch = 0;
			simStep( w, &entry, &cmd );
			planPush( &trimmed, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, 0, cmd.attack );
			if ( entry.started ) { crossedAt = t + 1; break; }
		}
		if ( crossedAt < 0 ) {
			printf( "prestart: never crossed the start line\n" );
			planFree( &sub );
			planFree( &trimmed );
			return -1;
		}
		printf( "prestart: crossed at tick %d, speed %.1f, at %.0f %.0f\n",
			crossedAt,
			(double)(sqrtf( entry.ps.velocity[0] * entry.ps.velocity[0] + entry.ps.velocity[1] * entry.ps.velocity[1] )),
			(double)(entry.ps.origin[0]), (double)(entry.ps.origin[1]) );
		planFree( &sub );
		sub = trimmed;
	}

	{
		plan suffix;
		stitchCfg cfg;
		memset( &cfg, 0, sizeof( cfg ) );
		cfg.windowTicks = 2;
		cfg.tol = 64.0f;
		cfg.refPath = refPath;
		cfg.apexCut = apexCut;
		memset( &suffix, 0, sizeof( suffix ) );
		ms = stitchFromCfg( w, &cfg, &entry, &suffix );
		{
			int i;
			for ( i = 0; i < sub.count; i++ ) planPush( out, 1,
				( int )sub.rows[i].f0, ( int )sub.rows[i].r0, ( int )sub.rows[i].u0,
				sub.rows[i].yaw0, sub.rows[i].pitch0, (int)sub.rows[i].a0 );
			for ( i = 0; i < suffix.count; i++ ) planPush( out, 1,
				( int )suffix.rows[i].f0, ( int )suffix.rows[i].r0, ( int )suffix.rows[i].u0,
				suffix.rows[i].yaw0, suffix.rows[i].pitch0, (int)suffix.rows[i].a0 );
		}
		planFree( &suffix );
	}
	planFree( &sub );
	return ms;
}
