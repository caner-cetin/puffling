/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "simstate.h"
#include <stdio.h>
#include <string.h>

int simStateWrite( const simPlayer *p, const char *path ) {
	FILE *f = fopen( path, "w" );
	if ( !f ) return 0;
	fprintf( f, "# puffling simPlayer state: x y z yaw vx vy vz jumptime pmflags pmtime ground "
		"started startstep steps pitch roll dyaw doublejump speed gravity commandtime "
		"eflags waterlevel watertype haste hasrl enviro finished dead health\n" );
	fprintf( f, "state %.9g %.9g %.9g %.9g %.9g %.9g %.9g %d %d %d %d %d %d %d "
		"%.9g %.9g %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n",
		(double)(p->ps.origin[0]), (double)(p->ps.origin[1]), (double)(p->ps.origin[2]),
		(double)(p->ps.viewangles[YAW]),
		(double)(p->ps.velocity[0]), (double)(p->ps.velocity[1]), (double)(p->ps.velocity[2]),
		p->ps.stats[SIM_STAT_JUMPTIME], p->ps.pm_flags, p->ps.pm_time,
		simGrounded( &p->ps ), p->started, p->startStep, p->steps,
		(double)(p->ps.viewangles[PITCH]), (double)(p->ps.viewangles[ROLL]),
		(int) p->ps.delta_angles[YAW], p->ps.stats[SIM_STAT_DOUBLEJUMP],
		p->ps.speed, p->ps.gravity, (int) p->ps.commandTime, p->ps.eFlags,
		p->waterlevel, p->watertype, p->hasHaste ? 1 : 0, p->hasRL ? 1 : 0,
		p->hasEnviro ? 1 : 0, p->finished ? 1 : 0, p->dead ? 1 : 0,
		p->ps.stats[STAT_HEALTH] );
	fclose( f );
	return 1;
}

int simStateRead( const char *path, simPlayer *p ) {
	FILE *f = fopen( path, "r" );
	char buf[1024];
	int got = 0;
	if ( !f ) return 0;
	while ( fgets( buf, sizeof( buf ), f ) ) {
		const char *s = buf;
		float x, y, z, yaw, vx, vy, vz;
		int jt = 0, fl = 0, pt = 0, gr = 0, st = 0, ss = 0, sp = 0;
		float pitch = 0, roll = 0;
		int dyaw = 0, dbl = 0;
		int speed = 320, gravity = 800;
		int ct = 0, eflags = 0, wl = 0, wt = 0, haste = 0, rl = 0, enviro = 0;
		int fin = 0, dead = 0, health = 100;
		int n;
		while ( *s == ' ' || *s == '\t' ) s++;
		if ( *s == '#' || *s == '\n' || !*s ) continue;
		n = sscanf( s, "state %f %f %f %f %f %f %f %d %d %d %d %d %d %d "
			"%f %f %d %d %d %d %d %d %d %d %d %d %d %d %d %d",
			&x, &y, &z, &yaw, &vx, &vy, &vz, &jt, &fl, &pt, &gr, &st, &ss, &sp,
			&pitch, &roll, &dyaw, &dbl, &speed, &gravity, &ct, &eflags,
			&wl, &wt, &haste, &rl, &enviro, &fin, &dead, &health );
		if ( n < 14 ) continue;
		memset( p, 0, sizeof( *p ) );
		p->ps.pm_type = PM_NORMAL;
		VectorSet( p->ps.origin, x, y, z );
		VectorSet( p->ps.velocity, vx, vy, vz );
		p->ps.viewangles[YAW] = yaw;
		p->ps.viewangles[PITCH] = n >= 15 ? pitch : 0;
		p->ps.viewangles[ROLL] = n >= 16 ? roll : 0;
		p->ps.delta_angles[YAW] = ( short ) dyaw;
		p->ps.stats[SIM_STAT_JUMPTIME] = jt;
		p->ps.stats[SIM_STAT_DOUBLEJUMP] = dbl;
		p->ps.stats[STAT_HEALTH] = n >= 30 ? health : 100;
		p->ps.pm_flags = fl;
		p->ps.pm_time = pt;
		p->ps.groundEntityNum = gr ? 0 : ENTITYNUM_NONE;
		p->ps.speed = n >= 19 ? speed : 320;
		p->ps.gravity = n >= 20 ? gravity : 800;
		p->ps.commandTime = ct;
		p->ps.eFlags = eflags;
		p->waterlevel = wl;
		p->watertype = wt;
		p->hasHaste = haste ? qtrue : qfalse;
		p->hasRL = rl ? qtrue : qfalse;
		p->hasEnviro = enviro ? qtrue : qfalse;
		p->finished = fin ? qtrue : qfalse;
		p->dead = dead ? qtrue : qfalse;
		p->started = st ? qtrue : qfalse;
		p->startStep = ss;
		p->steps = sp;
		p->trigSteps = -1;
		got = 1;
		break;
	}
	fclose( f );
	return got;
}
