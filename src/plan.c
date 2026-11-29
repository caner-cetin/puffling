/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "plan.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <sys/stat.h>

const char *const planEnvNames[] = {
	"PUFFLING_POWERUPS",
	"PUFFLING_LOCKSTEP",
	"PUFFLING_NO_SETTLE",
	"PUFFLING_RAMP_JUMP",
	"PUFFLING_SIDE_ONLY",
	"PUFFLING_WALKOFF",
	"PUFFLING_ROCKETS",
	"PUFFLING_ROCKET_PITCH",
	"PUFFLING_SQUASH",
	"PUFFLING_SIDE_HOLD",
	"PUFFLING_SIDE_LATCH",
	"PUFFLING_YAW_CAP",
	"PUFFLING_YAW_HOLD",
	NULL
};

int planGravity = 800;

static int planEnvIndex( const char *name, size_t len ) {
	int i;
	for ( i = 0; planEnvNames[i]; i++ )
		if ( strlen( planEnvNames[i] ) == len && !strncmp( planEnvNames[i], name, len ) ) return i;
	return -1;
}

int planEnvRead( const char *path, planEnv *out ) {
	FILE *f = fopen( path, "r" );
	char line[512];
	memset( out, 0, sizeof( *out ) );
	out->gravity = 800;
	if ( !f ) return 0;
	while ( fgets( line, sizeof( line ), f ) ) {
		char *s = line, *eq, *end;
		int k, g;
		while ( *s == ' ' || *s == '\t' ) s++;
		if ( *s != '#' ) {
			/* the header sits above the first command row */
			if ( *s && *s != '\n' && strncmp( s, "spawn ", 6 ) ) break;
			continue;
		}
		if ( !strncmp( s, "# puffling env v1", 17 ) ) { out->recorded = 1; continue; }
		if ( sscanf( s, "# gravity %d", &g ) == 1 ) { out->gravity = g; continue; }
		if ( strncmp( s, "# env ", 6 ) ) continue;
		s += 6;
		eq = strchr( s, '=' );
		if ( !eq ) continue;
		k = planEnvIndex( s, ( size_t )( eq - s ) );
		if ( k < 0 ) continue;
		end = eq + 1 + strcspn( eq + 1, "\r\n" );
		*end = 0;
		snprintf( out->store[k], sizeof( out->store[k] ), "%s", eq + 1 );
		out->values[k] = out->store[k];
	}
	fclose( f );
	return 1;
}

void planEnvCurrent( planEnv *out ) {
	int i;
	memset( out, 0, sizeof( *out ) );
	out->recorded = 1;
	out->gravity = planGravity;
	for ( i = 0; planEnvNames[i]; i++ ) {
		const char *v = getenv( planEnvNames[i] );
		if ( !v ) continue;
		snprintf( out->store[i], sizeof( out->store[i] ), "%s", v );
		out->values[i] = out->store[i];
	}
}

/* the first PLAN_ENV_REPLAY names change simStep itself; the rest only
 * change what the hop controller rolls, so recorded commands replay the
 * same under them */
#define PLAN_ENV_REPLAY 3

void planEnvSignature( const planEnv *e, char *buf, int size ) {
	int i, n = 0;
	buf[0] = 0;
	for ( i = 0; i < PLAN_ENV_REPLAY && planEnvNames[i] && n < size; i++ ) {
		if ( !e->values[i] ) continue;
		n += snprintf( buf + n, ( size_t )( size - n ), "%s%s=%s", n ? "," : "", planEnvNames[i], e->values[i] );
	}
	if ( n < size ) snprintf( buf + n, ( size_t )( size - n ), "%sg%d", n ? ";" : "", e->gravity );
}

/* plan arguments: the files a command reads, never the ones it writes */
static int planEnvIsInput( int argc, char **argv, int i ) {
	const char *a = argv[i];
	size_t n = strlen( a );
	struct stat st;
	( void ) argc;
	if ( i > 0 && ( !strcmp( argv[i - 1], "--out" ) || !strcmp( argv[i - 1], "--csv" ) ) ) return 0;
	if ( !( ( n > 4 && !strcmp( a + n - 4, ".tas" ) ) || strstr( a, ".tas." ) ) ) return 0;
	if ( n > 5 && !strcmp( a + n - 5, ".hops" ) ) return 0;
	return !stat( a, &st ) && S_ISREG( st.st_mode );
}

int planEnvApply( int argc, char **argv, int gravity ) {
	int i, k, bad = 0;
	if ( getenv( "PUFFLING_ENV_ANY" ) && atoi( getenv( "PUFFLING_ENV_ANY" ) ) ) return 0;
	for ( i = 1; i < argc; i++ ) {
		planEnv e;
		if ( !planEnvIsInput( argc, argv, i ) ) continue;
		if ( !planEnvRead( argv[i], &e ) || !e.recorded ) continue;
		if ( e.gravity != gravity ) {
			fprintf( stderr, "puffling: %s was made at gravity %d; pass --gravity %d\n",
				argv[i], e.gravity, e.gravity );
			bad = 1;
		}
		for ( k = 0; planEnvNames[k]; k++ ) {
			const char *now = getenv( planEnvNames[k] );
			if ( e.values[k] && !now ) {
				setenv( planEnvNames[k], e.values[k], 1 );
				fprintf( stderr, "puffling: %s sets %s=%s\n", argv[i], planEnvNames[k], e.values[k] );
			} else if ( e.values[k] && strcmp( now, e.values[k] ) ) {
				fprintf( stderr, "puffling: %s was made with %s=%s, the process has %s\n",
					argv[i], planEnvNames[k], e.values[k], now );
				bad = 1;
			} else if ( !e.values[k] && now ) {
				fprintf( stderr, "puffling: %s was made without %s; unset it (the process has %s)\n",
					argv[i], planEnvNames[k], now );
				bad = 1;
			}
		}
	}
	if ( bad )
		fprintf( stderr, "puffling: the plan's rules differ from the process; PUFFLING_ENV_ANY=1 replays it anyway\n" );
	return bad;
}

void planFree( plan *p ) {
	free( p->rows );
	memset( p, 0, sizeof( *p ) );
}

int planRoundMove( float v ) {
	return ( int ) ( v < 0 ? v - 0.5f : v + 0.5f );
}

void planPushW( plan *p, int ticks, int forward, int right, int up, float yaw, float pitch, int attack, int weapon ) {
	if ( p->count == p->cap ) {
		p->cap = p->cap ? p->cap * 2 : 256;
		p->rows = realloc( p->rows, (unsigned long)(p->cap) * sizeof( *p->rows ) );
		if ( !p->rows ) {
			fprintf( stderr, "puffling: out of memory\n" );
			exit( 1 );
		}
	}
	memset( &p->rows[p->count], 0, sizeof( p->rows[p->count] ) );
	p->rows[p->count].ticks = ticks;
	p->rows[p->count].f0 = ( float )forward;
	p->rows[p->count].r0 = ( float )right;
	p->rows[p->count].u0 = ( float )up;
	p->rows[p->count].yaw0 = yaw;
	p->rows[p->count].pitch0 = pitch;
	p->rows[p->count].a0 = ( float )attack;
	p->rows[p->count].w0 = ( float )weapon;
	p->count++;
}

void planPush( plan *p, int ticks, int forward, int right, int up, float yaw, float pitch, int attack ) {
	planPushW( p, ticks, forward, right, up, yaw, pitch, attack, 0 );
}

void planPushRamp( plan *p, int ticks,
	float f0, float f1, float r0, float r1, float u0, float u1,
	float yaw0, float yaw1, float pitch0, float pitch1 ) {
	planRow *r;
	planPush( p, ticks, ( int )f0, ( int )r0, ( int )u0, yaw0, pitch0, 0 );
	r = &p->rows[p->count - 1];
	r->ramp = 1;
	r->f1 = f1; r->r1 = r1; r->u1 = u1;
	r->yaw1 = yaw1; r->pitch1 = pitch1;
}

void planRowCmd( const planRow *r, int k, simCmd *out ) {
	out->attack = 0;
	out->weapon = 0;
	if ( !r->ramp ) {
		out->forward = ( int )r->f0;
		out->right = ( int )r->r0;
		out->up = ( int )r->u0;
		out->yaw = r->yaw0;
		out->pitch = r->pitch0;
		out->attack = ( int )r->a0;
		out->weapon = ( int )r->w0;
		return;
	}
	{
		float f = r->ticks > 1 ? ( float )k / ( (float)(r->ticks - 1) ) : 0.0f;
		out->forward = planRoundMove( r->f0 + ( r->f1 - r->f0 ) * f );
		out->right = planRoundMove( r->r0 + ( r->r1 - r->r0 ) * f );
		out->up = planRoundMove( r->u0 + ( r->u1 - r->u0 ) * f );
		out->yaw = r->yaw0 + ( r->yaw1 - r->yaw0 ) * f;
		out->pitch = r->pitch0 + ( r->pitch1 - r->pitch0 ) * f;
	}
}

plan planParse( const char *path ) {
	plan p;
	FILE *f;
	char line[512];
	memset( &p, 0, sizeof( p ) );

	f = fopen( path, "r" );
	if ( !f ) {
		fprintf( stderr, "puffling: cannot open plan %s\n", path );
		exit( 1 );
	}
	while ( fgets( line, sizeof( line ), f ) ) {
		char *s = line;
		int ticks;
		float fwd, right, up, yaw, pitch, attack = 0, weapon = 0, sx, sy, sz, syaw;
		while ( *s == ' ' || *s == '\t' ) s++;
		if ( *s == '#' || *s == '\n' || !*s ) continue;
		{
			/* the 7th (attack) and 8th (weapon) columns are optional:
			 * plans written before the rocket launcher keep replaying
			 * unchanged */
			int na = sscanf( s, "input %d %f %f %f %f %f %f %f", &ticks, &fwd, &right, &up, &yaw, &pitch, &attack, &weapon );
			if ( na >= 6 && na <= 8 ) {
				if ( na == 6 ) attack = 0;
				if ( na <= 7 ) weapon = 0;
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wfloat-equal"
				/* attack and weapon come from %f; 0 and 1 are exact tokens. */
				if ( ticks < 1 || ticks > 22500 || fabs( (double)(fwd) ) > 127 || fabs( (double)(right) ) > 127 || fabs( (double)(up) ) > 127
					|| !isfinite( yaw ) || fabs( (double)(yaw) ) > 360000 || !isfinite( pitch ) || fabs( (double)(pitch) ) > 89
					|| ( attack != 0.0f && attack != 1.0f ) || weapon < 0 || weapon > 15 ) {
#pragma clang diagnostic pop
					fprintf( stderr, "puffling: invalid input row: %s", line );
					exit( 1 );
				}
				planPushW( &p, ticks, ( int )fwd, ( int )right, ( int )up, yaw, pitch, ( int )attack, ( int )weapon );
				continue;
			}
		}
		{
			float f0, f1, r0, r1, u0, u1, yaw0, yaw1, pitch0, pitch1;
			int n = sscanf( s, "ramp %d %f %f %f %f %f %f %f %f %f %f",
				&ticks, &f0, &f1, &r0, &r1, &u0, &u1, &yaw0, &yaw1, &pitch0, &pitch1 );
			if ( n == 9 || n == 11 ) {
				if ( n == 9 ) { pitch0 = pitch1 = 0; }
				if ( ticks < 1 || ticks > 22500
					|| fabs( (double)(f0) ) > 127 || fabs( (double)(f1) ) > 127 || fabs( (double)(r0) ) > 127 || fabs( (double)(r1) ) > 127
					|| fabs( (double)(u0) ) > 127 || fabs( (double)(u1) ) > 127
					|| !isfinite( yaw0 ) || fabs( (double)(yaw0) ) > 360000 || !isfinite( yaw1 ) || fabs( (double)(yaw1) ) > 360000
					|| !isfinite( pitch0 ) || fabs( (double)(pitch0) ) > 89 || !isfinite( pitch1 ) || fabs( (double)(pitch1) ) > 89 ) {
					fprintf( stderr, "puffling: invalid ramp row: %s", line );
					exit( 1 );
				}
				planPushRamp( &p, ticks, f0, f1, r0, r1, u0, u1, yaw0, yaw1, pitch0, pitch1 );
				continue;
			}
		}
		/* sim-only: replay experiments from an arbitrary state. The base
		 * row is x y z yaw; optional velocity, haste and the rest of the
		 * imported state follow, so a suffix plan carries its own
		 * jump window, ground flag and timer start. */
		if ( sscanf( s, "spawn %f %f %f %f", &sx, &sy, &sz, &syaw ) == 4 ) {
			float vx = 0, vy = 0, vz = 0;
			int haste = 0, jt = 0, fl = 0, pt = 0, gr = 0, st = 0, ss = 0, sp = 0;
			[[maybe_unused]] int n = sscanf( s, "spawn %*f %*f %*f %*f %f %f %f %d %d %d %d %d %d %d %d",
				&vx, &vy, &vz, &haste, &jt, &fl, &pt, &gr, &st, &ss, &sp );
			VectorSet( p.spawnOrigin, sx, sy, sz );
			VectorSet( p.spawnVelocity, vx, vy, vz );
			p.spawnHaste = haste ? qtrue : qfalse;
			p.spawnYaw = syaw;
			p.spawnJumpTime = jt;
			p.spawnFlags = fl;
			p.spawnPmTime = pt;
			p.spawnGround = gr;
			p.spawnStarted = st;
			p.spawnStartStep = ss;
			p.spawnSteps = sp;
			p.hasSpawnOverride = qtrue;
			continue;
		}
		fprintf( stderr, "puffling: unknown plan row: %s", line );
		exit( 1 );
	}
	fclose( f );
	return p;
}

/* The tools write to build/plans/, which does not exist in a fresh
 * checkout. Create each parent so a bare `puffling lattice` works. */
static void planMakeParents( const char *path ) {
	char dir[512];
	char *p, *slash;
	size_t len = strlen( path );
	if ( len >= sizeof( dir ) ) return;
	memcpy( dir, path, len + 1 );
	for ( p = dir + 1; *p; p++ ) {
		if ( *p != '/' ) continue;
		*p = 0;
		( void ) mkdir( dir, 0777 );
		*p = '/';
	}
	slash = strrchr( dir, '/' );
	if ( !slash ) return;
	*slash = 0;
	( void ) mkdir( dir, 0777 );
}

static void planWritePrecision( const plan *p, const char *path, int exact ) {
	FILE *f;
	int i;
	planMakeParents( path );
	f = fopen( path, "w" );
	if ( !f ) {
		fprintf( stderr, "puffling: cannot write plan %s\n", path );
		exit( 1 );
	}
	{
		planEnv e;
		int k;
		planEnvCurrent( &e );
		fprintf( f, "# puffling env v1\n" );
		for ( k = 0; planEnvNames[k]; k++ )
			if ( e.values[k] ) fprintf( f, "# env %s=%s\n", planEnvNames[k], e.values[k] );
		if ( e.gravity != 800 ) fprintf( f, "# gravity %d\n", e.gravity );
	}
	if ( p->hasSpawnOverride ) {
		/* the state the plan was searched from. The engine ignores this
		 * row (gate.c strips it and uses placeplayer); the simulator
		 * starts here so a suffix replays move for move. */
		fprintf( f, exact ? "spawn %.9g %.9g %.9g %.9g %.9g %.9g %.9g %d %d %d %d %d %d %d %d\n"
			: "spawn %.3f %.3f %.3f %.4f %.3f %.3f %.3f %d %d %d %d %d %d %d %d\n",
			(double)(p->spawnOrigin[0]), (double)(p->spawnOrigin[1]), (double)(p->spawnOrigin[2]), (double)(p->spawnYaw),
			(double)(p->spawnVelocity[0]), (double)(p->spawnVelocity[1]), (double)(p->spawnVelocity[2]),
			p->spawnHaste ? 1 : 0, p->spawnJumpTime, p->spawnFlags, p->spawnPmTime,
			p->spawnGround, p->spawnStarted, p->spawnStartStep, p->spawnSteps );
	}
	for ( i = 0; i < p->count; i++ ) {
		const planRow *r = &p->rows[i];
		if ( r->ramp ) {
			fprintf( f, exact ? "ramp %d %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g\n"
				: "ramp %d %.3f %.3f %.3f %.3f %.3f %.3f %.4f %.4f %.4f %.4f\n",
				r->ticks, (double)(r->f0), (double)(r->f1), (double)(r->r0), (double)(r->r1), (double)(r->u0), (double)(r->u1), (double)(r->yaw0), (double)(r->yaw1), (double)(r->pitch0), (double)(r->pitch1) );
		} else {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wfloat-equal"
			/* An unset channel is exactly zero; the plan format omits it. */
			if ( r->w0 != 0.0f )
				fprintf( f, exact ? "input %d %d %d %d %.9g %.9g %d %d\n" : "input %d %d %d %d %.4f %.4f %d %d\n",
					r->ticks, ( int )r->f0, ( int )r->r0, ( int )r->u0, (double)(r->yaw0), (double)(r->pitch0), ( int )r->a0, ( int )r->w0 );
			else if ( r->a0 != 0.0f )
				fprintf( f, exact ? "input %d %d %d %d %.9g %.9g %d\n" : "input %d %d %d %d %.4f %.4f %d\n",
					r->ticks, ( int )r->f0, ( int )r->r0, ( int )r->u0, (double)(r->yaw0), (double)(r->pitch0), ( int )r->a0 );
			else
				fprintf( f, exact ? "input %d %d %d %d %.9g %.9g\n" : "input %d %d %d %d %.4f %.4f\n",
					r->ticks, ( int )r->f0, ( int )r->r0, ( int )r->u0, (double)(r->yaw0), (double)(r->pitch0) );
#pragma clang diagnostic pop
		}
	}
	fclose( f );
}

void planWrite( const plan *p, const char *path ) {
	planWritePrecision( p, path, 0 );
}

void planWriteExact( const plan *p, const char *path ) {
	planWritePrecision( p, path, 1 );
}
