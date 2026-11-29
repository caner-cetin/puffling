/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "archive.h"
#include "verify.h"
#include "sha256.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

static void archiveMapName( const simWorld *w, char *buf, int size ) {
	const char *base = strrchr( w->name, '/' );
	size_t n;
	base = base ? base + 1 : w->name;
	n = strlen( base );
	if ( n > 4 && !strcmp( base + n - 4, ".bsp" ) ) n -= 4;
	if ( ( int )n >= size ) n = ( size_t )size - 1;
	memcpy( buf, base, n );
	buf[n] = 0;
}

void archiveDefaultPath( const simWorld *w, char *buf, int size ) {
	char map[128];
	archiveMapName( w, map, sizeof( map ) );
	snprintf( buf, ( size_t )size, "build/plans/%s/archive.tsv", map );
}

static void archiveMkdirs( const char *path ) {
	char dir[512];
	char *p;
	snprintf( dir, sizeof( dir ), "%s", path );
	for ( p = dir + 1; *p; p++ ) {
		if ( *p != '/' ) continue;
		*p = 0;
		( void ) mkdir( dir, 0777 );
		*p = '/';
	}
}

static void archivePush( archive *a, const archiveEntry *e ) {
	if ( a->count == a->cap ) {
		a->cap = a->cap ? a->cap * 2 : 1024;
		a->e = realloc( a->e, ( size_t )a->cap * sizeof( *a->e ) );
		if ( !a->e ) {
			fprintf( stderr, "archive: out of memory\n" );
			exit( 1 );
		}
	}
	a->e[a->count++] = *e;
}

static int archiveParseLine( const char *line, archiveEntry *e ) {
	int grounded;
	memset( e, 0, sizeof( *e ) );
	if ( line[0] == '#' || line[0] == '\n' ) return 0;
	if ( sscanf( line, "%255s %d %d %d %d %d %f %f %f %f %f %f %d %d %255s",
		e->plan, &e->cmd, &e->steps, &e->elapsed, &e->remain, &e->run,
		&e->pos[0], &e->pos[1], &e->pos[2], &e->vel[0], &e->vel[1], &e->vel[2],
		&grounded, &e->checksum, e->env ) != 15 ) return 0;
	e->grounded = grounded;
	return 1;
}

static void archiveWriteLine( FILE *f, const archiveEntry *e ) {
	fprintf( f, "%s\t%d\t%d\t%d\t%d\t%d\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%d\t%d\t%s\n",
		e->plan, e->cmd, e->steps, e->elapsed, e->remain, e->run,
		(double)(e->pos[0]), (double)(e->pos[1]), (double)(e->pos[2]),
		(double)(e->vel[0]), (double)(e->vel[1]), (double)(e->vel[2]),
		e->grounded, e->checksum, e->env );
}

/* a copy named by run and content, so an entry always replays the plan it
 * was recorded from */
static int archiveStorePlan( const char *planPath, const char *archivePath, int run,
	char *stored, int size ) {
	FILE *in = fopen( planPath, "rb" ), *out;
	char hex[65], dir[512], *slash;
	unsigned char *buf;
	long len;
	if ( !in ) return 0;
	fseek( in, 0, SEEK_END );
	len = ftell( in );
	fseek( in, 0, SEEK_SET );
	buf = malloc( ( size_t )len + 1 );
	if ( !buf || fread( buf, 1, ( size_t )len, in ) != ( size_t )len ) {
		fclose( in );
		free( buf );
		return 0;
	}
	fclose( in );
	sha256Buffer( buf, ( size_t )len, hex );
	snprintf( dir, sizeof( dir ), "%s", archivePath );
	slash = strrchr( dir, '/' );
	if ( slash ) *slash = 0;
	else snprintf( dir, sizeof( dir ), "." );
	snprintf( stored, ( size_t )size, "%s/archive/%d-%.12s.tas", dir, run, hex );
	archiveMkdirs( stored );
	out = fopen( stored, "wb" );
	if ( !out ) {
		free( buf );
		return 0;
	}
	fwrite( buf, 1, ( size_t )len, out );
	fclose( out );
	free( buf );
	return 1;
}

int archiveAdd( const simWorld *w, const char *planPath, const char *archivePath, int every ) {
	plan pl = planParse( planPath );
	simPlayer p;
	archive fresh, old;
	planEnv env;
	char sig[256], stored[512];
	int i, t, cmd = 0, run, kept = 0;
	FILE *f;
	char line[1024];

	memset( &fresh, 0, sizeof( fresh ) );
	memset( &old, 0, sizeof( old ) );
	if ( every < 1 ) every = 1;
	planEnvCurrent( &env );
	planEnvSignature( &env, sig, sizeof( sig ) );
	simPlanInitPlayer( w, &pl, &p );
	for ( i = 0; i < pl.count && !p.finished && !p.dead; i++ ) {
		for ( t = 0; t < pl.rows[i].ticks && !p.finished && !p.dead; t++ ) {
			simCmd c;
			planRowCmd( &pl.rows[i], t, &c );
			simStep( w, &p, &c );
			cmd++;
			if ( !p.started || p.finished || p.dead || cmd % every ) continue;
			{
				archiveEntry e;
				memset( &e, 0, sizeof( e ) );
				e.cmd = cmd;
				e.steps = p.steps;
				e.elapsed = ( p.steps - p.startStep ) * simStepMs;
				VectorCopy( p.ps.origin, e.pos );
				VectorCopy( p.ps.velocity, e.vel );
				e.grounded = simGrounded( &p.ps ) ? 1 : 0;
				e.checksum = w->checksum;
				snprintf( e.env, sizeof( e.env ), "%s", sig );
				archivePush( &fresh, &e );
			}
		}
	}
	planFree( &pl );
	if ( !p.started || !p.finished ) {
		fprintf( stderr, "archive: %s does not finish in the simulator\n", planPath );
		free( fresh.e );
		return -1;
	}
	run = simRunTimeMs( &p );
	if ( !archiveStorePlan( planPath, archivePath, run, stored, sizeof( stored ) ) ) {
		fprintf( stderr, "archive: cannot store a copy of %s\n", planPath );
		free( fresh.e );
		return -1;
	}
	for ( i = 0; i < fresh.count; i++ ) {
		snprintf( fresh.e[i].plan, sizeof( fresh.e[i].plan ), "%s", stored );
		fresh.e[i].run = run;
		fresh.e[i].remain = run - fresh.e[i].elapsed;
	}
	/* keep every other plan's rows; re-adding a plan replaces its own */
	f = fopen( archivePath, "r" );
	if ( f ) {
		while ( fgets( line, sizeof( line ), f ) ) {
			archiveEntry e;
			if ( !archiveParseLine( line, &e ) ) continue;
			if ( !strcmp( e.plan, stored ) ) continue;
			archivePush( &old, &e );
		}
		fclose( f );
	}
	archiveMkdirs( archivePath );
	f = fopen( archivePath, "w" );
	if ( !f ) {
		fprintf( stderr, "archive: cannot write %s\n", archivePath );
		free( fresh.e );
		free( old.e );
		return -1;
	}
	fprintf( f, "# puffling archive v1: plan cmd steps elapsed remain run x y z vx vy vz grounded checksum env\n" );
	for ( i = 0; i < old.count; i++ ) archiveWriteLine( f, &old.e[i] );
	for ( i = 0; i < fresh.count; i++ ) archiveWriteLine( f, &fresh.e[i] );
	fclose( f );
	kept = fresh.count;
	printf( "archive: %d states from %s (%d ms) as %s, %d rows from other plans\n",
		kept, planPath, run, stored, old.count );
	free( fresh.e );
	free( old.e );
	return kept;
}

int archiveLoad( const simWorld *w, const char *archivePath, archive *a ) {
	FILE *f = fopen( archivePath, "r" );
	char line[1024], sig[256];
	planEnv env;
	int otherRules = 0, otherMap = 0;
	memset( a, 0, sizeof( *a ) );
	if ( !f ) return -1;
	planEnvCurrent( &env );
	planEnvSignature( &env, sig, sizeof( sig ) );
	while ( fgets( line, sizeof( line ), f ) ) {
		archiveEntry e;
		if ( !archiveParseLine( line, &e ) ) continue;
		if ( e.checksum != w->checksum ) { otherMap++; continue; }
		if ( strcmp( e.env, sig ) ) { otherRules++; continue; }
		archivePush( a, &e );
	}
	fclose( f );
	if ( otherRules || otherMap )
		printf( "archive: skipped %d rows recorded under other rules, %d from another BSP\n",
			otherRules, otherMap );
	a->tried = malloc( ( size_t )( a->count > 0 ? a->count : 1 ) * sizeof( *a->tried ) );
	for ( int i = 0; i < a->count; i++ ) a->tried[i] = INT64_MAX;
	return a->count;
}

void archiveFree( archive *a ) {
	int i;
	for ( i = 0; i < a->planCount; i++ ) free( a->plans[i].cmds );
	free( a->plans );
	free( a->e );
	free( a->head );
	free( a->next );
	free( a->tried );
	memset( a, 0, sizeof( *a ) );
}

static int archiveCell( float v, float cell ) {
	float f = floorf( v / cell );
	return ( int )f;
}

static unsigned archiveBucket( const archive *a, int cx, int cy ) {
	unsigned h = ( unsigned )cx * 73856093u ^ ( unsigned )cy * 19349663u;
	return h % ( unsigned )a->buckets;
}

void archiveIndex( archive *a, float cell ) {
	int i;
	a->cell = cell > 1.0f ? cell : 32.0f;
	a->buckets = a->count * 2 + 1;
	a->head = malloc( ( size_t )a->buckets * sizeof( *a->head ) );
	a->next = malloc( ( size_t )( a->count > 0 ? a->count : 1 ) * sizeof( *a->next ) );
	for ( i = 0; i < a->buckets; i++ ) a->head[i] = -1;
	for ( i = 0; i < a->count; i++ ) {
		int cx = archiveCell( a->e[i].pos[0], a->cell );
		int cy = archiveCell( a->e[i].pos[1], a->cell );
		unsigned b = archiveBucket( a, cx, cy );
		a->next[i] = a->head[b];
		a->head[b] = i;
	}
}

void archiveNear( archive *a, const simPlayer *p, float posTol, float velTol,
	archiveVisit visit, void *ctx ) {
	int cx0, cy0, dx, dy, grounded = simGrounded( &p->ps ) ? 1 : 0;
	if ( !a->count || !a->head ) return;
	cx0 = archiveCell( p->ps.origin[0], a->cell );
	cy0 = archiveCell( p->ps.origin[1], a->cell );
	for ( dx = -1; dx <= 1; dx++ )
		for ( dy = -1; dy <= 1; dy++ ) {
			int i;
			for ( i = a->head[archiveBucket( a, cx0 + dx, cy0 + dy )]; i >= 0; i = a->next[i] ) {
				const archiveEntry *e = &a->e[i];
				float ex = e->pos[0] - p->ps.origin[0], ey = e->pos[1] - p->ps.origin[1];
				float ez = e->pos[2] - p->ps.origin[2];
				float vx = e->vel[0] - p->ps.velocity[0], vy = e->vel[1] - p->ps.velocity[1];
				float vz = e->vel[2] - p->ps.velocity[2];
				/* buckets are shared by hash: check the cell too */
				if ( archiveCell( e->pos[0], a->cell ) != cx0 + dx
					|| archiveCell( e->pos[1], a->cell ) != cy0 + dy ) continue;
				if ( e->grounded != grounded ) continue;
				if ( ex * ex + ey * ey > posTol * posTol || fabsf( ez ) > posTol ) continue;
				if ( vx * vx + vy * vy > velTol * velTol || fabsf( vz ) > velTol ) continue;
				if ( visit( a, i, ctx ) ) return;
			}
		}
}

int archiveLoadSuffix( const char *planPath, int cmd, simCmd **cmds ) {
	plan pl = planParse( planPath );
	int i, t, n = 0, total = 0;
	for ( i = 0; i < pl.count; i++ ) total += pl.rows[i].ticks;
	*cmds = malloc( ( size_t )( total > cmd ? total - cmd : 1 ) * sizeof( **cmds ) );
	for ( i = 0, t = 0; i < pl.count; i++ ) {
		int k;
		for ( k = 0; k < pl.rows[i].ticks; k++, t++ ) {
			if ( t < cmd ) continue;
			planRowCmd( &pl.rows[i], k, &( *cmds )[n++] );
		}
	}
	planFree( &pl );
	return n;
}

int archiveSuffix( archive *a, int index, const simCmd **cmds ) {
	const archiveEntry *e = &a->e[index];
	int i;
	for ( i = 0; i < a->planCount; i++ )
		if ( !strcmp( a->plans[i].path, e->plan ) ) break;
	if ( i == a->planCount ) {
		a->plans = realloc( a->plans, ( size_t )( a->planCount + 1 ) * sizeof( *a->plans ) );
		snprintf( a->plans[i].path, sizeof( a->plans[i].path ), "%s", e->plan );
		a->plans[i].count = archiveLoadSuffix( e->plan, 0, &a->plans[i].cmds );
		a->planCount++;
	}
	if ( e->cmd >= a->plans[i].count ) {
		*cmds = NULL;
		return 0;
	}
	*cmds = a->plans[i].cmds + e->cmd;
	return a->plans[i].count - e->cmd;
}

/* the list: fastest runs first, then the faster state */
static int archiveListOrder( const void *x, const void *y ) {
	const archiveEntry *a = x, *b = y;
	float sa = a->vel[0] * a->vel[0] + a->vel[1] * a->vel[1];
	float sb = b->vel[0] * b->vel[0] + b->vel[1] * b->vel[1];
	int c;
	if ( a->run != b->run ) return a->run < b->run ? -1 : 1;
	if ( ( c = strcmp( a->plan, b->plan ) ) != 0 ) return c;
	if ( sa > sb ) return -1;
	if ( sa < sb ) return 1;
	return a->cmd < b->cmd ? -1 : a->cmd > b->cmd;
}

int archiveMain( const simWorld *w, int argc, char **argv ) {
	char path[512];
	const char *archivePath = NULL, *op = argc > 3 ? argv[3] : "";
	int i, every = 2, top = 20, nPlans = 0;
	const char *plans[64];
	float nx = 0, ny = 0, nr = -1, minSpeed = 0;
	archiveDefaultPath( w, path, sizeof( path ) );
	for ( i = 4; i < argc; i++ ) {
		if ( !strcmp( argv[i], "--archive" ) && i + 1 < argc ) archivePath = argv[++i];
		else if ( !strcmp( argv[i], "--every" ) && i + 1 < argc ) every = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--top" ) && i + 1 < argc ) top = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--min-speed" ) && i + 1 < argc ) minSpeed = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--near" ) && i + 3 < argc ) {
			nx = (float)(atof( argv[++i] ));
			ny = (float)(atof( argv[++i] ));
			nr = (float)(atof( argv[++i] ));
		}
		else if ( argv[i][0] != '-' && !strcmp( op, "add" ) && nPlans < 64 ) plans[nPlans++] = argv[i];
		else {
			fprintf( stderr, "archive: unknown option %s\n", argv[i] );
			return 2;
		}
	}
	if ( !archivePath ) archivePath = path;
	if ( !strcmp( op, "add" ) ) {
		int failed = 0;
		if ( !nPlans ) {
			fprintf( stderr, "archive add needs plan files\n" );
			return 2;
		}
		for ( i = 0; i < nPlans; i++ )
			if ( archiveAdd( w, plans[i], archivePath, every ) < 0 ) failed++;
		return failed ? 1 : 0;
	}
	if ( !strcmp( op, "list" ) ) {
		archive a;
		int shown = 0, planCount = 0;
		char lastPlan[256] = "";
		if ( archiveLoad( w, archivePath, &a ) < 0 ) {
			fprintf( stderr, "archive: cannot read %s\n", archivePath );
			return 1;
		}
		qsort( a.e, ( size_t )a.count, sizeof( *a.e ), archiveListOrder );
		for ( i = 0; i < a.count; i++ )
			if ( strcmp( a.e[i].plan, lastPlan ) ) {
				snprintf( lastPlan, sizeof( lastPlan ), "%s", a.e[i].plan );
				planCount++;
			}
		printf( "archive: %d states from %d plans in %s\n", a.count, planCount, archivePath );
		printf( "%-44s %6s %7s %7s %7s %6s  %s\n", "plan", "steps", "elapsed", "remain", "run", "speed", "position" );
		lastPlan[0] = 0;
		for ( i = 0; i < a.count && shown < top; i++ ) {
			const archiveEntry *e = &a.e[i];
			float sp = sqrtf( e->vel[0] * e->vel[0] + e->vel[1] * e->vel[1] );
			float dx = e->pos[0] - nx, dy = e->pos[1] - ny;
			if ( sp < minSpeed ) continue;
			if ( nr >= 0.0f && dx * dx + dy * dy > nr * nr ) continue;
			/* without --near, one line per plan: its fastest state */
			if ( nr < 0.0f && !strcmp( e->plan, lastPlan ) ) continue;
			snprintf( lastPlan, sizeof( lastPlan ), "%s", e->plan );
			printf( "%-44s %6d %7d %7d %7d %6.0f  %.0f %.0f %.0f%s\n", e->plan, e->steps, e->elapsed,
				e->remain, e->run, (double)(sp), (double)(e->pos[0]), (double)(e->pos[1]), (double)(e->pos[2]),
				e->grounded ? " ground" : "" );
			shown++;
		}
		archiveFree( &a );
		return 0;
	}
	fprintf( stderr,
		"usage: puffling archive <bsp> add <plan.tas>... [--archive F] [--every N]\n"
		"       puffling archive <bsp> list [--archive F] [--near x y r] [--min-speed V] [--top N]\n" );
	return 2;
}
