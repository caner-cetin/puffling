/* SPDX-License-Identifier: GPL-2.0-or-later */
/* puffling gate: the private 8 ms TAS run.
 *
 *   puffling gate --course <id> [--plan <plan.tas>] [--client <engine>]
 *              [--engine <binary>] [--out result.json] [--work DIR]
 *              [--quick] [--sim-only] [--engine-only] [--keep]
 *
 * Rolls the plan in the simulator, runs it on the native client's private
 * loopback listen server (the only server cl_tas accepts), parses the
 * engine's own timer print, compares the per-command trace, and writes one
 * result.json. No account, database, HTTP server or arena process is
 * involved; a thin adapter may post result.json later.
 *
 * The engine run is one process, not a dedicated server plus a client: the
 * TAS client hosts the listen server and runs the plan, and the dedicated
 * binary has no client-side script. --engine is recorded for provenance;
 * --client is the binary that runs the course. */
#include "gate.h"
#include "courses.h"
#include "verify.h"
#include "sha256.h"
#include "sim.h"
#include "plan.h"
#include "../third-party/cjson/cJSON.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#ifndef PATH_MAX
#define PATH_MAX 4096
#endif

#define GATE_RULES "df19125-cpm-8ms-v1"
/* The 25.904 cpm_1 demo's own server: g_gravity 750 after df_promode
 * (QVM fn@6894 sets 800), g_speed 320 and the map's four haste pickups. */
#define GATE_CPM_750_RULES "df19125-cpm-8ms-g750-v1"
#define GATE_SCHEMA 1
#define GATE_TIMEOUT 210

static const char *gateRules( int gravity ) {
	return gravity == 750 ? GATE_CPM_750_RULES : GATE_RULES;
}

typedef struct {
	const char *course;
	const char *plan;
	const char *client;
	const char *engine;
	const char *out;
	const char *work;
	const char *movement;
	const char *courses;
	const char *map;
	const char *mapName;
	float tolerance;
	int place;
	int quick;
	int simOnly;
	int engineOnly;
	int keep;
	int gravity;
	int timeoutSec;
} gateArgs;

typedef struct {
	int exitCode;
	int timedOut;
	int interrupted;
	long wallMs;
} engineRun;

typedef struct {
	const tasCourse *course;
	const char *rules;
	char planPath[PATH_MAX];
	char planSha[65];
	int planMoves;
	int checksum;
	int haveSim, simFinished, simDead, simMs;
	int contacts[SIM_CONTACT_CLASSES];
	int haveEngine, engineMs, engineExit, engineTimedOut;
	int haveTelemetry, jumps;
	double maxSpeed;
	int haveCompare;
	simCompareResult compare;
	char demo[PATH_MAX];
	long demoPackets;
	long demoBytes;
	char demoSha[65];
	char work[PATH_MAX];
	char log[PATH_MAX];
	char csv[PATH_MAX];
	char client[PATH_MAX];
	char engineBin[PATH_MAX];
	const char *verdict;
	long durationMs;
} gateResult;

static volatile sig_atomic_t gInterrupted;
static pid_t gChild = -1;
static int gCtlListen = -1;
static int gCtlConn = -1;
static char gCtlDir[PATH_MAX];
static char gCtlPath[PATH_MAX];

static void onSignal( [[maybe_unused]] int sig ) {
	gInterrupted = 1;
}

static void killGroup( pid_t pid, int sig ) {
	if ( pid <= 0 ) return;
	if ( kill( -pid, sig ) != 0 ) kill( pid, sig );
}

static void cleanupAll( void ) {
	if ( gCtlConn >= 0 ) close( gCtlConn );
	if ( gCtlListen >= 0 ) close( gCtlListen );
	if ( gCtlPath[0] ) unlink( gCtlPath );
	if ( gCtlDir[0] ) rmdir( gCtlDir );
	if ( gChild > 0 ) killGroup( gChild, SIGTERM );
	gCtlConn = gCtlListen = -1;
	gCtlPath[0] = gCtlDir[0] = 0;
	gChild = -1;
}

/* cold: every use terminates the gate; the hot paths only check their
 * success returns. Marking it keeps the varargs formatting out of hot
 * text and tells the inliner never to import it. */
__attribute__(( cold ))
static void gateFail( int code, const char *fmt, ... )
	__attribute__(( format( printf, 2, 3 ) ));
static void gateFail( int code, const char *fmt, ... ) {
	va_list ap;
	fprintf( stderr, "puffling gate: " );
	va_start( ap, fmt );
	vfprintf( stderr, fmt, ap );
	va_end( ap );
	fprintf( stderr, "\n" );
	exit( code );
}

static long long nowMs( void ) {
	struct timespec ts;
#ifdef CLOCK_MONOTONIC
	if ( clock_gettime( CLOCK_MONOTONIC, &ts ) == 0 )
		return ( long long ) ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
#endif
	{
		struct timeval tv;
		gettimeofday( &tv, NULL );
		return ( long long ) tv.tv_sec * 1000 + tv.tv_usec / 1000;
	}
}

/* cold: the --help text is printed once on request, never on the gate's
 * run path. */
__attribute__(( cold ))
static void usage( FILE *out ) {
	fprintf( out,
		"usage: puffling gate --course <id> [options]\n"
		"  --course <id>       course id from data/courses.json (tatmt-s1, tatmt-s3, tatmt-s5)\n"
		"  --plan <file>       plan.tas to gate (required; the course list has none)\n"
		"  --client <binary>   TAS client that runs the loopback listen server\n"
		"                      (default: $TAS_ENGINE or build/odfe/...)\n"
		"  --engine <binary>   dedicated server, recorded in result.json (not launched)\n"
		"  --out <file>        result.json (default: <work>/result.json)\n"
		"  --work <dir>        run directory (default: a fresh $TMPDIR directory)\n"
		"  --movement-data <d> prepared DeFRaG data (default: <repo>/gamedata/movement)\n"
		"  --courses <file>    course list (default: data/courses.json)\n"
		"  --gravity N        ps.gravity for the spawn and the cfg (default: 800;\n"
		"                     750 reproduces the 25.904 demo server)\n"
		"  --map <bsp>         use a loose BSP instead of a courses.json entry\n"
		"  --map-name <id>     map name for --map (default: the BSP's basename)\n"
		"  --place             start from the plan's spawn row with placeplayer\n"
		"  --tolerance <u>     per-component compare tolerance (default 0.01)\n"
		"  --quick             validate the trace, no finish\n"
		"  --sim-only          simulator only; no client, game data or engine run\n"
		"  --engine-only       engine run only; no sim rollout or compare\n"
		"  --keep              keep a reused --work directory's previous files\n"
		"  --timeout <sec>     engine run limit (default 210)\n"
		"  --help              this text\n" );
}

static int mkdirP( const char *path, mode_t mode ) {
	char tmp[PATH_MAX];
	size_t len, i;
	if ( !path || !*path || strlen( path ) >= sizeof( tmp ) ) return -1;
	len = strlen( path );
	memcpy( tmp, path, len + 1 );
	for ( i = 1; i < len; i++ ) {
		if ( tmp[i] != '/' ) continue;
		tmp[i] = 0;
		if ( mkdir( tmp, mode ) != 0 && errno != EEXIST ) return -1;
		tmp[i] = '/';
	}
	if ( mkdir( tmp, mode ) != 0 && errno != EEXIST ) return -1;
	return 0;
}

static int isDir( const char *path ) {
	struct stat st;
	return stat( path, &st ) == 0 && S_ISDIR( st.st_mode );
}

static int isExecutable( const char *path ) {
	struct stat st;
	return stat( path, &st ) == 0 && S_ISREG( st.st_mode ) && access( path, X_OK ) == 0;
}

static int isRegular( const char *path ) {
	struct stat st;
	return stat( path, &st ) == 0 && S_ISREG( st.st_mode );
}

static void baseName( const char *path, char *out, size_t outSize ) {
	const char *slash = strrchr( path, '/' );
	const char *name = slash ? slash + 1 : path;
	snprintf( out, outSize, "%s", name );
}

static void dirName( const char *path, char *out, size_t outSize ) {
	char tmp[PATH_MAX];
	char *slash;
	snprintf( tmp, sizeof( tmp ), "%s", path );
	slash = strrchr( tmp, '/' );
	if ( slash && slash != tmp ) *slash = 0;
	else snprintf( tmp, sizeof( tmp ), "." );
	snprintf( out, outSize, "%s", tmp );
}

/* Join without a duplicate slash: Quake's command tokenizer treats //
 * as a comment, so a path built from a directory that ends in / would be
 * cut in half on the +set command line. */
static void joinPath( char *out, size_t outSize, const char *a, const char *b ) {
	size_t n = strlen( a );
	while ( n > 1 && a[n - 1] == '/' ) n--;
	if ( b[0] == '/' ) snprintf( out, outSize, "%.*s%s", ( int ) n, a, b );
	else snprintf( out, outSize, "%.*s/%s", ( int ) n, a, b );
}

static char *readAll( const char *path, size_t *lenOut ) {
	FILE *f = fopen( path, "rb" );
	long size;
	char *text;
	if ( !f ) return NULL;
	if ( fseek( f, 0, SEEK_END ) != 0 || ( size = ftell( f ) ) < 0 || fseek( f, 0, SEEK_SET ) != 0 ) {
		fclose( f );
		return NULL;
	}
	text = malloc( ( size_t ) size + 1 );
	if ( !text ) {
		fclose( f );
		return NULL;
	}
	if ( size > 0 && fread( text, 1, ( size_t ) size, f ) != ( size_t ) size ) {
		free( text );
		fclose( f );
		return NULL;
	}
	text[size] = 0;
	fclose( f );
	if ( lenOut ) *lenOut = ( size_t ) size;
	return text;
}

static int copyFile( const char *from, const char *to ) {
	FILE *in = fopen( from, "rb" );
	FILE *out;
	char buf[65536];
	size_t got;
	int ok = 1;
	if ( !in ) return 0;
	out = fopen( to, "wb" );
	if ( !out ) {
		fclose( in );
		return 0;
	}
	while ( ( got = fread( buf, 1, sizeof( buf ), in ) ) > 0 )
		if ( fwrite( buf, 1, got, out ) != got ) { ok = 0; break; }
	if ( ferror( in ) ) ok = 0;
	fclose( in );
	if ( fclose( out ) != 0 ) ok = 0;
	return ok;
}

/* The cl_tas parser does not know the sim-only spawn row. A placement run
 * copies the plan without it; placeplayer supplies the same state. */
static int copyPlanWithoutSpawn( const char *from, const char *to ) {
	FILE *in = fopen( from, "r" );
	FILE *out;
	char line[1024];
	int ok = 1;
	if ( !in ) return 0;
	out = fopen( to, "w" );
	if ( !out ) {
		fclose( in );
		return 0;
	}
	while ( fgets( line, sizeof( line ), in ) ) {
		const char *p = line;
		while ( *p == ' ' || *p == '\t' ) p++;
		if ( !strncmp( p, "spawn ", 6 ) ) continue;
		if ( fputs( line, out ) == EOF ) { ok = 0; break; }
	}
	if ( ferror( in ) ) ok = 0;
	fclose( in );
	if ( fclose( out ) != 0 ) ok = 0;
	return ok;
}

static int isTasDemo( const char *name ) {
	const char *p;
	if ( strncmp( name, "tas.dm_", 7 ) != 0 ) return 0;
	for ( p = name + 7; *p; p++ )
		if ( !isdigit( ( unsigned char ) *p ) ) return 0;
	return p != name + 7;
}

static void clearArtifacts( const char *work ) {
	char path[PATH_MAX];
	DIR *d;
	struct dirent *e;
	static const char *const files[] = {
		"native.log", "result.json", "defrag/route.tas", "defrag/tas.cfg",
		"defrag/render.cfg",
		"defrag/tas-inputs.csv", "defrag/qconsole.log", "defrag/games.log"
	};
	size_t i;

	for ( i = 0; i < sizeof( files ) / sizeof( files[0] ); i++ ) {
		snprintf( path, sizeof( path ), "%s/%s", work, files[i] );
		unlink( path );
	}
	snprintf( path, sizeof( path ), "%s/defrag/demos", work );
	d = opendir( path );
	if ( !d ) return;
	while ( ( e = readdir( d ) ) ) {
		if ( isTasDemo( e->d_name ) ) {
			char file[PATH_MAX];
			snprintf( file, sizeof( file ), "%s/%s", path, e->d_name );
			unlink( file );
		}
	}
	closedir( d );
}

static int fileNewerThan( const char *path, time_t after ) {
	struct stat st;
	return stat( path, &st ) == 0 && S_ISREG( st.st_mode ) && st.st_mtime >= after - 1;
}

static int findDemo( const char *demosDir, time_t after, char *out, size_t outSize ) {
	DIR *d = opendir( demosDir );
	struct dirent *e;
	time_t best = 0;
	char bestPath[PATH_MAX] = "";
	if ( !d ) return 0;
	while ( ( e = readdir( d ) ) ) {
		char path[PATH_MAX];
		struct stat st;
		if ( !isTasDemo( e->d_name ) ) continue;
		snprintf( path, sizeof( path ), "%s/%s", demosDir, e->d_name );
		if ( stat( path, &st ) != 0 || !S_ISREG( st.st_mode ) ) continue;
		if ( st.st_mtime < after - 1 ) continue;
		if ( st.st_mtime >= best ) {
			best = st.st_mtime;
			snprintf( bestPath, sizeof( bestPath ), "%s", path );
		}
	}
	closedir( d );
	if ( !bestPath[0] || strlen( bestPath ) >= outSize ) return 0;
	snprintf( out, outSize, "%s", bestPath );
	return 1;
}

static int32_t readLE32( const unsigned char *p ) {
	uint32_t v = ( uint32_t ) p[0] | ( ( uint32_t ) p[1] << 8 )
		| ( ( uint32_t ) p[2] << 16 ) | ( ( uint32_t ) p[3] << 24 );
	return ( int32_t ) v;
}

/* The same framing check the arena's demoPackets makes: a well-formed Q3
 * demo ends on the -1/-1 stoprecord trailer with more than one packet. */
static int countDemoPackets( const unsigned char *buf, size_t len, long *packets ) {
	size_t off = 0;
	long count = 0;
	while ( off + 8 <= len ) {
		int32_t seq = readLE32( buf + off ), size = readLE32( buf + off + 4 );
		off += 8;
		if ( seq == -1 && size == -1 && off == len && count > 1 ) {
			*packets = count;
			return 1;
		}
		if ( seq < 0 || size < 1 || size > 49152 || off + ( size_t ) size > len ) return 0;
		count++;
		off += ( size_t ) size;
	}
	return 0;
}

/* One colored time token: ^<digit><digits>[:.]<digits>...^7. */
static int parseColoredTime( const char *p, int *msOut ) {
	const char *end;
	char buf[64];
	size_t n = 0;
	int parts[3], count = 0;
	long value;

	if ( !p || *p != '^' || !isdigit( ( unsigned char ) p[1] ) ) return 0;
	p += 2;
	end = strstr( p, "^7" );
	if ( !end ) return 0;
	while ( p < end && n < sizeof( buf ) - 1 ) {
		if ( *p == '^' ) {
			p++;
			if ( *p == 'a' ) p++;
			while ( p < end && isdigit( ( unsigned char ) *p ) ) p++;
			continue;
		}
		buf[n++] = *p++;
	}
	buf[n] = 0;
	p = buf;
	while ( *p && count < 3 ) {
		char *after;
		long v;
		if ( !isdigit( ( unsigned char ) *p ) ) return 0;
		v = strtol( p, &after, 10 );
		if ( after == p ) return 0;
		parts[count++] = ( int ) v;
		p = after;
		if ( *p == ':' || *p == '.' ) p++;
		else break;
	}
	if ( count == 0 || *p ) return 0;
	if ( count == 1 ) value = parts[0];
	else if ( count == 2 ) value = ( long ) parts[0] * 1000 + parts[1];
	else value = ( ( long ) parts[0] * 60 + parts[1] ) * 1000 + parts[2];
	if ( value <= 0 || value > 180000 ) return 0;
	*msOut = ( int ) value;
	return 1;
}

/* The DeFRaG timer's own print, e.g. "reached the finish line in
 * ^217:232^7" (seconds:milliseconds, minutes:seconds:milliseconds past a
 * minute). A CPM run on this DeFRaG build prints the completion block
 * instead: "Time performed by ^2name^7 : ^321:904^7". Both are the mod's
 * own timer text; no console parsing of player text is involved. */
static int parseFinishMs( const char *log, int *msOut ) {
	static const char finish[] = "reached the finish line in ";
	static const char stats[] = "Time performed by ";
	const char *p = strstr( log, finish );

	if ( p && parseColoredTime( p + sizeof( finish ) - 1, msOut ) ) return 1;
	p = strstr( log, stats );
	if ( p ) {
		p = strstr( p, " : " );
		if ( p && parseColoredTime( p + 3, msOut ) ) return 1;
	}
	return 0;
}

static int parseTelemetry( const char *log, int *jumps, double *maxSpeed ) {
	const char *p = strstr( log, "TAS tech summary: jumps=" );
	if ( !p ) return 0;
	if ( sscanf( p, "TAS tech summary: jumps=%d maxSpeed=%lf", jumps, maxSpeed ) != 2 ) return 0;
	return 1;
}

static void writeCfg( const char *work, const tasCourse *course, const plan *pl,
	int place, int gravity ) {
	/* The gate's movement cvars, in the arena's order, with this tree's
	 * 8 ms tick, then the private runner's fixed settings. Every run is
	 * CPM: df_promode 1. */
	static const char *const movement[] = {
		"sv_recordMovement 1",
		"df_gametype 5",
		"df_promode 1",
		"df_mp_InterferenceOff 3",
		"g_doWarmup 0",
		"g_forcerespawn 1",
		"bot_enable 0",
		"sv_fps 125",
		"sv_allowDownload 0",
		"pmove_fixed 1",
		"pmove_msec 8",
		"g_speed 320",
		"g_gravity 800",
		"g_knockback 1000",
		"timescale 1",
	};
	static const char *const fixed[] = {
		"sv_maxclients 1",
		"g_gametype 0",
		"name TAS_Cansu",   /* the private runner (AGENTS.md): exported demos carry this name */
		"model sarge/default",
		"df_autorecord 0",
		"cl_autoRecordDemo 0",
		"cg_lagometer 0",
		"df_drawSpeed 1",
		"df_drawBesttime 1",
		"df_chs0_Draw 1",
		"cg_drawGun 0",
		"g_synchronousClients 0",
		"com_busyWait 0",
		"snaps 125",
		"cl_maxpackets 125",
		"rate 90000",
		"sv_usercmdStep 8",
		"sv_fps 125",
		"com_maxfps 125",
		"r_swapinterval 0",
		"cl_tasTraceMissile 1",
	};
	/* The renderer initialises before `+exec tas.cfg`, and the engine
	 * drops command-line commands past the 32nd. These cvars therefore
	 * live in their own cfg, exec'd before the map loads, so `+exec
	 * tas.cfg` still fits on the command line. */
	static const char *const render[] = {
		"r_mode -1",
		"r_customwidth 960",
		"r_customheight 540",
		"r_modeFullscreen \"\"",
		"r_vbo 1",
		"r_fbo 0",
		"r_hdr 0",
		"r_bloom 0",
		"r_ext_multisample 0",
		"r_ext_supersample 0",
		"r_mergeLightmaps 1",
		"r_subdivisions 999",
		"r_lodbias 2",
		"r_picmip 0",
		"r_textureMode GL_LINEAR_MIPMAP_LINEAR",
		"r_vertexLight 0",
		"r_fastsky 1",
		"r_dynamiclight 0",
		"r_flares 0",
		"r_fullscreen 0",
		"r_swapinterval 0",
	};
	char path[PATH_MAX];
	FILE *f;
	size_t i;

	snprintf( path, sizeof( path ), "%s/defrag/tas.cfg", work );
	f = fopen( path, "w" );
	if ( !f ) gateFail( 1, "cannot write %s: %s", path, strerror( errno ) );
	for ( i = 0; i < sizeof( movement ) / sizeof( movement[0] ); i++ ) {
		if ( !strncmp( movement[i], "pmove_msec ", 11 ) )
			fprintf( f, "set pmove_msec %d\n", simStepMs );
		else if ( !strncmp( movement[i], "g_gravity ", 10 ) )
			fprintf( f, "set g_gravity %d\n", gravity );
		else
			fprintf( f, "set %s\n", movement[i] );
	}
	for ( i = 0; i < sizeof( fixed ) / sizeof( fixed[0] ); i++ ) {
		if ( !strncmp( fixed[i], "sv_usercmdStep ", 15 ) )
			fprintf( f, "set sv_usercmdStep %d\n", simStepMs );
		else
			fprintf( f, "set %s\n", fixed[i] );
	}
	if ( getenv( "PUFFLING_LOCKSTEP" ) && atoi( getenv( "PUFFLING_LOCKSTEP" ) ) ) {
		fprintf( f, "set cl_tasLockstep 1\n" );
		/* Virtual 8 ms frames need no wall-clock render cap. */
		fprintf( f, "set com_maxfps 0\nset com_maxfpsUnfocused 0\nset com_maxfpsMinimized 0\n" );
	}
	/* The private runner's timer adapter accepts only df_promode 0
	 * ("TAS timer: rules invalid ... pro=1"), so a CPM finish never
	 * sets cl_tasComplete and the client would wait out the timeout.
	 * DeFRaG still prints the finish, so quit after the last row. A plan
	 * that ends without finishing must quit the same way instead of
	 * sitting in a window until the TAS timeout. Every gate run is CPM,
	 * so this is always set. */
	fprintf( f, "set cl_tasQuitOnEnd 1\n" );
	if ( place ) {
		/* A placement run needs the map's cheats (devmap) and must not
		 * start the script before placeplayer has set the state. */
		if ( !pl || !pl->hasSpawnOverride )
			gateFail( 2, "--place needs a plan with a spawn row" );
		fprintf( f, "set cl_tasScript \"\"\n" );
		fprintf( f, "devmap %s\n", course->id );
		for ( i = 0; i < 5; i++ ) fprintf( f, "wait\n" );
		fprintf( f, "placeplayer %.3f %.3f %.3f 0 %.3f 0 %.3f %.3f %.3f\n",
			(double)(pl->spawnOrigin[0]), (double)(pl->spawnOrigin[1]), (double)(pl->spawnOrigin[2]), (double)(pl->spawnYaw),
			(double)(pl->spawnVelocity[0]), (double)(pl->spawnVelocity[1]), (double)(pl->spawnVelocity[2]) );
		fprintf( f, "wait\n" );
		fprintf( f, "set cl_tasScript route.tas\n" );
	} else if ( gravity != 800 ) {
		/* The mod's G_InitGame (QVM fn@6894 at instruction 758) applies
		 * df_promode's g_gravity 800 after the cfg's own set lines, so a
		 * 750 cfg line written before the map is overwritten. Load the
		 * map first, set the cvar, respawn (ClientSpawn reads it), and
		 * only then let the TAS script load and start. */
		fprintf( f, "set cl_tasScript \"\"\n" );
		/* devmap starts the map with cheats on so the cheat-protected
		 * g_gravity can be set after G_InitGame; the player still spawns
		 * at the map's own spawn and no placeplayer runs. */
		fprintf( f, "devmap %s\n", course->id );
		fprintf( f, "wait\nwait\n" );
		fprintf( f, "set g_gravity %d\n", gravity );
		fprintf( f, "wait\n" );
		fprintf( f, "kill\n" );
		for ( i = 0; i < 120; i++ ) fprintf( f, "wait\n" );
		fprintf( f, "set cl_tasScript route.tas\n" );
	} else {
		fprintf( f, "set cl_tasScript route.tas\n" );
		fprintf( f, "map %s\n", course->id );
	}
	if ( fclose( f ) != 0 ) gateFail( 1, "cannot write %s", path );

	snprintf( path, sizeof( path ), "%s/defrag/render.cfg", work );
	f = fopen( path, "w" );
	if ( !f ) gateFail( 1, "cannot write %s: %s", path, strerror( errno ) );
	for ( i = 0; i < sizeof( render ) / sizeof( render[0] ); i++ )
		fprintf( f, "set %s\n", render[i] );
	if ( fclose( f ) != 0 ) gateFail( 1, "cannot write %s", path );
}

static int startControl( void ) {
	const char *tmp = getenv( "TMPDIR" );
	struct sockaddr_un addr;
	int fd;
	if ( !tmp || !*tmp ) tmp = "/tmp";
	joinPath( gCtlDir, sizeof( gCtlDir ), tmp, "puffling-gate-ctl-XXXXXX" );
	if ( strlen( gCtlDir ) >= sizeof( gCtlDir ) - 16 )
		return 0;
	if ( !mkdtemp( gCtlDir ) ) {
		gCtlDir[0] = 0;
		return 0;
	}
	joinPath( gCtlPath, sizeof( gCtlPath ), gCtlDir, "events.sock" );
	if ( strlen( gCtlPath ) >= sizeof( gCtlPath ) - 1 ) {
		rmdir( gCtlDir );
		gCtlDir[0] = 0;
		return 0;
	}
	fd = socket( AF_UNIX, SOCK_STREAM, 0 );
	if ( fd < 0 ) return 0;
	memset( &addr, 0, sizeof( addr ) );
	addr.sun_family = AF_UNIX;
	if ( strlen( gCtlPath ) >= sizeof( addr.sun_path ) ) {
		close( fd );
		return 0;
	}
	strncpy( addr.sun_path, gCtlPath, sizeof( addr.sun_path ) - 1 );
#ifdef __APPLE__
	addr.sun_len = ( unsigned char ) ( sizeof( addr ) - sizeof( addr.sun_path ) + strlen( addr.sun_path ) + 1 );
#endif
	if ( bind( fd, ( struct sockaddr * ) &addr, sizeof( addr ) ) != 0
		|| listen( fd, 4 ) != 0 ) {
		close( fd );
		unlink( gCtlPath );
		rmdir( gCtlDir );
		gCtlPath[0] = gCtlDir[0] = 0;
		return 0;
	}
	fcntl( fd, F_SETFL, fcntl( fd, F_GETFL, 0 ) | O_NONBLOCK );
	gCtlListen = fd;
	return 1;
}

static void stopControl( void ) {
	if ( gCtlConn >= 0 ) close( gCtlConn );
	if ( gCtlListen >= 0 ) close( gCtlListen );
	gCtlConn = gCtlListen = -1;
	if ( gCtlPath[0] ) unlink( gCtlPath );
	if ( gCtlDir[0] ) rmdir( gCtlDir );
	gCtlPath[0] = gCtlDir[0] = 0;
}

/* 1 when the fd hit EOF, 0 when it is merely empty, -1 on error. */
static int drainFd( int fd, FILE *log ) {
	char buf[65536];
	for (;;) {
		ssize_t n = read( fd, buf, sizeof( buf ) );
		if ( n > 0 ) {
			if ( log ) fwrite( buf, 1, ( size_t ) n, log );
			continue;
		}
		if ( n == 0 ) return 1;
		if ( errno == EINTR ) continue;
		if ( errno == EAGAIN || errno == EWOULDBLOCK ) return 0;
		return -1;
	}
}

static int waitFor( pid_t pid, int *status, long ms ) {
	long long end = nowMs() + ms;
	for (;;) {
		pid_t r = waitpid( pid, status, WNOHANG );
		if ( r == pid ) return 1;
		if ( r < 0 && errno != EINTR ) return 0;
		if ( nowMs() >= end ) return 0;
		usleep( 10000 );
	}
}

static int runEngine( const char *client, const char *const argv[], const char *work,
	const char *logPath, int timeoutSec, engineRun *run ) {
	int pipefd[2];
	pid_t pid;
	FILE *log;
	struct pollfd pfd[3];
	long long start, deadline, grace = 0;
	int eof = 0;

	memset( run, 0, sizeof( *run ) );
	if ( pipe( pipefd ) != 0 ) return 0;
	pid = fork();
	if ( pid < 0 ) {
		close( pipefd[0] );
		close( pipefd[1] );
		return 0;
	}
	if ( pid == 0 ) {
		int devnull;
		setpgid( 0, 0 );
		if ( chdir( work ) != 0 ) _exit( 127 );
		devnull = open( "/dev/null", O_RDONLY );
		if ( devnull >= 0 ) {
			dup2( devnull, STDIN_FILENO );
			if ( devnull > STDERR_FILENO ) close( devnull );
		}
		dup2( pipefd[1], STDOUT_FILENO );
		dup2( pipefd[1], STDERR_FILENO );
		close( pipefd[0] );
		close( pipefd[1] );
		/* POSIX execv's prototype takes char *const[], but it does not
		 * modify the strings. puffling keeps the argument list const. */
		#pragma clang diagnostic push
		#pragma clang diagnostic ignored "-Wcast-qual"
		execv( client, ( char *const * )argv );
		#pragma clang diagnostic pop
		_exit( 127 );
	}
	gChild = pid;
	setpgid( pid, pid );
	close( pipefd[1] );
	fcntl( pipefd[0], F_SETFL, fcntl( pipefd[0], F_GETFL, 0 ) | O_NONBLOCK );

	log = fopen( logPath, "wb" );
	if ( !log ) gateFail( 1, "cannot write %s: %s", logPath, strerror( errno ) );
	start = nowMs();
	deadline = start + ( long long ) timeoutSec * 1000;

	for (;;) {
		long long now = nowMs();
		int pr;
		memset( pfd, 0, sizeof( pfd ) );
		pfd[0].fd = pipefd[0];
		pfd[0].events = POLLIN;
		pfd[1].fd = gCtlListen;
		pfd[1].events = POLLIN;
		pfd[2].fd = gCtlConn;
		pfd[2].events = POLLIN;

		if ( gInterrupted ) {
			run->interrupted = 1;
			break;
		}
		if ( !run->timedOut && now >= deadline ) {
			run->timedOut = 1;
			grace = now + 5000;
			killGroup( pid, SIGTERM );
		}
		if ( run->timedOut && now >= grace ) {
			killGroup( pid, SIGKILL );
		}
		pr = poll( pfd, 3, 200 );
		if ( pr < 0 ) {
			if ( errno == EINTR ) continue;
			break;
		}
		if ( pfd[0].revents & ( POLLIN | POLLHUP | POLLERR ) ) {
			if ( drainFd( pipefd[0], log ) != 0 ) eof = 1;
		}
		if ( gCtlListen >= 0 && ( pfd[1].revents & POLLIN ) && gCtlConn < 0 ) {
			int conn = accept( gCtlListen, NULL, NULL );
			if ( conn >= 0 ) {
				fcntl( conn, F_SETFL, fcntl( conn, F_GETFL, 0 ) | O_NONBLOCK );
				gCtlConn = conn;
			}
		}
		if ( gCtlConn >= 0 && ( pfd[2].revents & ( POLLIN | POLLHUP | POLLERR ) ) ) {
			if ( drainFd( gCtlConn, NULL ) != 0 ) {
				close( gCtlConn );
				gCtlConn = -1;
			}
		}
		if ( eof ) break;
	}

	/* the child closes both pipe ends as it quits; on a timeout or signal
	 * it is killed and the pipe drained once more so the log keeps the end */
	if ( run->timedOut || run->interrupted ) killGroup( pid, SIGKILL );
	drainFd( pipefd[0], log );
	fclose( log );
	close( pipefd[0] );

	{
		int status = 0;
		if ( !waitFor( pid, &status, 5000 ) ) {
			killGroup( pid, SIGKILL );
			if ( !waitFor( pid, &status, 5000 ) ) {
				gChild = -1;
				gateFail( 1, "the game process did not exit" );
			}
		}
		gChild = -1;
		if ( WIFEXITED( status ) ) run->exitCode = WEXITSTATUS( status );
		else if ( WIFSIGNALED( status ) ) run->exitCode = 128 + WTERMSIG( status );
		else run->exitCode = 1;
	}
	run->wallMs = ( long ) ( nowMs() - start );
	return 1;
}

static void addNullableInt( cJSON *obj, const char *name, int have, int value ) {
	if ( have ) cJSON_AddNumberToObject( obj, name, value );
	else cJSON_AddNullToObject( obj, name );
}

static void addNullableString( cJSON *obj, const char *name, const char *value ) {
	if ( value && *value ) cJSON_AddStringToObject( obj, name, value );
	else cJSON_AddNullToObject( obj, name );
}

static const char *contactName( int cls ) {
	switch ( cls ) {
	case SIM_CONTACT_NONE: return "none";
	case SIM_CONTACT_FLOOR: return "floor";
	case SIM_CONTACT_CEILING: return "ceiling";
	case SIM_CONTACT_STEP: return "step";
	case SIM_CONTACT_ENTITY: return "entity";
	case SIM_CONTACT_WALL: return "wall";
	case SIM_CONTACT_GRAZE: return "graze";
	}
	/* every simContactClass value returned above; the caller walks exactly
	 * 1..SIM_CONTACT_CLASSES - 1, so no other value can arrive. */
	__builtin_unreachable();
}

static void writeResult( const gateResult *r, const char *outPath ) {
	cJSON *root = cJSON_CreateObject();
	char stamp[32];
	time_t now = time( NULL );
	struct tm tmv;
	char tmpPath[PATH_MAX];
	FILE *f;
	char *text;

	if ( !root ) gateFail( 1, "out of memory" );
	memset( &tmv, 0, sizeof( tmv ) );
	gmtime_r( &now, &tmv );
	strftime( stamp, sizeof( stamp ), "%Y-%m-%dT%H:%M:%SZ", &tmv );

	cJSON_AddNumberToObject( root, "schema", GATE_SCHEMA );
	cJSON_AddStringToObject( root, "kind", "gate" );
	cJSON_AddStringToObject( root, "course", r->course->id );
	cJSON_AddStringToObject( root, "courseName", r->course->name );
	cJSON_AddStringToObject( root, "map", r->course->id );
	cJSON_AddStringToObject( root, "rules", r->rules ? r->rules : GATE_RULES );
	cJSON_AddNumberToObject( root, "stepMs", simStepMs );
	if ( getenv( "PUFFLING_LOCKSTEP" ) && atoi( getenv( "PUFFLING_LOCKSTEP" ) ) )
		cJSON_AddStringToObject( root, "clock", "private lockstep: one 8 ms server frame per command" );
	if ( getenv( "PUFFLING_POWERUPS" ) && atoi( getenv( "PUFFLING_POWERUPS" ) ) )
		cJSON_AddBoolToObject( root, "timedPowerupsModel", 1 );
	cJSON_AddStringToObject( root, "plan", r->planPath );
	cJSON_AddStringToObject( root, "planSha256", r->planSha );
	cJSON_AddNumberToObject( root, "moves", r->planMoves );
	cJSON_AddStringToObject( root, "bsp", r->course->bsp );
	{
		char checksum[32];
		snprintf( checksum, sizeof( checksum ), "%d", r->checksum );
		cJSON_AddStringToObject( root, "bspChecksum", checksum );
	}

	if ( r->haveSim ) {
		addNullableInt( root, "simMs", r->simFinished, r->simMs );
		cJSON_AddBoolToObject( root, "simFinished", r->simFinished );
		cJSON_AddBoolToObject( root, "simDead", r->simDead );
	} else {
		cJSON_AddNullToObject( root, "simMs" );
		cJSON_AddNullToObject( root, "simFinished" );
		cJSON_AddNullToObject( root, "simDead" );
	}
	addNullableInt( root, "engineMs", r->haveEngine && r->engineMs > 0, r->engineMs );
	addNullableInt( root, "engineExit", r->haveEngine, r->engineExit );
	if ( r->haveEngine && r->engineTimedOut ) cJSON_AddBoolToObject( root, "engineTimedOut", 1 );
	if ( r->haveSim && r->haveEngine && r->simFinished && r->engineMs > 0 )
		cJSON_AddNumberToObject( root, "simEngineDeltaMs", r->engineMs - r->simMs );
	else
		cJSON_AddNullToObject( root, "simEngineDeltaMs" );
	addNullableInt( root, "jumps", r->haveTelemetry, r->jumps );
	if ( r->haveTelemetry ) cJSON_AddNumberToObject( root, "maxSpeed", r->maxSpeed );
	else cJSON_AddNullToObject( root, "maxSpeed" );

	if ( r->haveSim ) {
		cJSON *contacts = cJSON_AddObjectToObject( root, "contacts" );
		int i, blocking = 0;
		for ( i = 1; i < SIM_CONTACT_CLASSES; i++ ) {
			cJSON_AddNumberToObject( contacts, contactName( i ), r->contacts[i] );
			blocking += r->contacts[i];
		}
		cJSON_AddNumberToObject( contacts, "blocking", blocking );
	} else {
		cJSON_AddNullToObject( root, "contacts" );
	}

	if ( r->haveCompare ) {
		cJSON *compare = cJSON_AddObjectToObject( root, "compare" );
		cJSON_AddNumberToObject( compare, "csvRows", r->compare.csvRows );
		cJSON_AddNumberToObject( compare, "matched", r->compare.matched );
		cJSON_AddNumberToObject( compare, "skipped", r->compare.skipped );
		cJSON_AddNumberToObject( compare, "dups", r->compare.dups );
		cJSON_AddNumberToObject( compare, "divergent", r->compare.divergent );
		cJSON_AddNumberToObject( compare, "tail", r->compare.tail );
		cJSON_AddNumberToObject( compare, "simMoves", r->compare.simStates );
		cJSON_AddNumberToObject( compare, "engineMove", r->compare.engineMove );
		cJSON_AddBoolToObject( compare, "pass", r->compare.pass );
		cJSON_AddStringToObject( compare, "verdict",
			r->compare.pass ? "VALIDATION PASS" : "VALIDATION FAIL" );
	} else {
		cJSON_AddNullToObject( root, "compare" );
	}

	cJSON_AddStringToObject( root, "verdict", r->verdict );
	addNullableString( root, "demo", r->demo );
	if ( r->demo[0] ) {
		cJSON_AddNumberToObject( root, "demoPackets", (double)(r->demoPackets) );
		cJSON_AddNumberToObject( root, "demoBytes", (double)(r->demoBytes) );
		cJSON_AddStringToObject( root, "demoSha256", r->demoSha );
	} else {
		cJSON_AddNullToObject( root, "demoPackets" );
		cJSON_AddNullToObject( root, "demoBytes" );
		cJSON_AddNullToObject( root, "demoSha256" );
	}
	addNullableString( root, "log", r->log );
	addNullableString( root, "inputTrace", r->csv );
	cJSON_AddStringToObject( root, "workDir", r->work );
	addNullableString( root, "client", r->client );
	addNullableString( root, "engine", r->engineBin );
	cJSON_AddStringToObject( root, "timestamp", stamp );
	cJSON_AddNumberToObject( root, "durationMs", (double)(r->durationMs) );

	text = cJSON_Print( root );
	if ( !text ) {
		cJSON_Delete( root );
		gateFail( 1, "cannot render result JSON" );
	}
	snprintf( tmpPath, sizeof( tmpPath ), "%s.tmp", outPath );
	f = fopen( tmpPath, "w" );
	if ( !f ) {
		cJSON_free( text );
		cJSON_Delete( root );
		gateFail( 1, "cannot write %s: %s", tmpPath, strerror( errno ) );
	}
	fprintf( f, "%s\n", text );
	if ( fclose( f ) != 0 || rename( tmpPath, outPath ) != 0 ) {
		unlink( tmpPath );
		cJSON_free( text );
		cJSON_Delete( root );
		gateFail( 1, "cannot write %s: %s", outPath, strerror( errno ) );
	}
	cJSON_free( text );
	cJSON_Delete( root );
}

static void parseArgs( gateArgs *a, int argc, char **argv ) {
	int i;
	memset( a, 0, sizeof( *a ) );
	a->timeoutSec = GATE_TIMEOUT;
	a->tolerance = 0.01f;
	a->gravity = 800;
	for ( i = 2; i < argc; i++ ) {
		const char *arg = argv[i];
		if ( !strcmp( arg, "--help" ) || !strcmp( arg, "-h" ) ) {
			usage( stdout );
			exit( 0 );
		}
		if ( !strcmp( arg, "--quick" ) ) { a->quick = 1; continue; }
		if ( !strcmp( arg, "--sim-only" ) ) { a->simOnly = 1; continue; }
		if ( !strcmp( arg, "--engine-only" ) ) { a->engineOnly = 1; continue; }
		if ( !strcmp( arg, "--keep" ) ) { a->keep = 1; continue; }
		if ( !strcmp( arg, "--place" ) ) { a->place = 1; continue; }
		if ( i + 1 >= argc ) gateFail( 2, "%s needs a value (see --help)", arg );
		if ( !strcmp( arg, "--course" ) ) a->course = argv[++i];
		else if ( !strcmp( arg, "--plan" ) ) a->plan = argv[++i];
		else if ( !strcmp( arg, "--client" ) ) a->client = argv[++i];
		else if ( !strcmp( arg, "--engine" ) ) a->engine = argv[++i];
		else if ( !strcmp( arg, "--out" ) ) a->out = argv[++i];
		else if ( !strcmp( arg, "--work" ) ) a->work = argv[++i];
		else if ( !strcmp( arg, "--movement-data" ) ) a->movement = argv[++i];
		else if ( !strcmp( arg, "--courses" ) ) a->courses = argv[++i];
		else if ( !strcmp( arg, "--gravity" ) ) {
			a->gravity = atoi( argv[++i] );
			if ( a->gravity < 100 || a->gravity > 1200 ) gateFail( 2, "invalid --gravity" );
		}
		else if ( !strcmp( arg, "--map" ) ) a->map = argv[++i];
		else if ( !strcmp( arg, "--map-name" ) ) a->mapName = argv[++i];
		else if ( !strcmp( arg, "--tolerance" ) ) {
			a->tolerance = ( float ) atof( argv[++i] );
			if ( !( a->tolerance > 0.0f ) || a->tolerance > 1.0f ) gateFail( 2, "invalid --tolerance" );
		}
		else if ( !strcmp( arg, "--timeout" ) ) {
			a->timeoutSec = atoi( argv[++i] );
			if ( a->timeoutSec < 1 || a->timeoutSec > 3600 ) gateFail( 2, "invalid --timeout" );
		} else gateFail( 2, "unknown option %s (see --help)", arg );
	}
	if ( !a->course && !a->map ) gateFail( 2, "--course or --map is required (see --help)" );
	if ( a->simOnly && a->engineOnly ) gateFail( 2, "--sim-only and --engine-only are exclusive" );
}

/* cold: a top-level command entry point, run once per process. The gate
 * spends its time in the engine subprocess and its own I/O, so the large
 * dispatcher should not compete with the simulator's hot text. */
__attribute__(( cold ))
int gateMain( int argc, char **argv ) {
	gateArgs a;
	tasCourses all;
	tasCourse *course;
	tasCourse mapCourse;
	char coursesPath[PATH_MAX];
	char err[512];
	char root[PATH_MAX], dataDir[PATH_MAX];
	char movement[PATH_MAX], basePath[PATH_MAX], clientPath[PATH_MAX], enginePath[PATH_MAX];
	char retailPak[PATH_MAX];
	int hasBaseq3;
	char planPath[PATH_MAX], planSha[65];
	char outPath[PATH_MAX], work[PATH_MAX];
	char logPath[PATH_MAX], demosDir[PATH_MAX], routePath[PATH_MAX], csvPath[PATH_MAX];
	char demoSha[65];
	gateResult result;
	simWorld world;
	plan pl;
	simPlayer sim;
	engineRun run;
	time_t runStart = 0;
	int i, planMoves = 0, haveDemo = 0, demoOk = 0, truncated = 0, ok = 0;
	long long startedAt = nowMs();
	const char *args[192];
	int argcArgs = 0;

	/* puffling gate --parse-finish LOG: the finish-time reader alone, so a
	 * test can pin both DeFRaG print forms without running the engine */
	if ( argc == 4 && !strcmp( argv[2], "--parse-finish" ) ) {
		size_t len = 0;
		char *text = readAll( argv[3], &len );
		int ms = 0;
		if ( !text ) gateFail( 2, "cannot read %s", argv[3] );
		if ( !parseFinishMs( text, &ms ) ) {
			printf( "finish: none\n" );
			free( text );
			return 1;
		}
		printf( "finish: %d ms\n", ms );
		free( text );
		return 0;
	}

	parseArgs( &a, argc, argv );

	atexit( cleanupAll );
	{
		struct sigaction sa;
		memset( &sa, 0, sizeof( sa ) );
		sa.sa_handler = onSignal;
		sigemptyset( &sa.sa_mask );
		sigaction( SIGINT, &sa, NULL );
		sigaction( SIGTERM, &sa, NULL );
	}

	if ( a.courses ) {
		if ( !realpath( a.courses, coursesPath ) ) gateFail( 2, "course list %s: %s", a.courses, strerror( errno ) );
	} else if ( !coursesDefaultPath( argv[0], coursesPath, sizeof( coursesPath ) ) ) {
		gateFail( 2, "cannot find data/courses.json; pass --courses or run from the puffling tree" );
	}
	if ( !coursesLoad( coursesPath, &all, err, sizeof( err ) ) ) gateFail( 2, "%s", err );
	if ( strcmp( all.rules, GATE_RULES ) != 0 )
		gateFail( 2, "%s: rules %s, this gate only knows %s", coursesPath, all.rules, GATE_RULES );
	if ( all.stepMs != simStepMs )
		gateFail( 2, "%s: stepMs %d, this gate only runs %d ms", coursesPath, all.stepMs, simStepMs );
	course = NULL;
	if ( a.map ) {
		char resolved[PATH_MAX], base[PATH_MAX];
		const char *id = a.mapName;
		size_t k;
		if ( !realpath( a.map, resolved ) || !isRegular( resolved ) )
			gateFail( 2, "map %s is not a file", a.map );
		baseName( resolved, base, sizeof( base ) );
		if ( !id ) {
			char *dot;
			dot = strrchr( base, '.' );
			if ( dot ) *dot = 0;
			id = base;
		}
		if ( !*id || strlen( id ) >= sizeof( mapCourse.id ) )
			gateFail( 2, "invalid --map-name" );
		for ( k = 0; id[k]; k++ )
			if ( !( ( id[k] >= 'a' && id[k] <= 'z' ) || ( id[k] >= '0' && id[k] <= '9' )
				|| id[k] == '-' || id[k] == '_' ) )
				gateFail( 2, "--map-name must be lower-case letters, digits, - or _" );
		memset( &mapCourse, 0, sizeof( mapCourse ) );
		snprintf( mapCourse.id, sizeof( mapCourse.id ), "%s", id );
		snprintf( mapCourse.name, sizeof( mapCourse.name ), "%s", id );
		snprintf( mapCourse.bsp, sizeof( mapCourse.bsp ), "%s", resolved );
		course = &mapCourse;
	} else {
		for ( i = 0; i < all.count; i++ )
			if ( !strcmp( all.courses[i].id, a.course ) ) course = &all.courses[i];
		if ( !course ) {
			fprintf( stderr, "puffling gate: unknown course \"%s\". Choose one of:", a.course );
			for ( i = 0; i < all.count; i++ ) fprintf( stderr, " %s", all.courses[i].id );
			fprintf( stderr, ".\n" );
			return 2;
		}
	}

	if ( a.plan ) {
		if ( !realpath( a.plan, planPath ) || !isRegular( planPath ) )
			gateFail( 2, "plan %s is not a file", a.plan );
	} else if ( course->plan[0] ) {
		if ( course->planStepMs != simStepMs )
			gateFail( 2, "course %s's checked-in plan is %d ms, not %d ms; pass a %d ms --plan",
				course->id, course->planStepMs, simStepMs, simStepMs );
		snprintf( planPath, sizeof( planPath ), "%s", course->plan );
	} else {
		gateFail( 2, "course %s has no 8 ms plan checked in; pass --plan <plan.tas>", course->id );
	}

	dirName( all.path, dataDir, sizeof( dataDir ) );
	dirName( dataDir, root, sizeof( root ) );

	if ( a.movement ) snprintf( movement, sizeof( movement ), "%s", a.movement );
	else if ( getenv( "PUFFLING_GAMEDATA" ) && *getenv( "PUFFLING_GAMEDATA" ) )
		snprintf( movement, sizeof( movement ), "%s", getenv( "PUFFLING_GAMEDATA" ) );
	else if ( getenv( "MOVEMENT_DATA" ) && *getenv( "MOVEMENT_DATA" ) )
		snprintf( movement, sizeof( movement ), "%s", getenv( "MOVEMENT_DATA" ) );
	else joinPath( movement, sizeof( movement ), root, "gamedata/movement" );
	/* The client starts in the gate work directory, not the caller's cwd. */
	{
		char resolved[PATH_MAX];
		if ( realpath( movement, resolved ) )
			snprintf( movement, sizeof( movement ), "%s", resolved );
	}
	joinPath( basePath, sizeof( basePath ), movement, "current" );
	/* Local TAS only: the retail baseq3 packs are gitignored and never
	 * distributed; without them the defrag core carries the assets. */
	joinPath( retailPak, sizeof( retailPak ), basePath, "baseq3/pak0.pk3" );
	hasBaseq3 = access( retailPak, R_OK ) == 0;

	enginePath[0] = 0;
	if ( a.engine ) {
		if ( !realpath( a.engine, enginePath ) || !isExecutable( enginePath ) )
			gateFail( 2, "engine %s is not an executable file", a.engine );
	}

	clientPath[0] = 0;
	if ( !a.simOnly ) {
		const char *envClient = getenv( "TAS_ENGINE" );
		if ( a.client ) snprintf( clientPath, sizeof( clientPath ), "%s", a.client );
		else if ( envClient && *envClient ) snprintf( clientPath, sizeof( clientPath ), "%s", envClient );
#ifdef __APPLE__
		else joinPath( clientPath, sizeof( clientPath ), root, "build/odfe/quake3e.aarch64.app/Contents/MacOS/quake3e.aarch64" );
#else
		else joinPath( clientPath, sizeof( clientPath ), root, "build/odfe/quake3e.x86_64" );
#endif
		{
			char resolved[PATH_MAX];
			if ( !realpath( clientPath, resolved ) || !isExecutable( resolved ) )
				gateFail( 2, "build the native client first: just tas-client (looked for %s; --client or TAS_ENGINE overrides it)", clientPath );
			snprintf( clientPath, sizeof( clientPath ), "%s", resolved );
		}
		if ( !isDir( basePath ) || !isDir( movement ) )
			gateFail( 2, "prepare packs first: just movement-assets /path/to/defrag (looked for %s)", basePath );
	}

	if ( !sha256File( planPath, planSha ) )
		gateFail( 2, "cannot hash plan %s", planPath );
	printf( "gate: course %s (%s), plan %s\n", course->id, course->name, planPath );
	simSetGravity( a.gravity );
	{
		const char *rulesKey = gateRules( a.gravity );
		printf( "gate: rules %s, %d ms, gravity %d, plan sha256 %s\n",
			rulesKey, simStepMs, a.gravity, planSha );
	}
	printf( "gate: collision trace oDFe (double precision)\n" );

	simLoadWorld( &world, course->bsp );
	pl = planParse( planPath );
	for ( i = 0; i < pl.count; i++ ) planMoves += pl.rows[i].ticks;
	printf( "gate: %d plan moves, bsp checksum %d\n", planMoves, world.checksum );

	if ( a.work ) {
		if ( mkdirP( a.work, 0755 ) != 0 ) gateFail( 1, "cannot create %s: %s", a.work, strerror( errno ) );
		{
			char resolved[PATH_MAX];
			if ( !realpath( a.work, resolved ) ) gateFail( 1, "cannot resolve %s", a.work );
			snprintf( work, sizeof( work ), "%s", resolved );
		}
		if ( !a.keep ) clearArtifacts( work );
	} else {
		const char *tmp = getenv( "TMPDIR" );
		char templatePath[PATH_MAX];
		char resolved[PATH_MAX];
		if ( !tmp || !*tmp ) tmp = "/tmp";
		if ( snprintf( templatePath, sizeof( templatePath ), "%s/puffling-gate-XXXXXX", tmp ) >= ( int ) sizeof( templatePath ) )
			gateFail( 1, "temporary directory path is too long" );
		if ( !mkdtemp( templatePath ) ) gateFail( 1, "cannot create a run directory: %s", strerror( errno ) );
		/* TMPDIR ends with a slash on macOS, and the engine's file search
		 * does not collapse the resulting double slash. Resolve it before
		 * it becomes fs_homepath. */
		if ( !realpath( templatePath, resolved ) ) gateFail( 1, "cannot resolve %s", templatePath );
		snprintf( work, sizeof( work ), "%s", resolved );
	}

	memset( &result, 0, sizeof( result ) );
	result.course = course;
	result.rules = gateRules( a.gravity );
	snprintf( result.planPath, sizeof( result.planPath ), "%s", planPath );
	snprintf( result.planSha, sizeof( result.planSha ), "%s", planSha );
	result.planMoves = planMoves;
	result.checksum = world.checksum;
	snprintf( result.work, sizeof( result.work ), "%s", work );
	if ( clientPath[0] ) snprintf( result.client, sizeof( result.client ), "%s", clientPath );
	if ( enginePath[0] ) snprintf( result.engineBin, sizeof( result.engineBin ), "%s", enginePath );

	if ( a.out ) {
		if ( a.out[0] == '/' ) snprintf( outPath, sizeof( outPath ), "%s", a.out );
		else {
			char cwd[PATH_MAX];
			if ( !getcwd( cwd, sizeof( cwd ) ) ) gateFail( 1, "cannot read the current directory" );
			snprintf( outPath, sizeof( outPath ), "%s/%s", cwd, a.out );
		}
	} else {
		joinPath( outPath, sizeof( outPath ), work, "result.json" );
	}

	memset( &sim, 0, sizeof( sim ) );
	if ( !a.engineOnly ) {
		simContactCounts( &world, &pl, result.contacts, &sim );
		result.haveSim = 1;
		result.simFinished = sim.started && sim.finished;
		result.simDead = (int)(sim.dead);
		result.simMs = result.simFinished ? simRunTimeMs( &sim ) : 0;
		printf( "gate: sim %d ms, %d steps, finished %d, dead %d\n",
			result.simMs, sim.steps, result.simFinished, sim.dead );
	}

	/* A placement run's engine CSV starts with two settle commands and
	 * the plan's first row is a stand the engine rests through with a
	 * residual vz. Skip both explicitly; the compare starts at the
	 * first row whose inputs move the runner. */
	if ( a.place && pl.count > 0 ) {
		simCompareSkipFirstRow = 1;
		simCompareStartMove = ( int )pl.rows[0].ticks;
	}

	memset( &run, 0, sizeof( run ) );
	if ( !a.simOnly ) {
		char *text;
		size_t logLen = 0;
		const char *renderer;

		snprintf( demosDir, sizeof( demosDir ), "%s/defrag/demos", work );
		snprintf( routePath, sizeof( routePath ), "%s/defrag/route.tas", work );
		snprintf( logPath, sizeof( logPath ), "%s/native.log", work );
		snprintf( csvPath, sizeof( csvPath ), "%s/defrag/tas-inputs.csv", work );
		renderer = getenv( "PUFFLING_RENDERER" ) ? getenv( "PUFFLING_RENDERER" ) : "vulkan";
		if ( mkdirP( demosDir, 0755 ) != 0 ) gateFail( 1, "cannot create %s: %s", demosDir, strerror( errno ) );
		if ( a.map ) {
			char mapDir[PATH_MAX], mapPath[PATH_MAX];
			snprintf( mapDir, sizeof( mapDir ), "%s/defrag/maps", work );
			if ( mkdirP( mapDir, 0755 ) != 0 ) gateFail( 1, "cannot create %s: %s", mapDir, strerror( errno ) );
			snprintf( mapPath, sizeof( mapPath ), "%s/%s.bsp", mapDir, course->id );
			if ( !copyFile( course->bsp, mapPath ) ) gateFail( 1, "cannot write %s", mapPath );
		}
		if ( a.place ? !copyPlanWithoutSpawn( result.planPath, routePath )
			: !copyFile( result.planPath, routePath ) ) gateFail( 1, "cannot write %s", routePath );
		writeCfg( work, course, &pl, a.place, a.gravity );
		if ( !startControl() ) gateFail( 1, "cannot create the control socket under %s", movement );

		args[argcArgs++] = clientPath;
		args[argcArgs++] = "+set"; args[argcArgs++] = "fs_basepath"; args[argcArgs++] = basePath;
		args[argcArgs++] = "+set"; args[argcArgs++] = "fs_homepath"; args[argcArgs++] = work;
		args[argcArgs++] = "+set"; args[argcArgs++] = "cl_renderer"; args[argcArgs++] = renderer;
		/* The window mode has to be on the command line: the renderer
		 * initialises before the +exec lines run, so the same cvars in
		 * render.cfg arrive after the mode is chosen and the client opens
		 * the desktop-fullscreen mode (r_modeFullscreen -2). */
		args[argcArgs++] = "+set"; args[argcArgs++] = "r_mode"; args[argcArgs++] = "-1";
		args[argcArgs++] = "+set"; args[argcArgs++] = "r_customwidth"; args[argcArgs++] = "960";
		args[argcArgs++] = "+set"; args[argcArgs++] = "r_customheight"; args[argcArgs++] = "540";
		args[argcArgs++] = "+set"; args[argcArgs++] = "r_modeFullscreen"; args[argcArgs++] = "\"\"";
		args[argcArgs++] = "+set"; args[argcArgs++] = "r_fullscreen"; args[argcArgs++] = "0";
		args[argcArgs++] = "+set"; args[argcArgs++] = "r_swapinterval"; args[argcArgs++] = "0";
		/* No window: the gate is a background verification, and a visible
		 * one takes over the screen until the plan ends. The client holds
		 * the App Nap exemption so a hidden window still runs at 125 Hz.
		 * PUFFLING_SHOW keeps it visible for debugging. */
		if ( !getenv( "PUFFLING_SHOW" ) ) {
			args[argcArgs++] = "+set"; args[argcArgs++] = "vid_hidden"; args[argcArgs++] = "1";
		}
		/* The client only takes focus when its window opens, and Quake3e
		 * caps an unfocused window at com_maxfpsUnfocused (60 by default).
		 * At 60 the client produces one command per 16 ms frame and the
		 * snapshot for a row is a move behind, so the comparison drifts. */
		args[argcArgs++] = "+set"; args[argcArgs++] = "com_maxfpsUnfocused"; args[argcArgs++] = "125";
		args[argcArgs++] = "+set"; args[argcArgs++] = "logfile"; args[argcArgs++] = "2";
		args[argcArgs++] = "+set"; args[argcArgs++] = "fs_basegame"; args[argcArgs++] = hasBaseq3 ? "baseq3" : "defrag";
		args[argcArgs++] = "+set"; args[argcArgs++] = "fs_game"; args[argcArgs++] = "defrag";
		args[argcArgs++] = "+set"; args[argcArgs++] = "net_enabled"; args[argcArgs++] = "0";
		/* The renderer initialises before `+exec tas.cfg`, and the engine
		 * drops command-line commands past the 32nd. render.cfg carries
		 * the renderer cvars and is exec'd first. */
		args[argcArgs++] = "+exec"; args[argcArgs++] = "render.cfg";
		args[argcArgs++] = "+set"; args[argcArgs++] = "df_drawSpeed"; args[argcArgs++] = "1";
		args[argcArgs++] = "+set"; args[argcArgs++] = "df_drawBesttime"; args[argcArgs++] = "1";
		args[argcArgs++] = "+set"; args[argcArgs++] = "df_chs0_Draw"; args[argcArgs++] = "1";
		args[argcArgs++] = "+set"; args[argcArgs++] = "cg_drawGun"; args[argcArgs++] = "0";
		args[argcArgs++] = "+set"; args[argcArgs++] = "s_initsound"; args[argcArgs++] = "0";
		args[argcArgs++] = "+set"; args[argcArgs++] = "sv_pure"; args[argcArgs++] = "0";
		args[argcArgs++] = "+set"; args[argcArgs++] = "com_maxfps"; args[argcArgs++] = "125";
		args[argcArgs++] = "+set"; args[argcArgs++] = "sv_control"; args[argcArgs++] = gCtlPath;
		args[argcArgs++] = "+exec"; args[argcArgs++] = "tas.cfg";
		if ( argcArgs >= ( int )( sizeof( args ) / sizeof( args[0] ) ) - 1 )
			gateFail( 1, "client argument list overflow" );
		args[argcArgs] = NULL;

		runStart = time( NULL );
		printf( "gate: engine %s\n", clientPath );
		if ( !runEngine( clientPath, args, work, logPath, a.timeoutSec, &run ) )
			gateFail( 1, "cannot start %s", clientPath );
		stopControl();
		result.haveEngine = 1;
		result.engineExit = run.exitCode;
		result.engineTimedOut = run.timedOut;
		printf( "gate: engine exit %d in %ld ms%s\n", run.exitCode, run.wallMs,
			run.timedOut ? " (timed out)" : "" );

		text = readAll( logPath, &logLen );
		if ( text ) {
			int ms = 0;
			if ( parseFinishMs( text, &ms ) ) result.engineMs = ms;
			if ( parseTelemetry( text, &result.jumps, &result.maxSpeed ) ) result.haveTelemetry = 1;
			free( text );
		}
		snprintf( result.log, sizeof( result.log ), "%s", logPath );
		if ( result.engineMs > 0 ) printf( "gate: engine %d ms\n", result.engineMs );
		if ( result.haveTelemetry )
			printf( "gate: jumps %d, max speed %.1f\n", result.jumps, result.maxSpeed );

		if ( findDemo( demosDir, runStart, result.demo, sizeof( result.demo ) ) ) {
			size_t demoLen = 0;
			char *bytes = readAll( result.demo, &demoLen );
			long packets = 0;
			haveDemo = 1;
			if ( bytes ) {
				demoOk = countDemoPackets( ( const unsigned char * ) bytes, demoLen, &packets );
				free( bytes );
			}
			if ( demoOk ) {
				result.demoPackets = packets;
				result.demoBytes = ( long ) demoLen;
				if ( sha256File( result.demo, demoSha ) )
					snprintf( result.demoSha, sizeof( result.demoSha ), "%s", demoSha );
				printf( "gate: demo %s (%ld packets, %ld bytes)\n", result.demo, packets, result.demoBytes );
			} else {
				printf( "gate: demo %s is malformed\n", result.demo );
			}
		}

		if ( fileNewerThan( csvPath, runStart ) )
			snprintf( result.csv, sizeof( result.csv ), "%s", csvPath );
		if ( !a.engineOnly ) {
			if ( !result.csv[0] ) {
				printf( "gate: the engine wrote no per-command trace\n" );
			} else if ( run.exitCode != 0 || run.timedOut || run.interrupted ) {
				printf( "gate: skipped the compare (the engine run did not finish cleanly)\n" );
			} else {
				result.haveCompare = 1;
				simCompareTolerance = a.tolerance;
				simCompareEngine( &world, &pl, result.csv, &result.compare );
				if ( result.compare.csvRows - 1 < result.planMoves ) truncated = 1;
			}
		}
	}
	stopControl();

	if ( a.simOnly ) {
		result.verdict = result.simFinished ? "SIM PASS" : "SIM NO FINISH";
		ok = result.simFinished;
	} else if ( a.engineOnly ) {
		if ( run.interrupted ) result.verdict = "INTERRUPTED";
		else if ( run.timedOut ) result.verdict = "TIMEOUT";
		else if ( run.exitCode != 0 ) result.verdict = "ENGINE FAILED";
		else if ( result.engineMs <= 0 ) result.verdict = "NO FINISH";
		else { result.verdict = "ENGINE PASS"; ok = 1; }
	} else if ( a.quick ) {
		if ( run.interrupted ) result.verdict = "INTERRUPTED";
		else if ( run.timedOut ) result.verdict = "TIMEOUT";
		else if ( run.exitCode != 0 ) result.verdict = "ENGINE FAILED";
		else if ( !result.haveCompare ) result.verdict = "NO TRACE";
		else if ( !result.compare.pass ) result.verdict = "VALIDATION FAIL";
		else if ( truncated ) result.verdict = "TRACE INCOMPLETE";
		else { result.verdict = "VALIDATION PASS"; ok = 1; }
	} else {
		if ( run.interrupted ) result.verdict = "INTERRUPTED";
		else if ( run.timedOut ) result.verdict = "TIMEOUT";
		else if ( run.exitCode != 0 ) result.verdict = "ENGINE FAILED";
		else if ( result.engineMs <= 0 ) result.verdict = "NO FINISH";
		else if ( !haveDemo || !demoOk ) result.verdict = "NO DEMO";
		else if ( !result.simFinished ) result.verdict = "SIM NO FINISH";
		else if ( !result.haveCompare || !result.compare.pass ) result.verdict = "VALIDATION FAIL";
		else { result.verdict = "VALIDATION PASS"; ok = 1; }
	}
	result.durationMs = ( long ) ( nowMs() - startedAt );

	writeResult( &result, outPath );
	printf( "gate: %s\n", result.verdict );
	printf( "gate: result %s\n", outPath );
	if ( result.demo[0] ) printf( "gate: demo %s\n", result.demo );
	printf( "gate: work %s\n", work );
	planFree( &pl );
	coursesFree( &all );
	return ok ? 0 : 1;
}
