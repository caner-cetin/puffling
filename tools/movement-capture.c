/* movement-capture.c — record a DeFRaG demo with the engine's own AVI capture
 * and turn it into an mp4.
 *
 * The engine records its framebuffer at an exact frame rate (no screen
 * recorder, no dropped frames, no upscaling), writes one statistics row per
 * frame and drops the AVI into the run directory. This program owns the run:
 * it parses every flag once, builds the engine cfg, spawns the client with
 * fork/exec (no shell, no extra descriptors), waits for it, then calls the
 * overlay renderer in the same process. The renderer (movement-render.c) is
 * linked in as a library because it is already a 3.5k-line unit with its own
 * history; there is no second binary and no second parser.
 *
 * Local authoring tool, same standing as the TAS scripts. Never a public
 * feature. Mac only: the renderer uses VideoToolbox and AudioToolbox.
 *
 * Build (the justfile's movement-render-bin recipe does this):
 *   cc -O2 -Wall -Wextra -o movement-capture movement-capture.c \
 *     movement-render.c -framework CoreFoundation -framework CoreVideo \
 *     -framework CoreMedia -framework CoreGraphics -framework ImageIO \
 *     -framework VideoToolbox -framework AudioToolbox
 */

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <mach-o/dyld.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "movement-render.h"

#define CAPTURE_TIMEOUT_MS 1200000

typedef struct {
	int width, height;
	int width_set, height_set;
	int fps;
	int msaa, msaa_set;
	int supersample, hdr, hidden, vertical, mute;
	int intensity;
	int fov, fov_set;
	int chase, chase_range, chase_angle;
	int miniview_camera, miniview_fov, miniview_size, miniview_draw;
	int overlay, plain, plate, sparkline;
	int no_progress, no_minimap, route_strip;
	int no_look;
	int no_base;
	int no_pipe;
	const char *look;
	const char *route;
	const char *from;
	const char *out;
	long long bitrate;
	int smooth, no_smooth;
	const char *smooth_blend;
	double smooth_value;
	int follow, no_follow;
	const char *follow_blend;
	double follow_blend_value;
	int max_yaw_rate;
	int gun, no_gun, recorded_gun;
	int avi, mjpeg, raw;
	int pipe;
	const char *pipe_command;
	const char *log;
	int run_ms;
	int frame_dump;
	long long frame_arg;
	int quiet, no_audio;
	const char *font;
	const char *stats;
	int help;
	const char *positional;
} opts_t;

static void fail( const char *fmt, ... ) {
	va_list ap;
	va_start( ap, fmt );
	fprintf( stderr, "movement-capture: " );
	vfprintf( stderr, fmt, ap );
	fprintf( stderr, "\n" );
	va_end( ap );
	exit( 1 );
}

static void usage( void ) {
	fprintf( stderr,
		"usage: movement-capture <demo.dm_68> [options]   record and encode\n"
		"       movement-capture --from <run-dir> [options]   re-encode a capture\n"
		"       movement-capture <run-dir> --frame <n> [options]   one BMP frame\n"
		"       movement-capture --pipe --stats <csv> --out <mp4>   engine pipe\n"
		"\n"
		"Capture:\n"
		"  --width <px> --height <px>         output size (1920x1080; --vertical 1080x1920)\n"
		"  --fps <n>                          capture frame rate (60; 10-125)\n"
		"  --msaa <n>                         MSAA samples (4, or 2 with --supersample)\n"
		"  --supersample --hdr                heavy capture options, off by default\n"
		"  --fov <deg>                        camera lens (first person 90, chase 65)\n"
		"  --intensity <1-3>                  r_intensity\n"
		"  --chase --chase-range <n> --chase-angle <deg>\n"
		"  --miniview-camera <n> --miniview-fov <deg> --miniview-size <pct>\n"
		"  --miniview-draw <n>                in-game minimap inset (off by default)\n"
		"  --vertical                        1080x1920\n"
		"  --hidden --show-window            run the engine window hidden (default) or shown\n"
		"  --mute                            record without sound\n"
		"  --overlay                         hide the HUD and burn the overlay\n"
		"  --route <ruler>                    course ruler for the progress bar and minimap\n"
		"  --look <name|path> --no-look       offline grade before the overlay\n"
		"  --no-base                          do not load optional base-game packs\n"
		"  --follow --no-follow --follow-blend <0-1>\n"
		"  --smooth --no-smooth --smooth-blend <0-1>\n"
		"  --gun --no-gun --recorded-gun\n"
		"  --max-yaw-rate <deg/s>\n"
		"  --plate --no-plate                 backing plates behind the readouts\n"
		"  --sparkline --no-sparkline\n"
		"  --no-progress --no-minimap --route-strip\n"
		"  --avi --mjpeg --raw                keep the AVI and skip the encode\n"
		"  --pipe --pipe-command <cmd>        stream the capture to the encoder (default)\n"
		"  --run-ms <ms>                      the run time, for the progress bar while streaming\n"
		"                                     (read from a TAS_Cansu-<course>-<ms> demo name)\n"
		"  --no-pipe                          write raw AVI parts first (about 16 GB for 47 s\n"
		"                                     at 1080p60), keep them for --from re-encodes\n"
		"  --from <run-dir>                   reuse a capture, no engine run\n"
		"  --out <dir>                        copy the AVI or write the mp4 there\n"
		"  --bitrate <bps>                    video bitrate (0 = 0.2 bits per pixel)\n"
		"\n"
		"Render:\n"
		"  --font <file.ttf> --plain --no-audio --quiet\n" );
	exit( 2 );
}

static void *xmalloc( size_t n ) {
	void *p = malloc( n ? n : 1 );
	if ( !p ) fail( "out of memory" );
	return p;
}

static char *xstrdup( const char *s ) {
	size_t n = strlen( s ) + 1;
	char *p = xmalloc( n );
	memcpy( p, s, n );
	return p;
}

static char *xasprintf( const char *fmt, ... ) {
	va_list ap, aq;
	va_start( ap, fmt );
	va_copy( aq, ap );
	int n = vsnprintf( NULL, 0, fmt, aq );
	va_end( aq );
	if ( n < 0 ) fail( "cannot format a path" );
	char *p = xmalloc( (size_t)n + 1 );
	vsnprintf( p, (size_t)n + 1, fmt, ap );
	va_end( ap );
	return p;
}

static int is_file( const char *path ) {
	struct stat sb;
	return path && stat( path, &sb ) == 0 && S_ISREG( sb.st_mode );
}

static int is_dir( const char *path ) {
	struct stat sb;
	return path && stat( path, &sb ) == 0 && S_ISDIR( sb.st_mode );
}

/* Link every pk3 in dir into dest, prefixed so the link sorts as wanted
 * (the engine loads a game directory's pk3s in name order, later wins). */
static int link_pk3s( const char *dir, const char *dest, const char *prefix ) {
	DIR *d = opendir( dir );
	struct dirent *de;
	int n = 0;
	if ( !d ) return 0;
	while ( ( de = readdir( d ) ) ) {
		size_t len = strlen( de->d_name );
		if ( len < 4 || strcasecmp( de->d_name + len - 4, ".pk3" ) ) continue;
		char *src = xasprintf( "%s/%s", dir, de->d_name );
		char *link = xasprintf( "%s/%s%s", dest, prefix, de->d_name );
		if ( symlink( src, link ) == 0 ) n++;
		free( src );
		free( link );
	}
	closedir( d );
	return n;
}

static void mkdir_p( const char *path ) {
	char tmp[PATH_MAX];
	size_t len = strlen( path );
	if ( len == 0 || len >= sizeof tmp ) fail( "bad directory path: %s", path );
	memcpy( tmp, path, len + 1 );
	for ( char *p = tmp + 1; *p; p++ ) {
		if ( *p != '/' ) continue;
		*p = 0;
		if ( mkdir( tmp, 0777 ) != 0 && errno != EEXIST )
			fail( "cannot create %s: %s", tmp, strerror( errno ) );
		*p = '/';
	}
	if ( mkdir( tmp, 0777 ) != 0 && errno != EEXIST )
		fail( "cannot create %s: %s", tmp, strerror( errno ) );
	if ( !is_dir( tmp ) ) fail( "%s is not a directory", tmp );
}

static char *resolve_path( const char *path ) {
	if ( path[0] == '/' ) return xstrdup( path );
	char cwd[PATH_MAX];
	if ( !getcwd( cwd, sizeof cwd ) ) fail( "cannot read the working directory" );
	return xasprintf( "%s/%s", cwd, path );
}

static char *sanitize_name( const char *s ) {
	char *out = xmalloc( strlen( s ) + 4 );
	size_t n = 0;
	for ( ; *s; s++ ) {
		unsigned char c = (unsigned char)*s;
		if ( isalnum( c ) || c == '_' || c == '-' ) out[n++] = (char)c;
	}
	if ( !n ) {
		out[n++] = 'r';
		out[n++] = 'u';
		out[n++] = 'n';
	}
	out[n] = 0;
	return out;
}

static int copy_file( const char *src, const char *dst ) {
	int in = open( src, O_RDONLY );
	if ( in < 0 ) return -1;
	int out = open( dst, O_WRONLY | O_CREAT | O_TRUNC, 0666 );
	if ( out < 0 ) {
		close( in );
		return -1;
	}
	char buf[1 << 16];
	int ok = 0;
	for ( ;; ) {
		ssize_t n = read( in, buf, sizeof buf );
		if ( n < 0 ) {
			if ( errno == EINTR ) continue;
			break;
		}
		if ( n == 0 ) {
			ok = 1;
			break;
		}
		ssize_t off = 0;
		while ( off < n ) {
			ssize_t w = write( out, buf + off, (size_t)( n - off ) );
			if ( w < 0 ) {
				if ( errno == EINTR ) continue;
				goto done;
			}
			off += w;
		}
	}
done:
	if ( close( out ) != 0 ) ok = 0;
	close( in );
	return ok ? 0 : -1;
}

/* A dm_68 file is a sequence of (sequence, length) headers followed by
 * length bytes, then a -1/-1 trailer. Counting them catches a truncated copy
 * before a long capture opens its window. */
static int demo_packets( const char *path ) {
	int fd = open( path, O_RDONLY );
	if ( fd < 0 ) fail( "Demo not found: %s", path );
	struct stat sb;
	if ( fstat( fd, &sb ) != 0 || sb.st_size <= 0 ) {
		close( fd );
		fail( "Demo is truncated, malformed, or missing the stoprecord trailer." );
	}
	size_t n = (size_t)sb.st_size;
	uint8_t *bytes = xmalloc( n );
	size_t got = 0;
	while ( got < n ) {
		ssize_t r = read( fd, bytes + got, n - got );
		if ( r < 0 ) {
			if ( errno == EINTR ) continue;
			break;
		}
		if ( r == 0 ) break;
		got += (size_t)r;
	}
	close( fd );
	if ( got != n ) {
		free( bytes );
		fail( "Demo is truncated, malformed, or missing the stoprecord trailer." );
	}
	size_t off = 0;
	int packets = 0;
	while ( off + 8 <= n ) {
		int32_t sequence = (int32_t)( bytes[off] | bytes[off + 1] << 8
			| bytes[off + 2] << 16 | (uint32_t)bytes[off + 3] << 24 );
		int32_t length = (int32_t)( bytes[off + 4] | bytes[off + 5] << 8
			| bytes[off + 6] << 16 | (uint32_t)bytes[off + 7] << 24 );
		off += 8;
		if ( sequence == -1 && length == -1 && off == n && packets > 1 ) {
			free( bytes );
			return packets;
		}
		if ( sequence < 0 || length < 1 || length > 49152
			|| off + (size_t)length > n ) break;
		packets++;
		off += (size_t)length;
	}
	free( bytes );
	fail( "Demo is truncated, malformed, or missing the stoprecord trailer." );
	return 0;
}

static int is_puffling_root( const char *path ) {
	char *just = xasprintf( "%s/justfile", path );
	char *tool = xasprintf( "%s/tools/movement-capture.c", path );
	int here = is_file( just ) && is_file( tool );
	free( just );
	free( tool );
	return here;
}

static char *find_root( void ) {
	const char *env = getenv( "PUFFLING_ROOT" );
	if ( env && is_dir( env ) ) return xstrdup( env );
	env = getenv( "ARENA_ROOT" );
	if ( env && is_dir( env ) ) return xstrdup( env );

	char exe[PATH_MAX];
	uint32_t size = sizeof exe;
	if ( _NSGetExecutablePath( exe, &size ) == 0 ) {
		char real[PATH_MAX];
		if ( realpath( exe, real ) ) {
			char *p = xstrdup( real );
			for ( ;; ) {
				char *slash = strrchr( p, '/' );
				if ( !slash || slash == p ) break;
				*slash = 0;
				if ( is_puffling_root( p ) ) return p;
			}
			free( p );
		}
	}

	char cwd[PATH_MAX];
	if ( getcwd( cwd, sizeof cwd ) ) {
		char *p = xstrdup( cwd );
		for ( ;; ) {
			if ( is_puffling_root( p ) ) return p;
			char *slash = strrchr( p, '/' );
			if ( !slash || slash == p ) break;
			*slash = 0;
		}
		free( p );
	}
	fail( "cannot find the puffling root; set PUFFLING_ROOT" );
	return NULL;
}

static char *self_path( void ) {
	char exe[PATH_MAX];
	uint32_t size = sizeof exe;
	if ( _NSGetExecutablePath( exe, &size ) != 0 )
		fail( "cannot locate this binary for the pipe command" );
	char real[PATH_MAX];
	if ( !realpath( exe, real ) )
		fail( "cannot resolve this binary for the pipe command" );
	return xstrdup( real );
}

/* ------------------------------------------------------------- arguments */

static int parse_int( const char *flag, const char *s, int lo, int hi ) {
	char *end = NULL;
	errno = 0;
	long v = strtol( s, &end, 10 );
	if ( errno || end == s || *end || v < lo || v > hi )
		fail( "--%s must be an integer between %d and %d.", flag, lo, hi );
	return (int)v;
}

static long long parse_ll( const char *flag, const char *s, long long lo, long long hi ) {
	char *end = NULL;
	errno = 0;
	long long v = strtoll( s, &end, 10 );
	if ( errno || end == s || *end || v < lo || v > hi )
		fail( "--%s must be an integer between %lld and %lld.", flag, lo, hi );
	return v;
}

static double parse_double( const char *flag, const char *s ) {
	char *end = NULL;
	errno = 0;
	double v = strtod( s, &end );
	if ( errno || end == s || *end )
		fail( "--%s wants a number, e.g. 0.7", flag );
	return v;
}

static const char *take_value( const char *name, const char *inline_value,
	int *i, int argc, char **argv ) {
	if ( inline_value ) return inline_value;
	if ( *i + 1 >= argc ) fail( "--%s wants a value.", name + 2 );
	return argv[++*i];
}

static void parse_args( int argc, char **argv, opts_t *o ) {
	for ( int i = 1; i < argc; i++ ) {
		const char *arg = argv[i];
		if ( strncmp( arg, "--", 2 ) != 0 ) {
			if ( !o->positional ) o->positional = arg;
			continue;
		}
		char namebuf[64];
		const char *name = arg;
		const char *eq = strchr( arg, '=' );
		const char *inline_value = NULL;
		if ( eq ) {
			size_t n = (size_t)( eq - arg );
			if ( n >= sizeof namebuf ) fail( "unknown option %s", arg );
			memcpy( namebuf, arg, n );
			namebuf[n] = 0;
			name = namebuf;
			inline_value = eq + 1;
		}
#define BOOL( flag, stmt ) \
		if ( !strcmp( name, flag ) ) { \
			if ( inline_value ) fail( "%s does not take a value.", flag ); \
			stmt; \
			continue; \
		}
#define STR( flag, field ) \
		if ( !strcmp( name, flag ) ) { \
			field = take_value( name, inline_value, &i, argc, argv ); \
			continue; \
		}
		BOOL( "--help", o->help = 1 )
		BOOL( "--quiet", o->quiet = 1 )
		BOOL( "--plain", o->plain = 1 )
		BOOL( "--supersample", o->supersample = 1 )
		BOOL( "--hdr", o->hdr = 1 )
		BOOL( "--hidden", o->hidden = 1 )
		BOOL( "--show-window", o->hidden = 0 )
		BOOL( "--vertical", o->vertical = 1 )
		BOOL( "--mute", o->mute = 1 )
		BOOL( "--chase", o->chase = 1 )
		BOOL( "--overlay", o->overlay = 1 )
		BOOL( "--plate", o->plate = 1 )
		BOOL( "--no-plate", o->plate = 0 )
		BOOL( "--sparkline", o->sparkline = 1 )
		BOOL( "--no-sparkline", o->sparkline = 0 )
		BOOL( "--no-progress", o->no_progress = 1 )
		BOOL( "--no-minimap", o->no_minimap = 1 )
		BOOL( "--route-strip", o->route_strip = 1 )
		BOOL( "--no-look", o->no_look = 1 )
		BOOL( "--no-base", o->no_base = 1 )
		BOOL( "--no-pipe", o->no_pipe = 1 )
		BOOL( "--smooth", o->smooth = 1 )
		BOOL( "--no-smooth", o->no_smooth = 1 )
		BOOL( "--follow", o->follow = 1 )
		BOOL( "--no-follow", o->no_follow = 1 )
		BOOL( "--gun", o->gun = 1 )
		BOOL( "--no-gun", o->no_gun = 1 )
		BOOL( "--recorded-gun", o->recorded_gun = 1 )
		BOOL( "--avi", o->avi = 1 )
		BOOL( "--mjpeg", o->mjpeg = 1 )
		BOOL( "--raw", o->raw = 1 )
		BOOL( "--pipe", o->pipe = 1 )
		BOOL( "--no-audio", o->no_audio = 1 )

		if ( !strcmp( name, "--width" ) ) {
			o->width = parse_int( "width", take_value( name, inline_value, &i, argc, argv ), 320, 7680 );
			o->width_set = 1;
			continue;
		}
		if ( !strcmp( name, "--height" ) ) {
			o->height = parse_int( "height", take_value( name, inline_value, &i, argc, argv ), 240, 4320 );
			o->height_set = 1;
			continue;
		}
		if ( !strcmp( name, "--fps" ) ) {
			o->fps = parse_int( "fps", take_value( name, inline_value, &i, argc, argv ), 10, 125 );
			continue;
		}
		if ( !strcmp( name, "--msaa" ) ) {
			o->msaa = parse_int( "msaa", take_value( name, inline_value, &i, argc, argv ), 0, 8 );
			o->msaa_set = 1;
			continue;
		}
		if ( !strcmp( name, "--intensity" ) ) {
			o->intensity = parse_int( "intensity", take_value( name, inline_value, &i, argc, argv ), 1, 3 );
			continue;
		}
		if ( !strcmp( name, "--fov" ) ) {
			o->fov = parse_int( "fov", take_value( name, inline_value, &i, argc, argv ), 30, 140 );
			o->fov_set = 1;
			continue;
		}
		if ( !strcmp( name, "--chase-range" ) ) {
			o->chase_range = parse_int( "chase-range", take_value( name, inline_value, &i, argc, argv ), 20, 300 );
			continue;
		}
		if ( !strcmp( name, "--chase-angle" ) ) {
			o->chase_angle = parse_int( "chase-angle", take_value( name, inline_value, &i, argc, argv ), -180, 180 );
			continue;
		}
		if ( !strcmp( name, "--miniview-camera" ) ) {
			o->miniview_camera = parse_int( "miniview-camera", take_value( name, inline_value, &i, argc, argv ), 0, 12 );
			continue;
		}
		if ( !strcmp( name, "--miniview-fov" ) ) {
			o->miniview_fov = parse_int( "miniview-fov", take_value( name, inline_value, &i, argc, argv ), 5, 250 );
			continue;
		}
		if ( !strcmp( name, "--miniview-size" ) ) {
			o->miniview_size = parse_int( "miniview-size", take_value( name, inline_value, &i, argc, argv ), 5, 75 );
			continue;
		}
		if ( !strcmp( name, "--miniview-draw" ) ) {
			o->miniview_draw = parse_int( "miniview-draw", take_value( name, inline_value, &i, argc, argv ), 0, 8 );
			continue;
		}
		if ( !strcmp( name, "--max-yaw-rate" ) ) {
			o->max_yaw_rate = parse_int( "max-yaw-rate", take_value( name, inline_value, &i, argc, argv ), 0, 2000 );
			continue;
		}
		if ( !strcmp( name, "--run-ms" ) ) {
			o->run_ms = parse_int( "run-ms", take_value( name, inline_value, &i, argc, argv ), 1, 3600000 );
			continue;
		}
		if ( !strcmp( name, "--bitrate" ) ) {
			o->bitrate = parse_ll( "bitrate", take_value( name, inline_value, &i, argc, argv ), 100000, 200000000 );
			continue;
		}
		if ( !strcmp( name, "--frame" ) ) {
			o->frame_dump = 1;
			o->frame_arg = parse_ll( "frame", take_value( name, inline_value, &i, argc, argv ), 0, 100000000 );
			continue;
		}
		STR( "--look", o->look )
		STR( "--route", o->route )
		STR( "--from", o->from )
		STR( "--out", o->out )
		STR( "--pipe-command", o->pipe_command )
		STR( "--smooth-blend", o->smooth_blend )
		STR( "--follow-blend", o->follow_blend )
		STR( "--font", o->font )
		STR( "--stats", o->stats )
		STR( "--log", o->log )
#undef BOOL
#undef STR
		fail( "unknown option %s", arg );
	}
}

/* --------------------------------------------------------- capture setup */

static int has_demo_extension( const char *path ) {
	const char *dot = strrchr( path, '.' );
	if ( !dot || strncmp( dot, ".dm_", 4 ) != 0 || !dot[4] ) return 0;
	for ( const char *p = dot + 4; *p; p++ )
		if ( !isdigit( (unsigned char)*p ) ) return 0;
	return 1;
}

static char *demo_name( const char *path ) {
	const char *base = strrchr( path, '/' );
	base = base ? base + 1 : path;
	const char *dot = strrchr( base, '.' );
	size_t n = dot ? (size_t)( dot - base ) : strlen( base );
	char *stem = xmalloc( n + 1 );
	memcpy( stem, base, n );
	stem[n] = 0;
	char *name = sanitize_name( stem );
	free( stem );
	return name;
}

static int name_cmp( const void *a, const void *b ) {
	return strcmp( *(const char *const *)a, *(const char *const *)b );
}

/* The capture's first AVI names the clip. Old runs may hold several. */
static char *avi_name( const char *videos_dir, char *avi_path, size_t cap ) {
	DIR *d = opendir( videos_dir );
	if ( !d ) fail( "No AVI in %s; the run directory holds no capture.", videos_dir );
	char **names = NULL;
	size_t n = 0, c = 0;
	struct dirent *de;
	while ( ( de = readdir( d ) ) ) {
		size_t len = strlen( de->d_name );
		if ( len < 5 || strcmp( de->d_name + len - 4, ".avi" ) != 0 ) continue;
		if ( n == c ) {
			c = c ? c * 2 : 8;
			names = realloc( names, c * sizeof *names );
			if ( !names ) fail( "out of memory" );
		}
		names[n++] = xstrdup( de->d_name );
	}
	closedir( d );
	if ( !n ) fail( "No AVI in %s; the run directory holds no capture.", videos_dir );
	qsort( names, n, sizeof *names, name_cmp );
	size_t len = strlen( names[0] );
	names[0][len - 4] = 0;
	snprintf( avi_path, cap, "%s/%s.avi", videos_dir, names[0] );
	char *name = sanitize_name( names[0] );
	for ( size_t i = 0; i < n; i++ ) free( names[i] );
	free( names );
	return name;
}

static int ends_with( const char *s, const char *suffix ) {
	size_t n = strlen( s ), m = strlen( suffix );
	return n >= m && strcmp( s + n - m, suffix ) == 0;
}

static void write_capture_cfg( const char *path, const opts_t *o, const char *name,
	int raw_frames, int force_railgun, int fov, const char *pipe_command ) {
	FILE *f = fopen( path, "w" );
	if ( !f ) fail( "cannot write %s: %s", path, strerror( errno ) );
	fprintf( f, "%s", "set sv_pure 0\n" );
	fprintf( f, "%s", "set cl_tasScript \"\"\n" );
	fprintf( f, "%s", "set com_maxfps 125\n" );
	fprintf( f, "%s", "set com_busyWait -1\n" );
	fprintf( f, "set cg_fov %d\n", fov );
	fprintf( f, "set cg_drawGun %d\n", o->gun && !o->no_gun ? 1 : 0 );
	fprintf( f, "set cl_demoForceWeapon %d\n", force_railgun ? 7 : 0 );
	fprintf( f, "%s", "set cg_lagometer 0\n" );
	fprintf( f, "%s", "set model \"samus/default\"\n" );
	fprintf( f, "%s", "set headmodel \"samus/default\"\n" );
	fprintf( f, "%s", "set team_model \"samus/default\"\n" );
	fprintf( f, "%s", "set team_headmodel \"samus/default\"\n" );
	fprintf( f, "%s", "set cg_forceModel 1\n" );
	fprintf( f, "%s", "set cg_thirdPerson 0\n" );
	fprintf( f, "%s", "set df_demos_ReplayMode 0\n" );
	fprintf( f, "%s", "set df_demos_CameraMode 0\n" );
	fprintf( f, "set cg_thirdPersonRange %d\n", o->chase_range );
	fprintf( f, "set df_ghosts_MiniviewDraw %d\n", o->miniview_draw );
	fprintf( f, "set df_ghosts_MiniviewCameraMode %d\n", o->miniview_camera );
	fprintf( f, "set df_ghosts_MiniviewFOV %d\n", o->miniview_fov );
	fprintf( f, "set df_ghosts_MiniviewSize %d\n", o->miniview_size );
	fprintf( f, "%s", "set df_ghosts_MiniviewDrawGun 0\n" );
	fprintf( f, "%s", "set df_drawSpeed 1\n" );
	fprintf( f, "%s", "set df_drawBesttime 1\n" );
	fprintf( f, "%s", "set df_chs0_Draw 1\n" );
	fprintf( f, "set cl_aviFrameRate %d\n", o->fps );
	fprintf( f, "set cl_aviMotionJpeg %d\n", raw_frames ? 0 : 1 );
	fprintf( f, "%s", "set r_textureMode \"GL_LINEAR_MIPMAP_LINEAR\"\n" );
	if ( o->hdr ) fprintf( f, "%s", "set r_hdr 1\n" );
	fprintf( f, "%s", "set cl_captureStats 1\n" );
	if ( o->smooth && !o->no_smooth )
		fprintf( f, "set cl_demoViewSmooth %.15g\n", o->smooth_value );
	if ( o->follow && !o->no_follow ) {
		fprintf( f, "set cl_demoViewFollow %.15g\n", o->follow_blend_value );
		fprintf( f, "%s", "set cl_demoViewFollowMinSpeed 100\n" );
	}
	fprintf( f, "set cl_demoViewMaxRate %d\n", o->max_yaw_rate );
	if ( o->chase ) {
		fprintf( f, "%s", "set cg_thirdPerson 1\n" );
		fprintf( f, "set cg_thirdPersonRange %d\n", o->chase_range );
		fprintf( f, "set cg_thirdPersonAngle %d\n", o->chase_angle );
		fprintf( f, "%s", "set df_ghosts_MiniviewCameraMode 1\n" );
	}
	if ( o->overlay ) {
		fprintf( f, "%s", "set cg_draw2D 0\n" );
		/* the client draws console notify lines itself, past cg_draw2D:
		 * the finish print sat under the overlay's progress bar */
		fprintf( f, "%s", "set con_notifytime 0\n" );
		fprintf( f, "%s", "set cg_drawCrosshair 0\n" );
		fprintf( f, "%s", "set df_drawSpeed 0\n" );
		fprintf( f, "%s", "set df_drawBesttime 0\n" );
		fprintf( f, "%s", "set df_chs0_Draw 0\n" );
	}
	fprintf( f, "%s", "set nextdemo \"stopvideo; quit\"\n" );
	if ( pipe_command )
		fprintf( f, "set cl_aviPipeCommand \"%s\"\n", pipe_command );
	fprintf( f, "%s", "demo capture\n" );
	fprintf( f, "%s %s", pipe_command ? "video-pipe" : "video", name );
	if ( fclose( f ) != 0 ) fail( "failed while writing %s", path );
}

/* ------------------------------------------------------------ engine run */

static volatile sig_atomic_t g_signal;

static void handle_signal( int sig ) {
	g_signal = sig;
}

static int run_engine( const char *engine, char *const argv[], const char *log_path ) {
	signal( SIGINT, handle_signal );
	signal( SIGTERM, handle_signal );
	g_signal = 0;

	pid_t pid = fork();
	if ( pid < 0 ) fail( "cannot fork: %s", strerror( errno ) );
	if ( pid == 0 ) {
		signal( SIGINT, SIG_DFL );
		signal( SIGTERM, SIG_DFL );
		int fd = open( log_path, O_WRONLY | O_CREAT | O_TRUNC, 0644 );
		if ( fd >= 0 ) {
			dup2( fd, 1 );
			dup2( fd, 2 );
			if ( fd > 2 ) close( fd );
		}
		int null = open( "/dev/null", O_RDONLY );
		if ( null >= 0 ) {
			dup2( null, 0 );
			if ( null > 0 ) close( null );
		}
		if ( strchr( engine, '/' ) )
			execv( engine, argv );
		else
			execvp( engine, argv );
		fprintf( stderr, "cannot run %s: %s\n", engine, strerror( errno ) );
		_exit( 127 );
	}

	int status = 0;
	int forwarded = 0, timed_out = 0;
	struct timespec start, now;
	clock_gettime( CLOCK_MONOTONIC, &start );
	for ( ;; ) {
		pid_t r = waitpid( pid, &status, WNOHANG );
		if ( r == pid ) break;
		if ( r < 0 && errno != EINTR ) {
			fail( "waitpid: %s", strerror( errno ) );
		}
		if ( g_signal && !forwarded ) {
			kill( pid, SIGTERM );
			forwarded = 1;
			signal( g_signal, SIG_DFL );
		}
		clock_gettime( CLOCK_MONOTONIC, &now );
		long long elapsed = ( now.tv_sec - start.tv_sec ) * 1000LL
			+ ( now.tv_nsec - start.tv_nsec ) / 1000000;
		if ( elapsed > CAPTURE_TIMEOUT_MS && !timed_out ) {
			kill( pid, SIGTERM );
			timed_out = 1;
		}
		struct timespec nap = { 0, 20 * 1000 * 1000 };
		nanosleep( &nap, NULL );
	}
	signal( SIGINT, SIG_DFL );
	signal( SIGTERM, SIG_DFL );
	if ( timed_out ) fprintf( stderr, "movement-capture: capture timed out; stopped the engine\n" );
	if ( WIFEXITED( status ) ) return WEXITSTATUS( status );
	if ( WIFSIGNALED( status ) ) return 128 + WTERMSIG( status );
	return 0;
}

/* --------------------------------------------------------------- render */

typedef struct {
	char *p;
	size_t len, cap;
} sb_t;

static void sb_add( sb_t *b, const char *fmt, ... ) {
	va_list ap, aq;
	va_start( ap, fmt );
	va_copy( aq, ap );
	int n = vsnprintf( NULL, 0, fmt, aq );
	va_end( aq );
	if ( n < 0 ) fail( "cannot format the pipe command" );
	if ( b->len + (size_t)n + 1 > b->cap ) {
		size_t cap = b->cap ? b->cap : 256;
		while ( cap < b->len + (size_t)n + 1 ) cap *= 2;
		char *p = realloc( b->p, cap );
		if ( !p ) fail( "out of memory" );
		b->p = p;
		b->cap = cap;
	}
	vsnprintf( b->p + b->len, b->cap - b->len, fmt, ap );
	va_end( ap );
	b->len += (size_t)n;
}

static void sb_quote( sb_t *b, const char *s ) {
	sb_add( b, "\"" );
	for ( ; *s; s++ ) {
		if ( *s == '"' || *s == '\\' || *s == '$' || *s == '`' )
			sb_add( b, "\\" );
		sb_add( b, "%c", *s );
	}
	sb_add( b, "\"" );
}

static void sb_arg( sb_t *b, const char *s ) {
	if ( b->len ) sb_add( b, " " );
	sb_quote( b, s );
}

static void sb_arg_int( sb_t *b, long long v ) {
	if ( b->len ) sb_add( b, " " );
	sb_add( b, "%lld", v );
}

static char *pipe_command( const opts_t *o, const char *stats, const char *out,
	const char *route, const char *look, const char *font, const char *log ) {
	char *self = self_path();
	sb_t b = { 0 };
	sb_arg( &b, self );
	sb_arg( &b, "--pipe" );
	sb_arg( &b, "--stats" );
	sb_arg( &b, stats );
	sb_arg( &b, "--out" );
	sb_arg( &b, out );
	if ( log ) {
		sb_arg( &b, "--log" );
		sb_arg( &b, log );
	}
	if ( o->run_ms > 0 ) {
		sb_arg( &b, "--run-ms" );
		sb_arg_int( &b, o->run_ms );
	}
	if ( o->plain || !o->overlay ) sb_arg( &b, "--plain" );
	if ( !o->plate ) sb_arg( &b, "--no-plate" );
	if ( !o->sparkline ) sb_arg( &b, "--no-sparkline" );
	if ( o->no_progress ) sb_arg( &b, "--no-progress" );
	if ( o->no_minimap ) sb_arg( &b, "--no-minimap" );
	if ( o->route_strip ) sb_arg( &b, "--route-strip" );
	if ( route ) {
		sb_arg( &b, "--route" );
		sb_arg( &b, route );
	}
	if ( look ) {
		sb_arg( &b, "--look" );
		sb_arg( &b, look );
	}
	if ( o->bitrate ) {
		sb_arg( &b, "--bitrate" );
		sb_arg_int( &b, o->bitrate );
	}
	if ( font ) {
		sb_arg( &b, "--font" );
		sb_arg( &b, font );
	}
	if ( o->no_audio ) sb_arg( &b, "--no-audio" );
	free( self );
	return b.p;
}

static void fill_render( render_opts_t *r, const opts_t *o, const char *run_dir,
	const char *out, const char *font, const char *look, const char *route,
	int plain ) {
	memset( r, 0, sizeof *r );
	r->run_dir = run_dir;
	r->stats = o->stats;
	r->out = out;
	r->font = font;
	r->route = route;
	r->look = look;
	r->bitrate = o->bitrate;
	r->plain = plain;
	r->quiet = o->quiet;
	r->plate = o->plate;
	r->sparkline = o->sparkline;
	r->progress = !o->no_progress;
	r->minimap = !o->no_minimap;
	r->route_strip = o->route_strip;
	r->want_audio = !o->no_audio;
	r->frame_dump = o->frame_dump;
	r->frame_arg = o->frame_arg;
	r->pipe_in = o->pipe && o->stats;
	r->log = o->log;
	r->run_ms = o->run_ms;
}

/* ------------------------------------------------------------------ main */

int main( int argc, char **argv ) {
	opts_t o;
	memset( &o, 0, sizeof o );
	o.hidden = 1;
	o.plate = 1;
	o.sparkline = 1;
	o.smooth = 1;
	o.follow = 1;
	o.gun = 1;
	o.intensity = 1;
	o.chase_range = 80;
	o.chase_angle = 0;
	o.miniview_camera = 3;
	o.miniview_fov = 110;
	o.miniview_size = 28;
	o.max_yaw_rate = 360;
	o.follow_blend = "0.7";
	o.frame_arg = -1;

	parse_args( argc, argv, &o );
	if ( o.help ) usage();

	/* A flag is either a renderer invocation with a run directory and no
	 * statistics path, or the engine's pipe child (statistics path), or a
	 * capture. The positional tells the first two apart. */
	int render_only = o.frame_dump;
	int pipe_render = o.pipe && !render_only
		&& ( o.stats || !o.positional );
	if ( o.from && !render_only ) pipe_render = 0;
	if ( pipe_render && !o.stats )
		fail( "--pipe needs the capture's --stats <csv>; the engine supplies it" );
	if ( pipe_render && !o.out )
		fail( "--pipe needs --out <mp4>; the engine supplies it" );

	if ( !render_only && !pipe_render && !o.from && !o.positional )
		fail( "Pass a demo (just movement-capture <demo.dm_68> [--vertical --chase]) "
			"or a run directory to re-encode (--from <run-dir>)." );
	/* Stream to the encoder by default. Raw AVI parts cost about 16 GB for
	 * a 47 s demo at 1080p60 and filled the disk mid-capture; the demo is
	 * deterministic, so it is the re-encode source, not the parts. */
	if ( !render_only && !pipe_render && !o.from && !o.no_pipe && !o.avi && !o.mjpeg && !o.raw )
		o.pipe = 1;

	if ( !o.width_set ) o.width = o.vertical ? 1080 : 1920;
	if ( !o.height_set ) o.height = o.vertical ? 1920 : 1080;
	if ( !o.fov_set ) o.fov = o.chase ? 65 : ( o.vertical ? 80 : 90 );
	if ( !o.msaa_set ) o.msaa = o.supersample ? 2 : 4;
	if ( !o.fps ) o.fps = 60;
	if ( o.follow && !o.no_follow ) {
		o.follow_blend_value = o.follow_blend ? parse_double( "follow-blend", o.follow_blend ) : 0.7;
		if ( o.follow_blend_value < 0 || o.follow_blend_value > 1 )
			fail( "--follow-blend wants a number between 0 and 1, e.g. 0.7" );
	} else {
		o.follow_blend_value = 0;
	}
	if ( o.smooth && !o.no_smooth ) {
		o.smooth_value = o.smooth_blend ? parse_double( "smooth-blend", o.smooth_blend ) : 0.35;
		if ( !( o.smooth_value > 0 && o.smooth_value < 1 ) )
			fail( "--smooth-blend wants a blend in (0, 1), e.g. --smooth-blend 0.35" );
	} else {
		o.smooth_value = -1;
	}

	char *root = find_root();
	char *route_path = NULL;
	if ( o.route ) {
		route_path = resolve_path( o.route );
		if ( !is_file( route_path ) ) fail( "Route not found: %s", route_path );
	}

	/* ---- renderer-only modes: one composited frame, or the engine pipe */
	if ( render_only || pipe_render ) {
		render_opts_t r;
		char *run_dir = NULL;
		if ( render_only ) {
			if ( !o.positional ) fail( "--frame wants a run directory" );
			run_dir = resolve_path( o.positional );
			if ( !is_dir( run_dir ) ) fail( "no such run directory: %s", run_dir );
		}
		fill_render( &r, &o, run_dir, o.out, o.font, o.look, route_path, o.plain );
		return render_run( &r );
	}

	/* ---- re-encode a saved capture */
	if ( o.from ) {
		char *work = resolve_path( o.from );
		char *videos = xasprintf( "%s/defrag/videos", work );
		char *stats = xasprintf( "%s/defrag/capture-stats.csv", work );
		if ( !is_dir( work ) ) fail( "no such run directory: %s", work );
		if ( !is_file( stats ) )
			fail( "--from needs a previous run directory with its capture-stats.csv." );
		char avi_path[PATH_MAX];
		char *name = avi_name( videos, avi_path, sizeof avi_path );
		printf( "Re-encoding the capture in %s; the engine does not run again.\n", work );

		char *look_path = NULL;
		if ( !o.no_look ) {
			const char *want = o.look ? o.look : ( o.overlay && !o.pipe ? "clean" : NULL );
			if ( want ) {
				char *looks_dir = xasprintf( "%s/tools/looks", root );
				if ( want[0] == '/' || strchr( want, '/' ) ) {
					look_path = resolve_path( want );
				} else {
					char *file = ends_with( want, ".look" ) ? xstrdup( want )
						: xasprintf( "%s.look", want );
					look_path = xasprintf( "%s/%s", looks_dir, file );
					free( file );
				}
				free( looks_dir );
				if ( !is_file( look_path ) )
					fail( "Look not found: %s. Presets live in tools/looks/.", look_path );
			}
		}

		const char *font = o.font;
		if ( !font ) {
			char *bundled = xasprintf( "%s/tools/fonts/movement-capture-font.ttf", root );
			if ( is_file( bundled ) ) font = bundled;
			else free( bundled );
		}
		char *out_path = NULL;
		if ( o.out ) {
			char *dir = resolve_path( o.out );
			mkdir_p( dir );
			out_path = xasprintf( "%s/%s-%dx%d.mp4", dir, name, o.width, o.height );
			free( dir );
		}
		render_opts_t r;
		fill_render( &r, &o, work, out_path, font, look_path, route_path, !o.overlay );
		free( videos );
		free( stats );
		return render_run( &r );
	}

	/* ---- a new capture */
	char *demo_path = resolve_path( o.positional );
	if ( !has_demo_extension( demo_path ) )
		fail( "Capture needs a .dm_<protocol> demo file." );
	demo_packets( demo_path );
	char *name = demo_name( demo_path );
	/* A streamed capture only learns the run time at the finish, and the
	 * timer-driven progress bar needs it from the first frame. Exported
	 * TAS demos carry it in their name: TAS_Cansu-<course>-<ms>. */
	if ( o.run_ms <= 0 ) {
		const char *base = strrchr( demo_path, '/' );
		base = base ? base + 1 : demo_path;
		const char *dash = strrchr( base, '-' );
		if ( !strncmp( base, "TAS_Cansu-", 10 ) && dash && isdigit( (unsigned char)dash[1] ) ) {
			int ms = atoi( dash + 1 );
			if ( ms > 0 && ms < 3600000 ) o.run_ms = ms;
		}
	}
	const char *ext = strrchr( o.positional, '.' );

	const char *gamedata = getenv( "PUFFLING_GAMEDATA" );
	char *movement_data = gamedata && *gamedata
		? xasprintf( "%s/current", gamedata )
		: xasprintf( "%s/gamedata/movement/current", root );
	char *core_pk3 = xasprintf( "%s/defrag/core.pk3", movement_data );
	if ( !is_file( core_pk3 ) )
		fail( "Prepare movement data first (PUFFLING_GAMEDATA, default gamedata/movement)" );
	free( core_pk3 );

	char *engine = getenv( "TAS_ENGINE" ) ? xstrdup( getenv( "TAS_ENGINE" ) )
		: xasprintf( "%s/build/odfe/quake3e.aarch64.app/Contents/MacOS/quake3e.aarch64", root );
	if ( access( engine, X_OK ) != 0 )
		fail( "Build the native client first: just tas-client (looked for %s; TAS_ENGINE overrides it)", engine );

	char *work_root = xasprintf( "%s/build/capture", root );
	mkdir_p( work_root );
	char *work = xasprintf( "%s/run-XXXXXX", work_root );
	if ( !mkdtemp( work ) ) fail( "cannot create a run directory under %s: %s", work_root, strerror( errno ) );
	char *game = xasprintf( "%s/defrag", work );
	char *demos = xasprintf( "%s/demos", game );
	mkdir_p( demos );

	char *capture_demo = xasprintf( "%s/capture%s", demos, ext );
	if ( copy_file( demo_path, capture_demo ) != 0 )
		fail( "cannot copy the demo to %s: %s", capture_demo, strerror( errno ) );
	char *samus = xasprintf( "%s/gamedata/characters/md3-samus.pk3", root );
	if ( is_file( samus ) ) {
		char *link = xasprintf( "%s/zz-char-samus.pk3", game );
		if ( symlink( samus, link ) != 0 && errno != EEXIST )
			fail( "cannot link %s: %s", link, strerror( errno ) );
		free( link );
	}
	free( samus );

	/* The prepared movement data holds only what the site's courses need:
	 * a map dropped in as its own pk3 (kragle-funrun) names stock Quake 3
	 * textures that no pack there carries, and renders as the engine's
	 * default grid. OpenArena under the same names, with the Q3MIN GPL
	 * replacements below it, become the base game in this run's home:
	 * below the mod, so they only fill what defrag lacks. */
	int have_base = 0;
	char *retail_pak = xasprintf( "%s/baseq3/pak0.pk3", movement_data );
	int have_retail_base = !o.no_base && is_file( retail_pak );
	free( retail_pak );
	if ( have_retail_base ) {
		/* Match the gate's local game data. Replacement shaders can change
		 * fog and other surfaces even when all map textures are present. */
		fprintf( stderr, "movement-capture: base game from %s/baseq3\n", movement_data );
	} else if ( !o.no_base ) {
		char *base_data = xasprintf( "%s/../gamedata", root );
		char *oa = xasprintf( "%s/baseoa", base_data );
		char *compat = xasprintf( "%s/compat", base_data );
		char *base = xasprintf( "%s/baseoa", work );
		if ( is_dir( oa ) ) {
			mkdir_p( base );
			int n = link_pk3s( compat, base, "000-compat-" );
			n += link_pk3s( oa, base, "" );
			have_base = n > 0;
			/* tools/capture-compat.shader: aliases for stock names that
			 * OpenArena lacks (kragle's sky), loose under base/scripts */
			char *shader = xasprintf( "%s/tools/capture-compat.shader", root );
			if ( have_base && is_file( shader ) ) {
				char *scripts = xasprintf( "%s/scripts", base );
				char *link = xasprintf( "%s/capture-compat.shader", scripts );
				mkdir_p( scripts );
				if ( symlink( shader, link ) != 0 && errno != EEXIST )
					fail( "cannot link %s: %s", link, strerror( errno ) );
				free( scripts );
				free( link );
			}
			free( shader );
			fprintf( stderr, "movement-capture: base game from %s (%d pk3s)\n", base_data, n );
		}
		free( base_data );
		free( oa );
		free( compat );
		free( base );
	}

	char *videos = xasprintf( "%s/videos", game );
	mkdir_p( videos );
	char *out_mp4 = xasprintf( "%s/%s.mp4", videos, name );

	char *look_path = NULL;
	if ( !o.no_look ) {
		/* In pipe mode the look runs inside the recording loop; a slow
		 * preset only slows the capture, the engine waits for the pipe */
		const char *want = o.look ? o.look : ( o.overlay ? "clean" : NULL );
		if ( want ) {
			char *looks_dir = xasprintf( "%s/tools/looks", root );
			if ( want[0] == '/' || strchr( want, '/' ) ) {
				look_path = resolve_path( want );
			} else {
				char *file = ends_with( want, ".look" ) ? xstrdup( want )
					: xasprintf( "%s.look", want );
				look_path = xasprintf( "%s/%s", looks_dir, file );
				free( file );
			}
			free( looks_dir );
			if ( !is_file( look_path ) )
				fail( "Look not found: %s. Presets live in tools/looks/.", look_path );
		}
	}

	const char *font = o.font;
	if ( !font ) {
		char *bundled = xasprintf( "%s/tools/fonts/movement-capture-font.ttf", root );
		if ( is_file( bundled ) ) font = bundled;
		else free( bundled );
	}

	long long pixels = (long long)o.width * o.height * o.fps;
	int raw_frames = o.raw ? 1 : o.mjpeg ? 0 : pixels > 28000000;
	int force_railgun = o.gun && !o.no_gun && !o.recorded_gun;

	char *stats_path = xasprintf( "%s/capture-stats.csv", game );
	char *cfg_path = xasprintf( "%s/capture.cfg", game );
	char *log_path = xasprintf( "%s/native.log", work );
	char *pipe_cmd = o.pipe_command ? xstrdup( o.pipe_command ) : NULL;
	if ( o.pipe && !pipe_cmd )
		pipe_cmd = pipe_command( &o, stats_path, out_mp4, route_path, look_path, font, log_path );

	write_capture_cfg( cfg_path, &o, name, raw_frames, force_railgun, o.fov, pipe_cmd );

	const char *args[96];
	int n = 0;
#define ARG( x ) do { if ( n >= (int)( sizeof args / sizeof *args ) ) fail( "too many engine arguments" ); args[n++] = (x); } while ( 0 )
	char width_s[16], height_s[16], intensity_s[16], msaa_s[16];
	snprintf( width_s, sizeof width_s, "%d", o.width );
	snprintf( height_s, sizeof height_s, "%d", o.height );
	snprintf( intensity_s, sizeof intensity_s, "%d", o.intensity );
	snprintf( msaa_s, sizeof msaa_s, "%d", o.msaa );

	ARG( engine );
	ARG( "+set" ); ARG( "fs_basepath" ); ARG( movement_data );
	ARG( "+set" ); ARG( "fs_homepath" ); ARG( work );
	ARG( "+set" ); ARG( "fs_basegame" ); ARG( have_retail_base ? "baseq3" : have_base ? "baseoa" : "defrag" );
	ARG( "+set" ); ARG( "fs_game" ); ARG( "defrag" );
	ARG( "+set" ); ARG( "net_enabled" ); ARG( "0" );
	ARG( "+set" ); ARG( "cl_renderer" ); ARG( "opengl" );
	ARG( "+set" ); ARG( "logfile" ); ARG( "2" );
	if ( o.hidden ) {
		ARG( "+set" ); ARG( "vid_hidden" ); ARG( "1" );
	}
	if ( o.mute ) {
		ARG( "+set" ); ARG( "s_initsound" ); ARG( "0" );
	} else {
		ARG( "+set" ); ARG( "s_initsound" ); ARG( "1" );
		ARG( "+set" ); ARG( "s_useOpenAL" ); ARG( "0" );
		ARG( "+set" ); ARG( "s_sdlSpeed" ); ARG( "44100" );
	}
	ARG( "+set" ); ARG( "r_mode" ); ARG( "-1" );
	ARG( "+set" ); ARG( "r_customwidth" ); ARG( width_s );
	ARG( "+set" ); ARG( "r_customheight" ); ARG( height_s );
	ARG( "+set" ); ARG( "r_fullscreen" ); ARG( "0" );
	ARG( "+set" ); ARG( "r_picmip" ); ARG( "0" );
	ARG( "+set" ); ARG( "r_intensity" ); ARG( intensity_s );
	ARG( "+set" ); ARG( "r_lodCurveError" ); ARG( "10000" );
	ARG( "+set" ); ARG( "r_ext_texture_filter_anisotropic" ); ARG( "1" );
	ARG( "+set" ); ARG( "r_ext_max_anisotropy" ); ARG( "16" );
	ARG( "+set" ); ARG( "r_fbo" ); ARG( "1" );
	if ( o.supersample ) {
		ARG( "+set" ); ARG( "r_ext_supersample" ); ARG( "1" );
	}
	ARG( "+set" ); ARG( "r_ext_multisample" ); ARG( msaa_s );
	ARG( "+exec" ); ARG( "capture.cfg" );
#undef ARG
	if ( n >= (int)( sizeof args / sizeof *args ) ) fail( "too many engine arguments" );
	args[n] = NULL;

	int commands = 0;
	for ( int k = 0; k < n; k++ )
		if ( args[k][0] == '+' ) commands++;
	if ( commands >= 32 )
		fail( "The engine drops every command-line command past the 32nd. "
			"Move more cvars into capture.cfg." );

	char follow[64] = "";
	if ( o.follow && !o.no_follow )
		snprintf( follow, sizeof follow, ", follow %.15g", o.follow_blend_value );
	const char *look_base = "";
	if ( look_path && !o.avi ) {
		const char *slash = strrchr( look_path, '/' );
		look_base = slash ? slash + 1 : look_path;
	}
	printf( "Capturing %s at %dx%d, %d fps.\n", o.positional, o.width, o.height, o.fps );
	printf( "  %s%s%s, %s, MSAA %d%s%s%s%s.\n",
		o.chase ? "chase" : "first person",
		follow,
		o.gun && !o.no_gun ? ( force_railgun ? ", railgun" : ", recorded gun" ) : ", no gun",
		o.supersample ? "2x supersample" : "no supersample",
		o.msaa,
		o.hdr ? ", HDR" : "",
		o.hidden ? ", hidden window" : ", window shown",
		look_path && !o.avi ? ", look " : "", look_base );

	fflush( stdout );
	fflush( stderr );
	int exit_code = run_engine( engine, (char *const *)args, log_path );

	if ( o.pipe ) {
		if ( exit_code != 0 )
			fail( "Capture failed (exit %d). Inspect %s.", exit_code, log_path );
		if ( !is_file( out_mp4 ) )
			fail( "The encoder wrote no %s. Inspect %s.", out_mp4, log_path );
		printf( "Wrote %s\n", out_mp4 );
		return 0;
	}

	char *avi = xasprintf( "%s/%s.avi", videos, name );
	if ( !is_file( avi ) )
		fail( "Capture failed (exit %d). Inspect %s.", exit_code, log_path );
	if ( exit_code != 0 )
		printf( "The engine exited with %d; keeping the partial capture.\n", exit_code );

	char **parts = NULL;
	int nparts = 0, cap = 0;
	for ( ;; ) {
		char *part;
		if ( nparts == 0 ) {
			part = xstrdup( avi );
		} else {
			char *under = xmalloc( (size_t)nparts + 1 );
			memset( under, '_', (size_t)nparts );
			under[nparts] = 0;
			part = xasprintf( "%s%s", avi, under );
			free( under );
		}
		if ( !is_file( part ) ) {
			free( part );
			break;
		}
		if ( nparts == cap ) {
			cap = cap ? cap * 2 : 8;
			parts = realloc( parts, (size_t)cap * sizeof *parts );
			if ( !parts ) fail( "out of memory" );
		}
		parts[nparts++] = part;
	}
	if ( !nparts ) fail( "Capture failed (exit %d). Inspect %s.", exit_code, log_path );
	if ( raw_frames )
		printf( "Raw capture: %d AVI part(s).\n", nparts );

	if ( o.out && o.avi ) {
		char *dir = resolve_path( o.out );
		mkdir_p( dir );
		for ( int k = 0; k < nparts; k++ ) {
			char *dst = k == 0
				? xasprintf( "%s/%s.avi", dir, name )
				: xasprintf( "%s/%s.part%d.avi", dir, name, k + 1 );
			if ( copy_file( parts[k], dst ) != 0 )
				fail( "cannot copy %s to %s: %s", parts[k], dst, strerror( errno ) );
			free( dst );
		}
		printf( "Copied to %s\n", dir );
		free( dir );
	}

	if ( o.avi ) {
		printf( "AVI: " );
		for ( int k = 0; k < nparts; k++ )
			printf( "%s%s", k ? ", " : "", parts[k] );
		printf( "\n" );
		return exit_code;
	}

	char *out_path = NULL;
	if ( o.out ) {
		char *dir = resolve_path( o.out );
		mkdir_p( dir );
		out_path = xasprintf( "%s/%s-%dx%d.mp4", dir, name, o.width, o.height );
		free( dir );
	}

	char hint[PATH_MAX + 96];
	snprintf( hint, sizeof hint,
		"The AVI parts are still there: just movement-reencode %s", work );
	render_error_hint = hint;

	render_opts_t r;
	fill_render( &r, &o, work, out_path, font, look_path, route_path, !o.overlay );
	int rendered = render_run( &r );
	if ( rendered != 0 )
		fail( "movement-render failed (exit %d). The AVI parts are still there: "
			"just movement-reencode %s", rendered, work );

	printf( "Run directory kept for re-encodes: %s\n", work );
	return 0;
}
