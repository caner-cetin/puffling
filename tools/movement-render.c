/* movement-render.c — turn a captured DeFRaG run into the final vertical mp4.
 *
 * The engine writes raw AVI parts (bottom-up 24-bit DIBs, one 00dc chunk per
 * frame, 01wb PCM chunks when the capture has sound) plus one CSV row per
 * frame (the engine's cl_capturestats.c) and the official finish print
 * in native.log. This one program reads all of that, burns the content
 * overlay (progress bar, timer, speed readout, 2D minimap, speed sparkline,
 * mouse band, key row and jump bar) straight onto each frame and encodes
 * H.264 with VideoToolbox (AAC
 * with AudioToolbox when there is sound), muxing the mp4 itself: no ASS, no
 * filter graphs, no intermediate files. The previous pipeline rasterized
 * subtitles through ffmpeg's ass filter, whose centisecond event clock
 * cannot carry a 60 fps signal without every third frame showing stale
 * content.
 *
 * The run timer lives in the qagame QVM, which does not exist on a
 * replaying client, so elapsed time is rebuilt from the first moving CSV
 * row and frozen at the timer stat's finish bit (sv_defrag.c) or, when that
 * never moves, at the official print. The engine drops exactly one frame
 * each time the AVI rolls to a new 2 GB part (CL_CheckFileSize returns
 * before writing the frame that tripped the limit), so CSV rows and AVI
 * frames are offset by one row per part boundary; the renderer accounts
 * for it and reports the count.
 *
 * `--route` adds the stage progress strip: the course ruler's x/y polyline
 * (puffling/build/plans/auto-<map>.txt) with the frame's origin projected onto it,
 * a corner chevron wherever the ruler turns, passed corners dimmed and the
 * next highlighted. The origin rides in the stats CSV from the current
 * cl_capturestats.c; eight-column captures still render the rest of the
 * overlay without a strip.
 *
 * Local authoring tool, same standing as the TAS scripts. Not a public
 * feature of the site. Mac only (VideoToolbox/AudioToolbox): the CPU
 * budget is strict because the machine is shared, so nothing here encodes
 * in software.
 *
 * This file is the renderer half of movement-capture: movement-capture.c
 * parses every flag, runs the engine and calls render_run() with the
 * resulting options. Build both into one binary:
 *   cc -O2 -Wall -Wextra -o movement-capture movement-capture.c \
 *     movement-render.c -framework CoreFoundation -framework CoreVideo \
 *     -framework CoreMedia -framework CoreGraphics -framework ImageIO \
 *     -framework VideoToolbox -framework AudioToolbox
 */

#include <ctype.h>
#include <dirent.h>
#include <dispatch/dispatch.h>
#include <fcntl.h>
#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <unistd.h>

#include <AudioToolbox/AudioToolbox.h>
#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreGraphics/CoreGraphics.h>
#include <ImageIO/ImageIO.h>
#include <CoreVideo/CoreVideo.h>
#include <VideoToolbox/VideoToolbox.h>

#define STB_TRUETYPE_IMPLEMENTATION
#include "stb_truetype.h"
#include "movement-render.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define VERSION "movement-capture 2.0"

/* ---------------------------------------------------------------- helpers */

const char *render_error_hint;

static void die( const char *fmt, ... ) {
	va_list ap;
	va_start( ap, fmt );
	fprintf( stderr, "movement-capture: " );
	vfprintf( stderr, fmt, ap );
	fprintf( stderr, "\n" );
	va_end( ap );
	if ( render_error_hint ) fprintf( stderr, "%s\n", render_error_hint );
	exit( 1 );
}

static void warn( const char *fmt, ... ) {
	va_list ap;
	va_start( ap, fmt );
	fprintf( stderr, "movement-capture: " );
	vfprintf( stderr, fmt, ap );
	fprintf( stderr, "\n" );
	va_end( ap );
}

static void *xmalloc( size_t n ) {
	void *p = malloc( n ? n : 1 );
	if ( !p ) die( "out of memory" );
	return p;
}
static void *xrealloc( void *p, size_t n ) {
	p = realloc( p, n ? n : 1 );
	if ( !p ) die( "out of memory" );
	return p;
}

static double now_ms( void ) {
	struct timeval tv;
	gettimeofday( &tv, NULL );
	return tv.tv_sec * 1000.0 + tv.tv_usec / 1000.0;
}

/* growable byte buffer */
typedef struct {
	uint8_t *p;
	size_t len, cap;
} buf_t;

static void buf_grow( buf_t *b, size_t need ) {
	if ( b->len + need <= b->cap ) return;
	if ( !b->cap ) b->cap = 4096;
	while ( b->cap < b->len + need ) b->cap *= 2;
	b->p = xrealloc( b->p, b->cap );
}
static void buf_be( buf_t *b, uint32_t v, int n ) {
	buf_grow( b, (size_t)n );
	for ( int i = 0; i < n; i++ ) b->p[b->len + i] = ( v >> ( 8 * ( n - 1 - i ) ) ) & 0xff;
	b->len += (size_t)n;
}
static void buf_u8( buf_t *b, uint8_t v ) { buf_grow( b, 1 ); b->p[b->len++] = v; }
static void buf_tag( buf_t *b, const char tag[4] ) { buf_grow( b, 4 ); memcpy( b->p + b->len, tag, 4 ); b->len += 4; }
static void buf_bytes( buf_t *b, const void *src, size_t n ) {
	buf_grow( b, n );
	memcpy( b->p + b->len, src, n );
	b->len += n;
}
/* box_begin returns the offset of the size word to patch in box_end; the
 * size comes first, the type second (ISO/IEC 14496-12) */
static size_t box_begin( buf_t *b, const char tag[4] ) {
	buf_be( b, 0, 4 );
	buf_tag( b, tag );
	return b->len - 8;
}
static void box_end( buf_t *b, size_t size_at ) {
	uint32_t sz = (uint32_t)( b->len - size_at );
	b->p[size_at + 0] = (uint8_t)( sz >> 24 );
	b->p[size_at + 1] = (uint8_t)( sz >> 16 );
	b->p[size_at + 2] = (uint8_t)( sz >> 8 );
	b->p[size_at + 3] = (uint8_t)sz;
}
static size_t full_box_begin( buf_t *b, const char tag[4], uint32_t flags ) {
	size_t at = box_begin( b, tag );
	buf_be( b, flags, 4 );
	return at;
}

static uint32_t rd_le32( const uint8_t *p ) {
	return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static uint16_t rd_le16( const uint8_t *p ) { return (uint16_t)( p[0] | p[1] << 8 ); }

static int pread_exact( int fd, void *dst, size_t n, uint64_t off ) {
	uint8_t *d = dst;
	while ( n ) {
		ssize_t got = pread( fd, d, n, (off_t)off );
		if ( got <= 0 ) return 0;
		d += got; n -= (size_t)got; off += (uint64_t)got;
	}
	return 1;
}

/* ------------------------------------------------------------------ stats */

typedef struct {
	int frame, realtime, servertime, timerstat, speed, movedir, jump;
	double yaw;
	double x, y, z;   /* player origin, present from engine patch 23 on */
} stat_row_t;

typedef struct {
	stat_row_t *rows;
	size_t n;
	double *turn;   /* wrapped yaw delta since the previous row */
	int start;     /* first row with speed > 1: the timer's zero */
	int finish;    /* first row at or past the finish */
	int frozen_ms; /* what the timer shows from finish on: the official print */
	int origin_cols; /* 1: the rows carry x,y,z; 0: an older eight-column file */
	double *arc;      /* route arc per row, monotonic */
	double *xtrack;   /* signed distance from the route at each row */
	int clamped;      /* projection steps that went backwards, pinned to the last arc */
	double max_xtrack;
	int min_speed; /* speed range inside the run, cached for the sparkline */
	int max_speed;
	int max_row;   /* first row at max_speed */
} stats_t;

/* One capture-stats.csv row: frame,realtime,servertime,timerstat,speed,
 * movedir,jump,yaw[,x,y,z]. Older captures carry eight columns and no
 * origin. */
static void stat_row_parse( stat_row_t *r, const char *line, const char *path, stats_t *st ) {
	int got = sscanf( line, "%d,%d,%d,%d,%d,%d,%d,%lf,%lf,%lf,%lf",
		&r->frame, &r->realtime, &r->servertime, &r->timerstat,
		&r->speed, &r->movedir, &r->jump, &r->yaw,
		&r->x, &r->y, &r->z );
	if ( got == 8 ) {
		r->x = r->y = r->z = 0;
	} else if ( got != 11 ) {
		die( "bad stats line in %s: %s", path, line );
	}
	if ( st ) {
		if ( st->origin_cols < 0 ) st->origin_cols = got == 11;
		else if ( ( got == 11 ) != st->origin_cols )
			die( "%s mixes rows with and without an origin; recapture the run", path );
	}
}

static void stats_load( stats_t *st, const char *path ) {
	FILE *f = fopen( path, "r" );
	if ( !f ) die( "cannot open %s", path );
	char line[512];
	if ( !fgets( line, sizeof line, f ) ) die( "%s is empty", path );
	size_t cap = 0;
	st->origin_cols = -1;
	for ( ;; ) {
		if ( !fgets( line, sizeof line, f ) ) break;
		if ( line[0] == '\n' || line[0] == '\r' ) continue;
		if ( st->n == cap ) {
			cap = cap ? cap * 2 : 1024;
			st->rows = xrealloc( st->rows, cap * sizeof *st->rows );
		}
		stat_row_t *r = &st->rows[st->n];
		stat_row_parse( r, line, path, st );
		st->n++;
	}
	fclose( f );
	if ( !st->n ) die( "%s holds no rows", path );

	st->turn = xmalloc( st->n * sizeof *st->turn );
	st->turn[0] = 0;
	for ( size_t i = 1; i < st->n; i++ ) {
		double d = st->rows[i].yaw - st->rows[i - 1].yaw;
		while ( d > 180 ) d -= 360;
		while ( d < -180 ) d += 360;
		st->turn[i] = d;
	}
}

/* "octopode^7 reached the finish line in ^214:368^7" -> 14368 ms. This QVM
 * separates seconds and milliseconds with ':', other builds use '.', so
 * both parse the same: one number is seconds, two are S.mmm, three are
 * M:SS.mmm. The last print in the log wins. */
static int parse_finish( char *log ) {
	const char needle[] = "reached the finish line in";
	const char *p = NULL;
	for ( char *q = strstr( log, needle ); q; q = strstr( q + 1, needle ) )
		p = q + sizeof needle - 1;
	if ( !p ) return -1;
	while ( *p == ' ' ) p++;
	if ( *p == '^' && p[1] ) p += 2;   /* the color code digit precedes the time */
	int a = -1, b = -1, c = -1;
	int n = sscanf( p, "%d:%d.%d", &a, &b, &c );
	if ( n == 3 ) return ( a * 60 + b ) * 1000 + c;
	if ( n == 2 ) return a * 1000 + b;
	if ( n == 1 ) return a * 1000;
	return -1;
}

/* DeFRaG's timer runs inside the qagame QVM, which a replaying client does
 * not have; what reaches the client is the timer's state in
 * playerState.stats[12]. It changes when the run starts, but also at every
 * checkpoint (kragle's t2 sets 16 at the 89 teleport: 6 becomes 22), so
 * only a toggle of the finish bit is a stop: value 8, the bit the engine's
 * record adapter reads (ioq3 sv_defrag.c DF_FINISH_BIT). Taking any change
 * as the finish froze the timer, the speed and the sparkline at the
 * checkpoint. A return to the pre-start value is a reset (death, kill or
 * respawn clear the timer), and the next change starts the run again. */
#define TIMER_FINISH_BIT 8
static void timer_marks( const stats_t *st, int *start, int *finish ) {
	int idle = st->rows[0].timerstat;
	*start = -1;
	*finish = -1;
	for ( size_t i = 1; i < st->n; i++ ) {
		int v = st->rows[i].timerstat;
		if ( *start < 0 ) {
			if ( v != idle ) *start = (int)i;
			continue;
		}
		if ( v == idle ) {
			*start = -1;
			continue;
		}
		if ( ( v & TIMER_FINISH_BIT ) != ( st->rows[*start].timerstat & TIMER_FINISH_BIT ) ) {
			*finish = (int)i;
			return;
		}
	}
}

/* A row-to-row move longer than any 8-16 ms of running is a teleport or a
 * respawn: the trail must not draw a line across the map for it. */
static int stats_jump( const stats_t *st, size_t i ) {
	double dx = st->rows[i + 1].x - st->rows[i].x, dy = st->rows[i + 1].y - st->rows[i].y;
	return dx * dx + dy * dy > 400.0 * 400.0;
}

static void stats_overlay_state( stats_t *st, int official_ms ) {
	timer_marks( st, &st->start, &st->finish );
	if ( st->start < 0 )
		for ( size_t i = 0; i < st->n; i++ )
			if ( st->rows[i].speed > 1 ) { st->start = (int)i; break; }
	if ( st->finish < 0 ) {
		int baseline = st->rows[0].timerstat & TIMER_FINISH_BIT;
		for ( size_t i = 0; i < st->n; i++ )
			if ( ( st->rows[i].timerstat & TIMER_FINISH_BIT ) != baseline ) { st->finish = (int)i; break; }
	}
	if ( st->finish < 0 && st->start >= 0 && official_ms >= 0 ) {
		int t0 = st->rows[st->start].realtime;
		for ( size_t i = (size_t)st->start; i < st->n; i++ )
			if ( st->rows[i].realtime - t0 >= official_ms ) { st->finish = (int)i; break; }
	}
	if ( st->finish < 0 ) st->finish = (int)st->n;
	if ( official_ms >= 0 ) {
		st->frozen_ms = official_ms;
	} else if ( st->start >= 0 && st->finish > st->start && st->finish < (int)st->n ) {
		/* the stop is the finish row itself: the row before it is a frame
		 * early, which reads a whole 16 ms low */
		st->frozen_ms = st->rows[st->finish].realtime - st->rows[st->start].realtime;
	} else {
		st->frozen_ms = 0;
	}

	/* The sparkline's vertical scale is fixed at 1600 ups so clips compare,
	 * and only widens when the run actually goes faster. Cache the range
	 * once; the curve is static and only the position dot moves. */
	st->min_speed = st->max_speed = 0;
	st->max_row = st->start >= 0 ? st->start : 0;
	int first = st->start >= 0 ? st->start : 0;
	int last = st->finish > st->start ? st->finish : (int)st->n;
	for ( int i = first; i < last; i++ ) {
		if ( i == first || st->rows[i].speed < st->min_speed ) st->min_speed = st->rows[i].speed;
		if ( i == first || st->rows[i].speed > st->max_speed ) {
			st->max_speed = st->rows[i].speed;
			st->max_row = i;
		}
	}
}

/* elapsed shown on the timer, and the speed shown under it, both frozen at
 * the finish; keys never show before the first move or under 2 ups because
 * movementDir goes stale at rest */
static int row_elapsed_ms( const stats_t *st, size_t row ) {
	if ( st->start < 0 || row < (size_t)st->start ) return 0;
	if ( row >= (size_t)st->finish ) return st->frozen_ms;
	return st->rows[row].realtime - st->rows[st->start].realtime;
}
static int row_speed( const stats_t *st, size_t row ) {
	if ( st->finish <= st->start || row < (size_t)st->finish ) return st->rows[row].speed;
	if ( row < (size_t)st->start ) return st->rows[row].speed;
	return st->rows[(size_t)st->finish - 1].speed;
}

static void row_keys( const stats_t *st, size_t row, int keys[4], int *jump ) {
	int started = st->start >= 0 && row >= (size_t)st->start;
	int md = st->rows[row].movedir;
	int active = started && st->rows[row].speed >= 2;
	keys[0] = active && ( md == 0 || md == 1 || md == 7 );
	keys[1] = active && md >= 1 && md <= 3;
	keys[2] = active && md >= 3 && md <= 5;
	keys[3] = active && md >= 5 && md <= 7;
	*jump = started && st->rows[row].jump;
}

/* ------------------------------------------------------------------ route */

/* The stage strip runs the course ruler (puffling's "x y z clear" lines, or
 * just "x y" as the older rulers were written) as a straight-line route.
 * The runner is projected onto it, so the strip needs no BSP geometry and
 * works from the same data the hop search follows. Corner bands come from
 * the turn at each vertex: 20/45/90/135 degrees, signed by the cross
 * product. Quake's x/y plane is right-handed (x east, y north), so a
 * positive cross is a left turn and the strip points the way the runner
 * turns. */
typedef struct {
	size_t n;
	double *x, *y;
	double *arc;    /* cumulative length at each vertex */
	double *turn;   /* signed turn at each vertex, degrees; 0 at the ends */
	int *band;      /* 0: not a corner; 1..4: over 20/45/90/135 degrees */
	double total;
	int corners;
} route_t;

static void route_load( route_t *r, const char *path ) {
	FILE *f = fopen( path, "r" );
	if ( !f ) die( "cannot open the route %s", path );
	char line[512];
	size_t cap = 0;
	while ( fgets( line, sizeof line, f ) ) {
		char *p = line;
		while ( *p == ' ' || *p == '\t' ) p++;
		if ( !*p || *p == '#' || *p == '\n' || *p == '\r' ) continue;
		double x, y;
		if ( sscanf( p, "%lf %lf", &x, &y ) != 2 )
			die( "bad route line in %s: %s", path, line );
		if ( r->n && hypot( x - r->x[r->n - 1], y - r->y[r->n - 1] ) < 0.01 )
			continue;
		if ( r->n == cap ) {
			cap = cap ? cap * 2 : 32;
			r->x = xrealloc( r->x, cap * sizeof *r->x );
			r->y = xrealloc( r->y, cap * sizeof *r->y );
		}
		r->x[r->n] = x;
		r->y[r->n] = y;
		r->n++;
	}
	fclose( f );
	if ( r->n < 2 ) die( "%s holds fewer than two route points", path );

	r->arc = xmalloc( r->n * sizeof *r->arc );
	r->turn = xmalloc( r->n * sizeof *r->turn );
	r->band = xmalloc( r->n * sizeof *r->band );
	r->arc[0] = 0;
	for ( size_t i = 1; i < r->n; i++ )
		r->arc[i] = r->arc[i - 1] + hypot( r->x[i] - r->x[i - 1], r->y[i] - r->y[i - 1] );
	r->total = r->arc[r->n - 1];
	if ( r->total <= 0 ) die( "%s has no length", path );

	r->turn[0] = r->turn[r->n - 1] = 0;
	r->band[0] = r->band[r->n - 1] = 0;
	r->corners = 0;
	for ( size_t i = 1; i + 1 < r->n; i++ ) {
		double ax = r->x[i] - r->x[i - 1], ay = r->y[i] - r->y[i - 1];
		double bx = r->x[i + 1] - r->x[i], by = r->y[i + 1] - r->y[i];
		double cross = ax * by - ay * bx, dot = ax * bx + ay * by;
		double deg = atan2( cross, dot ) * 180.0 / M_PI;
		double mag = fabs( deg );
		r->turn[i] = deg;
		r->band[i] = mag > 135 ? 4 : mag > 90 ? 3 : mag > 45 ? 2 : mag > 20 ? 1 : 0;
		if ( r->band[i] ) r->corners++;
	}
}

typedef struct {
	size_t seg;
	double arc;
	double xtrack;   /* signed: positive left of the direction of travel */
} route_pos_t;

/* Nearest segment, clamped to its ends. The previous frame's segment wins
 * when it is nearly as close, which keeps the arc from hopping to a
 * parallel stretch of a course that doubles back. The ruler is tiny (tens
 * of vertices), so the full scan is cheaper than any spatial index. */
static void route_project( const route_t *r, double px, double py,
	int *tracker, route_pos_t *out ) {
	double best = 1e30;
	size_t bi = 0;
	double bt = 0;
	for ( size_t i = 0; i + 1 < r->n; i++ ) {
		double ax = r->x[i], ay = r->y[i];
		double dx = r->x[i + 1] - ax, dy = r->y[i + 1] - ay;
		double l2 = dx * dx + dy * dy;
		double t = l2 > 0 ? ( ( px - ax ) * dx + ( py - ay ) * dy ) / l2 : 0;
		if ( t < 0 ) t = 0;
		else if ( t > 1 ) t = 1;
		double qx = ax + t * dx, qy = ay + t * dy;
		double d2 = ( px - qx ) * ( px - qx ) + ( py - qy ) * ( py - qy );
		if ( d2 < best ) { best = d2; bi = i; bt = t; }
	}
	if ( *tracker >= 0 && (size_t)*tracker + 1 < r->n ) {
		size_t i = (size_t)*tracker;
		double ax = r->x[i], ay = r->y[i];
		double dx = r->x[i + 1] - ax, dy = r->y[i + 1] - ay;
		double l2 = dx * dx + dy * dy;
		double t = l2 > 0 ? ( ( px - ax ) * dx + ( py - ay ) * dy ) / l2 : 0;
		if ( t < 0 ) t = 0;
		else if ( t > 1 ) t = 1;
		double qx = ax + t * dx, qy = ay + t * dy;
		double d2 = ( px - qx ) * ( px - qx ) + ( py - qy ) * ( py - qy );
		if ( d2 <= best + 24.0 * 24.0 ) { bi = i; bt = t; }
	}
	double dx = r->x[bi + 1] - r->x[bi], dy = r->y[bi + 1] - r->y[bi];
	double len = r->arc[bi + 1] - r->arc[bi];
	out->seg = bi;
	out->arc = r->arc[bi] + bt * len;
	out->xtrack = len > 0 ? ( dx * ( py - r->y[bi] ) - dy * ( px - r->x[bi] ) ) / len : 0;
	*tracker = (int)bi;
}

/* Arc per stats row, pinned to never go backwards: a strip that loses
 * ground reads as a broken recording, and the projection can wobble a few
 * units at a vertex. */
static void stats_project( stats_t *st, const route_t *r ) {
	st->arc = xmalloc( st->n * sizeof *st->arc );
	st->xtrack = xmalloc( st->n * sizeof *st->xtrack );
	st->clamped = 0;
	st->max_xtrack = 0;
	int tracker = -1;
	double prev = 0;
	for ( size_t i = 0; i < st->n; i++ ) {
		route_pos_t p;
		route_project( r, st->rows[i].x, st->rows[i].y, &tracker, &p );
		double a = p.arc;
		if ( i && a < prev ) { a = prev; st->clamped++; }
		st->arc[i] = a;
		st->xtrack[i] = p.xtrack;
		if ( fabs( p.xtrack ) > st->max_xtrack ) st->max_xtrack = fabs( p.xtrack );
		prev = a;
	}
}

/* -------------------------------------------------------------------- AVI */

typedef struct {
	uint64_t off;
	uint32_t size;
} chunk_t;

typedef struct {
	char *path;
	int fd;
	size_t nvideo;
	chunk_t *video;
	size_t naudio;
	chunk_t *audio;
} part_t;

typedef struct {
	part_t *parts;
	size_t nparts;
	int width, height, fps, stride;
	int audio_channels, audio_bits;
	uint32_t audio_rate;
	size_t total_frames;
	size_t total_audio_chunks;
} avi_t;

/* one AVI part as written by cl_avi.c: RIFF (AVI ) { LIST hdrl, LIST movi,
 * idx1 }. The movi chunk stream is walked directly; idx1 is redundant. A
 * part cut short by a hard kill ends at its last whole chunk. Only raw
 * bottom-up 24-bit DIB frames are accepted: the in-engine MJPEG path is for
 * small captures this tool never makes. */
static void part_open( part_t *pt, avi_t *avi, const char *dir, const char *name ) {
	char full[4096];
	snprintf( full, sizeof full, "%s/%s", dir, name );
	pt->path = strdup( full );
	pt->fd = open( full, O_RDONLY );
	if ( pt->fd < 0 ) die( "cannot open %s", full );

	uint8_t hdr[2048];
	if ( !pread_exact( pt->fd, hdr, sizeof hdr, 0 ) ) die( "cannot read the header of %s", full );
	if ( memcmp( hdr, "RIFF", 4 ) || memcmp( hdr + 8, "AVI ", 4 ) )
		die( "%s is not an AVI file", full );

	int cur_is_video = 0, cur_is_audio = 0, seen_movi = 0;
	uint64_t off = 12;
	while ( off + 8 <= sizeof hdr ) {
		const uint8_t *ck = hdr + off;
		uint32_t sz = rd_le32( ck + 4 );
		if ( !memcmp( ck, "LIST", 4 ) ) {
			if ( off + 12 > sizeof hdr ) break;
			if ( !memcmp( ck + 8, "movi", 4 ) ) {
				seen_movi = 1;
				off += 12;
				break;
			}
			if ( !memcmp( ck + 8, "hdrl", 4 ) ) {
				/* walk the stream headers inside */
				uint64_t ho = off + 12, hend = off + 8 + sz;
				while ( ho + 8 <= hend && ho + 8 <= sizeof hdr ) {
					const uint8_t *hc = hdr + ho;
					uint32_t hsz = rd_le32( hc + 4 );
					if ( !memcmp( hc, "avih", 4 ) && hsz >= 56 ) {
						uint32_t us = rd_le32( hc + 8 );
						int fps = us ? (int)( ( 1000000.0 + us / 2 ) / us ) : 60;
						if ( fps < 1 || fps > 1000 ) fps = 60;
						avi->fps = fps;
						avi->width = (int)rd_le32( hc + 8 + 32 );
						avi->height = (int)rd_le32( hc + 8 + 36 );
					} else if ( !memcmp( hc, "LIST", 4 ) && !memcmp( hc + 8, "strl", 4 ) ) {
						uint64_t so = ho + 12, send = ho + 8 + hsz;
						cur_is_video = cur_is_audio = 0;
						while ( so + 8 <= send && so + 8 <= sizeof hdr ) {
							const uint8_t *sc = hdr + so;
							uint32_t ssz = rd_le32( sc + 4 );
							if ( !memcmp( sc, "strh", 4 ) && ssz >= 56 ) {
								cur_is_video = !memcmp( sc + 8, "vids", 4 );
								cur_is_audio = !memcmp( sc + 8, "auds", 4 );
							} else if ( !memcmp( sc, "strf", 4 ) && ssz >= 8 ) {
								if ( cur_is_video && ssz >= 40 ) {
									uint32_t comp = rd_le32( sc + 8 + 16 );
									uint16_t bpp = rd_le16( sc + 8 + 14 );
									if ( comp != 0 || bpp != 24 )
										die( "%s: only raw 24-bit AVI frames are supported "
											"(this capture used in-engine MJPEG; content captures are raw)",
											full );
								} else if ( cur_is_audio && !avi->audio_rate && ssz >= 16 ) {
									avi->audio_channels = rd_le16( sc + 8 + 2 );
									avi->audio_rate = rd_le32( sc + 8 + 4 );
									avi->audio_bits = rd_le16( sc + 8 + 14 );
								}
							}
							so += 8 + ssz + ( ssz & 1 );
						}
					}
					ho += 8 + hsz + ( hsz & 1 );
				}
			}
			off += 8 + sz + ( sz & 1 );
			continue;
		}
		off += 8 + sz + ( sz & 1 );
	}
	if ( !seen_movi ) die( "%s has no movi list; the engine wrote no frames", full );
	if ( !avi->width || !avi->height ) die( "%s: no usable avih", full );
	avi->stride = ( avi->width * 3 + 3 ) & ~3;   /* AVI_LINE_PADDING 4 */

	uint64_t fsize = (uint64_t)lseek( pt->fd, 0, SEEK_END );
	size_t vcap = 0, acap = 0;
	uint8_t ckhdr[8];
	uint64_t moff = off;
	for ( ;; ) {
		if ( moff + 8 > fsize ) break;
		if ( !pread_exact( pt->fd, ckhdr, 8, moff ) ) break;
		uint32_t sz = rd_le32( ckhdr + 4 );
		uint64_t payload = moff + 8;
		if ( payload + sz > fsize ) {
			warn( "%s ends mid-chunk; keeping its %zu whole frame(s)",
				pt->path, pt->nvideo );
			break;
		}
		if ( !memcmp( ckhdr, "00dc", 4 ) || !memcmp( ckhdr, "00db", 4 ) ) {
			if ( pt->nvideo == vcap ) {
				vcap = vcap ? vcap * 2 : 512;
				pt->video = xrealloc( pt->video, vcap * sizeof *pt->video );
			}
			pt->video[pt->nvideo].off = payload;
			pt->video[pt->nvideo].size = sz;
			pt->nvideo++;
		} else if ( !memcmp( ckhdr, "01wb", 4 ) ) {
			if ( pt->naudio == acap ) {
				acap = acap ? acap * 2 : 128;
				pt->audio = xrealloc( pt->audio, acap * sizeof *pt->audio );
			}
			pt->audio[pt->naudio].off = payload;
			pt->audio[pt->naudio].size = sz;
			pt->naudio++;
		} else if ( !memcmp( ckhdr, "idx1", 4 ) ) {
			break;
		}
		moff = payload + sz + ( sz & 1 );
	}
	if ( !pt->nvideo ) die( "%s holds no video frames", pt->path );
	avi->total_frames += pt->nvideo;
	avi->total_audio_chunks += pt->naudio;
}

/* A part's number and base name. ioquake3 rolls <base>.avi, <base>.avi_,
 * <base>.avi__ at the AVI size limit; oDFe rolls <base>.avi then
 * <base>-01.avi, <base>-02.avi. Both mean the same thing to this tool, so
 * the roll suffix comes off and the rest is the capture's base. Returns -1
 * when the name is not an AVI part. */
static int part_number( const char *name, char *base, size_t basecap ) {
	size_t n = strlen( name ), under = 0, k;
	int num, i;

	while ( n > 4 && name[n - 1] == '_' ) { n--; under++; }
	if ( n < 5 || memcmp( name + n - 4, ".avi", 4 ) ) return -1;
	n -= 4;

	k = n;
	while ( k > 0 && name[k - 1] >= '0' && name[k - 1] <= '9' ) k--;
	if ( k > 0 && k < n && name[k - 1] == '-' && n - k <= 3 ) {
		num = 0;
		for ( i = (int)k; i < (int)n; i++ ) num = num * 10 + ( name[i] - '0' );
		n = k - 1;
	} else {
		num = (int)under;
	}
	if ( n == 0 || n >= basecap ) return -1;
	memcpy( base, name, n );
	base[n] = 0;
	return num;
}

static void avi_open( avi_t *avi, const char *dir ) {
	memset( avi, 0, sizeof *avi );
	DIR *d = opendir( dir );
	if ( !d ) die( "cannot list %s", dir );
	char **names = NULL;
	int *nums = NULL;
	size_t nn = 0;
	char base0[512] = { 0 };
	struct dirent *e;
	while ( ( e = readdir( d ) ) ) {
		char base[512];
		int num = part_number( e->d_name, base, sizeof base );
		if ( num < 0 ) continue;
		if ( !base0[0] ) memcpy( base0, base, sizeof base );
		else if ( strcmp( base0, base ) )
			die( "%s holds more than one capture (%s vs %s); pass one run directory",
				dir, base0, e->d_name );
		names = xrealloc( names, ( nn + 1 ) * sizeof *names );
		nums = xrealloc( nums, ( nn + 1 ) * sizeof *nums );
		names[nn] = strdup( e->d_name );
		nums[nn] = num;
		nn++;
	}
	closedir( d );
	if ( !nn ) die( "no .avi files in %s", dir );
	for ( size_t i = 0; i < nn; i++ )
		for ( size_t j = i + 1; j < nn; j++ )
			if ( nums[j] < nums[i] ) {
				char *tn = names[i]; names[i] = names[j]; names[j] = tn;
				int sn = nums[i]; nums[i] = nums[j]; nums[j] = sn;
			}
	avi->parts = xmalloc( nn * sizeof *avi->parts );
	for ( size_t i = 0; i < nn; i++ ) {
		part_open( &avi->parts[avi->nparts], avi, dir, names[i] );
		avi->nparts++;
	}
	for ( size_t i = 0; i < nn; i++ ) free( names[i] );
	free( names );
	free( nums );
}

/* ------------------------------------------------------------------ fonts */

typedef struct {
	int size, cp;
	int w, h, xoff, yoff;   /* bitmap box relative to the glyph origin */
	float advance;
	int cellw;               /* fixed cell width (digits, punctuation) */
	uint8_t *fill, *line;    /* line is fill dilated by the outline radius */
} glyph_t;

static stbtt_fontinfo g_font;
static uint8_t *g_font_data;
static glyph_t *g_glyphs;
static size_t g_nglyphs, g_glyph_cap;

static glyph_t *glyph_find( int size, int cp ) {
	for ( size_t i = 0; i < g_nglyphs; i++ )
		if ( g_glyphs[i].size == size && g_glyphs[i].cp == cp ) return &g_glyphs[i];
	return NULL;
}

static glyph_t *glyph_get( int size, int cp ) {
	glyph_t *g = glyph_find( size, cp );
	if ( g ) return g;
	float scale = stbtt_ScaleForPixelHeight( &g_font, (float)size );
	if ( scale <= 0 ) die( "font has no usable scale at size %d", size );
	int ix0, iy0, ix1, iy1;
	stbtt_GetCodepointBitmapBox( &g_font, cp, scale, scale, &ix0, &iy0, &ix1, &iy1 );
	int w = ix1 - ix0, h = iy1 - iy0;
	int adv = 0, lsb = 0;
	stbtt_GetCodepointHMetrics( &g_font, cp, &adv, &lsb );
	int adv0 = 0, lsb0 = 0;
	stbtt_GetCodepointHMetrics( &g_font, '0', &adv0, &lsb0 );

	if ( g_nglyphs == g_glyph_cap ) {
		g_glyph_cap = g_glyph_cap ? g_glyph_cap * 2 : 64;
		g_glyphs = xrealloc( g_glyphs, g_glyph_cap * sizeof *g_glyphs );
	}
	g = &g_glyphs[g_nglyphs++];
	memset( g, 0, sizeof *g );
	g->size = size;
	g->cp = cp;
	g->advance = adv * scale;
	g->cellw = (int)( adv0 * scale + 0.5f );
	g->xoff = ix0;
	g->yoff = iy0;
	g->w = w > 0 ? w : 0;
	g->h = h > 0 ? h : 0;

	if ( g->w > 0 && g->h > 0 ) {
		int bw, bh, bx, by;
		uint8_t *bm = stbtt_GetCodepointBitmap( &g_font, scale, scale, cp, &bw, &bh, &bx, &by );
		if ( !bm ) die( "cannot rasterize glyph %d", cp );
		if ( bw != g->w || bh != g->h ) {
			g->w = bw; g->h = bh; g->xoff = bx; g->yoff = by;
		}
		g->fill = xmalloc( (size_t)g->w * g->h );
		memcpy( g->fill, bm, (size_t)g->w * g->h );
		free( bm );
		/* dilate for the outline; the radius follows the size so the
		 * stroke keeps its proportion */
		int r = size >= 45 ? 3 : 2;
		int lw = g->w + 2 * r, lh = g->h + 2 * r;
		g->line = xmalloc( (size_t)lw * lh );
		memset( g->line, 0, (size_t)lw * lh );
		for ( int dy = -r; dy <= r; dy++ )
			for ( int dx = -r; dx <= r; dx++ ) {
				if ( dx * dx + dy * dy > r * r + r / 2 ) continue;
				for ( int y = 0; y < g->h; y++ )
					for ( int x = 0; x < g->w; x++ ) {
						uint8_t a = g->fill[y * g->w + x];
						if ( !a ) continue;
						int ty = y + dy + r, tx = x + dx + r;
						if ( g->line[ty * lw + tx] < a ) g->line[ty * lw + tx] = a;
					}
			}
	}
	return g;
}

static int glyph_cap_half( int size ) {
	glyph_t *z = glyph_get( size, '0' );
	return ( z->h + 1 ) / 2;
}

static void font_load( const char *path ) {
	FILE *f = fopen( path, "rb" );
	if ( !f ) die( "cannot open the font %s", path );
	fseek( f, 0, SEEK_END );
	long n = ftell( f );
	fseek( f, 0, SEEK_SET );
	if ( n <= 0 ) die( "the font %s is empty", path );
	g_font_data = xmalloc( (size_t)n );
	if ( fread( g_font_data, 1, (size_t)n, f ) != (size_t)n ) die( "cannot read %s", path );
	fclose( f );
	if ( !stbtt_InitFont( &g_font, g_font_data, 0 ) )
		die( "%s is not a font stb_truetype can read", path );
}

/* ----------------------------------------------------------------- drawing */

typedef struct {
	uint8_t *px;   /* BGRA, top-down */
	size_t bpr;    /* bytes per row */
	int w, h;
} frame_t;

static void blend_px( frame_t *f, int x, int y, int r, int g, int b, int a ) {
	if ( (unsigned)x >= (unsigned)f->w || (unsigned)y >= (unsigned)f->h || a <= 0 ) return;
	uint8_t *p = f->px + (size_t)y * f->bpr + (size_t)x * 4;
	p[0] = (uint8_t)( ( b * a + p[0] * ( 255 - a ) + 127 ) / 255 );
	p[1] = (uint8_t)( ( g * a + p[1] * ( 255 - a ) + 127 ) / 255 );
	p[2] = (uint8_t)( ( r * a + p[2] * ( 255 - a ) + 127 ) / 255 );
}

static void fill_rect( frame_t *f, int x, int y, int w, int h, int r, int g, int b, int a ) {
	for ( int yy = y; yy < y + h; yy++ )
		for ( int xx = x; xx < x + w; xx++ )
			blend_px( f, xx, yy, r, g, b, a );
}

static void stroke_rect( frame_t *f, int x, int y, int w, int h, int t, int r, int g, int b, int a ) {
	fill_rect( f, x, y, w, t, r, g, b, a );
	fill_rect( f, x, y + h - t, w, t, r, g, b, a );
	fill_rect( f, x, y + t, t, h - 2 * t, r, g, b, a );
	fill_rect( f, x + w - t, y + t, t, h - 2 * t, r, g, b, a );
}

static void blit_glyph( frame_t *f, glyph_t *g, int px, int py, int r, int gc, int b,
	int fill_a, int line_r, int line_g, int line_b, int line_a ) {
	if ( !g->w || !g->h ) return;
	int rad = g->line && ( g->size >= 45 ) ? 3 : 2;
	if ( g->line ) {
		int lw = g->w + 2 * rad, lh = g->h + 2 * rad;
		for ( int y = 0; y < lh; y++ )
			for ( int x = 0; x < lw; x++ ) {
				int a = g->line[y * lw + x];
				if ( a ) blend_px( f, px + g->xoff - rad + x, py + g->yoff - rad + y,
					line_r, line_g, line_b, a * line_a / 255 );
			}
	}
	for ( int y = 0; y < g->h; y++ )
		for ( int x = 0; x < g->w; x++ ) {
			int a = g->fill[y * g->w + x];
			if ( a ) blend_px( f, px + g->xoff + x, py + g->yoff + y, r, gc, b, a * fill_a / 255 );
		}
}

typedef struct {
	int fill[4], line[4];   /* rgba */
} ink_t;

/* cells=1 renders digits in fixed-width cells (the timer never wiggles)
 * with ':' and '.' in narrow cells; cells=0 uses natural advances. */
static int text_width( int size, const char *s, int cells ) {
	int total = 0;
	for ( const char *p = s; *p; p++ ) {
		glyph_t *g = glyph_get( size, (unsigned char)*p );
		if ( cells ) total += ( *p == ':' || *p == '.' ) ? ( g->cellw * 7 + 5 ) / 10 : g->cellw;
		else total += (int)( g->advance + 0.5f );
	}
	return total;
}

/* The whole string is centered on (cx, cy) with the digits' cap box. */
static void draw_text( frame_t *f, int cx, int cy, int size, const char *s, int cells, ink_t ink ) {
	int total = text_width( size, s, cells );
	int pen = cx - total / 2;
	int baseline = cy + glyph_cap_half( size );
	for ( const char *p = s; *p; p++ ) {
		glyph_t *g = glyph_get( size, (unsigned char)*p );
		int cell = cells
			? ( ( *p == ':' || *p == '.' ) ? ( g->cellw * 7 + 5 ) / 10 : g->cellw )
			: (int)( g->advance + 0.5f );
		int gx = pen + ( cell - ( g->xoff + g->w ) - g->xoff ) / 2;   /* center in cell */
		if ( !cells ) gx = pen;
		blit_glyph( f, g, gx, baseline,
			ink.fill[0], ink.fill[1], ink.fill[2], ink.fill[3],
			ink.line[0], ink.line[1], ink.line[2], ink.line[3] );
		pen += cell;
	}
}

/* square-capped line; the strip's corner chevrons and needle are all short */
static void thick_line( frame_t *f, int x0, int y0, int x1, int y1, int t,
	int r, int g, int b, int a ) {
	int dx = abs( x1 - x0 ), dy = abs( y1 - y0 );
	int steps = dx > dy ? dx : dy;
	if ( steps < 1 ) steps = 1;
	int half = t / 2;
	for ( int i = 0; i <= steps; i++ ) {
		int x = x0 + ( x1 - x0 ) * i / steps;
		int y = y0 + ( y1 - y0 ) * i / steps;
		for ( int yy = 0; yy < t; yy++ )
			for ( int xx = 0; xx < t; xx++ )
				blend_px( f, x - half + xx, y - half + yy, r, g, b, a );
	}
}

/* hard-edged filled triangle, for the runner marker */
static void fill_tri( frame_t *f, double ax, double ay, double bx, double by,
	double cx, double cy, int r, int g, int b, int a ) {
	double d = ( by - cy ) * ( ax - cx ) + ( cx - bx ) * ( ay - cy );
	if ( fabs( d ) < 1e-9 ) return;
	int minx = (int)floor( fmin( ax, fmin( bx, cx ) ) );
	int maxx = (int)ceil( fmax( ax, fmax( bx, cx ) ) );
	int miny = (int)floor( fmin( ay, fmin( by, cy ) ) );
	int maxy = (int)ceil( fmax( ay, fmax( by, cy ) ) );
	for ( int y = miny; y <= maxy; y++ )
		for ( int x = minx; x <= maxx; x++ ) {
			double px = x + 0.5, py = y + 0.5;
			double w0 = ( ( by - cy ) * ( px - cx ) + ( cx - bx ) * ( py - cy ) ) / d;
			double w1 = ( ( cy - ay ) * ( px - cx ) + ( ax - cx ) * ( py - cy ) ) / d;
			double w2 = 1.0 - w0 - w1;
			if ( w0 >= 0 && w1 >= 0 && w2 >= 0 ) blend_px( f, x, y, r, g, b, a );
		}
}

/* a chevron centered on the line, pointing the way the course turns:
 * dir > 0 is a right turn (">"), dir < 0 a left turn ("<") */
static void draw_chevron( frame_t *f, int x, int y, int hh, int dir, int t,
	int r, int g, int b, int a ) {
	int w = (int)( hh * 0.62 + 0.5 );
	if ( w < 2 ) w = 2;
	int tipx = x + dir * w, armx = x - dir * w;
	thick_line( f, tipx, y, armx, y - hh, t, r, g, b, a );
	thick_line( f, tipx, y, armx, y + hh, t, r, g, b, a );
}

/* A broadcast-style backing plate: near-black so bright walls cannot wash
 * the white text out, inside a hairline border. The alpha runs from 168 at
 * the top to 144 at the bottom, and the fill stays under the text because
 * it is painted before the glyphs. */
static void draw_plate( frame_t *f, int x, int y, int w, int h ) {
	if ( w <= 0 || h <= 0 ) return;
	for ( int yy = 0; yy < h; yy++ ) {
		int a = h > 1 ? 168 - 24 * yy / ( h - 1 ) : 156;
		fill_rect( f, x, y + yy, w, 1, 9, 9, 11, a );
	}
	stroke_rect( f, x, y, w, h, 1, 235, 235, 235, 120 );
}

static void fill_circle( frame_t *f, int cx, int cy, int rad, int r, int g, int b, int a ) {
	for ( int y = -rad; y <= rad; y++ )
		for ( int x = -rad; x <= rad; x++ )
			if ( x * x + y * y <= rad * rad )
				blend_px( f, cx + x, cy + y, r, g, b, a );
}

/* thin line for the speed curve: it rises and falls a few rows at a time,
 * so one pixel per step plus a second row of thickness is enough */
static void plot_line( frame_t *f, int x0, int y0, int x1, int y1, int r, int g, int b, int a ) {
	int dx = abs( x1 - x0 ), sx = x0 < x1 ? 1 : -1;
	int dy = -abs( y1 - y0 ), sy = y0 < y1 ? 1 : -1;
	int err = dx + dy;
	for ( ;; ) {
		blend_px( f, x0, y0, r, g, b, a );
		blend_px( f, x0, y0 + 1, r, g, b, a * 3 / 4 );
		if ( x0 == x1 && y0 == y1 ) break;
		int e2 = 2 * err;
		if ( e2 >= dy ) { err += dy; x0 += sx; }
		if ( e2 <= dx ) { err += dx; y0 += sy; }
	}
}

/* --------------------------------------------------------------- overlay --- */

typedef struct {
	int key, gap, space_h, space_y, row2_y, row1_y, cx, x0, row_w;
	int cap_x[4], cap_y[4];
	int band_w, band_half, band_cy, band_x0, band_y0;
	int timer_size, speed_size, letter_size;
	int timer_cy, speed_cy, label_cy;
	/* stage progress strip across the top */
	int route_x0, route_y0, route_w, route_h, route_pad;
	int route_line_y, route_track_x0, route_track_x1, route_pct_right;
	int route_label_x, route_label_size, route_flag_w, route_flag_h;
	int plate_x, plate_w, plate_timer_y, plate_timer_h;
	int plate_speed_y, plate_speed_h;
	int progress_x, progress_y, progress_w, progress_h;
	int map_x, map_y, map_w, map_h, map_pad;
	int spark_x, spark_y, spark_w, spark_h, spark_pad;
	int spark_plot_x, spark_plot_y, spark_plot_w, spark_plot_h;
	int spark_size, spark_label_size, spark_dot_r;
} layout_t;

static layout_t overlay_layout( int w, int h ) {
	layout_t L;
	int key = (int)( ( w < h ? w : h ) * 0.052 + 0.5 );
	if ( key < 8 ) key = 8;
	L.key = key;
	L.gap = (int)( key * 0.14 + 0.5 );
	L.space_h = (int)( key * 0.38 + 0.5 );
	/* the whole bottom stack sits above the platform caption zone: the
	 * space bar's bottom edge is 12% above the frame's bottom */
	L.space_y = h - (int)( h * 0.12 + 0.5 ) - L.space_h;
	L.row2_y = L.space_y - L.gap / 2 - key;
	L.row1_y = L.row2_y - L.gap - key;
	L.cx = w / 2;
	L.row_w = 3 * key + 2 * L.gap;
	L.x0 = ( w - L.row_w ) / 2;
	L.cap_x[0] = L.x0 + key + L.gap + key / 2;
	L.cap_y[0] = L.row1_y + key / 2;
	L.cap_x[1] = L.x0 + key / 2;
	L.cap_x[2] = L.x0 + key + L.gap + key / 2;
	L.cap_x[3] = L.x0 + 2 * ( key + L.gap ) + key / 2;
	L.cap_y[1] = L.cap_y[2] = L.cap_y[3] = L.row2_y + key / 2;
	L.band_w = (int)( w * 0.40 + 0.5 );
	L.band_half = (int)( h * 0.016 + 0.5 );
	if ( L.band_half < 6 ) L.band_half = 6;
	L.band_cy = L.row1_y - (int)( h * 0.022 + 0.5 );
	L.band_x0 = L.cx - L.band_w / 2;
	L.band_y0 = L.band_cy - L.band_half;
	L.timer_size = (int)( w * 0.058 + 0.5 );
	if ( L.timer_size < 28 ) L.timer_size = 28;
	L.speed_size = (int)( w * 0.034 + 0.5 );
	if ( L.speed_size < 20 ) L.speed_size = 20;
	L.letter_size = (int)( key * 0.42 + 0.5 );
	if ( L.letter_size < 10 ) L.letter_size = 10;
	L.timer_cy = (int)( h * 0.07 + 0.5 ) + (int)( L.timer_size * 0.6 );
	L.speed_cy = L.row1_y - (int)( h * 0.09 + 0.5 ) + (int)( L.speed_size * 0.6 );
	/* The speed readout and the MOUSE label share one font size, so at
	 * 1920x1080 the 65 px speed text landed on top of the label. Place the
	 * label from the band's top edge, then lift the speed only when the two
	 * would collide; the tall 1080x1920 stack already had room. */
	int cap_half = glyph_cap_half( L.speed_size );
	L.label_cy = L.band_cy - L.band_half - 4 - cap_half;
	if ( L.speed_cy + cap_half > L.label_cy - cap_half - 6 )
		L.speed_cy = L.label_cy - 2 * cap_half - 6 - L.speed_size / 6;

	/* The strip is 4.5% of the frame height and sits above the timer on
	 * both aspect ratios: 1920x1080 leaves 49 px of strip ending 48 px
	 * above the timer's digits; 1080x1920 leaves 86 px ending 39 px above
	 * them. Width, label space and the checkered flag scale from the
	 * strip's own height so the ends read the same at both sizes. */
	int rw = w - 2 * (int)( w * 0.045 + 0.5 );
	L.route_x0 = (int)( w * 0.045 + 0.5 );
	L.route_y0 = (int)( h * 0.016 + 0.5 );
	L.route_w = rw;
	L.route_h = (int)( h * 0.045 + 0.5 );
	if ( L.route_h < 24 ) L.route_h = 24;
	L.route_pad = (int)( L.route_h * 0.18 + 0.5 );
	if ( L.route_pad < 4 ) L.route_pad = 4;
	L.route_line_y = L.route_y0 + L.route_h / 2;
	L.route_label_size = (int)( L.route_h * 0.34 + 0.5 );
	if ( L.route_label_size < 9 ) L.route_label_size = 9;
	L.route_flag_w = (int)( L.route_h * 0.50 + 0.5 );
	if ( L.route_flag_w < 10 ) L.route_flag_w = 10;
	L.route_flag_h = (int)( L.route_h * 0.52 + 0.5 );
	if ( L.route_flag_h < 10 ) L.route_flag_h = 10;
	int label_w = text_width( L.route_label_size, "STAGE", 0 );
	int pct_w = text_width( L.route_label_size, "100%", 0 );
	L.route_label_x = L.route_x0 + L.route_pad + label_w / 2;
	L.route_pct_right = L.route_x0 + L.route_w - L.route_pad;
	L.route_track_x0 = L.route_x0 + L.route_pad + label_w + L.route_pad;
	L.route_track_x1 = L.route_pct_right - pct_w - L.route_pad - L.route_flag_w - L.route_pad;

	/* The timer and speed readouts are far apart (the speed sits just above
	 * the mouse band), so each gets its own compact plate; one plate
	 * spanning both would cover the band and the key row. Both plates share
	 * a width measured from the widest timer and speed strings, so they do
	 * not move while the digits change. On 16:9 the speed text sat on the
	 * MOUSE label, so the plate lifts the readout just enough to sit
	 * between the timer and the label. */
	{
		int timer_w = text_width( L.timer_size, "0:00.000", 1 );
		int timer_w2 = text_width( L.timer_size, "1:23.456", 1 );
		int speed_w = text_width( L.speed_size, "99999 ups", 0 );
		if ( timer_w2 > timer_w ) timer_w = timer_w2;
		if ( speed_w > timer_w ) timer_w = speed_w;
		int pad_x = L.timer_size / 4;
		if ( pad_x < 10 ) pad_x = 10;
		L.plate_w = timer_w + 2 * pad_x;
		L.plate_x = L.cx - L.plate_w / 2;
		int timer_pad_y = L.timer_size / 5;
		if ( timer_pad_y < 6 ) timer_pad_y = 6;
		int speed_pad_y = L.speed_size / 5;
		if ( speed_pad_y < 5 ) speed_pad_y = 5;
		int gap = L.gap > 6 ? L.gap : 6;
		L.plate_timer_h = 2 * glyph_cap_half( L.timer_size ) + 2 * timer_pad_y;
		L.plate_timer_y = L.timer_cy - glyph_cap_half( L.timer_size ) - timer_pad_y;
		L.plate_speed_h = 2 * glyph_cap_half( L.speed_size ) + 2 * speed_pad_y;
		L.plate_speed_y = L.speed_cy - glyph_cap_half( L.speed_size ) - speed_pad_y;
		int label_top = L.label_cy - glyph_cap_half( L.speed_size );
		if ( L.plate_speed_y + L.plate_speed_h > label_top - gap ) {
			int lift = L.plate_speed_y + L.plate_speed_h - ( label_top - gap );
			L.speed_cy -= lift;
			L.plate_speed_y -= lift;
		}
		/* keep the speed plate clear of the mouse band too, whose box the
		 * band painter draws after the text */
		if ( L.plate_speed_y + L.plate_speed_h > L.band_y0 - gap )
			L.plate_speed_h = L.band_y0 - gap - L.plate_speed_y;
	}

	/* The speed sparkline sits at the top right, below the stage strip
	 * (which ends at 6.1% of the height) and clear of the centered timer.
	 * At 1080p it starts at 81 px and 1363 px across; at 1080x1920 it
	 * starts at 144 px and 767 px across, where the timer ends well
	 * before it. Everything scales from the frame so both aspect ratios
	 * keep the same margin. */
	L.spark_w = (int)( w * 0.26 + 0.5 );
	L.spark_h = (int)( h * 0.10 + 0.5 );
	L.spark_x = w - (int)( w * 0.03 + 0.5 ) - L.spark_w;
	L.spark_y = (int)( h * 0.075 + 0.5 );
	L.spark_pad = (int)( L.spark_h * 0.09 + 0.5 );
	if ( L.spark_pad < 4 ) L.spark_pad = 4;
	L.spark_size = (int)( L.spark_h * 0.16 + 0.5 );
	if ( L.spark_size < 10 ) L.spark_size = 10;
	L.spark_label_size = (int)( L.spark_size * 0.7 + 0.5 );
	if ( L.spark_label_size < 9 ) L.spark_label_size = 9;
	L.spark_plot_x = L.spark_x + L.spark_pad;
	L.spark_plot_w = L.spark_w - 2 * L.spark_pad;
	L.spark_plot_y = L.spark_y + L.spark_pad + L.spark_size + L.spark_pad / 2;
	L.spark_plot_h = L.spark_y + L.spark_h - L.spark_pad - L.spark_plot_y;
	if ( L.spark_plot_w < 8 ) L.spark_plot_w = 8;
	if ( L.spark_plot_h < 8 ) L.spark_plot_h = 8;
	L.spark_dot_r = L.spark_plot_h / 20;
	if ( L.spark_dot_r < 3 ) L.spark_dot_r = 3;
	if ( L.spark_dot_r > 6 ) L.spark_dot_r = 6;

	/* Broadcast layout: progress bar on top, minimap top right, speed in
	 * the lower third, sparkline across the bottom. The old key, band and
	 * stage-strip fields above stay for --route-strip and the legacy
	 * capture overlays, but the default capture uses this one. */
	int margin = (int)( w * 0.04 + 0.5 );
	if ( margin < 12 ) margin = 12;
	L.progress_x = margin;
	L.progress_y = (int)( h * 0.012 + 0.5 );
	if ( L.progress_y < 8 ) L.progress_y = 8;
	L.progress_h = (int)( h * 0.008 + 0.5 );
	if ( L.progress_h < 4 ) L.progress_h = 4;
	if ( L.progress_h > 14 ) L.progress_h = 14;
	L.progress_w = w - 2 * margin;

	L.map_w = (int)( ( w < h ? w : h ) * 0.22 + 0.5 );
	if ( L.map_w < 96 ) L.map_w = 96;
	L.map_h = L.map_w;
	L.map_x = w - margin - L.map_w;
	L.map_y = L.progress_y + L.progress_h + (int)( h * 0.02 + 0.5 );
	L.map_pad = (int)( L.map_w * 0.08 + 0.5 );
	if ( L.map_pad < 6 ) L.map_pad = 6;

	/* Keep the lower third for the first-person input stack: the sparkline
	 * lives under the minimap on the right, not across the bottom. */
	L.spark_w = (int)( w * 0.28 + 0.5 );
	if ( L.spark_w < L.map_w ) L.spark_w = L.map_w;
	L.spark_x = w - margin - L.spark_w;
	L.spark_h = (int)( h * 0.10 + 0.5 );
	if ( L.spark_h < 80 ) L.spark_h = 80;
	L.spark_y = L.map_y + L.map_h + (int)( h * 0.02 + 0.5 );
	L.spark_pad = (int)( L.spark_h * 0.09 + 0.5 );
	if ( L.spark_pad < 4 ) L.spark_pad = 4;
	L.spark_size = (int)( L.spark_h * 0.16 + 0.5 );
	if ( L.spark_size < 10 ) L.spark_size = 10;
	L.spark_label_size = (int)( L.spark_size * 0.7 + 0.5 );
	if ( L.spark_label_size < 9 ) L.spark_label_size = 9;
	L.spark_plot_x = L.spark_x + L.spark_pad;
	L.spark_plot_w = L.spark_w - 2 * L.spark_pad;
	L.spark_plot_y = L.spark_y + L.spark_pad + L.spark_size + L.spark_pad / 2;
	L.spark_plot_h = L.spark_y + L.spark_h - L.spark_pad - L.spark_plot_y;
	if ( L.spark_plot_w < 8 ) L.spark_plot_w = 8;
	if ( L.spark_plot_h < 8 ) L.spark_plot_h = 8;
	L.spark_dot_r = L.spark_plot_h / 20;
	if ( L.spark_dot_r < 3 ) L.spark_dot_r = 3;
	if ( L.spark_dot_r > 6 ) L.spark_dot_r = 6;
	return L;
}

/* -------------------------------------------------------------------- look */

/* The capture is display-referred 8-bit, so this is a grade on gamma-encoded
 * pixels, not a linear HDR render. Bloom lives here rather than in the engine
 * because --from must be able to redo the whole look from the saved parts,
 * and because the capture path's bloom gamma blend is unreliable when the
 * HUD is off (cg_draw2D 0). */

typedef struct {
	int on;
	char path[4096];
	float exposure;      /* EV */
	float exposure_mul;
	float contrast;
	float lift;
	float gain;
	float saturation;
	float *lut;          /* optional 3D LUT, red varying fastest */
	int lut_n;
	float lut_min[3], lut_max[3];
	float lut_strength;
	float bloom;
	float bloom_threshold;
	float *bloom_buf;
	float *bloom_tmp;
	int bloom_w, bloom_h;
	float vignette;
	uint8_t *vignette_mask;
	int vignette_w, vignette_h;
	float sharpen;
	uint8_t *luma;
	int luma_w, luma_h;
	float deband;
	float grain;
	unsigned seed;
} look_t;

static char *look_trim( char *s ) {
	while ( *s && isspace( (unsigned char)*s ) ) s++;
	char *e = s + strlen( s );
	while ( e > s && isspace( (unsigned char)e[-1] ) ) e--;
	*e = 0;
	return s;
}

static float look_number( const char *path, const char *key, const char *val,
	float lo, float hi ) {
	char *end = NULL;
	float v = strtof( val, &end );
	if ( end == val || *look_trim( end ) || !isfinite( v ) || v < lo || v > hi )
		die( "%s: %s wants a number in [%.3g, %.3g], got \"%s\"",
			path, key, lo, hi, val );
	return v;
}

static int look_int( const char *path, const char *key, const char *val, int lo, int hi ) {
	char *end = NULL;
	long v = strtol( val, &end, 10 );
	if ( end == val || *look_trim( end ) || v < lo || v > hi )
		die( "%s: %s wants an integer in [%d, %d], got \"%s\"",
			path, key, lo, hi, val );
	return (int)v;
}

static void look_lut_load( look_t *lk, const char *path ) {
	FILE *f = fopen( path, "r" );
	if ( !f ) die( "cannot open the LUT %s", path );
	char line[1024];
	int n = 0;
	float dmin[3] = { 0, 0, 0 }, dmax[3] = { 1, 1, 1 };
	float *data = NULL;
	size_t len = 0, cap = 0;
	while ( fgets( line, sizeof line, f ) ) {
		char *s = look_trim( line );
		if ( !*s || *s == '#' ) continue;
		if ( !strncmp( s, "TITLE", 5 ) ) continue;
		if ( !strncmp( s, "LUT_3D_SIZE", 11 ) ) {
			n = look_int( path, "LUT_3D_SIZE", look_trim( s + 11 ), 2, 128 );
			continue;
		}
		if ( !strncmp( s, "DOMAIN_MIN", 10 ) ) {
			if ( sscanf( look_trim( s + 10 ), "%f %f %f",
				&dmin[0], &dmin[1], &dmin[2] ) != 3 )
				die( "%s: bad DOMAIN_MIN", path );
			continue;
		}
		if ( !strncmp( s, "DOMAIN_MAX", 10 ) ) {
			if ( sscanf( look_trim( s + 10 ), "%f %f %f",
				&dmax[0], &dmax[1], &dmax[2] ) != 3 )
				die( "%s: bad DOMAIN_MAX", path );
			continue;
		}
		if ( !strncmp( s, "LUT_1D_SIZE", 11 ) )
			die( "%s: 1D LUTs are not supported; export a 3D .cube", path );
		float r, g, b;
		if ( sscanf( s, "%f %f %f", &r, &g, &b ) != 3 )
			die( "%s: expected three floats or a known header, got \"%s\"", path, s );
		if ( len + 3 > cap ) {
			cap = cap ? cap * 2 : 49152;
			data = xrealloc( data, cap * sizeof *data );
		}
		data[len++] = r;
		data[len++] = g;
		data[len++] = b;
	}
	fclose( f );
	if ( n < 2 ) die( "%s has no LUT_3D_SIZE", path );
	size_t want = (size_t)n * n * n * 3;
	if ( len != want )
		die( "%s holds %zu values; a %d^3 LUT wants %zu", path, len, n, want );
	for ( int i = 0; i < 3; i++ )
		if ( !( dmax[i] > dmin[i] ) ) die( "%s: empty DOMAIN", path );
	lk->lut = data;
	lk->lut_n = n;
	memcpy( lk->lut_min, dmin, sizeof dmin );
	memcpy( lk->lut_max, dmax, sizeof dmax );
}

static void look_load( look_t *lk, const char *path ) {
	memset( lk, 0, sizeof *lk );
	lk->contrast = 1;
	lk->gain = 1;
	lk->saturation = 1;
	lk->lut_strength = 1;
	lk->bloom_threshold = 0.75f;
	lk->seed = 1;
	snprintf( lk->path, sizeof lk->path, "%s", path );

	char dir[4096];
	snprintf( dir, sizeof dir, "%s", path );
	char *slash = strrchr( dir, '/' );
	if ( slash ) *slash = 0;
	else snprintf( dir, sizeof dir, "." );

	FILE *f = fopen( path, "r" );
	if ( !f ) die( "cannot open the look %s", path );
	char line[4096];
	char lut_name[4096] = { 0 };
	while ( fgets( line, sizeof line, f ) ) {
		char *s = look_trim( line );
		if ( !*s || *s == '#' ) continue;
		char *hash = strchr( s, '#' );
		if ( hash ) {
			*hash = 0;
			s = look_trim( s );
			if ( !*s ) continue;
		}
		char *eq = strchr( s, '=' );
		if ( !eq ) die( "%s: expected key = value, got \"%s\"", path, s );
		*eq = 0;
		char *key = look_trim( s );
		char *val = look_trim( eq + 1 );
		if ( !strcmp( key, "lut" ) ) snprintf( lut_name, sizeof lut_name, "%s", val );
		else if ( !strcmp( key, "lut_strength" ) )
			lk->lut_strength = look_number( path, key, val, 0, 1 );
		else if ( !strcmp( key, "exposure" ) )
			lk->exposure = look_number( path, key, val, -4, 4 );
		else if ( !strcmp( key, "contrast" ) )
			lk->contrast = look_number( path, key, val, 0.5f, 2 );
		else if ( !strcmp( key, "lift" ) )
			lk->lift = look_number( path, key, val, 0, 0.2f );
		else if ( !strcmp( key, "gain" ) )
			lk->gain = look_number( path, key, val, 0.5f, 1.5f );
		else if ( !strcmp( key, "saturation" ) )
			lk->saturation = look_number( path, key, val, 0, 2 );
		else if ( !strcmp( key, "bloom" ) )
			lk->bloom = look_number( path, key, val, 0, 1 );
		else if ( !strcmp( key, "bloom_threshold" ) )
			lk->bloom_threshold = look_number( path, key, val, 0, 1 );
		else if ( !strcmp( key, "vignette" ) )
			lk->vignette = look_number( path, key, val, 0, 1 );
		else if ( !strcmp( key, "sharpen" ) )
			lk->sharpen = look_number( path, key, val, 0, 2 );
		else if ( !strcmp( key, "deband" ) )
			lk->deband = look_number( path, key, val, 0, 2 );
		else if ( !strcmp( key, "grain" ) )
			lk->grain = look_number( path, key, val, 0, 1 );
		else if ( !strcmp( key, "seed" ) )
			lk->seed = (unsigned)look_int( path, key, val, 0, 1000000 );
		else
			die( "%s: unknown key \"%s\"", path, key );
	}
	fclose( f );
	if ( lut_name[0] ) {
		char lut_path[4096];
		if ( lut_name[0] == '/' )
			snprintf( lut_path, sizeof lut_path, "%s", lut_name );
		else
			snprintf( lut_path, sizeof lut_path, "%s/%s", dir, lut_name );
		look_lut_load( lk, lut_path );
	}
	lk->exposure_mul = powf( 2.0f, lk->exposure );
	lk->on = 1;
}

static void look_lut_sample( const look_t *lk, float r, float g, float b, float out[3] ) {
	int n = lk->lut_n;
	float x = ( r - lk->lut_min[0] ) / ( lk->lut_max[0] - lk->lut_min[0] );
	float y = ( g - lk->lut_min[1] ) / ( lk->lut_max[1] - lk->lut_min[1] );
	float z = ( b - lk->lut_min[2] ) / ( lk->lut_max[2] - lk->lut_min[2] );
	x = x < 0 ? 0 : x > 1 ? 1 : x;
	y = y < 0 ? 0 : y > 1 ? 1 : y;
	z = z < 0 ? 0 : z > 1 ? 1 : z;
	x *= n - 1; y *= n - 1; z *= n - 1;
	int x0 = (int)x, y0 = (int)y, z0 = (int)z;
	int x1 = x0 + 1 < n ? x0 + 1 : n - 1;
	int y1 = y0 + 1 < n ? y0 + 1 : n - 1;
	int z1 = z0 + 1 < n ? z0 + 1 : n - 1;
	float fx = x - x0, fy = y - y0, fz = z - z0;
	size_t sy = (size_t)n * 3, sz = (size_t)n * n * 3;
	const float *d = lk->lut;
	for ( int c = 0; c < 3; c++ ) {
		float c000 = d[z0 * sz + y0 * sy + x0 * 3 + c];
		float c100 = d[z0 * sz + y0 * sy + x1 * 3 + c];
		float c010 = d[z0 * sz + y1 * sy + x0 * 3 + c];
		float c110 = d[z0 * sz + y1 * sy + x1 * 3 + c];
		float c001 = d[z1 * sz + y0 * sy + x0 * 3 + c];
		float c101 = d[z1 * sz + y0 * sy + x1 * 3 + c];
		float c011 = d[z1 * sz + y1 * sy + x0 * 3 + c];
		float c111 = d[z1 * sz + y1 * sy + x1 * 3 + c];
		float c00 = c000 + ( c100 - c000 ) * fx;
		float c01 = c010 + ( c110 - c010 ) * fx;
		float c10 = c001 + ( c101 - c001 ) * fx;
		float c11 = c011 + ( c111 - c011 ) * fx;
		float c0 = c00 + ( c01 - c00 ) * fy;
		float c1 = c10 + ( c11 - c10 ) * fy;
		out[c] = c0 + ( c1 - c0 ) * fz;
	}
}

/* Row jobs are dispatched through a C function pointer, so the tool does not
 * need blocks or another build flag for the look stage alone. */
typedef struct {
	void ( *fn )( void *, size_t );
	void *ctx;
} row_job_t;

static void row_job( void *vctx, size_t y ) {
	row_job_t *j = vctx;
	j->fn( j->ctx, y );
}

static void parallel_rows( int h, void ( *fn )( void *, size_t ), void *ctx ) {
	if ( h <= 0 ) return;
	row_job_t j = { fn, ctx };
	dispatch_apply_f( (size_t)h,
		dispatch_get_global_queue( DISPATCH_QUEUE_PRIORITY_DEFAULT, 0 ), &j, row_job );
}

static float clamp01( float v ) {
	return v < 0 ? 0 : v > 1 ? 1 : v;
}

static int clamp_u8( int v ) {
	return v < 0 ? 0 : v > 255 ? 255 : v;
}

typedef struct {
	frame_t *f;
	look_t *lk;
} look_ctx_t;

/* Bloom is a quarter-resolution bright pass, two box passes for a wide soft
 * falloff, then a bilinear add. The AVI is already gamma-corrected, so this
 * glows from clipped highlights rather than from linear HDR values. */
static void bloom_downsample_rows( void *vctx, size_t by ) {
	look_ctx_t *b = vctx;
	frame_t *f = b->f;
	int bw = b->lk->bloom_w;
	float thr = b->lk->bloom_threshold * 255.0f;
	float span = 255.0f - thr;
	if ( span < 1 ) span = 1;
	int y0 = (int)by * 4;
	for ( int bx = 0; bx < bw; bx++ ) {
		int x0 = bx * 4;
		int sum[3] = { 0, 0, 0 };
		for ( int yy = 0; yy < 4; yy++ ) {
			int y = y0 + yy;
			if ( y >= f->h ) y = f->h - 1;
			const uint8_t *row = f->px + (size_t)y * f->bpr;
			for ( int xx = 0; xx < 4; xx++ ) {
				int x = x0 + xx;
				if ( x >= f->w ) x = f->w - 1;
				const uint8_t *p = row + (size_t)x * 4;
				sum[0] += p[2];
				sum[1] += p[1];
				sum[2] += p[0];
			}
		}
		float r = sum[0] / 16.0f, g = sum[1] / 16.0f, bl = sum[2] / 16.0f;
		float luma = 0.2126f * r + 0.7152f * g + 0.0722f * bl;
		float k = luma > thr ? ( luma - thr ) / span : 0;
		float *dst = b->lk->bloom_buf + ( (size_t)by * bw + bx ) * 3;
		dst[0] = r * k;
		dst[1] = g * k;
		dst[2] = bl * k;
	}
}

static void bloom_box_h( const float *src, float *dst, int w, int h, int rad ) {
	float scale = 1.0f / ( 2 * rad + 1 );
	for ( int y = 0; y < h; y++ ) {
		const float *s = src + (size_t)y * w * 3;
		float *d = dst + (size_t)y * w * 3;
		float sum[3] = { 0, 0, 0 };
		for ( int x = -rad; x <= rad; x++ ) {
			int xx = x < 0 ? 0 : x >= w ? w - 1 : x;
			for ( int c = 0; c < 3; c++ ) sum[c] += s[xx * 3 + c];
		}
		for ( int x = 0; x < w; x++ ) {
			for ( int c = 0; c < 3; c++ ) d[x * 3 + c] = sum[c] * scale;
			int add = x + rad + 1;
			int sub = x - rad;
			if ( add >= w ) add = w - 1;
			if ( sub < 0 ) sub = 0;
			for ( int c = 0; c < 3; c++ )
				sum[c] += s[add * 3 + c] - s[sub * 3 + c];
		}
	}
}

static void bloom_box_v( const float *src, float *dst, int w, int h, int rad ) {
	float scale = 1.0f / ( 2 * rad + 1 );
	for ( int x = 0; x < w; x++ ) {
		float sum[3] = { 0, 0, 0 };
		for ( int y = -rad; y <= rad; y++ ) {
			int yy = y < 0 ? 0 : y >= h ? h - 1 : y;
			const float *p = src + ( (size_t)yy * w + x ) * 3;
			for ( int c = 0; c < 3; c++ ) sum[c] += p[c];
		}
		for ( int y = 0; y < h; y++ ) {
			float *p = dst + ( (size_t)y * w + x ) * 3;
			for ( int c = 0; c < 3; c++ ) p[c] = sum[c] * scale;
			int add = y + rad + 1;
			int sub = y - rad;
			if ( add >= h ) add = h - 1;
			if ( sub < 0 ) sub = 0;
			const float *pa = src + ( (size_t)add * w + x ) * 3;
			const float *ps = src + ( (size_t)sub * w + x ) * 3;
			for ( int c = 0; c < 3; c++ ) sum[c] += pa[c] - ps[c];
		}
	}
}

static void bloom_add_rows( void *vctx, size_t y ) {
	look_ctx_t *a = vctx;
	frame_t *f = a->f;
	look_t *lk = a->lk;
	int bw = lk->bloom_w, bh = lk->bloom_h;
	float sx = ( ( (float)y + 0.5f ) * bh / f->h ) - 0.5f;
	int y0 = (int)floorf( sx );
	int y1 = y0 + 1 < bh ? y0 + 1 : bh - 1;
	float fy = sx - y0;
	if ( y0 < 0 ) { y0 = 0; fy = 0; }
	if ( y0 >= bh ) { y0 = bh - 1; y1 = bh - 1; fy = 0; }
	if ( fy < 0 ) fy = 0;
	if ( fy > 1 ) fy = 1;
	uint8_t *row = f->px + (size_t)y * f->bpr;
	for ( int x = 0; x < f->w; x++ ) {
		float tx = ( ( (float)x + 0.5f ) * bw / f->w ) - 0.5f;
		int x0 = (int)floorf( tx );
		int x1 = x0 + 1 < bw ? x0 + 1 : bw - 1;
		float fx = tx - x0;
		if ( x0 < 0 ) { x0 = 0; fx = 0; }
		if ( x0 >= bw ) { x0 = bw - 1; x1 = bw - 1; fx = 0; }
		if ( fx < 0 ) fx = 0;
		if ( fx > 1 ) fx = 1;
		const float *p00 = lk->bloom_buf + ( (size_t)y0 * bw + x0 ) * 3;
		const float *p10 = lk->bloom_buf + ( (size_t)y0 * bw + x1 ) * 3;
		const float *p01 = lk->bloom_buf + ( (size_t)y1 * bw + x0 ) * 3;
		const float *p11 = lk->bloom_buf + ( (size_t)y1 * bw + x1 ) * 3;
		uint8_t *p = row + (size_t)x * 4;
		for ( int c = 0; c < 3; c++ ) {
			float c00 = p00[c] + ( p10[c] - p00[c] ) * fx;
			float c01 = p01[c] + ( p11[c] - p01[c] ) * fx;
			float v = c00 + ( c01 - c00 ) * fy;
			int ch = 2 - c;   /* bloom is RGB, the frame is BGRA */
			p[ch] = (uint8_t)clamp_u8( (int)( p[ch] + v * lk->bloom + 0.5f ) );
		}
	}
}

static void look_bloom( look_t *lk, frame_t *f ) {
	if ( lk->bloom <= 0 ) return;
	int bw = ( f->w + 3 ) / 4, bh = ( f->h + 3 ) / 4;
	if ( lk->bloom_w != bw || lk->bloom_h != bh ) {
		lk->bloom_w = bw;
		lk->bloom_h = bh;
		lk->bloom_buf = xrealloc( lk->bloom_buf, (size_t)bw * bh * 3 * sizeof( float ) );
		lk->bloom_tmp = xrealloc( lk->bloom_tmp, (size_t)bw * bh * 3 * sizeof( float ) );
	}
	look_ctx_t b = { f, lk };
	parallel_rows( bh, bloom_downsample_rows, &b );
	int rad = ( bw < bh ? bw : bh ) / 48;
	if ( rad < 2 ) rad = 2;
	if ( rad > 12 ) rad = 12;
	bloom_box_h( lk->bloom_buf, lk->bloom_tmp, bw, bh, rad );
	bloom_box_v( lk->bloom_tmp, lk->bloom_buf, bw, bh, rad );
	bloom_box_h( lk->bloom_buf, lk->bloom_tmp, bw, bh, rad );
	bloom_box_v( lk->bloom_tmp, lk->bloom_buf, bw, bh, rad );
	parallel_rows( f->h, bloom_add_rows, &b );
}

typedef struct {
	frame_t *f;
	const look_t *lk;
} grade_ctx_t;

static void grade_rows( void *vctx, size_t y ) {
	grade_ctx_t *g = vctx;
	frame_t *f = g->f;
	const look_t *lk = g->lk;
	uint8_t *row = f->px + (size_t)y * f->bpr;
	for ( int x = 0; x < f->w; x++ ) {
		uint8_t *p = row + (size_t)x * 4;
		float r = p[2] / 255.0f, gr = p[1] / 255.0f, b = p[0] / 255.0f;
		r *= lk->exposure_mul;
		gr *= lk->exposure_mul;
		b *= lk->exposure_mul;
		r = ( r - 0.5f ) * lk->contrast + 0.5f;
		gr = ( gr - 0.5f ) * lk->contrast + 0.5f;
		b = ( b - 0.5f ) * lk->contrast + 0.5f;
		r = lk->lift + r * ( lk->gain - lk->lift );
		gr = lk->lift + gr * ( lk->gain - lk->lift );
		b = lk->lift + b * ( lk->gain - lk->lift );
		float luma = 0.2126f * r + 0.7152f * gr + 0.0722f * b;
		r = luma + ( r - luma ) * lk->saturation;
		gr = luma + ( gr - luma ) * lk->saturation;
		b = luma + ( b - luma ) * lk->saturation;
		if ( lk->lut_n ) {
			float lr, lg, lb;
			float out[3];
			look_lut_sample( lk, r, gr, b, out );
			lr = out[0]; lg = out[1]; lb = out[2];
			r += ( lr - r ) * lk->lut_strength;
			gr += ( lg - gr ) * lk->lut_strength;
			b += ( lb - b ) * lk->lut_strength;
		}
		p[2] = (uint8_t)( clamp01( r ) * 255.0f + 0.5f );
		p[1] = (uint8_t)( clamp01( gr ) * 255.0f + 0.5f );
		p[0] = (uint8_t)( clamp01( b ) * 255.0f + 0.5f );
	}
}

typedef struct {
	frame_t *f;
	look_t *lk;
} sharpen_ctx_t;

static void luma_rows( void *vctx, size_t y ) {
	sharpen_ctx_t *s = vctx;
	frame_t *f = s->f;
	uint8_t *row = f->px + (size_t)y * f->bpr;
	uint8_t *l = s->lk->luma + (size_t)y * f->w;
	for ( int x = 0; x < f->w; x++ ) {
		const uint8_t *p = row + (size_t)x * 4;
		l[x] = (uint8_t)( ( 54 * p[2] + 183 * p[1] + 19 * p[0] ) >> 8 );
	}
}

/* A 3x3 unsharp mask on luma only. Color detail is not added, so the grade
 * does not fringe on the low-resolution textures; the detail is soft-limited
 * so a hard edge cannot grow a bright halo. */
static void sharpen_rows( void *vctx, size_t y ) {
	static const int kernel[3][3] = {
		{ 1, 2, 1 },
		{ 2, 4, 2 },
		{ 1, 2, 1 },
	};
	sharpen_ctx_t *s = vctx;
	frame_t *f = s->f;
	look_t *lk = s->lk;
	uint8_t *row = f->px + (size_t)y * f->bpr;
	for ( int x = 0; x < f->w; x++ ) {
		int sum = 0;
		for ( int dy = -1; dy <= 1; dy++ ) {
			int yy = y + dy;
			if ( yy < 0 ) yy = 0;
			if ( yy >= f->h ) yy = f->h - 1;
			const uint8_t *lr = lk->luma + (size_t)yy * f->w;
			for ( int dx = -1; dx <= 1; dx++ ) {
				int xx = x + dx;
				if ( xx < 0 ) xx = 0;
				if ( xx >= f->w ) xx = f->w - 1;
				sum += lr[xx] * kernel[dy + 1][dx + 1];
			}
		}
		int detail = (int)lk->luma[(size_t)y * f->w + x] - ( sum >> 4 );
		if ( detail > 24 ) detail = 24;
		else if ( detail < -24 ) detail = -24;
		int add = (int)lroundf( detail * lk->sharpen );
		uint8_t *p = row + (size_t)x * 4;
		p[2] = (uint8_t)clamp_u8( p[2] + add );
		p[1] = (uint8_t)clamp_u8( p[1] + add );
		p[0] = (uint8_t)clamp_u8( p[0] + add );
	}
}

static uint32_t look_hash( uint32_t x ) {
	x ^= x >> 16;
	x *= 0x7feb352du;
	x ^= x >> 15;
	x *= 0x846ca68bu;
	x ^= x >> 16;
	return x;
}

static void look_vignette_build( look_t *lk, int w, int h ) {
	lk->vignette_w = w;
	lk->vignette_h = h;
	lk->vignette_mask = xrealloc( lk->vignette_mask, (size_t)w * h );
	float cx = w * 0.5f, cy = h * 0.5f;
	float inv = 1.0f / sqrtf( cx * cx + cy * cy );
	for ( int y = 0; y < h; y++ ) {
		for ( int x = 0; x < w; x++ ) {
			float nx = ( x + 0.5f - cx ) * inv;
			float ny = ( y + 0.5f - cy ) * inv;
			float d = sqrtf( nx * nx + ny * ny );
			float t = ( d - 0.45f ) / 0.55f;
			if ( t < 0 ) t = 0;
			if ( t > 1 ) t = 1;
			t = t * t * ( 3.0f - 2.0f * t );
			lk->vignette_mask[(size_t)y * w + x] =
				(uint8_t)( 255.0f * ( 1.0f - lk->vignette * t ) + 0.5f );
		}
	}
}

static void final_rows( void *vctx, size_t y ) {
	static const int bayer[8][8] = {
		{  0, 32,  8, 40,  2, 34, 10, 42 },
		{ 48, 16, 56, 24, 50, 18, 58, 26 },
		{ 12, 44,  4, 36, 14, 46,  6, 38 },
		{ 60, 28, 52, 20, 62, 30, 54, 22 },
		{  3, 35, 11, 43,  1, 33,  9, 41 },
		{ 51, 19, 59, 27, 49, 17, 57, 25 },
		{ 15, 47,  7, 39, 13, 45,  5, 37 },
		{ 63, 31, 55, 23, 61, 29, 53, 21 },
	};
	look_ctx_t *v = vctx;
	frame_t *f = v->f;
	look_t *lk = v->lk;
	uint8_t *row = f->px + (size_t)y * f->bpr;
	for ( int x = 0; x < f->w; x++ ) {
		float off = 0;
		if ( lk->deband > 0 )
			off += ( ( bayer[y & 7][x & 7] + 0.5f ) / 64.0f - 0.5f ) * lk->deband;
		if ( lk->grain > 0 ) {
			uint32_t h = look_hash( (uint32_t)x * 1973u + (uint32_t)y * 9277u
				+ lk->seed * 26699u );
			off += ( ( h & 0xffff ) / 65535.0f - 0.5f ) * lk->grain;
		}
		int mask = 255;
		if ( lk->vignette > 0 && lk->vignette_mask )
			mask = lk->vignette_mask[(size_t)y * f->w + x];
		uint8_t *p = row + (size_t)x * 4;
		for ( int c = 0; c < 3; c++ ) {
			float s = p[c] * mask / 255.0f + off;
			p[c] = (uint8_t)clamp_u8( (int)( s + 0.5f ) );
		}
	}
}

static void apply_look( look_t *lk, frame_t *f ) {
	if ( !lk->on ) return;
	look_bloom( lk, f );
	if ( lk->exposure != 0 || lk->contrast != 1 || lk->lift != 0
		|| lk->gain != 1 || lk->saturation != 1 || lk->lut_n ) {
		grade_ctx_t g = { f, lk };
		parallel_rows( f->h, grade_rows, &g );
	}
	if ( lk->sharpen > 0 ) {
		if ( lk->luma_w != f->w || lk->luma_h != f->h ) {
			lk->luma_w = f->w;
			lk->luma_h = f->h;
			lk->luma = xrealloc( lk->luma, (size_t)f->w * f->h );
		}
		sharpen_ctx_t s = { f, lk };
		parallel_rows( f->h, luma_rows, &s );
		parallel_rows( f->h, sharpen_rows, &s );
	}
	if ( lk->vignette > 0
		&& ( lk->vignette_w != f->w || lk->vignette_h != f->h ) )
		look_vignette_build( lk, f->w, f->h );
	if ( lk->vignette > 0 || lk->deband > 0 || lk->grain > 0 ) {
		look_ctx_t v = { f, lk };
		parallel_rows( f->h, final_rows, &v );
	}
}

/* ------------------------------------------------------------------- encode */

typedef struct {
	buf_t data;
	size_t *offs;
	uint32_t *lens;
	uint8_t *key;
	size_t n, cap;
	uint8_t *sps; size_t sps_len;
	uint8_t *pps; size_t pps_len;
} venc_t;

typedef struct {
	venc_t *v;
	atomic_int outstanding;
	dispatch_semaphore_t slot, done;
} vt_ctx_t;

static void venc_push( venc_t *v, const uint8_t *p, size_t n, int key ) {
	if ( v->n == v->cap ) {
		v->cap = v->cap ? v->cap * 2 : 1024;
		v->offs = xrealloc( v->offs, v->cap * sizeof *v->offs );
		v->lens = xrealloc( v->lens, v->cap * sizeof *v->lens );
		v->key = xrealloc( v->key, v->cap * sizeof *v->key );
	}
	v->offs[v->n] = v->data.len;
	v->lens[v->n] = (uint32_t)n;
	v->key[v->n] = (uint8_t)( key ? 1 : 0 );
	v->n++;
	buf_bytes( &v->data, p, n );
}

static void vt_callback( void *refcon, void *framecon, OSStatus status,
	VTEncodeInfoFlags flags, CMSampleBufferRef sbuf ) {
	(void)framecon; (void)flags;
	vt_ctx_t *ctx = refcon;
	venc_t *v = ctx->v;
	if ( status == noErr && sbuf ) {
		int key = 1;
		CFArrayRef atts = CMSampleBufferGetSampleAttachmentsArray( sbuf, false );
		if ( atts && CFArrayGetCount( atts ) > 0 ) {
			CFBooleanRef notsync = (CFBooleanRef)CFDictionaryGetValue(
				CFArrayGetValueAtIndex( atts, 0 ), kCMSampleAttachmentKey_NotSync );
			if ( notsync && CFBooleanGetValue( notsync ) ) key = 0;
		}
		CMBlockBufferRef bb = CMSampleBufferGetDataBuffer( sbuf );
		size_t len = CMBlockBufferGetDataLength( bb );
		uint8_t *tmp = xmalloc( len );
		if ( CMBlockBufferCopyDataBytes( bb, 0, len, tmp ) != kCMBlockBufferNoErr )
			die( "cannot read an encoded frame from VideoToolbox" );
		venc_push( v, tmp, len, key );
		free( tmp );
		if ( !v->sps_len ) {
			CMFormatDescriptionRef fd = CMSampleBufferGetFormatDescription( sbuf );
			const uint8_t *ps; size_t pslen;
			for ( int i = 0; CMVideoFormatDescriptionGetH264ParameterSetAtIndex(
				fd, i, &ps, &pslen, NULL, NULL ) == noErr; i++ ) {
				if ( i == 0 && !v->sps_len ) { v->sps = xmalloc( pslen ); memcpy( v->sps, ps, pslen ); v->sps_len = pslen; }
				else if ( i == 1 && !v->pps_len ) { v->pps = xmalloc( pslen ); memcpy( v->pps, ps, pslen ); v->pps_len = pslen; }
			}
			if ( !v->sps_len || !v->pps_len ) die( "no SPS/PPS from VideoToolbox" );
		}
	} else {
		warn( "VideoToolbox encode error %d", (int)status );
	}
	if ( atomic_fetch_sub( &ctx->outstanding, 1 ) == 1 )
		dispatch_semaphore_signal( ctx->done );
	dispatch_semaphore_signal( ctx->slot );
}

static void vt_set( VTCompressionSessionRef s, CFStringRef key, CFTypeRef v ) {
	OSStatus err = VTSessionSetProperty( s, key, v );
	if ( err != noErr )
		warn( "the encoder rejected %s; continuing", CFStringGetCStringPtr( key, kCFStringEncodingUTF8 ) ?: "?" );
}

/* -------------------------------------------------------------------- mux */

static void box_ftyp( buf_t *b ) {
	size_t at = box_begin( b, "ftyp" );
	buf_tag( b, "isom" );
	buf_be( b, 0x200, 4 );
	buf_tag( b, "isom" );
	buf_tag( b, "iso2" );
	buf_tag( b, "avc1" );
	buf_tag( b, "mp41" );
	box_end( b, at );
}

static void box_mvhd( buf_t *b, uint32_t duration, uint32_t next_track ) {
	size_t at = full_box_begin( b, "mvhd", 0 );
	buf_be( b, 0, 4 ); buf_be( b, 0, 4 );
	buf_be( b, 1000, 4 );          /* movie timescale */
	buf_be( b, duration, 4 );
	buf_be( b, 0x00010000, 4 ); buf_be( b, 0x0100, 2 );
	buf_be( b, 0, 2 ); buf_be( b, 0, 8 );
	buf_be( b, 0x00010000, 4 ); buf_be( b, 0, 4 ); buf_be( b, 0, 4 );
	buf_be( b, 0, 4 ); buf_be( b, 0x00010000, 4 ); buf_be( b, 0, 4 );
	buf_be( b, 0, 4 ); buf_be( b, 0, 4 ); buf_be( b, 0x40000000, 4 );
	buf_be( b, 0, 24 );
	buf_be( b, next_track, 4 );
	box_end( b, at );
}

static void box_tkhd( buf_t *b, uint32_t track_id, uint32_t duration,
	int audio, uint32_t width, uint32_t height ) {
	size_t at = full_box_begin( b, "tkhd", 7 );
	buf_be( b, 0, 4 ); buf_be( b, 0, 4 );
	buf_be( b, track_id, 4 );
	buf_be( b, 0, 4 );
	buf_be( b, duration, 4 );
	buf_be( b, 0, 8 );
	buf_be( b, 0, 2 ); buf_be( b, audio ? 1 : 0, 2 );
	buf_be( b, audio ? 0x0100 : 0, 2 );
	buf_be( b, 0, 2 );
	buf_be( b, 0x00010000, 4 ); buf_be( b, 0, 4 ); buf_be( b, 0, 4 );
	buf_be( b, 0, 4 ); buf_be( b, 0x00010000, 4 ); buf_be( b, 0, 4 );
	buf_be( b, 0, 4 ); buf_be( b, 0, 4 ); buf_be( b, 0x40000000, 4 );
	buf_be( b, width, 4 );        /* 16.16 fixed */
	buf_be( b, height, 4 );
	box_end( b, at );
}

/* the AAC encoder primes one 1024-sample frame; the edit list starts
 * playback after it, which keeps the sound aligned with the frames */
static void box_edts_elst( buf_t *b, uint32_t movie_ts_duration, int32_t media_time ) {
	size_t ed = box_begin( b, "edts" );
	size_t at = full_box_begin( b, "elst", 0 );
	buf_be( b, 1, 4 );
	buf_be( b, movie_ts_duration, 4 );
	buf_be( b, (uint32_t)media_time, 4 );
	buf_be( b, 0x0001, 2 ); buf_be( b, 0, 2 );
	box_end( b, at );
	box_end( b, ed );
}

static void box_mdhd( buf_t *b, uint32_t timescale, uint32_t duration ) {
	size_t at = full_box_begin( b, "mdhd", 0 );
	buf_be( b, 0, 4 ); buf_be( b, 0, 4 );
	buf_be( b, timescale, 4 );
	buf_be( b, duration, 4 );
	buf_be( b, 0x55c4, 2 );       /* language 'und' */
	buf_be( b, 0, 2 );
	box_end( b, at );
}

static void box_hdlr( buf_t *b, const char type[4], const char *name ) {
	size_t at = full_box_begin( b, "hdlr", 0 );
	buf_be( b, 0, 4 );
	buf_tag( b, type );
	buf_be( b, 0, 12 );
	buf_bytes( b, name, strlen( name ) + 1 );
	box_end( b, at );
}

static void box_dinf( buf_t *b ) {
	size_t dinf = box_begin( b, "dinf" );
	size_t dref = full_box_begin( b, "dref", 0 );
	buf_be( b, 1, 4 );
	size_t url = full_box_begin( b, "url ", 1 );
	box_end( b, url );
	box_end( b, dref );
	box_end( b, dinf );
}

static void box_stts( buf_t *b, uint32_t count, uint32_t delta ) {
	size_t at = full_box_begin( b, "stts", 0 );
	buf_be( b, 1, 4 );
	buf_be( b, count, 4 );
	buf_be( b, delta, 4 );
	box_end( b, at );
}

static void box_stss( buf_t *b, const uint8_t *key, size_t n ) {
	size_t at = full_box_begin( b, "stss", 0 );
	uint32_t total = 0;
	for ( size_t i = 0; i < n; i++ ) total += key[i];
	buf_be( b, total, 4 );
	for ( size_t i = 0; i < n; i++ )
		if ( key[i] ) buf_be( b, (uint32_t)( i + 1 ), 4 );
	box_end( b, at );
}

static void box_stsc_one_chunk( buf_t *b, uint32_t samples ) {
	size_t at = full_box_begin( b, "stsc", 0 );
	buf_be( b, 1, 4 );
	buf_be( b, 1, 4 ); buf_be( b, samples, 4 ); buf_be( b, 1, 4 );
	box_end( b, at );
}

static void box_stsz( buf_t *b, const uint32_t *lens, size_t n ) {
	size_t at = full_box_begin( b, "stsz", 0 );
	buf_be( b, 0, 4 );
	buf_be( b, (uint32_t)n, 4 );
	for ( size_t i = 0; i < n; i++ ) buf_be( b, lens[i], 4 );
	box_end( b, at );
}

static void box_stco( buf_t *b, uint32_t offset ) {
	size_t at = full_box_begin( b, "stco", 0 );
	buf_be( b, 1, 4 );
	buf_be( b, offset, 4 );
	box_end( b, at );
}

/* sample entry with the parameter sets VideoToolbox reported; sample data
 * is AVCC (4-byte NAL lengths), which is what the stsd declares */
static void box_avc1( buf_t *b, int width, int height, const venc_t *v ) {
	size_t at = box_begin( b, "avc1" );
	buf_be( b, 0, 6 );
	buf_be( b, 1, 2 );
	buf_be( b, 0, 2 ); buf_be( b, 0, 2 ); buf_be( b, 0, 12 );
	buf_be( b, (uint32_t)width, 2 ); buf_be( b, (uint32_t)height, 2 );
	buf_be( b, 0x00480000, 4 ); buf_be( b, 0x00480000, 4 );
	buf_be( b, 0, 4 );
	buf_be( b, 1, 2 );
	uint8_t compressor[32] = { 0 };
	buf_bytes( b, compressor, 32 );
	buf_be( b, 0x18, 2 ); buf_be( b, 0xffff, 2 );
	size_t avcc = box_begin( b, "avcC" );
	buf_u8( b, 1 );
	buf_u8( b, v->sps_len > 3 ? v->sps[1] : 66 );
	buf_u8( b, v->sps_len > 3 ? v->sps[2] : 0 );
	buf_u8( b, v->sps_len > 3 ? v->sps[3] : 30 );
	buf_u8( b, 0xff );
	buf_u8( b, 0xe1 );
	buf_be( b, (uint32_t)v->sps_len, 2 );
	buf_bytes( b, v->sps, v->sps_len );
	buf_u8( b, 1 );
	buf_be( b, (uint32_t)v->pps_len, 2 );
	buf_bytes( b, v->pps, v->pps_len );
	box_end( b, avcc );
	box_end( b, at );
}

static void box_esds( buf_t *b, uint32_t avg_bitrate, const uint8_t *asc, size_t asc_len ) {
	/* descriptor lengths use the 4-byte expandable form; the outer lengths
	 * count the full nested descriptors (DecoderConfig holds the ASC and
	 * SLConfig descriptors whole) */
	size_t dsi = 5 + asc_len;      /* tag+len+ASC */
	size_t slc = 6;                /* tag+len+0x02 */
	size_t dcd = 13 + dsi + slc;
	size_t esd = 2 + 1 + 5 + dcd;
	size_t at = full_box_begin( b, "esds", 0 );
	buf_u8( b, 0x03 ); buf_u8( b, 0x80 ); buf_u8( b, 0x80 ); buf_u8( b, 0x80 ); buf_u8( b, (uint8_t)esd );
	buf_be( b, 2, 2 );              /* ES id */
	buf_u8( b, 0 );
	buf_u8( b, 0x04 ); buf_u8( b, 0x80 ); buf_u8( b, 0x80 ); buf_u8( b, 0x80 ); buf_u8( b, (uint8_t)dcd );
	buf_u8( b, 0x40 );              /* MPEG-4 audio */
	buf_u8( b, 0x15 );              /* audio stream */
	buf_be( b, 0, 3 );
	buf_be( b, avg_bitrate, 4 ); buf_be( b, avg_bitrate, 4 );
	buf_u8( b, 0x05 ); buf_u8( b, 0x80 ); buf_u8( b, 0x80 ); buf_u8( b, 0x80 ); buf_u8( b, (uint8_t)asc_len );
	buf_bytes( b, asc, asc_len );
	buf_u8( b, 0x06 ); buf_u8( b, 0x80 ); buf_u8( b, 0x80 ); buf_u8( b, 0x80 ); buf_u8( b, 0x02 );
	buf_u8( b, 0x02 );
	box_end( b, at );
}

static void box_mp4a( buf_t *b, uint32_t rate, int channels, uint32_t avg_bitrate,
	const uint8_t *asc, size_t asc_len ) {
	size_t at = box_begin( b, "mp4a" );
	buf_be( b, 0, 6 );
	buf_be( b, 1, 2 );
	buf_be( b, 0, 8 );
	buf_be( b, (uint32_t)channels, 2 );
	buf_be( b, 16, 2 );
	buf_be( b, 0, 2 ); buf_be( b, 0, 2 );
	buf_be( b, rate << 16, 4 );
	box_esds( b, avg_bitrate, asc, asc_len );
	box_end( b, at );
}

typedef struct {
	int width, height, fps;
	size_t frames;
	const uint8_t *key;
	const uint32_t *vlens;
	const uint32_t *alens;   /* NULL when the capture is silent */
	size_t apackets;
	uint32_t audio_rate;
	int audio_channels;
} mux_t;

/* both tracks keep their samples in one chunk each inside mdat; the chunk
 * offsets are the only values that depend on the moov's own size, so the
 * caller builds once with zeros to measure, then again for real */
static buf_t build_moov( const mux_t *m, const venc_t *v,
	uint32_t video_chunk_off, uint32_t audio_chunk_off ) {
	buf_t b = { 0 };
	int have_audio = m->alens != NULL;
	int64_t vts = (int64_t)m->fps * 1000;
	int64_t frame_dur = 1000;
	int64_t movie_v = ( (int64_t)m->frames * frame_dur * 1000 + vts / 2 ) / vts;
	int64_t movie_a = 0;
	if ( have_audio ) {
		int64_t asamples = (int64_t)m->apackets * 1024 - 1024;   /* minus priming */
		if ( asamples < 0 ) asamples = 0;
		movie_a = ( asamples * 1000 + (int64_t)m->audio_rate / 2 ) / (int64_t)m->audio_rate;
	}
	int64_t movie = movie_v > movie_a ? movie_v : movie_a;
	size_t mo = box_begin( &b, "moov" );
	box_mvhd( &b, (uint32_t)movie, have_audio ? 3 : 2 );
	{
		size_t trak = box_begin( &b, "trak" );
		box_tkhd( &b, 1, (uint32_t)movie_v, 0, (uint32_t)m->width << 16, (uint32_t)m->height << 16 );
		size_t mdia = box_begin( &b, "mdia" );
		box_mdhd( &b, (uint32_t)vts, (uint32_t)( (int64_t)m->frames * frame_dur ) );
		box_hdlr( &b, "vide", "VideoHandler" );
		size_t minf = box_begin( &b, "minf" );
		size_t vmhd = full_box_begin( &b, "vmhd", 1 );
		buf_be( &b, 0, 2 ); buf_be( &b, 0, 6 );
		box_end( &b, vmhd );
		box_dinf( &b );
		size_t stbl = box_begin( &b, "stbl" );
		size_t stsd = full_box_begin( &b, "stsd", 0 );
		buf_be( &b, 1, 4 );
		box_avc1( &b, m->width, m->height, v );
		box_end( &b, stsd );
		box_stts( &b, (uint32_t)m->frames, (uint32_t)frame_dur );
		box_stss( &b, m->key, m->frames );
		box_stsc_one_chunk( &b, (uint32_t)m->frames );
		box_stsz( &b, m->vlens, m->frames );
		box_stco( &b, video_chunk_off );
		box_end( &b, stbl );
		box_end( &b, minf );
		box_end( &b, mdia );
		box_end( &b, trak );
	}
	if ( have_audio ) {
		size_t trak = box_begin( &b, "trak" );
		box_tkhd( &b, 2, (uint32_t)movie_a, 1, 0, 0 );
		box_edts_elst( &b, (uint32_t)movie_a, 1024 );   /* skip the encoder priming */
		size_t mdia = box_begin( &b, "mdia" );
		box_mdhd( &b, m->audio_rate, (uint32_t)( m->apackets * 1024 ) );
		box_hdlr( &b, "soun", "SoundHandler" );
		size_t minf = box_begin( &b, "minf" );
		size_t smhd = full_box_begin( &b, "smhd", 0 );
		buf_be( &b, 0, 4 );
		box_end( &b, smhd );
		box_dinf( &b );
		size_t stbl = box_begin( &b, "stbl" );
		size_t stsd = full_box_begin( &b, "stsd", 0 );
		buf_be( &b, 1, 4 );
		/* AudioSpecificConfig: AAC-LC, the capture's rate, its channels */
		static const int freqs[] = { 96000, 88200, 64000, 48000, 44100,
			32000, 24000, 22050, 16000, 12000, 11025, 8000 };
		int idx = -1;
		for ( int i = 0; i < 12; i++ )
			if ( freqs[i] == (int)m->audio_rate ) { idx = i; break; }
		if ( idx < 0 ) die( "unsupported audio rate %u", m->audio_rate );
		uint8_t asc[2];
		asc[0] = (uint8_t)( ( 2 << 3 ) | ( idx >> 1 ) );
		asc[1] = (uint8_t)( ( ( idx & 1 ) << 7 ) | ( m->audio_channels << 3 ) );
		box_mp4a( &b, m->audio_rate, m->audio_channels, 192000, asc, 2 );
		box_end( &b, stsd );
		box_stts( &b, (uint32_t)m->apackets, 1024 );
		box_stsc_one_chunk( &b, (uint32_t)m->apackets );
		box_stsz( &b, m->alens, m->apackets );
		box_stco( &b, audio_chunk_off );
		box_end( &b, stbl );
		box_end( &b, minf );
		box_end( &b, mdia );
		box_end( &b, trak );
	}
	box_end( &b, mo );
	return b;
}

/* --------------------------------------------------------------- audio --- */

typedef struct {
	buf_t pcm;
	size_t pos;
	int channels, bits;
	uint32_t rate;
} apcm_t;

typedef struct {
	buf_t data;
	uint32_t *lens;
	size_t n, cap;
} aac_t;

static void aac_push( aac_t *a, const uint8_t *p, size_t n ) {
	if ( a->n == a->cap ) {
		a->cap = a->cap ? a->cap * 2 : 256;
		a->lens = xrealloc( a->lens, a->cap * sizeof *a->lens );
	}
	a->lens[a->n++] = (uint32_t)n;
	buf_bytes( &a->data, p, n );
}

static OSStatus audio_input_proc( AudioConverterRef conv, UInt32 *npackets,
	AudioBufferList *iolist, AudioStreamPacketDescription **descs, void *ud ) {
	(void)conv; (void)descs;
	apcm_t *a = ud;
	size_t frame_bytes = (size_t)( a->bits / 8 ) * (size_t)a->channels;
	if ( a->pos >= a->pcm.len ) {
		*npackets = 0;
		iolist->mBuffers[0].mData = NULL;
		return noErr;
	}
		size_t want = (size_t)*npackets * frame_bytes;
		size_t give = a->pcm.len - a->pos;
		if ( give > want ) give = want;
		iolist->mBuffers[0].mData = a->pcm.p + a->pos;
		iolist->mBuffers[0].mDataByteSize = (uint32_t)give;
		a->pos += give;
		*npackets = (UInt32)( give / frame_bytes );
		return noErr;
}

/* cl_avi.c only ever writes 16-bit stereo PCM (other formats turn audio
 * capture off in the engine), so the input side is fixed; the rate follows
 * the capture. The encoder's one-frame priming is compensated by the edit
 * list when muxing. */
static void audio_encode( apcm_t *a, aac_t *out ) {
	AudioStreamBasicDescription in = { 0 };
	in.mSampleRate = (Float64)a->rate;
	in.mFormatID = kAudioFormatLinearPCM;
	in.mFormatFlags = kAudioFormatFlagIsSignedInteger | kAudioFormatFlagIsPacked;
	in.mChannelsPerFrame = a->channels;
	in.mBitsPerChannel = a->bits;
	in.mFramesPerPacket = 1;
	in.mBytesPerFrame = (UInt32)( a->bits / 8 ) * (UInt32)a->channels;
	in.mBytesPerPacket = in.mBytesPerFrame;
	AudioStreamBasicDescription o = { 0 };
	o.mSampleRate = (Float64)a->rate;
	o.mFormatID = kAudioFormatMPEG4AAC;
	o.mChannelsPerFrame = a->channels;
	AudioConverterRef conv;
	if ( AudioConverterNew( &in, &o, &conv ) != noErr )
		die( "this Mac has no AAC encoder" );
	UInt32 br = a->rate >= 44100 ? 192000 : 128000;
	if ( AudioConverterSetProperty( conv, kAudioConverterEncodeBitRate, sizeof br, &br ) != noErr ) {
		br = 96000;
		if ( AudioConverterSetProperty( conv, kAudioConverterEncodeBitRate, sizeof br, &br ) != noErr )
			die( "cannot set the AAC bitrate" );
	}

	/* 128 AAC packets at 22050 Hz is 5.9 s, past 64 KB at 128 kbps. The
	 * converter then fails rather than return a partial call, so a 64 KB
	 * buffer cut the track at the buffer's length (5.06 s on the Stone
	 * Halls capture). Hold the full call at the highest rate here. */
	const size_t CAP = 1 << 20;
	uint8_t *obuf = xmalloc( CAP );
	AudioStreamPacketDescription descs[128];
	a->pos = 0;
	int empty = 0;
	while ( empty < 2 ) {
		AudioBufferList obl = { 0 };
		obl.mNumberBuffers = 1;
		obl.mBuffers[0].mNumberChannels = (UInt32)a->channels;
		obl.mBuffers[0].mDataByteSize = (uint32_t)CAP;
		obl.mBuffers[0].mData = obuf;
		UInt32 packets = 128;
		OSStatus status = AudioConverterFillComplexBuffer( conv, audio_input_proc, a,
			&packets, &obl, descs );
		if ( status != noErr )
			die( "the AAC encoder stopped after %zu packet(s) (status %d)",
				out->n, (int)status );
		if ( packets == 0 ) { empty++; continue; }
		empty = 0;
		for ( UInt32 i = 0; i < packets; i++ )
			aac_push( out, obuf + descs[i].mStartOffset, descs[i].mDataByteSize );
	}
	AudioConverterDispose( conv );
	free( obuf );
	if ( !out->n ) {
		warn( "the AAC encoder produced no packets; dropping the sound" );
		return;
	}
	size_t frames = a->pcm.len / ( (size_t)( a->bits / 8 ) * (size_t)a->channels );
	if ( out->n * 1024 + 1024 < frames )
		warn( "the AAC encoder covered %zu of %zu frames", out->n * 1024, frames );
}

/* ------------------------------------------------------------- main flow --- */

typedef struct {
	avi_t avi;
	stats_t stats;
	route_t route;
	layout_t L;
	look_t look;
	const char *videos_dir;
	const char *base;
	char out_path[4096];
	char font_path[4096];
	int plain, quiet, frame_dump;
	int route_on;
	int plate;
	int sparkline;
	int progress;
	int minimap;
	int route_strip;
	long long frame_arg;
	long long bitrate;
	int want_audio;
	uint8_t *scratch;
	size_t scratch_size;
	/* --pipe: the engine's video-pipe stream on stdin, encoded as it arrives */
	int pipe_in;
	struct rstream *in;
	FILE *stats_file;
	const char *log_path;   /* pipe mode: native.log for the official finish */
	const char *stats_path;
	buf_t pcm;
	size_t pcm_chunks;
	int official_ms;
	int clamped_rows;
} ctx_t;

/* AVI frame j maps to stats row j + one skipped row per part boundary
 * before it (the engine drops the frame that trips the 2 GB roll) */
static size_t row_of( ctx_t *c, size_t j ) {
	size_t row = j, cum = 0;
	for ( size_t k = 0; k + 1 < c->avi.nparts; k++ ) {
		cum += c->avi.parts[k].nvideo;
		if ( j >= cum ) row++;
	}
	if ( row >= c->stats.n ) {
		row = c->stats.n - 1;
		c->clamped_rows++;
	}
	return row;
}

/* A DiRT-style stage strip: the course ruler as one line, the covered part
 * bright, the runner as an orange needle and arrowhead, the corners as
 * chevrons that point the way the route turns. Passed corners are dimmed,
 * the next one takes the orange highlight. Registered against the frame's
 * own width and height so the strip reads the same in 1920x1080 and
 * 1080x1920; the timer below it is untouched. */
static void draw_route_strip( frame_t *f, const ctx_t *c, size_t row ) {
	const layout_t *L = &c->L;
	const route_t *r = &c->route;
	const stats_t *st = &c->stats;
	double prog = r->total > 0 ? st->arc[row] / r->total : 0;
	if ( prog < 0 ) prog = 0;
	if ( prog > 1 ) prog = 1;

	int tx0 = L->route_track_x0, tx1 = L->route_track_x1, ty = L->route_line_y;
	int rx = tx0 + (int)lround( ( tx1 - tx0 ) * prog );
	if ( rx < tx0 ) rx = tx0;
	if ( rx > tx1 ) rx = tx1;
	int pad = L->route_pad;
	int inner = L->route_h / 2 - pad;
	if ( inner < 4 ) inner = 4;
	int stroke = (int)( L->route_h * 0.045 + 0.5 );
	if ( stroke < 2 ) stroke = 2;

	fill_rect( f, L->route_x0, L->route_y0, L->route_w, L->route_h, 14, 12, 10, 158 );
	stroke_rect( f, L->route_x0, L->route_y0, L->route_w, L->route_h, 2,
		255, 255, 255, 70 );
	fill_rect( f, tx0, ty - 1, tx1 - tx0 + 1, 2, 255, 255, 255, 90 );
	if ( rx > tx0 ) fill_rect( f, tx0, ty - 1, rx - tx0, 3, 255, 255, 255, 205 );

	/* the next corner is the first one ahead of the runner */
	int next = -1;
	for ( size_t i = 1; i + 1 < r->n; i++ )
		if ( r->band[i] && r->arc[i] > st->arc[row] + 1.0 ) { next = (int)i; break; }
	static const double band_frac[5] = { 0, 0.42, 0.60, 0.78, 0.95 };
	for ( int pass = 0; pass < 2; pass++ ) {
		for ( size_t i = 1; i + 1 < r->n; i++ ) {
			int is_next = (int)i == next;
			if ( r->band[i] == 0 || ( pass == 0 ) == is_next ) continue;
			double t = r->arc[i] / r->total;
			int cx = tx0 + (int)lround( ( tx1 - tx0 ) * t );
			int passed = r->arc[i] < st->arc[row] - 1.0;
			int hh = (int)( inner * band_frac[r->band[i]] + 0.5 );
			if ( is_next ) hh = hh * 5 / 4;
			if ( hh < 3 ) hh = 3;
			if ( hh > inner ) hh = inner;
			int cr = 255, cg = is_next ? 128 : 255, cb = is_next ? 0 : 255;
			int a = passed ? 62 : is_next ? 240 : 210;
			draw_chevron( f, cx, ty, hh, r->turn[i] > 0 ? -1 : 1, stroke, cr, cg, cb, a );
		}
	}

	/* the finish flag: pole on the line's end, a 3 x 2 checker to its right */
	int fx = tx1 + 2, fy = L->route_y0 + pad;
	int fw = L->route_flag_w, fh = L->route_flag_h;
	fill_rect( f, tx1, L->route_y0 + pad, 2, L->route_h - 2 * pad, 255, 255, 255, 210 );
	fill_rect( f, fx, fy, fw, fh, 255, 255, 255, 235 );
	for ( int cy = 0; cy < 2; cy++ )
		for ( int cxi = 0; cxi < 3; cxi++ ) {
			if ( ( ( cxi + cy ) & 1 ) == 0 ) continue;
			int x0 = fx + fw * cxi / 3, x1 = fx + fw * ( cxi + 1 ) / 3;
			int y0 = fy + fh * cy / 2, y1 = fy + fh * ( cy + 1 ) / 2;
			fill_rect( f, x0, y0, x1 - x0, y1 - y0, 0, 0, 0, 235 );
		}
	/* the black cells disappear into the track without a frame around
	 * the flag, leaving an unreadable white pattern */
	stroke_rect( f, fx - 1, fy - 1, fw + 2, fh + 2, 1, 255, 255, 255, 190 );

	/* the runner: needle through the strip, arrowhead on the line */
	thick_line( f, rx, ty - inner, rx, ty + inner, stroke, 255, 128, 0, 220 );
	int mw = (int)( L->route_h * 0.26 + 0.5 );
	int mh = (int)( L->route_h * 0.34 + 0.5 );
	if ( mw < 9 ) mw = 9;
	if ( mh < 9 ) mh = 9;
	fill_tri( f, rx - mw / 2.0, ty - mh / 2.0, rx - mw / 2.0, ty + mh / 2.0,
		rx + mw / 2.0, ty, 255, 128, 0, 235 );

	ink_t stage_ink = { { 255, 255, 255, 190 }, { 0, 0, 0, 190 } };
	ink_t pct_ink = { { 255, 255, 255, 235 }, { 0, 0, 0, 235 } };
	draw_text( f, L->route_label_x, ty, L->route_label_size, "STAGE", 0, stage_ink );
	char pbuf[16];
	snprintf( pbuf, sizeof pbuf, "%d%%", (int)lround( prog * 100.0 ) );
	int pwid = text_width( L->route_label_size, pbuf, 0 );
	draw_text( f, L->route_pct_right - pwid / 2, ty, L->route_label_size, pbuf, 0, pct_ink );
}

/* A thin progress bar at the top of the frame. With a route it is spatial
 * progress; without one it falls back to the timer against the official
 * finish. */
static void draw_progress_bar( frame_t *f, const ctx_t *c, size_t row ) {
	const layout_t *L = &c->L;
	const stats_t *st = &c->stats;
	double prog = 0;
	if ( c->route_on && c->route.total > 0 && st->arc ) {
		prog = st->arc[row] / c->route.total;
	} else {
		int ms = row_elapsed_ms( st, row );
		int total = st->frozen_ms > 0 ? st->frozen_ms : c->official_ms;
		if ( total > 0 && ms >= 0 ) prog = (double)ms / (double)total;
		else if ( st->n > 1 ) prog = (double)row / (double)( st->n - 1 );
	}
	if ( prog < 0 ) prog = 0;
	if ( prog > 1 ) prog = 1;
	fill_rect( f, L->progress_x, L->progress_y, L->progress_w, L->progress_h,
		16, 14, 12, 200 );
	int fillw = (int)lround( (double)L->progress_w * prog );
	if ( fillw > 0 )
		fill_rect( f, L->progress_x, L->progress_y, fillw, L->progress_h,
			255, 176, 0, 235 );
	stroke_rect( f, L->progress_x, L->progress_y, L->progress_w, L->progress_h,
		1, 255, 255, 255, 90 );
}

typedef struct {
	double cx, cy, scale;
	int ccx, ccy;
} map_t;

static void map_pt( const map_t *m, double x, double y, int *px, int *py ) {
	*px = m->ccx + (int)lround( ( x - m->cx ) * m->scale );
	*py = m->ccy - (int)lround( ( y - m->cy ) * m->scale );
}

/* The screen-space minimap. The route is the course; the orange part is the
 * distance already covered and the dot is the runner. Without a route it
 * falls back to the recorded trail, so the panel still shows where the run
 * went. */
static void draw_minimap( frame_t *f, const ctx_t *c, size_t row ) {
	const layout_t *L = &c->L;
	const stats_t *st = &c->stats;
	const route_t *r = &c->route;
	int have_route = c->route_on && r->n > 1 && st->arc != NULL;
	int have_origin = st->origin_cols && st->n > 0;
	if ( !have_route && !have_origin ) return;

	size_t start = st->start >= 0 ? (size_t)st->start : 0;
	if ( row < start ) row = start;
	if ( row >= st->n ) row = st->n - 1;

	double minx = 0, maxx = 0, miny = 0, maxy = 0;
	int have_bounds = 0;
	if ( have_route ) {
		for ( size_t i = 0; i < r->n; i++ ) {
			double x = r->x[i], y = r->y[i];
			if ( !have_bounds ) {
				minx = maxx = x; miny = maxy = y; have_bounds = 1;
			} else {
				if ( x < minx ) minx = x;
				if ( x > maxx ) maxx = x;
				if ( y < miny ) miny = y;
				if ( y > maxy ) maxy = y;
			}
		}
	}
	if ( !have_bounds && have_origin ) {
		for ( size_t i = start; i < st->n; i++ ) {
			double x = st->rows[i].x, y = st->rows[i].y;
			if ( !have_bounds ) {
				minx = maxx = x; miny = maxy = y; have_bounds = 1;
			} else {
				if ( x < minx ) minx = x;
				if ( x > maxx ) maxx = x;
				if ( y < miny ) miny = y;
				if ( y > maxy ) maxy = y;
			}
		}
	}
	if ( !have_bounds ) return;

	double dx = maxx - minx, dy = maxy - miny;
	if ( dx < 1.0 ) dx = 1.0;
	if ( dy < 1.0 ) dy = 1.0;
	int ix = L->map_x + L->map_pad;
	int iy = L->map_y + L->map_pad;
	int iw = L->map_w - 2 * L->map_pad;
	int ih = L->map_h - 2 * L->map_pad;
	if ( iw < 8 ) iw = 8;
	if ( ih < 8 ) ih = 8;
	double sc = (double)iw / dx;
	if ( (double)ih / dy < sc ) sc = (double)ih / dy;
	map_t m;
	m.cx = ( minx + maxx ) * 0.5;
	m.cy = ( miny + maxy ) * 0.5;
	m.scale = sc;
	m.ccx = ix + iw / 2;
	m.ccy = iy + ih / 2;

	fill_rect( f, L->map_x, L->map_y, L->map_w, L->map_h, 14, 12, 10, 170 );
	stroke_rect( f, L->map_x, L->map_y, L->map_w, L->map_h, 2, 255, 255, 255, 90 );

	double arc = have_route ? st->arc[row] : 0;
	if ( have_route ) {
		for ( size_t i = 0; i + 1 < r->n; i++ ) {
			int x0, y0, x1, y1;
			map_pt( &m, r->x[i], r->y[i], &x0, &y0 );
			map_pt( &m, r->x[i + 1], r->y[i + 1], &x1, &y1 );
			int passed = arc > 0 && r->arc[i] <= arc + 1.0;
			thick_line( f, x0, y0, x1, y1, 2,
				passed ? 255 : 255, passed ? 176 : 255, passed ? 0 : 255,
				passed ? 225 : 90 );
		}
		/* the next corner, then the passed ones, as small map dots */
		int next = -1;
		for ( size_t i = 1; i + 1 < r->n; i++ )
			if ( r->band[i] && r->arc[i] > arc + 1.0 ) { next = (int)i; break; }
		for ( size_t i = 1; i + 1 < r->n; i++ ) {
			if ( !r->band[i] ) continue;
			int px, py;
			map_pt( &m, r->x[i], r->y[i], &px, &py );
			int passed = r->arc[i] < arc - 1.0;
			int is_next = (int)i == next;
			int rad = is_next ? 4 : 2;
			if ( is_next ) {
				fill_circle( f, px, py, rad + 1, 0, 0, 0, 170 );
				fill_circle( f, px, py, rad, 255, 176, 0, 255 );
			} else {
				fill_circle( f, px, py, rad, 255, 255, 255, passed ? 90 : 180 );
			}
		}
		/* start and finish */
		int sx, sy, fx, fy;
		map_pt( &m, r->x[0], r->y[0], &sx, &sy );
		fill_circle( f, sx, sy, 4, 0, 0, 0, 170 );
		fill_circle( f, sx, sy, 3, 255, 255, 255, 235 );
		map_pt( &m, r->x[r->n - 1], r->y[r->n - 1], &fx, &fy );
		int fs = L->map_w / 28;
		if ( fs < 5 ) fs = 5;
		if ( fs > 10 ) fs = 10;
		fill_rect( f, fx - fs / 2, fy - fs / 2, fs, fs, 255, 255, 255, 235 );
		for ( int cy = 0; cy < 2; cy++ )
			for ( int cxi = 0; cxi < 2; cxi++ ) {
				if ( ( cxi + cy ) & 1 ) continue;
				fill_rect( f, fx - fs / 2 + fs * cxi / 2, fy - fs / 2 + fs * cy / 2,
					fs / 2, fs / 2, 0, 0, 0, 235 );
			}
		stroke_rect( f, fx - fs / 2 - 1, fy - fs / 2 - 1, fs + 2, fs + 2,
			1, 255, 255, 255, 190 );
	} else if ( have_origin ) {
		/* no course line: the whole recorded trail is the map */
		for ( size_t i = start; i + 1 <= row; i++ ) {
			int x0, y0, x1, y1;
			if ( stats_jump( st, i ) ) continue;
			map_pt( &m, st->rows[i].x, st->rows[i].y, &x0, &y0 );
			map_pt( &m, st->rows[i + 1].x, st->rows[i + 1].y, &x1, &y1 );
			thick_line( f, x0, y0, x1, y1, 2, 255, 255, 255, 150 );
		}
	}

	/* the last second of travel, so the map shows direction as well as place */
	if ( have_origin && row > start ) {
		size_t from = row > start + 60 ? row - 60 : start;
		for ( size_t i = from; i < row; i++ ) {
			int x0, y0, x1, y1;
			if ( stats_jump( st, i ) ) continue;
			map_pt( &m, st->rows[i].x, st->rows[i].y, &x0, &y0 );
			map_pt( &m, st->rows[i + 1].x, st->rows[i + 1].y, &x1, &y1 );
			thick_line( f, x0, y0, x1, y1, 2, 255, 176, 0, 220 );
		}
		int px, py;
		map_pt( &m, st->rows[row].x, st->rows[row].y, &px, &py );
		if ( px < ix ) px = ix;
		if ( px > ix + iw ) px = ix + iw;
		if ( py < iy ) py = iy;
		if ( py > iy + ih ) py = iy + ih;
		fill_circle( f, px, py, 5, 0, 0, 0, 170 );
		fill_circle( f, px, py, 4, 255, 176, 0, 255 );
	}
}

static int decode_jpeg( ctx_t *c, const uint8_t *jpg, size_t n, frame_t *f );

/* One AVI frame chunk into the overlay's BGRA buffer: a raw bottom-up DIB,
 * or one JPEG when the capture used the engine's MJPEG path. */
static void decode_frame( ctx_t *c, const uint8_t *buf, size_t fsz, frame_t *f ) {
	const avi_t *avi = &c->avi;
	if ( fsz == (size_t)( avi->stride * avi->height ) ) {
		for ( int y = 0; y < avi->height; y++ ) {
			const uint8_t *src = buf + (size_t)( avi->height - 1 - y ) * avi->stride;
			uint8_t *dst = f->px + (size_t)y * f->bpr;
			for ( int x = 0; x < avi->width; x++ ) {
				dst[4 * x + 0] = src[3 * x + 0];
				dst[4 * x + 1] = src[3 * x + 1];
				dst[4 * x + 2] = src[3 * x + 2];
				dst[4 * x + 3] = 255;
			}
		}
		return;
	}
	if ( !decode_jpeg( c, buf, fsz, f ) )
		die( "cannot decode a %zu-byte frame (neither a raw DIB nor a readable JPEG)", fsz );
}

/* The engine can write each frame as one JPEG chunk (cl_aviMotionJpeg).
 * A 1920x1080 raw DIB is 6.2 MB per frame, so a 16 s capture is several
 * gigabytes; the same capture as MJPEG is a few hundred. ImageIO decodes
 * straight into the overlay's BGRA buffer. */
static int decode_jpeg( ctx_t *c, const uint8_t *jpg, size_t n, frame_t *f ) {
	if ( n < 4 || jpg[0] != 0xFF || jpg[1] != 0xD8 ) return 0;
	CGDataProviderRef prov = CGDataProviderCreateWithData( NULL, jpg, n, NULL );
	if ( !prov ) return 0;
	CGImageSourceRef src = CGImageSourceCreateWithDataProvider( prov, NULL );
	CGDataProviderRelease( prov );
	if ( !src ) return 0;
	CGImageRef img = CGImageSourceCreateImageAtIndex( src, 0, NULL );
	CFRelease( src );
	if ( !img ) return 0;
	size_t w = CGImageGetWidth( img ), h = CGImageGetHeight( img );
	int ok = 0;
	if ( (int)w == c->avi.width && (int)h == c->avi.height && f->bpr == w * 4 ) {
		CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
		CGContextRef g = CGBitmapContextCreate( f->px, w, h, 8, f->bpr, cs,
			kCGImageAlphaNoneSkipFirst | kCGBitmapByteOrder32Little );
		CGColorSpaceRelease( cs );
		if ( g ) {
			CGContextDrawImage( g, CGRectMake( 0, 0, w, h ), img );
			CGContextRelease( g );
			ok = 1;
		}
	}
	CGImageRelease( img );
	return ok;
}

/* ---- live stats (--pipe) --------------------------------------------- */
/* A pipe capture has no saved table to read: rows arrive while the demo
 * plays, one per frame, and the engine writes a frame's row before handing
 * the frame to the pipe. Appending one row and recomputing the overlay's
 * derived state keeps the burn-in identical to a finished run. */
static void stats_push( ctx_t *c, const char *line ) {
	stats_t *st = &c->stats;
	st->rows = xrealloc( st->rows, ( st->n + 1 ) * sizeof *st->rows );
	stat_row_parse( &st->rows[st->n], line, c->stats_path, st );
	st->n++;
	st->turn = xrealloc( st->turn, st->n * sizeof *st->turn );
	{
		double d = st->n > 1 ? st->rows[st->n - 1].yaw - st->rows[st->n - 2].yaw : 0.0;
		while ( d > 180 ) d -= 360;
		while ( d < -180 ) d += 360;
		st->turn[st->n - 1] = d;
	}
	/* the engine logs the official time when the timer stops; once the
	 * finish row is here, read it so the frozen timer is the official
	 * value, not the 60 fps frame times (up to a frame off). Re-read on
	 * later rows until the line lands. */
	if ( c->official_ms < 0 && c->log_path && st->finish >= 0 && st->finish < (int)st->n ) {
		FILE *lf = fopen( c->log_path, "rb" );
		if ( lf ) {
			fseek( lf, 0, SEEK_END );
			long n = ftell( lf );
			fseek( lf, 0, SEEK_SET );
			char *log = xmalloc( (size_t)n + 1 );
			if ( fread( log, 1, (size_t)n, lf ) != (size_t)n ) n = 0;
			log[n] = 0;
			fclose( lf );
			c->official_ms = parse_finish( log );
			free( log );
		}
	}
	stats_overlay_state( st, c->official_ms );
	if ( c->route.n ) stats_project( st, &c->route );
}

/* ---- streaming AVI on stdin ------------------------------------------ */
/* video-pipe writes one complete AVI to the child's stdin, header first and
 * then interleaved 00dc video and 01wb PCM chunks. The header's RIFF and LIST
 * sizes are placeholders (the engine never seeks back to fill them), so the
 * header is scanned for its chunks; every chunk size after "movi" is real. */
typedef struct rstream {
	uint8_t *buf;
	size_t cap, pos, len;
} rstream_t;

static int rs_fill( rstream_t *s, size_t need ) {
	if ( s->len - s->pos >= need ) return 1;
	if ( s->pos ) {
		memmove( s->buf, s->buf + s->pos, s->len - s->pos );
		s->len -= s->pos;
		s->pos = 0;
	}
	while ( s->len < need ) {
		if ( s->cap < need ) {
			s->cap = need * 2;
			s->buf = xrealloc( s->buf, s->cap );
		}
		ssize_t n = read( 0, s->buf + s->len, s->cap - s->len );
		if ( n <= 0 ) return 0;
		s->len += (size_t)n;
	}
	return 1;
}

static int rs_read( rstream_t *s, void *dst, size_t n ) {
	if ( !rs_fill( s, n ) ) return 0;
	memcpy( dst, s->buf + s->pos, n );
	s->pos += n;
	return 1;
}

static const uint8_t *find_tag( const uint8_t *p, size_t n, const char *tag ) {
	if ( n < 4 ) return NULL;
	for ( size_t i = 0; i + 4 <= n; i++ )
		if ( !memcmp( p + i, tag, 4 ) ) return p + i;
	return NULL;
}

/* Reads the header, sets width/height/fps and the audio format, and leaves
 * the stream positioned at the first chunk after "movi". */
static void pipe_open( ctx_t *c ) {
	static uint8_t probe[16384];
	size_t got = 0;
	while ( got < sizeof probe ) {
		ssize_t n = read( 0, probe + got, sizeof probe - got );
		if ( n <= 0 ) break;
		got += (size_t)n;
		if ( find_tag( probe, got, "movi" ) ) break;
	}
	const uint8_t *movi = find_tag( probe, got, "movi" );
	if ( !movi ) die( "the pipe stream has no movi list; is cl_aviPipeCommand set?" );
	uint32_t period = 0;
	const uint8_t *avih = find_tag( probe, (size_t)( movi - probe ), "avih" );
	if ( avih ) {
		period = rd_le32( avih + 8 );
		c->avi.width = (int)rd_le32( avih + 8 + 32 );
		c->avi.height = (int)rd_le32( avih + 8 + 36 );
	}
	c->avi.fps = period ? (int)( ( 1000000.0 + period / 2 ) / period ) : 60;
	if ( c->avi.fps < 1 || c->avi.fps > 1000 ) c->avi.fps = 60;
	if ( !c->avi.width || !c->avi.height ) die( "the pipe stream has no usable avih" );
	c->avi.stride = ( c->avi.width * 3 + 3 ) & ~3;

	/* audio: the stream declares it in a strf after "auds" */
	const uint8_t *auds = find_tag( probe, (size_t)( movi - probe ), "auds" );
	if ( auds ) {
		const uint8_t *strf = find_tag( auds, (size_t)( movi - auds ), "strf" );
		if ( strf ) {
			c->avi.audio_channels = rd_le16( strf + 8 + 2 );
			c->avi.audio_rate = rd_le32( strf + 8 + 4 );
			c->avi.audio_bits = rd_le16( strf + 8 + 14 );
		}
	}

	size_t off = (size_t)( movi - probe ) + 4;
	rstream_t *s = xmalloc( sizeof *s );
	memset( s, 0, sizeof *s );
	s->len = got - off;
	s->cap = s->len + 1;
	s->buf = xmalloc( s->cap );
	memcpy( s->buf, probe + off, s->len );
	c->in = s;
	c->pipe_in = 1;
}

/* Next chunk: 0 with a decoded video frame in f, 1 after appending audio,
 * 2 at the end of the stream. */
static int pipe_chunk( ctx_t *c, frame_t *f ) {
	uint8_t hdr[8];
	for ( ;; ) {
		if ( !rs_read( c->in, hdr, sizeof hdr ) ) return 2;
		uint32_t sz = rd_le32( hdr + 4 );
		if ( !memcmp( hdr, "idx1", 4 ) ) return 2;
		if ( !memcmp( hdr, "00dc", 4 ) || !memcmp( hdr, "00db", 4 ) ) {
			if ( sz > c->scratch_size ) {
				c->scratch = xrealloc( c->scratch, sz );
				c->scratch_size = sz;
			}
			if ( !rs_read( c->in, c->scratch, sz ) ) return 2;
			decode_frame( c, c->scratch, sz, f );
			if ( sz & 1 ) { uint8_t pad; rs_read( c->in, &pad, 1 ); }
			return 0;
		}
		if ( !memcmp( hdr, "01wb", 4 ) ) {
			buf_grow( &c->pcm, sz );
			if ( !rs_read( c->in, c->pcm.p + c->pcm.len, sz ) ) return 2;
			c->pcm.len += sz;
			c->pcm_chunks++;
			if ( sz & 1 ) { uint8_t pad; rs_read( c->in, &pad, 1 ); }
			continue;
		}
		if ( sz > ( 64u << 20 ) ) return 2;
		{
			uint8_t *skip = xmalloc( sz ? sz : 1 );
			int ok = rs_read( c->in, skip, sz );
			free( skip );
			if ( !ok ) return 2;
		}
		if ( sz & 1 ) { uint8_t pad; rs_read( c->in, &pad, 1 ); }
	}
}

static void compose_overlay( ctx_t *c, size_t j, frame_t *f );

static void compose_frame( ctx_t *c, size_t j, frame_t *f ) {
	const avi_t *avi = &c->avi;
	/* locate the part holding frame j */
	size_t idx = j, k;
	for ( k = 0; k < avi->nparts; k++ ) {
		if ( idx < avi->parts[k].nvideo ) break;
		idx -= avi->parts[k].nvideo;
	}
	if ( k >= avi->nparts ) die( "frame %zu out of range", j );
	const part_t *pt = &avi->parts[k];
	size_t fsz = pt->video[idx].size;
	if ( fsz > c->scratch_size ) {
		c->scratch = xrealloc( c->scratch, fsz );
		c->scratch_size = fsz;
	}
	if ( !pread_exact( pt->fd, c->scratch, fsz, pt->video[idx].off ) )
		die( "cannot read frame %zu from %s", j, pt->path );
	decode_frame( c, c->scratch, fsz, f );
	apply_look( &c->look, f );
	compose_overlay( c, j, f );
}

/* The burn-in itself, given a frame already in f->px: the overlay reads the
 * per-frame statistics row for j, so a live capture can feed rows as they
 * arrive (stats_push). */
static void compose_overlay( ctx_t *c, size_t j, frame_t *f ) {
	if ( c->plain ) return;

	const stats_t *st = &c->stats;
	const layout_t *L = &c->L;
	size_t row = row_of( c, j );
	int keys[4], jump;
	row_keys( st, row, keys, &jump );

	if ( c->route_strip && c->route_on )
		draw_route_strip( f, c, row );
	else if ( c->progress )
		draw_progress_bar( f, c, row );
	if ( c->minimap )
		draw_minimap( f, c, row );

	/* timer, in fixed cells so it never wiggles */
	int ms = row_elapsed_ms( st, row );
	if ( ms < 0 ) ms = 0;
	char tbuf[32];
	snprintf( tbuf, sizeof tbuf, "%d:%02d.%03d",
		ms / 60000, ( ms / 1000 ) % 60, ms % 1000 );
	ink_t white_on_black = { { 255, 255, 255, 255 }, { 0, 0, 0, 255 } };
	if ( c->plate ) {
		draw_plate( f, L->plate_x, L->plate_timer_y, L->plate_w, L->plate_timer_h );
		draw_plate( f, L->plate_x, L->plate_speed_y, L->plate_w, L->plate_speed_h );
	}
	draw_text( f, L->cx, L->timer_cy, L->timer_size, tbuf, 1, white_on_black );

	/* speed readout */
	char sbuf[32];
	snprintf( sbuf, sizeof sbuf, "%d ups", row_speed( st, row ) );
	draw_text( f, L->cx, L->speed_cy, L->speed_size, sbuf, 0, white_on_black );

	/* the MOUSE label above the band */
	ink_t dim = { { 255, 255, 255, 160 }, { 0, 0, 0, 160 } };
	draw_text( f, L->cx, L->label_cy, L->speed_size, "MOUSE", 0, dim );

	if ( c->sparkline ) {
		int panel_x = L->spark_x, panel_y = L->spark_y;
		int panel_w = L->spark_w, panel_h = L->spark_h;
		int plot_x = L->spark_plot_x, plot_y = L->spark_plot_y;
		int plot_w = L->spark_plot_w, plot_h = L->spark_plot_h;
		int plot_right = plot_x + plot_w - 1;
		int plot_bottom = plot_y + plot_h - 1;
		/* 1600 ups keeps the shape comparable between clips; a faster run
		 * widens the scale instead of clipping its curve */
		int scale = st->max_speed > 1600 ? st->max_speed : 1600;
		if ( scale < 1 ) scale = 1;
		int t0 = st->start >= 0 ? st->rows[st->start].realtime : 0;
		int span = st->frozen_ms;
		if ( span <= 0 && st->finish > st->start )
			span = st->rows[st->finish - 1].realtime - t0;
		if ( span <= 0 ) span = 1;

		fill_rect( f, panel_x, panel_y, panel_w, panel_h, 16, 14, 12, 150 );
		stroke_rect( f, panel_x, panel_y, panel_w, panel_h, 1, 255, 255, 255, 110 );

		/* the running-speed baseline, dim so it stays behind the curve */
		int y320 = plot_bottom - 320 * plot_h / scale;
		if ( y320 < plot_y ) y320 = plot_y;
		for ( int x = plot_x; x <= plot_right; x += 9 )
			fill_rect( f, x, y320, x + 4 > plot_right ? plot_right - x + 1 : 4, 1,
				255, 255, 255, 90 );
		{
			int lw = text_width( L->spark_label_size, "320", 0 );
			ink_t dim_ink = { { 255, 255, 255, 150 }, { 0, 0, 0, 170 } };
			draw_text( f, plot_right - lw / 2 - 2,
				y320 - 4 - glyph_cap_half( L->spark_label_size ),
				L->spark_label_size, "320", 0, dim_ink );
		}

		if ( st->start >= 0 ) {
			int prev_x = plot_x, prev_y = plot_bottom;
			int last = st->finish > st->start ? st->finish : (int)st->n;
			for ( int i = st->start; i < last; i++ ) {
				int elapsed = st->rows[i].realtime - t0;
				if ( elapsed < 0 ) elapsed = 0;
				int x = plot_x + (int)( (long long)elapsed * ( plot_w - 1 ) / span );
				if ( x > plot_right ) x = plot_right;
				int speed = st->rows[i].speed;
				if ( speed < 0 ) speed = 0;
				if ( speed > scale ) speed = scale;
				int y = plot_bottom - speed * plot_h / scale;
				if ( i > st->start ) plot_line( f, prev_x, prev_y, x, y, 255, 255, 255, 220 );
				prev_x = x;
				prev_y = y;
			}
			/* the official finish may sit past the last stats row; close
			 * the curve at the right edge with the run's last speed */
			plot_line( f, prev_x, prev_y, plot_right, prev_y, 255, 255, 255, 220 );

			/* the peak gets a tick and the header carries its number */
			int mx = plot_x + (int)( (long long)( st->rows[st->max_row].realtime - t0 )
				* ( plot_w - 1 ) / span );
			if ( mx < plot_x ) mx = plot_x;
			if ( mx > plot_right ) mx = plot_right;
			int my = plot_bottom - st->max_speed * plot_h / scale;
			if ( my < plot_y ) my = plot_y;
			fill_rect( f, mx - 1, my - 6, 2, 4, 255, 255, 255, 200 );
		}

		/* the position dot: amber, at the current row's speed, clamped to
		 * the plotted run so it freezes at the finish instead of leaving */
		{
			int elapsed = row_elapsed_ms( st, row );
			if ( elapsed < 0 ) elapsed = 0;
			if ( elapsed > span ) elapsed = span;
			int dx = plot_x + (int)( (long long)elapsed * ( plot_w - 1 ) / span );
			if ( dx < plot_x ) dx = plot_x;
			if ( dx > plot_right ) dx = plot_right;
			int speed = row_speed( st, row );
			if ( speed < 0 ) speed = 0;
			if ( speed > scale ) speed = scale;
			int dy = plot_bottom - speed * plot_h / scale;
			if ( dy < plot_y ) dy = plot_y;
			int rad = L->spark_dot_r;
			fill_circle( f, dx, dy, rad + 1, 0, 0, 0, 160 );
			fill_circle( f, dx, dy, rad, 255, 176, 0, 255 );
		}

		/* header: the run's real maximum on the right; the bottom speed
		 * readout already names the unit */
		int head_cy = panel_y + L->spark_pad + glyph_cap_half( L->spark_size );
		{
			char mbuf[32];
			snprintf( mbuf, sizeof mbuf, "MAX %d", st->max_speed );
			int mw = text_width( L->spark_size, mbuf, 0 );
			ink_t max_ink = { { 255, 255, 255, 225 }, { 0, 0, 0, 200 } };
			draw_text( f, panel_x + panel_w - L->spark_pad - mw / 2, head_cy,
				L->spark_size, mbuf, 0, max_ink );
		}
	}

	/* the scrolling yaw-rate band: newest sample at the right edge, one
	 * column per frame (~7 s of history at 60 fps). Yaw deltas on this run
	 * average under one degree per frame, so a linear scale would read as
	 * flat noise; the sqrt of the delta saturates the half-height at 12
	 * degrees. Quake yaw grows counter-clockwise (AngleVectors), so a
	 * positive delta is a left turn: left turns stand white above the
	 * center line, right turns orange below it, and the L/R letters inside
	 * the band's left end teach that axis to a first-time viewer. */
	fill_rect( f, L->band_x0, L->band_y0, L->band_w, 2 * L->band_half, 16, 14, 12, 208 );
	stroke_rect( f, L->band_x0, L->band_y0, L->band_w, 2 * L->band_half, 2, 255, 255, 255, 90 );
	for ( int x = 0; x < L->band_w; x++ )
		blend_px( f, L->band_x0 + x, L->band_cy, 255, 255, 255, 110 );
	for ( int x = 0; x < L->band_w; x++ ) {
		long long s = (long long)row - ( L->band_w - 1 ) + x;
		if ( s < 0 || (size_t)s >= st->n ) continue;
		double d = st->turn[s];
		if ( d > 20 ) d = 20;
		if ( d < -20 ) d = -20;
		int hh = (int)( sqrt( fabs( d ) / 12.0 ) * (double)L->band_half + 0.5 );
		if ( hh < 1 ) hh = 1;
		if ( hh > L->band_half ) hh = L->band_half;
		int bx = L->band_x0 + x;
		int left = d > 0;
		int cr = left ? 255 : 255, cg = left ? 255 : 128, cb = left ? 255 : 0;
		for ( int yy = 0; yy < hh; yy++ )
			blend_px( f, bx, L->band_cy + ( left ? -1 - yy : 1 + yy ), cr, cg, cb, 235 );
	}
	/* the axis legend, color-matched to the bars: white L for left turns
	 * (above the line), orange R for right turns (below it) */
	{
		ink_t l_ink = { { 255, 255, 255, 185 }, { 0, 0, 0, 185 } };
		ink_t r_ink = { { 255, 128, 0, 185 }, { 0, 0, 0, 185 } };
		draw_text( f, L->band_x0 + 18, L->band_y0 + 15, L->letter_size, "L", 0, l_ink );
		draw_text( f, L->band_x0 + 18, L->band_y0 + 2 * L->band_half - 15, L->letter_size, "R", 0, r_ink );
	}

	/* WASD keycaps: hollow when idle, filled white when pressed; the
	 * letter flips to black-on-white so it stays readable either way */
	const char letters[4] = { 'W', 'A', 'S', 'D' };
	for ( int i = 0; i < 4; i++ ) {
		int x0 = L->cap_x[i] - L->key / 2, y0 = L->cap_y[i] - L->key / 2;
		if ( keys[i] ) fill_rect( f, x0, y0, L->key, L->key, 255, 255, 255, 255 );
		else stroke_rect( f, x0, y0, L->key, L->key, 2, 255, 255, 255, 255 );
		ink_t ink = keys[i]
			? ( ink_t ){ { 0, 0, 0, 255 }, { 255, 255, 255, 255 } }
			: ( ink_t ){ { 255, 255, 255, 255 }, { 0, 0, 0, 255 } };
		glyph_t *g = glyph_get( L->letter_size, (unsigned char)letters[i] );
		int lx = L->cap_x[i] - ( g->xoff + g->w + g->xoff ) / 2;
		int ly = L->cap_y[i] + glyph_cap_half( L->letter_size );
		blit_glyph( f, g, lx, ly,
			ink.fill[0], ink.fill[1], ink.fill[2], ink.fill[3],
			ink.line[0], ink.line[1], ink.line[2], ink.line[3] );
	}
	/* the jump bar, exactly as wide as the key row */
	{
		int x0 = L->cx - L->row_w / 2, y0 = L->space_y;
		if ( jump ) fill_rect( f, x0, y0, L->row_w, L->space_h, 255, 255, 255, 255 );
		else stroke_rect( f, x0, y0, L->row_w, L->space_h, 2, 255, 255, 255, 255 );
	}
}

static double region_mean( const frame_t *f, int x, int y, int w, int h ) {
	if ( x < 0 ) { w += x; x = 0; }
	if ( y < 0 ) { h += y; y = 0; }
	if ( x + w > f->w ) w = f->w - x;
	if ( y + h > f->h ) h = f->h - y;
	if ( w <= 0 || h <= 0 ) return -1;
	long long sum = 0;
	for ( int yy = y; yy < y + h; yy++ )
		for ( int xx = x; xx < x + w; xx++ ) {
			const uint8_t *p = f->px + (size_t)yy * f->bpr + (size_t)xx * 4;
			sum += ( p[2] * 299 + p[1] * 587 + p[0] * 114 ) / 1000;
		}
	return (double)sum / ( (double)w * h );
}

static void write_bmp( const char *path, const frame_t *f ) {
	int stride = ( f->w * 3 + 3 ) & ~3;
	uint32_t image = (uint32_t)( stride * f->h );
	FILE *fp = fopen( path, "wb" );
	if ( !fp ) die( "cannot write %s", path );
	uint8_t hdr[54];
	uint32_t total = 54 + image;
	memset( hdr, 0, sizeof hdr );
	hdr[0] = 'B'; hdr[1] = 'M';
	memcpy( hdr + 2, &(uint32_t){ total }, 4 );
	memcpy( hdr + 10, &(uint32_t){ 54 }, 4 );
	memcpy( hdr + 14, &(uint32_t){ 40 }, 4 );
	memcpy( hdr + 18, &(int32_t){ f->w }, 4 );
	memcpy( hdr + 22, &(int32_t){ f->h }, 4 );   /* positive: bottom-up */
	hdr[26] = 1; hdr[28] = 24;
	memcpy( hdr + 34, &(uint32_t){ image }, 4 );
	memcpy( hdr + 38, &(uint32_t){ 2835 }, 4 );
	memcpy( hdr + 42, &(uint32_t){ 2835 }, 4 );
	fwrite( hdr, 1, sizeof hdr, fp );
	uint8_t *rowb = xmalloc( (size_t)stride );
	for ( int y = f->h - 1; y >= 0; y-- ) {
		memset( rowb, 0, (size_t)stride );
		const uint8_t *src = f->px + (size_t)y * f->bpr;
		for ( int x = 0; x < f->w; x++ ) {
			rowb[3 * x + 0] = src[4 * x + 0];
			rowb[3 * x + 1] = src[4 * x + 1];
			rowb[3 * x + 2] = src[4 * x + 2];
		}
		fwrite( rowb, 1, (size_t)stride, fp );
	}
	free( rowb );
	fclose( fp );
}

static void dump_frame( ctx_t *c, long long j ) {
	const avi_t *avi = &c->avi;
	if ( j < 0 || (unsigned long long)j >= avi->total_frames )
		die( "--frame must be between 0 and %zu", avi->total_frames - 1 );
	frame_t f;
	f.w = avi->width; f.h = avi->height;
	f.bpr = (size_t)avi->width * 4;
	f.px = xmalloc( f.bpr * (size_t)avi->height );
	compose_frame( c, (size_t)j, &f );

	size_t row = row_of( c, (size_t)j );
	const stat_row_t *r = &c->stats.rows[row];
	int ms = row_elapsed_ms( &c->stats, row );
	if ( ms < 0 ) ms = 0;

	printf( "frame %lld of %zu -> stats row %zu: "
		"frame=%d realtime=%d timerstat=%d speed=%d movedir=%d jump=%d yaw=%.2f\n",
		j, avi->total_frames, row,
		r->frame, r->realtime, r->timerstat, r->speed, r->movedir, r->jump, r->yaw );
	printf( "  timer shows %d:%02d.%03d\n",
		ms / 60000, ( ms / 1000 ) % 60, ms % 1000 );
	if ( c->route_on ) {
		double prog = c->route.total > 0 ? c->stats.arc[row] / c->route.total : 0;
		int next = -1;
		for ( size_t i = 1; i + 1 < c->route.n; i++ )
			if ( c->route.band[i] && c->route.arc[i] > c->stats.arc[row] + 1.0 ) { next = (int)i; break; }
		printf( "  route: arc %.0f of %.0f (%.1f%%), cross-track %.1f, %d corner(s), next %d\n",
			c->stats.arc[row], c->route.total, prog * 100, c->stats.xtrack[row],
			c->route.corners, next );
		if ( next >= 0 )
			printf( "    next corner: arc %.0f (%.1f%%), %+.1f deg, band %d\n",
				c->route.arc[next], c->route.arc[next] / c->route.total * 100,
				c->route.turn[next], c->route.band[next] );
	}

	const layout_t *L = &c->L;
	int inset = 3;
	int pinset = L->progress_h > 4 ? 2 : 1;
	printf( "  region luma: progress %.1f timer %.1f speed %.1f spark %.1f map %.1f\n",
		region_mean( &f, L->progress_x + pinset, L->progress_y + pinset,
			L->progress_w - 2 * pinset, L->progress_h - 2 * pinset ),
		region_mean( &f, L->cx - 140, L->timer_cy - 24, 280, 48 ),
		region_mean( &f, L->cx - 100, L->speed_cy - 16, 200, 32 ),
		region_mean( &f, L->spark_x + inset, L->spark_y + inset,
			L->spark_w - 2 * inset, L->spark_h - 2 * inset ),
		region_mean( &f, L->map_x + inset, L->map_y + inset,
			L->map_w - 2 * inset, L->map_h - 2 * inset ) );
	printf( "  %dx%d plate %s: timer %d,%d %dx%d, speed %d,%d %dx%d\n",
		f.w, f.h, c->plate ? "on" : "off",
		L->plate_x, L->plate_timer_y, L->plate_w, L->plate_timer_h,
		L->plate_x, L->plate_speed_y, L->plate_w, L->plate_speed_h );

	char path[4096];
	snprintf( path, sizeof path, "%s/%s-frame%lld.bmp", c->videos_dir, c->base, j );
	write_bmp( path, &f );
	printf( "  wrote %s\n", path );
	free( f.px );
}

int render_run( const render_opts_t *o ) {
	ctx_t c;
	memset( &c, 0, sizeof c );
	c.want_audio = o->want_audio;
	c.plate = o->plate;
	c.sparkline = o->sparkline;
	c.progress = o->progress;
	c.minimap = o->minimap;
	c.frame_arg = o->frame_arg;
	c.official_ms = -1;
	c.quiet = o->quiet;
	c.plain = o->plain;
	c.frame_dump = o->frame_dump;
	c.pipe_in = o->pipe_in;
	c.log_path = o->log;
	if ( o->run_ms > 0 ) c.official_ms = o->run_ms;
	c.bitrate = o->bitrate;
	const char *run_dir = o->run_dir ? o->run_dir : "";
	const char *font_arg = o->font;
	const char *out_arg = o->out;
	const char *route_arg = o->route;
	const char *stats_arg = o->stats;
	const char *look_arg = o->look;
	if ( c.frame_arg < 0 ) c.frame_arg = -1;
	if ( c.frame_dump && c.frame_arg < 0 ) c.frame_arg = 0;

	if ( !run_dir[0] && !c.pipe_in )
		die( "a run directory or --pipe is required" );

	if ( c.pipe_in ) {
		/* video-pipe mode: no run directory and no AVI. The engine appends
		 * the output path to the command, so the positional is the output. */
		if ( !out_arg && run_dir[0] ) out_arg = run_dir;
		pipe_open( &c );
	}

	/* a run directory holds native.log, defrag/capture-stats.csv and the
	 * AVI parts under defrag/videos (the defrag level is also accepted) */
	char stats_path[4096], log_path[4096], videos_dir[4096];
	const char *alt[] = { "%s/defrag", "%s" };
	int found = 0;
	if ( c.pipe_in ) {
		if ( !stats_arg ) die( "--pipe needs --stats <csv>" );
		snprintf( stats_path, sizeof stats_path, "%s", stats_arg );
	} else
	for ( size_t i = 0; i < sizeof alt / sizeof *alt && !found; i++ ) {
		char game[4096];
		snprintf( game, sizeof game, alt[i], run_dir );
		struct stat sb;
		char t[4096];
		snprintf( t, sizeof t, "%s/videos", game );
		if ( stat( t, &sb ) || !S_ISDIR( sb.st_mode ) ) continue;
		snprintf( videos_dir, sizeof videos_dir, "%s", t );
		snprintf( stats_path, sizeof stats_path, "%s/capture-stats.csv", game );
		snprintf( log_path, sizeof log_path, "%s/native.log", run_dir );
		if ( i == 1 ) snprintf( log_path, sizeof log_path, "%s/../../native.log", run_dir );
		found = 1;
	}
	if ( !found && !c.pipe_in )
		die( "%s has no videos directory (defrag/videos or videos)", run_dir );

	c.videos_dir = videos_dir;
	if ( c.pipe_in ) {
		c.base = strdup( "pipe" );
	} else {
	avi_open( &c.avi, videos_dir );
	const char *slash = strrchr( c.avi.parts[0].path, '/' );
	size_t bn = slash ? (size_t)( slash - c.avi.parts[0].path ) + 1 : 0;
	char base[512];
	if ( part_number( c.avi.parts[0].path + bn, base, sizeof base ) < 0 )
		snprintf( base, sizeof base, "run" );
	c.base = strdup( base );
	}

	c.stats_path = stats_path;
	if ( !c.plain || c.frame_dump ) {
	  if ( c.pipe_in ) {
		/* live: one row per frame, written before the frame reaches the pipe */
		c.stats_file = fopen( stats_path, "r" );
		if ( !c.stats_file ) die( "cannot open %s", stats_path );
		char hdr[512];
		if ( !fgets( hdr, sizeof hdr, c.stats_file ) ) die( "%s is empty", stats_path );
		c.stats.origin_cols = -1;
	  } else {
		stats_load( &c.stats, stats_path );
		char *log = NULL;
		FILE *lf = fopen( log_path, "rb" );
		if ( lf ) {
			fseek( lf, 0, SEEK_END );
			long n = ftell( lf );
			fseek( lf, 0, SEEK_SET );
			log = xmalloc( (size_t)n + 1 );
			if ( fread( log, 1, (size_t)n, lf ) != (size_t)n ) log[0] = 0;
			log[n] = 0;
			fclose( lf );
		}
		if ( log ) c.official_ms = parse_finish( log );
		stats_overlay_state( &c.stats, c.official_ms );
		free( log );

	  }
		if ( route_arg ) {
			if ( !c.stats.origin_cols )
				die( "--route needs the capture's x,y,z columns; recapture the run "
					"with the current engine (cl_capturestats.c)" );
			route_load( &c.route, route_arg );
			stats_project( &c.stats, &c.route );
			c.route_on = 1;
			if ( !c.quiet )
				printf( "  route: %s, %zu points, %.0f units, %d corner(s)\n",
					route_arg, c.route.n, c.route.total, c.route.corners );
		}

		/* font: --font, then the environment, then the tool's bundled
		 * file, then the system Arial Bold */
		const char *want = font_arg ? font_arg : getenv( "PUFFLING_FONT" );
		if ( !want ) want = getenv( "ARENA_FONT" );
		if ( !want ) want = "tools/fonts/movement-capture-font.ttf";
		struct stat sb;
		if ( stat( want, &sb ) == 0 ) {
			snprintf( c.font_path, sizeof c.font_path, "%s", want );
		} else {
			if ( font_arg ) die( "no such font: %s", font_arg );
			snprintf( c.font_path, sizeof c.font_path,
				"/System/Library/Fonts/Supplemental/Arial Bold.ttf" );
			if ( stat( c.font_path, &sb ) != 0 )
				die( "no overlay font (tried %s and the system Arial Bold)", want );
			warn( "falling back to the system Arial Bold" );
		}
		font_load( c.font_path );
		c.L = overlay_layout( c.avi.width, c.avi.height );
	}
	if ( look_arg ) {
		look_load( &c.look, look_arg );
		if ( !c.quiet ) {
			printf( "  look: %s", look_arg );
			if ( c.look.bloom > 0 ) printf( ", bloom %.2f", c.look.bloom );
			if ( c.look.vignette > 0 ) printf( ", vignette %.2f", c.look.vignette );
			if ( c.look.sharpen > 0 ) printf( ", sharpen %.2f", c.look.sharpen );
			if ( c.look.lut_n ) printf( ", %d^3 LUT", c.look.lut_n );
			printf( "\n" );
		}
	}
	if ( c.pipe_in && c.look.on )
		warn( "--look runs while recording in pipe mode; use --avi and --from for the final" );
	if ( c.bitrate <= 0 ) {
		c.bitrate = (long long)c.avi.width * c.avi.height * c.avi.fps / 5;
		if ( c.bitrate < 6000000 ) c.bitrate = 6000000;
	}

	if ( !out_arg )
		snprintf( c.out_path, sizeof c.out_path, "%s/%s-%dx%d.mp4",
			videos_dir, c.base, c.avi.width, c.avi.height );
	else
		snprintf( c.out_path, sizeof c.out_path, "%s", out_arg );

	if ( c.frame_dump ) {
		c.scratch_size = (size_t)( c.avi.stride * c.avi.height );
		c.scratch = xmalloc( c.scratch_size );
		dump_frame( &c, c.frame_arg );
		return 0;
	}

	if ( c.avi.width & 1 || c.avi.height & 1 )
		die( "%dx%d is not even; H.420 needs even dimensions (recapture)",
			c.avi.width, c.avi.height );

	if ( !c.quiet ) {
		printf( "%s: %d x %d at %d fps, %zu frame(s) in %zu AVI part(s)%s\n",
			VERSION, c.avi.width, c.avi.height, c.avi.fps,
			c.avi.total_frames, c.avi.nparts,
			c.avi.total_audio_chunks ? ", with sound" : ", silent capture" );
		if ( !c.plain ) {
			size_t rolls = c.avi.nparts - 1;
			size_t expected = c.avi.total_frames + rolls;
			printf( "  stats rows %zu, frames %zu; the engine dropped %zu frame(s) at its 2 GB AVI rolls%s\n",
				c.stats.n, c.avi.total_frames, rolls,
				c.stats.n < expected ? "; the capture was cut short, late frames repeat the last row"
				: c.stats.n > expected ? "; extra rows at the end are ignored" : "" );
			if ( c.official_ms >= 0 )
				printf( "  run finished in %d:%02d.%03d (native.log); the timer freezes at stats row %d\n",
					c.official_ms / 60000, ( c.official_ms / 1000 ) % 60,
					c.official_ms % 1000, c.stats.finish );
			else
				printf( "  no finish print in native.log; the timer freezes at stats row %d\n",
					c.stats.finish );
		}
	}

	double t0 = now_ms();

	/* ---------------- video: read parts, burn the overlay, encode -------- */
	venc_t v;
	memset( &v, 0, sizeof v );
	int vts = c.avi.fps * 1000;

	VTCompressionSessionRef sess = NULL;
	CVPixelBufferPoolRef pool = NULL;
	vt_ctx_t vtc = { 0 };
	{
		int w = c.avi.width, h = c.avi.height;
		CFNumberRef wn = CFNumberCreate( NULL, kCFNumberIntType, &w );
		CFNumberRef hn = CFNumberCreate( NULL, kCFNumberIntType, &h );
		SInt32 fmt = kCVPixelFormatType_32BGRA;
		CFNumberRef fn = CFNumberCreate( NULL, kCFNumberSInt32Type, &fmt );
		const void *ak[] = { kCVPixelBufferWidthKey, kCVPixelBufferHeightKey, kCVPixelBufferPixelFormatTypeKey };
		const void *av[] = { wn, hn, fn };
		CFDictionaryRef attrs = CFDictionaryCreate( NULL, ak, av, 3,
			&kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks );
		if ( CVPixelBufferPoolCreate( NULL, NULL, attrs, &pool ) != kCVReturnSuccess )
			die( "cannot create the pixel buffer pool" );
		CFRelease( attrs ); CFRelease( wn ); CFRelease( hn ); CFRelease( fn );

		vtc.v = &v;
		atomic_store( &vtc.outstanding, 0 );
		vtc.slot = dispatch_semaphore_create( 6 );
		vtc.done = dispatch_semaphore_create( 0 );
		OSStatus err = VTCompressionSessionCreate( NULL, w, h,
			kCMVideoCodecType_H264, NULL, NULL, NULL,
			(VTCompressionOutputCallback)vt_callback, &vtc, &sess );
		if ( err != noErr ) die( "cannot create the VideoToolbox session (%d)", (int)err );
		vt_set( sess, kVTCompressionPropertyKey_RealTime, kCFBooleanFalse );
		vt_set( sess, kVTCompressionPropertyKey_ProfileLevel, kVTProfileLevel_H264_High_AutoLevel );
		CFNumberRef br = CFNumberCreate( NULL, kCFNumberLongLongType, &c.bitrate );
		vt_set( sess, kVTCompressionPropertyKey_AverageBitRate, br );
		CFRelease( br );
		int gop = 2 * c.avi.fps;
		CFNumberRef gn = CFNumberCreate( NULL, kCFNumberIntType, &gop );
		vt_set( sess, kVTCompressionPropertyKey_MaxKeyFrameInterval, gn );
		CFRelease( gn );
		double fps = (double)c.avi.fps;
		CFNumberRef fr = CFNumberCreate( NULL, kCFNumberDoubleType, &fps );
		vt_set( sess, kVTCompressionPropertyKey_ExpectedFrameRate, fr );
		CFRelease( fr );
		vt_set( sess, kVTCompressionPropertyKey_AllowFrameReordering, kCFBooleanFalse );
		vt_set( sess, kVTCompressionPropertyKey_ColorPrimaries, kCVImageBufferColorPrimaries_ITU_R_709_2 );
		vt_set( sess, kVTCompressionPropertyKey_TransferFunction, kCVImageBufferTransferFunction_ITU_R_709_2 );
		vt_set( sess, kVTCompressionPropertyKey_YCbCrMatrix, kCVImageBufferYCbCrMatrix_ITU_R_709_2 );
		if ( VTCompressionSessionPrepareToEncodeFrames( sess ) != noErr )
			die( "the encoder refused to start" );
	}

	c.scratch_size = (size_t)( c.avi.stride * c.avi.height );
	c.scratch = xmalloc( c.scratch_size );
	frame_t f;
	f.w = c.avi.width;
	f.h = c.avi.height;

	for ( size_t j = 0; c.pipe_in || j < c.avi.total_frames; j++ ) {
		CVPixelBufferRef pb = NULL;
		if ( CVPixelBufferPoolCreatePixelBuffer( NULL, pool, &pb ) != kCVReturnSuccess || !pb )
			die( "the pixel buffer pool is dry" );
		CVPixelBufferLockBaseAddress( pb, 0 );
		f.px = CVPixelBufferGetBaseAddress( pb );
		f.bpr = CVPixelBufferGetBytesPerRow( pb );
		if ( c.pipe_in ) {
			/* the stream's next video frame decodes straight into the
			 * pixel buffer; its stats row was written before the frame */
			int kind;
			do { kind = pipe_chunk( &c, &f ); } while ( kind == 1 );
			if ( kind == 2 ) {
				CVPixelBufferUnlockBaseAddress( pb, 0 );
				CVPixelBufferRelease( pb );
				break;
			}
			char row[512];
			if ( c.stats_file && fgets( row, sizeof row, c.stats_file )
				&& row[0] != '\n' && row[0] != '\r' )
				stats_push( &c, row );
			apply_look( &c.look, &f );
			compose_overlay( &c, j, &f );
		} else {
			compose_frame( &c, j, &f );
		}
		CVPixelBufferUnlockBaseAddress( pb, 0 );
		atomic_fetch_add( &vtc.outstanding, 1 );
		OSStatus err = VTCompressionSessionEncodeFrame( sess, pb,
			CMTimeMake( (int64_t)( j * 1000 ), vts ), CMTimeMake( 1000, vts ),
			NULL, NULL, NULL );
		CVPixelBufferRelease( pb );
		if ( err != noErr ) die( "encode failed on frame %zu (%d)", j, (int)err );
		dispatch_semaphore_wait( vtc.slot, DISPATCH_TIME_FOREVER );
		/* the pool wants its buffer back before the next one; VT holds it
		 * while encoding, so pace to a handful in flight */
	}
	VTCompressionSessionCompleteFrames( sess, kCMTimeInvalid );
	dispatch_semaphore_wait( vtc.done, DISPATCH_TIME_FOREVER );
	VTCompressionSessionInvalidate( sess );
	CFRelease( sess );
	CVPixelBufferPoolRelease( pool );
	if ( !c.pipe_in && v.n != c.avi.total_frames )
		die( "encoded %zu of %zu frames", v.n, c.avi.total_frames );
	c.avi.total_frames = v.n;

	/* ---------------- audio: PCM chunks to AAC --------------------------- */
	aac_t aac;
	memset( &aac, 0, sizeof aac );
	apcm_t apcm;
	memset( &apcm, 0, sizeof apcm );
	int have_audio = 0;
	if ( c.pipe_in ) c.avi.total_audio_chunks = c.pcm_chunks;
	if ( c.want_audio && c.avi.total_audio_chunks && c.avi.audio_rate ) {
		if ( c.avi.audio_bits != 16 || c.avi.audio_channels != 2 )
			die( "unexpected AVI audio: %d bit / %d channel(s)",
				c.avi.audio_bits, c.avi.audio_channels );
		apcm.channels = c.avi.audio_channels;
		apcm.bits = c.avi.audio_bits;
		apcm.rate = c.avi.audio_rate;
		if ( c.pipe_in ) {
			apcm.pcm = c.pcm;
			c.pcm.p = NULL;
			c.pcm.len = 0;
		}
		for ( size_t k = 0; !c.pipe_in && k < c.avi.nparts; k++ ) {
			part_t *pt = &c.avi.parts[k];
			for ( size_t i = 0; i < pt->naudio; i++ ) {
				size_t before = apcm.pcm.len;
				buf_grow( &apcm.pcm, pt->audio[i].size );
				if ( !pread_exact( pt->fd, apcm.pcm.p + before, pt->audio[i].size,
					pt->audio[i].off ) )
					die( "cannot read an audio chunk from %s", pt->path );
				apcm.pcm.len += pt->audio[i].size;
			}
		}
		audio_encode( &apcm, &aac );
		have_audio = aac.n > 0;
	}

	/* ---------------- mux: ftyp + moov + mdat (faststart by construction) */
	buf_t ftyp = { 0 };
	box_ftyp( &ftyp );
	mux_t m;
	memset( &m, 0, sizeof m );
	m.width = c.avi.width;
	m.height = c.avi.height;
	m.fps = c.avi.fps;
	m.frames = v.n;
	m.key = v.key;
	m.vlens = v.lens;
	m.alens = have_audio ? aac.lens : NULL;
	m.apackets = have_audio ? aac.n : 0;
	m.audio_rate = c.avi.audio_rate;
	m.audio_channels = c.avi.audio_channels;
	buf_t moov = { 0 };
	{
		buf_t probe = build_moov( &m, &v, 0, 0 );
		uint32_t moov_size = (uint32_t)probe.len;
		free( probe.p );
		uint64_t payload = 8 + v.data.len + ( have_audio ? aac.data.len : 0 );
		if ( ftyp.len + moov_size + payload > 0xFFFFFFFFull )
			die( "the output would pass 4 GB, past this muxer's 32-bit chunk offsets" );
		uint32_t video_off = (uint32_t)( ftyp.len + moov_size + 8 );
		uint32_t audio_off = video_off + (uint32_t)v.data.len;
		moov = build_moov( &m, &v, video_off, audio_off );
	}

	FILE *out = fopen( c.out_path, "wb" );
	if ( !out ) die( "cannot write %s", c.out_path );
	fwrite( ftyp.p, 1, ftyp.len, out );
	fwrite( moov.p, 1, moov.len, out );
	{
		uint64_t mdat = 8 + v.data.len + ( have_audio ? aac.data.len : 0 );
		uint8_t md[8];
		md[0] = (uint8_t)( mdat >> 24 ); md[1] = (uint8_t)( mdat >> 16 );
		md[2] = (uint8_t)( mdat >> 8 ); md[3] = (uint8_t)mdat;
		md[4] = 'm'; md[5] = 'd'; md[6] = 'a'; md[7] = 't';
		fwrite( md, 1, 8, out );
	}
	fwrite( v.data.p, 1, v.data.len, out );
	if ( have_audio ) fwrite( aac.data.p, 1, aac.data.len, out );
	if ( fclose( out ) != 0 ) die( "failed while writing %s", c.out_path );

	/* report */
	double wall = ( now_ms() - t0 ) / 1000.0;
	struct rusage ru;
	getrusage( RUSAGE_SELF, &ru );
	double cpu = ( ru.ru_utime.tv_sec + ru.ru_utime.tv_usec / 1e6 )
		+ ( ru.ru_stime.tv_sec + ru.ru_stime.tv_usec / 1e6 );
	struct stat sb;
	uint64_t outbytes = stat( c.out_path, &sb ) == 0 ? (uint64_t)sb.st_size : 0;
	if ( c.quiet ) {
		printf( "%s\n", c.out_path );
	} else {
		printf( "  %d fps render+encode of %zu frame(s) in %.1f s wall, %.1f s CPU; "
			"output %.1f MB, %lld bps video%s\n",
			(int)( c.avi.total_frames / wall ), c.avi.total_frames, wall, cpu,
			outbytes / 1e6, c.bitrate, have_audio ? ", AAC 192k" : ", no sound" );
		if ( c.route_on )
			printf( "  route: %d clamped backwards projection step(s), max cross-track %.1f units\n",
				c.stats.clamped, c.stats.max_xtrack );
		printf( "wrote %s\n", c.out_path );
	}
	return 0;
}
