/* SPDX-License-Identifier: GPL-2.0-or-later */
/* puffling view: PNG pictures of a map's collision model, for reading a
 * course before routing it. The top view colors each column's floor by
 * height (the highest floor under --zmax, so stacked levels are read one
 * slice at a time), shades it by slope, and outlines ledges. The side
 * view cuts the map along x (or y) and shows solid, playable air and the
 * void outside the map. Both overlay the timer triggers, teleports, push
 * pads, items, the spawn, and optionally a ruler and a rollout CSV
 * colored by speed.
 *
 * Playable air is a point outside every solid brush in a leaf with a
 * PVS cluster: the void outside the map's hull is also empty, but its
 * leaves have cluster -1. That is what separates a room's floor from the
 * roof of the whole map in a top-down trace. */
#include "sim.h"
#include "view.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STB_IMAGE_WRITE_STATIC
#if defined( __clang__ )
/* The vendored writer leaves its unused entry points in the object; that
 * is its business, not a warning about this file. */
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wunused-function"
#endif
#include <stb_image_write.h>
#if defined( __clang__ )
#pragma clang diagnostic pop
#endif

typedef struct {
	int w, h;
	unsigned char *px;   /* RGB */
	float x0, y0, scale; /* world coordinate of pixel (0,0) corner, units/px */
	int sideAxis;        /* -1 top view, else the horizontal world axis */
} image;

static int inAir( const vec3_t p ) {
	if ( CM_PointContents( p, 0 ) & MASK_PLAYERSOLID ) return 0;
	return CM_LeafCluster( CM_PointLeafnum( p ) ) >= 0;
}

int viewColumnFloors( float x, float y, float zTop, float zBottom, viewFloor *out, int max ) {
	int n = 0;
	float z = zTop;
	while ( z > zBottom && n < max ) {
		vec3_t a, b;
		trace_t tr;
		/* scan down through solid or void to the next playable air */
		VectorSet( a, x, y, z );
		if ( !inAir( a ) ) { z -= 8.0f; continue; }
		VectorSet( b, x, y, zBottom );
		/* the server trace, so a brush-entity mover top is a floor */
		simTraceBox( &tr, a, b, vec3_origin, vec3_origin, MASK_PLAYERSOLID | CONTENTS_LAVA | CONTENTS_SLIME );
		if ( tr.fraction >= 1.0f ) break;
		out[n].z = tr.endpos[2];
		out[n].nz = tr.plane.normal[2];
		out[n].slick = ( tr.surfaceFlags & SURF_SLICK ) != 0;
		out[n].hazard = ( tr.contents & ( CONTENTS_LAVA | CONTENTS_SLIME ) ) != 0;
		n++;
		z = tr.endpos[2] - 1.0f;
	}
	return n;
}

static void put( image *im, int x, int y, int r, int g, int b ) {
	unsigned char *p;
	if ( x < 0 || y < 0 || x >= im->w || y >= im->h ) return;
	p = im->px + ( y * im->w + x ) * 3;
	p[0] = (unsigned char)(r); p[1] = (unsigned char)(g); p[2] = (unsigned char)(b);
}

/* world to pixel: top view x right, y up; side view axis right, z up */
static void toPx( const image *im, float wx, float wy, float wz, int *px, int *py ) {
	if ( im->sideAxis < 0 ) {
		*px = ( int )(float)(floorf( ( wx - im->x0 ) / im->scale ));
		*py = im->h - 1 - ( int )(float)(floorf( ( wy - im->y0 ) / im->scale ));
	} else {
		float h = im->sideAxis == 0 ? wx : wy;
		*px = ( int )(float)(floorf( ( h - im->x0 ) / im->scale ));
		*py = im->h - 1 - ( int )(float)(floorf( ( wz - im->y0 ) / im->scale ));
	}
}

static void line( image *im, int x0, int y0, int x1, int y1, int r, int g, int b ) {
	int dx = abs( x1 - x0 ), dy = -abs( y1 - y0 ), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, e = dx + dy;
	for ( ;; ) {
		put( im, x0, y0, r, g, b );
		if ( x0 == x1 && y0 == y1 ) break;
		{
			int e2 = 2 * e;
			if ( e2 >= dy ) { e += dy; x0 += sx; }
			if ( e2 <= dx ) { e += dx; y0 += sy; }
		}
	}
}

static void boxOutline( image *im, const vec3_t mins, const vec3_t maxs, int r, int g, int b ) {
	int ax, ay, bx, by;
	toPx( im, mins[0], mins[1], mins[2], &ax, &ay );
	toPx( im, maxs[0], maxs[1], maxs[2], &bx, &by );
	line( im, ax, ay, bx, ay, r, g, b );
	line( im, bx, ay, bx, by, r, g, b );
	line( im, bx, by, ax, by, r, g, b );
	line( im, ax, by, ax, ay, r, g, b );
}

static void dot( image *im, float wx, float wy, float wz, int rad, int r, int g, int b ) {
	int cx, cy, x, y;
	toPx( im, wx, wy, wz, &cx, &cy );
	for ( y = -rad; y <= rad; y++ )
		for ( x = -rad; x <= rad; x++ )
			if ( x * x + y * y <= rad * rad ) put( im, cx + x, cy + y, r, g, b );
}

/* 3x5 digits for the grid labels: coordinates are what the reader needs
 * to turn a picture back into probe commands */
static const char *digits[] = {
	"111101101101111", "010110010010111", "111001111100111", "111001111001111", "101101111001001",
	"111100111001111", "111100111101111", "111001001001001", "111101111101111", "111101111001111",
};

static void label( image *im, int x, int y, int value, int r, int g, int b ) {
	char buf[16];
	int i, k;
	snprintf( buf, sizeof( buf ), "%d", value );
	for ( i = 0; buf[i]; i++ ) {
		int ox = x + i * 4;
		if ( buf[i] == '-' ) { put( im, ox, y + 2, r, g, b ); put( im, ox + 1, y + 2, r, g, b ); put( im, ox + 2, y + 2, r, g, b ); continue; }
		for ( k = 0; k < 15; k++ )
			if ( digits[buf[i] - '0'][k] == '1' ) put( im, ox + k % 3, y + k / 3, r, g, b );
	}
}

static void grid( image *im, float hx0, float hx1, float vy0, float vy1, float step ) {
	float g;
	int px, py, y;
	for ( g = ceilf( hx0 / step ) * step; g <= hx1; g += step ) {
		toPx( im, g, g, g, &px, &py );
		for ( y = 0; y < im->h; y += 2 ) {
			unsigned char *p = im->px + ( y * im->w + px ) * 3;
			if ( px >= 0 && px < im->w ) { p[0] = p[0] / 2 + 60; p[1] = p[1] / 2 + 60; p[2] = p[2] / 2 + 60; }
		}
		label( im, px + 2, 2, ( int )g, 255, 255, 255 );
	}
	for ( g = ceilf( vy0 / step ) * step; g <= vy1; g += step ) {
		int x;
		if ( im->sideAxis < 0 ) toPx( im, 0, g, 0, &px, &py );
		else toPx( im, 0, 0, g, &px, &py );
		for ( x = 0; x < im->w; x += 2 ) {
			unsigned char *p = im->px + ( py * im->w + x ) * 3;
			if ( py >= 0 && py < im->h ) { p[0] = p[0] / 2 + 60; p[1] = p[1] / 2 + 60; p[2] = p[2] / 2 + 60; }
		}
		label( im, 2, py + 2, ( int )g, 255, 255, 255 );
	}
}

/* height ramp: dark blue (low) through green and yellow to white (high) */
static void heightColor( float t, int *r, int *g, int *b ) {
	static const float stops[5][3] = {
		{ 30, 40, 120 }, { 30, 140, 160 }, { 90, 190, 70 }, { 230, 210, 70 }, { 250, 250, 250 },
	};
	float f;
	int i;
	if ( t < 0 ) t = 0;
	if ( t > 1 ) t = 1;
	f = t * 4.0f;
	i = ( int )f;
	if ( i > 3 ) i = 3;
	f -= (float)(i);
	*r = ( int )( stops[i][0] + ( stops[i + 1][0] - stops[i][0] ) * f );
	*g = ( int )( stops[i][1] + ( stops[i + 1][1] - stops[i][1] ) * f );
	*b = ( int )( stops[i][2] + ( stops[i + 1][2] - stops[i][2] ) * f );
}

static void speedColor( float s, int *r, int *g, int *b ) {
	/* 0 ups blue, 320 cyan, 800 green, 1500 yellow, 2500+ red */
	float t = s < 320 ? s / 320 * 0.25f : s < 800 ? 0.25f + ( s - 320 ) / 480 * 0.25f
		: s < 1500 ? 0.5f + ( s - 800 ) / 700 * 0.25f : 0.75f + ( s - 1500 ) / 1000 * 0.25f;
	static const float stops[5][3] = { { 40, 60, 255 }, { 0, 220, 255 }, { 0, 230, 60 }, { 255, 230, 0 }, { 255, 30, 30 } };
	float f;
	int i;
	if ( t > 1 ) t = 1;
	f = t * 4.0f;
	i = ( int )f;
	if ( i > 3 ) i = 3;
	f -= (float)(i);
	*r = ( int )( stops[i][0] + ( stops[i + 1][0] - stops[i][0] ) * f );
	*g = ( int )( stops[i][1] + ( stops[i + 1][1] - stops[i][1] ) * f );
	*b = ( int )( stops[i][2] + ( stops[i + 1][2] - stops[i][2] ) * f );
}

static void overlays( image *im, const simWorld *w, const viewOptions *o ) {
	int i;
	for ( i = 0; i < w->nTimers; i++ ) {
		int r = 255, g = 230, b = 0;
		if ( w->timers[i].kind == 'S' ) { r = 0; g = 255; b = 0; }
		if ( w->timers[i].kind == 'F' ) { r = 255; g = 40; b = 40; }
		boxOutline( im, w->timers[i].mins, w->timers[i].maxs, r, g, b );
	}
	for ( i = 0; i < w->nTeleports; i++ ) {
		boxOutline( im, w->teleports[i].mins, w->teleports[i].maxs, 80, 120, 255 );
		dot( im, w->teleports[i].dest[0], w->teleports[i].dest[1], w->teleports[i].dest[2], 3, 80, 120, 255 );
	}
	for ( i = 0; i < w->nPushes; i++ )
		boxOutline( im, w->pushes[i].mins, w->pushes[i].maxs, 255, 0, 255 );
	for ( i = 0; i < w->nHaste; i++ )
		dot( im, w->hasteOrigins[i][0], w->hasteOrigins[i][1], w->hasteOrigins[i][2], 3, 255, 140, 0 );
	for ( i = 0; i < w->nRL; i++ ) dot( im, w->rlOrigins[i][0], w->rlOrigins[i][1], w->rlOrigins[i][2], 3, 200, 0, 0 );
	if ( w->hasEnviroSpawn ) dot( im, w->enviroOrigin[0], w->enviroOrigin[1], w->enviroOrigin[2], 3, 0, 200, 0 );
	dot( im, w->spawnOrigin[0], w->spawnOrigin[1], w->spawnOrigin[2], 4, 255, 255, 255 );

	if ( o->ruler ) {
		FILE *f = fopen( o->ruler, "r" );
		char buf[256];
		int have = 0, lx = 0, ly = 0;
		while ( f && fgets( buf, sizeof( buf ), f ) ) {
			float x, y, z;
			int px, py;
			if ( buf[0] == '#' || sscanf( buf, "%f %f %f", &x, &y, &z ) != 3 ) continue;
			toPx( im, x, y, z, &px, &py );
			if ( have ) line( im, lx, ly, px, py, 255, 255, 255 );
			dot( im, x, y, z, 1, 255, 255, 255 );
			lx = px; ly = py; have = 1;
		}
		if ( f ) fclose( f );
		else fprintf( stderr, "view: cannot open ruler %s\n", o->ruler );
	}
	if ( o->csv ) {
		FILE *f = fopen( o->csv, "r" );
		char buf[512];
		int have = 0, lx = 0, ly = 0;
		while ( f && fgets( buf, sizeof( buf ), f ) ) {
			float t, row, x, y, z, vx, vy, vz;
			int px, py, r, g, b;
			if ( sscanf( buf, "%f,%f,%f,%f,%f,%f,%f,%f", &t, &row, &x, &y, &z, &vx, &vy, &vz ) != 8 ) continue;
			toPx( im, x, y, z, &px, &py );
			speedColor( sqrtf( vx * vx + vy * vy ), &r, &g, &b );
			if ( have ) line( im, lx, ly, px, py, r, g, b );
			lx = px; ly = py; have = 1;
		}
		if ( f ) fclose( f );
		else fprintf( stderr, "view: cannot open csv %s\n", o->csv );
	}
}

static int writePng( const image *im, const char *path ) {
	if ( !stbi_write_png( path, im->w, im->h, 3, im->px, im->w * 3 ) ) {
		fprintf( stderr, "view: cannot write %s\n", path );
		return 1;
	}
	printf( "view: wrote %s (%dx%d, %.0f units/px, origin %.0f %.0f)\n", path, im->w, im->h, (double)(im->scale), (double)(im->x0), (double)(im->y0) );
	return 0;
}

static int viewTop( const simWorld *w, const viewOptions *o, const float *bmins, const float *bmaxs, const char *path ) {
	image im;
	float *hz;
	signed char *kind;
	int x, y, rc;
	float zLo = bmins[2] - 8, zHi = o->zmax < bmaxs[2] ? o->zmax : bmaxs[2] - 1;
	float hzMin = 1e30f, hzMax = -1e30f;

	memset( &im, 0, sizeof( im ) );
	im.scale = o->scale;
	im.sideAxis = -1;
	im.x0 = bmins[0];
	im.y0 = bmins[1];
	im.w = ( int )(float)(ceilf( ( bmaxs[0] - bmins[0] ) / o->scale ));
	im.h = ( int )(float)(ceilf( ( bmaxs[1] - bmins[1] ) / o->scale ));
	if ( im.w < 1 || im.h < 1 || im.w * ( long )im.h > 40000000L ) {
		fprintf( stderr, "view: %dx%d is too big, raise --scale or narrow --box\n", im.w, im.h );
		return 1;
	}
	im.px = calloc( (unsigned long)(im.w * im.h), 3 );
	hz = malloc( (unsigned long)(im.w * im.h) * sizeof( float ) );
	kind = calloc( (unsigned long)(im.w * im.h), 1 );   /* 0 none, 1 floor, 2 ramp, 3 steep, 4 slick, 5 hazard */

	for ( y = 0; y < im.h; y++ ) {
		for ( x = 0; x < im.w; x++ ) {
			viewFloor fl[1];
			float wx = im.x0 + ( (float)(x) + 0.5f ) * o->scale, wy = im.y0 + ( (float)(im.h - 1 - y) + 0.5f ) * o->scale;
			int i = y * im.w + x;
			hz[i] = -1e30f;
			if ( viewColumnFloors( wx, wy, zHi, zLo, fl, 1 ) < 1 || fl[0].z < o->zmin ) continue;
			hz[i] = fl[0].z;
			kind[i] = fl[0].hazard ? 5 : fl[0].slick ? 4 : fl[0].nz < 0.7f ? 3 : fl[0].nz < 0.999f ? 2 : 1;
			if ( hz[i] < hzMin ) hzMin = hz[i];
			if ( hz[i] > hzMax ) hzMax = hz[i];
		}
	}
	if ( hzMax <= hzMin ) hzMax = hzMin + 1;
	for ( y = 0; y < im.h; y++ ) {
		for ( x = 0; x < im.w; x++ ) {
			int i = y * im.w + x, r, g, b;
			if ( hz[i] < -1e29f ) { put( &im, x, y, 0, 0, 0 ); continue; }
			heightColor( ( hz[i] - hzMin ) / ( hzMax - hzMin ), &r, &g, &b );
			if ( kind[i] == 2 ) { r = r * 3 / 4; g = g * 3 / 4; b = b * 3 / 4 + 50; }
			if ( kind[i] == 3 ) { r = 200; g = 40; b = 40; }
			if ( kind[i] == 4 ) { r = 120; g = 240; b = 255; }
			if ( kind[i] == 5 ) { r = 255; g = 90; b = 0; }
			/* ledges: a neighbor more than a step away reads as an edge */
			if ( ( x + 1 < im.w && fabsf( hz[i + 1] - hz[i] ) > 18 ) || ( y + 1 < im.h && fabsf( hz[i + im.w] - hz[i] ) > 18 ) ) {
				r /= 3; g /= 3; b /= 3;
			}
			put( &im, x, y, r, g, b );
		}
	}
	grid( &im, bmins[0], bmaxs[0], bmins[1], bmaxs[1], o->grid );
	overlays( &im, w, o );
	printf( "view: top floors z %.0f..%.0f (dark blue low, white high); red steep, cyan slick, orange lava/slime\n", (double)(hzMin), (double)(hzMax) );
	rc = writePng( &im, path );
	free( im.px ); free( hz ); free( kind );
	return rc;
}

static int viewSide( const simWorld *w, const viewOptions *o, const float *bmins, const float *bmaxs, const char *path ) {
	image im;
	int x, y, rc, axis = o->sideAxis, other = 1 - o->sideAxis;
	float s, s0 = o->hasSlab ? o->slab[0] : bmins[other], s1 = o->hasSlab ? o->slab[1] : bmaxs[other];

	memset( &im, 0, sizeof( im ) );
	im.scale = o->scale;
	im.sideAxis = axis;
	im.x0 = bmins[axis];
	im.y0 = bmins[2];
	im.w = ( int )(float)(ceilf( ( bmaxs[axis] - bmins[axis] ) / o->scale ));
	im.h = ( int )(float)(ceilf( ( bmaxs[2] - bmins[2] ) / o->scale ));
	if ( im.w < 1 || im.h < 1 || im.w * ( long )im.h > 40000000L ) {
		fprintf( stderr, "view: %dx%d is too big, raise --scale or narrow --box\n", im.w, im.h );
		return 1;
	}
	im.px = calloc( (unsigned long)(im.w * im.h), 3 );
	for ( y = 0; y < im.h; y++ ) {
		for ( x = 0; x < im.w; x++ ) {
			int solid = 0, air = 0, n = 0;
			float h = im.x0 + ( (float)(x) + 0.5f ) * o->scale, z = im.y0 + ( (float)(im.h - 1 - y) + 0.5f ) * o->scale;
			/* sample across the slab: the fraction of solid shows how
			 * much of the cut a wall or floor covers */
			for ( s = s0 + 0.5f; s <= s1; s += o->slabStep ) {
				vec3_t p;
				p[axis] = h; p[other] = s; p[2] = z;
				n++;
				if ( CM_PointContents( p, 0 ) & MASK_PLAYERSOLID ) solid++;
				else if ( CM_LeafCluster( CM_PointLeafnum( p ) ) >= 0 ) air++;
			}
			if ( !n ) continue;
			{
				float fs = ( float )solid / (float)(n), fa = ( float )air / (float)(n);
				int g = ( int )( 40 + 180 * fs );
				put( &im, x, y, g, g, ( int )( (float)(g) + 70 * fa ) > 255 ? 255 : ( int )( (float)(g) + 70 * fa ) );
				if ( !solid && !air ) put( &im, x, y, 0, 0, 0 );
			}
		}
	}
	grid( &im, bmins[axis], bmaxs[axis], bmins[2], bmaxs[2], o->grid );
	overlays( &im, w, o );
	printf( "view: side cut along %c, slab %c %.0f..%.0f (grey solid share, blue-grey playable air, black void)\n",
		axis ? 'y' : 'x', other ? 'y' : 'x', (double)(s0), (double)(s1) );
	rc = writePng( &im, path );
	free( im.px );
	return rc;
}

int viewWritePng( const char *path, int w, int h, const unsigned char *rgb, float x0, float y0, float scale ) {
	image im;
	memset( &im, 0, sizeof( im ) );
	im.w = w; im.h = h;
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wcast-qual"
	/* writePng only reads the pixels; the buffer stays const to callers. */
	im.px = ( unsigned char * )rgb;
#pragma clang diagnostic pop
	im.x0 = x0; im.y0 = y0; im.scale = scale;
	return writePng( &im, path );
}

/* cold: the one-shot PNG renderer behind `puffling view`; it never runs
 * inside a search and its large body should not sit in hot text. */
__attribute__(( cold ))
int viewRender( const simWorld *w, const viewOptions *o ) {
	vec3_t mins, maxs;
	CM_ModelBounds( CM_InlineModel( 0 ), mins, maxs );
	if ( o->hasBox ) {
		mins[0] = o->box[0]; mins[1] = o->box[1];
		maxs[0] = o->box[2]; maxs[1] = o->box[3];
	}
	if ( o->zmin > mins[2] ) mins[2] = o->zmin;
	if ( o->zmax < maxs[2] ) maxs[2] = o->zmax;
	if ( o->top && viewTop( w, o, mins, maxs, o->top ) ) return 1;
	if ( o->side && viewSide( w, o, mins, maxs, o->side ) ) return 1;
	return 0;
}
