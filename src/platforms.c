/* SPDX-License-Identifier: GPL-2.0-or-later */
/* puffling platforms: the map's floors as platforms, for routing from the
 * map itself. See platforms.h for the pieces; this file extracts the
 * cells and the platforms, and writes the JSON, the pictures and the
 * anatomy report. platroute.c flies the edges and searches the route.
 *
 * A cell is a standing origin, found the way the movement code finds
 * one: a point trace finds each floor in a column (under playable air
 * only, so the roof of the map's hull is no floor), and the player box
 * then has to rest on it without starting in solid. Steep floors (normal
 * z under 0.7) are not standing places and are not cells. Two cells in
 * neighbor columns join when the box slides from one to the other at the
 * higher one's height plus a quarter unit, the walk and step move's own
 * reach (18 units). A side that does not join is a ledge when the box
 * moves out over it at step height, a wall when it does not; a wall the
 * neighbor column tops within a jump's rise is a step up. */
#include "platpriv.h"
#include "view.h"
#include "nav.h"
#include "plan.h"
#include "verify.h"
#include "cJSON.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <pthread.h>
#include <sys/stat.h>
#include <unistd.h>

extern _Thread_local int cmStamp;

static const int dirX[PLAT_DIRS] = { 1, 0, -1, 0 };
static const int dirY[PLAT_DIRS] = { 0, 1, 0, -1 };
static const vec3_t boxMins = { -PLAT_BOX_HALF, -PLAT_BOX_HALF, -24 };
static const vec3_t boxMaxs = { PLAT_BOX_HALF, PLAT_BOX_HALF, 32 };

void platDefaults( platParams *p ) {
	memset( p, 0, sizeof( *p ) );
	p->cell = 16.0f;
	p->threads = 8;
	p->k = 200000.0f;
	p->turnAccel = 320.0f;
	p->epsilon = 1.5f;
	p->hSpeed = 1800.0f;
	p->maxExpand = 4000000;
	p->startSpeed = 480.0f;
	p->startMargin = 128.0f;
	p->useNav = 1;
	p->useCache = 1;
	p->wallTurns = 0;
	p->wallRange = 2200.0f;
	p->wallAims = 5;
}

/* ---- cells ---- */

typedef struct {
	float x, y, z, nz, head;
	int slick;
} colLevel;

typedef struct {
	platWorld *pw;
	int tid, rows0, rows1;
	colLevel *levels;        /* nx*ny*PLAT_MAX_LEVELS */
	int *counts;
	float *hazard;
} colJob;

/* the box resting on the floor a point trace found at floorZ */
static int standAt( float x, float y, float floorZ, colLevel *out ) {
	/* the box may rest anywhere it overlaps the point's floor: a strip
	 * narrower than the box along a wall holds a runner whose origin is
	 * up to 15 units off it */
	static const float off[13][2] = { { 0, 0 }, { 6, 0 }, { -6, 0 }, { 0, 6 }, { 0, -6 },
		{ 13, 0 }, { -13, 0 }, { 0, 13 }, { 0, -13 }, { 9, 9 }, { -9, 9 }, { 9, -9 }, { -9, -9 } };
	int i;
	for ( i = 0; i < 13; i++ ) {
		vec3_t s, e, up;
		trace_t tr;
		/* from step height: on a slope the box's corners sit above the
		 * point floor by up to 15 times the slope's tangent */
		VectorSet( s, x + off[i][0], y + off[i][1], floorZ + 24.0f + PLAT_STEP );
		VectorSet( e, s[0], s[1], floorZ + 24.0f - 4.0f );
		simTraceBox( &tr, s, e, boxMins, boxMaxs, MASK_PLAYERSOLID );
		if ( tr.startsolid || tr.allsolid || tr.fraction >= 1.0f ) continue;
		if ( tr.plane.normal[2] < SIM_WALK_NORMAL ) return 0;
		/* the floor under a lava pool kills, the way the game does */
		if ( CM_PointContents( tr.endpos, 0 ) & ( CONTENTS_LAVA | CONTENTS_SLIME ) ) return 0;
		out->x = tr.endpos[0];
		out->y = tr.endpos[1];
		out->z = tr.endpos[2];
		out->nz = tr.plane.normal[2];
		out->slick = ( tr.surfaceFlags & SURF_SLICK ) != 0;
		VectorCopy( tr.endpos, s );
		VectorSet( up, s[0], s[1], s[2] + PLAT_HEAD_CAP );
		simTraceBox( &tr, s, up, boxMins, boxMaxs, MASK_PLAYERSOLID );
		out->head = tr.startsolid ? 0.0f : PLAT_HEAD_CAP * tr.fraction;
		return 1;
	}
	return 0;
}

static void *colWorker( void *arg ) {
	colJob *j = arg;
	platWorld *pw = j->pw;
	int ix, iy, k;
	if ( j->tid > 0 ) cmStamp = ( j->tid + 1 ) << 28;
	for ( iy = j->rows0; iy < j->rows1; iy++ ) {
		for ( ix = 0; ix < pw->nx; ix++ ) {
			int col = iy * pw->nx + ix, n = 0, nf;
			float x = pw->x0 + ( ix + 0.5f ) * pw->prm.cell;
			float y = pw->y0 + ( iy + 0.5f ) * pw->prm.cell;
			viewFloor fl[24];
			colLevel *lv = j->levels + ( size_t )col * PLAT_MAX_LEVELS;
			j->hazard[col] = -1e9f;
			nf = viewColumnFloors( x, y, pw->zTop, pw->zBottom, fl, 24 );
			for ( k = 0; k < nf && n < PLAT_MAX_LEVELS; k++ ) {
				colLevel c;
				int m, dup = 0;
				if ( fl[k].hazard ) {
					if ( j->hazard[col] < fl[k].z ) j->hazard[col] = fl[k].z;
					continue;
				}
				if ( fl[k].nz < SIM_WALK_NORMAL ) continue;
				if ( !standAt( x, y, fl[k].z, &c ) ) continue;
				for ( m = 0; m < n; m++ )
					if ( fabsf( lv[m].z - c.z ) < 2.0f ) dup = 1;
				if ( !dup ) lv[n++] = c;
			}
			j->counts[col] = n;
		}
	}
	return NULL;
}

/* the level in a column closest to z within tol, -1 none */
static int levelNear( const platWorld *pw, int col, float z, float tol ) {
	int i, best = -1;
	float bd = tol;
	for ( i = pw->colStart[col]; i < pw->colStart[col + 1]; i++ ) {
		float d = fabsf( pw->cells[i].z - z );
		if ( d <= bd ) { bd = d; best = i; }
	}
	return best;
}

typedef struct {
	platWorld *pw;
	int tid, from, to;
} sideJob;

static void *sideWorker( void *arg ) {
	sideJob *j = arg;
	platWorld *pw = j->pw;
	int i, d;
	float C = pw->prm.cell;
	if ( j->tid > 0 ) cmStamp = ( j->tid + 1 ) << 28;
	for ( i = j->from; i < j->to; i++ ) {
		platCell *c = &pw->cells[i];
		for ( d = 0; d < PLAT_DIRS; d++ ) {
			int nx = c->ix + dirX[d], ny = c->iy + dirY[d], col, o, k;
			vec3_t a, b;
			trace_t tr;
			float below = -1e9f, rise = 1e9f;
			pw->nb[i][d] = -1;
			c->drop[d] = -1.0f;
			if ( nx < 0 || ny < 0 || nx >= pw->nx || ny >= pw->ny ) {
				c->side[d] = PLAT_SIDE_WALL;
				continue;
			}
			col = ny * pw->nx + nx;
			o = levelNear( pw, col, c->z, PLAT_STEP + 0.5f );
			if ( o >= 0 ) {
				float h = ( c->z > pw->cells[o].z ? c->z : pw->cells[o].z ) + 0.25f;
				VectorSet( a, c->x, c->y, h );
				VectorSet( b, pw->cells[o].x, pw->cells[o].y, h );
				simTraceBox( &tr, a, b, boxMins, boxMaxs, MASK_PLAYERSOLID );
				if ( !tr.startsolid && tr.fraction >= 1.0f ) {
					pw->nb[i][d] = o;
					c->side[d] = PLAT_SIDE_INNER;
					continue;
				}
			}
			for ( k = pw->colStart[col]; k < pw->colStart[col + 1]; k++ ) {
				float z = pw->cells[k].z;
				if ( z < c->z - PLAT_STEP && z > below ) below = z;
				if ( z > c->z + PLAT_STEP && z < rise ) rise = z;
			}
			VectorSet( a, c->x, c->y, c->z + PLAT_STEP + 0.25f );
			VectorSet( b, c->x + dirX[d] * C, c->y + dirY[d] * C, a[2] );
			simTraceBox( &tr, a, b, boxMins, boxMaxs, MASK_PLAYERSOLID );
			if ( tr.startsolid || tr.fraction < 1.0f ) {
				c->side[d] = rise - c->z <= PLAT_STEP + PLAT_JUMP_RISE ? PLAT_SIDE_STEP : PLAT_SIDE_WALL;
			} else {
				c->side[d] = PLAT_SIDE_LEDGE;
				c->drop[d] = below > -1e8f ? c->z - below : -1.0f;
			}
		}
	}
	return NULL;
}

/* one facet: the same floor normal, and the same height when flat */
static int sameFacet( const platCell *a, const platCell *b ) {
	if ( fabsf( a->nz - b->nz ) > 0.002f ) return 0;
	if ( a->nz > 0.999f && fabsf( a->z - b->z ) > 1.0f ) return 0;
	return 1;
}

static int ufFind( int *par, int a ) {
	while ( par[a] != a ) {
		par[a] = par[par[a]];
		a = par[a];
	}
	return a;
}

static int cmpFloat( const void *a, const void *b ) {
	float x = *( const float * )a, y = *( const float * )b;
	return x < y ? -1 : x > y;
}

static float medianOf( float *v, int n ) {
	if ( n <= 0 ) return 0.0f;
	qsort( v, n, sizeof( float ), cmpFloat );
	return v[n / 2];
}

static void runThreads( int threads, int n, void *( *fn )( void * ), void *jobs, size_t jobSize ) {
	pthread_t tid[64];
	int started[64], i;
	if ( threads > 64 ) threads = 64;
	for ( i = 1; i < n && i < threads; i++ )
		started[i] = pthread_create( &tid[i], NULL, fn, ( char * )jobs + i * jobSize ) == 0;
	fn( jobs );
	for ( i = 1; i < n && i < threads; i++ ) {
		if ( started[i] ) pthread_join( tid[i], NULL );
		else fn( ( char * )jobs + i * jobSize );
	}
}

static int facetNb( const platWorld *pw, int i, int d ) {
	int o = pw->nb[i][d];
	return o >= 0 && pw->cells[o].plat == pw->cells[i].plat ? o : -1;
}

static void classify( platform *p, float C ) {
	float span = p->maxs[2] - p->mins[2];
	float ledgeShare = p->nCells ? ( float )p->ledgeCells / p->nCells : 0.0f;
	if ( p->nCells < 4 ) strcpy( p->kind, "sliver" );
	else if ( span > 40.0f && p->nzMean < 0.995f ) strcpy( p->kind, "ramp" );
	else if ( p->width <= 4 * C && ledgeShare > 0.5f && p->ledgeCells >= p->wallCells ) strcpy( p->kind, "catwalk" );
	else if ( p->width <= 6 * C && p->wallCells > p->ledgeCells ) strcpy( p->kind, "chute" );
	else if ( p->area < 128.0f * 128.0f ) strcpy( p->kind, "ledge" );
	else if ( p->area > 512.0f * 512.0f ) strcpy( p->kind, "hall" );
	else strcpy( p->kind, "floor" );
}

/* site hash: (platform, ix/2, iy/2) */
static long long siteKey( int plat, int ix, int iy ) {
	return ( ( long long )plat << 40 ) | ( ( long long )( ix >> 1 ) << 20 ) | ( long long )( iy >> 1 );
}

/* ---- the platform build cache ----
 *
 * The cell scan, the side traces, the region/facet union-find and the
 * site table are a pure function of the BSP and the cell size. They cost
 * about 40 s on kragle-funrun and every shortcut iteration paid it again.
 * This file is that result, mmap-able in principle and read here in one
 * pass. Flights, edges, the route and the nav graph are not in it: they
 * depend on the search's parameters and are built on demand.
 */
#define PLAT_CACHE_VERSION 2

typedef struct {
	char magic[8];
	int version;
	int checksum;
	int cellBits;
	float cell;
	int nx, ny, nCells, nPlats, nRegions, nSites, nFaces, nFaceSamples, nSiteFaces;
	float x0, y0, zTop, zBottom;
	int szCell, szPlat, szSite, szFace, szSample;
} platCacheHeader;

static void platCachePath( const simWorld *w, const platParams *p, char *out, size_t n ) {
	const char *base = getenv( "PUFFLING_PLATFORM_CACHE" );
	int bits;
	float c = p->cell;
	if ( !base || !base[0] ) base = ".cache/platforms";
	memcpy( &bits, &c, sizeof( bits ) );
	snprintf( out, n, "%s/%d-%08x.bin", base, w->checksum, ( unsigned )bits );
}

static void platCacheMakeDir( const char *path ) {
	char dir[512];
	char *slash;
	snprintf( dir, sizeof( dir ), "%s", path );
	slash = strrchr( dir, '/' );
	if ( !slash || slash == dir ) return;
	*slash = 0;
	mkdir( dir, 0777 );
}

static void platCacheClear( platWorld *pw ) {
	free( pw->colStart ); pw->colStart = NULL;
	free( pw->cells ); pw->cells = NULL;
	free( pw->nb ); pw->nb = NULL;
	free( pw->plats ); pw->plats = NULL;
	free( pw->sites ); pw->sites = NULL;
	free( pw->hazardZ ); pw->hazardZ = NULL;
	free( pw->faces ); pw->faces = NULL;
	free( pw->faceSamples ); pw->faceSamples = NULL;
	free( pw->siteFaceStart ); pw->siteFaceStart = NULL;
	free( pw->siteFaces ); pw->siteFaces = NULL;
}

static int platCacheRead( platWorld *pw, const simWorld *w, const platParams *p ) {
	platCacheHeader h;
	char path[640];
	FILE *f;
	int ncol;
	snprintf( path, sizeof( path ), "%s", "" );
	platCachePath( w, p, path, sizeof( path ) );
	f = fopen( path, "rb" );
	if ( !f ) return 0;
	if ( fread( &h, sizeof( h ), 1, f ) != 1 || memcmp( h.magic, "PLATBIN", 7 ) != 0
		|| h.version != PLAT_CACHE_VERSION || h.checksum != w->checksum
		|| h.szCell != ( int )sizeof( platCell ) || h.szPlat != ( int )sizeof( platform )
		|| h.szSite != ( int )sizeof( platSite ) || h.szFace != ( int )sizeof( platFace )
		|| h.szSample != ( int )sizeof( platFaceSample ) ) {
		fclose( f );
		return 0;
	}
	ncol = h.nx * h.ny;
	pw->w = w;
	pw->x0 = h.x0;
	pw->y0 = h.y0;
	pw->zTop = h.zTop;
	pw->zBottom = h.zBottom;
	pw->nx = h.nx;
	pw->ny = h.ny;
	pw->nCells = h.nCells;
	pw->nPlats = h.nPlats;
	pw->nRegions = h.nRegions;
	pw->nSites = h.nSites;
	pw->nFaces = h.nFaces;
	pw->nFaceSamples = h.nFaceSamples;
	pw->colStart = malloc( ( ( size_t )ncol + 1 ) * sizeof( int ) );
	pw->cells = malloc( ( ( size_t )h.nCells + 1 ) * sizeof( platCell ) );
	pw->nb = malloc( ( ( size_t )h.nCells + 1 ) * sizeof( *pw->nb ) );
	pw->plats = malloc( ( ( size_t )h.nPlats + 1 ) * sizeof( platform ) );
	pw->sites = malloc( ( ( size_t )h.nSites + 1 ) * sizeof( platSite ) );
	pw->hazardZ = malloc( ( ( size_t )ncol + 1 ) * sizeof( float ) );
	pw->faces = malloc( ( ( size_t )h.nFaces + 1 ) * sizeof( platFace ) );
	pw->faceSamples = malloc( ( ( size_t )h.nFaceSamples + 1 ) * sizeof( platFaceSample ) );
	pw->siteFaceStart = malloc( ( ( size_t )h.nSites + 1 ) * sizeof( int ) );
	pw->siteFaces = malloc( ( ( size_t )h.nSiteFaces + 1 ) * sizeof( int ) );
	if ( !pw->colStart || !pw->cells || !pw->nb || !pw->plats || !pw->sites
		|| !pw->hazardZ || !pw->faces || !pw->faceSamples || !pw->siteFaceStart || !pw->siteFaces ) {
		fclose( f );
		platCacheClear( pw );
		return 0;
	}
	#define PLAT_CACHE_READ( ptr, count ) \
		( fread( ( ptr ), sizeof( *( ptr ) ), ( size_t )( count ), f ) == ( size_t )( count ) )
	if ( !PLAT_CACHE_READ( pw->colStart, ncol + 1 )
		|| !PLAT_CACHE_READ( pw->cells, h.nCells )
		|| fread( pw->nb, sizeof( int ), ( size_t )h.nCells * PLAT_DIRS, f ) != ( size_t )h.nCells * PLAT_DIRS
		|| !PLAT_CACHE_READ( pw->plats, h.nPlats )
		|| !PLAT_CACHE_READ( pw->sites, h.nSites )
		|| !PLAT_CACHE_READ( pw->hazardZ, ncol )
		|| !PLAT_CACHE_READ( pw->faces, h.nFaces )
		|| !PLAT_CACHE_READ( pw->faceSamples, h.nFaceSamples )
		|| !PLAT_CACHE_READ( pw->siteFaceStart, h.nSites + 1 )
		|| !PLAT_CACHE_READ( pw->siteFaces, h.nSiteFaces ) ) {
		#undef PLAT_CACHE_READ
		fclose( f );
		platCacheClear( pw );
		return 0;
	}
	#undef PLAT_CACHE_READ
	fclose( f );
	if ( p->verbose )
		printf( "platforms: cache %s, %d cells, %d platforms, %d sites\n", path, h.nCells, h.nPlats, h.nSites );
	return 1;
}

static void platCacheWrite( const platWorld *pw ) {
	platCacheHeader h;
	char path[640], tmp[700];
	FILE *f;
	int ncol = pw->nx * pw->ny;
	platCachePath( pw->w, &pw->prm, path, sizeof( path ) );
	platCacheMakeDir( path );
	snprintf( tmp, sizeof( tmp ), "%s.tmp.%d", path, ( int )getpid() );
	f = fopen( tmp, "wb" );
	if ( !f ) return;
	memset( &h, 0, sizeof( h ) );
	memcpy( h.magic, "PLATBIN", 7 );
	h.version = PLAT_CACHE_VERSION;
	h.checksum = pw->w->checksum;
	memcpy( &h.cellBits, &pw->prm.cell, sizeof( h.cellBits ) );
	h.cell = pw->prm.cell;
	h.nx = pw->nx;
	h.ny = pw->ny;
	h.nCells = pw->nCells;
	h.nPlats = pw->nPlats;
	h.nRegions = pw->nRegions;
	h.nSites = pw->nSites;
	h.nFaces = pw->nFaces;
	h.nFaceSamples = pw->nFaceSamples;
	h.nSiteFaces = pw->siteFaceStart ? pw->siteFaceStart[pw->nSites] : 0;
	h.x0 = pw->x0;
	h.y0 = pw->y0;
	h.zTop = pw->zTop;
	h.zBottom = pw->zBottom;
	h.szCell = ( int )sizeof( platCell );
	h.szPlat = ( int )sizeof( platform );
	h.szSite = ( int )sizeof( platSite );
	h.szFace = ( int )sizeof( platFace );
	h.szSample = ( int )sizeof( platFaceSample );
	if ( fwrite( &h, sizeof( h ), 1, f ) != 1 ) goto fail;
	#define PLAT_CACHE_WRITE( ptr, count ) \
		( fwrite( ( ptr ), sizeof( *( ptr ) ), ( size_t )( count ), f ) == ( size_t )( count ) )
	if ( !PLAT_CACHE_WRITE( pw->colStart, ncol + 1 )
		|| !PLAT_CACHE_WRITE( pw->cells, pw->nCells )
		|| fwrite( pw->nb, sizeof( int ), ( size_t )pw->nCells * PLAT_DIRS, f ) != ( size_t )pw->nCells * PLAT_DIRS
		|| !PLAT_CACHE_WRITE( pw->plats, pw->nPlats )
		|| !PLAT_CACHE_WRITE( pw->sites, pw->nSites )
		|| !PLAT_CACHE_WRITE( pw->hazardZ, ncol )
		|| !PLAT_CACHE_WRITE( pw->faces, pw->nFaces )
		|| !PLAT_CACHE_WRITE( pw->faceSamples, pw->nFaceSamples )
		|| !PLAT_CACHE_WRITE( pw->siteFaceStart, pw->nSites + 1 )
		|| !PLAT_CACHE_WRITE( pw->siteFaces, h.nSiteFaces ) ) {
		#undef PLAT_CACHE_WRITE
		goto fail;
	}
	#undef PLAT_CACHE_WRITE
	if ( fclose( f ) != 0 ) { unlink( tmp ); return; }
	if ( rename( tmp, path ) != 0 ) unlink( tmp );
	return;
fail:
	fclose( f );
	unlink( tmp );
}

platWorld *platBuild( const simWorld *w, const platParams *prm ) {
	platWorld *pw = calloc( 1, sizeof( *pw ) );
	vec3_t mins, maxs;
	int ncol, i, d, t, threads = prm->threads > 0 ? prm->threads : 1;
	colJob cj[64];
	sideJob sj[64];
	colLevel *levels;
	int *counts, *par;
	float C = prm->cell;

	pw->w = w;
	pw->prm = *prm;
	if ( prm->useCache && platCacheRead( pw, w, prm ) ) return pw;
	CM_ModelBounds( CM_InlineModel( 0 ), mins, maxs );
	pw->x0 = floorf( mins[0] / C ) * C;
	pw->y0 = floorf( mins[1] / C ) * C;
	pw->nx = ( int )ceilf( ( maxs[0] - pw->x0 ) / C );
	pw->ny = ( int )ceilf( ( maxs[1] - pw->y0 ) / C );
	pw->zTop = maxs[2] - 1.0f;
	pw->zBottom = mins[2] + 1.0f;
	ncol = pw->nx * pw->ny;
	if ( threads > 64 ) threads = 64;

	levels = malloc( ( size_t )ncol * PLAT_MAX_LEVELS * sizeof( colLevel ) );
	counts = calloc( ncol, sizeof( int ) );
	pw->hazardZ = malloc( ncol * sizeof( float ) );
	for ( t = 0; t < threads; t++ ) {
		cj[t].pw = pw;
		cj[t].tid = t;
		cj[t].rows0 = pw->ny * t / threads;
		cj[t].rows1 = pw->ny * ( t + 1 ) / threads;
		cj[t].levels = levels;
		cj[t].counts = counts;
		cj[t].hazard = pw->hazardZ;
	}
	runThreads( threads, threads, colWorker, cj, sizeof( colJob ) );

	pw->colStart = malloc( ( ncol + 1 ) * sizeof( int ) );
	pw->nCells = 0;
	for ( i = 0; i < ncol; i++ ) {
		pw->colStart[i] = pw->nCells;
		pw->nCells += counts[i];
	}
	pw->colStart[ncol] = pw->nCells;
	pw->cells = calloc( pw->nCells > 0 ? pw->nCells : 1, sizeof( platCell ) );
	pw->nb = malloc( ( pw->nCells > 0 ? pw->nCells : 1 ) * sizeof( *pw->nb ) );
	for ( i = 0; i < ncol; i++ ) {
		int k;
		for ( k = 0; k < counts[i]; k++ ) {
			const colLevel *l = levels + ( size_t )i * PLAT_MAX_LEVELS + k;
			platCell *c = &pw->cells[pw->colStart[i] + k];
			c->x = l->x; c->y = l->y; c->z = l->z;
			c->nz = l->nz;
			c->head = l->head;
			c->slick = ( unsigned char )l->slick;
			c->ix = i % pw->nx;
			c->iy = i / pw->nx;
		}
	}
	free( levels );
	free( counts );

	for ( t = 0; t < threads; t++ ) {
		sj[t].pw = pw;
		sj[t].tid = t;
		sj[t].from = ( int )( ( long long )pw->nCells * t / threads );
		sj[t].to = ( int )( ( long long )pw->nCells * ( t + 1 ) / threads );
	}
	runThreads( threads, threads, sideWorker, sj, sizeof( sideJob ) );

	/* regions: walk-connected components; platforms: the planar facets
	 * inside them (one floor normal, and one height when flat), so a ramp
	 * between two floors is its own platform. Both are numbered by their
	 * first cell. */
	par = malloc( ( pw->nCells > 0 ? pw->nCells : 1 ) * sizeof( int ) );
	{
		int pass;
		int *id = malloc( ( pw->nCells > 0 ? pw->nCells : 1 ) * sizeof( int ) );
		for ( pass = 0; pass < 2; pass++ ) {
			int count = 0;
			for ( i = 0; i < pw->nCells; i++ ) par[i] = i;
			for ( i = 0; i < pw->nCells; i++ )
				for ( d = 0; d < PLAT_DIRS; d++ ) {
					int o = pw->nb[i][d], a, b;
					if ( o < 0 ) continue;
					if ( pass == 1 && !sameFacet( &pw->cells[i], &pw->cells[o] ) ) continue;
					a = ufFind( par, i );
					b = ufFind( par, o );
					if ( a != b ) {
						if ( a < b ) par[b] = a;
						else par[a] = b;
					}
				}
			for ( i = 0; i < pw->nCells; i++ ) id[i] = -1;
			for ( i = 0; i < pw->nCells; i++ ) {
				int r = ufFind( par, i );
				if ( id[r] < 0 ) id[r] = count++;
				if ( pass == 0 ) pw->cells[i].region = id[r];
				else pw->cells[i].plat = id[r];
			}
			if ( pass == 0 ) pw->nRegions = count;
			else pw->nPlats = count;
		}
		free( id );
	}
	free( par );

	/* platform statistics */
	pw->plats = calloc( pw->nPlats > 0 ? pw->nPlats : 1, sizeof( platform ) );
	{
		int *runX = malloc( ( pw->nCells > 0 ? pw->nCells : 1 ) * sizeof( int ) );
		int *runY = malloc( ( pw->nCells > 0 ? pw->nCells : 1 ) * sizeof( int ) );
		float **heads = calloc( pw->nPlats > 0 ? pw->nPlats : 1, sizeof( float * ) );
		float **narrow = calloc( pw->nPlats > 0 ? pw->nPlats : 1, sizeof( float * ) );
		int *fill = calloc( pw->nPlats > 0 ? pw->nPlats : 1, sizeof( int ) );
		/* straight runs along x and y through every cell */
		for ( i = 0; i < pw->nCells; i++ ) runX[i] = runY[i] = 0;
		for ( i = 0; i < pw->nCells; i++ ) {
			int axis;
			for ( axis = 0; axis < 2; axis++ ) {
				int *run = axis ? runY : runX, n = 1, o, back = axis ? 3 : 2, fwd = axis ? 1 : 0;
				if ( run[i] ) continue;
				if ( facetNb( pw, i, back ) >= 0 ) continue;   /* start at the run's first cell */
				for ( o = facetNb( pw, i, fwd ); o >= 0; o = facetNb( pw, o, fwd ) ) n++;
				run[i] = n;
				for ( o = facetNb( pw, i, fwd ); o >= 0; o = facetNb( pw, o, fwd ) ) run[o] = n;
			}
		}
		for ( i = 0; i < pw->nPlats; i++ ) {
			platform *p = &pw->plats[i];
			p->id = i;
			p->firstCell = -1;
			p->mins[0] = p->mins[1] = p->mins[2] = 1e9f;
			p->maxs[0] = p->maxs[1] = p->maxs[2] = -1e9f;
			p->nzMin = 1.0f;
			p->dropMin = 1e9f;
			p->dropMax = 0.0f;
		}
		for ( i = 0; i < pw->nCells; i++ ) pw->plats[pw->cells[i].plat].nCells++;
		for ( i = 0; i < pw->nPlats; i++ ) {
			heads[i] = malloc( pw->plats[i].nCells * sizeof( float ) );
			narrow[i] = malloc( pw->plats[i].nCells * sizeof( float ) );
		}
		for ( i = 0; i < pw->nCells; i++ ) {
			platCell *c = &pw->cells[i];
			platform *p = &pw->plats[c->plat];
			int ledge = 0, wall = 0, step = 0;
			float run;
			if ( p->firstCell < 0 ) { p->firstCell = i; p->region = c->region; }
			if ( c->x - C * 0.5f < p->mins[0] ) p->mins[0] = c->x - C * 0.5f;
			if ( c->y - C * 0.5f < p->mins[1] ) p->mins[1] = c->y - C * 0.5f;
			if ( c->z < p->mins[2] ) p->mins[2] = c->z;
			if ( c->x + C * 0.5f > p->maxs[0] ) p->maxs[0] = c->x + C * 0.5f;
			if ( c->y + C * 0.5f > p->maxs[1] ) p->maxs[1] = c->y + C * 0.5f;
			if ( c->z > p->maxs[2] ) p->maxs[2] = c->z;
			p->zMean += c->z;
			p->nzMean += c->nz;
			if ( c->nz < p->nzMin ) p->nzMin = c->nz;
			if ( c->slick ) p->slickCells++;
			for ( d = 0; d < PLAT_DIRS; d++ ) {
				if ( c->side[d] == PLAT_SIDE_LEDGE ) {
					ledge = 1;
					if ( c->drop[d] < 0 ) p->hazardBelow++;
					else {
						if ( c->drop[d] < p->dropMin ) p->dropMin = c->drop[d];
						if ( c->drop[d] > p->dropMax ) p->dropMax = c->drop[d];
					}
				} else if ( c->side[d] == PLAT_SIDE_WALL ) wall = 1;
				else if ( c->side[d] == PLAT_SIDE_STEP ) step = 1;
			}
			c->edge = ( unsigned char )( ledge || wall || step );
			p->ledgeCells += ledge;
			p->wallCells += wall;
			p->stepCells += step;
			heads[c->plat][fill[c->plat]] = c->head;
			run = ( float )( runX[i] < runY[i] ? runX[i] : runY[i] ) * C;
			narrow[c->plat][fill[c->plat]++] = run;
			run = ( float )( runX[i] > runY[i] ? runX[i] : runY[i] ) * C;
			if ( run > p->length ) p->length = run;
		}
		for ( i = 0; i < pw->nPlats; i++ ) {
			platform *p = &pw->plats[i];
			int k;
			p->area = p->nCells * C * C;
			p->zMean /= p->nCells;
			p->nzMean /= p->nCells;
			if ( p->dropMin > 1e8f ) p->dropMin = 0.0f;
			p->headMin = PLAT_HEAD_CAP;
			for ( k = 0; k < p->nCells; k++ )
				if ( heads[i][k] < p->headMin ) p->headMin = heads[i][k];
			p->headMedian = medianOf( heads[i], p->nCells );
			p->width = medianOf( narrow[i], p->nCells );
			classify( p, C );
			free( heads[i] );
			free( narrow[i] );
		}
		free( heads );
		free( narrow );
		free( fill );
		free( runX );
		free( runY );
	}

	/* sites: one per platform per 2x2 cell bucket, an edge cell when the
	 * bucket has one, so flights start where the floor ends */
	{
		int cap = 1;
		long long *keys;
		int *vals, n = 0;
		while ( cap < pw->nCells * 2 + 2 ) cap <<= 1;
		keys = malloc( cap * sizeof( long long ) );
		vals = malloc( cap * sizeof( int ) );
		for ( i = 0; i < cap; i++ ) keys[i] = -1;
		pw->sites = malloc( ( pw->nCells > 0 ? pw->nCells : 1 ) * sizeof( platSite ) );
		for ( i = 0; i < pw->nCells; i++ ) {
			platCell *c = &pw->cells[i];
			long long k = siteKey( c->plat, c->ix, c->iy );
			unsigned long long h = ( unsigned long long )k * 0x9E3779B97F4A7C15ULL;
			int slot = ( int )( h >> 20 ) & ( cap - 1 );
			while ( keys[slot] != -1 && keys[slot] != k ) slot = ( slot + 1 ) & ( cap - 1 );
			if ( keys[slot] == -1 ) {
				keys[slot] = k;
				vals[slot] = n;
				pw->sites[n].cell = i;
				pw->sites[n].plat = c->plat;
				pw->sites[n].launch = 0;
				n++;
			}
			c->site = vals[slot];
			if ( c->edge && !pw->sites[c->site].launch ) {
				pw->sites[c->site].cell = i;
				pw->sites[c->site].launch = 1;
			}
		}
		pw->nSites = n;
		free( keys );
		free( vals );
	}

	if ( prm->verbose )
		printf( "platforms: grid %dx%d at %.0f units, %d cells, %d platforms in %d walk regions, %d sites\n",
			pw->nx, pw->ny, C, pw->nCells, pw->nPlats, pw->nRegions, pw->nSites );
	platExtractFaces( pw );
	if ( prm->verbose && prm->wallTurns )
		printf( "platforms: %d wall faces from %d wall probes\n", pw->nFaces, pw->nFaceSamples );
	if ( prm->useCache ) platCacheWrite( pw );
	return pw;
}

void platFree( platWorld *pw ) {
	if ( !pw ) return;
	free( pw->colStart );
	free( pw->cells );
	free( pw->nb );
	free( pw->plats );
	free( pw->sites );
	free( pw->hazardZ );
	free( pw->flights );
	free( pw->fKeys );
	free( pw->fVals );
	free( pw->edges );
	free( pw->route );
	free( pw->faces );
	free( pw->faceSamples );
	free( pw->siteFaceStart );
	free( pw->siteFaces );
	if ( pw->nav ) navFree( pw->nav );
	free( pw );
}

int platCellCount( const platWorld *pw ) { return pw->nCells; }
int platCount( const platWorld *pw ) { return pw->nPlats; }
const platCell *platCellAt( const platWorld *pw, int i ) { return &pw->cells[i]; }
const platform *platAt( const platWorld *pw, int i ) { return &pw->plats[i]; }
int platSiteCount( const platWorld *pw ) { return pw->nSites; }
const platSite *platSiteAt( const platWorld *pw, int i ) { return &pw->sites[i]; }

int platLocate( const platWorld *pw, const float *origin ) {
	int ix = ( int )floorf( ( origin[0] - pw->x0 ) / pw->prm.cell );
	int iy = ( int )floorf( ( origin[1] - pw->y0 ) / pw->prm.cell );
	int dx, dy, best = -1;
	float bd = 1e9f;
	for ( dy = -1; dy <= 1; dy++ )
		for ( dx = -1; dx <= 1; dx++ ) {
			int x = ix + dx, y = iy + dy, k;
			if ( x < 0 || y < 0 || x >= pw->nx || y >= pw->ny ) continue;
			for ( k = pw->colStart[y * pw->nx + x]; k < pw->colStart[y * pw->nx + x + 1]; k++ ) {
				const platCell *c = &pw->cells[k];
				float dz = fabsf( c->z - origin[2] );
				float dist;
				if ( dz > 8.0f ) continue;
				dist = hypotf( c->x - origin[0], c->y - origin[1] ) + dz * 4.0f;
				if ( dist < bd ) { bd = dist; best = k; }
			}
		}
	return best;
}

/* ---- JSON ---- */

static cJSON *vec3Json( const float *v ) {
	cJSON *a = cJSON_CreateArray();
	int i;
	for ( i = 0; i < 3; i++ ) cJSON_AddItemToArray( a, cJSON_CreateNumber( roundf( v[i] * 10.0f ) / 10.0f ) );
	return a;
}

static double r1( float v ) { return round( v * 10.0 ) / 10.0; }

int platWriteJson( const platWorld *pw, const char *path ) {
	cJSON *root = cJSON_CreateObject(), *arr;
	char *text;
	FILE *f;
	int i;
	cJSON_AddStringToObject( root, "schema", "puffling-platforms-1" );
	cJSON_AddStringToObject( root, "map", pw->w->name );
	cJSON_AddNumberToObject( root, "cell", pw->prm.cell );
	cJSON_AddNumberToObject( root, "cells", pw->nCells );
	cJSON_AddNumberToObject( root, "regions", pw->nRegions );
	cJSON_AddNumberToObject( root, "sites", pw->nSites );
	cJSON_AddNumberToObject( root, "flightsRolled", pw->swept + pw->nFlights );
	arr = cJSON_AddArrayToObject( root, "platforms" );
	for ( i = 0; i < pw->nPlats; i++ ) {
		const platform *p = &pw->plats[i];
		cJSON *o = cJSON_CreateObject();
		cJSON_AddNumberToObject( o, "id", p->id );
		cJSON_AddStringToObject( o, "kind", p->kind );
		cJSON_AddNumberToObject( o, "region", p->region );
		cJSON_AddNumberToObject( o, "cells", p->nCells );
		cJSON_AddNumberToObject( o, "area", p->area );
		cJSON_AddItemToObject( o, "mins", vec3Json( p->mins ) );
		cJSON_AddItemToObject( o, "maxs", vec3Json( p->maxs ) );
		cJSON_AddNumberToObject( o, "z", r1( p->zMean ) );
		cJSON_AddNumberToObject( o, "normalZMin", round( p->nzMin * 1000.0 ) / 1000.0 );
		cJSON_AddNumberToObject( o, "headMin", r1( p->headMin ) );
		cJSON_AddNumberToObject( o, "headMedian", r1( p->headMedian ) );
		cJSON_AddNumberToObject( o, "width", p->width );
		cJSON_AddNumberToObject( o, "length", p->length );
		cJSON_AddNumberToObject( o, "ledgeCells", p->ledgeCells );
		cJSON_AddNumberToObject( o, "wallCells", p->wallCells );
		cJSON_AddNumberToObject( o, "stepCells", p->stepCells );
		cJSON_AddNumberToObject( o, "slickCells", p->slickCells );
		cJSON_AddNumberToObject( o, "dropMin", r1( p->dropMin ) );
		cJSON_AddNumberToObject( o, "dropMax", r1( p->dropMax ) );
		cJSON_AddNumberToObject( o, "hazardSides", p->hazardBelow );
		cJSON_AddItemToArray( arr, o );
	}
	arr = cJSON_AddArrayToObject( root, "edges" );
	for ( i = 0; i < pw->nEdges; i++ ) {
		const platEdge *e = &pw->edges[i];
		cJSON *o = cJSON_CreateObject();
		cJSON_AddNumberToObject( o, "from", e->from );
		cJSON_AddNumberToObject( o, "to", e->to );
		cJSON_AddNumberToObject( o, "flights", e->flights );
		cJSON_AddNumberToObject( o, "minSpeed", e->minSpeed );
		cJSON_AddNumberToObject( o, "quickestMs", e->minTicks * simStepMs );
		cJSON_AddNumberToObject( o, "bestArrive", r1( e->bestArrive ) );
		cJSON_AddNumberToObject( o, "gapMin", r1( e->gapMin ) );
		cJSON_AddNumberToObject( o, "gapMax", r1( e->gapMax ) );
		cJSON_AddNumberToObject( o, "drop", r1( e->drop ) );
		cJSON_AddNumberToObject( o, "walls", e->walls );
		cJSON_AddNumberToObject( o, "headingMin", r1( e->headingMin ) );
		cJSON_AddNumberToObject( o, "headingMax", r1( e->headingMax ) );
		cJSON_AddItemToObject( o, "launch", vec3Json( e->launch ) );
		cJSON_AddItemToObject( o, "land", vec3Json( e->land ) );
		cJSON_AddItemToArray( arr, o );
	}
	if ( pw->routeLen > 0 ) {
		cJSON *r = cJSON_AddObjectToObject( root, "route" );
		cJSON_AddNumberToObject( r, "estimateMs", round( pw->routeTime * 1000.0 ) );
		cJSON_AddNumberToObject( r, "expanded", pw->routeExpanded );
		arr = cJSON_AddArrayToObject( r, "steps" );
		for ( i = 0; i < pw->routeLen; i++ ) {
			static const char *types[] = { "start", "run", "flight", "finish" };
			const platStep *s = &pw->route[i];
			cJSON *o = cJSON_CreateObject();
			cJSON_AddStringToObject( o, "type", types[s->type] );
			cJSON_AddItemToObject( o, "from", vec3Json( s->from ) );
			cJSON_AddItemToObject( o, "to", vec3Json( s->to ) );
			cJSON_AddNumberToObject( o, "fromPlatform", s->fromPlat );
			cJSON_AddNumberToObject( o, "toPlatform", s->toPlat );
			cJSON_AddNumberToObject( o, "speedIn", r1( s->speedIn ) );
			cJSON_AddNumberToObject( o, "speedOut", r1( s->speedOut ) );
			cJSON_AddNumberToObject( o, "heading", r1( s->heading ) );
			cJSON_AddNumberToObject( o, "ms", round( s->cost * 1000.0 ) );
			cJSON_AddNumberToObject( o, "t", round( s->t * 1000.0 ) );
			if ( s->flight >= 0 ) {
				const platFlight *fl = &pw->flights[s->flight];
				cJSON_AddNumberToObject( o, "launchSpeed", platSpeed( fl->speedIdx ) );
				cJSON_AddStringToObject( o, "mode", platModeName( fl->mode ) );
				cJSON_AddNumberToObject( o, "walls", fl->walls );
				cJSON_AddNumberToObject( o, "wallLoss", r1( fl->wallLoss ) );
				cJSON_AddNumberToObject( o, "ceilings", fl->ceilings );
			}
			cJSON_AddItemToArray( arr, o );
		}
	}
	text = cJSON_Print( root );
	cJSON_Delete( root );
	f = fopen( path, "w" );
	if ( !f ) {
		free( text );
		fprintf( stderr, "platforms: cannot write %s\n", path );
		return 1;
	}
	fputs( text, f );
	fputc( '\n', f );
	fclose( f );
	free( text );
	return 0;
}

/* ---- pictures ---- */

typedef struct {
	int w, h;
	unsigned char *px;
	float x0, y0, scale;
} pic;

static void picPut( pic *im, int x, int y, int r, int g, int b ) {
	unsigned char *p;
	if ( x < 0 || y < 0 || x >= im->w || y >= im->h ) return;
	p = im->px + ( ( size_t )y * im->w + x ) * 3;
	p[0] = ( unsigned char )r; p[1] = ( unsigned char )g; p[2] = ( unsigned char )b;
}

static void picLine( pic *im, int x0, int y0, int x1, int y1, int r, int g, int b ) {
	int dx = abs( x1 - x0 ), dy = -abs( y1 - y0 ), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, e = dx + dy;
	for ( ;; ) {
		int e2;
		picPut( im, x0, y0, r, g, b );
		if ( x0 == x1 && y0 == y1 ) break;
		e2 = 2 * e;
		if ( e2 >= dy ) { e += dy; x0 += sx; }
		if ( e2 <= dx ) { e += dx; y0 += sy; }
	}
}

static void picDot( pic *im, int x, int y, int rad, int r, int g, int b ) {
	int dx, dy;
	for ( dy = -rad; dy <= rad; dy++ )
		for ( dx = -rad; dx <= rad; dx++ )
			if ( dx * dx + dy * dy <= rad * rad ) picPut( im, x + dx, y + dy, r, g, b );
}

/* height to a color: blue low, through green and yellow, to red high */
static void heightColor( float t, int *r, int *g, int *b ) {
	if ( t < 0 ) t = 0;
	if ( t > 1 ) t = 1;
	if ( t < 0.25f ) { *r = 30; *g = ( int )( 60 + 600 * t ); *b = 200; }
	else if ( t < 0.5f ) { *r = 30; *g = 210; *b = ( int )( 200 - 700 * ( t - 0.25f ) ); }
	else if ( t < 0.75f ) { *r = ( int )( 30 + 900 * ( t - 0.5f ) ); *g = 210; *b = 25; }
	else { *r = 250; *g = ( int )( 210 - 700 * ( t - 0.75f ) ); *b = 25; }
}

static void topPx( const pic *im, float x, float y, int *px, int *py ) {
	*px = ( int )floorf( ( x - im->x0 ) / im->scale );
	*py = im->h - 1 - ( int )floorf( ( y - im->y0 ) / im->scale );
}

int platWriteTop( const platWorld *pw, const char *path, float scale ) {
	pic im;
	int i, *order, n, d;
	float zmin = 1e9f, zmax = -1e9f, C = pw->prm.cell;
	im.scale = scale;
	im.x0 = pw->x0;
	im.y0 = pw->y0;
	im.w = ( int )ceilf( pw->nx * C / scale );
	im.h = ( int )ceilf( pw->ny * C / scale );
	im.px = calloc( ( size_t )im.w * im.h * 3, 1 );
	for ( i = 0; i < pw->nCells; i++ ) {
		if ( pw->cells[i].z < zmin ) zmin = pw->cells[i].z;
		if ( pw->cells[i].z > zmax ) zmax = pw->cells[i].z;
	}
	/* hazard floors first, dark orange */
	for ( i = 0; i < pw->nx * pw->ny; i++ ) {
		if ( pw->hazardZ[i] > -1e8f ) {
			int cx = i % pw->nx, cy = i / pw->nx, px, py, a, b;
			topPx( &im, pw->x0 + cx * C, pw->y0 + ( cy + 1 ) * C, &px, &py );
			for ( b = 0; b < ( int )ceilf( C / scale ); b++ )
				for ( a = 0; a < ( int )ceilf( C / scale ); a++ )
					picPut( &im, px + a, py + 1 + b, 110, 40, 0 );
		}
	}
	/* cells low to high, so the top of a stack shows */
	n = pw->nCells;
	order = malloc( ( n > 0 ? n : 1 ) * sizeof( int ) );
	for ( i = 0; i < n; i++ ) order[i] = i;
	{
		/* counting order by z bucket keeps it deterministic and cheap */
		int buckets = 256, *cnt = calloc( buckets + 1, sizeof( int ) ), *tmp = malloc( ( n > 0 ? n : 1 ) * sizeof( int ) );
		for ( i = 0; i < n; i++ ) {
			int b = ( int )( ( pw->cells[i].z - zmin ) / ( zmax - zmin + 1.0f ) * buckets );
			cnt[b + 1]++;
		}
		for ( i = 0; i < buckets; i++ ) cnt[i + 1] += cnt[i];
		for ( i = 0; i < n; i++ ) {
			int b = ( int )( ( pw->cells[i].z - zmin ) / ( zmax - zmin + 1.0f ) * buckets );
			tmp[cnt[b]++] = i;
		}
		memcpy( order, tmp, n * sizeof( int ) );
		free( tmp );
		free( cnt );
	}
	for ( i = 0; i < n; i++ ) {
		const platCell *c = &pw->cells[order[i]];
		int r, g, b, px, py, a, bb, sz = ( int )ceilf( C / scale );
		float cx = pw->x0 + c->ix * C, cy = pw->y0 + ( c->iy + 1 ) * C;
		heightColor( ( c->z - zmin ) / ( zmax - zmin + 1.0f ), &r, &g, &b );
		if ( c->nz < 0.99f ) { r = r * 3 / 4; g = g * 3 / 4; b = b * 3 / 4; }
		/* every platform gets a slight tint of its own, so neighbors read apart */
		r = ( r + ( ( c->plat * 37 ) % 40 ) ) > 255 ? 255 : r + ( ( c->plat * 37 ) % 40 );
		topPx( &im, cx, cy, &px, &py );
		for ( bb = 0; bb < sz; bb++ )
			for ( a = 0; a < sz; a++ )
				picPut( &im, px + a, py + 1 + bb, r, g, b );
		/* edges: white ledges, red walls, yellow steps up */
		for ( d = 0; d < PLAT_DIRS; d++ ) {
			int er, eg, eb, k;
			if ( c->side[d] == PLAT_SIDE_INNER ) continue;
			if ( c->side[d] == PLAT_SIDE_LEDGE ) { er = 255; eg = 255; eb = 255; }
			else if ( c->side[d] == PLAT_SIDE_WALL ) { er = 200; eg = 0; eb = 0; }
			else { er = 255; eg = 230; eb = 0; }
			for ( k = 0; k < sz; k++ ) {
				int x = d == 0 ? px + sz - 1 : d == 2 ? px : px + k;
				int y = d == 1 ? py + 1 : d == 3 ? py + sz : py + 1 + k;
				picPut( &im, x, y, er, eg, eb );
			}
		}
	}
	free( order );
	/* the swept platform graph: grey lines between the quickest flights' ends */
	for ( i = 0; i < pw->nEdges; i++ ) {
		const platEdge *e = &pw->edges[i];
		int ax, ay, bx, by;
		topPx( &im, e->launch[0], e->launch[1], &ax, &ay );
		topPx( &im, e->land[0], e->land[1], &bx, &by );
		picLine( &im, ax, ay, bx, by, 150, 150, 150 );
	}
	/* the triggers */
	{
		const simWorld *w = pw->w;
		int ax, ay, bx, by;
		if ( w->hasStart ) {
			topPx( &im, w->startMins[0], w->startMins[1], &ax, &ay );
			topPx( &im, w->startMaxs[0], w->startMaxs[1], &bx, &by );
			picLine( &im, ax, ay, bx, ay, 0, 255, 0 ); picLine( &im, bx, ay, bx, by, 0, 255, 0 );
			picLine( &im, bx, by, ax, by, 0, 255, 0 ); picLine( &im, ax, by, ax, ay, 0, 255, 0 );
		}
		if ( w->hasFinish ) {
			topPx( &im, w->finishMins[0], w->finishMins[1], &ax, &ay );
			topPx( &im, w->finishMaxs[0], w->finishMaxs[1], &bx, &by );
			picLine( &im, ax, ay, bx, ay, 255, 0, 255 ); picLine( &im, bx, ay, bx, by, 255, 0, 255 );
			picLine( &im, bx, by, ax, by, 255, 0, 255 ); picLine( &im, ax, by, ax, ay, 255, 0, 255 );
		}
	}
	/* the route: runs white, flights cyan, landings magenta */
	for ( i = 0; i < pw->routeLen; i++ ) {
		const platStep *s = &pw->route[i];
		int ax, ay, bx, by;
		topPx( &im, s->from[0], s->from[1], &ax, &ay );
		topPx( &im, s->to[0], s->to[1], &bx, &by );
		if ( s->type == PLAT_STEP_RUN ) picLine( &im, ax, ay, bx, by, 255, 255, 255 );
		else if ( s->type == PLAT_STEP_FLIGHT ) {
			picLine( &im, ax, ay, bx, by, 0, 255, 255 );
			picDot( &im, bx, by, 2, 255, 0, 255 );
		}
	}
	i = viewWritePng( path, im.w, im.h, im.px, im.x0, im.y0, im.scale );
	free( im.px );
	return i;
}

/* the side view: the course's long axis across, height up; cells as
 * dots colored by height, the route on top */
int platWriteSide( const platWorld *pw, const char *path, float scale ) {
	pic im;
	int i, axis = pw->ny >= pw->nx;   /* 1: y across */
	float zmin = 1e9f, zmax = -1e9f, lo = axis ? pw->y0 : pw->x0;
	float span = axis ? pw->ny * pw->prm.cell : pw->nx * pw->prm.cell;
	for ( i = 0; i < pw->nCells; i++ ) {
		if ( pw->cells[i].z < zmin ) zmin = pw->cells[i].z;
		if ( pw->cells[i].z > zmax ) zmax = pw->cells[i].z;
	}
	zmin -= 64.0f;
	zmax += 128.0f;
	im.scale = scale;
	im.w = ( int )ceilf( span / scale );
	im.h = ( int )ceilf( ( zmax - zmin ) / scale ) + 1;
	im.px = calloc( ( size_t )im.w * im.h * 3, 1 );
	for ( i = 0; i < pw->nCells; i++ ) {
		const platCell *c = &pw->cells[i];
		int r, g, b;
		float h = axis ? c->y : c->x;
		heightColor( ( c->z - zmin ) / ( zmax - zmin ), &r, &g, &b );
		picPut( &im, ( int )( ( h - lo ) / scale ), im.h - 1 - ( int )( ( c->z - zmin ) / scale ), r, g, b );
	}
	for ( i = 0; i < pw->routeLen; i++ ) {
		const platStep *s = &pw->route[i];
		float ha = axis ? s->from[1] : s->from[0], hb = axis ? s->to[1] : s->to[0];
		int ax = ( int )( ( ha - lo ) / scale ), ay = im.h - 1 - ( int )( ( s->from[2] - zmin ) / scale );
		int bx = ( int )( ( hb - lo ) / scale ), by = im.h - 1 - ( int )( ( s->to[2] - zmin ) / scale );
		if ( s->type == PLAT_STEP_RUN ) picLine( &im, ax, ay, bx, by, 255, 255, 255 );
		else if ( s->type == PLAT_STEP_FLIGHT ) {
			picLine( &im, ax, ay, bx, by, 0, 255, 255 );
			picDot( &im, bx, by, 2, 255, 0, 255 );
		}
	}
	i = viewWritePng( path, im.w, im.h, im.px, lo, zmin, scale );
	free( im.px );
	return i;
}

/* ---- the anatomy report ---- */

static int platOnRoute( const platWorld *pw, int plat ) {
	int i;
	for ( i = 0; i < pw->routeLen; i++ )
		if ( pw->route[i].fromPlat == plat || pw->route[i].toPlat == plat ) return 1;
	return 0;
}

static void platLine( FILE *f, const platform *p ) {
	fprintf( f, "| %d | %s | %.0f..%.0f | %.0f..%.0f | %.0f..%.0f | %.0f | %.0f | %.0f | %.0f/%.0f | %d/%d/%d | %s |\n",
		p->id, p->kind, p->mins[0], p->maxs[0], p->mins[1], p->maxs[1], p->mins[2] - 24.0f, p->maxs[2] - 24.0f,
		p->area, p->width, p->length, p->headMin, p->headMedian,
		p->ledgeCells, p->wallCells, p->stepCells,
		p->ledgeCells ? ( p->hazardBelow ? "hazard/void below" : "" ) : "" );
}

/* per-platform drops, as text: "drop 64..512" */
static void dropText( const platform *p, char *buf, size_t n ) {
	if ( p->dropMax > 0 ) snprintf( buf, n, "drop %.0f..%.0f", p->dropMin, p->dropMax );
	else snprintf( buf, n, "no drops" );
}

int platWriteReport( const platWorld *pw, const char *path ) {
	FILE *f = fopen( path, "w" );
	int i, kinds[8] = { 0 };
	static const char *kindNames[] = { "hall", "floor", "ramp", "catwalk", "chute", "ledge", "sliver" };
	float zmin = 1e9f, zmax = -1e9f, longest = 0.0f, area = 0.0f;
	int longestPlat = -1;
	const simWorld *w = pw->w;
	if ( !f ) {
		fprintf( stderr, "platforms: cannot write %s\n", path );
		return 1;
	}
	for ( i = 0; i < pw->nPlats; i++ ) {
		const platform *p = &pw->plats[i];
		int k;
		for ( k = 0; k < 7; k++ ) if ( !strcmp( p->kind, kindNames[k] ) ) kinds[k]++;
		if ( p->mins[2] < zmin ) zmin = p->mins[2];
		if ( p->maxs[2] > zmax ) zmax = p->maxs[2];
		area += p->area;
		if ( p->headMedian >= PLAT_JUMP_RISE && p->length > longest ) {
			longest = p->length;
			longestPlat = i;
		}
	}
	fprintf( f, "# Anatomy of %s\n\n", w->name );
	fprintf( f, "Generated by `puffling platforms` from the collision model alone: no demo, no ruler.\n" );
	fprintf( f, "Heights are floor heights (the standing origin minus 24). Widths and lengths are\n" );
	fprintf( f, "straight runs of %.0f-unit cells along x or y. Head is the open height above a\n", pw->prm.cell );
	fprintf( f, "standing runner's box top, capped at %.0f; a hop needs %.0f.\n\n", PLAT_HEAD_CAP, PLAT_JUMP_RISE );
	fprintf( f, "## Summary\n\n" );
	fprintf( f, "- %d standing cells, %d platforms, %d route sites, %.0f square units of floor\n",
		pw->nCells, pw->nPlats, pw->nSites, area );
	fprintf( f, "- floors from z %.0f to %.0f (a %.0f-unit descent)\n", zmin - 24.0f, zmax - 24.0f, zmax - zmin );
	fprintf( f, "- kinds: %d hall, %d floor, %d ramp, %d catwalk, %d chute, %d ledge, %d sliver\n",
		kinds[0], kinds[1], kinds[2], kinds[3], kinds[4], kinds[5], kinds[6] );
	if ( longestPlat >= 0 )
		fprintf( f, "- the longest straight with hop headroom: %.0f units on platform %d (%s, %.0f..%.0f x, %.0f..%.0f y)\n",
			longest, longestPlat, pw->plats[longestPlat].kind,
			pw->plats[longestPlat].mins[0], pw->plats[longestPlat].maxs[0],
			pw->plats[longestPlat].mins[1], pw->plats[longestPlat].maxs[1] );
	if ( w->hasStart )
		fprintf( f, "- start trigger %.0f..%.0f %.0f..%.0f %.0f..%.0f\n", w->startMins[0], w->startMaxs[0],
			w->startMins[1], w->startMaxs[1], w->startMins[2], w->startMaxs[2] );
	if ( w->hasFinish )
		fprintf( f, "- finish trigger %.0f..%.0f %.0f..%.0f %.0f..%.0f\n", w->finishMins[0], w->finishMaxs[0],
			w->finishMins[1], w->finishMaxs[1], w->finishMins[2], w->finishMaxs[2] );
	if ( pw->nEdges )
		fprintf( f, "- platform graph: %d connected platform pairs from %d swept flights\n", pw->nEdges, pw->swept );

	/* the route, region by region */
	if ( pw->routeLen > 0 ) {
		int last = -1;
		fprintf( f, "\n## The route, region by region\n\n" );
		fprintf( f, "Estimated %.3f s over %d steps (%d A* expansions). Each region is one platform\n",
			pw->routeTime, pw->routeLen, pw->routeExpanded );
		fprintf( f, "the route stands on; the line under it is how the route leaves it.\n\n" );
		for ( i = 0; i < pw->routeLen; i++ ) {
			const platStep *s = &pw->route[i];
			if ( s->fromPlat >= 0 && s->fromPlat != last ) {
				const platform *p = &pw->plats[s->fromPlat];
				char drop[64];
				dropText( p, drop, sizeof( drop ) );
				fprintf( f, "### Platform %d, %s, floor z %.0f..%.0f\n\n", p->id, p->kind, p->mins[2] - 24.0f, p->maxs[2] - 24.0f );
				fprintf( f, "- bounds x %.0f..%.0f, y %.0f..%.0f, %.0f sq units, width %.0f, longest straight %.0f\n",
					p->mins[0], p->maxs[0], p->mins[1], p->maxs[1], p->area, p->width, p->length );
				fprintf( f, "- head min %.0f, median %.0f%s; %s; %d ledge, %d wall, %d step-up cells%s\n",
					p->headMin, p->headMedian, p->headMin < PLAT_JUMP_RISE ? " (a hop bumps the ceiling in places)" : "",
					drop, p->ledgeCells, p->wallCells, p->stepCells, p->hazardBelow ? ", hazard or void below some ledges" : "" );
				if ( p->nzMin < 0.99f ) fprintf( f, "- sloped: normal z down to %.3f\n", p->nzMin );
				fprintf( f, "\n" );
				last = s->fromPlat;
			}
			if ( s->type == PLAT_STEP_RUN )
				fprintf( f, "  - t %.3f run %.0f units heading %.0f, %.0f -> %.0f ups, to (%.0f %.0f %.0f)\n",
					s->t, hypotf( s->to[0] - s->from[0], s->to[1] - s->from[1] ), s->heading,
					s->speedIn, s->speedOut, s->to[0], s->to[1], s->to[2] - 24.0f );
			else if ( s->type == PLAT_STEP_FLIGHT ) {
				const platFlight *fl = &pw->flights[s->flight];
				fprintf( f, "  - t %.3f %s from (%.0f %.0f %.0f) heading %.0f at %.0f ups: gap %.0f, drop %.0f, %d ms, lands on %d at (%.0f %.0f %.0f) at %.0f ups%s%s\n",
					s->t, platModeName( fl->mode ), s->from[0], s->from[1], s->from[2] - 24.0f, s->heading,
					platSpeed( fl->speedIdx ),
					hypotf( s->to[0] - s->from[0], s->to[1] - s->from[1] ), s->from[2] - s->to[2],
					fl->ticks * simStepMs, s->toPlat, s->to[0], s->to[1], s->to[2] - 24.0f, s->speedOut,
					fl->walls ? ", wall contact" : "", fl->ceilings ? ", ceiling bump" : "" );
			} else if ( s->type == PLAT_STEP_FINISH )
				fprintf( f, "  - t %.3f finish at (%.0f %.0f %.0f), %.0f ups\n", s->t, s->to[0], s->to[1], s->to[2] - 24.0f, s->speedOut );
		}
	}

	/* the platform graph: where the flights connect */
	if ( pw->nEdges ) {
		fprintf( f, "\n## Gaps and drops (the swept platform graph)\n\n" );
		fprintf( f, "Each line is a pair of platforms some real pmove flight connects: the slowest\n" );
		fprintf( f, "launch that made it, the quickest flight's time, its horizontal gap and drop.\n" );
		fprintf( f, "Only pairs between platforms of at least 1024 square units are listed.\n\n" );
		fprintf( f, "| from | to | flights | min ups | quickest ms | gap | drop | headings | walls |\n|---|---|---|---|---|---|---|---|---|\n" );
		for ( i = 0; i < pw->nEdges; i++ ) {
			const platEdge *e = &pw->edges[i];
			if ( pw->plats[e->from].area < 1024.0f || pw->plats[e->to].area < 1024.0f ) continue;
			fprintf( f, "| %d | %d | %d | %.0f | %.0f | %.0f..%.0f | %.0f | %.0f..%.0f | %d |\n",
				e->from, e->to, e->flights, e->minSpeed, e->minTicks * simStepMs, e->gapMin, e->gapMax,
				e->drop, e->headingMin, e->headingMax, e->walls );
		}
	}

	fprintf( f, "\n## Platforms\n\n" );
	fprintf( f, "Platforms of at least 1024 square units, by id (first cell order); route platforms are marked R.\n\n" );
	fprintf( f, "| id | kind | x | y | floor z | area | width | straight | head min/median | ledge/wall/step cells | below |\n|---|---|---|---|---|---|---|---|---|---|---|\n" );
	for ( i = 0; i < pw->nPlats; i++ ) {
		const platform *p = &pw->plats[i];
		if ( p->area < 1024.0f ) continue;
		if ( platOnRoute( pw, i ) ) fprintf( f, "R" );
		platLine( f, p );
	}
	fclose( f );
	return 0;
}

/* ---- the command ---- */

static void printNear( const platWorld *pw, float x, float y, float r ) {
	int i;
	printf( "platforms within %.0f of (%.0f %.0f):\n", r, x, y );
	for ( i = 0; i < pw->nPlats; i++ ) {
		const platform *p = &pw->plats[i];
		float dx = x < p->mins[0] ? p->mins[0] - x : x > p->maxs[0] ? x - p->maxs[0] : 0;
		float dy = y < p->mins[1] ? p->mins[1] - y : y > p->maxs[1] ? y - p->maxs[1] : 0;
		if ( hypotf( dx, dy ) > r ) continue;
		printf( "  %d %-7s x %.0f..%.0f y %.0f..%.0f floor z %.0f..%.0f area %.0f width %.0f straight %.0f head %.0f/%.0f ledge %d wall %d step %d drops %.0f..%.0f hazard sides %d\n",
			p->id, p->kind, p->mins[0], p->maxs[0], p->mins[1], p->maxs[1], p->mins[2] - 24.0f, p->maxs[2] - 24.0f,
			p->area, p->width, p->length, p->headMin, p->headMedian, p->ledgeCells, p->wallCells, p->stepCells,
			p->dropMin, p->dropMax, p->hazardBelow );
	}
}

/* every cell in a rectangle: origin, platform, head and the four sides */
static void printCells( const platWorld *pw, float x0, float y0, float x1, float y1 ) {
	static const char sideCh[] = { '.', 'L', 'W', 'S' };
	int i, d;
	printf( "cells in x %.0f..%.0f y %.0f..%.0f (sides +x +y -x -y: . inner, L ledge, W wall, S step up):\n", x0, x1, y0, y1 );
	for ( i = 0; i < pw->nCells; i++ ) {
		const platCell *c = &pw->cells[i];
		char sides[PLAT_DIRS + 1];
		if ( c->x < x0 || c->x > x1 || c->y < y0 || c->y > y1 ) continue;
		for ( d = 0; d < PLAT_DIRS; d++ ) sides[d] = sideCh[c->side[d]];
		sides[PLAT_DIRS] = 0;
		printf( "  %.1f %.1f floor %.1f nz %.3f head %.0f plat %d region %d sides %s", c->x, c->y, c->z - 24.0f,
			c->nz, c->head, c->plat, c->region, sides );
		for ( d = 0; d < PLAT_DIRS; d++ )
			if ( c->side[d] == PLAT_SIDE_LEDGE ) printf( " drop%d %.0f", d, c->drop[d] );
		printf( "\n" );
	}
}

/* every flight from the sites within r of (x, y), each a real pmove
 * rollout, so an edge can be checked against its own arc */
static void printFlights( platWorld *pw, float x, float y, float r, int speedIdx ) {
	int s, h, m, shown = 0;
	printf( "flights from launch sites within %.0f of (%.0f %.0f) at %.0f ups:\n", r, x, y, platSpeed( speedIdx ) );
	for ( s = 0; s < pw->nSites; s++ ) {
		const platSite *st = &pw->sites[s];
		const platCell *c = &pw->cells[st->cell];
		if ( !st->launch || hypotf( c->x - x, c->y - y ) > r ) continue;
		for ( h = 0; h < platFlightHeadings(); h++ )
			for ( m = 0; m < platModeCount(); m++ ) {
				int fi = platLookupFlight( pw, s, h, speedIdx, m );
				const platFlight *fl = &pw->flights[fi];
				const platCell *lc;
				if ( fl->landCell < 0 && fl->finishTick < 0 ) continue;
				if ( fl->dead ) continue;
				if ( fl->landCell >= 0 && pw->cells[fl->landCell].plat == st->plat ) continue;
				lc = fl->landCell >= 0 ? &pw->cells[fl->landCell] : NULL;
				printf( "  site %d plat %d (%.0f %.0f %.0f) heading %.1f %s -> plat %d (%.1f %.1f %.1f) %d ms, gap %.0f drop %.0f, arrive %.0f ups heading %.1f, walls %d (loss %.0f) ceilings %d\n",
					s, st->plat, c->x, c->y, c->z - 24.0f, h * 360.0f / platFlightHeadings(), platModeName( m ),
					lc ? lc->plat : -1, fl->landPos[0], fl->landPos[1], fl->landPos[2] - 24.0f, fl->ticks * simStepMs,
					hypotf( fl->landPos[0] - c->x, fl->landPos[1] - c->y ), c->z - fl->landPos[2],
					fl->landSpeed, fl->landHeading, fl->walls, fl->wallLoss, fl->ceilings );
				shown++;
			}
	}
	printf( "  %d flights leave their platform\n", shown );
}

/* rolls one memoized flight again from its launch state and checks the
 * landing: the memo is the pmove, not a model of it */
static int verifyFlights( platWorld *pw ) {
	int i, bad = 0;
	for ( i = 0; i < pw->nFlights; i++ ) {
		platFlight again;
		const platFlight *fl = &pw->flights[i];
		platFly( pw, fl->site, fl->heading, fl->speedIdx, fl->mode, &again, NULL, 0, NULL );
		if ( again.landCell != fl->landCell || again.ticks != fl->ticks
			|| again.landPos[0] != fl->landPos[0] || again.landPos[1] != fl->landPos[1] ) bad++;
	}
	printf( "platforms: re-rolled %d memoized flights, %d differ\n", pw->nFlights, bad );
	return bad;
}

/* every wall face within r of (x, y): the plane, its span and height,
 * and the standing platforms on its open side */
static void printFaces( const platWorld *pw, float x, float y, float r ) {
	int i, k, shown = 0;
	printf( "wall faces within %.0f of (%.0f %.0f):\n", r, x, y );
	for ( i = 0; i < pw->nFaces; i++ ) {
		const platFace *F = &pw->faces[i];
		float ts = ( x - F->p0[0] ) * F->t[0] + ( y - F->p0[1] ) * F->t[1];
		float qx, qy, d;
		if ( ts < 0.0f ) ts = 0.0f;
		if ( ts > F->span ) ts = F->span;
		qx = F->p0[0] + F->t[0] * ts;
		qy = F->p0[1] + F->t[1] * ts;
		d = hypotf( x - qx, y - qy );
		if ( d > r ) continue;
		printf( "  face %d n (%.3f %.3f 0) plane %.1f span %.0f (%.0f %.0f to %.0f %.0f) z %.0f..%.0f cells %d plats %d\n",
			i, F->n[0], F->n[1], F->d, F->span,
			F->p0[0], F->p0[1], F->p0[0] + F->t[0] * F->span, F->p0[1] + F->t[1] * F->span,
			F->zmin, F->zmax, F->cells, F->plats );
		{
			int plats[8], np = 0;
			for ( k = F->sampleStart; k < F->sampleStart + F->sampleCount; k++ ) {
				int plat = pw->cells[pw->faceSamples[k].cell].plat;
				int m, dup = 0;
				for ( m = 0; m < np; m++ ) if ( plats[m] == plat ) dup = 1;
				if ( !dup && np < 8 ) plats[np++] = plat;
			}
			printf( "    platforms:" );
			for ( k = 0; k < np; k++ ) printf( " %d", plats[k] );
			printf( "\n" );
		}
		shown++;
	}
	printf( "  %d faces\n", shown );
}

/* every wall turn from the sites within r of (x, y) at one heading and
 * speed, printed with its contact: the probe that shows what the edge
 * really does at a corner */
static void printWallFlights( platWorld *pw, float x, float y, float r, int speedIdx, float headingDeg ) {
	int s, f, a, shown = 0;
	float rad = headingDeg * ( float )M_PI / 180.0f;
	float dx = cosf( rad ), dy = sinf( rad );
	printf( "wall turns from sites within %.0f of (%.0f %.0f) at %.1f heading, %.0f ups:\n",
		r, x, y, headingDeg, speedIdx >= 0 ? platSpeed( speedIdx ) : 0.0f );
	for ( s = 0; s < pw->nSites; s++ ) {
		const platCell *c = &pw->cells[pw->sites[s].cell];
		if ( hypotf( c->x - x, c->y - y ) > r ) continue;
		for ( f = pw->siteFaceStart[s]; f < pw->siteFaceStart[s + 1]; f++ ) {
			const platFace *F = &pw->faces[pw->siteFaces[f]];
			float h = F->n[0] * c->x + F->n[1] * c->y - F->d;
			float denom = dx * F->n[0] + dy * F->n[1];
			float L, hitx, hity, thit, aims[8];
			int nAims = 0, nSpread, si, s0, s1;
			if ( getenv( "PUFFLING_WALL_DEBUG" ) )
				fprintf( stderr, "probe site %d face %d h %.1f denom %.2f z %.1f\n",
					s, pw->siteFaces[f], h, denom, c->z );
			if ( h < 20.0f || h > pw->prm.wallRange || denom > -0.05f ) continue;
			L = h / -denom;
			if ( L > pw->prm.wallRange + 240.0f ) continue;
			hitx = c->x + dx * L;
			hity = c->y + dy * L;
			thit = ( hitx - F->p0[0] ) * F->t[0] + ( hity - F->p0[1] ) * F->t[1];
			if ( thit < -64.0f || thit > F->span + 64.0f ) continue;
			aims[nAims++] = thit < 0.0f ? 0.0f : thit > F->span ? F->span : thit;
			nSpread = pw->prm.wallAims > 0 ? pw->prm.wallAims : 1;
			if ( nSpread > 6 ) nSpread = 6;
			for ( a = 0; a < nSpread; a++ ) {
				float at = F->span * ( a + 0.5f ) / nSpread;
				int k, dup = 0;
				for ( k = 0; k < nAims; k++ )
					if ( fabsf( aims[k] - at ) < 0.05f * F->span + 8.0f ) dup = 1;
				if ( !dup && nAims < 8 ) aims[nAims++] = at;
			}
			s0 = speedIdx >= 0 ? speedIdx : 0;
			s1 = speedIdx >= 0 ? speedIdx : platSpeedCount() - 1;
			for ( si = s0; si <= s1; si++ )
				for ( a = 0; a < nAims; a++ ) {
					platFlight fl;
					platWallTurn wt;
					if ( !platFlyWall( pw, s, pw->siteFaces[f], si, headingDeg, aims[a], &fl, &wt, NULL, 0, NULL ) )
						continue;
					printf( "  site %d (%.0f %.0f %.0f) face %d aim %.0f/%.0f: contact at (%.0f %.0f %.0f) tick %d, angle %.1f deg, normal %.0f ups, %.0f -> %.0f ups heading %.1f, pm %d, land plat %d (%.0f %.0f %.0f) %.0f ups, %d ms, %d walls\n",
						s, c->x, c->y, c->z - 24.0f, pw->siteFaces[f], aims[a], F->span,
						wt.contactPos[0], wt.contactPos[1], wt.contactPos[2] - 24.0f, wt.tick,
						wt.contactAngle, wt.normalSpeed, platSpeed( si ), wt.contactSpeed, wt.contactHeading,
						wt.pmTime,
						fl.landCell >= 0 ? pw->cells[fl.landCell].plat : -1,
						fl.landPos[0], fl.landPos[1], fl.landPos[2] - 24.0f, fl.landSpeed,
						fl.ticks * simStepMs, fl.walls );
					shown++;
				}
		}
	}
	printf( "  %d wall turns\n", shown );
}

/* try wall turns from the real states of a plan near (x, y): the only
 * honest way to see what a corner offers, because the launch heading is
 * the velocity the plan actually has */
static float velHeadingDeg( const playerState_t *ps ) {
	if ( hypotf( ps->velocity[0], ps->velocity[1] ) < 1.0f ) return ps->viewangles[YAW];
	return atan2f( ps->velocity[1], ps->velocity[0] ) * 180.0f / ( float )M_PI;
}

static void printWallFromPlan( platWorld *pw, const simWorld *w, const char *planPath,
	float x, float y, float r, float tickStep ) {
	plan pl = planParse( planPath );
	simPlayer p;
	int i, t, next = 0;
	if ( pl.count == 0 ) {
		fprintf( stderr, "platforms: cannot read plan %s\n", planPath );
		return;
	}
	printf( "wall turns from %s near (%.0f %.0f) within %.0f:\n", planPath, x, y, r );
	simPlanInitPlayer( w, &pl, &p );
	for ( i = 0; i < pl.count; i++ ) {
		const planRow *row = &pl.rows[i];
		for ( t = 0; t < row->ticks; t++ ) {
			simCmd cmd;
			float speed;
			int f, a, shown = 0;
			planRowCmd( row, t, &cmd );
			simStep( w, &p, &cmd );
			speed = simXY( &p.ps );
			if ( hypotf( p.ps.origin[0] - x, p.ps.origin[1] - y ) > r ) {
				if ( p.dead || p.finished ) break;
				continue;
			}
			if ( p.steps < next ) continue;
			next = p.steps + ( int )tickStep;
			if ( speed < 250.0f ) continue;
			for ( f = 0; f < pw->nFaces; f++ ) {
				const platFace *F = &pw->faces[f];
				float h = F->n[0] * p.ps.origin[0] + F->n[1] * p.ps.origin[1] - F->d;
				float ts, bestAim[6], aims[6];
				int nA = 0;
				if ( h < 20.0f || h > pw->prm.wallRange ) continue;
				ts = ( p.ps.origin[0] - F->p0[0] ) * F->t[0] + ( p.ps.origin[1] - F->p0[1] ) * F->t[1];
				bestAim[0] = ts < 0.0f ? 0.0f : ts > F->span ? F->span : ts;
				bestAim[1] = F->span * 0.15f;
				bestAim[2] = F->span * 0.5f;
				bestAim[3] = F->span * 0.85f;
				for ( a = 0; a < 4; a++ ) {
					int dup = 0, k;
					for ( k = 0; k < nA; k++ )
						if ( fabsf( aims[k] - bestAim[a] ) < 0.05f * F->span + 8.0f ) dup = 1;
					if ( !dup ) aims[nA++] = bestAim[a];
				}
				for ( a = 0; a < nA; a++ ) {
					platFlight fl;
					platWallTurn wt;
					if ( !platFlyWallFrom( pw, p, f, aims[a], simGrounded( &p.ps ), &fl, &wt, NULL, 0, NULL ) )
						continue;
					printf( "  move %4d t %5d (%.0f %.0f %.0f) %.0f ups heading %.0f speed %d: face %d aim %.0f -> contact tick %d at (%.0f %.0f %.0f), angle %.1f deg, %.0f ups kept, land plat %d (%.0f %.0f %.0f) %.0f ups, %d ms\n",
						p.steps, p.started ? ( p.steps - p.startStep ) * simStepMs : p.steps * simStepMs,
						p.ps.origin[0], p.ps.origin[1], p.ps.origin[2] - 24.0f, speed, velHeadingDeg( &p.ps ),
						simGrounded( &p.ps ) ? 1 : 0,
						f, aims[a], wt.tick, wt.contactPos[0], wt.contactPos[1], wt.contactPos[2] - 24.0f,
						wt.contactAngle, wt.contactSpeed,
						fl.landCell >= 0 ? pw->cells[fl.landCell].plat : -1,
						fl.landPos[0], fl.landPos[1], fl.landPos[2] - 24.0f, fl.landSpeed,
						fl.ticks * simStepMs );
					shown++;
				}
				if ( shown ) break;
			}
		}
		if ( p.dead || p.finished ) break;
	}
	planFree( &pl );
}

int platformsMain( const simWorld *w, int argc, char **argv ) {
	platParams prm;
	platWorld *pw;
	const char *json = NULL, *top = NULL, *side = NULL, *report = NULL, *rulerOut = NULL, *landings = NULL;
	float scale = 8.0f, nearX = 0, nearY = 0, nearR = 0, flX = 0, flY = 0, flR = 0;
	float faceX = 0, faceY = 0, faceR = 0;
	float wfX = 0, wfY = 0, wfR = 0, wfHeading = 90.0f;
	float wpX = 0, wpY = 0, wpR = 0, wpStep = 1.0f;
	float cellBox[4] = { 0, 0, 0, 0 };
	int hasCells = 0, hasFaces = 0, hasWf = 0, wfSpeed = 8, hasWp = 0;
	const char *wpPlan = NULL;
	int i, doRoute = 0, sweep = 0, hasNear = 0, hasFl = 0, flSpeed = 4, verify = 0, rc = 0;
	const char *chainOut = NULL, *chainReport = NULL;
	platChainCfg chainCfg;
	platDefaults( &prm );
	platChainDefaults( &chainCfg );
	for ( i = 3; i < argc; i++ ) {
		if ( !strcmp( argv[i], "--cell" ) && i + 1 < argc ) prm.cell = atof( argv[++i] );
		else if ( !strcmp( argv[i], "--threads" ) && i + 1 < argc ) prm.threads = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--json" ) && i + 1 < argc ) json = argv[++i];
		else if ( !strcmp( argv[i], "--top" ) && i + 1 < argc ) top = argv[++i];
		else if ( !strcmp( argv[i], "--side" ) && i + 1 < argc ) side = argv[++i];
		else if ( !strcmp( argv[i], "--scale" ) && i + 1 < argc ) scale = atof( argv[++i] );
		else if ( !strcmp( argv[i], "--report" ) && i + 1 < argc ) report = argv[++i];
		else if ( !strcmp( argv[i], "--route" ) ) doRoute = 1;
		else if ( !strcmp( argv[i], "--ruler-out" ) && i + 1 < argc ) { rulerOut = argv[++i]; doRoute = 1; }
		else if ( !strcmp( argv[i], "--landings" ) && i + 1 < argc ) { landings = argv[++i]; doRoute = 1; }
		else if ( !strcmp( argv[i], "--sweep" ) ) sweep = 1;
		else if ( !strcmp( argv[i], "--sweep-quick" ) ) { sweep = 1; prm.sweepQuick = 1; }
		else if ( !strcmp( argv[i], "--verify" ) ) verify = 1;
		else if ( !strcmp( argv[i], "--chain" ) && i + 1 < argc ) { chainOut = argv[++i]; doRoute = 1; }
		else if ( !strcmp( argv[i], "--chain-report" ) && i + 1 < argc ) chainReport = argv[++i];
		else if ( !strcmp( argv[i], "--chain-width" ) && i + 1 < argc ) chainCfg.width = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--chain-edges" ) && i + 1 < argc ) chainCfg.maxEdges = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--chain-windup" ) && i + 1 < argc ) chainCfg.windupTicks = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--chain-partial" ) && i + 1 < argc ) chainCfg.partialEdges = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--chain-seed" ) && i + 1 < argc ) chainCfg.seed = argv[++i];
		else if ( !strcmp( argv[i], "--chain-seed-ticks" ) && i + 1 < argc ) chainCfg.seedTicks = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--chain-quiet" ) ) chainCfg.verbose = 0;
		else if ( !strcmp( argv[i], "--chain-loud" ) ) chainCfg.verbose = 2;
		else if ( !strcmp( argv[i], "--epsilon" ) && i + 1 < argc ) prm.epsilon = atof( argv[++i] );
		else if ( !strcmp( argv[i], "--h-speed" ) && i + 1 < argc ) prm.hSpeed = atof( argv[++i] );
		else if ( !strcmp( argv[i], "--max-expand" ) && i + 1 < argc ) prm.maxExpand = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--start-speed" ) && i + 1 < argc ) prm.startSpeed = atof( argv[++i] );
		else if ( !strcmp( argv[i], "--start-margin" ) && i + 1 < argc ) prm.startMargin = atof( argv[++i] );
		else if ( !strcmp( argv[i], "--no-nav" ) ) prm.useNav = 0;
		else if ( !strcmp( argv[i], "--no-cache" ) ) prm.useCache = 0;
		else if ( !strcmp( argv[i], "--wall-turns" ) ) prm.wallTurns = 1;
		else if ( !strcmp( argv[i], "--wall-range" ) && i + 1 < argc ) prm.wallRange = atof( argv[++i] );
		else if ( !strcmp( argv[i], "--wall-aims" ) && i + 1 < argc ) prm.wallAims = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--walls" ) && i + 3 < argc ) {
			hasFaces = 1;
			faceX = atof( argv[i + 1] ); faceY = atof( argv[i + 2] ); faceR = atof( argv[i + 3] );
			i += 3;
		} else if ( !strcmp( argv[i], "--wall-flights" ) && i + 5 < argc ) {
			hasWf = 1;
			wfX = atof( argv[i + 1] ); wfY = atof( argv[i + 2] ); wfR = atof( argv[i + 3] );
			wfSpeed = atoi( argv[i + 4] ); wfHeading = atof( argv[i + 5] );
			i += 5;
		} else if ( !strcmp( argv[i], "--wall-plan" ) && i + 5 < argc ) {
			hasWp = 1;
			wpPlan = argv[i + 1];
			wpX = atof( argv[i + 2] ); wpY = atof( argv[i + 3] ); wpR = atof( argv[i + 4] );
			wpStep = atof( argv[i + 5] );
			i += 5;
		} else if ( !strcmp( argv[i], "--near" ) && i + 3 < argc ) {
			hasNear = 1;
			nearX = atof( argv[i + 1] ); nearY = atof( argv[i + 2] ); nearR = atof( argv[i + 3] );
			i += 3;
		} else if ( !strcmp( argv[i], "--cells" ) && i + 4 < argc ) {
			hasCells = 1;
			cellBox[0] = atof( argv[i + 1] ); cellBox[1] = atof( argv[i + 2] );
			cellBox[2] = atof( argv[i + 3] ); cellBox[3] = atof( argv[i + 4] );
			i += 4;
		} else if ( !strcmp( argv[i], "--flights" ) && i + 4 < argc ) {
			hasFl = 1;
			flX = atof( argv[i + 1] ); flY = atof( argv[i + 2] ); flR = atof( argv[i + 3] );
			flSpeed = atoi( argv[i + 4] );
			i += 4;
		} else {
			fprintf( stderr, "platforms: unknown option %s\n", argv[i] );
			return 1;
		}
	}
	prm.verbose = 1;
	pw = platBuild( w, &prm );
	if ( hasNear ) printNear( pw, nearX, nearY, nearR );
	if ( hasCells ) printCells( pw, cellBox[0], cellBox[1], cellBox[2], cellBox[3] );
	if ( hasFaces ) printFaces( pw, faceX, faceY, faceR );
	if ( hasWf ) printWallFlights( pw, wfX, wfY, wfR, wfSpeed, wfHeading );
	if ( hasWp ) printWallFromPlan( pw, w, wpPlan, wpX, wpY, wpR, wpStep );
	if ( hasFl ) printFlights( pw, flX, flY, flR, flSpeed );
	if ( sweep ) platSweep( pw );
	if ( doRoute && platRoute( pw, rulerOut, landings ) < 0 ) rc = 1;
	if ( chainOut && platChain( pw, &chainCfg, chainOut, chainReport ) < 0 ) rc = 1;
	if ( verify && verifyFlights( pw ) ) rc = 1;
	if ( json && platWriteJson( pw, json ) ) rc = 1;
	if ( top && platWriteTop( pw, top, scale ) ) rc = 1;
	if ( side && platWriteSide( pw, side, scale ) ) rc = 1;
	if ( report && platWriteReport( pw, report ) ) rc = 1;
	platFree( pw );
	return rc;
}
