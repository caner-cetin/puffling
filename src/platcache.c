/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The platform graph's build and sweep are deterministic from the BSP and
 * the build parameters, but they cost a full 5M cell scan and a 639k
 * flight sweep on every run. Keep them in one mmap-able file, the way the
 * nav keeps its solved graph. The flights are copied on load because a
 * later route or chain may append one that the sweep did not roll. */
#include "platpriv.h"
#include "nav.h"
#include <stdint.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>

#define PLAT_CACHE_MAGIC 0x504c415443414348ULL   /* "PLATCACH" */
#define PLAT_CACHE_FORMAT 5

typedef struct {
	uint64_t magic;
	uint32_t format;
	uint32_t keyLen;
	int32_t checksum;
	int32_t nx, ny;
	int32_t nCells, nPlats, nRegions, nSites;
	int32_t nFaces, nFaceSamples, nSiteFaces;
	int32_t nFlights, nEdges, swept;
	float x0, y0, zTop, zBottom;
	uint64_t off[12];
} PlatCacheHeader;

static int cacheDir( char *out, size_t n ) {
	struct stat st;
	const char *base = ".cache/platforms";
	if ( stat( "puffling", &st ) == 0 && S_ISDIR( st.st_mode ) )
		base = "puffling/.cache/platforms";
	if ( snprintf( out, n, "%s", base ) >= ( int )n ) return -1;
	return 0;
}

static unsigned long long fnv1a( const char *s ) {
	unsigned long long h = 1469598103934665603ULL;
	while ( *s ) {
		h ^= ( unsigned char )*s++;
		h *= 1099511628211ULL;
	}
	return h;
}

static void cacheKey( const simWorld *w, const platParams *p, int sweep, char *out, size_t n ) {
	snprintf( out, n,
		"v5 checksum=%d cell=%.6f k=%.6f turn=%.6f walls=%d range=%.6f aims=%d nav=%d sweep=%d headings=%d speeds=%d modes=%d",
		w->checksum, (double)p->cell, (double)p->k, (double)p->turnAccel,
		p->wallTurns, (double)p->wallRange, p->wallAims, p->useNav, sweep,
		platFlightHeadings(), platSpeedCount(), platModeCount() );
}

static int writeAll( int fd, const void *data, size_t len ) {
	const char *p = data;
	while ( len ) {
		ssize_t n = write( fd, p, len );
		if ( n < 0 ) {
			if ( errno == EINTR ) continue;
			return -1;
		}
		p += n;
		len -= ( size_t )n;
	}
	return 0;
}

static int putArray( int fd, uint64_t *off, const void *data, size_t bytes ) {
	off_t cur = lseek( fd, 0, SEEK_CUR );
	size_t pad = ( 4096 - ( ( size_t )cur & 4095 ) ) & 4095;
	static const char zero[4096];
	if ( pad && writeAll( fd, zero, pad ) != 0 ) return -1;
	off[0] = ( uint64_t )cur + pad;
	if ( bytes == 0 ) return 0;
	return writeAll( fd, data, bytes );
}

[[nodiscard]] int platCacheWrite( platWorld *pw, int sweep ) {
	char dir[512], path[640], tmp[704], key[512];
	PlatCacheHeader h;
	int fd, ncol = pw->nx * pw->ny;
	size_t keyLen, pad;
	int64_t pos;
	if ( !pw || pw->cached ) return -1;
	if ( cacheDir( dir, sizeof( dir ) ) != 0 ) return -1;
	{
		char parent[512];
		char *slash;
		snprintf( parent, sizeof( parent ), "%s", dir );
		slash = strrchr( parent, '/' );
		if ( slash ) { *slash = 0; ( void )mkdir( parent, 0777 ); }
	}
	( void )mkdir( dir, 0777 );
	cacheKey( pw->w, &pw->prm, sweep, key, sizeof( key ) );
	snprintf( path, sizeof( path ), "%s/%016llx.bin", dir, fnv1a( key ) );
	snprintf( tmp, sizeof( tmp ), "%s.tmp.%ld", path, ( long )getpid() );
	keyLen = strlen( key ) + 1;
	memset( &h, 0, sizeof( h ) );
	h.magic = PLAT_CACHE_MAGIC;
	h.format = PLAT_CACHE_FORMAT;
	h.keyLen = ( uint32_t )keyLen;
	h.checksum = pw->w->checksum;
	h.nx = pw->nx; h.ny = pw->ny;
	h.nCells = pw->nCells; h.nPlats = pw->nPlats; h.nRegions = pw->nRegions;
	h.nSites = pw->nSites; h.nFaces = pw->nFaces; h.nFaceSamples = pw->nFaceSamples;
	h.nSiteFaces = pw->nSites > 0 && pw->siteFaceStart ? pw->siteFaceStart[pw->nSites] : 0;
	h.nFlights = pw->nFlights; h.nEdges = pw->nEdges;
	h.swept = sweep && pw->swept ? 1 : 0;
	h.x0 = pw->x0; h.y0 = pw->y0; h.zTop = pw->zTop; h.zBottom = pw->zBottom;
	fd = open( tmp, O_WRONLY | O_CREAT | O_TRUNC, 0666 );
	if ( fd < 0 ) return -1;
	/* the key follows the header, padded so every array is 8-byte aligned */
	if ( writeAll( fd, &h, sizeof( h ) ) != 0
		|| writeAll( fd, key, keyLen ) != 0 ) { close( fd ); unlink( tmp ); return -1; }
	pad = ( 8 - ( ( sizeof( h ) + keyLen ) & 7 ) ) & 7;
	if ( pad ) { static const char zero[8]; if ( writeAll( fd, zero, pad ) != 0 ) { close( fd ); unlink( tmp ); return -1; } }
	/* hot arrays first, cold cells and neighbours last; every section is
	 * page aligned so a section can be advised or dropped on its own */
	if ( putArray( fd, &h.off[0], pw->edges, ( size_t )pw->nEdges * sizeof( platEdge ) ) != 0 ) goto fail;
	if ( putArray( fd, &h.off[1], pw->flights, ( size_t )pw->nFlights * sizeof( platFlight ) ) != 0 ) goto fail;
	if ( putArray( fd, &h.off[2], pw->sites, ( size_t )pw->nSites * sizeof( platSite ) ) != 0 ) goto fail;
	if ( putArray( fd, &h.off[3], pw->siteFaces, ( size_t )h.nSiteFaces * sizeof( int ) ) != 0 ) goto fail;
	if ( putArray( fd, &h.off[4], pw->siteFaceStart, ( size_t )( pw->nSites + 1 ) * sizeof( int ) ) != 0 ) goto fail;
	if ( putArray( fd, &h.off[5], pw->faces, ( size_t )pw->nFaces * sizeof( platFace ) ) != 0 ) goto fail;
	if ( putArray( fd, &h.off[6], pw->faceSamples, ( size_t )pw->nFaceSamples * sizeof( platFaceSample ) ) != 0 ) goto fail;
	if ( putArray( fd, &h.off[7], pw->plats, ( size_t )pw->nPlats * sizeof( platform ) ) != 0 ) goto fail;
	if ( putArray( fd, &h.off[8], pw->colStart, ( size_t )( ncol + 1 ) * sizeof( int ) ) != 0 ) goto fail;
	if ( putArray( fd, &h.off[9], pw->cells, ( size_t )pw->nCells * sizeof( platCell ) ) != 0 ) goto fail;
	if ( putArray( fd, &h.off[10], pw->nb, ( size_t )pw->nCells * sizeof( *pw->nb ) ) != 0 ) goto fail;
	if ( putArray( fd, &h.off[11], pw->hazardZ, ( size_t )ncol * sizeof( float ) ) != 0 ) goto fail;
	pos = ( int64_t )lseek( fd, 0, SEEK_SET );
	if ( pos != 0 || writeAll( fd, &h, sizeof( h ) ) != 0 ) goto fail;
	if ( close( fd ) != 0 ) { unlink( tmp ); return -1; }
	if ( rename( tmp, path ) != 0 ) { unlink( tmp ); return -1; }
	return 0;
fail:
	close( fd );
	unlink( tmp );
	return -1;
}

platWorld *platCacheLoad( const simWorld *w, const platParams *p, int sweep ) {
	char dir[512], path[640], key[512], headerKey[512];
	PlatCacheHeader h;
	struct stat st;
	void *map;
	platWorld *pw;
	int fd, ncol, i;
	if ( cacheDir( dir, sizeof( dir ) ) != 0 ) return NULL;
	cacheKey( w, p, sweep, key, sizeof( key ) );
	snprintf( path, sizeof( path ), "%s/%016llx.bin", dir, fnv1a( key ) );
	fd = open( path, O_RDONLY );
	if ( fd < 0 ) return NULL;
	if ( fstat( fd, &st ) != 0 || st.st_size < ( off_t )sizeof( h ) ) { close( fd ); return NULL; }
	/* ask the kernel to read the file in before the search, in chunks
	 * because radvisory's count is an int */
	{
		struct radvisory ra;
		off_t left = st.st_size, base = 0;
		while ( left > 0 ) {
			ra.ra_offset = base;
			ra.ra_count = ( int )( left > INT_MAX ? INT_MAX : left );
			if ( fcntl( fd, F_RDADVISE, &ra ) != 0 ) break;
			base += ra.ra_count;
			left -= ra.ra_count;
		}
	}
	map = mmap( NULL, ( size_t )st.st_size, PROT_READ, MAP_SHARED, fd, 0 );
	close( fd );
	if ( map == MAP_FAILED ) return NULL;
	( void )madvise( map, ( size_t )st.st_size, MADV_WILLNEED );
	h = *( const PlatCacheHeader * )map;
	if ( h.magic != PLAT_CACHE_MAGIC || h.format != PLAT_CACHE_FORMAT
		|| h.checksum != w->checksum || h.keyLen == 0 || h.keyLen >= sizeof( headerKey )
		|| ( uint64_t )sizeof( h ) + h.keyLen > ( uint64_t )st.st_size
		|| ( sweep && !h.swept ) ) {
		munmap( map, ( size_t )st.st_size );
		return NULL;
	}
	memcpy( headerKey, ( const char * )map + sizeof( h ), h.keyLen );
	headerKey[h.keyLen - 1] = 0;
	if ( strcmp( headerKey, key ) != 0 ) {
		munmap( map, ( size_t )st.st_size );
		return NULL;
	}
	if ( h.nx <= 0 || h.ny <= 0 || h.nCells < 0 || h.nPlats < 0 || h.nSites < 0
		|| h.nFlights < 0 || h.nEdges < 0 || h.nFaces < 0 || h.nFaceSamples < 0
		|| h.nSiteFaces < 0 || ( uint64_t )h.nx * ( uint64_t )h.ny > 100000000ULL ) {
		munmap( map, ( size_t )st.st_size );
		return NULL;
	}
	ncol = h.nx * h.ny;
#define CACHE_HAS( i, cnt, type ) ( ( uint64_t )h.off[i] <= ( uint64_t )st.st_size \
	&& ( uint64_t )( cnt ) <= ( ( uint64_t )st.st_size - ( uint64_t )h.off[i] ) / sizeof( type ) )
	if ( !CACHE_HAS( 0, h.nEdges, platEdge ) || !CACHE_HAS( 1, h.nFlights, platFlight )
		|| !CACHE_HAS( 2, h.nSites, platSite ) || !CACHE_HAS( 3, h.nSiteFaces, int )
		|| !CACHE_HAS( 4, h.nSites + 1, int ) || !CACHE_HAS( 5, h.nFaces, platFace )
		|| !CACHE_HAS( 6, h.nFaceSamples, platFaceSample ) || !CACHE_HAS( 7, h.nPlats, platform )
		|| !CACHE_HAS( 8, ncol + 1, int ) || !CACHE_HAS( 9, h.nCells, platCell )
		|| !( ( uint64_t )h.off[10] <= ( uint64_t )st.st_size
			&& ( uint64_t )h.nCells <= ( ( uint64_t )st.st_size - ( uint64_t )h.off[10] ) / ( sizeof( int ) * PLAT_DIRS ) )
		|| !CACHE_HAS( 11, ncol, float ) ) {
		munmap( map, ( size_t )st.st_size );
		return NULL;
	}
#undef CACHE_HAS
	pw = calloc( 1, sizeof( *pw ) );
	if ( !pw ) { munmap( map, ( size_t )st.st_size ); return NULL; }
	pw->w = w;
	pw->prm = *p;
	pw->x0 = h.x0; pw->y0 = h.y0; pw->zTop = h.zTop; pw->zBottom = h.zBottom;
	pw->nx = h.nx; pw->ny = h.ny;
	pw->nCells = h.nCells; pw->nPlats = h.nPlats; pw->nRegions = h.nRegions;
	pw->nSites = h.nSites; pw->nFaces = h.nFaces; pw->nFaceSamples = h.nFaceSamples;
	pw->nFlights = h.nFlights; pw->nEdges = h.nEdges; pw->swept = h.swept;
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wcast-align"
	/* every array starts 8-byte aligned after the key padding */
	pw->edges = ( platEdge * )( ( char * )map + h.off[0] );
	pw->sites = ( platSite * )( ( char * )map + h.off[2] );
	pw->siteFaces = ( int * )( ( char * )map + h.off[3] );
	pw->siteFaceStart = ( int * )( ( char * )map + h.off[4] );
	pw->faces = ( platFace * )( ( char * )map + h.off[5] );
	pw->faceSamples = ( platFaceSample * )( ( char * )map + h.off[6] );
	pw->plats = ( platform * )( ( char * )map + h.off[7] );
	pw->colStart = ( int * )( ( char * )map + h.off[8] );
	pw->cells = ( platCell * )( ( char * )map + h.off[9] );
	pw->nb = ( int ( * )[PLAT_DIRS] )( ( char * )map + h.off[10] );
	pw->hazardZ = ( float * )( ( char * )map + h.off[11] );
#pragma clang diagnostic pop
	/* the flights must grow when a route asks for a key the sweep missed */
	pw->flights = malloc( ( size_t )( h.nFlights ? h.nFlights : 1 ) * sizeof( platFlight ) );
	if ( !pw->flights ) { free( pw ); munmap( map, ( size_t )st.st_size ); return NULL; }
	memcpy( pw->flights, ( char * )map + h.off[1], ( size_t )h.nFlights * sizeof( platFlight ) );
	pw->capFlights = h.nFlights;
	pw->cacheMap = map;
	pw->cacheSize = ( size_t )st.st_size;
	pw->cached = 1;
	/* rebuild the flight memo index from the copied array */
	{
		int cap = 1 << 4;
		long long fh = platFlightHeadings();
		long long ns = platSpeedCount(), nm = platModeCount();
		while ( cap < h.nFlights * 2 + 16 ) cap <<= 1;
		pw->fKeys = malloc( ( size_t )cap * sizeof( long long ) );
		pw->fVals = malloc( ( size_t )cap * sizeof( int ) );
		if ( !pw->fKeys || !pw->fVals ) { platCacheFree( pw ); return NULL; }
		for ( i = 0; i < cap; i++ ) pw->fKeys[i] = -1;
		for ( i = 0; i < h.nFlights; i++ ) {
			const platFlight *f = &pw->flights[i];
			long long k = ( ( ( long long )f->site * fh + f->heading ) * ns + f->speedIdx ) * nm + f->mode;
			unsigned long long u = ( unsigned long long )k * 0x9E3779B97F4A7C15ULL;
			int s = ( int )( u >> 24 ) & ( cap - 1 );
			while ( pw->fKeys[s] >= 0 ) s = ( s + 1 ) & ( cap - 1 );
			pw->fKeys[s] = k;
			pw->fVals[s] = i;
		}
		pw->fCap = cap;
	}
	return pw;
}

void platCacheAdvise( platWorld *pw, int random ) {
	if ( pw && pw->cacheMap && pw->cacheSize )
		( void )madvise( pw->cacheMap, pw->cacheSize, random ? MADV_RANDOM : MADV_SEQUENTIAL );
}

void platCacheFree( platWorld *pw ) {
	if ( !pw ) return;
	free( pw->fKeys );
	free( pw->fVals );
	free( pw->flights );
	free( pw->route );
	if ( pw->nav ) navFree( pw->nav );
	if ( pw->cacheMap ) munmap( pw->cacheMap, pw->cacheSize );
	free( pw );
}
