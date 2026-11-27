/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "entities.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* ---- a minimal IBSP reader, only for the entity report ---- */

typedef struct {
	unsigned char *data;
	long size;
	int lumpOffset[64], lumpLength[64];
	int numLumps;
} bspFile;

static int bspOpen( bspFile *b, const char *path ) {
	FILE *f = fopen( path, "rb" );
	long size;
	unsigned char *data;
	if ( !f ) return 0;
	if ( fseek( f, 0, SEEK_END ) != 0 ) { fclose( f ); return 0; }
	size = ftell( f );
	if ( size <= 0 || fseek( f, 0, SEEK_SET ) != 0 ) { fclose( f ); return 0; }
	data = malloc( ( size_t )size );
	if ( !data ) { fclose( f ); return 0; }
	if ( fread( data, 1, ( size_t )size, f ) != ( size_t )size ) {
		free( data );
		fclose( f );
		return 0;
	}
	fclose( f );
	memset( b, 0, sizeof( *b ) );
	b->data = data;
	b->size = size;
	if ( size < 8 || memcmp( data, "IBSP", 4 ) != 0 ) {
		free( data );
		b->data = NULL;
		return 0;
	}
	b->numLumps = ( int )( ( size - 8 ) / 8 );
	if ( b->numLumps > 64 ) b->numLumps = 64;
	for ( int i = 0; i < b->numLumps; i++ ) {
		int off, len;
		memcpy( &off, data + 8 + i * 8, 4 );
		memcpy( &len, data + 12 + i * 8, 4 );
		if ( off < 0 || len < 0 || ( long )off + len > size ) {
			off = 0;
			len = 0;
		}
		b->lumpOffset[i] = off;
		b->lumpLength[i] = len;
	}
	return 1;
}

static const unsigned char *bspLump( const bspFile *b, int index ) {
	if ( index < 0 || index >= b->numLumps ) return NULL;
	return b->data + b->lumpOffset[index];
}

static float bspFloat( const unsigned char *p ) {
	float f;
	memcpy( &f, p, sizeof( f ) );
	return f;
}

static int bspInt( const unsigned char *p ) {
	int i;
	memcpy( &i, p, sizeof( i ) );
	return i;
}

/* Solve the 3x3 plane system a x = d. Returns 0 when the planes are
 * parallel. */
static int planesPoint( const float n[3][3], const float d[3], float out[3] ) {
	double a[3][3], x[3], det, inv[3][3];
	for ( int i = 0; i < 3; i++ )
		for ( int j = 0; j < 3; j++ )
			a[i][j] = ( double )n[i][j];
	det = a[0][0] * ( a[1][1] * a[2][2] - a[1][2] * a[2][1] )
		- a[0][1] * ( a[1][0] * a[2][2] - a[1][2] * a[2][0] )
		+ a[0][2] * ( a[1][0] * a[2][1] - a[1][1] * a[2][0] );
	if ( fabs( det ) < 1e-9 ) return 0;
	inv[0][0] = ( a[1][1] * a[2][2] - a[1][2] * a[2][1] ) / det;
	inv[0][1] = ( a[0][2] * a[2][1] - a[0][1] * a[2][2] ) / det;
	inv[0][2] = ( a[0][1] * a[1][2] - a[0][2] * a[1][1] ) / det;
	inv[1][0] = ( a[1][2] * a[2][0] - a[1][0] * a[2][2] ) / det;
	inv[1][1] = ( a[0][0] * a[2][2] - a[0][2] * a[2][0] ) / det;
	inv[1][2] = ( a[0][2] * a[1][0] - a[0][0] * a[1][2] ) / det;
	inv[2][0] = ( a[1][0] * a[2][1] - a[1][1] * a[2][0] ) / det;
	inv[2][1] = ( a[0][1] * a[2][0] - a[0][0] * a[2][1] ) / det;
	inv[2][2] = ( a[0][0] * a[1][1] - a[0][1] * a[1][0] ) / det;
	for ( int i = 0; i < 3; i++ )
		x[i] = inv[i][0] * ( double )d[0] + inv[i][1] * ( double )d[1] + inv[i][2] * ( double )d[2];
	for ( int i = 0; i < 3; i++ ) out[i] = ( float )x[i];
	return 1;
}

typedef struct {
	int contents;
	char shader[64];
	float mins[3], maxs[3];
	int brush;
} entityVolume;

/* Every brush whose shader carries a liquid content. The bounds are the
 * convex brush's own vertices, from its side planes, not its header. */
static int findWater( const bspFile *b, entityVolume *out, int max ) {
	const unsigned char *shaders = bspLump( b, 1 );
	const unsigned char *planes = bspLump( b, 2 );
	const unsigned char *brushes = bspLump( b, 8 );
	const unsigned char *brushsides = bspLump( b, 9 );
	int nShaders = b->lumpLength[1] / 72;
	int nBrushes = b->lumpLength[8] / 12;
	int found = 0;
	if ( !shaders || !planes || !brushes || !brushsides ) return 0;
	for ( int bi = 0; bi < nBrushes && found < max; bi++ ) {
		const unsigned char *br = brushes + bi * 12;
		int firstSide = bspInt( br );
		int numSides = bspInt( br + 4 );
		int shaderNum = bspInt( br + 8 );
		int contents = 0;
		const char *shaderName = "";
		float smins[3] = { 1e30f, 1e30f, 1e30f }, smaxs[3] = { -1e30f, -1e30f, -1e30f };
		int have = 0;
		float pn[32][3], pd[32];
		if ( shaderNum < 0 || shaderNum >= nShaders ) continue;
		contents = bspInt( shaders + shaderNum * 72 + 68 );
		shaderName = ( const char * )( shaders + shaderNum * 72 );
		if ( !( contents & ( CONTENTS_WATER | CONTENTS_LAVA | CONTENTS_SLIME ) ) ) continue;
		if ( numSides > 32 ) numSides = 32;
		for ( int s = 0; s < numSides; s++ ) {
			const unsigned char *bs = brushsides + ( firstSide + s ) * 8;
			int planeNum = bspInt( bs );
			const unsigned char *pl = planes + planeNum * 16;
			for ( int k = 0; k < 3; k++ ) pn[s][k] = bspFloat( pl + k * 4 );
			pd[s] = bspFloat( pl + 12 );
		}
		for ( int i = 0; i < numSides; i++ )
			for ( int j = i + 1; j < numSides; j++ )
				for ( int k = j + 1; k < numSides; k++ ) {
					float n[3][3], d[3], p[3];
					int inside = 1;
					for ( int q = 0; q < 3; q++ ) {
						n[0][q] = pn[i][q];
						n[1][q] = pn[j][q];
						n[2][q] = pn[k][q];
					}
					d[0] = pd[i];
					d[1] = pd[j];
					d[2] = pd[k];
					if ( !planesPoint( n, d, p ) ) continue;
					for ( int q = 0; q < numSides; q++ )
						if ( pn[q][0] * p[0] + pn[q][1] * p[1] + pn[q][2] * p[2] - pd[q] > 0.05f ) {
							inside = 0;
							break;
						}
					if ( !inside ) continue;
					for ( int q = 0; q < 3; q++ ) {
						if ( p[q] < smins[q] ) smins[q] = p[q];
						if ( p[q] > smaxs[q] ) smaxs[q] = p[q];
					}
					have = 1;
				}
		if ( !have ) continue;
		out[found].contents = contents;
		snprintf( out[found].shader, sizeof( out[found].shader ), "%s", shaderName );
		for ( int q = 0; q < 3; q++ ) {
			out[found].mins[q] = smins[q];
			out[found].maxs[q] = smaxs[q];
		}
		out[found].brush = bi;
		found++;
	}
	return found;
}

static const char *moverAxis( const simMover *m ) {
	return m->axis == 1 ? "x" : m->axis == 2 ? "y" : "z";
}

static void printBox( const vec3_t mins, const vec3_t maxs ) {
	printf( "x %.0f..%.0f  y %.0f..%.0f  z %.0f..%.0f",
		( double )mins[0], ( double )maxs[0], ( double )mins[1], ( double )maxs[1],
		( double )mins[2], ( double )maxs[2] );
}

int entitiesMain( const simWorld *w, int argc, char **argv ) {
	int trace = 0, timeMs = 0;
	float a[3], tb[3];
	for ( int i = 3; i < argc; i++ ) {
		if ( !strcmp( argv[i], "--trace" ) && i + 6 < argc ) {
			trace = 1;
			for ( int q = 0; q < 3; q++ ) a[q] = ( float )atof( argv[++i] );
			for ( int q = 0; q < 3; q++ ) tb[q] = ( float )atof( argv[++i] );
		} else if ( !strcmp( argv[i], "--time" ) && i + 1 < argc ) {
			timeMs = atoi( argv[++i] );
		} else {
			fprintf( stderr, "entities: unknown option %s\n", argv[i] );
			return 1;
		}
	}
	if ( trace ) {
		static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
		trace_t tr;
		simTraceBoxAt( &tr, a, tb, mins, maxs, MASK_PLAYERSOLID, timeMs );
		printf( "trace at %d ms: fraction %.4f end %.1f %.1f %.1f normal %.2f %.2f %.2f startsolid %d contents %d\n",
			timeMs, ( double )tr.fraction, ( double )tr.endpos[0], ( double )tr.endpos[1],
			( double )tr.endpos[2], ( double )tr.plane.normal[0], ( double )tr.plane.normal[1],
			( double )tr.plane.normal[2], tr.startsolid, tr.contents );
		return 0;
	}
	printf( "entity table: %s (checksum %d)\n", w->name, w->checksum );
	printf( "spawn %.1f %.1f %.1f yaw %.1f\n", ( double )w->spawnOrigin[0],
		( double )w->spawnOrigin[1], ( double )w->spawnOrigin[2], ( double )w->spawnYaw );
	if ( w->hasStart ) {
		printf( "start trigger " );
		printBox( w->startMins, w->startMaxs );
		printf( "\n" );
	}
	if ( w->hasFinish ) {
		printf( "finish trigger " );
		printBox( w->finishMins, w->finishMaxs );
		printf( "\n" );
	}

	printf( "\nteleports: %d\n", w->nTeleports );
	printf( "idx  model  target  box  brushes  destination  yaw\n" );
	for ( int i = 0; i < w->nTeleports; i++ ) {
		const simTeleport *t = &w->teleports[i];
		printf( "%2d  %-6s %-8s ", i, t->model, t->target );
		printBox( t->mins, t->maxs );
		printf( "  %d   %.0f %.0f %.0f  %.0f\n", t->boxCount,
			( double )t->dest[0], ( double )t->dest[1], ( double )t->dest[2],
			( double )t->angles[1] );
		for ( int bi = 0; bi < t->boxCount; bi++ ) {
			printf( "      brush %d: ", bi );
			printBox( t->boxMins[bi], t->boxMaxs[bi] );
			printf( "\n" );
		}
	}

	printf( "\npushes: %d\n", w->nPushes );
	for ( int i = 0; i < w->nPushes; i++ ) {
		const simPush *p = &w->pushes[i];
		printf( "%2d  %-6s %-8s ", i, p->model, p->target );
		printBox( p->mins, p->maxs );
		printf( "  launch %.1f %.1f %.1f  brushes %d\n",
			( double )p->launch[0], ( double )p->launch[1], ( double )p->launch[2], p->boxCount );
	}

	printf( "\nhurts: %d\n", w->nHurts );
	for ( int i = 0; i < w->nHurts; i++ ) {
		const simHurt *h = &w->hurts[i];
		printf( "%2d  ", i );
		printBox( h->mins, h->maxs );
		printf( "  damage %d  brushes %d\n", h->damage, h->boxCount );
	}

	printf( "\nmovers: %d\n", w->nMovers );
	for ( int i = 0; i < w->nMovers; i++ ) {
		const simMover *m = &w->movers[i];
		vec3_t lo, hi;
		int q, axis = m->axis == 1 ? 0 : m->axis == 2 ? 1 : 2;
		for ( q = 0; q < 3; q++ ) {
			lo[q] = m->mins[q];
			hi[q] = m->maxs[q];
		}
		lo[axis] -= m->height;
		hi[axis] += m->height;
		printf( "%2d  %-6s axis %s  speed %.1f s  height %.1f  phase %.3f  brushes %d\n",
			i, m->model, moverAxis( m ), ( double )m->speed, ( double )m->height,
			( double )m->phase, m->boxCount );
		printf( "      base  " );
		printBox( m->mins, m->maxs );
		printf( "\n      sweep " );
		printBox( lo, hi );
		printf( "\n" );
		for ( int bi = 0; bi < m->boxCount; bi++ ) {
			printf( "      brush %d: ", bi );
			printBox( m->boxMins[bi], m->boxMaxs[bi] );
			printf( "\n" );
		}
	}

	printf( "\nwater and liquid volumes:\n" );
	{
		bspFile b;
		entityVolume vols[32];
		int wn = 0;
		if ( bspOpen( &b, w->name ) ) {
			wn = findWater( &b, vols, 32 );
			if ( !wn ) printf( "  none\n" );
			for ( int wi = 0; wi < wn; wi++ ) {
				const char *kind = ( vols[wi].contents & CONTENTS_LAVA ) ? "lava"
					: ( vols[wi].contents & CONTENTS_SLIME ) ? "slime" : "water";
				printf( "  %2d  %-5s  brush %d  %s  ", wi, kind, vols[wi].brush, vols[wi].shader );
				printBox( vols[wi].mins, vols[wi].maxs );
				printf( "\n" );
			}
			free( b.data );
		} else {
			printf( "  BSP not readable\n" );
		}
	}

	printf( "\nitems and weapons: %d\n", w->nItems );
	printf( "idx  classname  origin  count  spawnflags\n" );
	for ( int i = 0; i < w->nItems; i++ ) {
		const simItem *it = &w->items[i];
		printf( "%2d  %-24s %.1f %.1f %.1f  %d  %d\n", i, it->classname,
			( double )it->origin[0], ( double )it->origin[1], ( double )it->origin[2],
			it->count, it->spawnflags );
	}
	return 0;
}
