/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The collision model as a triangle soup, for voxelizing with Recast.
 *
 * Brushes come from the loaded clip map: each side's plane, as a huge
 * base winding chopped by every other side of the same brush, is that
 * face's polygon. Patches are not in the clip map in polygon form (it
 * keeps them as facets with border planes), so they are re-read from the
 * BSP's draw surfaces and tessellated from their quadratic control grids.
 * Only geometry the player collides with counts: MASK_PLAYERSOLID
 * contents, with lava and slime kept as hazards. */
#include "sim.h"
#include "navgeom.h"
#include "cm_local.h"
#include "qfiles.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static void pushTri( navSoup *s, const float *a, const float *b, const float *c, unsigned char flags, float nz ) {
	if ( s->nTris == s->capTris ) {
		s->capTris = s->capTris ? s->capTris * 2 : 65536;
		s->verts = realloc( s->verts, (unsigned long)(s->capTris * 9) * sizeof( float ) );
		s->nz = realloc( s->nz, (unsigned long)(s->capTris) * sizeof( float ) );
		s->flags = realloc( s->flags, (unsigned long)(s->capTris) );
	}
	s->nz[s->nTris] = nz;
	memcpy( s->verts + s->nTris * 9, a, 3 * sizeof( float ) );
	memcpy( s->verts + s->nTris * 9 + 3, b, 3 * sizeof( float ) );
	memcpy( s->verts + s->nTris * 9 + 6, c, 3 * sizeof( float ) );
	s->flags[s->nTris] = flags;
	s->nTris++;
}

static void addBrushes( navSoup *s ) {
	int b, i, j;
	/* brushes of inline models (triggers, doors) are not in the world's
	 * traces, and trigger brushes can carry solid contents (cpm_1's start
	 * trigger does): the sim's CM_BoxTrace on model 0 never sees them */
	char *inSubmodel = calloc( cm.numBrushes ? (unsigned long)(cm.numBrushes) : 1, 1 );
	for ( i = 1; i < cm.numSubModels; i++ )
		for ( j = 0; j < cm.cmodels[i].leaf.numLeafBrushes; j++ )
			inSubmodel[cm.leafbrushes[cm.cmodels[i].leaf.firstLeafBrush + j]] = 1;
	for ( b = 0; b < cm.numBrushes; b++ ) {
		const cbrush_t *br = &cm.brushes[b];
		unsigned char flags = 0;
		if ( inSubmodel[b] ) continue;
		if ( br->contents & ( CONTENTS_LAVA | CONTENTS_SLIME ) ) flags |= NAV_TRI_HAZARD;
		else if ( !( br->contents & MASK_PLAYERSOLID ) ) continue;
		for ( i = 0; i < br->numsides; i++ ) {
			const cplane_t *pl = br->sides[i].plane;
			vec3_t planeNormal;
			VectorCopy( pl->normal, planeNormal );
			winding_t *w = BaseWindingForPlane( planeNormal, pl->dist );
			for ( j = 0; j < br->numsides && w; j++ ) {
				const cplane_t *cut = br->sides[j].plane;
				vec3_t back;
				if ( i == j ) continue;
				/* keep the part of this face behind every other plane */
				VectorNegate( cut->normal, back );
				ChopWindingInPlace( &w, back, -cut->dist, 0.1f );
			}
			if ( !w ) continue;
			{
				unsigned char f = flags;
				if ( br->sides[i].surfaceFlags & SURF_SLICK ) f |= NAV_TRI_SLICK;
				for ( j = 2; j < w->numpoints; j++ )
					pushTri( s, w->p[0], w->p[j - 1], w->p[j], f, pl->normal[2] );
			}
			FreeWinding( w );
		}
	}
	free( inSubmodel );
}

static void triNormal( navSoup *s, const float *a, const float *b, const float *c, unsigned char flags ) {
	vec3_t e0, e1, n;
	VectorSubtract( b, a, e0 );
	VectorSubtract( c, a, e1 );
	CrossProduct( e0, e1, n );
	if ( VectorNormalize( n ) < 1e-6f ) return;
	pushTri( s, a, b, c, flags, fabsf( n[2] ) );
}

static void bezier( const float *p0, const float *p1, const float *p2, float t, float *out ) {
	float a = ( 1 - t ) * ( 1 - t ), b = 2 * t * ( 1 - t ), c = t * t;
	int k;
	for ( k = 0; k < 3; k++ ) out[k] = a * p0[k] + b * p1[k] + c * p2[k];
}

static int addPatches( navSoup *s, const char *bspPath ) {
	FILE *f = fopen( bspPath, "rb" );
	long size;
	unsigned char *d;
	const dheader_t *h;
	const dsurface_t *surfs;
	const drawVert_t *verts;
	const dshader_t *shaders;
	int nSurfs, nShaders, i, added = 0;
	if ( !f ) return -1;
	fseek( f, 0, SEEK_END );
	size = ftell( f );
	fseek( f, 0, SEEK_SET );
	d = malloc( (unsigned long)(size) );
	if ( fread( d, 1, (unsigned long)(size), f ) != ( size_t )size ) { fclose( f ); free( d ); return -1; }
	fclose( f );
	h = ( const dheader_t * )( void * )d;
	surfs = ( const dsurface_t * )( void * )( d + LittleLong( h->lumps[LUMP_SURFACES].fileofs ) );
	nSurfs = LittleLong(int)(( (unsigned long)(h->lumps[LUMP_SURFACES].filelen) ) / sizeof( dsurface_t ));
	verts = ( const drawVert_t * )( void * )( d + LittleLong( h->lumps[LUMP_DRAWVERTS].fileofs ) );
	shaders = ( const dshader_t * )( void * )( d + LittleLong( h->lumps[LUMP_SHADERS].fileofs ) );
	nShaders = LittleLong(int)(( (unsigned long)(h->lumps[LUMP_SHADERS].filelen) ) / sizeof( dshader_t ));
	for ( i = 0; i < nSurfs; i++ ) {
		const dsurface_t *sf = &surfs[i];
		int w = sf->patchWidth, ht = sf->patchHeight, px, py, u, v;
		unsigned char flags = 0;
		int contents;
		if ( sf->surfaceType != MST_PATCH || sf->shaderNum < 0 || sf->shaderNum >= nShaders ) continue;
		contents = shaders[sf->shaderNum].contentFlags;
		if ( contents & ( CONTENTS_LAVA | CONTENTS_SLIME ) ) flags |= NAV_TRI_HAZARD;
		else if ( !( contents & MASK_PLAYERSOLID ) ) continue;
		if ( shaders[sf->shaderNum].surfaceFlags & SURF_SLICK ) flags |= NAV_TRI_SLICK;
		if ( w < 3 || ht < 3 ) continue;
		/* each 3x3 block of control points is one biquadratic piece */
		for ( py = 0; py + 2 < ht; py += 2 ) {
			for ( px = 0; px + 2 < w; px += 2 ) {
				enum { N = 8 };
				float grid[N + 1][N + 1][3];
				for ( v = 0; v <= N; v++ ) {
					float rows[3][3];
					int r;
					for ( r = 0; r < 3; r++ ) {
						const drawVert_t *row = verts + sf->firstVert + ( py + r ) * w + px;
						bezier( row[0].xyz, row[1].xyz, row[2].xyz, ( float )v / ( float )N, rows[r] );
					}
					for ( u = 0; u <= N; u++ ) bezier( rows[0], rows[1], rows[2], ( float )u / ( float )N, grid[v][u] );
				}
				/* a patch is a surface, not a closed brush: whichever side
				 * faces up is the one a runner can stand on */
				for ( v = 0; v < N; v++ )
					for ( u = 0; u < N; u++ ) {
						triNormal( s, grid[v][u], grid[v][u + 1], grid[v + 1][u + 1], flags );
						triNormal( s, grid[v][u], grid[v + 1][u + 1], grid[v + 1][u], flags );
						added++;
					}
			}
		}
	}
	free( d );
	return added;
}

[[nodiscard]] int navSoupBuild( navSoup *s, const char *bspPath ) {
	int patches;
	memset( s, 0, sizeof( *s ) );
	addBrushes( s );
	patches = addPatches( s, bspPath );
	if ( patches < 0 ) {
		fprintf( stderr, "nav: cannot read %s for patches\n", bspPath );
		return -1;
	}
	printf( "nav: %d triangles (%d patch quads)\n", s->nTris, patches );
	return 0;
}

void navSoupFree( navSoup *s ) {
	free( s->verts );
	free( s->nz );
	free( s->flags );
	memset( s, 0, sizeof( *s ) );
}
