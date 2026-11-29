/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Wall faces for the platform graph.
 *
 * The platform cells already know which of their sides is a wall. This
 * pass turns those sides into faces a runner can aim at: one plane, one
 * normal, the span along the face and the height over which probes found
 * it solid. The probes are the same point traces the cell builder uses,
 * at the cell's standing height and then every 32 units up, so a wall
 * that only starts above the floor still gets a sample where a flight
 * would touch it.
 *
 * Faces are merged by exactly equal plane (normal to 1/256, offset to a
 * quarter unit) and by samples no more than 40 units apart along the
 * face. A doorway or a step between wall pieces splits them; a merged
 * face across a gap is harmless because a wall turn is accepted only
 * when the real pmove's contact lands on the plane and inside the span.
 *
 * Everything here is single-threaded and ordered by (cell, side, probe),
 * so the face ids and their order do not depend on the thread count. */
#include "platpriv.h"
#include "xalloc.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define FACE_PROBE_STEP 32.0f
#define FACE_PROBES 8
#define FACE_JOIN 40.0f
#define FACE_MIN_SPAN 64.0f
#define FACE_MIN_HEIGHT 32.0f
#define FACE_MAX_HEIGHT 4096.0f

static const int dirX[PLAT_DIRS] = { 1, 0, -1, 0 };
static const int dirY[PLAT_DIRS] = { 0, 1, 0, -1 };

typedef struct {
	int cell, dir;
	float z;
	float n[3], d, t;
	int nx, ny, nz, nd;
	float hit[3];
} faceStamp;

static float dot2( const float *a, const float *b ) {
	return a[0] * b[0] + a[1] * b[1];
}

static int cmpStamp( const void *pa, const void *pb ) {
	const faceStamp *a = pa, *b = pb;
	if ( a->nx != b->nx ) return a->nx - b->nx;
	if ( a->ny != b->ny ) return a->ny - b->ny;
	if ( a->nz != b->nz ) return a->nz - b->nz;
	if ( a->nd != b->nd ) return a->nd - b->nd;
	if ( a->t != b->t ) return a->t < b->t ? -1 : 1;
	if ( a->z != b->z ) return a->z < b->z ? -1 : 1;
	return a->cell - b->cell;
}

static int sameCellIn( const faceStamp *v, int from, int to, int cell ) {
	int i;
	for ( i = from; i < to; i++ )
		if ( v[i].cell == cell ) return 1;
	return 0;
}

static int samePlatIn( const platWorld *pw, const faceStamp *v, int from, int to, int cell ) {
	int k, plat = pw->cells[cell].plat;
	for ( k = from; k < to; k++ )
		if ( pw->cells[v[k].cell].plat == plat ) return 1;
	return 0;
}

void platExtractFaces( platWorld *pw ) {
	faceStamp *st = NULL;
	int nSt = 0, capSt = 0, i, d, k;
	static const vec3_t point = { 0, 0, 0 };
	float C = pw->prm.cell;
	for ( i = 0; i < pw->nCells; i++ ) {
		const platCell *c = &pw->cells[i];
		for ( d = 0; d < PLAT_DIRS; d++ ) {
			vec3_t a, b;
			if ( c->side[d] != PLAT_SIDE_WALL ) continue;
			for ( k = 0; k < FACE_PROBES; k++ ) {
				trace_t tr;
				faceStamp fs;
				float z = c->z + k * FACE_PROBE_STEP;
				float nlen;
				if ( k > 0 && k * FACE_PROBE_STEP > c->head + 16.0f ) break;
				VectorSet( a, c->x, c->y, z );
				/* a wall side can sit a box half-width past the neighbor
				 * column: trace far enough to reach its plane */
				VectorSet( b, c->x + dirX[d] * ( C + 40.0f ), c->y + dirY[d] * ( C + 40.0f ), z );
				simTraceBox( &tr, a, b, point, point, MASK_PLAYERSOLID );
				if ( tr.startsolid || tr.allsolid || tr.fraction >= 1.0f ) continue;
				if ( tr.contents & ( CONTENTS_LAVA | CONTENTS_SLIME | CONTENTS_WATER ) ) continue;
				nlen = hypotf( tr.plane.normal[0], tr.plane.normal[1] );
				if ( nlen < 0.9f || fabsf( tr.plane.normal[2] ) > 0.35f ) continue;
				memset( &fs, 0, sizeof( fs ) );
				fs.cell = i;
				fs.dir = ( unsigned char )d;
				fs.z = z;
				fs.n[0] = tr.plane.normal[0] / nlen;
				fs.n[1] = tr.plane.normal[1] / nlen;
				fs.n[2] = 0.0f;
				fs.d = fs.n[0] * tr.endpos[0] + fs.n[1] * tr.endpos[1];
				/* the tangent runs along the face, +90 degrees from the normal */
				fs.t = -fs.n[1] * tr.endpos[0] + fs.n[0] * tr.endpos[1];
				fs.nx = ( int )lroundf( fs.n[0] * 256.0f );
				fs.ny = ( int )lroundf( fs.n[1] * 256.0f );
				fs.nz = 0;
				fs.nd = ( int )lroundf( fs.d * 4.0f );
				VectorCopy( tr.endpos, fs.hit );
				if ( nSt == capSt ) {
					capSt = capSt ? capSt * 2 : 4096;
					st = xreallocarray( st, ( size_t )capSt, sizeof( faceStamp ) );
				}
				st[nSt++] = fs;
			}
		}
	}

	qsort( st, nSt, sizeof( faceStamp ), cmpStamp );

	/* group by plane, then split on a gap along the face */
	pw->nFaces = 0;
	pw->nFaceSamples = 0;
	{
		int faceCap = 0, sampleCap = 0, g = 0;
		free( pw->faces );
		free( pw->faceSamples );
		pw->faces = NULL;
		pw->faceSamples = NULL;
		while ( g < nSt ) {
			int e = g + 1, c0, c1;
			while ( e < nSt && st[e].nx == st[g].nx && st[e].ny == st[g].ny
				&& st[e].nz == st[g].nz && st[e].nd == st[g].nd ) e++;
			c0 = g;
			while ( c0 < e ) {
				float tmin, tmax, zmin, zmax;
				int c1e = c0 + 1, m, nCells = 0, nPlats = 0;
				platFace f;
				while ( c1e < e && st[c1e].t - st[c1e - 1].t <= FACE_JOIN ) c1e++;
				tmin = tmax = st[c0].t;
				zmin = zmax = st[c0].z;
				for ( m = c0; m < c1e; m++ ) {
					if ( st[m].t < tmin ) tmin = st[m].t;
					if ( st[m].t > tmax ) tmax = st[m].t;
					if ( st[m].z < zmin ) zmin = st[m].z;
					if ( st[m].z > zmax ) zmax = st[m].z;
				}
				/* count distinct cells and platforms in this cluster */
				for ( m = c0; m < c1e; m++ ) {
					if ( !sameCellIn( st, c0, m, st[m].cell ) ) nCells++;
					if ( !samePlatIn( pw, st, c0, m, st[m].cell ) ) nPlats++;
				}
				zmin -= 8.0f;
				zmax += 8.0f;
				if ( tmax - tmin + 16.0f >= FACE_MIN_SPAN
					&& zmax - zmin >= FACE_MIN_HEIGHT && zmax - zmin <= FACE_MAX_HEIGHT ) {
					memset( &f, 0, sizeof( f ) );
					f.n[0] = st[c0].n[0];
					f.n[1] = st[c0].n[1];
					f.n[2] = 0.0f;
					f.t[0] = -f.n[1];
					f.t[1] = f.n[0];
					f.t[2] = 0.0f;
					f.d = st[c0].d;
					f.p0[0] = f.n[0] * f.d + f.t[0] * ( tmin - 8.0f );
					f.p0[1] = f.n[1] * f.d + f.t[1] * ( tmin - 8.0f );
					f.p0[2] = zmin;
					f.span = tmax - tmin + 16.0f;
					f.zmin = zmin;
					f.zmax = zmax;
					f.sampleStart = pw->nFaceSamples;
					f.sampleCount = c1e - c0;
					f.cells = nCells;
					f.plats = nPlats;
					f.repCell = st[c0].cell;
					if ( pw->nFaces == faceCap ) {
						faceCap = faceCap ? faceCap * 2 : 256;
						pw->faces = xreallocarray( pw->faces, ( size_t )faceCap, sizeof( platFace ) );
					}
					pw->faces[pw->nFaces++] = f;
					if ( pw->nFaceSamples + f.sampleCount > sampleCap ) {
						while ( pw->nFaceSamples + f.sampleCount > sampleCap )
							sampleCap = sampleCap ? sampleCap * 2 : 4096;
						pw->faceSamples = xreallocarray( pw->faceSamples, ( size_t )sampleCap, sizeof( platFaceSample ) );
					}
					for ( m = c0; m < c1e; m++ ) {
						platFaceSample *s = &pw->faceSamples[pw->nFaceSamples++];
						s->cell = st[m].cell;
						s->dir = ( unsigned char )st[m].dir;
						s->z = st[m].z;
						VectorCopy( st[m].hit, s->hit );
					}
				}
				c0 = c1e;
			}
			g = e;
		}
	}
	free( st );

	/* per-site candidate faces: close enough to be worth aiming at */
	{
		int s, f, *counts;
		pw->siteFaceStart = xmallocarray( ( size_t )pw->nSites + 1, sizeof( int ) );
		counts = xcalloc( ( size_t )pw->nSites, sizeof( int ) );
		for ( s = 0; s < pw->nSites; s++ ) {
			const platCell *c = &pw->cells[pw->sites[s].cell];
			for ( f = 0; f < pw->nFaces; f++ ) {
				const platFace *F = &pw->faces[f];
				float h = F->n[0] * c->x + F->n[1] * c->y - F->d;
				float ts = ( c->x - F->p0[0] ) * F->t[0] + ( c->y - F->p0[1] ) * F->t[1];
				float qx, qy;
				if ( h < 16.0f || h > pw->prm.wallRange ) continue;
				if ( ts < -160.0f || ts > F->span + 160.0f ) continue;
				if ( ts < 0.0f ) ts = 0.0f;
				if ( ts > F->span ) ts = F->span;
				qx = F->p0[0] + F->t[0] * ts;
				qy = F->p0[1] + F->t[1] * ts;
				if ( hypotf( c->x - qx, c->y - qy ) > pw->prm.wallRange ) continue;
				if ( c->z > F->zmax + 128.0f || c->z < F->zmin - 256.0f ) continue;
				counts[s]++;
			}
		}
		{
			int total = 0;
			for ( s = 0; s < pw->nSites; s++ ) {
				pw->siteFaceStart[s] = total;
				total += counts[s];
			}
			pw->siteFaceStart[pw->nSites] = total;
			pw->siteFaces = xmallocarray( total ? ( size_t )total : 1, sizeof( int ) );
			for ( s = 0; s < pw->nSites; s++ ) {
				int at = pw->siteFaceStart[s];
				const platCell *c = &pw->cells[pw->sites[s].cell];
				for ( f = 0; f < pw->nFaces; f++ ) {
					const platFace *F = &pw->faces[f];
					float h = F->n[0] * c->x + F->n[1] * c->y - F->d;
					float ts = ( c->x - F->p0[0] ) * F->t[0] + ( c->y - F->p0[1] ) * F->t[1];
					float qx, qy;
					if ( h < 16.0f || h > pw->prm.wallRange ) continue;
					if ( ts < -160.0f || ts > F->span + 160.0f ) continue;
					if ( ts < 0.0f ) ts = 0.0f;
					if ( ts > F->span ) ts = F->span;
					qx = F->p0[0] + F->t[0] * ts;
					qy = F->p0[1] + F->t[1] * ts;
					if ( hypotf( c->x - qx, c->y - qy ) > pw->prm.wallRange ) continue;
					if ( c->z > F->zmax + 128.0f || c->z < F->zmin - 256.0f ) continue;
					pw->siteFaces[at++] = f;
				}
			}
		}
		free( counts );
	}
}

int platFaceCount( const platWorld *pw ) { return pw->nFaces; }
const platFace *platFaceAt( const platWorld *pw, int i ) { return &pw->faces[i]; }
const platFaceSample *platFaceSampleAt( const platWorld *pw, int i ) { return &pw->faceSamples[i]; }
