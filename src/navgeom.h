/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The collision model as a triangle soup (navgeom.c), for voxelizing. */
#ifndef PUFFLING_NAVGEOM_H
#define PUFFLING_NAVGEOM_H

#ifdef __cplusplus
extern "C" {
#endif

#define NAV_TRI_HAZARD 1   /* lava or slime: never a floor */
#define NAV_TRI_SLICK  2

typedef struct {
	float *verts;          /* 9 floats per triangle, Quake axes (z up) */
	float *nz;             /* the face's normal z: walkable at >= 0.7 */
	unsigned char *flags;  /* NAV_TRI_* per triangle */
	int nTris, capTris;
} navSoup;

[[nodiscard]] int navSoupBuild( navSoup *s, const char *bspPath );
void navSoupFree( navSoup *s );

#ifdef __cplusplus
}
#endif

#endif
