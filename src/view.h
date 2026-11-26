/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef PUFFLING_VIEW_H
#define PUFFLING_VIEW_H

#include "sim.h"

typedef struct {
	float z, nz;          /* floor height and its plane's normal z */
	int slick, hazard;    /* SURF_SLICK; lava or slime */
} viewFloor;

/* every floor in a column, top down, under playable air only */
int viewColumnFloors( float x, float y, float zTop, float zBottom, viewFloor *out, int max );

typedef struct {
	const char *top, *side;   /* output PNG paths; either may be NULL */
	const char *ruler, *csv;  /* optional overlays */
	float scale, grid, slabStep;
	float zmin, zmax;
	int sideAxis;             /* 0 cut along x, 1 along y */
	int hasSlab;
	float slab[2];             /* side view: the cut's extent across the axis */
	int hasBox;
	float box[4];             /* x0 y0 x1 y1 */
} viewOptions;

int viewRender( const simWorld *w, const viewOptions *o );

/* an RGB image, row 0 at the top, written as PNG; x0/y0/scale are only
 * reported, so the reader can map pixels back to world coordinates */
int viewWritePng( const char *path, int w, int h, const unsigned char *rgb, float x0, float y0, float scale );

#endif
