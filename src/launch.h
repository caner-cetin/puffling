/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The launch check: the slowest speed at which a runner leaving a floor
 * lands on a target floor, flown with the linked pmove. See launch.c. */
#ifndef PUFFLING_LAUNCH_H
#define PUFFLING_LAUNCH_H

#include "sim.h"

typedef struct {
	float yaw;       /* approach and view yaw */
	int jumpTick;    /* -1 rides the slope */
	int air;         /* 0 none, 1 forward, 2 back, 3 forward+left, 4 forward+right */
} launchPolicy;

/* The slowest speed from vmin to vmax in vstep that lands, or -1. The
 * winning policy and its landing move go to bestOut and landedOut. */
float launchSlowest( const simWorld *w, const float *from, float yaw, const float *to,
	float radius, float vmin, float vmax, float vstep, float spread, float yawStep,
	int jumpTicks, int verbose, launchPolicy *bestOut, int *landedOut );

int launchMain( const simWorld *w, int argc, char **argv );

#endif
