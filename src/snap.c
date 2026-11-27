/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The velocity snap pmove ends with, in its own file so the unit tests can
 * link it without the engine shim. */
#include <math.h>

void trap_SnapVector( float *v );
extern _Thread_local int simSnapFragile;
extern float simSnapMargin;

/* The engine's game syscall G_SNAPVECTOR calls Sys_SnapVector. The oDFe
 * client built with clang on arm64 (common.c, "idx64, non-x86") uses
 * rint() on each component: round to nearest, ties to even, exact on the
 * float promoted to double. rintf matches it bit for bit. The model used
 * to round ties away from zero; at an exact -2246.5 the engine kept -2246
 * and the sim took -2247 (kragle 48,448 ms, row 4540). */
_Thread_local int simSnapFragile;
float simSnapMargin = 0.02f;   /* on by default: a plan that steps on a .5 tie is a coin flip in the engine */

void trap_SnapVector( float *v ) {
	/* a component this close to a .5 tie was a coin flip under the old
	 * rounding; searches still use the flag to stay off ties */
	int i;
	for ( i = 0; i < 3; i++ ) {
		float f = fabsf( v[i] - truncf( v[i] ) );
		if ( fabsf( f - 0.5f ) < simSnapMargin ) simSnapFragile = 1;
	}
	v[0] = rintf( v[0] );
	v[1] = rintf( v[1] );
	v[2] = rintf( v[2] );
}
