/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Tracy zones, compiled in only by the profile build (-DPUFFLING_TRACY=ON,
 * `just tas-profile`). The default build expands every macro to nothing,
 * so plans and timings are unchanged.
 *
 * PROF_ZONE marks the coarse units of work: a hop roll, a lattice
 * expansion, an optim roll, a merge replay. PROF_HOT marks the per-move
 * code (simStep), millions of calls a second; it is on only with
 * -DPUFFLING_TRACY_HOT=ON, because its own cost and the trace size grow
 * with every move. */
#ifndef PUFFLING_PROF_H
#define PUFFLING_PROF_H

#ifdef PUFFLING_TRACY
#include <tracy/TracyC.h>
#define PROF_ZONE( ctx, name ) TracyCZoneN( ctx, name, 1 )
#define PROF_END( ctx ) TracyCZoneEnd( ctx )
#define PROF_PLOT( name, value ) TracyCPlot( name, ( double )( value ) )
#define PROF_THREAD( name ) TracyCSetThreadName( name )
#define PROF_MESSAGE( text ) TracyCMessageL( text )
#else
#define PROF_ZONE( ctx, name ) ( ( void )0 )
#define PROF_END( ctx ) ( ( void )0 )
#define PROF_PLOT( name, value ) ( ( void )0 )
#define PROF_THREAD( name ) ( ( void )0 )
#define PROF_MESSAGE( text ) ( ( void )0 )
#endif

#if defined( PUFFLING_TRACY ) && defined( PUFFLING_TRACY_HOT )
#define PROF_HOT( ctx, name ) TracyCZoneN( ctx, name, 1 )
#define PROF_HOT_END( ctx ) TracyCZoneEnd( ctx )
#else
#define PROF_HOT( ctx, name ) ( ( void )0 )
#define PROF_HOT_END( ctx ) ( ( void )0 )
#endif

#endif
