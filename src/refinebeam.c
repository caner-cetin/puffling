/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Beam-refinement pass: re-search plan segments with the course beam,
 * re-stitch the suffix from the new exit state, and keep only whole-run
 * improvements. The stitcher follows the world-record line from any live
 * state, which is what makes splicing possible at all: an open-loop suffix
 * written for the old segment exit would otherwise diverge. */
#include "search.h"
#include "refine.h"
#include "stitch.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* roll the plan from the spawn, returning the live state at tick to */
static simPlayer stateAt( const simWorld *w, const plan *pl, int to ) {
	simPlayer p;
	int t;
	simInitPlayer( w, &p );
	for ( t = 0; t < to && t < pl->count; t++ ) {
		const planRow *r = &pl->rows[t];
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		cmd.forward = ( int )r->f0;
		cmd.right = ( int )r->r0;
		cmd.up = ( int )r->u0;
		cmd.yaw = r->yaw0;
		cmd.pitch = 0;
		simStep( w, &p, &cmd );
		if ( p.finished ) break;
	}
	return p;
}

static int runMs( const simWorld *w, const plan *pl ) {
	simPlayer p;
	int t;
	simInitPlayer( w, &p );
	for ( t = 0; t < pl->count; t++ ) {
		const planRow *r = &pl->rows[t];
		simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
		cmd.forward = ( int )r->f0;
		cmd.right = ( int )r->r0;
		cmd.up = ( int )r->u0;
		cmd.yaw = r->yaw0;
		cmd.pitch = 0;
		simStep( w, &p, &cmd );
		if ( p.finished ) return simRunTimeMs( &p );
		if ( p.dead ) break;
	}
	return -1;
}

int refineBeamSegments( const simWorld *w, plan *pl, const refineCfg *cfg ) {
	int s, before, after, pass;
	float ( *gates )[2];
	int gatesCap = 32;
	planRow *backup = malloc( (unsigned long)(cfg->segTicks) * sizeof( planRow ) );
	planRow *fullBackup = malloc( (unsigned long)(pl->count) * sizeof( planRow ) );
	const char *refPath = "build/data/stone-halls-refs.txt";

	gates = malloc( (unsigned long)(gatesCap) * sizeof( *gates ) );
	before = runMs( w, pl );
	printf( "beam-refine: base run %d ms\n", before );

	for ( pass = 0; pass < 2; pass++ ) {
		memcpy( fullBackup, pl->rows, ( size_t )pl->count * sizeof( planRow ) );
		for ( s = 0; s < pl->count; s += cfg->segTicks - cfg->segTicks / 4 ) {
			int len = cfg->segTicks, gateCount = 0, g, t;
			simPlayer entry = stateAt( w, pl, s );
			beamCfg bc;
			plan sub, suffix;
			int cand, sLen;

			if ( s + len > pl->count ) len = pl->count - s;
			if ( len < cfg->segTicks / 2 ) break;
			if ( entry.finished || entry.dead ) break;

			/* gates: the plan's own line through this segment, with the
			 * last gate past the splice point so the beam must rejoin */
			for ( g = 0; g <= 12; g++ ) {
				simPlayer p = entry;
				int upto = s + ( len * g ) / 12;
				if ( g == 12 ) upto = s + len + cfg->segTicks / 8;
				for ( t = s; t < upto && t < pl->count; t++ ) {
					const planRow *r = &pl->rows[t];
					simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
					cmd.forward = ( int )r->f0;
					cmd.right = ( int )r->r0;
					cmd.up = ( int )r->u0;
					cmd.yaw = r->yaw0;
					cmd.pitch = 0;
					simStep( w, &p, &cmd );
				}
				if ( gateCount == gatesCap ) {
					gatesCap *= 2;
					gates = realloc( gates, (unsigned long)(gatesCap) * sizeof( *gates ) );
				}
				gates[gateCount][0] = p.ps.origin[0];
				gates[gateCount++][1] = p.ps.origin[1];
			}

			memset( &bc, 0, sizeof( bc ) );
			bc.beamWidth = 64;
			bc.totalTicks = len;
			bc.gates = gates;
			bc.gateCount = gateCount;
			bc.entryState = &entry;
			bc.spawnAtWorldStart = qfalse;
			VectorSet( bc.dir, 0, 1, 0 );
			memset( &sub, 0, sizeof( sub ) );
			searchCourse( w, &bc, &sub );
			if ( sub.count < len ) {
				planFree( &sub );
				continue;   /* the beam never filled the segment */
			}

			/* re-stitch everything after the segment from the beam's exit */
			{
				simPlayer exitState = entry;
				for ( t = 0; t < len; t++ ) {
					const planRow *r = &sub.rows[t];
					simCmd cmd; memset( &cmd, 0, sizeof( cmd ) );
					cmd.forward = ( int )r->f0;
					cmd.right = ( int )r->r0;
					cmd.up = ( int )r->u0;
					cmd.yaw = r->yaw0;
					cmd.pitch = 0;
					simStep( w, &exitState, &cmd );
				}
				if ( exitState.dead ) {
					planFree( &sub );
					continue;
				}
				memset( &suffix, 0, sizeof( suffix ) );
				stitchFrom( w, refPath, &exitState, &suffix );
			}

			/* candidate = prefix + beam segment + restitched suffix */
			sLen = pl->count;
			memcpy( backup, &pl->rows[s], ( size_t )( sLen - s ) * sizeof( planRow ) );
			memcpy( &pl->rows[s], sub.rows, ( size_t )len * sizeof( planRow ) );
			{
				int tail = suffix.count;
				if ( s + len + tail > pl->cap ) {
					int newCap = s + len + tail + 256;
					pl->rows = realloc( pl->rows, (unsigned long)(newCap) * sizeof( planRow ) );
					pl->cap = newCap;
				}
				memcpy( &pl->rows[s + len], suffix.rows, ( size_t )tail * sizeof( planRow ) );
				pl->count = s + len + tail;
				cand = runMs( w, pl );
			}
			if ( cand >= 0 && cand < before ) {
				before = cand;
				printf( "  pass %d segment %d-%d: run %d ms (tail %d rows)\n", pass, s, s + len, cand, suffix.count );
			} else {
				if ( getenv( "PUFFLING_VERBOSE" ) )
					printf( "  [rejected %d-%d: cand %d vs %d, tail %d]\n", s, s + len, cand, before, suffix.count );
				memcpy( &pl->rows[s], backup, ( size_t )( sLen - s ) * sizeof( planRow ) );
				pl->count = sLen;
			}
			planFree( &sub );
			planFree( &suffix );
		}
		( void ) fullBackup;
	}

	after = runMs( w, pl );
	printf( "beam-refine: run %d ms\n", after );
	free( gates );
	free( backup );
	free( fullBackup );
	return after;
}
