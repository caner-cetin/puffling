/* SPDX-License-Identifier: GPL-2.0-or-later */
/* A ruler from a plan's own trajectory: the replacement for a demo line.
 *
 * The bull-highway 18640 plan came from this: a ruler sampled from a plan
 * that was fast in its second half made the hop controller chase that
 * line, and the lattice from a cut on it beat the record's own line by
 * 152 ms. A demo is a line someone else flew; a plan's line is one the
 * tools found, and each better plan gives the next search a better line. */
#include "planruler.h"
#include "verify.h"
#include <stdio.h>
#include <string.h>

int rulerFromPlan( const simWorld *w, const char *planPath, const char *outPath,
	int sampleMs, int withSpawn ) {
	plan pl = planParse( planPath );
	simPlayer p;
	FILE *f;
	int i, t, every, points = 0, warp = 0;
	vec3_t prev;

	every = sampleMs / simStepMs;
	if ( every < 1 ) every = 1;
	simPlanInitPlayer( w, &pl, &p );
	/* roll first: a plan that does not finish has no line to the finish */
	{
		simPlayer q = p;
		for ( i = 0; i < pl.count && !q.finished && !q.dead; i++ )
			for ( t = 0; t < pl.rows[i].ticks && !q.finished && !q.dead; t++ ) {
				simCmd cmd;
				planRowCmd( &pl.rows[i], t, &cmd );
				simStep( w, &q, &cmd );
			}
		if ( !q.started || !q.finished ) {
			fprintf( stderr, "ruler: %s does not finish in the simulator (started %d dead %d)\n",
				planPath, q.started, q.dead );
			planFree( &pl );
			return -1;
		}
		f = fopen( outPath, "w" );
		if ( !f ) {
			fprintf( stderr, "ruler: cannot write %s\n", outPath );
			planFree( &pl );
			return -1;
		}
		fprintf( f, "# trajectory ruler from %s (%d ms), %d ms samples from the start line%s\n",
			planPath, simRunTimeMs( &q ), every * simStepMs, withSpawn ? ", spawn first" : "" );
		fprintf( f, "# columns: x y z clear\n" );
	}
	if ( withSpawn ) {
		/* a lattice from the spawn needs the line to begin before the
		 * start trigger, or the prestart never crosses it */
		fprintf( f, "%.1f %.1f %.1f 300.0\n",
			(double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]) );
		points++;
	}
	VectorCopy( p.ps.origin, prev );
	for ( i = 0; i < pl.count && !p.finished && !p.dead; i++ ) {
		for ( t = 0; t < pl.rows[i].ticks && !p.finished && !p.dead; t++ ) {
			simCmd cmd;
			int wasStarted = p.started ? 1 : 0;
			planRowCmd( &pl.rows[i], t, &cmd );
			VectorCopy( p.ps.origin, prev );
			simStep( w, &p, &cmd );
			if ( !p.started ) continue;
			if ( p.lastTeleport >= 0 ) {
				/* the last point before the pad, then the destination as
				 * a warp so the arc does not draw a chord through walls */
				if ( wasStarted )
					fprintf( f, "%.1f %.1f %.1f 300.0\n", (double)(prev[0]), (double)(prev[1]), (double)(prev[2]) );
				warp = 1;
			}
			if ( warp || !wasStarted || p.finished || ( p.steps - p.startStep ) % every == 0 ) {
				if ( warp ) fprintf( f, "# warp\n" );
				fprintf( f, "%.1f %.1f %.1f 300.0\n",
					(double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]) );
				points++;
				warp = 0;
			}
		}
	}
	fclose( f );
	printf( "ruler: %d points from %s, run %d ms, wrote %s\n", points, planPath, simRunTimeMs( &p ), outPath );
	planFree( &pl );
	return 0;
}
