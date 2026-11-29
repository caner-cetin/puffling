/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "verify.h"
#include "stitch.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

float simCompareTolerance = 0.01f;
int simCompareSkipFirstRow = 0;
int simCompareStartMove = 0;

void simPlanInitPlayer( const simWorld *w, const plan *pl, simPlayer *p ) {
	if ( !pl->hasSpawnOverride ) {
		simInitPlayer( w, p );
		return;
	}
	/* no settle: a plan that carries a mid-run state (an airborne demo
	 * row, a beam frontier) must start exactly there. The engine's
	 * placeplayer does the same on its side. */
	simPlacePlayer( w, p, pl->spawnOrigin, pl->spawnYaw );
	VectorCopy( pl->spawnVelocity, p->ps.velocity );
	if ( pl->spawnHaste ) p->hasHaste = qtrue;
	p->ps.stats[SIM_STAT_JUMPTIME] = pl->spawnJumpTime;
	p->ps.pm_flags = pl->spawnFlags;
	p->ps.pm_time = pl->spawnPmTime;
	p->ps.groundEntityNum = pl->spawnGround ? 0 : ENTITYNUM_NONE;
	p->started = pl->spawnStarted ? qtrue : qfalse;
	p->startStep = pl->spawnStartStep;
	p->steps = pl->spawnSteps;
	p->ps.commandTime = pl->spawnSteps * simStepMs;
}

static void capture( simState6 *s, const simPlayer *p ) {
	s->x = p->ps.origin[0];
	s->y = p->ps.origin[1];
	s->z = p->ps.origin[2];
	s->vx = p->ps.velocity[0];
	s->vy = p->ps.velocity[1];
	s->vz = p->ps.velocity[2];
}

static const refPoint *csvRefs;
static const float *csvArc;
static int csvRefCount;

void simCsvRuler( const void *refs, const float *arc, int count ) {
	csvRefs = refs;
	csvArc = arc;
	csvRefCount = count;
}

void simRunPlan( const simWorld *w, const plan *pl, simPlayer *p,
	simState6 **outStates, int *outCount, FILE *csv, int maxMs ) {
	simState6 *states;
	int count = 0, cap = 4096, i, t, seg = 0;
	states = malloc( (unsigned long)(cap) * sizeof( *states ) );
	capture( &states[count++], p );
	if ( csv )
		/* run is ms from the start line (empty before it), arc and cross
		 * the position along --ruler: the columns the SQL queries join on */
		fprintf( csv, "time,row,x,y,z,vx,vy,vz,forward,right,jump,yaw,health,ammo,weaponTime,"
			"run,started,finished,speed,grounded,arc,cross\n" );
	for ( i = 0; i < pl->count; i++ ) {
		const planRow *r = &pl->rows[i];
		for ( t = 0; t < r->ticks; t++ ) {
			simCmd cmd;
			if ( maxMs && p->steps * simStepMs >= maxMs ) goto done;
			planRowCmd( r, t, &cmd );
			simStep( w, p, &cmd );
			if ( count == cap ) {
				cap *= 2;
				states = realloc( states, (unsigned long)(cap) * sizeof( *states ) );
			}
			capture( &states[count], p );
			if ( csv )
				fprintf( csv, "%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%.3f,%d,%d,%d",
					count * simStepMs, i, (double)(states[count].x), (double)(states[count].y), (double)(states[count].z),
					(double)(states[count].vx), (double)(states[count].vy), (double)(states[count].vz),
					cmd.forward, cmd.right, cmd.up, (double)(cmd.yaw), p->ps.stats[STAT_HEALTH],
					p->ps.ammo[WP_ROCKET_LAUNCHER], p->ps.weaponTime );
			if ( csv ) {
				float spd = sqrtf( p->ps.velocity[0] * p->ps.velocity[0] + p->ps.velocity[1] * p->ps.velocity[1] );
				if ( p->started ) fprintf( csv, ",%d", ( p->steps - p->startStep ) * simStepMs );
				else fprintf( csv, "," );
				fprintf( csv, ",%d,%d,%.2f,%d", p->started ? 1 : 0, p->finished ? 1 : 0, (double)(spd),
					simGrounded( &p->ps ) ? 1 : 0 );
				if ( csvRefs ) {
					float cross = 0.0f;
					float a = stitchProjectLine( csvRefs, csvArc, csvRefCount, &seg, p->ps.origin, &cross );
					fprintf( csv, ",%.1f,%.1f\n", (double)(a), (double)(cross) );
				} else {
					fprintf( csv, ",,\n" );
				}
			}
			count++;
		}
		if ( p->dead ) break;
	}
done:
	if ( outStates ) *outStates = states; else free( states );
	if ( outCount ) *outCount = count;
}

static int rowMatch( const simState6 *a, const simState6 *b ) {
	return fabsf( a->x - b->x ) <= simCompareTolerance && fabsf( a->y - b->y ) <= simCompareTolerance
		&& fabsf( a->z - b->z ) <= simCompareTolerance
		&& fabsf( a->vx - b->vx ) <= simCompareTolerance && fabsf( a->vy - b->vy ) <= simCompareTolerance
		&& fabsf( a->vz - b->vz ) <= simCompareTolerance;
}

int simCompareEngine( const simWorld *w, const plan *pl, const char *csvPath,
	simCompareResult *out ) {
	FILE *f = fopen( csvPath, "r" );
	simState6 *simStates;
	simPlayer p;
	int simCount, m = 0, rows = 0, matched = 0, skipped = 0, dups = 0, mismatches = 0, firstBad = 0, tail = 0;
	char line[512];

	memset( out, 0, sizeof( *out ) );
	if ( !f ) {
		fprintf( stderr, "puffling: cannot open engine csv %s\n", csvPath );
		return 0;
	}
	simPlanInitPlayer( w, pl, &p );
	simRunPlan( w, pl, &p, &simStates, &simCount, NULL, 0 );
	if ( simCompareStartMove > 0 && simCompareStartMove < simCount ) m = simCompareStartMove;

	while ( fgets( line, sizeof( line ), f ) ) {
		simState6 r;
		int time, row, fwd, right, up;
		float yaw;
		rows++;
		if ( !strncmp( line, "time,", 5 ) ) continue;
		if ( sscanf( line, "%d,%d,%f,%f,%f,%f,%f,%f,%d,%d,%d,%f",
			&time, &row, &r.x, &r.y, &r.z, &r.vx, &r.vy, &r.vz, &fwd, &right, &up, &yaw ) != 12 ) {
			printf( "row %d: unparsable line\n", rows );
			mismatches++;
			continue;
		}
		if ( simCompareSkipFirstRow && row == 0 ) continue;
		/* once the engine has consumed the whole plan, remaining rows are
		 * the engine's own zero-input moves during the quit delay */
		if ( m >= simCount - 1 ) {
			tail++;
			continue;
		}
		if ( m < simCount && rowMatch( &simStates[m], &r ) ) {
			matched++;
			if ( rows > 1 ) dups++;
			continue;
		}
		if ( m + 1 < simCount && rowMatch( &simStates[m + 1], &r ) ) {
			m++;
			matched++;
			skipped++;
			continue;
		}
		if ( m + 2 < simCount && rowMatch( &simStates[m + 2], &r ) ) {
			m += 2;
			matched++;
			skipped += 2;
			continue;
		}
		/* The engine's CSV is a snapshot trace, not one row per move: a
		 * state that repeats can hide several moves, and the next changed
		 * snapshot then appears many sim indices ahead. Search the same
		 * window used for resync before calling it a divergence, so a
		 * snapshot gap is counted as skipped moves, not as a physics
		 * mismatch. Only a row with no matching sim state is divergent. */
		{
			int k, found = -1;
			for ( k = 1; k <= 24 && m + k < simCount; k++ ) {
				if ( rowMatch( &simStates[m + k], &r ) ) { found = k; break; }
			}
			if ( found > 0 ) {
				m += found;
				matched++;
				skipped += found;
			} else {
				mismatches++;
				if ( mismatches <= 5 ) {
					printf( "DIVERGENCE at csv row %d (move ~%d):\n", rows, m );
					printf( "  engine:  x %.2f y %.2f z %.2f vx %.2f vy %.2f vz %.2f\n", (double)(r.x), (double)(r.y), (double)(r.z), (double)(r.vx), (double)(r.vy), (double)(r.vz) );
					printf( "  sim[%d]: x %.2f y %.2f z %.2f vx %.2f vy %.2f vz %.2f\n", m,
						(double)(simStates[m].x), (double)(simStates[m].y), (double)(simStates[m].z), (double)(simStates[m].vx), (double)(simStates[m].vy), (double)(simStates[m].vz) );
					if ( m + 1 < simCount )
						printf( "  sim[%d]: x %.2f y %.2f z %.2f vx %.2f vy %.2f vz %.2f\n", m + 1,
							(double)(simStates[m + 1].x), (double)(simStates[m + 1].y), (double)(simStates[m + 1].z),
							(double)(simStates[m + 1].vx), (double)(simStates[m + 1].vy), (double)(simStates[m + 1].vz) );
					if ( !firstBad ) firstBad = rows;
				}
				m++;
			}
		}
	}
	fclose( f );

	printf( "compare: %d csv rows, %d matched (%d repeated rows, %d moves skipped by rows), %d divergent, %d post-plan tail\n",
		rows, matched, dups, skipped, mismatches, tail );
	printf( "sim moves %d, engine reached move ~%d\n", simCount, m );
	printf( mismatches == 0 ? "VALIDATION PASS: simulator matches the engine per move\n"
		: "VALIDATION FAIL: see divergences above\n" );
	free( simStates );

	out->csvRows = rows;
	out->matched = matched;
	out->skipped = skipped;
	out->dups = dups;
	out->divergent = mismatches;
	out->tail = tail;
	out->firstBad = firstBad;
	out->simStates = simCount;
	out->engineMove = m;
	out->pass = mismatches == 0;
	return out->pass;
}

void simContactCounts( const simWorld *w, const plan *pl,
	int counts[SIM_CONTACT_CLASSES], simPlayer *out ) {
	simPlayer p;
	int i, t;

	memset( counts, 0, sizeof( int ) * SIM_CONTACT_CLASSES );
	simPlanInitPlayer( w, pl, &p );
	for ( i = 0; i < pl->count; i++ ) {
		const planRow *r = &pl->rows[i];
		for ( t = 0; t < r->ticks; t++ ) {
			simCmd cmd;
			planRowCmd( r, t, &cmd );
			simStep( w, &p, &cmd );
			counts[simStepContact.cls]++;
			if ( p.dead || p.finished ) goto done;
		}
	}
done:
	if ( out ) *out = p;
}
