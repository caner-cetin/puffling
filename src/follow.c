/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "follow.h"
#include "search.h"
#include "cpmact.h"
#include "simstate.h"
#include "xalloc.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static int followLoadLine( const char *path, followPt **outPt, int *outCount ) {
	FILE *f = fopen( path, "r" );
	followPt *pts;
	char line[256];
	int count = 0, cap = 1024;
	if ( !f ) return -1;
	pts = malloc( ( size_t ) cap * sizeof( *pts ) );
	while ( fgets( line, sizeof( line ), f ) ) {
		float x, y, z, vx, vy;
		if ( line[0] == '#' ) continue;
		if ( sscanf( line, "%f %f %f %f %f", &x, &y, &z, &vx, &vy ) != 5 ) continue;
		if ( count == cap ) {
			cap *= 2;
			pts = realloc( pts, ( size_t ) cap * sizeof( *pts ) );
			if ( !pts ) { fprintf( stderr, "follow: out of memory\n" ); exit( 1 ); }
		}
		pts[count].x = x;
		pts[count].y = y;
		pts[count].z = z;
		pts[count].vx = vx;
		pts[count].vy = vy;
		pts[count].vz = 0.0f;
		count++;
	}
	fclose( f );
	/* PM_SlideMove advances the origin by the average of the pre and post
	 * gravity vertical speeds, then keeps the post-gravity one, so the
	 * sample's own vertical velocity is dz/dt - g*dt/2. It is a soft
	 * target (a grounded step and a landing both deviate), which is why
	 * the cost weights it below the horizontal velocity. */
	{
		int i;
		float dt = ( float ) simStepMs / 1000.0f;
		for ( i = 0; i + 1 < count; i++ )
			pts[i].vz = ( pts[i + 1].z - pts[i].z ) / dt - 400.0f * dt;
		if ( count > 1 )
			pts[count - 1].vz = pts[count - 2].vz;
		/* the line's local direction, for the cross-track part of the
		 * cost: the recorded velocity while it moves, else the next
		 * segment's chord, else the previous one's */
		for ( i = 0; i < count; i++ ) {
			float dx = 0.0f, dy = 0.0f, l;
			if ( i + 1 < count && ( fabsf( pts[i + 1].x - pts[i].x ) + fabsf( pts[i + 1].y - pts[i].y ) ) > 0.01f ) {
				dx = pts[i + 1].x - pts[i].x;
				dy = pts[i + 1].y - pts[i].y;
			} else if ( i > 0 ) {
				dx = pts[i].x - pts[i - 1].x;
				dy = pts[i].y - pts[i - 1].y;
			}
			l = sqrtf( dx * dx + dy * dy );
			if ( l < 1e-6f ) { dx = 1.0f; dy = 0.0f; l = 1.0f; }
			pts[i].dx = dx / l;
			pts[i].dy = dy / l;
		}
	}
	*outPt = pts;
	*outCount = count;
	return count;
}

/* cold: printed only when the follower loses the line; the success path
 * never calls it. */
__attribute__(( cold ))
static void followReport( int tick, const simPlayer *pre, const simPlayer *post, const followPt *t,
	const simCmd *cmd, float pos, float vel, float cost ) {
	printf( "follow: tick %d FAILED: state %.3f %.3f %.3f v %.2f %.2f %.2f -> %.3f %.3f %.3f v %.2f %.2f %.2f  "
		"next %.3f %.3f %.3f v %.2f %.2f  best input f %d r %d u %d yaw %.4f  err pos %.2f vel %.2f cost %.2f\n",
		tick, (double)(pre->ps.origin[0]), (double)(pre->ps.origin[1]), (double)(pre->ps.origin[2]),
		(double)(pre->ps.velocity[0]), (double)(pre->ps.velocity[1]), (double)(pre->ps.velocity[2]),
		(double)(post->ps.origin[0]), (double)(post->ps.origin[1]), (double)(post->ps.origin[2]),
		(double)(post->ps.velocity[0]), (double)(post->ps.velocity[1]), (double)(post->ps.velocity[2]),
		(double)(t->x), (double)(t->y), (double)(t->z), (double)(t->vx), (double)(t->vy),
		cmd->forward, cmd->right, cmd->up, (double)(cmd->yaw), (double)(pos), (double)(vel), (double)(cost) );
}

/* The greedy pass matches the line one tick at a time, so its last few
 * ticks settle on the nearest reachable state, not on the handover the
 * next segment reads. The prefix's last 50 ticks are the ramp top and the
 * fall to the block, where a one-tick jump difference moves the end 4.4
 * units; the greedy cost cannot see that far. This pass replays the plan
 * up to the last N ticks and re-solves the tail as a depth-N beam: the
 * line cost keeps the path, and the last layer is scored against the
 * segment's final sample, position, height and velocity. */
constexpr int FOLLOW_TERM_MAX = 256;
static_assert( FOLLOW_TERM_MAX > 0, "the terminal pass needs a positive window" );

typedef struct {
	simPlayer state;
	int parent;
	followCand link;
	float score;
} followTerm;

static int followTermCmp( const void *a, const void *b ) {
	const followTerm *x = ( const followTerm * )a, *y = ( const followTerm * )b;
	if ( x->score < y->score ) return -1;
	if ( x->score > y->score ) return 1;
	return 0;
}

static void followTerminal( const simWorld *w, const followSegment *cfg, plan *out,
	int planStart, const simPlayer *start, const followPt *line, int lineCount, simPlayer *result ) {
	int N = cfg->terminalTicks, W = cfg->terminalWidth;
	followTerm *layers, *pool;
	simPlayer p = *start;
	simCmd cmd;
	int total = 0, left, i, k, c, n, layer, kept = 0, nextCount, best = -1, lineIdx = 0;
	float bestScore = 1.0e30f, bestDist = 1.0e30f;
	followCand cands[FOLLOW_MAX_CAND];

	if ( N < 2 || W < 2 ) return;
	if ( N > 400 ) N = 400;
	if ( W > FOLLOW_TERM_MAX ) W = FOLLOW_TERM_MAX;
	for ( i = planStart; i < out->count; i++ ) total += out->rows[i].ticks;
	if ( total < N * 2 ) return;
	layers = calloc( ( size_t )( N + 1 ) * (unsigned long)(W), sizeof( followTerm ) );
	pool = malloc( ( size_t ) W * FOLLOW_MAX_CAND * sizeof( followTerm ) );
	if ( !layers || !pool ) { free( layers ); free( pool ); return; }

	/* the state the terminal window starts from */
	left = total - N;
	for ( i = planStart; i < out->count && left > 0; i++ ) {
		for ( k = 0; k < out->rows[i].ticks && left > 0; k++, left-- ) {
			planRowCmd( &out->rows[i], k, &cmd );
			simStep( w, &p, &cmd );
		}
	}
	/* the line index the window starts at, from the state itself */
	for ( i = 0; i < lineCount; i++ ) {
		float dx = p.ps.origin[0] - line[i].x;
		float dy = p.ps.origin[1] - line[i].y;
		float dz = p.ps.origin[2] - line[i].z;
		float d = dx * dx + dy * dy + dz * dz;
		if ( d < bestDist ) { bestDist = d; lineIdx = i; }
	}
	layers[0].state = p;
	layers[0].parent = -1;
	kept = 1;
	for ( layer = 0; layer < N; layer++ ) {
		followTerm *cur = &layers[layer * W];
		followTerm *next = &layers[( layer + 1 ) * W];
		const followPt *t = &line[lineIdx + layer < lineCount ? lineIdx + layer : lineCount - 1];
		nextCount = 0;
		for ( i = 0; i < kept; i++ ) {
			n = followCandidates( &cur[i].state, t, cands, FOLLOW_MAX_CAND );
			for ( c = 0; c < n; c++ ) {
				simPlayer q = cur[i].state;
				memset( &cmd, 0, sizeof( cmd ) );
				cmd.forward = cands[c].forward;
				cmd.right = cands[c].right;
				cmd.up = cands[c].up;
				cmd.yaw = cands[c].yaw;
				cmd.pitch = 0;
				simSnapFragile = 0;
				simStep( w, &q, &cmd );
				if ( q.dead ) continue;
				pool[nextCount].state = q;
				pool[nextCount].parent = i;
				pool[nextCount].link = cands[c];
				pool[nextCount].score = followCost( t, &q, cfg, NULL, NULL );
				if ( layer == N - 1 ) pool[nextCount].score += followEndCost( &q, &line[lineCount - 1] );
				nextCount++;
			}
		}
		qsort( pool, (unsigned long)(nextCount), sizeof( followTerm ), followTermCmp );
		kept = 0;
		for ( c = 0; c < nextCount && kept < W; c++ ) {
			long long key = followTermKey( &pool[c].state );
			int j, dup = 0;
			for ( j = 0; j < kept; j++ )
				if ( followTermKey( &next[j].state ) == key ) { dup = 1; break; }
			if ( dup ) continue;
			next[kept] = pool[c];
			kept++;
		}
		if ( kept == 0 ) break;
	}
	if ( layer == N && kept > 0 ) {
		followTerm *fin = &layers[N * W];
		best = 0;
		for ( i = 1; i < kept; i++ )
			if ( fin[i].score < fin[best].score ) best = i;
		bestScore = fin[best].score;
	}
	if ( best >= 0 ) {
		followCand chain[FOLLOW_TERM_MAX];
		int idx = best, d, removed = 0;
		for ( d = N - 1; d >= 0; d-- ) {
			followTerm *node = &layers[( d + 1 ) * W];
			chain[d] = node[idx].link;
			idx = node[idx].parent;
		}
		*result = layers[N * W + best].state;
		while ( removed < N && out->count > planStart ) {
			planRow *r = &out->rows[out->count - 1];
			if ( r->ticks <= N - removed ) { removed += r->ticks; out->count--; }
			else { r->ticks -= N - removed; removed = N; }
		}
		for ( d = 0; d < N; d++ )
			planPush( out, 1, chain[d].forward, chain[d].right, chain[d].up,
				followYawStep( chain[d].yaw ), 0, 0 );
		printf( "follow: terminal %d ticks re-solved to %.3f %.3f %.3f v %.1f %.1f %.1f (end cost %.2f)\n",
			N, (double)(result->ps.origin[0]), (double)(result->ps.origin[1]), (double)(result->ps.origin[2]),
			(double)(result->ps.velocity[0]), (double)(result->ps.velocity[1]), (double)(result->ps.velocity[2]), (double)(bestScore) );
	}
	free( layers );
	free( pool );
}

[[nodiscard]] int followSegmentRun( const simWorld *w, const followSegment *cfg,
	const simPlayer *start, plan *out, followResult *res ) {
	followPt *line = NULL;
	int lineCount = 0;
	int count = followLoadLine( cfg->refPath, &line, &lineCount );
	simPlayer p = *start;
	int first = cfg->firstSample;
	simSnapMargin = cfg->snapMargin > 0.0f ? cfg->snapMargin : 0.02f;
	followCand cands[FOLLOW_MAX_CAND];

	memset( res, 0, sizeof( *res ) );
	res->lineCount = count;
	res->end = p;
	if ( count < 2 ) {
		fprintf( stderr, "follow: %s has %d samples\n", cfg->refPath, count );
		free( line );
		return 1;
	}
	if ( first < 1 ) {
		/* Auto start: the handover state is at one of the first samples,
		 * not necessarily sample 0 (the map spawn is a few units behind
		 * the demo's first recorded tick) and not necessarily sample 1 (a
		 * handover ends where the previous segment's follower ended). Pick
		 * the closest of the first 64 samples by position and velocity,
		 * then target the one after it. */
		float bestCost = 1e30f;
		int bestIdx = 0, j;
		for ( j = 0; j < count && j < 64; j++ ) {
			float dx = p.ps.origin[0] - line[j].x;
			float dy = p.ps.origin[1] - line[j].y;
			float dz = p.ps.origin[2] - line[j].z;
			float dvx = p.ps.velocity[0] - line[j].vx;
			float dvy = p.ps.velocity[1] - line[j].vy;
			float cost = sqrtf( dx * dx + dy * dy ) + fabsf( dz )
				+ 0.02f * sqrtf( dvx * dvx + dvy * dvy );
			if ( cost < bestCost ) { bestCost = cost; bestIdx = j; }
		}
		first = bestIdx + 1;
		printf( "follow: start sample %d (%.1f %.1f %.1f), error %.1f\n",
			bestIdx, (double)(line[bestIdx].x), (double)(line[bestIdx].y), (double)(line[bestIdx].z), (double)(bestCost) );
	}
	if ( first < 1 ) first = 1;
	printf( "follow: %s, %d samples, from %.2f %.2f %.2f v %.1f %.1f %.1f%s\n",
		cfg->refPath, count, (double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
		(double)(p.ps.velocity[0]), (double)(p.ps.velocity[1]), (double)(p.ps.velocity[2]),
		p.started ? "" : " (pre-start)" );
	int idx = first, tick = 0, lastAdvance = 0;
	int planStart = out->count;
	while ( idx < count && tick < count * 8 + 2000 ) {
		const followPt *t = &line[idx];
		simPlayer bestState;
		simCmd bestCmd, cmd;
		float bestCost = 1e30f, bestPos = 0, bestVel = 0;
		int c, n, k;

		memset( &bestCmd, 0, sizeof( bestCmd ) );
		memset( &bestState, 0, sizeof( bestState ) );
		n = followCandidates( &p, t, cands, FOLLOW_MAX_CAND );
		for ( c = 0; c < n; c++ ) {
			simPlayer q = p;
			float pos = 0, vel = 0, cost;
			memset( &cmd, 0, sizeof( cmd ) );
			cmd.forward = cands[c].forward;
			cmd.right = cands[c].right;
			cmd.up = cands[c].up;
			cmd.yaw = cands[c].yaw;
			cmd.pitch = 0;
			simSnapFragile = 0;
			simStep( w, &q, &cmd );
			if ( q.dead ) continue;
			cost = followCost( t, &q, cfg, &pos, &vel );
			/* A velocity within simSnapMargin of a .5 tie may round the
			 * other way in the engine's QVM (measured: one plan row left
			 * vx 585 here and 584 in the engine, and every later row
			 * followed it). Price it out of the winner's seat. */
			if ( simSnapFragile ) cost += 1.0e3f;
			cost += followClampPenalty( cfg, &p.ps, &cands[c] );
			if ( cost < bestCost ) {
				bestCost = cost;
				bestPos = pos;
				bestVel = vel;
				bestCmd = cmd;
				bestState = q;
			}
		}
		if ( bestCost > 1e29f ) {
			printf( "follow: tick %d (line %d): every candidate died at %.1f %.1f %.1f\n",
				tick, idx, (double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]) );
			res->failed++;
			break;
		}
		/* fine yaw pass around the winner's keys: the push direction is
		 * continuous in yaw, and 0.05 degrees is well inside the 16-bit
		 * step, so this recovers the best angle the pmove has. The span
		 * is wide enough to reach the neighbouring snapping zone, which
		 * the coarse 2-4 degree bases can straddle. */
		for ( k = -80; k <= 80; k++ ) {
			simPlayer q = p;
			float pos = 0, vel = 0, cost;
			if ( k == 0 ) continue;
			memset( &cmd, 0, sizeof( cmd ) );
			cmd.forward = bestCmd.forward;
			cmd.right = bestCmd.right;
			cmd.up = bestCmd.up;
			cmd.yaw = bestCmd.yaw + ( float ) k * 0.05f;
			cmd.pitch = 0;
			simSnapFragile = 0;
			simStep( w, &q, &cmd );
			if ( q.dead ) continue;
			cost = followCost( t, &q, cfg, &pos, &vel );
			if ( simSnapFragile ) cost += 1.0e3f;
			cost += followClampPenalty( cfg, &p.ps, &( followCand ){ bestCmd.forward, bestCmd.right, bestCmd.up, cmd.yaw } );
			if ( cost < bestCost - 1e-7f ) {
				bestCost = cost;
				bestPos = pos;
				bestVel = vel;
				bestCmd = cmd;
				bestState = q;
			}
		}
		{
			simPlayer pre = p;
			p = bestState;
			planPush( out, 1, bestCmd.forward, bestCmd.right, bestCmd.up, followYawStep( bestCmd.yaw ), 0, 0 );
			res->ticks++;
			if ( bestPos > res->maxPosErr ) res->maxPosErr = bestPos;
			if ( bestVel > res->maxVelErr ) res->maxVelErr = bestVel;
			res->sumPosErr += (double)(bestPos);
			if ( followTickFailed( cfg, bestPos, bestVel ) ) {
				res->failed++;
				if ( res->failed <= 25 || cfg->trace )
					followReport( tick, &pre, &bestState, t, &bestCmd, bestPos, bestVel, bestCost );
			}
		}
		if ( cfg->trace || ( res->ticks % 500 ) == 0 )
			printf( "  tick %4d (line %4d): %.1f %.1f %.1f v %.1f %.1f  err pos %.2f vel %.2f  f %d r %d u %d yaw %.3f\n",
				tick, idx, (double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
				(double)(p.ps.velocity[0]), (double)(p.ps.velocity[1]), (double)(bestPos), (double)(bestVel),
				bestCmd.forward, bestCmd.right, bestCmd.up, (double)(bestCmd.yaw) );
		tick++;
		if ( p.finished || p.dead ) break;
		if ( cfg->progressIndex ) {
			/* Advance the target while the runner is closer to the next
			 * sample than to this one: the line then paces itself by the
			 * runner's own progress instead of by the demo's clock. The
			 * pinned QVM's floor caps at ps.speed, so a route recorded
			 * with a faster server's ground speed cannot be matched tick
			 * for tick; the path still can. Horizontal distance only: a
			 * jump arc's height must not pull the index forward.
			 *
			 * A cusp (cpm_1's windup reverses inside a few units) never
			 * satisfies the midpoint test from either side. If the index
			 * has not moved for 8 ticks and the runner is inside the
			 * advance radius, roll it forward through the dense samples
			 * instead of orbiting them. */
			while ( idx + 1 < count ) {
				if ( followTargetAdvance( &line[idx], &line[idx + 1], &p,
					res->ticks - lastAdvance >= 8, cfg->advanceRadius ) ) {
					idx++;
					lastAdvance = res->ticks;
				} else {
					break;
				}
			}
		} else {
			idx++;
		}
		/* the last sample has no next: stop when the runner is on it */
		if ( idx == count - 1 && cfg->progressIndex ) {
			float dx = p.ps.origin[0] - line[idx].x;
			float dy = p.ps.origin[1] - line[idx].y;
			if ( dx * dx + dy * dy <= cfg->advanceRadius * cfg->advanceRadius )
				break;
		}
	}
	if ( cfg->terminalTicks >= 2 && out->count > planStart )
		followTerminal( w, cfg, out, planStart, start, line, count, &p );
	res->end = p;
	res->finished = p.finished;
	{
		const followPt *last = &line[idx < count ? idx : count - 1];
		float dx = p.ps.origin[0] - last->x;
		float dy = p.ps.origin[1] - last->y;
		float dvx = p.ps.velocity[0] - last->vx;
		float dvy = p.ps.velocity[1] - last->vy;
		res->endPosErr = sqrtf( dx * dx + dy * dy );
		res->endVelErr = sqrtf( dvx * dvx + dvy * dvy );
	}
	printf( "follow: %d ticks, worst error pos %.2f vel %.2f, mean pos %.2f, end %.2f after %d failures\n",
		res->ticks, (double)(res->maxPosErr), (double)(res->maxVelErr),
		res->ticks > 0 ? (double)(( float )( res->sumPosErr / res->ticks )) : (double)(0.0f),
		(double)(res->endPosErr), res->failed );
	printf( "follow: end %.3f %.3f %.3f v %.2f %.2f %.2f  started %d finished %d dead %d  time %d ms\n",
		(double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
		(double)(p.ps.velocity[0]), (double)(p.ps.velocity[1]), (double)(p.ps.velocity[2]),
		p.started, p.finished, p.dead, simRunTimeMs( &p ) );
	free( line );
	return 0;
}

/* replay the written plan from the start state and compare the state at
 * every segment boundary with the handover file it was written to */
static int followVerify( const simWorld *w, const plan *pl, const simPlayer *start,
	char **statePaths, const int *ticks, int segments ) {
	simPlayer p = *start;
	int r, k, done = 0, seg = 0, bad = 0;
	for ( r = 0; r < pl->count && seg < segments; r++ ) {
		const planRow *row = &pl->rows[r];
		for ( k = 0; k < row->ticks; k++ ) {
			simCmd cmd;
			planRowCmd( row, k, &cmd );
			simStep( w, &p, &cmd );
			done++;
			if ( done == ticks[seg] ) {
				simPlayer file;
				if ( !simStateRead( statePaths[seg], &file ) ) {
					printf( "verify: cannot read %s\n", statePaths[seg] );
					bad++;
				} else {
					float d = 0.0f;
					int a;
					for ( a = 0; a < 3; a++ ) {
						float d0 = fabsf( p.ps.origin[a] - file.ps.origin[a] );
						float d1 = fabsf( p.ps.velocity[a] - file.ps.velocity[a] );
						if ( d0 > d ) d = d0;
						if ( d1 > d ) d = d1;
					}
					if ( d != 0.0f || p.steps != file.steps
						|| p.ps.commandTime != file.ps.commandTime
						|| p.ps.pm_flags != file.ps.pm_flags
						|| p.ps.pm_time != file.ps.pm_time
						|| p.ps.stats[SIM_STAT_JUMPTIME] != file.ps.stats[SIM_STAT_JUMPTIME] ) {
						printf( "verify: handover %d differs: replay %.6f %.6f %.6f v %.3f %.3f %.3f "
							"steps %d, file %.6f %.6f %.6f v %.3f %.3f %.3f steps %d\n",
							seg + 1, (double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
							(double)(p.ps.velocity[0]), (double)(p.ps.velocity[1]), (double)(p.ps.velocity[2]), p.steps,
							(double)(file.ps.origin[0]), (double)(file.ps.origin[1]), (double)(file.ps.origin[2]),
							(double)(file.ps.velocity[0]), (double)(file.ps.velocity[1]), (double)(file.ps.velocity[2]), file.steps );
						bad++;
					} else {
						printf( "verify: handover %d exact (tick %d)\n", seg + 1, done );
					}
				}
				seg++;
			}
		}
	}
	if ( seg < segments ) {
		printf( "verify: replay ended after %d of %d handovers\n", seg, segments );
		bad++;
	}
	return bad;
}

int followMain( const simWorld *w, int argc, char **argv ) {
	const char *refs[16];
	const char *outPath = "build/plans/follow.tas";
	const char *statePrefix = NULL;
	const char *fromState = NULL;
	plan out;
	simPlayer start = { 0 };
	followSegment cfg;
	int refCount = 0, i, verify = 1;
	int fromSet = 0;
	vec3_t fromOrigin = { 0, 0, 0 }, fromVelocity = { 0, 0, 0 };
	float fromYaw = 0.0f;
	int fromJump = 0, fromFlags = 0, fromPmTime = 0, fromGround = 0, fromSteps = 0, fromPre = 0;
	int startReady = 0;

	memset( &cfg, 0, sizeof( cfg ) );
	cfg.velWeight = 0.3f;       /* along-track velocity: the line's pace */
	cfg.velCrossWeight = 0.15f; /* heading error: what drifts into walls */
	cfg.velZWeight = 0.0f;
	cfg.crossWeight = 2.0f;
	cfg.crossTime = 0.5f;
	cfg.crossDeadzone = 8.0f;
	cfg.terminalTicks = 0;
	cfg.terminalWidth = 256;
	cfg.alongWeight = 0.3f;
	cfg.posZWeight = 1.0f;
	cfg.failPos = 96.0f;
	cfg.failVel = 400.0f;
	cfg.firstSample = -1;
	cfg.progressIndex = 1;
	cfg.advanceRadius = 48.0f;
	cfg.clampPenalty = 0.5f;
	cfg.snapMargin = 0.02f;

	for ( i = 3; i < argc; i++ ) {
		if ( !strcmp( argv[i], "--refs" ) && i + 1 < argc ) {
			if ( refCount < 16 ) refs[refCount++] = argv[++i];
		}
		else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) outPath = argv[++i];
		else if ( !strcmp( argv[i], "--state-out" ) && i + 1 < argc ) statePrefix = argv[++i];
		else if ( !strcmp( argv[i], "--from-state" ) && i + 1 < argc ) fromState = argv[++i];
		else if ( !strcmp( argv[i], "--from" ) && i + 7 < argc ) {
			fromSet = 1;
			fromOrigin[0] = (float)(atof( argv[++i] ));
			fromOrigin[1] = (float)(atof( argv[++i] ));
			fromOrigin[2] = (float)(atof( argv[++i] ));
			fromVelocity[0] = (float)(atof( argv[++i] ));
			fromVelocity[1] = (float)(atof( argv[++i] ));
			fromVelocity[2] = (float)(atof( argv[++i] ));
			fromYaw = (float)(atof( argv[++i] ));
		}
		else if ( !strcmp( argv[i], "--from-jump" ) && i + 1 < argc ) fromJump = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--from-flags" ) && i + 1 < argc ) fromFlags = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--from-pmtime" ) && i + 1 < argc ) fromPmTime = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--from-ground" ) && i + 1 < argc ) fromGround = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--from-steps" ) && i + 1 < argc ) fromSteps = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--from-pre" ) ) fromPre = 1;
		else if ( !strcmp( argv[i], "--velw" ) && i + 1 < argc ) cfg.velWeight = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--velcrossw" ) && i + 1 < argc ) cfg.velCrossWeight = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--velz" ) && i + 1 < argc ) cfg.velZWeight = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--crossw" ) && i + 1 < argc ) cfg.crossWeight = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--cross-time" ) && i + 1 < argc ) cfg.crossTime = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--cross-deadzone" ) && i + 1 < argc ) cfg.crossDeadzone = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--terminal" ) && i + 1 < argc ) cfg.terminalTicks = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--terminal-width" ) && i + 1 < argc ) cfg.terminalWidth = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--alongw" ) && i + 1 < argc ) cfg.alongWeight = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--posz" ) && i + 1 < argc ) cfg.posZWeight = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--fail-pos" ) && i + 1 < argc ) cfg.failPos = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--fail-vel" ) && i + 1 < argc ) cfg.failVel = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--first-sample" ) && i + 1 < argc ) cfg.firstSample = atoi( argv[++i] );
		else if ( !strcmp( argv[i], "--trace" ) ) cfg.trace = 1;
		else if ( !strcmp( argv[i], "--time" ) ) cfg.progressIndex = 0;
		else if ( !strcmp( argv[i], "--advance" ) && i + 1 < argc ) cfg.advanceRadius = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--clamp-penalty" ) && i + 1 < argc ) cfg.clampPenalty = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--snap-margin" ) && i + 1 < argc ) cfg.snapMargin = (float)(atof( argv[++i] ));
		else if ( !strcmp( argv[i], "--no-verify" ) ) verify = 0;
		else if ( !strcmp( argv[i], "--gravity" ) && i + 1 < argc ) i++;
		else {
			fprintf( stderr, "follow: unknown option %s\n", argv[i] );
			return 1;
		}
	}
	if ( refCount == 0 ) {
		fprintf( stderr, "follow needs --refs LINE (one segment per --refs)\n" );
		return 1;
	}
	if ( fromState ) {
		if ( !simStateRead( fromState, &start ) ) {
			fprintf( stderr, "follow: %s has no state line\n", fromState );
			return 1;
		}
		startReady = 1;
	} else if ( fromSet ) {
		simPlacePlayer( w, &start, fromOrigin, fromYaw );
		VectorCopy( fromVelocity, start.ps.velocity );
		start.ps.stats[SIM_STAT_JUMPTIME] = fromJump;
		start.ps.pm_flags = fromFlags;
		start.ps.pm_time = fromPmTime;
		start.ps.groundEntityNum = fromGround ? 0 : ENTITYNUM_NONE;
		start.steps = fromSteps;
		start.ps.commandTime = fromSteps * simStepMs;
		if ( !fromPre ) {
			start.started = qtrue;
			start.startStep = fromSteps;
		}
		startReady = 1;
	}
	if ( !startReady ) simInitPlayer( w, &start );

	memset( &out, 0, sizeof( out ) );
	out.hasSpawnOverride = startReady ? qtrue : qfalse;
	if ( startReady ) {
		VectorCopy( start.ps.origin, out.spawnOrigin );
		out.spawnYaw = start.ps.viewangles[YAW];
		VectorCopy( start.ps.velocity, out.spawnVelocity );
		out.spawnHaste = start.hasHaste;
		out.spawnJumpTime = start.ps.stats[SIM_STAT_JUMPTIME];
		out.spawnFlags = start.ps.pm_flags;
		out.spawnPmTime = start.ps.pm_time;
		out.spawnGround = simGrounded( &start.ps ) ? 1 : 0;
		out.spawnStarted = start.started ? 1 : 0;
		out.spawnStartStep = start.startStep;
		out.spawnSteps = start.steps;
	}

	{
		char **statePaths = xcalloc( ( size_t ) refCount, sizeof( char * ) );
		int *ticks = xcalloc( ( size_t ) refCount, sizeof( int ) );
		int cumulative = 0, s, bad = 0;
		simPlayer p = start;
		for ( s = 0; s < refCount; s++ ) {
			followResult res;
			char path[512];
			followSegment segCfg = cfg;
			segCfg.refPath = refs[s];
			segCfg.outPlan = outPath;
			if ( followSegmentRun( w, &segCfg, &p, &out, &res ) != 0 ) {
				free( statePaths );
				free( ticks );
				planFree( &out );
				return 1;
			}
			cumulative += res.ticks;
			ticks[s] = cumulative;
			if ( statePrefix ) {
				simPlayer file;
				snprintf( path, sizeof( path ), "%s-%d.state", statePrefix, s + 1 );
				simStateWrite( &res.end, path );
				if ( !simStateRead( path, &file ) ) {
					printf( "follow: cannot read back %s\n", path );
					bad++;
				} else {
					p = file;
				}
			} else {
				p = res.end;
			}
			if ( !statePaths[s] && statePrefix ) {
				statePaths[s] = malloc( strlen( path ) + 1 );
				if ( statePaths[s] ) strcpy( statePaths[s], path );
			}
			if ( res.finished ) {
				printf( "follow: segment %d reached the finish, stopping the chain\n", s + 1 );
				break;
			}
		}
		planWrite( &out, outPath );
		printf( "follow: wrote %s (%d rows, %d ticks)\n", outPath, out.count, cumulative );
		if ( verify && statePrefix && !bad ) {
			int n = 0;
			for ( s = 0; s < refCount && ticks[s] > 0; s++ ) n++;
			bad += followVerify( w, &out, &start, statePaths, ticks, n );
		}
		for ( s = 0; s < refCount; s++ ) free( statePaths[s] );
		free( statePaths );
		free( ticks );
		planFree( &out );
		return bad ? 1 : 0;
	}
}
