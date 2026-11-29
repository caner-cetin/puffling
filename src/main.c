/* SPDX-License-Identifier: GPL-2.0-or-later */
/* puffling: deterministic DeFRaG CPM movement simulator and TAS optimizer.
 *
 *   puffling info <bsp>
 *   puffling settle <bsp>
 *   puffling rollout <bsp> <plan.tas> [--csv FILE] [--max-ms N]
 *   puffling compare <bsp> <plan.tas> <engine-tas-inputs.csv>
 *   puffling lattice <bsp> --ruler R --time S --out plan.tas
 *
 * compare replays the same input plan in the simulator and against the
 * engine's per-command trace (cl_tas tas-inputs.csv) and reports every
 * discrepancy. The engine's snapshots repeat or skip single moves when
 * server frames jitter, so rows align to moves monotonically. */
#include "sim.h"
#include "cm_local.h"
#include "view.h"
#include "nav.h"
#include "plan.h"
#include "search.h"
#include "refine.h"
#include "stitch.h"
#include "lattice.h"
#include "optim.h"
#include "scriptoptim.h"
#include "tbeam.h"
#include "simstate.h"
#include "follow.h"
#include "verify.h"
#include "gate.h"
#include "platforms.h"
#include "envelope.h"
#include "launch.h"
#include "arc.h"
#include "planruler.h"
#include "archive.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* the analytic-yaw measurement, in yaw.c */
int yawMain( const simWorld *w, int argc, char **argv );

static void cmdInfo( const simWorld *w ) {
	simPlayer p;
	simInitPlayer( w, &p );
	printf( "rest state after settle: %.2f %.2f %.2f vy %.2f speed %.2f grounded %d\n",
		(double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]), (double)(p.ps.velocity[1]), (double)(simXY( &p.ps )), simGrounded( &p.ps ) );
}

/* puffling contacts <bsp> <plan.tas> [--ruler R] [--all]
 *
 * Replays a plan and reports the collision contacts the pmove made, one
 * class per step. The old detector (pre/post horizontal speed) is scored
 * on the same replay, so the two can be compared event for event. */
static int cmdContacts( const simWorld *w, const plan *pl, const char *rulerPath, int showAll, const char *csvPath ) {
	static const char *names[SIM_CONTACT_CLASSES] = {
		"none", "floor", "ceiling", "step", "entity", "wall", "graze"
	};
	refPoint *refs = NULL;
	float *arc = NULL;
	int refCount = 0;
	simPlayer p;
	int i, t, n = 0;
	int counts[SIM_CONTACT_CLASSES];
	int oldCount = 0;
	int blockers = 0;

	FILE *csv = NULL;
	memset( counts, 0, sizeof( counts ) );
	if ( csvPath ) {
		csv = fopen( csvPath, "w" );
		if ( !csv ) {
			fprintf( stderr, "puffling: cannot write %s\n", csvPath );
			return 1;
		}
		/* every blocking contact, one row each, for the SQL queries */
		fprintf( csv, "move,run,started,class,arc,x,y,z,nx,ny,nz,loss,closing,pre,post,pm,contents,surface\n" );
	}
	if ( rulerPath ) {
		refCount = stitchLoadLine( rulerPath, w, &refs );
		if ( refCount <= 0 ) {
			fprintf( stderr, "puffling: cannot load ruler %s\n", rulerPath );
			return 1;
		}
		arc = stitchBuildArc( refs, refCount );
	}
	simPlanInitPlayer( w, pl, &p );
	for ( i = 0; i < pl->count; i++ ) {
		const planRow *r = &pl->rows[i];
		for ( t = 0; t < r->ticks; t++ ) {
			simCmd cmd;
			float pre;
			int old;
			float a = -1.0f, cross = 0.0f;
			int seg = 0;
			planRowCmd( r, t, &cmd );
			pre = simXY( &p.ps );
			simStep( w, &p, &cmd );
			n++;
			old = p.steps != p.trigSteps && pre - simXY( &p.ps ) > 300.0f
				&& simXY( &p.ps ) < pre * 0.5f;
			if ( simStepContact.hit ) blockers++;
			counts[simStepContact.cls]++;
			if ( old ) oldCount++;
			if ( refs ) a = stitchProjectLine( refs, arc, refCount, &seg, p.ps.origin, &cross );
			if ( csv && simStepContact.hit )
				fprintf( csv, "%d,%d,%d,%s,%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%d,%u,%u\n",
					p.steps, p.started ? ( p.steps - p.startStep ) * simStepMs : -1, p.started ? 1 : 0,
					names[simStepContact.cls], (double)(a),
					(double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
					(double)(simStepContact.normal[0]), (double)(simStepContact.normal[1]), (double)(simStepContact.normal[2]),
					(double)(simStepContact.loss), (double)(simStepContact.closing),
					(double)(simStepContact.preSpeed), (double)(simStepContact.postSpeed),
					simStepContact.pmTime, ( unsigned int )simStepContact.contents,
					( unsigned int )simStepContact.surfaceFlags );
			if ( simStepContact.hit && ( showAll || simStepContact.cls == SIM_CONTACT_WALL
				|| simStepContact.cls == SIM_CONTACT_ENTITY ) ) {
				printf( "  %-7s move %4d t %5d%s%s arc %6.0f at %.0f %.0f %.0f  n (%.2f %.2f %.2f) loss %5.0f closing %5.0f  speed %4.0f -> %4.0f  pm %3d contents %08x surf %04x%s%s\n",
					names[simStepContact.cls], p.steps,
					p.started ? ( p.steps - p.startStep ) * simStepMs : p.steps * simStepMs,
					p.started ? "" : " pre", old ? " OLD" : "",
					(double)(a), (double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
					(double)(simStepContact.normal[0]), (double)(simStepContact.normal[1]), (double)(simStepContact.normal[2]),
					(double)(simStepContact.loss), (double)(simStepContact.closing),
					(double)(simStepContact.preSpeed), (double)(simStepContact.postSpeed),
					simStepContact.pmTime,
					( unsigned int )simStepContact.contents,
					( unsigned int )simStepContact.surfaceFlags,
					simStepContact.startsolid ? " startsolid" : "",
					( simStepContact.normal[2] >= SIM_WALK_NORMAL ) ? " walkable" : "" );
			} else if ( old ) {
				/* the old rule can fire on a step the classifier keeps:
				 * print it so the two event sets compare one for one */
				printf( "  old-speed move %4d t %5d arc %6.0f at %.0f %.0f %.0f  speed %4.0f -> %4.0f\n",
					p.steps,
					p.started ? ( p.steps - p.startStep ) * simStepMs : p.steps * simStepMs,
					(double)(a), (double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
					(double)(pre), (double)(simXY( &p.ps )) );
			}
			if ( p.dead || p.finished ) { i = pl->count; break; }
		}
	}
	printf( "contacts: %d moves, %d with a blocking contact\n", n, blockers );
	printf( "  classes:" );
	for ( i = 0; i < SIM_CONTACT_CLASSES; i++ )
		if ( counts[i] ) printf( " %s %d", names[i], counts[i] );
	printf( "\n" );
	printf( "  slams: contact classifier %d, old speed heuristic %d\n",
		counts[SIM_CONTACT_WALL], oldCount );
	if ( p.started && p.finished )
		printf( "  run time: %d ms (start move %d, finish move %d)\n",
			simRunTimeMs( &p ), p.startStep, p.finishStep );
	else
		printf( "  run did not finish (started %d finished %d dead %d)\n",
			p.started, p.finished, p.dead );
	if ( csv ) fclose( csv );
	free( refs );
	free( arc );
	return 0;
}


int main( int argc, char **argv ) {
	simWorld w;
	plan pl;

	/* gravity is a property of the world, so select it before loading */
	for ( int pi = 1; pi + 1 < argc; pi++ ) {
		if ( !strcmp( argv[pi], "--gravity" ) ) simSetGravity( atoi( argv[pi + 1] ) );
	}
	planGravity = simGravity;
	/* a plan carries the switches it was made under; set them before
	 * anything reads them, the gate included */
	if ( planEnvApply( argc, argv, simGravity ) ) return 2;

	/* the gate takes its course by id and finds its own BSP and plan */
	if ( argc >= 2 && !strcmp( argv[1], "gate" ) )
		return gateMain( argc, argv );

	if ( argc < 3 ) {
		fprintf( stderr,
			"usage: puffling <command> <bsp> [args]\n"
			"  puffling info <bsp>\n"
			"  puffling yaw <bsp> [--from x y z vx vy vz yaw] [--speed V] [--side -1|1]\n"
			"  puffling gate --course <id> --plan <plan.tas> [--client <engine>] [--out result.json] [--work DIR] [--quick] [--sim-only] [--engine-only]\n"
			"  puffling view <bsp> [--top F.png] [--side F.png] [--axis x|y] [--slab a b] [--zmin Z] [--zmax Z] [--box x0 y0 x1 y1] [--scale U] [--grid U] [--ruler R] [--csv C]\n"
			"  puffling platforms <bsp> [--top F.png] [--side F.png] [--json F] [--report F.md] [--sweep] [--route] [--ruler-out R] [--landings F] [--near x y r] [--flights x y r speedIdx] [--verify]\n"
			"  puffling nav <bsp> [--build] [--out ruler.txt] [--field0 F.png] [--field1 F.png] [--zmin Z] [--zmax Z] [--cell U] [--max-gap-speed V] [--max-launch-speed V] [--pads] [--no-hurt] [--movers] [--threads N] [--apex A|measured]\n"
			"  puffling envelope <bsp> [--route R] [--speed V] [--window W] [--nav-out R] [--launches]\n"
			"  puffling launch <bsp> --from x y z --yaw Y --to x y z [--radius R] [--min V] [--max V] [--step V] [--spread D] [--jump-ticks N] [--out plan.tas]\n"
			"  puffling launch <bsp> --from x y z --yaw Y --speed V --steer N --pre 0|1 [--ticks N] [--to x y z] [--trace] [--out plan.tas]\n"
			"  puffling arc <bsp> --from x y z --yaw Y --speed S [--jump1 N] [--jump2 N] [--bounce] [--strafe] [--box x0 x1 y0 y1 z0 z1] [--out plan.tas]\n"
			"  puffling arc <bsp> --prefix plan.tas --prefix-ticks N [--prefix-weapon WP --prefix-weapon-from T] --yaw Y [--policies --jump-ticks N --jump2-ticks N --require-double --csv F] [--box x0 x1 y0 y1 z0 z1] [--out full-plan.tas]\n"
			"  puffling windup <bsp> --gate x y --to x y [--width N] [--ticks N] [--full] [--out plan.tas]\n"
			"  puffling windspeed <bsp> <plan> --lip x y [--cp N] [--pop N] [--iters N] [--method cem|cmaes|nlopt] [--out plan]\n"
			"  puffling ruler <bsp> [--out R] [--loose] [--raw-out R] | --from-plan plan.tas [--sample-ms 64] [--with-spawn] [--out R]\n"
			"  puffling probe <bsp> <x> <y> [z]\n"
			"  puffling brushes <bsp> <x0> <y0> <z0> <x1> <y1> <z1>\n"
			"  puffling trace <bsp> <x0> <y0> <z0> <x1> <y1> <z1>\n"
			"  puffling rollout <bsp> <plan.tas> [--csv FILE] [--ruler R] [--max-ms N]\n"
			"  puffling state <bsp> <plan.tas>\n"
			"  puffling contacts <bsp> <plan.tas> [--ruler R] [--all] [--csv FILE]\n"
			"  puffling compare <bsp> <plan.tas> <engine-tas-inputs.csv> [--tolerance U]\n"
			"  puffling lattice <bsp> [--ruler R] [--time S] [--out plan.tas] [--epsilon E] [--h-speed V|auto] [--record-ms MS] [--bucket B] [--headings N] [--sides] [--tick-cap N] [--walk-hop N] [--max-states N] [--look U] [--no-prestart] [--windup-to x y] [--windup-loop x,y;x,y;... [--windup-ticks N] [--windup-width N] [--windup-bands N]] [--fan] [--corner-windup] [--windup K] [--prefix plan --cut-from A --cut-step S [--cut-tick N] [--cut-air] [--cut-offset N] [--first-jump]] [--coarse U] [--pads] [--no-nav] [--max-cross U] [--goal-box x0 x1 y0 y1 z0 z1] [--goal-rl] [--goal-ammo N] [--goal-speed V] [--goal-health N] [--stall S] [--fan-speed V] [--max-launch-speed V] [--crashjunk] [--crash-price MS] [--crash-loss MS_PER_UPS] [--skims] [--archive F|auto [--merge-pos U] [--merge-vel V]]\n"
			"  puffling archive <bsp> add <plan.tas>... [--archive F] [--every N]\n"
			"  puffling archive <bsp> list [--archive F] [--near x y r] [--min-speed V] [--top N]\n"
			"  puffling optim <bsp> --plan plan.tas [--hops plan.tas.hops] [--out out.tas] [--time S] [--rounds N] [--batch N] [--seed N] [--from-hop K] [--to-hop K] [--min-health H] [--goal-box x0 x1 y0 y1 z0 z1] [--goal-speed V] [--goal-health N] [--goal-ammo N] [--at-tick T] [--to-teleport] [--max-cross U] [--max-drop U] [--floor-depth U] [--skim]\n"
			"  puffling scriptoptim <bsp> --plan P --out P [--from-tick N --to-tick N --time S --iterations N --seed N] [--goal-box x0 x1 y0 y1 z0 z1 --goal-speed V --exit-yaw Y]\n"
			"  puffling tbeam <bsp> --ruler R [--spawn x y z yaw] [--spawn-vel vx vy vz] [--spawn-jump ms] [--spawn-started step] [--dump-arc A N DIR] [--width N] [--ticks N] [--cross-weight MS] [--cross-deadzone U] [--reject-hurt] [--out plan.tas]\n"
			"  puffling stitch <bsp> --refs R [--window N] [--from x y z vx vy vz yaw | --from-state FILE] [--out plan.tas]\n"
			"  puffling follow <bsp> --refs LINE [--refs LINE ...] [--from x y z vx vy vz yaw | --from-state FILE] [--gravity N]\n"
			"                   [--first-sample N] [--state-out PREFIX] [--out plan.tas]\n"
			"  puffling flat <bsp> [--ticks N] [--beam N] [--x F] [--y F] [--z F] [--yaw F]\n" );
		return 1;
	}
	simLoadWorld( &w, argv[2] );
	if ( !strcmp( argv[1], "archive" ) )
		return archiveMain( &w, argc, argv );
	if ( !strcmp( argv[1], "scriptoptim" ) )
		return scriptOptimMain( &w, argc, argv );

	if ( !strcmp( argv[1], "info" ) ) {
		cmdInfo( &w );
		return 0;
	}
	if ( !strcmp( argv[1], "yaw" ) )
		return yawMain( &w, argc, argv );
	if ( !strcmp( argv[1], "follow" ) )
		return followMain( &w, argc, argv );
	if ( !strcmp( argv[1], "platforms" ) )
		return platformsMain( &w, argc, argv );
	if ( !strcmp( argv[1], "envelope" ) )
		return envelopeMain( &w, argc, argv );
	if ( !strcmp( argv[1], "windup" ) ) {
		/* the start straight's speed build: cross the line gate, run the
		 * straight, hand over the fastest grounded state at the lip */
		float gateX = 0, gateY = 0, toX = 0, toY = 0;
		const char *outPath = NULL;
		int width = 256, ticks = 900, i, haveGate = 0, haveTo = 0, full = 0;
		plan out;
		simPlayer entry;
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--gate" ) && i + 2 < argc ) {
				gateX = (float)(atof( argv[++i] )); gateY = (float)(atof( argv[++i] )); haveGate = 1;
			} else if ( !strcmp( argv[i], "--to" ) && i + 2 < argc ) {
				toX = (float)(atof( argv[++i] )); toY = (float)(atof( argv[++i] )); haveTo = 1;
			} else if ( !strcmp( argv[i], "--width" ) && i + 1 < argc ) width = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--ticks" ) && i + 1 < argc ) ticks = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) outPath = argv[++i];
			else if ( !strcmp( argv[i], "--full" ) ) full = 1;
			else { fprintf( stderr, "windup: unknown option %s\n", argv[i] ); return 1; }
		}
		if ( !haveGate || !haveTo ) {
			fprintf( stderr, "windup needs --gate x y --to x y\n" );
			return 1;
		}
		{
			float dx = toX - gateX, dy = toY - gateY, len = sqrtf( dx * dx + dy * dy );
			if ( len < 1.0f ) { fprintf( stderr, "windup: gate and lip coincide\n" ); return 1; }
			dx /= len; dy /= len;
			memset( &out, 0, sizeof( out ) );
			if ( searchPrestartGroundedTo( &w, gateX, gateY, toX, toY, dx, dy,
				width, ticks, (qboolean)(full), &out, &entry ) < 0 ) {
				fprintf( stderr, "windup: no grounded path from the gate to the lip\n" );
				return 1;
			}
			printf( "windup: lip speed %.0f ups, %d rows, at %.0f %.0f\n",
				(double)(sqrtf( entry.ps.velocity[0] * entry.ps.velocity[0]
					+ entry.ps.velocity[1] * entry.ps.velocity[1] )),
				out.count, (double)(entry.ps.origin[0]), (double)(entry.ps.origin[1]) );
			if ( outPath ) planWrite( &out, outPath );
			planFree( &out );
		}
		return 0;
	}
	if ( !strcmp( argv[1], "launch" ) )
		return launchMain( &w, argc, argv );
	if ( !strcmp( argv[1], "arc" ) )
		return arcMain( &w, argc, argv );
	if ( !strcmp( argv[1], "ob" ) ) {
		/* overbounce condition survey at a point. The documented OB
		 * trigger is a fall frame ending with the box within a
		 * quarter unit of the floor while still airborne; whether
		 * that condition then reflects the fall is a property of the
		 * pmove build (competition q3 1.32 does, later engine
		 * rebuilds may not). So measure both halves: which drop
		 * heights hit the snap window, and what the linked physics
		 * does there.
		 *
		 * All drop numbers are feet-falls: the height of the ledge
		 * surface above the landing floor surface. The runner's box
		 * rests 24 above its floor, so both the survey spawn and the
		 * walk-off test start from origin touchZ + drop, where
		 * touchZ (the trace endpos) is the origin height at which
		 * the box bottom kisses the floor. */
		vec3_t start, end;
		trace_t tr;
		float x, y, touchZ;
		static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
		if ( argc < 5 ) {
			fprintf( stderr, "ob needs x y [z]\n" );
			return 1;
		}
		x = (float)(atof( argv[3] ));
		y = (float)(atof( argv[4] ));
		VectorSet( start, x, y, argc > 5 ? atof( argv[5] ) : 600.0f );
		VectorSet( end, x, y, -2048.0f );
		simTraceBox( &tr, start, end, mins, maxs, MASK_PLAYERSOLID );
		if ( tr.fraction >= 1.0f ) {
			fprintf( stderr, "ob: no floor at %.0f %.0f\n", (double)(x), (double)(y) );
			return 1;
		}
		touchZ = tr.endpos[2];
		if ( argc > 6 ) {
			/* exact walk-off test: the drop is a feet-fall (the
			 * runner leaves the ledge at speed), optional horizontal
			 * speed along +x. The reflection converts to horizontal
			 * when the fall carries speed (HOB), the wiki's gap-
			 * crossing overbounce */
			float drop = (float)(atof( argv[6] )), speed = argc > 7 ? (float)(atof( argv[7] )) : 0.0f;
			simPlayer p;
			simCmd cmd;
			int t;
			int jump = getenv( "PUFFLING_OB_JUMP" ) != NULL;
			memset( &p, 0, sizeof( p ) );
			p.ps.pm_type = PM_NORMAL;
			VectorSet( p.ps.origin, x, y, touchZ + drop );
			VectorSet( p.ps.velocity, speed, 0, 0 );
			p.ps.speed = 320;
			p.ps.gravity = 800;
			p.ps.stats[STAT_HEALTH] = 100;
			memset( &cmd, 0, sizeof( cmd ) );
			cmd.up = jump ? 127 : 0;
			for ( t = 0; t < 300; t++ ) {
				float preVz = p.ps.velocity[2];
				float preSpd = sqrtf( p.ps.velocity[0] * p.ps.velocity[0]
					+ p.ps.velocity[1] * p.ps.velocity[1] );
				float spd;
				simStep( &w, &p, &cmd );
				spd = sqrtf( p.ps.velocity[0] * p.ps.velocity[0]
					+ p.ps.velocity[1] * p.ps.velocity[1] );
				if ( getenv( "PUFFLING_OB_TRACE" ) )
					printf( "  t%3d z %8.2f vz %8.2f spd %8.2f grounded %d\n",
						t, (double)(p.ps.origin[2]), (double)(p.ps.velocity[2]), (double)(spd), simGrounded( &p.ps ) );
				/* The overbounce is a two-tick sequence: the fall
				 * tick ends grounded but UNCLIPPED, full fall speed
				 * still in the velocity, and the NEXT tick's
				 * PM_WalkMove slope redirect (clip, normalize,
				 * rescale to the pre-clip length) turns that speed
				 * into new velocity. With no horizontal speed the
				 * bounce is vertical (VOB): a falling tick ends
				 * airborne with positive vz. With horizontal speed
				 * the redirect fires on the landing tick itself and
				 * the fall's speed joins the horizontal (HOB): the
				 * tick ends grounded, vz ~ +1, and the speed JUMPED
				 * past the incoming speed. A plain landing never
				 * gains speed; friction only removes it. */
				if ( !simGrounded( &p.ps ) && p.ps.velocity[2] > 0.0f && preVz <= 0.0f ) {
					printf( "walk-off %.2f at %.0f ups: REFLECTED (VOB), vz %+.1f at %.2f %.2f %.2f\n",
						(double)(drop), (double)(speed), (double)(p.ps.velocity[2]),
						(double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]) );
					return 0;
				}
				if ( simGrounded( &p.ps ) && preVz < -20.0f && spd > preSpd + 40.0f ) {
					printf( "walk-off %.2f at %.0f ups: REFLECTED (HOB), speed %.0f -> %.0f at %.2f %.2f %.2f\n",
						(double)(drop), (double)(speed), (double)(preSpd), (double)(spd),
						(double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]) );
					return 0;
				}
				/* settled: grounded with the walk redirect already
				 * done at landing speed (a clipped landing leaves
				 * the snapped OVERCLIP residue, vz ~ +1) */
				if ( simGrounded( &p.ps ) && fabsf( p.ps.velocity[2] ) < 10.0f ) break;
			}
			printf( "walk-off %.2f at %.0f ups: %s at speed %.1f (vz %+.1f)\n",
				(double)(drop), (double)(speed), simGrounded( &p.ps ) ? "normal landing" : "airborne/no bounce",
				(double)(sqrtf( p.ps.velocity[0] * p.ps.velocity[0] + p.ps.velocity[1] * p.ps.velocity[1] )),
				(double)(p.ps.velocity[2]) );
			return 0;
		}
		printf( "ob survey at %.0f %.0f, floor %.2f (surface %.2f)\n", (double)(x), (double)(y), (double)(touchZ), (double)(touchZ - 24.0f) );
		{
			float h;
			int reflected = 0, landed = 0, unfinished = 0;
			/* scan knobs: horizontal speed along +x (HOB needs it), a
			 * held jump key (the landing-tick press), a finer height
			 * step, and a range window */
			float speed = getenv( "PUFFLING_OB_SPEED" ) ? (float)(atof( getenv( "PUFFLING_OB_SPEED" ) )) : 0.0f;
			int jump = getenv( "PUFFLING_OB_JUMP" ) != NULL;
			float step = getenv( "PUFFLING_OB_STEP" ) ? (float)(atof( getenv( "PUFFLING_OB_STEP" ) )) : 0.25f;
			float from = getenv( "PUFFLING_OB_FROM" ) ? (float)(atof( getenv( "PUFFLING_OB_FROM" ) )) : 1.0f;
			float to = getenv( "PUFFLING_OB_TO" ) ? (float)(atof( getenv( "PUFFLING_OB_TO" ) )) : 512.0f;
			printf( "  scan %.2f..%.2f step %.2f, speed %.0f along +x, jump %d\n",
				(double)(from), (double)(to), (double)(step), (double)(speed), jump );
			for ( h = from; h <= to; h += step ) {
				simPlayer p;
				simCmd cmd;
				int t, windowHit = 0, bounced = 0;
				float bounceVz = 0.0f;
				memset( &p, 0, sizeof( p ) );
				p.ps.pm_type = PM_NORMAL;
				VectorSet( p.ps.origin, x, y, touchZ + h );
				VectorSet( p.ps.velocity, speed, 0, 0 );
				p.ps.speed = 320;
				p.ps.gravity = 800;
				p.ps.stats[STAT_HEALTH] = 100;
				memset( &cmd, 0, sizeof( cmd ) );
				cmd.up = jump ? 127 : 0;
				for ( t = 0; t < 300; t++ ) {
					float preVz = p.ps.velocity[2];
					float preSpd = sqrtf( p.ps.velocity[0] * p.ps.velocity[0]
						+ p.ps.velocity[1] * p.ps.velocity[1] );
					float spd;
					simStep( &w, &p, &cmd );
					spd = sqrtf( p.ps.velocity[0] * p.ps.velocity[0]
						+ p.ps.velocity[1] * p.ps.velocity[1] );
					if ( simGrounded( &p.ps ) && fabsf( p.ps.velocity[2] ) < 10.0f && spd <= preSpd + 40.0f ) break;
					/* the snap window: box bottom within a quarter
					 * unit of the floor, still falling, not yet
					 * grounded. The next tick's start ground trace
					 * grounds the runner with the fall velocity
					 * UNCLIPPED, and PM_WalkMove's slope redirect
					 * then reflects it: the overbounce. The VOB
					 * bounces the next tick airborne with positive
					 * vz; the HOB (falling with horizontal speed)
					 * redirects on the landing tick itself, gaining
					 * speed it never should. */
					if ( p.ps.origin[2] - touchZ < 0.25f
						&& p.ps.origin[2] - touchZ > 0.0f
						&& p.ps.velocity[2] < 0.0f )
						windowHit = 1;
					if ( !simGrounded( &p.ps ) && p.ps.velocity[2] > 0.0f && preVz <= 0.0f ) {
						bounced = 1;
						bounceVz = p.ps.velocity[2];
						break;
					}
					if ( simGrounded( &p.ps ) && preVz < -20.0f && spd > preSpd + 40.0f ) {
						bounced = 1;
						bounceVz = spd - preSpd;
						break;
					}
				}
				if ( bounced ) {
					/* the VOB reports the bounce vz; the HOB reports
					 * the landing tick's speed gain */
					printf( "  drop %6.2f: REFLECTED (%s %.2f) at z %.2f (window %d)\n",
						(double)(h), speed > 0.5f ? "HOB gain" : "VOB vz", (double)(bounceVz),
						(double)(p.ps.origin[2]), windowHit );
					reflected++;
				} else if ( simGrounded( &p.ps ) ) {
					if ( getenv( "PUFFLING_OB_TRACE" ) )
						printf( "  drop %6.2f: landing (vz %+.1f, window %d)\n",
							(double)(h), (double)(p.ps.velocity[2]), windowHit );
					landed++;
				} else
					unfinished++;
			}
			printf( "  %d reflected, %d normal landings, %d unfinished in 1..512\n",
				reflected, landed, unfinished );
		}
		return 0;
	}
	if ( !strcmp( argv[1], "trace" ) ) {
		/* one player-box trace between two origins: what a move hits.
		 * --duck at the end uses the crouched box, which is the only one
		 * that fits a 40 unit slot. */
		vec3_t a, b, mins, maxs;
		trace_t tr;
		int duck = argc > 0 && !strcmp( argv[argc - 1], "--duck" );
		if ( argc < 9 ) {
			fprintf( stderr, "trace needs x0 y0 z0 x1 y1 z1 [--duck]\n" );
			return 1;
		}
		VectorSet( mins, -15, -15, -24 );
		VectorSet( maxs, 15, 15, duck ? 16 : 32 );
		VectorSet( a, atof( argv[3] ), atof( argv[4] ), atof( argv[5] ) );
		VectorSet( b, atof( argv[6] ), atof( argv[7] ), atof( argv[8] ) );
		simTraceBox( &tr, a, b, mins, maxs, MASK_PLAYERSOLID );
		printf( "trace%s: fraction %.4f end %.2f %.2f %.2f normal %.3f %.3f %.3f startsolid %d allsolid %d\n",
			duck ? " (duck)" : "",
			(double)(tr.fraction), (double)(tr.endpos[0]), (double)(tr.endpos[1]), (double)(tr.endpos[2]),
			(double)(tr.plane.normal[0]), (double)(tr.plane.normal[1]), (double)(tr.plane.normal[2]), tr.startsolid, tr.allsolid );
		return 0;
	}
	if ( !strcmp( argv[1], "probe" ) ) {
		/* floor trace at a point: where flat tests can stand */
		vec3_t start, end, mins, maxs;
		trace_t tr;
		float x, y, z = 600.0f;
		int duck = argc > 0 && !strcmp( argv[argc - 1], "--duck" );
		if ( argc < 5 ) {
			fprintf( stderr, "probe needs x y [z] [--duck]\n" );
			return 1;
		}
		VectorSet( mins, -15, -15, -24 );
		VectorSet( maxs, 15, 15, duck ? 16 : 32 );
		x = (float)(atof( argv[3] ));
		y = (float)(atof( argv[4] ));
		if ( argc > 5 && strcmp( argv[5], "--duck" ) ) z = (float)(atof( argv[5] ));
		VectorSet( start, x, y, z );
		VectorSet( end, x, y, z - 2048 );
		simTraceBox( &tr, start, end, mins, maxs, MASK_PLAYERSOLID );
		/* a box that starts inside a brush ends wherever it leaves it:
		 * the cpm_1 "16 unit floor" at y 200 was such an end point */
		if ( tr.startsolid ) {
			printf( "probe%s %.0f %.0f: starts in solid at z %.2f, no floor read\n",
				duck ? " (duck)" : "", (double)(x), (double)(y), (double)(z) );
			return 1;
		}
		printf( "probe%s %.0f %.0f: floor z %.2f plane %.2f %.2f %.2f contents %d\n",
			duck ? " (duck)" : "", (double)(x), (double)(y), (double)(z - 2048 * tr.fraction),
			(double)(tr.plane.normal[0]), (double)(tr.plane.normal[1]), (double)(tr.plane.normal[2]),
			CM_PointContents( ( float[3] ) { x, y, z - 2048 * tr.fraction + 1.0f }, 0 ) );
		return 0;
	}
	if ( !strcmp( argv[1], "brushes" ) ) {
		/* the collision brushes under a box. The probe and platform tools
		 * answer "where can the player stand" on a 16 unit grid or with
		 * the player's own box; a ledge that fits that box exactly, or a
		 * cavity behind a wall, needs the brushes themselves. */
		vec3_t bmins, bmaxs;
		int i, j;
		if ( argc < 9 ) {
			fprintf( stderr, "brushes needs x0 y0 z0 x1 y1 z1\n" );
			return 1;
		}
		VectorSet( bmins, atof( argv[3] ), atof( argv[4] ), atof( argv[5] ) );
		VectorSet( bmaxs, atof( argv[6] ), atof( argv[7] ), atof( argv[8] ) );
		printf( "brushes overlapping %.0f..%.0f %.0f..%.0f %.0f..%.0f\n",
			(double)(bmins[0]), (double)(bmaxs[0]), (double)(bmins[1]), (double)(bmaxs[1]), (double)(bmins[2]), (double)(bmaxs[2]) );
		for ( i = 0; i < cm.numBrushes; i++ ) {
			const cbrush_t *b = &cm.brushes[i];
			if ( b->bounds[1][0] < bmins[0] || b->bounds[0][0] > bmaxs[0]
				|| b->bounds[1][1] < bmins[1] || b->bounds[0][1] > bmaxs[1]
				|| b->bounds[1][2] < bmins[2] || b->bounds[0][2] > bmaxs[2] )
				continue;
			printf( "brush %4d contents %08x bounds %.1f..%.1f %.1f..%.1f %.1f..%.1f\n",
				i, ( unsigned int )b->contents,
				(double)(b->bounds[0][0]), (double)(b->bounds[1][0]), (double)(b->bounds[0][1]), (double)(b->bounds[1][1]),
				(double)(b->bounds[0][2]), (double)(b->bounds[1][2]) );
			for ( j = 0; j < b->numsides; j++ ) {
				const cplane_t *p = b->sides[j].plane;
				printf( "   %-30s n %6.3f %6.3f %6.3f d %9.2f\n",
					cm.shaders[b->sides[j].shaderNum].shader,
					(double)(p->normal[0]), (double)(p->normal[1]), (double)(p->normal[2]), (double)(p->dist) );
			}
		}
		return 0;
	}
	if ( !strcmp( argv[1], "flat" ) ) {
		beamCfg cfg;
		int i;
		struct { const char *name; baselineKind kind; } bases[] = {
			{ "walk", BASE_WALK },
			{ "hop", BASE_HOP },
			{ "fixed strafe", BASE_FIXED_STRAFE },
			{ "analytic", BASE_ANALYTIC },
		};
		memset( &cfg, 0, sizeof( cfg ) );
		cfg.beamWidth = 48;
		cfg.totalTicks = 250;
		cfg.startX = -600.0f;
		cfg.startY = 3900.0f;
		cfg.startZ = 80.0f;
		cfg.startYaw = 90.0f;
		VectorSet( cfg.dir, 0, 1, 0 );
		cfg.outPlan = "build/plans/flat-beam.tas";
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--ticks" ) && i + 1 < argc ) cfg.totalTicks = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--beam" ) && i + 1 < argc ) cfg.beamWidth = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--x" ) && i + 1 < argc ) cfg.startX = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--y" ) && i + 1 < argc ) cfg.startY = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--z" ) && i + 1 < argc ) cfg.startZ = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--yaw" ) && i + 1 < argc ) cfg.startYaw = (float)(atof( argv[++i] ));
		}
		printf( "flat test: %d ticks from %.0f %.0f facing %.0f\n",
			cfg.totalTicks, (double)(cfg.startX), (double)(cfg.startY), (double)(cfg.startYaw) );
		for ( i = 0; i < 4; i++ ) {
			plan base;
			memset( &base, 0, sizeof( base ) );
			printf( "%s:\n", bases[i].name );
			searchBaseline( &w, bases[i].kind, &cfg, &base );
			planFree( &base );
		}
		{
			plan out;
			memset( &out, 0, sizeof( out ) );
			printf( "beam:\n" );
			searchBeam( &w, &cfg, &out );
			planWrite( &out, cfg.outPlan );
			printf( "wrote %s\n", cfg.outPlan );
			planFree( &out );
		}
		return 0;
	}
	if ( !strcmp( argv[1], "course" ) ) {
		beamCfg cfg;
		plan out;
		int i, ms, step = 8;
		FILE *refs;
		char line[128];
		float ( *gatePts )[2];
		int gateCount = 0;

		memset( &cfg, 0, sizeof( cfg ) );
		cfg.beamWidth = 64;
		cfg.totalTicks = 2000;
		cfg.startX = 0; cfg.startY = 0; cfg.startZ = 32; cfg.startYaw = 90;
		VectorSet( cfg.dir, 0, 1, 0 );
		cfg.spawnAtWorldStart = qtrue;
		cfg.outPlan = "build/plans/course-beam.tas";
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--ticks" ) && i + 1 < argc ) cfg.totalTicks = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--beam" ) && i + 1 < argc ) cfg.beamWidth = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--refs" ) && i + 1 < argc ) cfg.outPlan = argv[++i];
			else if ( !strcmp( argv[i], "--step" ) && i + 1 < argc ) step = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) cfg.outPlan = argv[++i];
		}

		refs = fopen( "build/data/stone-halls-refs.txt", "r" );
		if ( !refs ) {
			fprintf( stderr, "puffling: cannot open build/data/stone-halls-refs.txt\n" );
			return 1;
		}
		gatePts = malloc( 512 * sizeof( *gatePts ) );
		{
			int seen = 0;
			while ( fgets( line, sizeof( line ), refs ) ) {
				float x, y;
				if ( sscanf( line, "%f %f", &x, &y ) != 2 ) continue;
				if ( seen++ % step ) continue;
				if ( gateCount >= 512 ) break;
				gatePts[gateCount][0] = x;
				gatePts[gateCount][1] = y;
				gateCount++;
			}
		}
		fclose( refs );
		cfg.gates = gatePts;
		cfg.gateCount = gateCount;
		printf( "course beam: %d gates (every %d refs), %d ticks, width %d\n",
			gateCount, step, cfg.totalTicks, cfg.beamWidth );

		memset( &out, 0, sizeof( out ) );
		ms = searchCourse( &w, &cfg, &out );
		planWrite( &out, cfg.outPlan );
		printf( "run %d ms, wrote %s\n", ms, cfg.outPlan );
		free( gatePts );
		planFree( &out );
		return ms >= 0 ? 0 : 1;
	}
	if ( !strcmp( argv[1], "floors" ) ) {
		float z[8];
		int n, i;
		if ( argc < 5 ) {
			fprintf( stderr, "floors needs x y\n" );
			return 1;
		}
		n = rulerFloorsAt( &w, (float)(atof( argv[3] )), (float)(atof( argv[4] )), z, 8 );
		printf( "floors:" );
		for ( i = 0; i < n; i++ ) printf( " %.0f", (double)(z[i]) );
		printf( "\n" );
		return 0;
	}
	if ( !strcmp( argv[1], "sweep" ) ) {
		/* floor levels over a rectangle, one BSP load: map reading for
		 * obstacle complexes the point probes cannot resolve */
		float x0, x1, y0, y1, dx, dy, z[8];
		int nx, ny, ix, iy, n, i;
		if ( argc < 8 ) {
			fprintf( stderr, "sweep needs x0 x1 y0 y1 dx dy\n" );
			return 1;
		}
		x0 = (float)(atof( argv[3] )); x1 = (float)(atof( argv[4] ));
		y0 = (float)(atof( argv[5] )); y1 = (float)(atof( argv[6] ));
		dx = (float)(atof( argv[7] )); dy = (float)(atof( argv[8] ));
		nx = ( int )( ( x1 - x0 ) / dx ) + 1;
		ny = ( int )( ( y1 - y0 ) / dy ) + 1;
		for ( iy = 0; iy < ny; iy++ ) {
			for ( ix = 0; ix < nx; ix++ ) {
				float x = x0 + (float)(ix) * dx, y = y0 + (float)(iy) * dy;
				n = rulerFloorsAt( &w, x, y, z, 8 );
				printf( "%.0f %.0f:", (double)(x), (double)(y) );
				for ( i = 0; i < n; i++ ) printf( " %.0f", (double)(z[i]) );
				printf( "\n" );
			}
		}
		return 0;
	}
	if ( !strcmp( argv[1], "view" ) ) {
		viewOptions o;
		int i;
		memset( &o, 0, sizeof( o ) );
		o.scale = 8; o.grid = 1024; o.slabStep = 16; o.zmin = -1e9f; o.zmax = 1e9f;
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--top" ) && i + 1 < argc ) o.top = argv[++i];
			else if ( !strcmp( argv[i], "--side" ) && i + 1 < argc ) o.side = argv[++i];
			else if ( !strcmp( argv[i], "--axis" ) && i + 1 < argc ) o.sideAxis = argv[++i][0] == 'y';
			else if ( !strcmp( argv[i], "--slab" ) && i + 2 < argc ) {
				o.hasSlab = 1;
				o.slab[0] = (float)(atof( argv[i + 1] )); o.slab[1] = (float)(atof( argv[i + 2] ));
				i += 2;
			}
			else if ( !strcmp( argv[i], "--ruler" ) && i + 1 < argc ) o.ruler = argv[++i];
			else if ( !strcmp( argv[i], "--csv" ) && i + 1 < argc ) o.csv = argv[++i];
			else if ( !strcmp( argv[i], "--scale" ) && i + 1 < argc ) o.scale = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--grid" ) && i + 1 < argc ) o.grid = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--zmin" ) && i + 1 < argc ) o.zmin = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--zmax" ) && i + 1 < argc ) o.zmax = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--box" ) && i + 4 < argc ) {
				o.hasBox = 1;
				o.box[0] = (float)(atof( argv[i + 1] )); o.box[1] = (float)(atof( argv[i + 2] ));
				o.box[2] = (float)(atof( argv[i + 3] )); o.box[3] = (float)(atof( argv[i + 4] ));
				i += 4;
			} else {
				fprintf( stderr, "view: unknown option %s\n", argv[i] );
				return 1;
			}
		}
		if ( !o.top && !o.side ) {
			fprintf( stderr, "view needs --top FILE.png and/or --side FILE.png\n" );
			return 1;
		}
		return viewRender( &w, &o );
	}
	if ( !strcmp( argv[1], "nav" ) ) {
		navParams np;
		navGraph *g;
		const char *out = NULL, *field[2] = { NULL, NULL };
		float zmin = -1e9f, zmax = 1e9f, from[3];
		int hasFrom = 0, build = 0;
		int i, rc = 0;
		navDefaults( &np );
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) out = argv[++i];
			else if ( !strcmp( argv[i], "--build" ) ) build = 1;
			else if ( !strcmp( argv[i], "--field0" ) && i + 1 < argc ) field[0] = argv[++i];
			else if ( !strcmp( argv[i], "--field1" ) && i + 1 < argc ) field[1] = argv[++i];
			else if ( !strcmp( argv[i], "--from" ) && i + 3 < argc ) {
				from[0] = (float)(atof( argv[++i] ));
				from[1] = (float)(atof( argv[++i] ));
				from[2] = (float)(atof( argv[++i] ));
				hasFrom = 1;
			}
			else if ( !strcmp( argv[i], "--zmin" ) && i + 1 < argc ) zmin = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--zmax" ) && i + 1 < argc ) zmax = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--cell" ) && i + 1 < argc ) np.cellSize = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--max-gap-speed" ) && i + 1 < argc ) np.maxGapSpeed = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--max-launch-speed" ) && i + 1 < argc ) np.maxLaunchSpeed = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--pads" ) ) np.pads = qtrue;
			else if ( !strcmp( argv[i], "--no-hurt" ) ) np.nohurt = qtrue;
			else if ( !strcmp( argv[i], "--movers" ) ) np.movers = qtrue;
			else if ( !strcmp( argv[i], "--threads" ) && i + 1 < argc ) np.threads = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--apex" ) && i + 1 < argc ) {
				i++;
				np.jumpApex = !strcmp( argv[i], "measured" ) ? 0.0f : (float)(atof( argv[i] ));
			}
			else if ( !strcmp( argv[i], "--gravity" ) && i + 1 < argc ) i++;
			else {
				fprintf( stderr, "nav: unknown option %s\n", argv[i] );
				return 1;
			}
		}
		if ( build ) {
			g = navBuild( &w, argv[2], &np );
			if ( !g ) return 1;
			if ( navSolve( g, &w ) < 1 ) rc = 1;
			if ( navCacheWrite( g, &w, argv[2], &np ) != 0 ) rc = 1;
		} else {
			g = navOpen( &w, argv[2], &np );
			if ( !g ) return 1;
			if ( navLegs( g ) < 1 ) rc = 1;
		}
		navDebugEdges( g, &w );
		navDebugComponent( g, &w );
		for ( i = 0; i < 2; i++ )
			if ( field[i] && navWriteFieldPng( g, i, field[i], zmin, zmax ) ) rc = 1;
		if ( out && navWriteRuler( g, &w, out, hasFrom ? from : NULL ) < 0 ) rc = 1;
		navFree( g );
		return rc;
	}
	if ( !strcmp( argv[1], "ruler" ) ) {
		const char *outPath = "build/plans/ruler.txt", *rawPath = NULL, *fromPlan = NULL;
		int i, loose = 0, sampleMs = 64, withSpawn = 0;
		if ( argc < 3 ) {
			fprintf( stderr, "ruler needs the bsp\n" );
			return 1;
		}
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) outPath = argv[++i];
			else if ( !strcmp( argv[i], "--raw-out" ) && i + 1 < argc ) rawPath = argv[++i];
			else if ( !strcmp( argv[i], "--loose" ) ) loose = 1;
			else if ( !strcmp( argv[i], "--from-plan" ) && i + 1 < argc ) fromPlan = argv[++i];
			else if ( !strcmp( argv[i], "--sample-ms" ) && i + 1 < argc ) sampleMs = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--with-spawn" ) ) withSpawn = 1;
			else {
				fprintf( stderr, "ruler: unknown option %s\n", argv[i] );
				return 2;
			}
		}
		if ( fromPlan )
			return rulerFromPlan( &w, fromPlan, outPath, sampleMs, withSpawn ) == 0 ? 0 : 1;
		return rulerGenerate( &w, outPath, 48.0f, rawPath, loose ) == 0 ? 0 : 1;
	}
	if ( !strcmp( argv[1], "lattice" ) ) {
		plan out;
		int i, ms;
		latticeCfg cfg;
		const char *ruler = "build/data/stone-halls-refs.txt", *outPath = "build/plans/lattice.tas";
		if ( argc < 3 ) {
			fprintf( stderr, "lattice needs the bsp\n" );
			return 1;
		}
		latticeDefaults( &cfg );
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--ruler" ) && i + 1 < argc ) ruler = argv[++i];
			else if ( !strcmp( argv[i], "--time" ) && i + 1 < argc ) cfg.seconds = atof( argv[++i] );
			else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) outPath = argv[++i];
			else if ( !strcmp( argv[i], "--no-prestart" ) ) cfg.prestart = qfalse;
			else if ( !strcmp( argv[i], "--fan" ) ) cfg.windupFan = qtrue;
			else if ( !strcmp( argv[i], "--corner-windup" ) ) cfg.cornerWindup = qtrue;
			else if ( !strcmp( argv[i], "--snap-margin" ) && i + 1 < argc ) simSnapMargin = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--windup" ) && i + 1 < argc ) cfg.windup = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--prefix" ) && i + 1 < argc ) cfg.prefix = argv[++i];
			else if ( !strcmp( argv[i], "--cut-from" ) && i + 1 < argc ) cfg.cutFrom = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--cut-step" ) && i + 1 < argc ) cfg.cutStep = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--cut-tick" ) && i + 1 < argc ) cfg.cutTick = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--cut-offset" ) && i + 1 < argc ) cfg.cutOffset = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--cut-air" ) ) cfg.cutAir = qtrue;
			else if ( !strcmp( argv[i], "--first-jump" ) ) cfg.firstJump = qtrue;
			else if ( !strcmp( argv[i], "--crashjunk" ) ) cfg.crashJunk = qtrue;
			else if ( !strcmp( argv[i], "--crash-price" ) && i + 1 < argc ) cfg.crashPrice = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--crash-loss" ) && i + 1 < argc ) cfg.crashLossPrice = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--skims" ) ) cfg.skimModes = qtrue;
			else if ( !strcmp( argv[i], "--coarse" ) && i + 1 < argc ) cfg.coarse = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--max-launch-speed" ) && i + 1 < argc ) cfg.maxLaunchSpeed = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--pads" ) ) cfg.pads = qtrue;
			else if ( !strcmp( argv[i], "--no-nav" ) ) cfg.noNav = qtrue;
			else if ( !strcmp( argv[i], "--max-cross" ) && i + 1 < argc ) cfg.maxCross = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--goal-box" ) && i + 6 < argc ) {
				int k;
				cfg.hasGoal = qtrue;
				for ( k = 0; k < 6; k++ ) cfg.goalBox[k] = (float)(atof( argv[++i] ));
			}
			else if ( !strcmp( argv[i], "--goal-rl" ) ) cfg.goalNeedsRL = qtrue;
			else if ( !strcmp( argv[i], "--goal-ammo" ) && i + 1 < argc ) cfg.goalAmmo = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--goal-health" ) && i + 1 < argc ) cfg.goalHealth = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--goal-speed" ) && i + 1 < argc ) cfg.goalSpeed = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--stall" ) && i + 1 < argc ) cfg.stallSeconds = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--fan-speed" ) && i + 1 < argc ) cfg.fanSpeed = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--windup-loop" ) && i + 1 < argc ) {
				/* "x,y;x,y;...": the gates the windup laps before the line */
				const char *s = argv[++i];
				cfg.windupLoopCount = 0;
				while ( *s && cfg.windupLoopCount < 16 ) {
					float gx, gy;
					int used = 0;
					if ( sscanf( s, "%f,%f%n", &gx, &gy, &used ) != 2 ) {
						fprintf( stderr, "lattice: --windup-loop wants x,y;x,y;...\n" );
						return 1;
					}
					cfg.windupLoop[cfg.windupLoopCount][0] = gx;
					cfg.windupLoop[cfg.windupLoopCount][1] = gy;
					cfg.windupLoopCount++;
					s += used;
					if ( *s == ';' ) s++;
				}
			}
			else if ( !strcmp( argv[i], "--windup-ticks" ) && i + 1 < argc ) cfg.windupLoopTicks = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--windup-width" ) && i + 1 < argc ) cfg.windupLoopWidth = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--windup-bands" ) && i + 1 < argc ) cfg.windupLoopBands = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--windup-to" ) && i + 2 < argc ) {
				cfg.hasWindupTo = qtrue;
				cfg.windupTo[0] = (float)(atof( argv[++i] ));
				cfg.windupTo[1] = (float)(atof( argv[++i] ));
			}
			else if ( !strcmp( argv[i], "--weight" ) && i + 1 < argc ) cfg.weight = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--epsilon" ) && i + 1 < argc ) cfg.weight = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--h-speed" ) && i + 1 < argc ) {
				/* the last --h-speed wins, so a script's default can be overridden */
				if ( !strcmp( argv[++i], "auto" ) ) cfg.hSpeedAuto = qtrue;
				else { cfg.hSpeed = (float)(atof( argv[i] )); cfg.hSpeedAuto = qfalse; }
			}
			else if ( !strcmp( argv[i], "--record-ms" ) && i + 1 < argc ) cfg.recordMs = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--archive" ) && i + 1 < argc ) {
				static char archBuf[512];
				if ( !strcmp( argv[++i], "auto" ) ) {
					archiveDefaultPath( &w, archBuf, sizeof( archBuf ) );
					cfg.archivePath = archBuf;
				} else cfg.archivePath = argv[i];
			}
			else if ( !strcmp( argv[i], "--merge-pos" ) && i + 1 < argc ) cfg.mergePos = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--merge-vel" ) && i + 1 < argc ) cfg.mergeVel = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--sides" ) ) cfg.sides = qtrue;
			else if ( !strcmp( argv[i], "--bucket" ) && i + 1 < argc ) cfg.bucket = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--mid-bucket" ) && i + 1 < argc ) cfg.midBucket = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--end-band" ) && i + 1 < argc ) cfg.endBand = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--max-hops" ) && i + 1 < argc ) cfg.maxHops = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--jump-modes" ) ) cfg.jumpModes = qtrue;
			else if ( !strcmp( argv[i], "--reopt" ) ) cfg.reopt = qtrue;
			else if ( !strcmp( argv[i], "--no-reopt" ) ) cfg.reopt = qfalse;
			else if ( !strcmp( argv[i], "--max-states" ) && i + 1 < argc ) cfg.maxStates = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--headings" ) && i + 1 < argc ) cfg.headings = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--heading-range" ) && i + 1 < argc ) cfg.headingRange = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--tick-cap" ) && i + 1 < argc ) cfg.tickCap = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--walk-hop" ) && i + 1 < argc ) cfg.walkHop = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--look" ) && i + 1 < argc ) cfg.look = (float)(atof( argv[++i] ));
			else {
				/* an ignored flag silently changes the search: --no-nav
				 * was accepted this way and every run used the field */
				fprintf( stderr, "lattice: unknown option %s\n", argv[i] );
				return 2;
			}
		}
		memset( &out, 0, sizeof( out ) );
		{
			static char hopsPath[4096];
			snprintf( hopsPath, sizeof( hopsPath ), "%s.hops", outPath );
			cfg.hopsOut = hopsPath;
			cfg.rulerPath = ruler;
		}
		ms = runLattice( &w, ruler, &cfg, &out );
		{
			/* --h-speed auto: the h-speed must stay above every state
			 * the search makes, or the estimate is pessimistic exactly
			 * where the run is fastest. Rerun above the fastest seen
			 * until none outruns it; the search is deterministic, so
			 * each pass is a fair comparison. */
			int pass;
			for ( pass = 0; cfg.hSpeedAuto && pass < 4 && latticeSpeedSeen > latticeSpeedUsed; pass++ ) {
				float next = ceilf( latticeSpeedSeen * 1.1f / 100.0f ) * 100.0f;
				printf( "lattice: a state reached %.0f ups over h-speed %.0f; searching again at %.0f\n",
					(double)(latticeSpeedSeen), (double)(latticeSpeedUsed), (double)(next) );
				cfg.hSpeed = next;
				planFree( &out );
				memset( &out, 0, sizeof( out ) );
				ms = runLattice( &w, ruler, &cfg, &out );
			}
			printf( "lattice: fastest state %.0f ups, h-speed %.0f\n",
				(double)(latticeSpeedSeen), (double)(latticeSpeedUsed) );
			if ( latticeSpeedSeen > latticeSpeedUsed )
				printf( "lattice: the h-speed is under the search's own speed; use --h-speed auto or at least %.0f\n",
					(double)(ceilf( latticeSpeedSeen * 1.1f / 100.0f ) * 100.0f) );
		}
		if ( ms >= 0 ) {
			/* round-trip floats: planWrite's 4-decimal yaw can cross a
			 * 16-bit view angle, and the continuous strafe yaws then
			 * replay a different run than the search found */
			planWriteExact( &out, outPath );
			if ( out.count ) printf( "wrote %s (%d rows)\n", outPath, out.count );
		}
		planFree( &out );
		return ms >= 0 ? 0 : 1;
	}
	if ( !strcmp( argv[1], "optim" ) ) {
		/* bxt-rs-style hill climbing over a lattice plan's hop list */
		optimCfg cfg;
		const char *planPath = NULL, *hopsPath = NULL, *outPath = NULL;
		static char hopsBuf[4096], outBuf[4096];
		int i, ms;
		optimDefaults( &cfg );
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--plan" ) && i + 1 < argc ) planPath = argv[++i];
			else if ( !strcmp( argv[i], "--hops" ) && i + 1 < argc ) hopsPath = argv[++i];
			else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) outPath = argv[++i];
			else if ( !strcmp( argv[i], "--time" ) && i + 1 < argc ) cfg.seconds = atof( argv[++i] );
			else if ( !strcmp( argv[i], "--rounds" ) && i + 1 < argc ) cfg.maxRounds = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--batch" ) && i + 1 < argc ) cfg.batch = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--seed" ) && i + 1 < argc ) cfg.seed = ( unsigned )strtoul( argv[++i], NULL, 10 );
			else if ( !strcmp( argv[i], "--from-hop" ) && i + 1 < argc ) cfg.fromHop = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--to-hop" ) && i + 1 < argc ) cfg.toHop = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--min-health" ) && i + 1 < argc ) cfg.minHealth = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--goal-speed" ) && i + 1 < argc ) cfg.goalSpeed = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--goal-health" ) && i + 1 < argc ) cfg.goalHealth = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--skim" ) ) cfg.skim = qtrue;
			else if ( !strcmp( argv[i], "--to-teleport" ) ) cfg.toTeleport = qtrue;
			else if ( !strcmp( argv[i], "--goal-ammo" ) && i + 1 < argc ) cfg.goalAmmo = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--max-drop" ) && i + 1 < argc ) cfg.maxDrop = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--floor-depth" ) && i + 1 < argc ) cfg.floorDepth = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--at-tick" ) && i + 1 < argc ) cfg.atTick = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--max-cross" ) && i + 1 < argc ) cfg.maxCross = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--goal-box" ) && i + 6 < argc ) {
				int b;
				for ( b = 0; b < 6; b++ ) cfg.goalBox[b] = (float)(atof( argv[++i] ));
				cfg.hasGoal = qtrue;
			}
			else {
				fprintf( stderr, "optim: unknown option %s\n", argv[i] );
				return 2;
			}
		}
		if ( !planPath ) {
			fprintf( stderr, "optim needs --plan\n" );
			return 2;
		}
		if ( !hopsPath ) {
			snprintf( hopsBuf, sizeof( hopsBuf ), "%s.hops", planPath );
			hopsPath = hopsBuf;
		}
		if ( !outPath ) {
			snprintf( outBuf, sizeof( outBuf ), "%s.optim.tas", planPath );
			outPath = outBuf;
		}
		ms = runOptim( &w, planPath, hopsPath, outPath, &cfg );
		return ms >= 0 ? 0 : 1;
	}
	if ( !strcmp( argv[1], "tbeam" ) ) {
		/* the tick beam from the spawn, windup included */
		tbeamCfg cfg;
		refPoint *refs = NULL;
		const char *ruler = NULL, *outPath = "build/plans/tbeam.tas";
		navParams np;
		navGraph *nav;
		simPlayer start, end;
		plan out;
		int ms, i, prefixTicks = 0, windupCross = 0, spawnSet = 0, spawnStarted = 0, spawnJump = 0, spawnSteps = 0;
		float windupGate[3] = { 0.0f, 0.0f, 0.0f };
		vec3_t spawnOrigin = { 0, 0, 0 }, spawnVelocity = { 0, 0, 0 };
		float spawnYaw = 0.0f;
		const char *prefixPath = NULL;
		memset( &cfg, 0, sizeof( cfg ) );
		cfg.w = &w;
		cfg.width = 2048;
		cfg.maxTicks = 3000;
		cfg.k = 200000.0f;
		/* the best measured full-course settings (Stone Halls 15.416 s
		 * in the simulator): the sliding lookahead and the ruler heading
		 * term with its dead zone after the start line; before it, the
		 * wall sweep with the turn allowance prices the windup */
		cfg.lookSeconds = 1.0f;
		cfg.turnAccel = 320.0f;
		cfg.aheadSeconds = 0.5f;
		cfg.aheadSteps = 6;
		cfg.aimUnits = 800.0f;
		cfg.aimWeight = 0.5f;
		cfg.pressTicks = 1;
		cfg.aimDeadzone = 15.0f;
		cfg.crossWeight = 0.0f;
		cfg.crossDeadzone = 0.0f;
		cfg.rejectHurt = 0;
		cfg.windupXMin = -1e9f;
		cfg.windupXMax = 1e9f;
		cfg.threads = 8;
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--ruler" ) && i + 1 < argc ) ruler = argv[++i];
			else if ( !strcmp( argv[i], "--width" ) && i + 1 < argc ) cfg.width = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--ticks" ) && i + 1 < argc ) cfg.maxTicks = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--end-arc" ) && i + 1 < argc ) cfg.endArc = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--k" ) && i + 1 < argc ) cfg.k = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--look" ) && i + 1 < argc ) cfg.lookSeconds = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--turn" ) && i + 1 < argc ) cfg.turnAccel = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--ahead" ) && i + 1 < argc ) cfg.aheadSeconds = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--ahead-steps" ) && i + 1 < argc ) cfg.aheadSteps = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--aim" ) && i + 1 < argc ) cfg.aimUnits = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--prefix" ) && i + 1 < argc ) prefixPath = argv[++i];
			else if ( !strcmp( argv[i], "--prefix-ticks" ) && i + 1 < argc ) prefixTicks = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--windup-pool" ) && i + 1 < argc ) cfg.windupPool = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--windup-grounded" ) ) cfg.windupGrounded = 1;
			else if ( !strcmp( argv[i], "--windup-xmin" ) && i + 1 < argc ) cfg.windupXMin = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--windup-xmax" ) && i + 1 < argc ) cfg.windupXMax = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--end-speed-bonus" ) && i + 1 < argc ) cfg.endSpeedBonus = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--dump-arc" ) && i + 3 < argc ) {
				cfg.dumpArc = (float)(atof( argv[++i] ));
				cfg.dumpCount = atoi( argv[++i] );
				cfg.dumpDir = argv[++i];
			}
			else if ( !strcmp( argv[i], "--windup-cross" ) && i + 3 < argc ) {
				windupCross = 1;
				windupGate[0] = (float)(atof( argv[++i] ));
				windupGate[1] = (float)(atof( argv[++i] ));
				windupGate[2] = (float)(atof( argv[++i] ));
			}
			else if ( !strcmp( argv[i], "--aim-weight" ) && i + 1 < argc ) cfg.aimWeight = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--aim-deadzone" ) && i + 1 < argc ) cfg.aimDeadzone = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--cross-weight" ) && i + 1 < argc ) cfg.crossWeight = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--cross-deadzone" ) && i + 1 < argc ) cfg.crossDeadzone = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--reject-hurt" ) ) cfg.rejectHurt = 1;
			else if ( !strcmp( argv[i], "--press" ) && i + 1 < argc ) cfg.pressTicks = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--threads" ) && i + 1 < argc ) cfg.threads = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--snap-margin" ) && i + 1 < argc ) simSnapMargin = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--spawn" ) && i + 4 < argc ) {
				spawnSet = 1;
				spawnOrigin[0] = (float)(atof( argv[++i] ));
				spawnOrigin[1] = (float)(atof( argv[++i] ));
				spawnOrigin[2] = (float)(atof( argv[++i] ));
				spawnYaw = (float)(atof( argv[++i] ));
			}
			else if ( !strcmp( argv[i], "--spawn-vel" ) && i + 3 < argc ) {
				spawnVelocity[0] = (float)(atof( argv[++i] ));
				spawnVelocity[1] = (float)(atof( argv[++i] ));
				spawnVelocity[2] = (float)(atof( argv[++i] ));
			}
			else if ( !strcmp( argv[i], "--spawn-started" ) && i + 1 < argc ) {
				/* a frontier or demo state past the start line: the timer
				 * is already running, so the beam can reach the finish */
				spawnStarted = 1;
				spawnSteps = atoi( argv[++i] );
			}
			else if ( !strcmp( argv[i], "--spawn-jump" ) && i + 1 < argc ) spawnJump = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) outPath = argv[++i];
		}
		if ( !ruler ) {
			fprintf( stderr, "tbeam needs --ruler\n" );
			return 1;
		}
		cfg.refCount = stitchLoadLine( ruler, &w, &refs );
		if ( cfg.refCount <= 0 ) return 1;
		cfg.refs = refs;
		cfg.arc = stitchBuildArc( refs, cfg.refCount );
		navDefaults( &np );
		nav = navOpen( &w, w.name, &np );
		if ( nav && navLegs( nav ) >= 2 ) {
			cfg.nav = nav;
			if ( w.hasStart ) {
				float center[3] = { ( w.startMins[0] + w.startMaxs[0] ) * 0.5f,
					( w.startMins[1] + w.startMaxs[1] ) * 0.5f, ( w.startMins[2] + w.startMaxs[2] ) * 0.5f };
				float c = navCostToGo( nav, 1, center );
				if ( c > 0.0f ) cfg.leg1Start = c;
			}
		}
		if ( spawnSet ) {
			simPlacePlayer( &w, &start, spawnOrigin, spawnYaw );
			VectorCopy( spawnVelocity, start.ps.velocity );
			start.ps.stats[SIM_STAT_JUMPTIME] = spawnJump;
			start.steps = spawnSteps;
			start.ps.commandTime = spawnSteps * simStepMs;
			if ( spawnStarted ) {
				start.started = qtrue;
				start.startStep = spawnSteps;
			}
		} else {
			simInitPlayer( &w, &start );
		}
		memset( &out, 0, sizeof( out ) );
		if ( prefixPath ) {
			/* resume from the first prefixTicks commands of a plan, so a
			 * stretch can be searched again with other settings */
			plan pp = planParse( prefixPath );
			int r, k, done = 0;
			for ( r = 0; r < pp.count && done < prefixTicks; r++ ) {
				for ( k = 0; k < pp.rows[r].ticks && done < prefixTicks; k++, done++ ) {
					simCmd cmd;
					planRowCmd( &pp.rows[r], k, &cmd );
					simStep( &w, &start, &cmd );
					planPush( &out, 1, cmd.forward, cmd.right, cmd.up, cmd.yaw, cmd.pitch, cmd.attack );
				}
			}
			planFree( &pp );
			printf( "tbeam: resumed after %d prefix ticks at %.0f %.0f\n", done, (double)(start.ps.origin[0]), (double)(start.ps.origin[1]) );
		} else if ( windupCross ) {
			/* the beam's own windup is scored per tick like the rest of
			 * the run, so it crosses early and slow (Stone Halls: 408
			 * ups, grounded). This hands the beam the crossing windup
			 * with the most velocity along a heading, through a gate */
			float a = windupGate[2] * ( float )M_PI / 180.0f;
			if ( searchWindupCross( &w, windupGate[0], windupGate[1], cosf( a ), sinf( a ),
				256, 250, &out, &start ) <= 0 ) {
				fprintf( stderr, "tbeam: no windup crosses through the gate\n" );
				return 1;
			}
		}
		ms = tbeamRun( &cfg, &start, &out, &end );
		if ( ms >= 0 ) {
			planWrite( &out, outPath );
			printf( "wrote %s (%d rows)\n", outPath, out.count );
		}
		planFree( &out );
		if ( nav ) navFree( nav );
		return ms >= 0 ? 0 : 1;
	}
	if ( !strcmp( argv[1], "hops" ) ) {
		plan out;
		int i, ms, cap = 256, headings = 7;
		float look = 420.0f;
		const char *ruler = "build/data/stone-halls-refs.txt", *outPath = "build/plans/hops.tas";
		if ( argc < 3 ) {
			fprintf( stderr, "hops needs the bsp\n" );
			return 1;
		}
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--cap" ) && i + 1 < argc ) cap = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--look" ) && i + 1 < argc ) look = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--headings" ) && i + 1 < argc ) headings = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--ruler" ) && i + 1 < argc ) ruler = argv[++i];
			else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) outPath = argv[++i];
		}
		memset( &out, 0, sizeof( out ) );
		ms = searchHops( &w, ruler, cap, look, headings, &out );
		if ( ms >= 0 ) planWrite( &out, outPath );
		if ( out.count ) printf( "wrote %s (%d rows)\n", outPath, out.count );
		planFree( &out );
		return ms >= 0 ? 0 : 1;
	}
	if ( !strcmp( argv[1], "dpkey" ) ) {
		/* puffling dpkey <bsp> <ruler> x y z vx vy vz grounded jumptime [height]
		 * the DP merge key of one placed state, for the key tests */
		simPlayer p;
		refPoint *refs = NULL;
		float *arc;
		vec3_t o;
		int n, height = argc > 12 && argv[12][0] != '-' ? atoi( argv[12] ) : -1;
		if ( argc < 12 ) {
			fprintf( stderr, "dpkey needs ruler x y z vx vy vz grounded jumptime [height]\n" );
			return 1;
		}
		n = stitchLoadLine( argv[3], &w, &refs );
		if ( n <= 0 ) {
			fprintf( stderr, "dpkey: cannot load %s\n", argv[3] );
			return 1;
		}
		arc = stitchBuildArc( refs, n );
		VectorSet( o, atof( argv[4] ), atof( argv[5] ), atof( argv[6] ) );
		simPlacePlayer( &w, &p, o, 0.0f );
		VectorSet( p.ps.velocity, atof( argv[7] ), atof( argv[8] ), atof( argv[9] ) );
		p.ps.groundEntityNum = atoi( argv[10] ) ? ENTITYNUM_WORLD : ENTITYNUM_NONE;
		p.ps.stats[SIM_STAT_JUMPTIME] = atoi( argv[11] );
		printf( "dpkey %lld\n", dpStateKey( &w, &p, refs, arc, n, height ) );
		free( refs );
		free( arc );
		return 0;
	}
	if ( !strcmp( argv[1], "dp" ) ) {
		plan out;
		int i, ms, ticks = 2400, cap = 512, threads = 8, diverse = 0, fine = 0;
		float speedW = 0.2f;
		const char *outPath = "build/plans/dp.tas";
		const char *ruler = "build/data/stone-halls-refs.txt";
		if ( argc < 3 ) {
			fprintf( stderr, "dp needs the bsp\n" );
			return 1;
		}
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--ticks" ) && i + 1 < argc ) ticks = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--cap" ) && i + 1 < argc ) cap = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--threads" ) && i + 1 < argc ) threads = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--speedw" ) && i + 1 < argc ) speedW = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--diverse" ) ) diverse = 1;
			else if ( !strcmp( argv[i], "--fine" ) ) fine = 1;
			else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) outPath = argv[++i];
			else if ( !strcmp( argv[i], "--ruler" ) && i + 1 < argc ) ruler = argv[++i];
		}
		memset( &out, 0, sizeof( out ) );
		ms = searchDP( &w, ruler, ticks, cap, threads, speedW, diverse, fine, &out );
		if ( ms >= 0 ) planWrite( &out, outPath );
		if ( out.count ) printf( "wrote %s (%d rows)\n", outPath, out.count );
		planFree( &out );
		return ms >= 0 ? 0 : 1;
	}
	if ( !strcmp( argv[1], "prestart" ) ) {
		plan out;
		int i, ms, beam = 96, ticks = 150;
		float apex = 0.0f, gate = 80.0f;
		const char *outPath = "build/plans/prestart.tas";
		if ( argc < 3 ) {
			fprintf( stderr, "prestart needs the bsp\n" );
			return 1;
		}
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--beam" ) && i + 1 < argc ) beam = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--ticks" ) && i + 1 < argc ) ticks = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--apex" ) && i + 1 < argc ) apex = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--gate" ) && i + 1 < argc ) gate = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) outPath = argv[++i];
		}
		memset( &out, 0, sizeof( out ) );
		ms = prestartRun( &w, "build/data/stone-halls-refs.txt", beam, ticks, apex, gate, &out );
		planWrite( &out, outPath );
		printf( "run %d ms, wrote %s (%d rows)\n", ms, outPath, out.count );
		planFree( &out );
		return ms >= 0 ? 0 : 1;
	}
	if ( !strcmp( argv[1], "stitch" ) ) {
		stitchCfg cfg;
		plan out;
		simPlayer entry;
		int i, ms, fromSet = 0, fromPre = 0, fromStateSet = 0, entryReady = 0;
		vec3_t fromOrigin = { 0, 0, 0 }, fromVelocity = { 0, 0, 0 };
		float fromYaw = 0;
		int fromJump = 0, fromFlags = 0, fromPmTime = 0, fromGround = 0, fromSteps = 0;
		const char *fromState = NULL;
		memset( &cfg, 0, sizeof( cfg ) );
		cfg.windowTicks = 4;
		cfg.tol = 56.0f;
		cfg.refPath = "build/data/stone-halls-refs.txt";
		cfg.outPlan = "build/plans/stitched.tas";
		for ( i = 3; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--refs" ) && i + 1 < argc ) cfg.refPath = argv[++i];
			else if ( !strcmp( argv[i], "--window" ) && i + 1 < argc ) cfg.windowTicks = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--tol" ) && i + 1 < argc ) cfg.tol = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--look" ) && i + 1 < argc ) cfg.look = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--velw" ) && i + 1 < argc ) cfg.velW = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--vmul" ) && i + 1 < argc ) cfg.vmul = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--defw" ) && i + 1 < argc ) cfg.defW = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--apex" ) && i + 1 < argc ) cfg.apexCut = (float)(atof( argv[++i] ));
			else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) cfg.outPlan = argv[++i];
			else if ( !strcmp( argv[i], "--from" ) && i + 7 < argc ) {
				/* x y z vx vy vz yaw: the demo row or frontier state
				 * the suffix chase starts from */
				fromSet = 1;
				fromOrigin[0] = (float)(atof( argv[++i] ));
				fromOrigin[1] = (float)(atof( argv[++i] ));
				fromOrigin[2] = (float)(atof( argv[++i] ));
				fromVelocity[0] = (float)(atof( argv[++i] ));
				fromVelocity[1] = (float)(atof( argv[++i] ));
				fromVelocity[2] = (float)(atof( argv[++i] ));
				fromYaw = (float)(atof( argv[++i] ));
			}
			else if ( !strcmp( argv[i], "--from-state" ) && i + 1 < argc ) {
				fromState = argv[++i];
				fromStateSet = 1;
			}
			else if ( !strcmp( argv[i], "--from-jump" ) && i + 1 < argc ) fromJump = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--from-flags" ) && i + 1 < argc ) fromFlags = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--from-pmtime" ) && i + 1 < argc ) fromPmTime = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--from-ground" ) && i + 1 < argc ) fromGround = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--from-steps" ) && i + 1 < argc ) fromSteps = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--from-pre" ) ) fromPre = 1;
		}
		memset( &out, 0, sizeof( out ) );
		if ( fromStateSet ) {
			/* one full simPlayer state line from a tbeam or follow handover */
			if ( !simStateRead( fromState, &entry ) ) {
				fprintf( stderr, "stitch: %s has no state line\n", fromState );
				return 1;
			}
			fromSet = 1;
			fromPre = entry.started ? 0 : 1;
			entryReady = 1;
			out.hasSpawnOverride = qtrue;
			VectorCopy( entry.ps.origin, out.spawnOrigin );
			out.spawnYaw = entry.ps.viewangles[YAW];
			VectorCopy( entry.ps.velocity, out.spawnVelocity );
			out.spawnHaste = entry.hasHaste;
			out.spawnJumpTime = entry.ps.stats[SIM_STAT_JUMPTIME];
			out.spawnFlags = entry.ps.pm_flags;
			out.spawnPmTime = entry.ps.pm_time;
			out.spawnGround = simGrounded( &entry.ps ) ? 1 : 0;
			out.spawnStarted = entry.started ? 1 : 0;
			out.spawnStartStep = entry.startStep;
			out.spawnSteps = entry.steps;
		}
		if ( fromSet ) {
			if ( !entryReady ) {
				simPlacePlayer( &w, &entry, fromOrigin, fromYaw );
				VectorCopy( fromVelocity, entry.ps.velocity );
				entry.ps.stats[SIM_STAT_JUMPTIME] = fromJump;
				entry.ps.pm_flags = fromFlags;
				entry.ps.pm_time = fromPmTime;
				entry.ps.groundEntityNum = fromGround ? 0 : ENTITYNUM_NONE;
				entry.steps = fromSteps;
				entry.ps.commandTime = fromSteps * simStepMs;
				if ( !fromPre ) {
					entry.started = qtrue;
					entry.startStep = out.hasSpawnOverride ? out.spawnStartStep : fromSteps;
				}
				out.hasSpawnOverride = qtrue;
				VectorCopy( fromOrigin, out.spawnOrigin );
				out.spawnYaw = fromYaw;
				VectorCopy( fromVelocity, out.spawnVelocity );
				out.spawnJumpTime = fromJump;
				out.spawnFlags = fromFlags;
				out.spawnPmTime = fromPmTime;
				out.spawnGround = fromGround;
				out.spawnStarted = entry.started ? 1 : 0;
				if ( !out.spawnStartStep ) out.spawnStartStep = entry.startStep;
				out.spawnSteps = fromSteps;
			}
			printf( "stitch: from %.1f %.1f %.1f v %.0f %.0f %.0f yaw %.1f%s\n",
				(double)(entry.ps.origin[0]), (double)(entry.ps.origin[1]), (double)(entry.ps.origin[2]),
				(double)(entry.ps.velocity[0]), (double)(entry.ps.velocity[1]), (double)(entry.ps.velocity[2]),
				(double)(entry.ps.viewangles[YAW]),
				entry.started ? "" : " (pre-start)" );
			ms = stitchFromCfg( &w, &cfg, &entry, &out );
		} else {
			ms = searchStitch( &w, &cfg, &out );
		}
		planWrite( &out, cfg.outPlan );
		printf( "run %d ms, wrote %s (%d rows)\n", ms, cfg.outPlan, out.count );
		planFree( &out );
		return ms >= 0 ? 0 : 1;
	}
	if ( !strcmp( argv[1], "global" ) ) {
		int i, ms, cp = 16, pop = 64, iters = 30;
		const char *method = "cem";
		if ( argc < 4 ) {
			fprintf( stderr, "global needs a plan file\n" );
			return 1;
		}
		for ( i = 4; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--cp" ) && i + 1 < argc ) cp = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--pop" ) && i + 1 < argc ) pop = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--iters" ) && i + 1 < argc ) iters = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--method" ) && i + 1 < argc ) method = argv[++i];
		}
		pl = planParse( argv[3] );
		ms = refineGlobal( &w, &pl, cp, pop, iters, method );
		{
			char out[512];
			snprintf( out, sizeof( out ), "%s.%s", argv[3], method );
			planWrite( &pl, out );
			printf( "wrote %s\n", out );
		}
		planFree( &pl );
		return ms >= 0 ? 0 : 1;
	}
	if ( !strcmp( argv[1], "windspeed" ) ) {
		int i, cp = 8, pop = 64, iters = 40;
		const char *method = "cmaes";
		const char *out = NULL;
		float lipX = 0, lipY = 0, speed = 0, px = 0, py = 0;
		int haste = 0, haveLip = 0;
		if ( argc < 4 ) {
			fprintf( stderr, "windspeed needs a plan file\n" );
			return 1;
		}
		for ( i = 4; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--lip" ) && i + 2 < argc ) {
				lipX = (float)(atof( argv[++i] )); lipY = (float)(atof( argv[++i] )); haveLip = 1;
			} else if ( !strcmp( argv[i], "--cp" ) && i + 1 < argc ) cp = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--pop" ) && i + 1 < argc ) pop = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--iters" ) && i + 1 < argc ) iters = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--method" ) && i + 1 < argc ) method = argv[++i];
			else if ( !strcmp( argv[i], "--out" ) && i + 1 < argc ) out = argv[++i];
			else { fprintf( stderr, "windspeed: unknown option %s\n", argv[i] ); return 1; }
		}
		if ( !haveLip ) { fprintf( stderr, "windspeed needs --lip x y\n" ); return 1; }
		pl = planParse( argv[3] );
		if ( pl.count == 0 ) { fprintf( stderr, "windspeed: empty plan %s\n", argv[3] ); return 1; }
		{
			int rc;
			if ( !strcmp( method, "hops" ) )
				rc = refineWindupHops( &w, &pl, lipX, lipY, pop, iters, &speed, &px, &py, &haste );
			else
				rc = refineWindupSpeed( &w, &pl, cp, pop, iters, lipX, lipY, method,
					&speed, &px, &py, &haste );
			if ( rc < 0 ) {
				planFree( &pl );
				return 1;
			}
		}
		{
			char def[512];
			if ( !out ) {
				const char *slash = strrchr( argv[3], '/' );
				snprintf( def, sizeof( def ), "build/plans/%s.wind",
					slash ? slash + 1 : argv[3] );
				out = def;
			}
			planWrite( &pl, out );
			printf( "windspeed: %.0f ups grounded at %.0f %.0f, hastes %d%d%d, %d moves -> %s\n",
				(double)(speed), (double)(px), (double)(py), ( haste & 1 ) ? 1 : 0, ( haste & 2 ) ? 1 : 0,
				( haste & 4 ) ? 1 : 0, pl.count, out );
		}
		planFree( &pl );
		return 0;
	}
	if ( !strcmp( argv[1], "refine" ) ) {
		refineCfg cfg;
		int i, ms, useBeam = 0;
		memset( &cfg, 0, sizeof( cfg ) );
		cfg.segTicks = 64;
		cfg.cpEvery = 8;
		cfg.radius = 56.0f;
		cfg.pop = 48;
		cfg.elites = 10;
		cfg.iters = 24;
		if ( argc < 4 ) {
			fprintf( stderr, "refine needs a plan file\n" );
			return 1;
		}
		for ( i = 4; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--seg" ) && i + 1 < argc ) cfg.segTicks = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--cp" ) && i + 1 < argc ) cfg.cpEvery = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--pop" ) && i + 1 < argc ) cfg.pop = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--iters" ) && i + 1 < argc ) cfg.iters = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--beam" ) ) useBeam = 1;
			else if ( !strcmp( argv[i], "--hops" ) ) useBeam = 2;
		}
		pl = planParse( argv[3] );
		if ( useBeam == 2 ) {
			/* load the built graph; the hop pass is sim-based but the
			 * slams' platforms come from this cache, never a rebuild */
			platParams pp;
			platWorld *pw;
			platDefaults( &pp );
			pp.verbose = 0;
			pw = platCacheLoad( &w, &pp, 1 );
			if ( pw ) {
				static const float slamA[3] = { 7154.0f, -2963.0f, 3680.0f };
				static const float slamB[3] = { -15731.0f, -14961.0f, 1479.0f };
				int ca = platLocate( pw, slamA ), cb = platLocate( pw, slamB );
				printf( "hop-dp: cache loaded; 582 slam cell %d plat %d, 698 wall cell %d plat %d\n",
					ca, ca >= 0 ? platCellAt( pw, ca )->plat : -1,
					cb, cb >= 0 ? platCellAt( pw, cb )->plat : -1 );
				platFree( pw );
			} else {
				printf( "hop-dp: no platform cache for this BSP and params\n" );
			}
			ms = refineHops( &w, &pl, cfg.pop, cfg.iters );
		} else {
			ms = useBeam ? refineBeamSegments( &w, &pl, &cfg ) : refineSegments( &w, &pl, &cfg );
		}
		{
			char out[512];
			snprintf( out, sizeof( out ), "%s.refined", argv[3] );
			planWrite( &pl, out );
			printf( "wrote %s\n", out );
		}
		planFree( &pl );
		return ms >= 0 ? 0 : 1;
	}
	if ( !strcmp( argv[1], "contacts" ) ) {
		const char *ruler = NULL, *csvPath = NULL;
		int i, showAll = 0;
		if ( argc < 4 ) {
			fprintf( stderr, "contacts needs the bsp and a plan file\n" );
			return 1;
		}
		for ( i = 4; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--ruler" ) && i + 1 < argc ) ruler = argv[++i];
			else if ( !strcmp( argv[i], "--all" ) ) showAll = 1;
			else if ( !strcmp( argv[i], "--csv" ) && i + 1 < argc ) csvPath = argv[++i];
		}
		pl = planParse( argv[3] );
		{
			int rc = cmdContacts( &w, &pl, ruler, showAll, csvPath );
			planFree( &pl );
			return rc;
		}
	}
	if ( !strcmp( argv[1], "state" ) ) {
		/* the plan's end state, in the one-line form stitch --from-state
		 * reads: x y z yaw vx vy vz jumptime pmflags pmtime ground
		 * started startstep steps */
		simPlayer p;
		if ( argc < 4 ) {
			fprintf( stderr, "state needs a plan file\n" );
			return 1;
		}
		pl = planParse( argv[3] );
		simPlanInitPlayer( &w, &pl, &p );
		simRunPlan( &w, &pl, &p, NULL, NULL, NULL, 0 );
		printf( "state %.3f %.3f %.3f %.4f %.3f %.3f %.3f %d %d %d %d %d %d %d\n",
			(double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
			(double)(p.ps.viewangles[YAW]), (double)(p.ps.velocity[0]), (double)(p.ps.velocity[1]), (double)(p.ps.velocity[2]),
			p.ps.stats[SIM_STAT_JUMPTIME], p.ps.pm_flags, p.ps.pm_time,
			simGrounded( &p.ps ), p.started, p.startStep, p.steps );
		planFree( &pl );
		return 0;
	}
	if ( !strcmp( argv[1], "rollout" ) || !strcmp( argv[1], "compare" ) ) {
		simPlayer p;
		FILE *csv = NULL;
		int i, maxMs = 0, refCount = 0;
		const char *csvPath = NULL, *rulerPath = NULL;
		refPoint *refs = NULL;
		float *arcs = NULL;

		if ( argc < 4 ) {
			fprintf( stderr, "rollout needs a plan file\n" );
			return 1;
		}
		for ( i = 4; i < argc; i++ ) {
			if ( !strcmp( argv[i], "--csv" ) && i + 1 < argc ) csvPath = argv[++i];
			else if ( !strcmp( argv[i], "--max-ms" ) && i + 1 < argc ) maxMs = atoi( argv[++i] );
			else if ( !strcmp( argv[i], "--tolerance" ) && i + 1 < argc ) simCompareTolerance = ( float ) atof( argv[++i] );
			else if ( !strcmp( argv[i], "--ruler" ) && i + 1 < argc ) rulerPath = argv[++i];
		}
		pl = planParse( argv[3] );
		if ( rulerPath ) {
			refCount = stitchLoadLine( rulerPath, &w, &refs );
			if ( refCount <= 0 ) {
				fprintf( stderr, "puffling: cannot load ruler %s\n", rulerPath );
				return 1;
			}
			arcs = stitchBuildArc( refs, refCount );
			simCsvRuler( refs, arcs, refCount );
		}
		if ( csvPath ) {
			csv = fopen( csvPath, "w" );
			if ( !csv ) {
				fprintf( stderr, "puffling: cannot write %s\n", csvPath );
				return 1;
			}
		}
		simPlanInitPlayer( &w, &pl, &p );
		simRunPlan( &w, &pl, &p, NULL, NULL, csv, maxMs );
		if ( csv ) fclose( csv );
		simCsvRuler( NULL, NULL, 0 );
		free( refs );
		free( arcs );
		printf( "rolled %d moves (%d ms): pos %.2f %.2f %.2f speed %.2f started %d finished %d dead %d\n",
			p.steps, p.steps * simStepMs, (double)(p.ps.origin[0]), (double)(p.ps.origin[1]), (double)(p.ps.origin[2]),
			(double)(simXY( &p.ps )), p.started, p.finished, p.dead );
		if ( p.started && p.finished )
			printf( "run time: %d ms (start move %d, finish move %d)\n",
				simRunTimeMs( &p ), p.startStep, p.finishStep );
		if ( !strcmp( argv[1], "compare" ) ) {
			if ( argc < 5 ) {
				fprintf( stderr, "compare needs the engine csv\n" );
				return 1;
			}
			simCompareResult cmp;
			simCompareEngine( &w, &pl, argv[4], &cmp );
			return cmp.pass ? 0 : 1;
		}
		planFree( &pl );
		return 0;
	}
	fprintf( stderr, "puffling: unknown command %s\n", argv[1] );
	return 1;
}
