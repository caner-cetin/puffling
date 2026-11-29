/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Optimize executed controls, including rocket aim/cadence. The incumbent
 * is a script, not a timestamped demonstration. Every acceptance must
 * improve an actual finish/goal time in the simulator. */
#include "scriptoptim.h"
#include "plan.h"
#include "verify.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define SO_CAP 30000
typedef struct {
	int ms, hit;
	float speed;
} soScore;
typedef struct {
	int goal, direction, velocityBox;
	float box[6], speed, yaw, velocity[6];
} soGoal;

static uint32_t soRandom( uint32_t *s ) {
	*s ^= *s << 13; *s ^= *s >> 17; *s ^= *s << 5;
	return *s;
}
static double soNow( void ) {
	struct timespec t;
	clock_gettime( CLOCK_MONOTONIC, &t );
	return (double)t.tv_sec + (double)t.tv_nsec / 1e9;
}
static float soSpeed( const simPlayer *p, const soGoal *g ) {
	if ( !g->direction ) return simXY( &p->ps );
	float a = g->yaw * (float)(M_PI / 180.0);
	return p->ps.velocity[0]*cosf(a) + p->ps.velocity[1]*sinf(a);
}
static int soReached( const simPlayer *p, const soGoal *g ) {
	if ( !g->goal ) return p->finished ? 1 : 0;
	if ( g->velocityBox )
		for ( int k=0;k<3;k++ )
			if ( p->ps.velocity[k]<g->velocity[2*k] || p->ps.velocity[k]>g->velocity[2*k+1] )return 0;
	return p->started && p->ps.origin[0]>=g->box[0] && p->ps.origin[0]<=g->box[1]
		&& p->ps.origin[1]>=g->box[2] && p->ps.origin[1]<=g->box[3]
		&& p->ps.origin[2]>=g->box[4] && p->ps.origin[2]<=g->box[5]
		&& soSpeed(p,g)>=g->speed;
}
static soScore soRoll( const simWorld *w, const simCmd *cmd, int n, int first,
	const simPlayer *root, const soGoal *goal, int bound ) {
	simPlayer p = *root;
	soScore bad = { -1, 0, 0 };
	for ( int i=first; i<n; i++ ) {
		simStep(w,&p,&cmd[i]);
		if ( p.dead ) return bad;
		int ms=(p.steps-p.startStep)*simStepMs;
		if ( soReached(&p,goal) ) {
			soScore good={ms,i+1,soSpeed(&p,goal)};
			return good;
		}
		if ( p.started && bound>0 && ms>=bound ) return bad;
	}
	return bad;
}
static void soCache( const simWorld *w, const simCmd *cmd, int n, simPlayer *at ) {
	simInitPlayer(w,&at[0]);
	for ( int i=0; i<n; i++ ) { at[i+1]=at[i]; simStep(w,&at[i+1],&cmd[i]); }
}
static void soWrite( const simCmd *cmd, int n, const char *path ) {
	plan p={0};
	char temporary[4096];
	if ( snprintf(temporary,sizeof(temporary),"%s.tmp",path)>=(int)sizeof(temporary) ) {
		fprintf(stderr,"scriptoptim: output path too long\n");exit(1);
	}
	for ( int i=0;i<n;i++ )
		planPushW(&p,1,cmd[i].forward,cmd[i].right,cmd[i].up,cmd[i].yaw,cmd[i].pitch,cmd[i].attack,cmd[i].weapon);
	planWriteExact(&p,temporary);
	if ( rename(temporary,path) ) { perror("scriptoptim: checkpoint rename");exit(1); }
	planFree(&p);
}

int scriptOptimMain( const simWorld *w, int argc, char **argv ) {
	const char *path=NULL,*out="build/plans/scriptoptim.tas";
	int from=0,to=SO_CAP,iterations=1000000,neutral=0,deleteMax=32;
	double seconds=60;
	uint32_t rng=1;
	soGoal goal={0};
	for(int i=3;i<argc;i++) {
		if(!strcmp(argv[i],"--plan") && i+1<argc) path=argv[++i];
		else if(!strcmp(argv[i],"--out") && i+1<argc) out=argv[++i];
		else if(!strcmp(argv[i],"--from-tick") && i+1<argc) from=atoi(argv[++i]);
		else if(!strcmp(argv[i],"--to-tick") && i+1<argc) to=atoi(argv[++i]);
		else if(!strcmp(argv[i],"--iterations") && i+1<argc) iterations=atoi(argv[++i]);
		else if(!strcmp(argv[i],"--time") && i+1<argc) seconds=atof(argv[++i]);
		else if(!strcmp(argv[i],"--seed") && i+1<argc) rng=(uint32_t)strtoul(argv[++i],NULL,10);
		else if(!strcmp(argv[i],"--neutral") && i+1<argc) neutral=atoi(argv[++i]);
		else if(!strcmp(argv[i],"--delete-max") && i+1<argc) deleteMax=atoi(argv[++i]);
		else if(!strcmp(argv[i],"--goal-speed") && i+1<argc) goal.speed=(float)atof(argv[++i]);
		else if(!strcmp(argv[i],"--exit-yaw") && i+1<argc) { goal.direction=1;goal.yaw=(float)atof(argv[++i]); }
		else if(!strcmp(argv[i],"--goal-box") && i+6<argc) { goal.goal=1;for(int k=0;k<6;k++)goal.box[k]=(float)atof(argv[++i]); }
		else if(!strcmp(argv[i],"--goal-velocity-box") && i+6<argc) { goal.velocityBox=1;for(int k=0;k<6;k++)goal.velocity[k]=(float)atof(argv[++i]); }
		else { fprintf(stderr,"scriptoptim: unknown/incomplete option %s\n",argv[i]); return 2; }
	}
	if(!path || from<0 || to<=from || iterations<1 || !isfinite(seconds) || seconds<=0 || !rng
		|| neutral<0 || neutral>100 || deleteMax<1 || deleteMax>512) {
		fprintf(stderr,"scriptoptim: --plan P [--from-tick N --to-tick N --time S --iterations N --seed N --out P] [--goal-box x0 x1 y0 y1 z0 z1 --goal-speed V --exit-yaw Y]\n");return 2;
	}
	if ( !isfinite(goal.speed) || goal.speed<0 || !isfinite(goal.yaw)
		|| (!goal.goal && (goal.velocityBox || goal.direction || goal.speed>0)) ) {
		fprintf(stderr,"scriptoptim: exit constraints require a finite --goal-box objective\n");return 2;
	}
	for ( int k=0;k<3;k++ ) {
		if ( (goal.goal && (!isfinite(goal.box[2*k]) || !isfinite(goal.box[2*k+1]) || goal.box[2*k]>goal.box[2*k+1]))
			|| (goal.velocityBox && (!isfinite(goal.velocity[2*k]) || !isfinite(goal.velocity[2*k+1]) || goal.velocity[2*k]>goal.velocity[2*k+1])) ) {
			fprintf(stderr,"scriptoptim: invalid goal/velocity bounds\n");return 2;
		}
	}
	plan p=planParse(path);
	if(p.hasSpawnOverride) { fprintf(stderr,"scriptoptim: use a complete replayable prefix, not a placed state\n");planFree(&p);return 2; }
	simCmd *best=calloc(SO_CAP,sizeof(*best)),*trial=calloc(SO_CAP,sizeof(*trial));
	simPlayer *at=calloc(SO_CAP+1,sizeof(*at));
	if(!best||!trial||!at) { free(best);free(trial);free(at);planFree(&p);return 1; }
	int n=0;
	for(int i=0;i<p.count;i++)for(int k=0;k<p.rows[i].ticks;k++) {
		if(n>=SO_CAP){fprintf(stderr,"scriptoptim: plan exceeds %d commands\n",SO_CAP);goto fail;}
		planRowCmd(&p.rows[i],k,&best[n++]);
	}
	planFree(&p);
	soCache(w,best,n,at);
	soScore incumbent=soRoll(w,best,n,0,&at[0],&goal,0);
	if(incumbent.ms<0 || from>=incumbent.hit){fprintf(stderr,"scriptoptim: seed does not reach its objective or mutation window is past it\n");goto fail;}
	if(to>incumbent.hit)to=incumbent.hit;
	soScore record=incumbent;
	int initial=incumbent.ms,wins=0,tries=0,neutralMoves=0;
	double start=soNow();
	setvbuf(stdout,NULL,_IOLBF,0);
	printf("scriptoptim: %s %d ms, mutable commands %d..%d, immutable prefix %d, seed %u\n",goal.goal?"goal":"finish",initial,from,to,from,rng);
	soWrite(best,goal.goal?incumbent.hit:(incumbent.hit+4<n?incumbent.hit+4:n),out);
	for(;tries<iterations && soNow()-start<seconds;tries++) {
		int limit=to<incumbent.hit?to:incumbent.hit;
		if(limit<=from)break;
		int first=from+(int)(soRandom(&rng)%(uint32_t)(limit-from));
		int len=1+(int)(soRandom(&rng)%(uint32_t)deleteMax),nn=n;
		if(first+len>limit)len=limit-first;
		int kind=(int)(soRandom(&rng)%7);
		memcpy(trial,best,(size_t)n*sizeof(*best));
		if(kind==0) { /* Delete time, not just alter aim. */
			memmove(trial+first,trial+first+len,(size_t)(n-first-len)*sizeof(*trial));nn-=len;
		} else if(kind==1 || kind==2) {
			static const float ds[]={.01f,.1f,.5f,1,2,4,8,16,32};
			float d=ds[soRandom(&rng)%9]*(soRandom(&rng)&1?1:-1);
			for(int k=first;k<first+len;k++) {
				if(kind==1)trial[k].yaw+=d;
				else trial[k].pitch=fmaxf(-89,fminf(89,trial[k].pitch+d));
			}
		} else if(kind==3) { /* Move a shot's actual trigger. */
			int shot=first;while(shot<limit&&!trial[shot].attack)shot++;
			if(shot>=limit)continue;
			int shift=(int)(soRandom(&rng)%25)-12,target=shot+shift;
			if(target<from||target>=limit||target==shot)continue;
			trial[shot].attack=0;trial[target].attack=1;first=target<shot?target:shot;
		} else if(kind==4) {
			int key=(int)(soRandom(&rng)%4),value=(int)(soRandom(&rng)%3)*127-127;
			for(int k=first;k<first+len;k++) {
				if(key==0)trial[k].forward=value;
				else if(key==1)trial[k].right=value;
				else if(key==2)trial[k].up=value;
				else trial[k].attack=value>0;
			}
		} else if(kind==5) { /* A short hold can set up a faster landing or blast. */
			len=1+(int)(soRandom(&rng)%8);if(n+len>=SO_CAP)continue;
			memmove(trial+first+len,trial+first,(size_t)(n-first)*sizeof(*trial));
			for(int k=first;k<first+len;k++)trial[k]=best[first];nn+=len;
		} else { /* Aim mutation attached to a real shot, not empty air. */
			int shot=first;while(shot<limit&&!trial[shot].attack)shot++;
			if(shot>=limit)continue;
			static const float angles[]={.1f,.5f,1,2,5,10,20,40};
			float d=angles[soRandom(&rng)%8]*(soRandom(&rng)&1?1:-1);
			if(soRandom(&rng)&1)trial[shot].yaw+=d;
			else trial[shot].pitch=fmaxf(-89,fminf(89,trial[shot].pitch+d));
			first=shot;
		}
		if(nn==n && !memcmp(trial+first,best+first,(size_t)(n-first)*sizeof(*best)))continue;
		soScore sc=soRoll(w,trial,nn,first,&at[first],&goal,incumbent.ms+((goal.goal||neutral)?1:0));
		if(sc.ms<0 || sc.ms>incumbent.ms)continue;
		int improves=sc.ms<incumbent.ms || (goal.goal && sc.speed>incumbent.speed+1);
		if(!improves && (int)(soRandom(&rng)%100)>=neutral)continue;
		if(kind==0 && to<n)to-=len;
		if(kind==5 && to<n)to+=len;
		simCmd *swap=best;best=trial;trial=swap;n=nn;incumbent=sc;
		/* Nothing after the objective can be mutated. Rebuilding a long
		 * irrelevant tail made short-segment optimization needlessly slow. */
		soCache(w,best,incumbent.hit,at);
		if(sc.ms>record.ms || (sc.ms==record.ms && (!goal.goal || sc.speed<=record.speed+1))) { neutralMoves++;continue; }
		record=sc;wins++;
		soWrite(best,goal.goal?incumbent.hit:(incumbent.hit+4<n?incumbent.hit+4:n),out);
		printf("scriptoptim: try %d kind %d at %d, best %d ms (%+d), exit %.1f ups, %.2f s\n",tries,kind,first,sc.ms,sc.ms-initial,(double)sc.speed,soNow()-start);
	}
	printf("scriptoptim: %d tries, %d improvements, %d neutral moves, %d -> %d ms, %.2f s, wrote %s\n",tries,wins,neutralMoves,initial,record.ms,soNow()-start,out);
	free(best);free(trial);free(at);return 0;
fail:
	planFree(&p);free(best);free(trial);free(at);return 1;
}
