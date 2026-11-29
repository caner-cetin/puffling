/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "prof.h"
#include "par.h"
#include <pthread.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* The collision model tags brushes and patches with a per-trace visit
 * stamp. Give every worker a disjoint high-bit range once, at thread
 * start, so parallel traces never read another thread's marks. The pool
 * lives for the whole process, so a worker's stamp keeps increasing and
 * old marks always sit below it. */
extern thread_local int cmStamp;

constexpr int PAR_MAX = 8;
/* cmStamp is an int starting at tid << 28: eight workers fit before the
 * top worker's 2^28 stamp run reaches INT_MAX. */
static_assert( PAR_MAX > 0 && PAR_MAX <= 8, "PAR_MAX workers must fit the cmStamp windows" );

typedef struct {
	parPool *pool;
	int tid;
	pthread_t thread;
} parWorker;

struct parPool {
	int threads;              /* including the calling thread */
	int live;                 /* worker threads actually created */
	pthread_mutex_t mu;
	pthread_cond_t go;
	pthread_cond_t done;
	int generation;
	int pending;
	int shutdown;
	parRangeFn fn;
	void *ctx;
	int from[PAR_MAX];
	int to[PAR_MAX];
	parWorker workers[PAR_MAX];
};

static void *parWorkerMain( void *arg ) {
	parWorker *w = ( parWorker * )arg;
	parPool *p = w->pool;
	int seen = 0;
	if ( w->tid > 0 )
		cmStamp = w->tid << 28;
#ifdef PUFFLING_TRACY
	{
		static const char *names[] = { "par 0", "par 1", "par 2", "par 3", "par 4", "par 5", "par 6", "par 7",
			"par 8", "par 9", "par 10", "par 11", "par 12", "par 13", "par 14", "par 15" };
		PROF_THREAD( names[w->tid & 15] );
	}
#endif
	for ( ;; ) {
		parRangeFn fn;
		void *ctx;
		int from, to;
		pthread_mutex_lock( &p->mu );
		while ( p->generation == seen && !p->shutdown )
			pthread_cond_wait( &p->go, &p->mu );
		if ( p->shutdown ) {
			pthread_mutex_unlock( &p->mu );
			break;
		}
		seen = p->generation;
		fn = p->fn;
		ctx = p->ctx;
		from = p->from[w->tid];
		to = p->to[w->tid];
		pthread_mutex_unlock( &p->mu );
		if ( from < to ) fn( ctx, w->tid, from, to );
		pthread_mutex_lock( &p->mu );
		if ( --p->pending == 0 ) pthread_cond_signal( &p->done );
		pthread_mutex_unlock( &p->mu );
	}
	return NULL;
}

static int parDefaultThreads( void ) {
	const char *env = getenv( "PUFFLING_THREADS" );
	int n = env && *env ? atoi( env ) : 8;
	if ( n < 1 ) n = 1;
	if ( n > PAR_MAX ) n = PAR_MAX;   /* 8 windows of 2^28 stamps */
	return n;
}

static parPool *parCreate( int threads ) {
	parPool *p = calloc( 1, sizeof( *p ) );
	int i;
	if ( !p ) return NULL;
	p->threads = threads;
	pthread_mutex_init( &p->mu, NULL );
	pthread_cond_init( &p->go, NULL );
	pthread_cond_init( &p->done, NULL );
	for ( i = 1; i < threads; i++ ) {
		p->workers[i].pool = p;
		p->workers[i].tid = i;
		if ( pthread_create( &p->workers[i].thread, NULL, parWorkerMain, &p->workers[i] ) == 0 )
			p->live++;
		else
			break;
	}
	p->threads = p->live + 1;
	return p;
}

parPool *parShared( void ) {
	static parPool *pool;
	static int failed;
	int n;
	if ( pool ) return pool;
	if ( failed ) return NULL;
	n = parDefaultThreads();
	pool = parCreate( n );
	if ( !pool ) failed = 1;
	return pool;
}

int parThreads( parPool *pool ) {
	return pool ? pool->threads : 1;
}

void parRanges( parPool *pool, int n, parRangeFn fn, void *ctx ) {
	int nt, t;
	if ( !pool || pool->threads <= 1 || n <= 1 ) {
		if ( n > 0 ) fn( ctx, 0, 0, n );
		return;
	}
	nt = pool->threads;
	if ( nt > n ) nt = n;
	for ( t = 0; t < nt; t++ ) {
		pool->from[t] = t * n / nt;
		pool->to[t] = ( t + 1 ) * n / nt;
	}
	for ( ; t < PAR_MAX; t++ ) pool->from[t] = pool->to[t] = 0;
	pthread_mutex_lock( &pool->mu );
	pool->fn = fn;
	pool->ctx = ctx;
	pool->pending = pool->live;
	pool->generation++;
	pthread_cond_broadcast( &pool->go );
	pthread_mutex_unlock( &pool->mu );
	if ( pool->from[0] < pool->to[0] ) fn( ctx, 0, pool->from[0], pool->to[0] );
	pthread_mutex_lock( &pool->mu );
	while ( pool->pending > 0 ) pthread_cond_wait( &pool->done, &pool->mu );
	pthread_mutex_unlock( &pool->mu );
}
