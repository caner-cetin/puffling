/* SPDX-License-Identifier: GPL-2.0-or-later */
/* A small persistent thread pool for the searches.
 *
 * Ranges are contiguous and split deterministically, so a worker's input
 * slice and the merge order depend only on the range count, never on
 * timing. Callers keep their own per-worker output buffers. */
#ifndef PUFFLING_PAR_H
#define PUFFLING_PAR_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct parPool parPool;

/* worker tid gets [from, to) of [0, n); tid 0 is the calling thread */
typedef void ( *parRangeFn )( void *ctx, int tid, int from, int to );

/* The process-wide pool. Created on first use; the thread count comes
 * from PUFFLING_THREADS (default 8, capped at 32). */
parPool *parShared( void );

int parThreads( parPool *pool );

/* Run fn over [0, n) in contiguous ranges. Ranges for tids at or past
 * the worker count are empty. */
void parRanges( parPool *pool, int n, parRangeFn fn, void *ctx );

#ifdef __cplusplus
}
#endif

#endif
