/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef PUFFLING_OPTWRAP_H
#define PUFFLING_OPTWRAP_H
#ifdef __cplusplus
extern "C" {
#endif

/* Returns malloc'd best vector (caller frees), or NULL on failure. */
void *cmaNew( int dim, const double *x0, double sigma, int iters,
	double( *func )( const double *x, int n, void *ctx ), void *ctx );
void cmaFree( void *handle );

#ifdef __cplusplus
}
#endif
#endif
