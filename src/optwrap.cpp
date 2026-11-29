/* SPDX-License-Identifier: GPL-2.0-or-later */
/* C++ wrapper for libcmaes (CMA-ES) with an extern "C" face, so the C
 * optimizer can use a real CMA-ES when the library is available. */
#include "optwrap.h"
#include "par.h"

#ifdef PUFFLING_HAVE_CMAES
#include <libcmaes/cmaes.h>
#include <cmath>
#include <vector>
#include <cstdio>
#include <cstdlib>

using namespace libcmaes;

/* One generation's candidates, evaluated over the shared pool. The
 * library's own eval() is serial unless it was built with OpenMP, so run
 * ask/tell by hand and keep the series identical: the sampling, the
 * candidate order and the fits are the same, only the map is parallel. */
namespace {
struct cmaJob {
	const dMat *candidates;
	const dMat *pheno;
	CMASolutions *sols;
	FitFunc *func;
	int dim;
};

extern "C" void cmaEvalRange( void *arg, [[maybe_unused]] int tid, int from, int to ) {
	cmaJob *j = ( cmaJob * )arg;
	for ( int r = from; r < to; r++ ) {
		Candidate &c = j->sols->get_candidate( r );
		c.set_x( j->candidates->col( r ) );
		c.set_id( r );
		const double *x = j->pheno->size()
			? j->pheno->col( r ).data() : j->candidates->col( r ).data();
		c.set_fvalue( ( *j->func )( x, j->dim ) );
	}
}
} /* namespace */

void *cmaNew( int dim, const double *x0, double sigma, int iters,
	double( *func )( const double *x, int n, void *ctx ), void *ctx ) {
	try {
		std::vector<double> vx0( x0, x0 + dim );
		uint64_t seed = 42; /* reproducible runs */
		CMAParameters<> cmaparams( vx0, sigma, -1, seed );
		cmaparams.set_quiet( true );
		cmaparams.set_max_iter( iters ? iters : 300 );
		FitFunc ff = [ = ]( const double *x, [[maybe_unused]] const int &n ) {
			return func( x, dim, ctx );
		};
		CMAStrategy<CovarianceUpdate> strategy( ff, cmaparams );
		while ( !strategy.stop() ) {
			dMat candidates = strategy.ask();
			dMat pheno = cmaparams.get_gp().pheno( candidates );
			cmaJob job;
			job.candidates = &candidates;
			job.pheno = &pheno;
			job.sols = &strategy.get_solutions();
			job.func = &ff;
			job.dim = dim;
			parRanges( parShared(), ( int )candidates.cols(), cmaEvalRange, &job );
			strategy.update_fevals( ( int )candidates.cols() );
			strategy.tell();
			strategy.inc_iter();
		}
		CMASolutions sols = strategy.get_solutions();
		Candidate best = sols.best_candidate();
		dVec bx = best.get_x_dvec();
		double *out = ( double * )malloc( ( size_t )dim * sizeof( double ) );
		for ( int i = 0; i < dim; i++ )
			out[i] = bx[i];
		/* pack the achieved value in front of the vector */
		printf( "cmaes: status %d after %d iterations\n",
			sols.run_status(), sols.niter() );
		return out;
	} catch ( const std::exception &e ) {
		fprintf( stderr, "puffling: libcmaes error: %s\n", e.what() );
		return NULL;
	} catch ( ... ) {
		return NULL;
	}
}

void cmaFree( void *h ) {
	free( h );
}
#endif
