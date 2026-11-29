/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The checked allocators: usable normal and zero-size results, and a
 * fatal exit instead of a wrapped allocation size. */
#include "unity.h"

#include "support.h"
#include "xalloc.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>

/* The alloc_size attributes must reach the compiler, not just document the
 * contract.  These fold the exact byte counts even when the wrapper is not
 * inlined; without the attributes __builtin_object_size is (size_t)-1. */
_Static_assert( __builtin_object_size( xmalloc( 64 ), 0 ) == 64,
	"xmalloc allocation size is not visible" );
_Static_assert( __builtin_object_size( xmallocarray( 4, 8 ), 0 ) == 32,
	"xmallocarray allocation size is not visible" );
_Static_assert( __builtin_object_size( xcalloc( 4, 8 ), 0 ) == 32,
	"xcalloc allocation size is not visible" );
_Static_assert( __builtin_object_size( xreallocarray( NULL, 4, 8 ), 0 ) == 32,
	"xreallocarray allocation size is not visible" );

static void testNormalAllocation( void ) {
	char *p = xmalloc( 64 );
	int *q;

	TEST_ASSERT_NOT_NULL( p );
	memset( p, 0x5a, 64 );
	TEST_ASSERT_EQUAL_INT( 0x5a, ( int )( unsigned char )p[63] );
	free( p );

	q = xcalloc( 16, sizeof( *q ) );
	TEST_ASSERT_NOT_NULL( q );
	TEST_ASSERT_EQUAL_INT( 0, q[15] );
	free( q );

	p = xreallocarray( NULL, 8, sizeof( *p ) );
	TEST_ASSERT_NOT_NULL( p );
	p = xreallocarray( p, 16, sizeof( *p ) );
	TEST_ASSERT_NOT_NULL( p );
	free( p );
}

static void testZeroAllocation( void ) {
	void *p;

	p = xmalloc( 0 );
	TEST_ASSERT_NOT_NULL( p );
	free( p );
	p = xcalloc( 0, 8 );
	TEST_ASSERT_NOT_NULL( p );
	free( p );
	p = xmallocarray( 0, 8 );
	TEST_ASSERT_NOT_NULL( p );
	free( p );
	/* a zero factor must not turn the product into a spurious overflow */
	p = xcalloc( SIZE_MAX, 0 );
	TEST_ASSERT_NOT_NULL( p );
	free( p );
}

static void testOverflowIsFatal( void ) {
	pid_t pid = fork();
	int status;

	TEST_ASSERT_TRUE( pid >= 0 );
	if ( pid == 0 ) {
		/* the diagnostic is expected; keep the suite's output clean */
		if ( !freopen( "/dev/null", "w", stderr ) ) _exit( 2 );
		( void )xcalloc( SIZE_MAX / 2 + 1, 2 );
		_exit( 0 );
	}
	TEST_ASSERT_EQUAL_INT( pid, waitpid( pid, &status, 0 ) );
	TEST_ASSERT_TRUE( WIFEXITED( status ) );
	TEST_ASSERT_EQUAL_INT( 1, WEXITSTATUS( status ) );
}

void testXalloc( void ) {
	RUN_TEST( testNormalAllocation );
	RUN_TEST( testZeroAllocation );
	RUN_TEST( testOverflowIsFatal );
}
