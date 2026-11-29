/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Checked allocation wrappers for allocations the tool cannot continue
 * without. A wrapped size or an exhausted allocator prints the same
 * puffling: diagnostic style the rest of the tool uses and exits, instead
 * of handing back a short buffer. count == 0 and size == 0 still return a
 * unique, freeable pointer, as the standard allocators allow. */
#ifndef PUFFLING_XALLOC_H
#define PUFFLING_XALLOC_H

#include <stdckdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

/* macOS malloc, calloc and realloc return 16-byte-aligned blocks. The
 * wrappers never return null, so the optimizer may carry that alignment
 * into the callers. Other hosted C allocators only promise max_align_t. */
#if defined(__APPLE__)
#define XALLOC_ALIGNMENT 16
#else
#define XALLOC_ALIGNMENT _Alignof(max_align_t)
#endif

[[nodiscard]] __attribute__(( malloc, alloc_size( 1 ), returns_nonnull ))
static inline void *xmalloc( size_t size ) {
	void *p = malloc( size ? size : 1 );
	if ( !p ) {
		fprintf( stderr, "puffling: out of memory allocating %zu bytes\n", size );
		exit( 1 );
	}
	return __builtin_assume_aligned( p, XALLOC_ALIGNMENT );
}

/* malloc( count * size ), with the product checked before the request */
[[nodiscard]] __attribute__(( malloc, alloc_size( 1, 2 ), returns_nonnull ))
static inline void *xmallocarray( size_t count, size_t size ) {
	size_t bytes;
	if ( ckd_mul( &bytes, count, size ) ) {
		fprintf( stderr, "puffling: allocation size overflow: %zu x %zu bytes\n", count, size );
		exit( 1 );
	}
	return xmalloc( bytes );
}

[[nodiscard]] __attribute__(( malloc, alloc_size( 1, 2 ), returns_nonnull ))
static inline void *xcalloc( size_t count, size_t size ) {
	size_t bytes;
	void *p;
	if ( ckd_mul( &bytes, count, size ) ) {
		fprintf( stderr, "puffling: allocation size overflow: %zu x %zu bytes\n", count, size );
		exit( 1 );
	}
	p = calloc( bytes ? bytes : 1, 1 );
	if ( !p ) {
		fprintf( stderr, "puffling: out of memory allocating %zu bytes\n", bytes );
		exit( 1 );
	}
	return __builtin_assume_aligned( p, XALLOC_ALIGNMENT );
}

/* realloc( ptr, count * size ), with the product checked before the
 * request; a failed request is fatal, so the old block is not leaked
 * past the exit.  This is deliberately not malloc: the result may alias
 * ptr, and ptr's contents survive the call. */
[[nodiscard]] __attribute__(( alloc_size( 2, 3 ), returns_nonnull ))
static inline void *xreallocarray( void *ptr, size_t count, size_t size ) {
	size_t bytes;
	void *p;
	if ( ckd_mul( &bytes, count, size ) ) {
		fprintf( stderr, "puffling: allocation size overflow: %zu x %zu bytes\n", count, size );
		exit( 1 );
	}
	p = realloc( ptr, bytes ? bytes : 1 );
	if ( !p ) {
		fprintf( stderr, "puffling: out of memory allocating %zu bytes\n", bytes );
		exit( 1 );
	}
	return __builtin_assume_aligned( p, XALLOC_ALIGNMENT );
}

#endif
