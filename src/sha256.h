/* SPDX-License-Identifier: GPL-2.0-or-later */
/* SHA-256 for the gate's plan and demo fingerprints.
 *
 * FIPS 180-4. The repo's content-addressed packs use SHA-256, so the gate
 * reports the same kind of hash for the plan it ran. */
#ifndef PUFFLING_SHA256_H
#define PUFFLING_SHA256_H

#include <stddef.h>

/* Writes 64 lowercase hex characters plus a terminator. */
int sha256Buffer( const void *data, size_t len, char hex[65] );
int sha256File( const char *path, char hex[65] );

#endif
