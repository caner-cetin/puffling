/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "sha256.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
	uint32_t state[8];
	uint64_t bits;
	unsigned char block[64];
	size_t fill;
} sha256Ctx;

static const uint32_t K[64] = {
	0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
	0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
	0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
	0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
	0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
	0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
	0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
	0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
};

static uint32_t rotr( uint32_t x, int n ) {
	return ( x >> n ) | ( x << ( 32 - n ) );
}

static void compress( sha256Ctx *c, const unsigned char *p ) {
	uint32_t w[64], a, b, cc, d, e, f, g, h, t1, t2;
	int i;

	for ( i = 0; i < 16; i++ )
		w[i] = ( ( uint32_t ) p[i * 4] << 24 ) | ( ( uint32_t ) p[i * 4 + 1] << 16 )
			| ( ( uint32_t ) p[i * 4 + 2] << 8 ) | ( uint32_t ) p[i * 4 + 3];
	for ( i = 16; i < 64; i++ ) {
		uint32_t s0 = rotr( w[i - 15], 7 ) ^ rotr( w[i - 15], 18 ) ^ ( w[i - 15] >> 3 );
		uint32_t s1 = rotr( w[i - 2], 17 ) ^ rotr( w[i - 2], 19 ) ^ ( w[i - 2] >> 10 );
		w[i] = w[i - 16] + s0 + w[i - 7] + s1;
	}
	a = c->state[0]; b = c->state[1]; cc = c->state[2]; d = c->state[3];
	e = c->state[4]; f = c->state[5]; g = c->state[6]; h = c->state[7];
	for ( i = 0; i < 64; i++ ) {
		t1 = h + ( rotr( e, 6 ) ^ rotr( e, 11 ) ^ rotr( e, 25 ) ) + ( ( e & f ) ^ ( ~e & g ) ) + K[i] + w[i];
		t2 = ( rotr( a, 2 ) ^ rotr( a, 13 ) ^ rotr( a, 22 ) ) + ( ( a & b ) ^ ( a & cc ) ^ ( b & cc ) );
		h = g; g = f; f = e; e = d + t1;
		d = cc; cc = b; b = a; a = t1 + t2;
	}
	c->state[0] += a; c->state[1] += b; c->state[2] += cc; c->state[3] += d;
	c->state[4] += e; c->state[5] += f; c->state[6] += g; c->state[7] += h;
}

static void init( sha256Ctx *c ) {
	c->state[0] = 0x6a09e667u; c->state[1] = 0xbb67ae85u;
	c->state[2] = 0x3c6ef372u; c->state[3] = 0xa54ff53au;
	c->state[4] = 0x510e527fu; c->state[5] = 0x9b05688cu;
	c->state[6] = 0x1f83d9abu; c->state[7] = 0x5be0cd19u;
	c->bits = 0;
	c->fill = 0;
}

static void update( sha256Ctx *c, const unsigned char *p, size_t len ) {
	c->bits += ( uint64_t ) len * 8;
	while ( len ) {
		size_t take = 64 - c->fill;
		if ( take > len ) take = len;
		memcpy( c->block + c->fill, p, take );
		c->fill += take;
		p += take;
		len -= take;
		if ( c->fill == 64 ) {
			compress( c, c->block );
			c->fill = 0;
		}
	}
}

static void finish( sha256Ctx *c, unsigned char digest[32] ) {
	uint64_t bits = c->bits;
	unsigned char pad = 0x80;
	unsigned char zero = 0;
	unsigned char len[8];
	int i;

	update( c, &pad, 1 );
	while ( c->fill != 56 ) update( c, &zero, 1 );
	for ( i = 0; i < 8; i++ ) len[i] = ( unsigned char ) ( bits >> ( 56 - 8 * i ) );
	update( c, len, 8 );
	for ( i = 0; i < 8; i++ ) {
		digest[i * 4] = ( unsigned char ) ( c->state[i] >> 24 );
		digest[i * 4 + 1] = ( unsigned char ) ( c->state[i] >> 16 );
		digest[i * 4 + 2] = ( unsigned char ) ( c->state[i] >> 8 );
		digest[i * 4 + 3] = ( unsigned char ) c->state[i];
	}
}

static void toHex( const unsigned char digest[32], char hex[65] ) {
	static const char digits[] = "0123456789abcdef";
	int i;
	for ( i = 0; i < 32; i++ ) {
		hex[i * 2] = digits[digest[i] >> 4];
		hex[i * 2 + 1] = digits[digest[i] & 15];
	}
	hex[64] = 0;
}

int sha256Buffer( const void *data, size_t len, char hex[65] ) {
	sha256Ctx c;
	unsigned char digest[32];
	init( &c );
	update( &c, ( const unsigned char * ) data, len );
	finish( &c, digest );
	toHex( digest, hex );
	return 1;
}

int sha256File( const char *path, char hex[65] ) {
	FILE *f = fopen( path, "rb" );
	sha256Ctx c;
	unsigned char digest[32], buf[65536];
	size_t got;

	if ( !f ) return 0;
	init( &c );
	while ( ( got = fread( buf, 1, sizeof( buf ), f ) ) > 0 )
		update( &c, buf, got );
	if ( ferror( f ) ) {
		fclose( f );
		return 0;
	}
	fclose( f );
	finish( &c, digest );
	toHex( digest, hex );
	return 1;
}
