/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "latticekey.h"

#include <math.h>

uint64_t latticeStateKey( float s, float cross, const simPlayer *p, float bucket ) {
	float vx = p->ps.velocity[0], vy = p->ps.velocity[1];
	float spd = sqrtf( vx * vx + vy * vy );
	float hd = spd > 1.0f ? atan2f( vy, vx ) * 180.0f / ( float )M_PI : 0.0f;
	int a = ( int )( float )( floorf( s / ( 64.0f * bucket ) ) );
	int c = ( int )( float )( floorf( cross / ( 128.0f * bucket ) ) );
	int sp = ( int )( float )( floorf( spd / ( 64.0f * bucket ) ) );
	int h, vz;
	uint64_t k;
	if ( hd < 0.0f ) hd += 360.0f;
	h = ( int )( float )( floorf( hd / ( 22.5f * bucket ) ) );
	vz = ( int )( float )( floorf( p->ps.velocity[2] / ( 64.0f * bucket ) ) );
	if ( a < -32768 ) a = -32768;
	if ( a > 32767 ) a = 32767;
	if ( c < 0 ) c = 0;
	if ( c > 1023 ) c = 1023;
	if ( sp < 0 ) sp = 0;
	if ( sp > 255 ) sp = 255;
	if ( h < 0 ) h = 0;
	if ( h > 63 ) h = 63;
	if ( vz < -64 ) vz = -64;
	if ( vz > 63 ) vz = 63;
	k = ( uint64_t )( uint16_t )( a + 32768 ) << 48;
	k |= ( uint64_t )( uint16_t )c << 38;
	k |= ( uint64_t )( uint8_t )sp << 30;
	k |= ( uint64_t )( uint8_t )h << 24;
	k |= ( uint64_t )( uint8_t )( vz & 0x7f ) << 17;
	k |= simGrounded( &p->ps ) ? 1u : 0u;
	k |= p->hasHaste ? 2u : 0u;
	k |= p->started ? 4u : 0u;
	k |= simJumpActive( &p->ps ) ? 8u : 0u;
	k |= ( uint64_t )( p->waterlevel & 3 ) << 4;
	k |= ( p->ps.pm_flags & PMF_TIME_WATERJUMP ) ? 64u : 0u;
	/* the launcher is a different state: without this bit a runner that
	 * skipped the pickup shared its bucket and, being earlier, won it,
	 * so a kragle search that needed the rocket jump never kept one */
	k |= p->hasRL ? 128u : 0u;
	/* and so is a rocket left to fire: up to three in bits 8-9 */
	{
		int ammo = p->hasRL ? p->ps.ammo[WP_ROCKET_LAUNCHER] : 0;
		k |= ( uint64_t )( ammo > 3 ? 3 : ammo < 0 ? 0 : ammo ) << 8;
	}
	/* and so is health, in tens (bits 10-13): falls take 5 or 10 and a
	 * self rocket 50, and a runner at 5 dies at the next hard landing.
	 * Without it a cheaper, nearly dead state took the bucket and the
	 * kragle route died at a 978-ups landing in the engine */
	{
		int health = p->ps.stats[STAT_HEALTH] / 10;
		k |= ( uint64_t )( health > 15 ? 15 : health < 0 ? 0 : health ) << 10;
	}
	return k;
}
