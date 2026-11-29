/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The mmap'd nav cache is read through typed int32_t/float pointers. Its
 * chosenKind section is n bytes, so an n that is not a multiple of 4 used
 * to leave the following arrays misaligned. navCacheSelfTest builds a
 * five-floor graph, writes it with the real writer and loads it with the
 * real loader; under UBSan a missing section pad aborts on the first
 * misaligned read. */
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <system_error>
#include <unistd.h>

extern "C" int navCacheSelfTest( void );

int main( void ) {
	char dir[] = "/tmp/puffling-navcache-XXXXXX";
	if ( !mkdtemp( dir ) ) {
		std::perror( "mkdtemp" );
		return 2;
	}
	if ( setenv( "PUFFLING_NAV_CACHE_DIR", dir, 1 ) != 0 ) {
		std::perror( "setenv" );
		return 2;
	}
	int rc = navCacheSelfTest();
	unsetenv( "PUFFLING_NAV_CACHE_DIR" );
	std::error_code ec;
	std::filesystem::remove_all( dir, ec );
	if ( rc != 0 ) {
		std::printf( "navcache: FAILED (%d)\n", rc );
		return 1;
	}
	std::printf( "navcache: ok\n" );
	return 0;
}
