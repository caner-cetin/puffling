/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "unity.h"

#include "support.h"

void setUp( void ) {
}

void tearDown( void ) {
}

int main( void ) {
	UNITY_BEGIN();
	testCpm();
	testFollow();
	testSearch();
	testPlan();
	return UNITY_END();
}
