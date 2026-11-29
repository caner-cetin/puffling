/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The gate's course list, read from puffling/data/courses.json.
 *
 * The arena keeps its own MOVEMENT_COURSES for the site. The two lists are
 * pinned together by puffling/test/test_courses.c, because the gate has to
 * run without a Bun process or an account. */
#ifndef PUFFLING_COURSES_H
#define PUFFLING_COURSES_H

#include <stddef.h>
#include <limits.h>

#ifndef PATH_MAX
#define PATH_MAX 4096
#endif

typedef struct {
	char id[64];
	char name[128];
	char difficulty[64];
	char bsp[PATH_MAX];       /* absolute, existing file */
	char plan[PATH_MAX];      /* absolute; empty when no plan is checked in */
	int planStepMs;           /* tick the checked-in plan was authored at */
} tasCourse;

typedef struct {
	char rules[64];
	int stepMs;
	tasCourse *courses;
	int count;
	char path[PATH_MAX];      /* the courses.json that was loaded */
} tasCourses;

void coursesFree( tasCourses *c );
/* Returns 0 on success; on failure writes a message to err and frees out. */
[[nodiscard]] int coursesLoad( const char *path, tasCourses *out, char *err, size_t errSize );
const tasCourse *coursesFind( const tasCourses *c, const char *id );
/* data/courses.json beside the binary, in the puffling tree, or in the cwd. */
int coursesDefaultPath( const char *argv0, char *out, size_t outSize );

#endif
