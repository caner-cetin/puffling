/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "courses.h"
#include "../third-party/cjson/cJSON.h"

#include <ctype.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static int isRegularFile( const char *path ) {
	struct stat st;
	return stat( path, &st ) == 0 && S_ISREG( st.st_mode );
}

static void setErr( char *err, size_t errSize, const char *fmt, ... )
	__attribute__(( format( printf, 3, 4 ) ));
static void setErr( char *err, size_t errSize, const char *fmt, ... ) {
	va_list ap;
	if ( !err || !errSize ) return;
	va_start( ap, fmt );
	vsnprintf( err, errSize, fmt, ap );
	va_end( ap );
}

static int copyString( char *dst, size_t dstSize, const char *src ) {
	size_t n;
	if ( !src ) return 0;
	n = strlen( src );
	if ( n == 0 || n >= dstSize ) return 0;
	memcpy( dst, src, n + 1 );
	return 1;
}

/* A course id is also a map name and a URL query value, so keep it to the
 * characters the arena's ids use. */
static int validId( const char *id ) {
	size_t i, n = strlen( id );
	if ( n == 0 || n >= 32 ) return 0;
	for ( i = 0; i < n; i++ ) {
		char ch = id[i];
		if ( !( ( ch >= 'a' && ch <= 'z' ) || ( ch >= '0' && ch <= '9' )
			|| ch == '-' || ch == '_' ) ) return 0;
	}
	return 1;
}

static char *readText( const char *path, size_t *lenOut ) {
	FILE *f = fopen( path, "rb" );
	long size;
	char *text;
	if ( !f ) return NULL;
	if ( fseek( f, 0, SEEK_END ) != 0 || ( size = ftell( f ) ) < 0 || fseek( f, 0, SEEK_SET ) != 0 ) {
		fclose( f );
		return NULL;
	}
	text = malloc( ( size_t ) size + 1 );
	if ( !text ) {
		fclose( f );
		return NULL;
	}
	if ( size > 0 && fread( text, 1, ( size_t ) size, f ) != ( size_t ) size ) {
		free( text );
		fclose( f );
		return NULL;
	}
	text[size] = 0;
	fclose( f );
	if ( lenOut ) *lenOut = ( size_t ) size;
	return text;
}

/* Resolve a relative path against the courses.json directory and require a
 * regular file. Both the BSP and the plan must exist: the gate never
 * guesses a path from a course name. */
static int resolveFile( const char *baseDir, const char *rel, char *out, size_t outSize ) {
	char joined[PATH_MAX * 2];
	char resolved[PATH_MAX];
	if ( !rel || !*rel ) return 0;
	if ( rel[0] == '/' )
		snprintf( joined, sizeof( joined ), "%s", rel );
	else
		snprintf( joined, sizeof( joined ), "%s/%s", baseDir, rel );
	if ( !realpath( joined, resolved ) ) return 0;
	if ( !isRegularFile( resolved ) ) return 0;
	if ( strlen( resolved ) >= outSize ) return 0;
	snprintf( out, outSize, "%s", resolved );
	return 1;
}

static int loadCourse( const cJSON *item, const char *baseDir, tasCourse *out,
	int index, int defaultStepMs, char *err, size_t errSize ) {
	const cJSON *id = cJSON_GetObjectItemCaseSensitive( item, "id" );
	const cJSON *name = cJSON_GetObjectItemCaseSensitive( item, "name" );
	const cJSON *difficulty = cJSON_GetObjectItemCaseSensitive( item, "difficulty" );
	const cJSON *bsp = cJSON_GetObjectItemCaseSensitive( item, "bsp" );
	const cJSON *plan = cJSON_GetObjectItemCaseSensitive( item, "plan" );
	const cJSON *planStep = cJSON_GetObjectItemCaseSensitive( item, "planStepMs" );

	memset( out, 0, sizeof( *out ) );
	out->planStepMs = defaultStepMs;
	if ( !cJSON_IsString( id ) || !validId( id->valuestring ) ) {
		snprintf( err, errSize, "course %d has a missing or invalid id", index );
		return 0;
	}
	if ( !copyString( out->id, sizeof( out->id ), id->valuestring ) ) {
		snprintf( err, errSize, "course %d: id is too long", index );
		return 0;
	}
	if ( !cJSON_IsString( name ) || !copyString( out->name, sizeof( out->name ), name->valuestring ) ) {
		snprintf( err, errSize, "course %s has a missing or too-long name", out->id );
		return 0;
	}
	if ( !cJSON_IsString( difficulty )
		|| !copyString( out->difficulty, sizeof( out->difficulty ), difficulty->valuestring ) ) {
		snprintf( err, errSize, "course %s has a missing or too-long difficulty", out->id );
		return 0;
	}
	if ( !cJSON_IsString( bsp ) || !resolveFile( baseDir, bsp->valuestring, out->bsp, sizeof( out->bsp ) ) ) {
		snprintf( err, errSize, "course %s: bsp %s is not a file",
			out->id, cJSON_IsString( bsp ) ? bsp->valuestring : "(missing)" );
		return 0;
	}
	if ( cJSON_IsString( plan ) ) {
		if ( !resolveFile( baseDir, plan->valuestring, out->plan, sizeof( out->plan ) ) ) {
			snprintf( err, errSize, "course %s: plan %s is not a file", out->id, plan->valuestring );
			return 0;
		}
		if ( planStep != NULL ) {
			if ( !cJSON_IsNumber( planStep ) || planStep->valuedouble < 1 || planStep->valuedouble > 1000 ) {
				snprintf( err, errSize, "course %s: planStepMs must be a tick length", out->id );
				return 0;
			}
			out->planStepMs = ( int ) planStep->valuedouble;
		}
	} else if ( !cJSON_IsNull( plan ) && plan != NULL ) {
		snprintf( err, errSize, "course %s: plan must be a path or null", out->id );
		return 0;
	} else {
		out->planStepMs = 0;
	}
	return 1;
}

[[nodiscard]] int coursesLoad( const char *path, tasCourses *out, char *err, size_t errSize ) {
	char resolved[PATH_MAX];
	char baseDir[PATH_MAX];
	char *text = NULL, *slash;
	size_t len = 0;
	cJSON *root = NULL;
	const cJSON *rules, *step, *list, *item;
	int count, i = 0;

	memset( out, 0, sizeof( *out ) );
	if ( err && errSize ) err[0] = 0;
	if ( !realpath( path, resolved ) || !isRegularFile( resolved ) ) {
		setErr( err, errSize, "cannot read course list %s", path );
		return 0;
	}
	snprintf( out->path, sizeof( out->path ), "%s", resolved );
	snprintf( baseDir, sizeof( baseDir ), "%s", resolved );
	slash = strrchr( baseDir, '/' );
	if ( slash ) *slash = 0;

	text = readText( resolved, &len );
	if ( !text ) {
		setErr( err, errSize, "cannot read course list %s", resolved );
		return 0;
	}
	root = cJSON_ParseWithLength( text, len );
	if ( !root ) {
		const char *at = cJSON_GetErrorPtr();
		if ( at && at >= text && at <= text + len ) {
			size_t off = ( size_t ) ( at - text );
			size_t line = 1, col = 1, k;
			for ( k = 0; k < off && k < len; k++ ) {
				if ( text[k] == '\n' ) { line++; col = 1; } else col++;
			}
			snprintf( err, errSize, "%s: invalid JSON at line %zu column %zu", resolved, line, col );
		} else {
			setErr( err, errSize, "%s: invalid JSON", resolved );
		}
		free( text );
		return 0;
	}
	free( text );

	rules = cJSON_GetObjectItemCaseSensitive( root, "rules" );
	step = cJSON_GetObjectItemCaseSensitive( root, "stepMs" );
	list = cJSON_GetObjectItemCaseSensitive( root, "courses" );
	if ( !cJSON_IsString( rules ) || !copyString( out->rules, sizeof( out->rules ), rules->valuestring ) ) {
		setErr( err, errSize, "%s: rules must be a string", resolved );
		cJSON_Delete( root );
		return 0;
	}
	if ( !cJSON_IsNumber( step ) || step->valuedouble < 1 || step->valuedouble > 1000 ) {
		setErr( err, errSize, "%s: stepMs must be a number", resolved );
		cJSON_Delete( root );
		return 0;
	}
	out->stepMs = ( int ) step->valuedouble;
	if ( !cJSON_IsArray( list ) || ( count = cJSON_GetArraySize( list ) ) <= 0 ) {
		setErr( err, errSize, "%s: courses must be a non-empty array", resolved );
		cJSON_Delete( root );
		return 0;
	}
	out->courses = calloc( ( size_t ) count, sizeof( *out->courses ) );
	if ( !out->courses ) {
		setErr( err, errSize, "%s: out of memory", resolved );
		cJSON_Delete( root );
		return 0;
	}
	cJSON_ArrayForEach( item, list ) {
		if ( !cJSON_IsObject( item ) ) {
			snprintf( err, errSize, "%s: course %d is not an object", resolved, i );
			goto fail;
		}
		if ( !loadCourse( item, baseDir, &out->courses[i], i, out->stepMs, err, errSize ) ) goto fail;
		i++;
	}
	out->count = i;
	cJSON_Delete( root );
	return 1;

fail:
	out->count = i;
	cJSON_Delete( root );
	coursesFree( out );
	return 0;
}

void coursesFree( tasCourses *c ) {
	free( c->courses );
	c->courses = NULL;
	c->count = 0;
}

const tasCourse *coursesFind( const tasCourses *c, const char *id ) {
	int i;
	for ( i = 0; i < c->count; i++ )
		if ( !strcmp( c->courses[i].id, id ) ) return &c->courses[i];
	return NULL;
}

static int exists( const char *path ) {
	return access( path, R_OK ) == 0 && isRegularFile( path );
}

int coursesDefaultPath( const char *argv0, char *out, size_t outSize ) {
	const char *env = getenv( "PUFFLING_COURSES" );
	char exe[PATH_MAX], cwd[PATH_MAX], try[PATH_MAX * 2], *slash;

	if ( env && *env && exists( env ) ) {
		snprintf( out, outSize, "%s", env );
		return 1;
	}
	if ( argv0 && strchr( argv0, '/' ) && realpath( argv0, exe ) ) {
		slash = strrchr( exe, '/' );
		if ( slash ) *slash = 0;
		snprintf( try, sizeof( try ), "%s/../data/courses.json", exe );
		if ( exists( try ) && realpath( try, out ) ) return 1;
	}
	if ( getcwd( cwd, sizeof( cwd ) ) ) {
		snprintf( try, sizeof( try ), "%s/puffling/data/courses.json", cwd );
		if ( exists( try ) && realpath( try, out ) ) return 1;
		snprintf( try, sizeof( try ), "%s/data/courses.json", cwd );
		if ( exists( try ) && realpath( try, out ) ) return 1;
	}
	return 0;
}
