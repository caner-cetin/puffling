/* Options for one render+encode pass. movement-capture.c parses every flag
 * once and fills this; movement-render.c reads it. Keeping the parser in one
 * place is why the capture driver never builds a second argv for a child
 * renderer. */
#ifndef MOVEMENT_RENDER_H
#define MOVEMENT_RENDER_H

typedef struct {
	/* run directory: native.log, defrag/capture-stats.csv, defrag/videos */
	const char *run_dir;
	/* pipe mode reads the engine's video-pipe stream on stdin instead */
	int pipe_in;
	const char *stats;
	/* pipe mode: the engine's native.log, read for the official finish
	 * once the timer stops */
	const char *log;
	/* the run time when known before the finish (0 = unknown) */
	int run_ms;

	const char *out;
	const char *font;
	const char *route;
	const char *look;
	long long bitrate;

	int plain;
	int quiet;
	int plate;
	int sparkline;
	int progress;
	int minimap;
	int route_strip;
	int want_audio;

	int frame_dump;
	long long frame_arg;
} render_opts_t;

/* A capture sets this before render_run so a fatal renderer error still
 * tells the user the AVI parts can be re-encoded. NULL elsewhere. */
extern const char *render_error_hint;

int render_run( const render_opts_t *o );

#endif
