/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The plan archive: every finished plan's states, indexed by place and
 * speed, so a search can hand over to a run that is already known to
 * finish (an LMPC safe set), and an agent can find where the good runs
 * were fast without a demo (Go-Explore's archive).
 *
 * build/plans/<map>/archive.tsv holds one row per sampled state:
 *
 *   plan cmd steps elapsed remain run x y z vx vy vz grounded checksum env
 *
 * `plan` is a copy under build/plans/<map>/archive/, named by its run and
 * content hash, so a later edit of the source file cannot change what an
 * entry replays. `cmd` is the command index the state comes after (the
 * suffix starts there), `steps` the simulator's move count (what
 * `lattice --cut-tick` takes), `elapsed` and `remain` the run ms before and
 * after it. `env` is planEnvSignature: an entry replays only under the
 * rules it was recorded with. */
#ifndef PUFFLING_ARCHIVE_H
#define PUFFLING_ARCHIVE_H

#include "sim.h"
#include "plan.h"

typedef struct {
	char plan[256];
	int cmd, steps, elapsed, remain, run;
	vec3_t pos, vel;
	int grounded;
	int checksum;
	char env[256];
} archiveEntry;

typedef struct {
	archiveEntry *e;
	int count, cap;
	/* the xy grid the merge test reads: cell lists of entry indices */
	float cell;
	int *head, *next;
	int buckets;
	/* the suffix commands each archived plan replays, loaded on demand */
	struct archivePlan { char path[256]; simCmd *cmds; int count; } *plans;
	int planCount;
	/* per entry: the lowest search cost already verified against it, so
	 * a worse arrival at the same state is not replayed again */
	int64_t *tried;
} archive;

/* build/plans/<map>/archive.tsv for the world's BSP */
void archiveDefaultPath( const simWorld *w, char *buf, int size );

/* Replay a finished plan and add a state every `every` commands from the
 * start crossing to the finish. Re-adding the same plan replaces its rows.
 * Returns the number of rows, -1 when the plan does not finish. */
int archiveAdd( const simWorld *w, const char *planPath, const char *archivePath, int every );

/* Load the rows recorded on this map under the process's rules. */
int archiveLoad( const simWorld *w, const char *archivePath, archive *a );
void archiveFree( archive *a );

/* Index the loaded rows for archiveNear, cells of `cell` units. */
void archiveIndex( archive *a, float cell );

/* Calls back for every row within posTol (xy and z) and velTol (the
 * horizontal velocity difference) of the state, with the same ground
 * state. Stops when the callback returns nonzero. */
typedef int ( *archiveVisit )( archive *a, int index, void *ctx );
void archiveNear( archive *a, const simPlayer *p, float posTol, float velTol,
	archiveVisit visit, void *ctx );

/* The commands of row `index`'s plan from its `cmd` on. Returns the count. */
int archiveSuffix( archive *a, int index, const simCmd **cmds );

/* The same for a plan path and command index, without an archive: optim
 * reads a merged plan's suffix this way. *cmds is malloc'd. */
int archiveLoadSuffix( const char *planPath, int cmd, simCmd **cmds );

/* `puffling archive <bsp> add|list ...` */
int archiveMain( const simWorld *w, int argc, char **argv );

#endif
