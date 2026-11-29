/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The navigation graph and its cost-to-go fields.
 *
 * Nodes are Recast's walkable spans: the collision model voxelized at
 * cellSize x cellHeight, kept where a 56-unit box fits above the floor
 * and the floor is at most 45.57 degrees (MIN_WALK_NORMAL 0.7), eroded by
 * the box's half-width, and filtered to playable air (a leaf with a PVS
 * cluster, so the roof of the map's hull is not a floor). Stacked levels
 * are separate nodes in the same column, which is what the old 2D ruler
 * could not represent.
 *
 * Edges are what a runner can do from a floor:
 *   walk     Recast's 4-neighbor links (rises of at most STEPSIZE 18) and
 *            the diagonals both of whose sides are open;
 *   jump     from a floor's edge to the first floor across a gap, up to
 *            66 above (the 8 ms jump apex 48.5 plus the 18 step) or any
 *            depth below, traced with the player box along the real
 *            jump arc; the horizontal speed the gap needs is recorded,
 *            and gaps needing more than maxGapSpeed are left out;
 *   teleport and push  from every floor whose standing box touches the
 *            trigger to where the game sends the runner.
 * Floors touching a teleport or push trigger keep only that edge: the
 * game moves the runner the same command.
 *
 * Each leg's field is Dijkstra backwards from the leg's goal floors (the
 * ones whose standing or jumping box overlaps the trigger), in units of
 * travel. It is a guide for the search, not a proof: the search still has
 * to fly every edge in the real movement code. */
extern "C" {
#include "sim.h"
#include "view.h"
#include "envelope.h"
/* cm_trace.c's per-thread visit stamp (cm_local.h; that header is C-only) */
extern __thread int cmStamp;   /* C TLS: no C++ wrapper routine */
}
#include "nav.h"
#include "navgeom.h"
#include "Recast.h"

#include <algorithm>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <queue>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <string>
#include <filesystem>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/resource.h>
#include <sys/time.h>
extern "C" {
#include "sha256.h"
}

namespace {

enum EdgeKind : unsigned char { EK_WALK, EK_JUMP, EK_TELEPORT, EK_PUSH, EK_LAUNCH };

struct Edge {
	int to;
	float cost;
	float minSpeed;   // horizontal speed the move needs, 0 for none
	EdgeKind kind;
	int path;         // launch edges: the flight's sampled origins, -1 none
};

typedef std::vector<std::array<float, 3>> Flight;

typedef struct {
	std::vector<Edge> edges;
	std::vector<int> first;   // n + 1 offsets into edges, for one stage
	int last;
} EdgeStage;

void edgeStageInit( EdgeStage &s, int n ) {
	s.edges.clear();
	s.first.assign( (unsigned long)(n + 1), 0 );
	s.last = -1;
}

void edgeStageNode( EdgeStage &s, int a ) {
	if ( a == s.last ) return;
	for ( int b = s.last + 1; b <= a; b++ ) s.first[(unsigned long)(b)] = ( int )s.edges.size();
	s.last = a;
}

void edgeStageFinish( EdgeStage &s, int n ) {
	for ( int b = s.last + 1; b <= n; b++ ) s.first[(unsigned long)(b)] = ( int )s.edges.size();
}
// The jump apex over the takeoff floor and the highest lip it climbs
// (apex plus PM_StepSlideMove's STEPSIZE 18). navBuild sets both from
// navParams; the 32 ms pmove's apex is 44.87, the 8 ms one 48.5, and the
// difference decides whether a 64 unit block is a route or a wall.
float kJumpApex = 48.5f;
float kClimb = 48.5f + 18.0f;
const float kOriginOffset = 24.125f;   // origin above the floor at rest
const float kInf = 1e30f;

/* Stage timers: PUFFLING_NAV_TIMERS=1 prints how long each part of the
 * build took and the peak RSS after it. Off by default so normal output,
 * and every ruler, is unchanged. */
double navNowMs() {
	struct timeval tv;
	gettimeofday( &tv, NULL );
	return ( double )tv.tv_sec * 1000.0 + ( double )tv.tv_usec / 1000.0;
}

double navPeakRssMb() {
	struct rusage ru;
	getrusage( RUSAGE_SELF, &ru );
#if defined( __APPLE__ )
	return ( double )ru.ru_maxrss / ( 1024.0 * 1024.0 );
#else
	return ( double )ru.ru_maxrss / 1024.0;
#endif
}

bool navTimers() {
	static int on = -1;
	if ( on < 0 ) on = getenv( "PUFFLING_NAV_TIMERS" ) ? 1 : 0;
	return on == 1;
}

void navStage( const char *name, double ms ) {
	if ( !navTimers() ) return;
	printf( "nav stage: %-22s %9.1f ms  peak %7.1f MB\n", name, ms, navPeakRssMb() );
	fflush( stdout );
}

}  // namespace

struct navGraph {
	float bmin[3];
	float cs, ch;
	int w, h;
	std::vector<int> cellFirst, cellCount;   // column -> its nodes, sorted by z
	std::vector<float> x, y, z, clear;
	std::vector<float> nx, ny, nz;           // the floor's plane under the rest box
	std::vector<int> col;
	std::vector<int> outStart;               // n + 1 offsets into edges
	std::vector<Edge> edges;                 // grouped by source node
	std::vector<Flight> flights;
	std::vector<float> dist[2];
	std::vector<int> next[2];
	std::vector<float> hasteDist;            // to the nearest item_haste, when the map has one
	std::vector<int> hasteNext;
	std::vector<unsigned char> transient;    // touches a teleport or push
	std::vector<float> launchYaw;            // approach heading of the launch at a node, -999 none
	std::vector<float> flightYaw;            // the heading each flight in `flights` was flown at
	std::vector<float> flightSpeed;          // launch speed of each flight, 0 for a pad
	std::vector<int> flightSteer;            // nav's air-control policy: 0 none, 1 back,
	                                         // 2 view +90, 3 view -90, 4 forward; -1 a pad
	std::vector<int> flightPre;              // 1: one ground tick before the jump press
	float maxGapSpeed, maxLaunchSpeed;
	qboolean pads;
	qboolean nohurt;
	float jumpApex;                          // the value the graph was built with
	qboolean apexMeasured;                   // 1 when --apex measured chose it
	qboolean cached;                         // loaded from .cache/nav; edges are the chosen ones
	int threads;
	int legs;
};

/* A node's outgoing edges. The flat store is grouped by source, so this
 * is the only way to read them; outStart has n + 1 entries. */
struct EdgeSpan {
	const Edge *p, *q;
	const Edge *begin() const { return p; }
	const Edge *end() const { return q; }
	size_t size() const { return ( size_t )( q - p ); }
	bool empty() const { return p == q; }
	const Edge &operator[]( size_t i ) const { return p[i]; }
};

EdgeSpan outEdges( const navGraph *g, int a ) {
	return { g->edges.data() + g->outStart[(unsigned long)(a)], g->edges.data() + g->outStart[(unsigned long)(a + 1)] };
}

/* The routing cache: one mmap-able file per BSP and parameter set, with
 * the node arrays and the solved fields. Consumers load it instead of
 * voxelizing the map and flying every launch. The layout is a fixed
 * header followed by little-endian (host-order) arrays in this order:
 *   col[n] x[n] y[n] z[n] clear[n]
 *   for each leg: dist[n] next[n]
 *   [hasteDist[n] hasteNext[n]]
 *   for each leg: chosenKind[n] chosenPath[n]
 *   [hasteKind[n] hastePath[n]]
 *   flights: yaw speed steer pre pointCount points[count][3]
 * The chosen kind/path is the edge the leg's next pointer uses. It is
 * all navWriteRuler needs to print a launch or teleport annotation
 * without rebuilding the whole edge store.
 *
 * Every section starts on an 8-byte boundary. The writer pads between
 * sections and the reader skips the same padding; chosenKind is n bytes,
 * so without that an n not a multiple of 4 would leave chosenPath and
 * every following int32/float array misaligned, and a typed read through
 * the mmap would be undefined behavior. Bumping the format (it is part of
 * the cache key) makes pre-padding caches miss and regenerate.
 */
const uint32_t kNavCacheFormat = 5;
const uint32_t kNavAlgorithm = 2;   /* 2: ramp sites fly both jump ticks */
const char kNavMagic[8] = { 'T', 'A', 'S', 'N', 'A', 'V', '0', '1' };

struct NavCacheHeader {
	char magic[8];
	uint32_t format;
	uint32_t algorithm;
	int32_t bspChecksum;
	int32_t simStepMs;
	int32_t legs;
	uint32_t n;
	int32_t w, h;
	float gravity;
	float cs, ch;
	float maxGapSpeed, maxLaunchSpeed;
	float apexValue;
	float bmin[3];
	uint32_t apexMeasured;
	uint32_t pads;
	uint32_t nohurt;
	uint32_t hasHaste;
	uint32_t flightCount;
	uint32_t reserved[8];
};
static_assert( sizeof( NavCacheHeader ) == 128, "cache header stays at 128 bytes" );

namespace {

bool inPlayableAir( float x, float y, float z ) {
	vec3_t p = { x, y, z };
	if ( CM_PointContents( p, 0 ) & MASK_PLAYERSOLID ) return false;
	return CM_LeafCluster( CM_PointLeafnum( p ) ) >= 0;
}

/* A floor at or below a hurt volume's top, inside its footprint, is only
 * reachable through the damage: kragle-funrun's pit floor at z -1448 sits
 * under a 9999-damage slab that covers the whole map below z -896. The
 * engine kills the runner there, so the nav graph must not offer it. */
bool underHurt( const simWorld *w, float x, float y, float z, bool prune ) {
	if ( !prune ) return false;
	for ( int i = 0; i < w->nHurts; i++ ) {
		const simHurt *h = &w->hurts[i];
		if ( x + 15.0f < h->mins[0] || x - 15.0f > h->maxs[0] ) continue;
		if ( y + 15.0f < h->mins[1] || y - 15.0f > h->maxs[1] ) continue;
		if ( z < h->maxs[2] ) return true;
	}
	return false;
}

bool boxOpen( const float *a, const float *b ) {
	static const vec3_t mins = { -14, -14, -24 }, maxs = { 14, 14, 32 };
	trace_t tr;
	simTraceBox( &tr, a, b, mins, maxs, MASK_PLAYERSOLID );
	return !tr.startsolid && tr.fraction >= 1.0f;
}

int column( const navGraph *g, float x, float y ) {
	int cx = ( int )floorf( ( x - g->bmin[0] ) / g->cs ), cy = ( int )floorf( ( y - g->bmin[1] ) / g->cs );
	if ( cx < 0 || cy < 0 || cx >= g->w || cy >= g->h ) return -1;
	return cx + cy * g->w;
}

/* the floor a runner at this origin is over: the highest one at or
 * below the feet (a hair of slack for step-ups), in its column or, over
 * a gap or an eroded edge, the nearest one around it */
int locate( const navGraph *g, const float *origin ) {
	float feet = origin[2] - kOriginOffset + 4.0f;
	int c = column( g, origin[0], origin[1] );
	if ( c >= 0 ) {
		int best = -1;
		for ( int i = 0; i < g->cellCount[(unsigned long)(c)]; i++ ) {
			int n = g->cellFirst[(unsigned long)(c)] + i;
			if ( g->z[(unsigned long)(n)] <= feet ) best = n;
		}
		if ( best >= 0 ) return best;
	}
	{
		int cx = ( int )floorf( ( origin[0] - g->bmin[0] ) / g->cs ), cy = ( int )floorf( ( origin[1] - g->bmin[1] ) / g->cs );
		int best = -1;
		float bestD = kInf;
		for ( int r = 1; r <= 8 && best < 0; r++ ) {
			for ( int dy = -r; dy <= r; dy++ ) {
				for ( int dx = -r; dx <= r; dx++ ) {
					if ( std::max( abs( dx ), abs( dy ) ) != r ) continue;
					int x = cx + dx, y = cy + dy;
					if ( x < 0 || y < 0 || x >= g->w || y >= g->h ) continue;
					int cc = x + y * g->w;
					for ( int i = 0; i < g->cellCount[(unsigned long)(cc)]; i++ ) {
						int n = g->cellFirst[(unsigned long)(cc)] + i;
						if ( g->z[(unsigned long)(n)] > feet ) continue;
						float d = hypotf( g->x[(unsigned long)(n)] - origin[0], g->y[(unsigned long)(n)] - origin[1] ) + ( feet - g->z[(unsigned long)(n)] ) * 0.25f;
						if ( d < bestD ) { bestD = d; best = n; }
					}
				}
			}
		}
		return best;
	}
}

/* the jump from a to b, traced with the player box. Rises above the
 * apex climb over the lip the way PM_StepSlideMove does: up to the apex,
 * across 18 higher, then down onto the floor. Everything else flies the
 * real arc (vz 270, gravity 800) at the speed that lands it. */
bool jumpOpen( const navGraph *g, int a, int b, float *needSpeed ) {
	float dz = g->z[(unsigned long)(b)] - g->z[(unsigned long)(a)];
	float D = hypotf( g->x[(unsigned long)(b)] - g->x[(unsigned long)(a)], g->y[(unsigned long)(b)] - g->y[(unsigned long)(a)] );
	float slack = std::max( 0.0f, D - g->cs );   // take off and land at the floors' edges
	/* the rest heights are the full box's; the traces' narrower box
	 * would start inside a slope at them, so lift both ends a little */
	float A[3] = { g->x[(unsigned long)(a)], g->y[(unsigned long)(a)], g->z[(unsigned long)(a)] + kOriginOffset + 1.5f };
	float B[3] = { g->x[(unsigned long)(b)], g->y[(unsigned long)(b)], g->z[(unsigned long)(b)] + kOriginOffset + 1.5f };
	if ( dz > kClimb ) return false;
	if ( dz > kJumpApex - 2.0f ) {
		float up[3] = { A[0], A[1], A[2] + kClimb + 1.0f }, over[3] = { B[0], B[1], A[2] + kClimb + 1.0f };
		*needSpeed = 0;
		/* erosion keeps both floors' nodes 15+ units off the lip, so
		 * a wall-side climb spans up to two box widths between them */
		return slack <= 56.0f && boxOpen( A, up ) && boxOpen( up, over ) && boxOpen( over, B );
	}
	{
		/* the arc at the speed the gap needs, and never under running
		 * speed: a faster runner is over the target sooner and higher,
		 * and falls the rest straight down onto it */
		float disc = 270.0f * 270.0f - 1600.0f * dz;
		float T = ( 270.0f + sqrtf( std::max( 0.0f, disc ) ) ) / 800.0f;
		float need = slack / T, vh = std::max( need, 320.0f );
		float T1 = std::min( T, D / vh );
		float prev[3] = { A[0], A[1], A[2] };
		*needSpeed = need;
		for ( int k = 1; k <= 12; k++ ) {
			float t = T1 * (float)(k) / 12.0f, f = ( float )k / 12.0f;
			float p[3] = { A[0] + ( B[0] - A[0] ) * f, A[1] + ( B[1] - A[1] ) * f, A[2] + 270.0f * t - 400.0f * t * t };
			if ( p[2] < B[2] ) p[2] = B[2];
			if ( !boxOpen( prev, p ) ) {
				if ( getenv( "PUFFLING_NAV_PAIR_TRACE" ) ) {
					static const vec3_t mins = { -14, -14, -24 }, maxs = { 14, 14, 32 };
					trace_t tr;
					simTraceBox( &tr, prev, p, mins, maxs, MASK_PLAYERSOLID );
					printf( "  arc blocked k %d: %.1f %.1f %.1f -> %.1f %.1f %.1f solid %d frac %.3f n %.2f %.2f %.2f\n", k,
						(double)(prev[0]), (double)(prev[1]), (double)(prev[2]), (double)(p[0]), (double)(p[1]), (double)(p[2]), tr.startsolid, (double)(tr.fraction), (double)(tr.plane.normal[0]), (double)(tr.plane.normal[1]), (double)(tr.plane.normal[2]) );
				}
				return false;
			}
			memcpy( prev, p, sizeof( prev ) );
		}
		return prev[2] <= B[2] + 0.01f || boxOpen( prev, B );
	}
}

bool boxTouches( const navGraph *g, int n, const float *mins, const float *maxs, float extraUp ) {
	float half = 15.0f + g->cs * 0.5f;
	float z0 = g->z[(unsigned long)(n)], z1 = g->z[(unsigned long)(n)] + 56.0f + extraUp;
	return g->x[(unsigned long)(n)] + half > mins[0] && g->x[(unsigned long)(n)] - half < maxs[0]
		&& g->y[(unsigned long)(n)] + half > mins[1] && g->y[(unsigned long)(n)] - half < maxs[1]
		&& z1 > mins[2] && z0 < maxs[2];
}

/* The addEdge rule, applied to a node's slice of the flat store: at most
 * one edge per (node, to), and the cheaper one wins. */
void mergeEdge( std::vector<Edge> &edges, int nodeStart, const Edge &e ) {
	for ( int i = nodeStart; i < ( int )edges.size(); i++ )
		if ( edges[(unsigned long)(i)].to == e.to ) {
			if ( e.cost < edges[(unsigned long)(i)].cost ) edges[(unsigned long)(i)] = e;
			return;
		}
	edges.push_back( e );
}

void buildJumps( navGraph *g, const std::vector<int> &walkNear, EdgeStage &stage ) {
	const int rays = 32;
	/* A flat jump flies 0.675 s at the takeoff speed, so 1600 ups only
	 * covers 1080 units; a gap with a drop stays airborne longer. Sweep
	 * far enough to see the map's speed chain (kragle-funrun's 1,572 to
	 * 1,896-unit flat gaps) and let jumpOpen's need reject what the cap
	 * cannot supply. */
	const float range = std::min( 1700.0f, g->maxGapSpeed * 1.0625f );
	int added = 0, rejected = 0, tooFast = 0;
	for ( int a = 0; a < ( int )g->x.size(); a++ ) {
		edgeStageNode( stage, a );
		if ( g->transient[(unsigned long)(a)] ) continue;
		/* only floor edges launch jumps: a node with all four walk links
		 * is inside a floor, and its neighbors cover its jumps */
		int walks = walkNear[(unsigned long)(a)];
		if ( walks >= 8 ) continue;
		for ( int r = 0; r < rays; r++ ) {
			float ang = (float)(r) * 2.0f * ( float )M_PI / rays, dx = cosf( ang ), dy = sinf( ang );
			int lastCol = g->col[(unsigned long)(a)];
			bool crossed = false;   /* past the end of the takeoff floor */
			bool triedDrop = false;
			for ( float s = g->cs * 0.5f; s <= range; s += g->cs * 0.5f ) {
				float px = g->x[(unsigned long)(a)] + dx * s, py = g->y[(unsigned long)(a)] + dy * s;
				int c = column( g, px, py );
				if ( c < 0 ) break;
				if ( c == lastCol ) continue;
				lastCol = c;
				/* floor continuing at this level: the runner may run on a
				 * little (a diagonal rim narrows before it ends), but a
				 * long run of floor means no gap this way within reach */
				bool level = false;
				int target = -1;
				for ( int i = 0; i < g->cellCount[(unsigned long)(c)]; i++ ) {
					int n = g->cellFirst[(unsigned long)(c)] + i;
					float dz = g->z[(unsigned long)(n)] - g->z[(unsigned long)(a)];
					if ( fabsf( dz ) <= 18.0f ) level = true;
					if ( dz <= kClimb ) target = n;   // highest reachable floor in the column
				}
				if ( !crossed ) {
					if ( level ) {
						if ( s > 96.0f ) break;
						continue;
					}
					crossed = true;
				}
				/* floors only above reach (a level overhead, or a wall
				 * top): keep going, the box trace rejects real walls */
				if ( target < 0 ) continue;
				/* a drop is one landing; the same level or higher across
				 * the gap is another, so a drop does not end the ray (only
				 * the first drop on a ray is tried: the floor under a pit
				 * repeats in every column) */
				bool drop = g->z[(unsigned long)(target)] - g->z[(unsigned long)(a)] < -18.0f;
				if ( drop && triedDrop ) continue;
				float need = 0;
				if ( jumpOpen( g, a, target, &need ) ) {
					if ( need > g->maxGapSpeed ) tooFast++;
					else {
						stage.edges.push_back( { target, s, need, EK_JUMP, -1 } );
						added++;
					}
				} else rejected++;
				if ( drop ) { triedDrop = true; continue; }
				break;
			}
		}
	}
	edgeStageFinish( stage, ( int )g->x.size() );
	printf( "nav: %d jump/drop edges (%d blocked by geometry, %d needing over %.0f ups)\n", added, rejected, tooFast, (double)(g->maxGapSpeed) );
}

/* the push pad's arc: the launch velocity is SET, so every runner flies
 * the same parabola from wherever on the pad; fly it from the pad's
 * center until the box lands on a floor */
int pushLanding( const navGraph *g, const simPush *p ) {
	float pos[3] = { ( p->mins[0] + p->maxs[0] ) * 0.5f, ( p->mins[1] + p->maxs[1] ) * 0.5f, p->mins[2] + kOriginOffset };
	float v[3] = { p->launch[0], p->launch[1], p->launch[2] };
	for ( int k = 0; k < 2000; k++ ) {
		float nx[3] = { pos[0] + v[0] * 0.008f, pos[1] + v[1] * 0.008f, pos[2] + ( v[2] - 3.2f ) * 0.008f };
		static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
		trace_t tr;
		v[2] -= 6.4f;
		simTraceBox( &tr, pos, nx, mins, maxs, MASK_PLAYERSOLID );
		if ( tr.fraction < 1.0f ) {
			if ( tr.plane.normal[2] >= 0.7f ) return locate( g, tr.endpos );
			/* a wall: slide on, the way the movement would */
			float d = DotProduct( v, tr.plane.normal );
			for ( int i = 0; i < 3; i++ ) v[i] -= d * tr.plane.normal[i];
			memcpy( pos, tr.endpos, sizeof( pos ) );
			continue;
		}
		memcpy( pos, nx, sizeof( pos ) );
	}
	return -1;
}

/* A teleport volume that floats over a pit has no floor whose standing box
 * touches it, so the graph's exact-touch edges never find it. The game
 * still lets a runner run or jump off an edge above it: the pmove moves
 * the box through the trigger and G_TouchTriggers teleports. Fly the real
 * movement from each floor edge over the pad, in the directions the floor
 * ends, and add an edge to the destination of whichever teleport fired.
 * kragle-funrun's four pads are nets over its pits: t3, t6 and t7 at
 * z 2239..2305 and t9 at z 2175..2241 and 895..961. */
struct PadFlight {
	int tp;          /* the teleport index that fired */
	float yaw;       /* the direction the runway was flown at */
	float travel;    /* horizontal distance before the touch */
	Flight flight;   /* the sampled path, for the ruler's aim */
};

/* The pad's approach: a jump off the floor edge, flown with the real
 * pmove so the trigger test is the game's own box overlap. */
bool padJumpFlight( const navGraph *g, const simWorld *w, int a, float yaw,
	int *tp, float *travel, Flight *flight ) {
	simPlayer p;
	simCmd cmd;
	float rad = yaw * ( float )M_PI / 180.0f, px, py;
	memset( &p, 0, sizeof( p ) );
	p.ps.pm_type = PM_NORMAL;
	p.ps.origin[0] = g->x[(unsigned long)(a)];
	p.ps.origin[1] = g->y[(unsigned long)(a)];
	p.ps.origin[2] = g->z[(unsigned long)(a)] + kOriginOffset;
	p.ps.velocity[0] = cosf( rad ) * 320.0f;
	p.ps.velocity[1] = sinf( rad ) * 320.0f;
	p.ps.speed = 320;
	p.ps.gravity = 800;
	p.ps.stats[STAT_HEALTH] = 100;
	p.ps.groundEntityNum = ENTITYNUM_WORLD;
	p.ps.viewangles[YAW] = yaw;
	p.trigSteps = -1;
	p.lastTeleport = -1;
	memset( &cmd, 0, sizeof( cmd ) );
	cmd.yaw = yaw;
	cmd.forward = 127;
	cmd.up = 127;
	*tp = -1;
	*travel = 0;
	px = p.ps.origin[0];
	py = p.ps.origin[1];
	for ( int k = 0; k < 500; k++ ) {
		simStep( w, &p, &cmd );
		*travel += hypotf( p.ps.origin[0] - px, p.ps.origin[1] - py );
		if ( k % 6 == 0 ) flight->push_back( { p.ps.origin[0], p.ps.origin[1], p.ps.origin[2] } );
		px = p.ps.origin[0];
		py = p.ps.origin[1];
		if ( p.lastTeleport >= 0 ) {
			*tp = p.lastTeleport;
			return true;
		}
		if ( p.dead ) return false;
		if ( k == 0 ) cmd.up = 0;
		if ( k >= 3 && simGrounded( &p.ps ) ) return false;
		if ( p.ps.origin[2] < g->z[(unsigned long)(a)] - 4096.0f ) return false;
	}
	return false;
}

/* The pads below a floor edge: a pad box whose footprint is ahead of the
 * edge and whose top is below the floor. The flight itself decides
 * whether the box really reaches it. */
bool padBelowEdge( const navGraph *g, const simWorld *w, int a, float yaw ) {
	float px = g->x[(unsigned long)(a)] + cosf( yaw * ( float )M_PI / 180.0f ) * 16.0f;
	float py = g->y[(unsigned long)(a)] + sinf( yaw * ( float )M_PI / 180.0f ) * 16.0f;
	for ( int t = 0; t < w->nTeleports; t++ ) {
		const simTeleport *tp = &w->teleports[t];
		for ( int b = 0; b < tp->boxCount; b++ ) {
			const float *mn = tp->boxMins[b], *mx = tp->boxMaxs[b];
			if ( px < mn[0] - 64.0f || px > mx[0] + 64.0f ) continue;
			if ( py < mn[1] - 64.0f || py > mx[1] + 64.0f ) continue;
			if ( mx[2] >= g->z[(unsigned long)(a)] - 2.0f ) continue;   /* the pad must be below the floor */
			if ( g->z[(unsigned long)(a)] - mx[2] > 4096.0f ) continue;
			return true;
		}
	}
	return false;
}

void buildPadEdges( navGraph *g, const simWorld *w, const int *dest,
	const std::vector<int> &walkStart, const std::vector<int> &walkTo,
	const std::vector<int> &walkNear, EdgeStage &stage ) {
	static const float dirs[8][2] = {
		{ 1, 0 }, { 0.70710678f, 0.70710678f }, { 0, 1 }, { -0.70710678f, 0.70710678f },
		{ -1, 0 }, { -0.70710678f, -0.70710678f }, { 0, -1 }, { 0.70710678f, -0.70710678f },
	};
	struct Site { int a; float yaw; };
	std::vector<Site> sites;
	int n = ( int )g->x.size();
	for ( int a = 0; a < n; a++ ) {
		if ( g->transient[(unsigned long)(a)] ) continue;
		if ( walkNear[(unsigned long)(a)] >= 8 ) continue;   /* interior: no edge to run off */
		for ( int r = 0; r < 8; r++ ) {
			/* the floor continues in this direction: no fall here */
			bool walkOn = false;
			for ( int k = walkStart[(unsigned long)(a)]; k < walkStart[(unsigned long)(a + 1)]; k++ ) {
				int b = walkTo[(unsigned long)(k)] & 0x7fffffff;
				float dx, dy, len;
				if ( fabsf( g->z[(unsigned long)(b)] - g->z[(unsigned long)(a)] ) > 18.0f ) continue;
				dx = g->x[(unsigned long)(b)] - g->x[(unsigned long)(a)];
				dy = g->y[(unsigned long)(b)] - g->y[(unsigned long)(a)];
				len = hypotf( dx, dy );
				if ( len < 0.01f ) continue;
				if ( ( dx * dirs[r][0] + dy * dirs[r][1] ) / len > 0.707f ) { walkOn = true; break; }
			}
			if ( walkOn ) continue;
			float yaw = (float)(r) * 45.0f;
			if ( !padBelowEdge( g, w, a, yaw ) ) continue;
			sites.push_back( { a, yaw } );
		}
	}
	struct Found { int tp; float travel; Flight flight; };
	std::vector<std::vector<Found>> found( sites.size() );
	std::atomic<size_t> next( 0 );
	int threads = std::max( 1, g->threads );
	std::vector<std::thread> pool;
	for ( int t = 0; t < threads; t++ ) {
		pool.emplace_back( [&, t]() {
			cmStamp = ( t + 1 ) << 28;
			for ( size_t i = next++; i < sites.size(); i = next++ ) {
				const Site &st = sites[i];
				int tp;
				float travel;
				Flight flight;
				if ( !padJumpFlight( g, w, st.a, st.yaw, &tp, &travel, &flight ) ) continue;
				if ( tp < 0 || dest[tp] < 0 || dest[tp] == st.a ) continue;
				found[i].push_back( { tp, travel, std::move( flight ) } );
			}
		} );
	}
	for ( std::thread &th : pool ) th.join();
	int edges = 0;
	for ( size_t i = 0; i < sites.size(); i++ ) {
		edgeStageNode( stage, sites[i].a );
		for ( Found &f : found[i] ) {
			g->flights.push_back( std::move( f.flight ) );
			g->flightYaw.push_back( sites[i].yaw );
			g->flightSpeed.push_back( 0.0f );
			g->flightSteer.push_back( -1 );
			g->flightPre.push_back( -1 );
			stage.edges.push_back( { dest[f.tp], f.travel, 0, EK_TELEPORT,
				( int )g->flights.size() - 1 } );
			edges++;
		}
	}
	edgeStageFinish( stage, n );
	printf( "nav: %zu pad approaches flown, %d pad edges\n", sites.size(), edges );
}

/* Teleport triggers: a floor whose standing box touches one keeps only
 * that edge, because the game moves the runner the same command. The
 * plan is made before the walk edges are written, so a transient floor
 * is never given walks it would immediately lose. */
void planTeleports( navGraph *g, const simWorld *w, int *dest,
	std::vector<int> &triggerTo, std::vector<unsigned char> &triggerKind ) {
	int n = ( int )g->x.size();
	for ( int t = 0; t < 16; t++ ) dest[t] = -1;
	for ( int t = 0; t < w->nTeleports; t++ ) {
		const simTeleport *tp = &w->teleports[t];
		float d[3] = { tp->dest[0], tp->dest[1], tp->dest[2] + 1.0f };
		int from = 0;
		dest[t] = locate( g, d );
		if ( dest[t] < 0 ) {
			printf( "nav: teleport %d destination %.0f %.0f %.0f has no floor\n", t,
				(double)(tp->dest[0]), (double)(tp->dest[1]), (double)(tp->dest[2]) );
			continue;
		}
		for ( int a = 0; a < n; a++ ) {
			bool touch = false;
			for ( int b = 0; b < tp->boxCount && !touch; b++ )
				touch = boxTouches( g, a, tp->boxMins[b], tp->boxMaxs[b], 0 );
			if ( !touch ) continue;
			g->transient[(unsigned long)(a)] = 1;
			triggerTo[(unsigned long)(a)] = dest[t];
			triggerKind[(unsigned long)(a)] = EK_TELEPORT;
			from++;
		}
		printf( "nav: teleport %d -> %.0f %.0f %.0f from %d floors\n", t, (double)(tp->dest[0]), (double)(tp->dest[1]), (double)(tp->dest[2]), from );
	}
}

/* Push triggers run after the pads, as they always have: a floor that
 * touches a push keeps only the push edge, even when a pad edge was
 * staged for it, so the pad's flight stays in the flight list unused. */
void planPushes( navGraph *g, const simWorld *w,
	std::vector<int> &triggerTo, std::vector<unsigned char> &triggerKind,
	std::vector<unsigned char> &pushTransient ) {
	int n = ( int )g->x.size();
	for ( int p = 0; p < w->nPushes; p++ ) {
		int to = pushLanding( g, &w->pushes[p] ), from = 0;
		if ( to < 0 ) { printf( "nav: push %d lands nowhere\n", p ); continue; }
		for ( int a = 0; a < n; a++ ) {
			bool touch = false;
			for ( int b = 0; b < w->pushes[p].boxCount && !touch; b++ )
				touch = boxTouches( g, a, w->pushes[p].boxMins[b], w->pushes[p].boxMaxs[b], 0 );
			if ( !touch ) continue;
			pushTransient[(unsigned long)(a)] = 1;
			triggerTo[(unsigned long)(a)] = to;
			triggerKind[(unsigned long)(a)] = EK_PUSH;
			from++;
		}
		printf( "nav: push %d -> %.0f %.0f %.0f from %d floors\n", p, (double)(g->x[(unsigned long)(to)]), (double)(g->y[(unsigned long)(to)]), (double)(g->z[(unsigned long)(to)]), from );
	}
}

/* Launch edges: moves only speed makes, found by flying the real movement
 * code. A floor's edge facing a slope (a ramp it can ride, or a steep
 * face it can only be thrown by) jumps at it at a ladder of speeds, with
 * four air controls (none, back, and both sides: air control turns a
 * runner around over a second or two of flight), and wherever the
 * flight comes down that a standing jump or a gap jump could not reach
 * is a launch edge carrying the slowest speed that got there. cpm_1's
 * climb to its upper level is one: the east bowl's 0.6 slope throws a
 * 2000+ ups runner up its shaft. */
struct LaunchSite { int a; float yaw; int pre; };

void launchFly( const navGraph *g, const simWorld *w, int a, float yaw, float speed, int steer,
	int pre, int *landing, float *travel, Flight *flight ) {
	simPlayer p;
	simCmd cmd;
	float rad = yaw * ( float )M_PI / 180.0f, prev[2];
	memset( &p, 0, sizeof( p ) );
	p.ps.pm_type = PM_NORMAL;
	p.ps.origin[0] = g->x[(unsigned long)(a)];
	p.ps.origin[1] = g->y[(unsigned long)(a)];
	p.ps.origin[2] = g->z[(unsigned long)(a)] + kOriginOffset;
	p.ps.velocity[0] = cosf( rad ) * speed;
	p.ps.velocity[1] = sinf( rad ) * speed;
	p.ps.speed = 320;
	p.ps.gravity = 800;
	p.ps.stats[STAT_HEALTH] = 100;
	p.ps.groundEntityNum = ENTITYNUM_WORLD;
	p.ps.viewangles[YAW] = yaw;
	p.trigSteps = -1;
	memset( &cmd, 0, sizeof( cmd ) );
	cmd.yaw = yaw;
	cmd.up = pre ? 0 : 127;
	*landing = -1;
	*travel = 0;
	prev[0] = p.ps.origin[0];
	prev[1] = p.ps.origin[1];
	for ( int k = 0; k < 500; k++ ) {
		simStep( w, &p, &cmd );
		*travel += hypotf( p.ps.origin[0] - prev[0], p.ps.origin[1] - prev[1] );
		if ( k % 6 == 0 ) flight->push_back( { p.ps.origin[0], p.ps.origin[1], p.ps.origin[2] } );
		prev[0] = p.ps.origin[0];
		prev[1] = p.ps.origin[1];
		if ( p.dead ) return;
		if ( k == 0 ) {
			cmd.up = pre ? 127 : 0;
			if ( steer ) {
				cmd.forward = 127;
				cmd.yaw = yaw + ( steer == 1 ? 180.0f : steer == 2 ? 90.0f : steer == 3 ? -90.0f : 0.0f );
			}
		}
		if ( k == 1 && pre ) cmd.up = 0;
		if ( k >= 3 && simGrounded( &p.ps ) ) {
			*landing = locate( g, p.ps.origin );
			return;
		}
		if ( p.ps.origin[2] < g->z[(unsigned long)(a)] - 2000.0f ) return;
	}
}

void buildLaunches( navGraph *g, const simWorld *w, const std::vector<int> &walkNear, EdgeStage &stage ) {
	static const float speedsDefault[] = { 500, 800, 1100, 1400, 1800, 2200, 2700, 3300 };
	/* The ramp-face flight's 1450 to 1475 ups band sits between 1400 and
	 * 1800; the opt-in fan tests it. The default keeps the old grid so
	 * existing rulers stay byte-identical. */
	static const float speedsFan[] = { 500, 800, 1100, 1400, 1500, 1600, 1800, 2200, 2700, 3300 };
	std::vector<LaunchSite> sites;
	int n = ( int )g->x.size();
	const int rampFan = getenv( "PUFFLING_NAV_RAMP_FAN" ) ? 1 : 0;
	const float *speeds = rampFan ? speedsFan : speedsDefault;
	const int speedCount = rampFan
		? ( int )( sizeof( speedsFan ) / sizeof( speedsFan[0] ) )
		: ( int )( sizeof( speedsDefault ) / sizeof( speedsDefault[0] ) );
	const int steerCount = rampFan ? 5 : 4;   /* 4 is air forward at the takeoff yaw */
	g->launchYaw.assign( (unsigned long)(n), -999.0f );
	for ( int a = 0; a < n; a++ ) {
		if ( g->transient[(unsigned long)(a)] ) continue;
		int cx = g->col[(unsigned long)(a)] % g->w, cy = g->col[(unsigned long)(a)] / g->w;
		/* PUFFLING_NAV_RAMP_FAN: a ramp face is a launch site wherever it
		 * stands. The flight needs the slope's vertical redirect in its
		 * first ticks, and kragle-funrun's 44 ramp ends in a catwalk, so
		 * its top edge has a full walk neighborhood and no site. The fan
		 * also adds the 50-degree heading and the one-tick ground run
		 * that ramp's flight to platform 61 needs. Opt-in; the default
		 * graph is unchanged. */
		if ( rampFan && g->nz[(unsigned long)(a)] < 0.99f && g->nz[(unsigned long)(a)] >= 0.7f ) {
			float yaw = atan2f( -g->ny[(unsigned long)(a)], -g->nx[(unsigned long)(a)] ) * 180.0f / ( float )M_PI;
			static const float fan[] = { 0.0f, -45.0f, 45.0f, -50.0f, 50.0f };
			for ( float f : fan ) sites.push_back( { a, yaw + f, 1 } );
			continue;
		}
		if ( ( cx & 1 ) || ( cy & 1 ) ) continue;   /* a 16-unit lattice is plenty */
		int walks = walkNear[(unsigned long)(a)];
		/* the top edge of a ramp: launch uphill off it */
		if ( walks < 8 && g->nz[(unsigned long)(a)] < 0.99f && g->nz[(unsigned long)(a)] >= 0.7f ) {
			float yaw = atan2f( -g->ny[(unsigned long)(a)], -g->nx[(unsigned long)(a)] ) * 180.0f / ( float )M_PI;
			/* A ramp's top edge is a launch site twice. Jumping on the
			 * first tick leaves before PM_WalkMove has ridden the slope,
			 * so the jump gets 270 ups and no redirect. One ground tick
			 * first converts the horizontal speed through the slope and
			 * can be a third shorter in the speed it needs. kragle's lip
			 * is 1470 on the first tick and 1100 on the second. */
			sites.push_back( { a, yaw, 0 } );
			sites.push_back( { a, yaw, 1 } );
			continue;
		}
		/* facing a sloped face: jump at it. Recast climbs even faces too
		 * steep to stand on in 18-unit steps, so the floors in front of
		 * one need not be edges of the graph (cpm_1's east bowl, nz 0.6) */
		if ( g->nz[(unsigned long)(a)] < 0.99f ) continue;
		for ( int r = 0; r < 16; r++ ) {
			float ang = (float)(r) * 22.5f, rad = ang * ( float )M_PI / 180.0f;
			static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
			vec3_t from = { g->x[(unsigned long)(a)], g->y[(unsigned long)(a)], g->z[(unsigned long)(a)] + kOriginOffset + 1.5f };
			vec3_t to = { from[0] + cosf( rad ) * 96.0f, from[1] + sinf( rad ) * 96.0f, from[2] };
			trace_t tr;
			simTraceBox( &tr, from, to, mins, maxs, MASK_PLAYERSOLID );
			if ( tr.startsolid || tr.fraction >= 1.0f ) continue;
			/* any sloped face: a walkable ramp throws a fast runner as
			 * surely as a steep one (cpm_1's bowl corners are 0.73) */
			if ( tr.plane.normal[2] > 0.05f && tr.plane.normal[2] < 0.99f )
				sites.push_back( { a, ang, 0 } );
		}
	}
	struct Found { int land; float speed, travel; Flight flight; int steer, pre; };
	std::vector<std::vector<Found>> found( sites.size() );
	std::atomic<size_t> next( 0 );
	int threads = std::max( 1, g->threads );
	std::vector<std::thread> pool;
	for ( int t = 0; t < threads; t++ ) {
		pool.emplace_back( [&, t]() {
			/* each worker owns a range of the collision visit stamps */
			cmStamp = ( t + 1 ) << 28;
			for ( size_t i = next++; i < sites.size(); i = next++ ) {
				const LaunchSite &st = sites[i];
				for ( int spi = 0; spi < speedCount; spi++ ) {
					float sp = speeds[spi];
					if ( sp > g->maxLaunchSpeed ) break;
					for ( int steer = 0; steer < steerCount; steer++ ) {
						int land;
						float travel;
						Flight flight;
						launchFly( g, w, st.a, st.yaw, sp, steer, st.pre, &land, &travel, &flight );
						if ( land < 0 || land == st.a ) continue;
						float across = hypotf( g->x[(unsigned long)(land)] - g->x[(unsigned long)(st.a)], g->y[(unsigned long)(land)] - g->y[(unsigned long)(st.a)] );
						if ( g->z[(unsigned long)(land)] <= g->z[(unsigned long)(st.a)] + kClimb && across <= 512.0f ) continue;
						bool dup = false;
						for ( const Found &f : found[i] )
							if ( hypotf( g->x[(unsigned long)(f.land)] - g->x[(unsigned long)(land)], g->y[(unsigned long)(f.land)] - g->y[(unsigned long)(land)] ) < 64.0f
								&& fabsf( g->z[(unsigned long)(f.land)] - g->z[(unsigned long)(land)] ) < 32.0f ) { dup = true; break; }
						if ( !dup ) found[i].push_back( { land, sp, travel, std::move( flight ), steer, st.pre } );
					}
				}
			}
		} );
	}
	for ( std::thread &th : pool ) th.join();
	int added = 0;
	for ( size_t i = 0; i < sites.size(); i++ ) {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wfloat-equal"
		/* -999 is the "no launch yaw recorded" sentinel; exact test. */
		if ( g->launchYaw[(unsigned long)(sites[i].a)] == -999.0f )
			g->launchYaw[(unsigned long)(sites[i].a)] = sites[i].yaw;
#pragma clang diagnostic pop
	}
	for ( size_t i = 0; i < sites.size(); i++ ) {
		edgeStageNode( stage, sites[i].a );
		for ( Found &f : found[i] ) {
			g->flights.push_back( std::move( f.flight ) );
			g->flightYaw.push_back( sites[i].yaw );
			g->flightSpeed.push_back( f.speed );
			g->flightSteer.push_back( f.steer );
			g->flightPre.push_back( f.pre );
			/* speed is the scarce thing: every ups above a routine 1200
			 * costs a unit, so the route takes the slowest launch that
			 * lands anywhere useful */
			stage.edges.push_back( { f.land, f.travel + std::max( 0.0f, f.speed - 1200.0f ), f.speed,
				EK_LAUNCH, ( int )g->flights.size() - 1 } );
			added++;
		}
	}
	edgeStageFinish( stage, n );
	printf( "nav: %zu launch sites, %d launch edges (up to %.0f ups)\n", sites.size(), added, (double)(g->maxLaunchSpeed) );
	if ( getenv( "PUFFLING_NAV_SITES" ) )
		for ( const LaunchSite &st : sites )
			printf( "  site %.0f %.0f z %.0f yaw %.0f\n", (double)(g->x[(unsigned long)(st.a)]), (double)(g->y[(unsigned long)(st.a)]), (double)(g->z[(unsigned long)(st.a)]), (double)(st.yaw) );
	if ( getenv( "PUFFLING_NAV_LAUNCHES" ) )
		for ( size_t i = 0; i < sites.size(); i++ )
			for ( int k = stage.first[(unsigned long)(sites[i].a)]; k < stage.first[(unsigned long)(sites[i].a + 1)]; k++ ) {
				const Edge &e = stage.edges[(unsigned long)(k)];
				if ( e.kind != EK_LAUNCH ) continue;
				printf( "  launch %.0f %.0f z %.0f yaw %.0f at %.0f ups -> %.0f %.0f z %.0f\n",
					(double)(g->x[(unsigned long)(sites[i].a)]), (double)(g->y[(unsigned long)(sites[i].a)]), (double)(g->z[(unsigned long)(sites[i].a)]), (double)(g->flightYaw[(unsigned long)(e.path)]), (double)(e.minSpeed),
					(double)(g->x[(unsigned long)(e.to)]), (double)(g->y[(unsigned long)(e.to)]), (double)(g->z[(unsigned long)(e.to)]) );
			}
}

void heightColor( float t, int *r, int *gg, int *b ) {
	static const float stops[5][3] = {
		{ 250, 250, 250 }, { 230, 210, 70 }, { 90, 190, 70 }, { 30, 140, 160 }, { 30, 40, 120 },
	};
	t = std::min( 1.0f, std::max( 0.0f, t ) );
	float f = t * 4.0f;
	int i = std::min( 3, ( int )f );
	f -= (float)(i);
	*r = ( int )( stops[i][0] + ( stops[i + 1][0] - stops[i][0] ) * f );
	*gg = ( int )( stops[i][1] + ( stops[i + 1][1] - stops[i][1] ) * f );
	*b = ( int )( stops[i][2] + ( stops[i + 1][2] - stops[i][2] ) * f );
}

}  // namespace

extern "C" void navDefaults( navParams *p ) {
	memset( p, 0, sizeof( *p ) );
	p->cellSize = 8.0f;
	p->cellHeight = 2.0f;
	p->maxGapSpeed = 1600.0f;
	p->maxLaunchSpeed = 1600.0f;   /* the fastest launch a legal line can
	                                * reach; 2700-ups ballistic edges are
	                                * phantoms (kragle-funrun's 5000-unit
	                                * flight to platform 61). Lower it with
	                                * --max-launch-speed. */
	p->pads = qfalse;
	p->nohurt = qfalse;
	p->movers = qfalse;
	/* the 8 ms apex the existing rulers and search fields were built
	 * with; 32 ms work passes --apex measured (44.87) or the envelope's
	 * value, which refuses the 64 unit blocks this one climbs */
	p->jumpApex = 48.5f;
	/* every planner builds its field through here: PUFFLING_NAV_APEX=measured
	 * (or a number) gives lattice, tbeam and stitch the 32 ms graph */
	if ( const char *e = getenv( "PUFFLING_NAV_APEX" ) )
		p->jumpApex = !strcmp( e, "measured" ) ? 0.0f : ( float )atof( e );
	p->threads = ( int )std::thread::hardware_concurrency();
}

extern "C" navGraph *navBuild( const simWorld *w, const char *bspPath, const navParams *p ) {
	double tAll = navNowMs(), tStage = tAll;
	navSoup soup;
	if ( navSoupBuild( &soup, bspPath ) < 0 ) return nullptr;
	navStage( "bsp soup", navNowMs() - tStage );
	tStage = navNowMs();

	navGraph *g = new navGraph();
	kJumpApex = p->jumpApex > 0.0f ? p->jumpApex : envJumpApex( w, NULL, 0, NULL, 0, NULL );
	kClimb = kJumpApex + 18.0f;
	if ( !p->quiet )
		printf( "nav: jump apex %.2f, climb %.2f%s\n", (double)(kJumpApex), (double)(kClimb),
			p->jumpApex > 0.0f ? "" : " (measured at the spawn)" );
	g->cs = p->cellSize;
	g->ch = p->cellHeight;
	g->maxGapSpeed = p->maxGapSpeed;
	g->maxLaunchSpeed = p->maxLaunchSpeed;
	g->pads = p->pads;
	g->nohurt = p->nohurt;
	g->jumpApex = kJumpApex;
	g->apexMeasured = p->jumpApex > 0.0f ? qfalse : qtrue;
	g->cached = qfalse;
	g->threads = p->threads;
	g->legs = 0;

	vec3_t qmins, qmaxs;
	CM_ModelBounds( CM_InlineModel( 0 ), qmins, qmaxs );
	g->bmin[0] = qmins[0]; g->bmin[1] = qmins[1]; g->bmin[2] = qmins[2];

	/* Recast is y-up: Quake (x, y, z) goes in as (x, z, y) */
	float rmin[3] = { qmins[0], qmins[2], qmins[1] }, rmax[3] = { qmaxs[0], qmaxs[2], qmaxs[1] };
	std::vector<float> verts( (unsigned long)(soup.nTris * 9) );
	std::vector<unsigned char> areas( (unsigned long)(soup.nTris) );
	for ( int t = 0; t < soup.nTris; t++ ) {
		for ( int v = 0; v < 3; v++ ) {
			const float *q = soup.verts + t * 9 + v * 3;
			verts[(unsigned long)(t * 9 + v * 3 + 0)] = q[0];
			verts[(unsigned long)(t * 9 + v * 3 + 1)] = q[2];
			verts[(unsigned long)(t * 9 + v * 3 + 2)] = q[1];
		}
		areas[(unsigned long)(t)] = ( soup.nz[t] >= 0.7f && !( soup.flags[t] & NAV_TRI_HAZARD ) ) ? RC_WALKABLE_AREA : RC_NULL_AREA;
	}

	rcContext ctx( false );
	int gw, gh;
	rcCalcGridSize( rmin, rmax, g->cs, &gw, &gh );
	const int walkableHeight = ( int )ceilf( 56.0f / g->ch );
	const int walkableClimb = ( int )floorf( 18.0f / g->ch );
	const int walkableRadius = ( int )ceilf( 15.0f / g->cs );
	rcHeightfield *hf = rcAllocHeightfield();
	rcCompactHeightfield *chf = rcAllocCompactHeightfield();
	bool ok = hf && chf
		&& rcCreateHeightfield( &ctx, *hf, gw, gh, rmin, rmax, g->cs, g->ch )
		&& rcRasterizeTriangles( &ctx, verts.data(), areas.data(), soup.nTris, *hf, walkableClimb );
	if ( ok ) {
		rcFilterLowHangingWalkableObstacles( &ctx, walkableClimb, *hf );
		rcFilterWalkableLowHeightSpans( &ctx, walkableHeight, *hf );
		ok = rcBuildCompactHeightfield( &ctx, walkableHeight, walkableClimb, *hf, *chf )
			&& rcErodeWalkableArea( &ctx, walkableRadius, *chf );
	}
	navSoupFree( &soup );
	rcFreeHeightField( hf );
	if ( !ok ) {
		fprintf( stderr, "nav: Recast failed to voxelize the map\n" );
		rcFreeCompactHeightfield( chf );
		delete g;
		return nullptr;
	}
	navStage( "recast rasterize", navNowMs() - tStage );
	tStage = navNowMs();

	g->w = gw;
	g->h = gh;
	g->cellFirst.assign( (unsigned long)(gw * gh), 0 );
	g->cellCount.assign( (unsigned long)(gw * gh), 0 );
	std::vector<int> nodeOf( (unsigned long)(chf->spanCount), -1 );
	int dropped = 0;
	for ( int cy = 0; cy < gh; cy++ ) {
		for ( int cx = 0; cx < gw; cx++ ) {
			const rcCompactCell &cell = chf->cells[cx + cy * gw];
			int c = cx + cy * gw;
			g->cellFirst[(unsigned long)(c)] = ( int )g->x.size();
			for ( unsigned i = cell.index; i < cell.index + cell.count; i++ ) {
				if ( chf->areas[i] == RC_NULL_AREA ) continue;
				float x = g->bmin[0] + ( (float)(cx) + 0.5f ) * g->cs, y = g->bmin[1] + ( (float)(cy) + 0.5f ) * g->cs;
				float z = rmin[1] + chf->spans[i].y * g->ch;
				if ( !inPlayableAir( x, y, z + 28.0f ) ) { dropped++; continue; }
				if ( underHurt( w, x, y, z, !p->nohurt ) ) { dropped++; continue; }
				float fnx = 0, fny = 0, fnz = 1;
				{
					/* the voxel floor is quantized to the cell height; the
					 * box's own rest height is what every trace starts from */
					static const vec3_t mins = { -15, -15, -24 }, maxs = { 15, 15, 32 };
					/* from above the box's corner on the steepest walkable
					 * slope (45.57 degrees, 15 out from the center) */
					vec3_t a = { x, y, z + kOriginOffset + 18.0f }, b = { x, y, z + kOriginOffset - 4.0f * g->ch };
					trace_t tr;
					simTraceBox( &tr, a, b, mins, maxs, MASK_PLAYERSOLID );
					if ( !tr.startsolid && tr.fraction < 1.0f ) {
						z = tr.endpos[2] - kOriginOffset;
						fnx = tr.plane.normal[0]; fny = tr.plane.normal[1]; fnz = tr.plane.normal[2];
					}
				}
				nodeOf[i] = ( int )g->x.size();
				g->x.push_back( x );
				g->y.push_back( y );
				g->z.push_back( z );
				g->clear.push_back( chf->spans[i].h * g->ch );
				g->nx.push_back( fnx );
				g->ny.push_back( fny );
				g->nz.push_back( fnz );
				g->col.push_back( c );
			}
			g->cellCount[(unsigned long)(c)] = ( int )g->x.size() - g->cellFirst[(unsigned long)(c)];
		}
	}
	int n = ( int )g->x.size();
	g->transient.assign( (unsigned long)(n), 0 );
	navStage( "floors", navNowMs() - tStage );
	tStage = navNowMs();

	/* Walk edges first, counted once into a compact list of destination
	 * nodes. The list is one int per edge (bit 31 marks the diagonal), so
	 * the edge store is written once after the sparse kinds are staged.
	 * This pass counts every walk edge for the summary line; the fill
	 * skips the floors a trigger turns transient. */
	std::vector<int> walkStart( (unsigned long)(n + 1), -1 ), walkTo, walkNear( (unsigned long)(n), 0 );
	int walkEdges = 0;
	for ( int cy = 0; cy < gh; cy++ ) {
		for ( int cx = 0; cx < gw; cx++ ) {
			const rcCompactCell &cell = chf->cells[cx + cy * gw];
			for ( unsigned i = cell.index; i < cell.index + cell.count; i++ ) {
				int a = nodeOf[i];
				if ( a < 0 ) continue;
				walkStart[(unsigned long)(a)] = ( int )walkTo.size();
				const rcCompactSpan &s = chf->spans[i];
				for ( int d = 0; d < 4; d++ ) {
					if ( rcGetCon( s, d ) == RC_NOT_CONNECTED ) continue;
					int nx = cx + rcGetDirOffsetX( d ), ny = cy + rcGetDirOffsetY( d );
					int ni = ( int )chf->cells[nx + ny * gw].index + rcGetCon( s, d );
					int b = nodeOf[(unsigned long)(ni)];
					if ( b < 0 ) continue;
					walkTo.push_back( b );
					walkEdges++;
					if ( fabsf( g->z[(unsigned long)(b)] - g->z[(unsigned long)(a)] ) <= 18.0f ) walkNear[(unsigned long)(a)]++;
					/* the diagonal: d then d+1, and d+1 then d */
					const rcCompactSpan &ns = chf->spans[ni];
					int d2 = ( d + 1 ) & 3;
					if ( rcGetCon( ns, d2 ) == RC_NOT_CONNECTED || rcGetCon( s, d2 ) == RC_NOT_CONNECTED ) continue;
					int ax = nx + rcGetDirOffsetX( d2 ), ay = ny + rcGetDirOffsetY( d2 );
					int di = ( int )chf->cells[ax + ay * gw].index + rcGetCon( ns, d2 );
					int bx = cx + rcGetDirOffsetX( d2 ), by = cy + rcGetDirOffsetY( d2 );
					int si = ( int )chf->cells[bx + by * gw].index + rcGetCon( s, d2 );
					const rcCompactSpan &side = chf->spans[si];
					if ( rcGetCon( side, d ) == RC_NOT_CONNECTED ) continue;
					int di2 = ( int )chf->cells[ax + ay * gw].index + rcGetCon( side, d );
					if ( di2 != di || nodeOf[(unsigned long)(di)] < 0 ) continue;
					walkTo.push_back( nodeOf[(unsigned long)(di)] | ( int )0x80000000u );
					walkEdges++;
					if ( fabsf( g->z[(unsigned long)(nodeOf[(unsigned long)(di)])] - g->z[(unsigned long)(a)] ) <= 18.0f ) walkNear[(unsigned long)(a)]++;
				}
			}
		}
	}
	walkStart[(unsigned long)(n)] = ( int )walkTo.size();
	for ( int a = n - 1; a >= 0; a-- ) if ( walkStart[(unsigned long)(a)] < 0 ) walkStart[(unsigned long)(a)] = walkStart[(unsigned long)(a + 1)];
	rcFreeCompactHeightfield( chf );
	std::vector<int>().swap( nodeOf );
	printf( "nav: %dx%d columns, %d floors (%d outside playable air), %d walk edges\n", gw, gh, n, dropped, walkEdges );
	navStage( "walk count", navNowMs() - tStage );
	tStage = navNowMs();

	std::vector<int> triggerTo( (unsigned long)(n), -1 );
	std::vector<unsigned char> triggerKind( (unsigned long)(n), 0 );
	std::vector<unsigned char> pushTransient( (unsigned long)(n), 0 );
	int dest[16];
	double tTele = navNowMs();
	planTeleports( g, w, dest, triggerTo, triggerKind );
	navStage( "teleports", navNowMs() - tTele );

	EdgeStage padStage;
	edgeStageInit( padStage, n );
	double tPad = navNowMs();
	if ( g->pads ) buildPadEdges( g, w, dest, walkStart, walkTo, walkNear, padStage );
	navStage( "pad flights", navNowMs() - tPad );

	double tPush = navNowMs();
	planPushes( g, w, triggerTo, triggerKind, pushTransient );
	for ( int a = 0; a < n; a++ ) if ( pushTransient[(unsigned long)(a)] ) g->transient[(unsigned long)(a)] = 1;
	navStage( "pushes", navNowMs() - tPush );

	EdgeStage jumpStage;
	edgeStageInit( jumpStage, n );
	double tJumps = navNowMs();
	buildJumps( g, walkNear, jumpStage );
	navStage( "jump/drop edges", navNowMs() - tJumps );

	EdgeStage launchStage;
	edgeStageInit( launchStage, n );
	double tLaunches = navNowMs();
	if ( g->maxLaunchSpeed > 0 ) buildLaunches( g, w, walkNear, launchStage );
	navStage( "launches", navNowMs() - tLaunches );

	double tStore = navNowMs();
	size_t upper = walkTo.size() + padStage.edges.size() + jumpStage.edges.size() + launchStage.edges.size();
	for ( int a = 0; a < n; a++ ) if ( g->transient[(unsigned long)(a)] ) upper++;
	g->edges.clear();
	g->edges.reserve( upper );
	g->outStart.resize( (unsigned long)(n + 1) );
	for ( int a = 0; a < n; a++ ) {
		g->outStart[(unsigned long)(a)] = ( int )g->edges.size();
		if ( g->transient[(unsigned long)(a)] ) {
			float cost = triggerKind[(unsigned long)(a)] == EK_PUSH
				? hypotf( g->x[(unsigned long)(triggerTo[(unsigned long)(a)])] - g->x[(unsigned long)(a)], g->y[(unsigned long)(triggerTo[(unsigned long)(a)])] - g->y[(unsigned long)(a)] ) : 0.0f;
			g->edges.push_back( { triggerTo[(unsigned long)(a)], cost, 0, ( EdgeKind )triggerKind[(unsigned long)(a)], -1 } );
			continue;
		}
		int nodeStart = ( int )g->edges.size();
		for ( int k = walkStart[(unsigned long)(a)]; k < walkStart[(unsigned long)(a + 1)]; k++ )
			g->edges.push_back( { walkTo[(unsigned long)(k)] & 0x7fffffff, ( walkTo[(unsigned long)(k)] & ( int )0x80000000u )
				? g->cs * 1.41421356f : g->cs, 0, EK_WALK, -1 } );
		for ( int k = padStage.first[(unsigned long)(a)]; k < padStage.first[(unsigned long)(a + 1)]; k++ )
			mergeEdge( g->edges, nodeStart, padStage.edges[(unsigned long)(k)] );
		for ( int k = jumpStage.first[(unsigned long)(a)]; k < jumpStage.first[(unsigned long)(a + 1)]; k++ )
			mergeEdge( g->edges, nodeStart, jumpStage.edges[(unsigned long)(k)] );
		for ( int k = launchStage.first[(unsigned long)(a)]; k < launchStage.first[(unsigned long)(a + 1)]; k++ )
			mergeEdge( g->edges, nodeStart, launchStage.edges[(unsigned long)(k)] );
	}
	g->outStart[(unsigned long)(n)] = ( int )g->edges.size();
	std::vector<int>().swap( walkStart );
	std::vector<int>().swap( walkTo );
	std::vector<int>().swap( walkNear );
	navStage( "edge store", navNowMs() - tStore );
	if ( p->movers ) navMoverReport( g, w );
	navStage( "total build", navNowMs() - tAll );
	/* PUFFLING_NAV_EDGES="x y z": see navDebugEdges, called after navSolve */
	return g;
}

extern "C" void navFree( navGraph *g ) {
	delete g;
}

/* A start or finish gate can hang in the air where no floor touches it:
 * kragle-funrun's start box begins 64 units past the spawn platform's
 * edge, over a pit 1500 units deep, so reaching it needs a running jump.
 * Fly the real pmove from the floors near the box and mark the takeoff
 * floor of a flight whose player box enters the trigger. simStep watches
 * the same trigger boxes the engine does, so this is the game's own
 * touch, not a segment approximation. */
static int flightEnterTick( const navGraph *g, const simWorld *w, int a, float yaw,
	float speed, int which, float *travel ) {
	simPlayer p;
	simCmd cmd;
	float rad = yaw * ( float )M_PI / 180.0f;
	memset( &p, 0, sizeof( p ) );
	p.ps.pm_type = PM_NORMAL;
	p.ps.origin[0] = g->x[(unsigned long)(a)];
	p.ps.origin[1] = g->y[(unsigned long)(a)];
	p.ps.origin[2] = g->z[(unsigned long)(a)] + kOriginOffset;
	p.ps.velocity[0] = cosf( rad ) * speed;
	p.ps.velocity[1] = sinf( rad ) * speed;
	p.ps.speed = 320;
	p.ps.gravity = 800;
	p.ps.stats[STAT_HEALTH] = 100;
	p.ps.groundEntityNum = ENTITYNUM_WORLD;
	p.ps.viewangles[YAW] = yaw;
	p.trigSteps = -1;
	memset( &cmd, 0, sizeof( cmd ) );
	cmd.yaw = yaw;
	cmd.up = 127;
	*travel = 0.0f;
	float px = p.ps.origin[0], py = p.ps.origin[1];
	for ( int k = 0; k < 400; k++ ) {
		simStep( w, &p, &cmd );
		*travel += hypotf( p.ps.origin[0] - px, p.ps.origin[1] - py );
		px = p.ps.origin[0];
		py = p.ps.origin[1];
		if ( k == 0 ) cmd.up = 0;
		if ( p.dead ) return -1;
		if ( which == 0 ? p.startStep >= 0 : p.finishStep >= 0 ) return k;
		if ( k >= 3 && simGrounded( &p.ps ) ) return -1;
		if ( p.ps.origin[2] < g->z[(unsigned long)(a)] - 3000.0f ) return -1;
	}
	return -1;
}

static int triggerFlightGoals( navGraph *g, const simWorld *w, const float *mins,
	const float *maxs, int which, std::vector<char> &goal, std::vector<float> &goalCost ) {
	static const float spreads[] = { 0.0f, -10.0f, 10.0f, -20.0f, 20.0f };
	static const float speeds[] = { 150.0f, 250.0f, 350.0f, 450.0f, 550.0f, 650.0f, 800.0f, 1000.0f };
	const float reach = 768.0f;
	const float cx = ( mins[0] + maxs[0] ) * 0.5f, cy = ( mins[1] + maxs[1] ) * 0.5f;
	int found = 0;
	for ( int a = 0; a < ( int )g->x.size(); a++ ) {
		if ( goal[(unsigned long)(a)] || g->transient[(unsigned long)(a)] ) continue;
		if ( g->z[(unsigned long)(a)] + kOriginOffset < mins[2] - 700.0f || g->z[(unsigned long)(a)] > maxs[2] + 200.0f ) continue;
		float dx = std::max( std::max( mins[0] - g->x[(unsigned long)(a)], g->x[(unsigned long)(a)] - maxs[0] ), 0.0f );
		float dy = std::max( std::max( mins[1] - g->y[(unsigned long)(a)], g->y[(unsigned long)(a)] - maxs[1] ), 0.0f );
		if ( dx * dx + dy * dy > reach * reach || ( dx == 0.0f && dy == 0.0f ) ) continue;
		float yaw = atan2f( cy - g->y[(unsigned long)(a)], cx - g->x[(unsigned long)(a)] ) * 180.0f / ( float )M_PI;
		float best = kInf;
		for ( float spread : spreads ) {
			for ( float speed : speeds ) {
				float travel = 0;
				if ( flightEnterTick( g, w, a, yaw + spread, speed, which, &travel ) >= 0 && travel < best )
					best = travel;
			}
		}
		if ( best < kInf ) { goal[(unsigned long)(a)] = 1; goalCost[(unsigned long)(a)] = best; found++; }
	}
	return found;
}

/* The reversed edges, in the order the old per-node vectors held them:
 * source nodes ascending, each node's outgoing edges in build order. */
struct InStore {
	std::vector<int> start;                  // n + 1
	std::vector<std::pair<int, float>> edges; // (from, cost)
};

/* Dijkstra backwards from the goal floors over the reversed edges */
static int solveField( const navGraph *g, const InStore &in,
	const std::vector<char> &goal, const std::vector<float> *goalCost,
	std::vector<float> &dist, std::vector<int> &next ) {
	int n = ( int )g->x.size(), goals = 0;
	typedef std::pair<float, int> QI;
	std::priority_queue<QI, std::vector<QI>, std::greater<QI>> q;
	dist.assign( (unsigned long)(n), kInf );
	next.assign( (unsigned long)(n), -1 );
	for ( int a = 0; a < n; a++ ) if ( goal[(unsigned long)(a)] ) {
		float c = goalCost ? ( *goalCost )[(unsigned long)(a)] : 0.0f;
		dist[(unsigned long)(a)] = c;
		q.push( { c, a } );
		goals++;
	}
	while ( !q.empty() ) {
		QI top = q.top();
		q.pop();
		if ( top.first > dist[(unsigned long)(top.second)] ) continue;
		for ( int k = in.start[(unsigned long)(top.second)]; k < in.start[(unsigned long)(top.second + 1)]; k++ ) {
			const std::pair<int, float> &e = in.edges[(unsigned long)(k)];
			float nd = top.first + e.second;
			if ( nd < dist[(unsigned long)(e.first)] ) {
				dist[(unsigned long)(e.first)] = nd;
				next[(unsigned long)(e.first)] = top.second;
				q.push( { nd, e.first } );
			}
		}
	}
	return goals;
}

extern "C" int navSolve( navGraph *g, const simWorld *w ) {
	int n = ( int )g->x.size();
	double tAll = navNowMs(), tStage = tAll;
	InStore in;
	in.start.assign( (unsigned long)(n + 1), 0 );
	{
		std::vector<int> count( (unsigned long)(n), 0 );
		for ( int a = 0; a < n; a++ )
			for ( const Edge &e : outEdges( g, a ) ) count[(unsigned long)(e.to)]++;
		for ( int a = 0; a < n; a++ ) in.start[(unsigned long)(a + 1)] = in.start[(unsigned long)(a)] + count[(unsigned long)(a)];
		in.edges.resize( (unsigned long)(in.start[(unsigned long)(n)]) );
		std::vector<int> cursor( in.start.begin(), in.start.end() - 1 );
		for ( int a = 0; a < n; a++ )
			for ( const Edge &e : outEdges( g, a ) ) in.edges[(unsigned long)(cursor[(unsigned long)(e.to)]++)] = { a, e.cost };
	}
	navStage( "field adjacency", navNowMs() - tStage );
	tStage = navNowMs();

	g->legs = 0;
	for ( int leg = 0; leg < 2; leg++ ) {
		double tLeg = navNowMs();
		const float *mins = leg == 0 ? w->startMins : w->finishMins;
		const float *maxs = leg == 0 ? w->startMaxs : w->finishMaxs;
		if ( !( leg == 0 ? w->hasStart : w->hasFinish ) ) break;
		std::vector<char> goal( (unsigned long)(n), 0 );
		std::vector<float> goalCost( (unsigned long)(n), 0.0f );
		/* standing in it, or jumping into it from here */
		for ( int a = 0; a < n; a++ ) goal[(unsigned long)(a)] = boxTouches( g, a, mins, maxs, kJumpApex );
		int flown = 0;
		{
			int goals0 = 0;
			for ( int a = 0; a < n; a++ ) goals0 += goal[(unsigned long)(a)] ? 1 : 0;
			if ( !goals0 ) flown = triggerFlightGoals( g, w, mins, maxs, leg, goal, goalCost );
		}
		int goals = solveField( g, in, goal, flown ? &goalCost : nullptr, g->dist[leg], g->next[leg] );
		if ( !goals ) {
			fprintf( stderr, "nav: no floor reaches the %s trigger\n", leg == 0 ? "start" : "finish" );
			return -1;
		}
		int reach = 0;
		for ( int a = 0; a < n; a++ ) if ( g->dist[leg][(unsigned long)(a)] < kInf ) reach++;
		printf( "nav: leg %d (%s): %d goal floors (%d flown), %d of %d floors reach it\n", leg,
			leg == 0 ? "to the start" : "to the finish", goals, flown, reach, n );
		g->legs++;
		{
			char name[48];
			snprintf( name, sizeof( name ), "field leg %d", leg );
			navStage( name, navNowMs() - tLeg );
		}
	}
	/* haste before the start: ps.speed 416 instead of 320 is a 30% faster
	 * acceleration for the whole run (g_active.c), so a map that offers
	 * it before the timer starts is routed through the nearest pickup */
	g->hasteDist.clear();
	if ( w->nHaste > 0 ) {
		std::vector<char> goal( (unsigned long)(n), 0 );
		for ( int a = 0; a < n; a++ )
			for ( int i = 0; i < w->nHaste; i++ ) {
				const float *o = w->hasteOrigins[i];
				float mins[3] = { o[0] - 15, o[1] - 15, o[2] - 15 }, maxs[3] = { o[0] + 15, o[1] + 15, o[2] + 15 };
				if ( boxTouches( g, a, mins, maxs, 0 ) ) goal[(unsigned long)(a)] = 1;
			}
		int goals = solveField( g, in, goal, nullptr, g->hasteDist, g->hasteNext );
		printf( "nav: haste: %d pickups, %d floors touch one\n", w->nHaste, goals );
	}
	navStage( "fields total", navNowMs() - tAll );
	return g->legs;
}

/* ---- routing cache ---- */

std::string navCacheDir() {
	const char *env = getenv( "PUFFLING_NAV_CACHE_DIR" );
	if ( env && *env ) return env;
	std::error_code ec;
	if ( std::filesystem::is_directory( "puffling", ec ) ) return "puffling/.cache/nav";
	return ".cache/nav";
}

std::string navMapStem( const char *path ) {
	std::string s = path ? path : "map";
	size_t slash = s.find_last_of( "/\\" );
	if ( slash != std::string::npos ) s = s.substr( slash + 1 );
	if ( s.size() > 4 && s.compare( s.size() - 4, 4, ".bsp" ) == 0 ) s.resize( s.size() - 4 );
	std::string out;
	for ( char c : s ) {
		if ( ( c >= 'a' && c <= 'z' ) || ( c >= 'A' && c <= 'Z' ) || ( c >= '0' && c <= '9' )
			|| c == '-' || c == '_' || c == '.' ) out.push_back( c );
		else out.push_back( '_' );
		if ( out.size() >= 48 ) break;
	}
	return out.empty() ? "map" : out;
}

std::string navCacheKey( const simWorld *w, const char *bspPath, const navParams *p ) {
	char canon[1024];
	snprintf( canon, sizeof( canon ),
		"fmt=%u alg=%u trace=%s bsp=%d cs=%.9g ch=%.9g gap=%.9g launch=%.9g apex=%s%.9g pads=%d nohurt=%d step=%d grav=%.9g fan=%d",
		kNavCacheFormat, kNavAlgorithm, "odfe",
		w->checksum, (double)(p->cellSize), (double)(p->cellHeight),
		(double)(p->maxGapSpeed), (double)(p->maxLaunchSpeed),
		p->jumpApex > 0.0f ? "fixed" : "measured", p->jumpApex > 0.0f ? (double)(p->jumpApex) : (double)(0.0f),
		p->pads ? 1 : 0, p->nohurt ? 1 : 0, simStepMs, ( double )simGravity,
		getenv( "PUFFLING_NAV_RAMP_FAN" ) ? 1 : 0 );
	char hex[65];
	sha256Buffer( canon, strlen( canon ), hex );
	hex[16] = '\0';
	return navMapStem( bspPath ) + "-" + hex + ".navbin";
}

std::string navCachePath( const simWorld *w, const char *bspPath, const navParams *p ) {
	return navCacheDir() + "/" + navCacheKey( w, bspPath, p );
}

bool navCacheMatches( const NavCacheHeader &h, const simWorld *w, const navParams *p ) {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wfloat-equal"
	/* The cache key is exact: any changed float invalidates the file. */
	return memcmp( h.magic, kNavMagic, sizeof( kNavMagic ) ) == 0
		&& h.format == kNavCacheFormat
		&& h.algorithm == kNavAlgorithm
		&& h.bspChecksum == w->checksum
		&& h.simStepMs == simStepMs
		&& h.gravity == ( float )simGravity
		&& h.cs == p->cellSize
		&& h.ch == p->cellHeight
		&& h.maxGapSpeed == p->maxGapSpeed
		&& h.maxLaunchSpeed == p->maxLaunchSpeed
		&& h.apexMeasured == ( p->jumpApex > 0.0f ? 0u : 1u )
		&& ( p->jumpApex > 0.0f ? h.apexValue == p->jumpApex : true )
		&& h.pads == ( p->pads ? 1u : 0u )
		&& h.nohurt == ( p->nohurt ? 1u : 0u );
#pragma clang diagnostic pop
}

/* The edge the leg's next pointer takes. -1 when the node has no next. */
void navChosenEdge( const navGraph *g, int a, int to, unsigned char *kind, int *path ) {
	*kind = 0xFF;
	*path = -1;
	if ( to < 0 ) return;
	for ( const Edge &e : outEdges( g, a ) )
		if ( e.to == to ) {
			*kind = ( unsigned char )e.kind;
			*path = e.path;
			return;
		}
}

navGraph *navCacheLoad( const simWorld *w, const char *bspPath, const navParams *p ) {
	std::string path = navCachePath( w, bspPath, p );
	int fd = open( path.c_str(), O_RDONLY );
	if ( fd < 0 ) return nullptr;
	struct stat st;
	if ( fstat( fd, &st ) != 0 || st.st_size < ( off_t )sizeof( NavCacheHeader ) ) {
		close( fd );
		return nullptr;
	}
	size_t size = ( size_t )st.st_size;
	void *map = mmap( nullptr, size, PROT_READ, MAP_PRIVATE, fd, 0 );
	close( fd );
	if ( map == MAP_FAILED ) return nullptr;
	const unsigned char *base = ( const unsigned char * )map;
	/* The header is page-aligned in practice, but mmap only promises page
	 * alignment and the header is a C struct: copy it out instead of
	 * aliasing the mapping. */
	NavCacheHeader h;
	memcpy( &h, base, sizeof( h ) );
	if ( !navCacheMatches( h, w, p ) ) {
		munmap( map, size );
		return nullptr;
	}
	const int n = ( int )h.n;
	const int legs = h.legs;
	if ( n <= 0 || n > 100000000 || h.w <= 0 || h.h <= 0 || ( int64_t )h.w * h.h > 1000000000
		|| legs < 0 || legs > 2 || h.flightCount > 10000000 ) {
		munmap( map, size );
		return nullptr;
	}
	const int cols = h.w * h.h;
	size_t off = sizeof( NavCacheHeader );
	/* Section starts are 8-byte aligned in the writer; skip the same
	 * padding here so every typed pointer below is aligned. */
	auto take = [&]( size_t bytes ) -> const unsigned char * {
		if ( off > ( size_t )-1 - 7 ) return nullptr;
		size_t aligned = ( off + 7 ) & ~( size_t )7;
		if ( aligned > size || bytes > size - aligned ) return nullptr;
		off = aligned + bytes;
		return base + aligned;
	};
	const int32_t *col = ( const int32_t * )( const void * )take( ( size_t )n * 4 );
	const float *fx = ( const float * )( const void * )take( ( size_t )n * 4 );
	const float *fy = ( const float * )( const void * )take( ( size_t )n * 4 );
	const float *fz = ( const float * )( const void * )take( ( size_t )n * 4 );
	const float *fclear = ( const float * )( const void * )take( ( size_t )n * 4 );
	if ( !col || !fx || !fy || !fz || !fclear ) {
		munmap( map, size );
		return nullptr;
	}
	navGraph *g = new navGraph();
	auto bad = [&]() -> navGraph * {
		delete g;
		munmap( map, size );
		return nullptr;
	};
	g->cs = h.cs;
	g->ch = h.ch;
	g->w = h.w;
	g->h = h.h;
	g->bmin[0] = h.bmin[0];
	g->bmin[1] = h.bmin[1];
	g->bmin[2] = h.bmin[2];
	g->maxGapSpeed = h.maxGapSpeed;
	g->maxLaunchSpeed = h.maxLaunchSpeed;
	g->pads = h.pads ? qtrue : qfalse;
	g->nohurt = h.nohurt ? qtrue : qfalse;
	g->jumpApex = h.apexValue;
	g->apexMeasured = h.apexMeasured ? qtrue : qfalse;
	g->cached = qtrue;
	g->threads = p->threads;
	g->legs = legs;
	kJumpApex = h.apexValue;
	kClimb = kJumpApex + 18.0f;

	g->x.assign( fx, fx + n );
	g->y.assign( fy, fy + n );
	g->z.assign( fz, fz + n );
	g->clear.assign( fclear, fclear + n );
	g->col.assign( col, col + n );
	g->nx.assign( (unsigned long)(n), 0.0f );
	g->ny.assign( (unsigned long)(n), 0.0f );
	g->nz.assign( (unsigned long)(n), 1.0f );
	g->transient.assign( (unsigned long)(n), 0 );
	g->launchYaw.assign( (unsigned long)(n), -999.0f );

	g->cellFirst.assign( (unsigned long)(cols), 0 );
	g->cellCount.assign( (unsigned long)(cols), 0 );
	for ( int a = 0; a < n; a++ ) {
		int c = g->col[(unsigned long)(a)];
		if ( c < 0 || c >= cols ) return bad();
		if ( g->cellCount[(unsigned long)(c)] == 0 ) g->cellFirst[(unsigned long)(c)] = a;
		g->cellCount[(unsigned long)(c)]++;
	}

	for ( int leg = 0; leg < legs; leg++ ) {
		const float *d = ( const float * )( const void * )take( ( size_t )n * 4 );
		const int32_t *nx = ( const int32_t * )( const void * )take( ( size_t )n * 4 );
		if ( !d || !nx ) return bad();
		g->dist[leg].assign( d, d + n );
		g->next[leg].assign( nx, nx + n );
	}
	bool hasHaste = h.hasHaste != 0;
	if ( hasHaste ) {
		const float *d = ( const float * )( const void * )take( ( size_t )n * 4 );
		const int32_t *nx = ( const int32_t * )( const void * )take( ( size_t )n * 4 );
		if ( !d || !nx ) return bad();
		g->hasteDist.assign( d, d + n );
		g->hasteNext.assign( nx, nx + n );
	}
	std::vector<unsigned char> chosenKind[2];
	std::vector<int32_t> chosenPath[2];
	for ( int leg = 0; leg < legs; leg++ ) {
		const unsigned char *k = take( ( size_t )n );
		const int32_t *pa = ( const int32_t * )( const void * )take( ( size_t )n * 4 );
		if ( !k || !pa ) return bad();
		chosenKind[leg].assign( k, k + n );
		chosenPath[leg].assign( pa, pa + n );
	}
	std::vector<unsigned char> hasteKind;
	std::vector<int32_t> hastePath;
	if ( hasHaste ) {
		const unsigned char *k = take( ( size_t )n );
		const int32_t *pa = ( const int32_t * )( const void * )take( ( size_t )n * 4 );
		if ( !k || !pa ) return bad();
		hasteKind.assign( k, k + n );
		hastePath.assign( pa, pa + n );
	}
	for ( uint32_t i = 0; i < h.flightCount; i++ ) {
		const unsigned char *rec = take( 20 );
		if ( !rec ) return bad();
		float yaw, speed;
		uint32_t count;
		int32_t steer, pre;
		memcpy( &yaw, rec, 4 );
		memcpy( &speed, rec + 4, 4 );
		memcpy( &count, rec + 8, 4 );
		memcpy( &steer, rec + 12, 4 );
		memcpy( &pre, rec + 16, 4 );
		if ( count > 100000 ) return bad();
		const unsigned char *pts = take( ( size_t )count * 12 );
		if ( !pts ) return bad();
		Flight f;
		f.reserve( count );
		for ( uint32_t k = 0; k < count; k++ ) {
			float pt[3];
			memcpy( pt, pts + ( size_t )k * 12, 12 );
			f.push_back( { pt[0], pt[1], pt[2] } );
		}
		g->flights.push_back( std::move( f ) );
		g->flightYaw.push_back( yaw );
		g->flightSpeed.push_back( speed );
		g->flightSteer.push_back( steer );
		g->flightPre.push_back( pre );
	}
	munmap( map, size );

	/* The mini edge store: only the edges the fields chose, enough for
	 * navWriteRuler's annotations and string-pull. */
	g->outStart.assign( (unsigned long)(n + 1), 0 );
	int total = 0;
	for ( int a = 0; a < n; a++ ) {
		int targets[3], k = 0;
		auto addTarget = [&]( int t ) {
			if ( t < 0 ) return;
			for ( int i = 0; i < k; i++ ) if ( targets[i] == t ) return;
			targets[k++] = t;
		};
		addTarget( g->next[0][(unsigned long)(a)] );
		if ( legs > 1 ) addTarget( g->next[1][(unsigned long)(a)] );
		if ( hasHaste ) addTarget( g->hasteNext[(unsigned long)(a)] );
		total += k;
	}
	g->edges.reserve( (unsigned long)(total) );
	for ( int a = 0; a < n; a++ ) {
		g->outStart[(unsigned long)(a)] = ( int )g->edges.size();
		auto addEdge = [&]( int t, unsigned char kind, int path ) {
			if ( t < 0 ) return;
			if ( kind == 0xFF ) kind = EK_WALK;
			float speed = ( kind == EK_LAUNCH && path >= 0 && path < ( int )g->flightSpeed.size() )
				? g->flightSpeed[(unsigned long)(path)] : 0.0f;
			mergeEdge( g->edges, g->outStart[(unsigned long)(a)], { t, 0.0f, speed, ( EdgeKind )kind, path } );
		};
		addEdge( g->next[0][(unsigned long)(a)], chosenKind[0][(unsigned long)(a)], chosenPath[0][(unsigned long)(a)] );
		if ( legs > 1 ) addEdge( g->next[1][(unsigned long)(a)], chosenKind[1][(unsigned long)(a)], chosenPath[1][(unsigned long)(a)] );
		if ( hasHaste ) addEdge( g->hasteNext[(unsigned long)(a)], hasteKind[(unsigned long)(a)], hastePath[(unsigned long)(a)] );
	}
	g->outStart[(unsigned long)(n)] = ( int )g->edges.size();
	return g;
}

[[nodiscard]] int navCacheWrite( const navGraph *g, const simWorld *w, const char *bspPath, const navParams *p ) {
	std::string path = navCachePath( w, bspPath, p );
	std::error_code ec;
	std::filesystem::path parent = std::filesystem::path( path ).parent_path();
	if ( !parent.empty() ) std::filesystem::create_directories( parent, ec );
	std::string tmp = path + ".tmp." + std::to_string( ( long )getpid() );
	FILE *f = fopen( tmp.c_str(), "wb" );
	if ( !f ) {
		fprintf( stderr, "nav: cannot write %s: %s\n", tmp.c_str(), strerror( errno ) );
		return -1;
	}
	NavCacheHeader h;
	memset( &h, 0, sizeof( h ) );
	memcpy( h.magic, kNavMagic, sizeof( kNavMagic ) );
	h.format = kNavCacheFormat;
	h.algorithm = kNavAlgorithm;
	h.bspChecksum = w->checksum;
	h.simStepMs = simStepMs;
	h.legs = g->legs;
	h.n = ( uint32_t )g->x.size();
	h.w = g->w;
	h.h = g->h;
	h.gravity = ( float )simGravity;
	h.cs = g->cs;
	h.ch = g->ch;
	h.maxGapSpeed = g->maxGapSpeed;
	h.maxLaunchSpeed = g->maxLaunchSpeed;
	h.apexValue = g->jumpApex;
	h.bmin[0] = g->bmin[0];
	h.bmin[1] = g->bmin[1];
	h.bmin[2] = g->bmin[2];
	h.apexMeasured = g->apexMeasured ? 1u : 0u;
	h.pads = g->pads ? 1u : 0u;
	h.nohurt = g->nohurt ? 1u : 0u;
	h.hasHaste = g->hasteDist.empty() ? 0u : 1u;
	h.flightCount = ( uint32_t )g->flights.size();
	int n = ( int )g->x.size();
	bool ok = n > 0 && fwrite( &h, sizeof( h ), 1, f ) == 1;
	size_t off = sizeof( h );
	/* Pad every section to 8 bytes. chosenKind is n bytes, so an odd n
	 * would otherwise misalign the chosenPath int32 array and everything
	 * after it; navCacheLoad skips the same padding. */
	auto put = [&]( const void *data, size_t bytes ) {
		size_t aligned = ( off + 7 ) & ~( size_t )7;
		if ( ok && aligned != off ) {
			static const unsigned char zero[8] = { 0 };
			if ( fwrite( zero, aligned - off, 1, f ) != 1 ) ok = false;
		}
		if ( ok && bytes && fwrite( data, bytes, 1, f ) != 1 ) ok = false;
		off = aligned + bytes;
	};
	put( g->col.data(), ( size_t )n * 4 );
	put( g->x.data(), ( size_t )n * 4 );
	put( g->y.data(), ( size_t )n * 4 );
	put( g->z.data(), ( size_t )n * 4 );
	put( g->clear.data(), ( size_t )n * 4 );
	for ( int leg = 0; leg < g->legs; leg++ ) {
		put( g->dist[leg].data(), ( size_t )n * 4 );
		put( g->next[leg].data(), ( size_t )n * 4 );
	}
	bool hasHaste = !g->hasteDist.empty();
	if ( hasHaste ) {
		put( g->hasteDist.data(), ( size_t )n * 4 );
		put( g->hasteNext.data(), ( size_t )n * 4 );
	}
	std::vector<unsigned char> kinds( (unsigned long)(n) );
	std::vector<int32_t> paths( (unsigned long)(n) );
	auto writeChosen = [&]( int leg ) {
		for ( int a = 0; a < n; a++ ) {
			unsigned char k;
			int pa;
			navChosenEdge( g, a, g->next[leg][(unsigned long)(a)], &k, &pa );
			kinds[(unsigned long)(a)] = k;
			paths[(unsigned long)(a)] = pa;
		}
		put( kinds.data(), ( size_t )n );
		put( paths.data(), ( size_t )n * 4 );
	};
	for ( int leg = 0; leg < g->legs; leg++ ) writeChosen( leg );
	if ( hasHaste ) {
		for ( int a = 0; a < n; a++ ) {
			unsigned char k;
			int pa;
			navChosenEdge( g, a, g->hasteNext[(unsigned long)(a)], &k, &pa );
			kinds[(unsigned long)(a)] = k;
			paths[(unsigned long)(a)] = pa;
		}
		put( kinds.data(), ( size_t )n );
		put( paths.data(), ( size_t )n * 4 );
	}
	for ( size_t i = 0; i < g->flights.size(); i++ ) {
		float yaw = g->flightYaw[i];
		float speed = i < g->flightSpeed.size() ? g->flightSpeed[i] : 0.0f;
		int32_t steer = i < g->flightSteer.size() ? g->flightSteer[i] : -1;
		int32_t pre = i < g->flightPre.size() ? g->flightPre[i] : -1;
		uint32_t count = ( uint32_t )g->flights[i].size();
		/* One record, not five sections: the reader copies the fields
		 * out of a contiguous 20-byte record. Section padding between
		 * them would put the bytes in the wrong places. */
		unsigned char rec[20];
		memcpy( rec, &yaw, 4 );
		memcpy( rec + 4, &speed, 4 );
		memcpy( rec + 8, &count, 4 );
		memcpy( rec + 12, &steer, 4 );
		memcpy( rec + 16, &pre, 4 );
		put( rec, sizeof( rec ) );
		put( g->flights[i].data(), ( size_t )count * 12 );
	}
	if ( ok ) {
		ok = fflush( f ) == 0;
		if ( ok ) ok = fsync( fileno( f ) ) == 0;
	}
	if ( fclose( f ) != 0 ) ok = false;
	if ( !ok ) {
		unlink( tmp.c_str() );
		fprintf( stderr, "nav: failed writing %s\n", tmp.c_str() );
		return -1;
	}
	if ( rename( tmp.c_str(), path.c_str() ) != 0 ) {
		unlink( tmp.c_str() );
		fprintf( stderr, "nav: cannot rename %s: %s\n", tmp.c_str(), strerror( errno ) );
		return -1;
	}
	FILE *sz = fopen( path.c_str(), "rb" );
	long bytes = 0;
	if ( sz ) {
		fseek( sz, 0, SEEK_END );
		bytes = ftell( sz );
		fclose( sz );
	}
	printf( "nav: wrote %s (%.1f MB, %d floors, %d legs)\n", path.c_str(),
		( double )bytes / ( 1024.0 * 1024.0 ), n, g->legs );
	return 0;
}

#ifdef PUFFLING_NAV_CACHE_SELFTEST
/* Round-trip the real writer and loader over a synthetic graph. n = 5 is
 * deliberate: chosenKind is 5 bytes, so the chosenPath int32 array starts
 * at a 1-mod-4 offset without section padding. The world is zeroed and
 * empty: this exercises the file format, not the map build.
 * test/test_navcache.cpp calls it with PUFFLING_NAV_CACHE_DIR set. */
extern "C" int navCacheSelfTest( void ) {
	const int n = 5;
	const int w = 3, h = 2;
	simWorld world;
	navParams params;
	memset( &world, 0, sizeof( world ) );
	memset( &params, 0, sizeof( params ) );
	world.checksum = 1234567;
	params.cellSize = 8.0f;
	params.cellHeight = 2.0f;
	params.maxGapSpeed = 900.0f;
	params.maxLaunchSpeed = 1600.0f;
	params.jumpApex = 48.5f;
	params.threads = 1;

	navGraph *g = new navGraph();
	g->w = w;
	g->h = h;
	g->cs = params.cellSize;
	g->ch = params.cellHeight;
	g->maxGapSpeed = params.maxGapSpeed;
	g->maxLaunchSpeed = params.maxLaunchSpeed;
	g->jumpApex = params.jumpApex;
	g->apexMeasured = qfalse;
	g->pads = qfalse;
	g->nohurt = qfalse;
	g->legs = 2;
	g->bmin[0] = -64.0f;
	g->bmin[1] = -32.0f;
	g->bmin[2] = -16.0f;
	g->x = { 1.25f, 2.5f, 3.75f, 4.125f, 5.0625f };
	g->y = { -1.0f, -2.0f, -3.0f, -4.0f, -5.0f };
	g->z = { 10.0f, 20.0f, 30.0f, 40.0f, 50.0f };
	g->clear = { 56.0f, 60.0f, 64.0f, 68.0f, 72.0f };
	g->col = { 0, 1, 2, 3, 4 };
	g->dist[0] = { 100.0f, 200.0f, 300.0f, 400.0f, 500.0f };
	g->dist[1] = { 10.5f, 20.5f, 30.5f, 40.5f, 50.5f };
	g->next[0] = { 1, 2, 3, 4, 0 };
	g->next[1] = { 2, 3, 4, 0, 1 };
	g->hasteDist = { 7.0f, 8.0f, 9.0f, 10.0f, 11.0f };
	g->hasteNext = { 3, 4, 0, 1, 2 };

	g->flights.push_back( { { 1.0f, 2.0f, 3.0f }, { 4.0f, 5.0f, 6.0f }, { 7.0f, 8.0f, 9.0f } } );
	g->flights.push_back( { { -1.0f, -2.0f, -3.0f }, { -4.0f, -5.0f, -6.0f } } );
	g->flightYaw = { 12.5f, -77.25f };
	g->flightSpeed = { 1234.5f, 0.0f };
	g->flightSteer = { 2, -1 };
	g->flightPre = { 1, 0 };

	const unsigned char kind0[n] = { EK_WALK, EK_JUMP, EK_TELEPORT, EK_PUSH, EK_LAUNCH };
	const unsigned char kind1[n] = { EK_LAUNCH, EK_WALK, EK_JUMP, EK_TELEPORT, EK_PUSH };
	const unsigned char kindH[n] = { EK_PUSH, EK_LAUNCH, EK_WALK, EK_JUMP, EK_TELEPORT };
	const int path0[n] = { -1, 0, 5, -1, 1 };
	const int path1[n] = { 2, -1, 0, -1, 1 };
	const int pathH[n] = { 0, 1, -1, 2, -1 };
	g->outStart.assign( (unsigned long)( n + 1 ), 0 );
	auto addEdge = [&]( int a, int to, unsigned char kind, int path ) {
		float speed = ( kind == EK_LAUNCH && path >= 0 && path < ( int )g->flightSpeed.size() )
			? g->flightSpeed[(unsigned long)( path )] : 0.0f;
		mergeEdge( g->edges, g->outStart[(unsigned long)( a )], { to, 0.0f, speed, ( EdgeKind )kind, path } );
	};
	for ( int a = 0; a < n; a++ ) {
		g->outStart[(unsigned long)( a )] = ( int )g->edges.size();
		addEdge( a, g->next[0][(unsigned long)( a )], kind0[a], path0[a] );
		addEdge( a, g->next[1][(unsigned long)( a )], kind1[a], path1[a] );
		addEdge( a, g->hasteNext[(unsigned long)( a )], kindH[a], pathH[a] );
	}
	g->outStart[(unsigned long)( n )] = ( int )g->edges.size();

	if ( navCacheWrite( g, &world, "selftest.bsp", &params ) != 0 ) {
		fprintf( stderr, "navcache: write failed\n" );
		delete g;
		return 1;
	}
	navGraph *l = navCacheLoad( &world, "selftest.bsp", &params );
	if ( !l ) {
		fprintf( stderr, "navcache: load failed or cache rejected\n" );
		delete g;
		return 2;
	}
	auto bad = [&]( const char *what ) {
		fprintf( stderr, "navcache: %s differs after the round trip\n", what );
		delete l;
		delete g;
		return 3;
	};
	auto sameFloats = []( const std::vector<float> &a, const std::vector<float> &b ) {
		return a.size() == b.size() && ( a.empty() || memcmp( a.data(), b.data(), a.size() * sizeof( float ) ) == 0 );
	};
	auto sameInts = []( const std::vector<int> &a, const std::vector<int> &b ) {
		return a.size() == b.size() && ( a.empty() || memcmp( a.data(), b.data(), a.size() * sizeof( int ) ) == 0 );
	};
	if ( l->legs != g->legs || l->w != g->w || l->h != g->h || l->cached != qtrue ) return bad( "header" );
	if ( l->cs != g->cs || l->ch != g->ch || l->jumpApex != g->jumpApex
		|| l->maxGapSpeed != g->maxGapSpeed || l->maxLaunchSpeed != g->maxLaunchSpeed ) return bad( "parameters" );
	if ( l->bmin[0] != g->bmin[0] || l->bmin[1] != g->bmin[1] || l->bmin[2] != g->bmin[2] ) return bad( "bounds" );
	if ( !sameFloats( l->x, g->x ) || !sameFloats( l->y, g->y ) || !sameFloats( l->z, g->z )
		|| !sameFloats( l->clear, g->clear ) || !sameInts( l->col, g->col ) ) return bad( "floors" );
	for ( int leg = 0; leg < g->legs; leg++ ) {
		if ( !sameFloats( l->dist[leg], g->dist[leg] ) || !sameInts( l->next[leg], g->next[leg] ) )
			return bad( "leg field" );
	}
	if ( !sameFloats( l->hasteDist, g->hasteDist ) || !sameInts( l->hasteNext, g->hasteNext ) ) return bad( "haste field" );
	if ( l->edges.size() != g->edges.size() ) return bad( "chosen edge count" );
	for ( size_t i = 0; i < g->edges.size(); i++ ) {
		const Edge &a = g->edges[i];
		const Edge &b = l->edges[i];
		if ( a.to != b.to || a.cost != b.cost || a.minSpeed != b.minSpeed || a.kind != b.kind || a.path != b.path )
			return bad( "chosen edge" );
	}
	if ( l->flights.size() != g->flights.size() ) return bad( "flight count" );
	for ( size_t i = 0; i < g->flights.size(); i++ ) {
		if ( l->flights[i].size() != g->flights[i].size() ) return bad( "flight point count" );
		for ( size_t k = 0; k < g->flights[i].size(); k++ )
			if ( memcmp( l->flights[i][k].data(), g->flights[i][k].data(), sizeof( float ) * 3 ) != 0 )
				return bad( "flight points" );
	}
	if ( !sameFloats( l->flightYaw, g->flightYaw ) || !sameFloats( l->flightSpeed, g->flightSpeed )
		|| !sameInts( l->flightSteer, g->flightSteer ) || !sameInts( l->flightPre, g->flightPre ) )
		return bad( "flight metadata" );

	std::string path = navCachePath( &world, "selftest.bsp", &params );
	delete l;
	delete g;
	unlink( path.c_str() );
	return 0;
}
#endif

extern "C" int navLegs( const navGraph *g ) {
	return g ? g->legs : -1;
}

extern "C" navGraph *navOpen( const simWorld *w, const char *bspPath, const navParams *p ) {
	/* The debug dumps read the full edge store; a cached graph only has
	 * the chosen edges, so those runs build instead of loading. */
	bool debug = getenv( "PUFFLING_NAV_EDGES" ) || getenv( "PUFFLING_NAV_COMPONENT" )
		|| getenv( "PUFFLING_NAV_PAIR" ) || getenv( "PUFFLING_NAV_SITES" )
		|| getenv( "PUFFLING_NAV_LAUNCHES" );
	if ( !debug ) {
		double t0 = navNowMs();
		navGraph *g = navCacheLoad( w, bspPath, p );
		if ( g ) {
			if ( navTimers() )
				printf( "nav: cache load %.1f ms, %zu floors, %d legs, %s\n",
					navNowMs() - t0, g->x.size(), g->legs, navCachePath( w, bspPath, p ).c_str() );
			return g;
		}
		if ( getenv( "PUFFLING_NAV_CACHE_VERBOSE" ) || navTimers() )
			fprintf( stderr, "nav: no cache for %s, building (puffling nav %s --build writes one)\n",
				navCacheKey( w, bspPath, p ).c_str(), bspPath );
	}
	navGraph *g = navBuild( w, bspPath, p );
	if ( !g ) return nullptr;
	navSolve( g, w );
	/* keep what the build cost: kragle's pads=1 field took about a
	 * minute and 3.2 GB on every lattice run because only an explicit
	 * --build ever wrote it */
	/* best-effort cache: a failed write must not fail the build */
	if ( !debug ) ( void ) navCacheWrite( g, w, bspPath, p );
	return g;
}


/* PUFFLING_NAV_EDGES="x y z": the floor under that origin, its cost-to-go and
 * its edges. Call after navSolve, which is where the fields appear. */
extern "C" void navDebugEdges( const navGraph *g, [[maybe_unused]] const simWorld *w ) {
	const char *env = getenv( "PUFFLING_NAV_EDGES" );
	char seeds[1024];
	if ( !env || !*env ) return;
	Q_strncpyz( seeds, env, sizeof( seeds ) );
	for ( char *seed = strtok( seeds, ";" ); seed; seed = strtok( NULL, ";" ) ) {
	float o[3];
	if ( sscanf( seed, "%f %f %f", &o[0], &o[1], &o[2] ) != 3 ) continue;
	int a = locate( g, o );
	if ( a < 0 ) { printf( "nav edges: no floor under %.0f %.0f %.0f\n", (double)(o[0]), (double)(o[1]), (double)(o[2]) ); return; }
	static const char *kinds[] = { "walk", "jump", "teleport", "push", "launch" };
	printf( "nav edges: floor %.0f %.0f z %.1f clear %.0f", (double)(g->x[(unsigned long)(a)]), (double)(g->y[(unsigned long)(a)]), (double)(g->z[(unsigned long)(a)]), (double)(g->clear[(unsigned long)(a)]) );
	if ( g->legs > 0 ) printf( " dist0 %.0f", (double)(g->dist[0][(unsigned long)(a)]) );
	if ( g->legs > 1 ) printf( " dist1 %.0f", (double)(g->dist[1][(unsigned long)(a)]) );
	printf( "\n" );
	for ( const Edge &e : outEdges( g, a ) )
		printf( "  %s -> %.0f %.0f z %.1f cost %.0f speed %.0f\n", kinds[e.kind], (double)(g->x[(unsigned long)(e.to)]), (double)(g->y[(unsigned long)(e.to)]), (double)(g->z[(unsigned long)(e.to)]), (double)(e.cost), (double)(e.minSpeed) );
	if ( getenv( "PUFFLING_NAV_PAIR" ) ) {
		float q[3];
		sscanf( getenv( "PUFFLING_NAV_PAIR" ), "%f %f %f", &q[0], &q[1], &q[2] );
		int b = locate( g, q );
		float need = 0;
		printf( "  pair -> %.0f %.0f z %.1f: jumpOpen %d need %.0f\n", (double)(g->x[(unsigned long)(b)]), (double)(g->y[(unsigned long)(b)]), (double)(g->z[(unsigned long)(b)]), jumpOpen( g, a, b, &need ), (double)(need) );
	}
	}
}

/* PUFFLING_NAV_COMPONENT="x y z[;x y z...]": the room each origin stands in.
 * Walk edges are the room; every other edge from a member to a floor outside
 * it is a way out, printed with the speed it needs. Pads the room's standing
 * boxes touch are listed too, so a pad edge's absence is visible. */
extern "C" void navDebugComponent( const navGraph *g, const simWorld *w ) {
	const char *env = getenv( "PUFFLING_NAV_COMPONENT" );
	if ( !env || !*env ) return;
	int n = ( int )g->x.size();
	static const char *kinds[] = { "walk", "jump", "teleport", "push", "launch" };
	char seeds[1024];
	Q_strncpyz( seeds, env, sizeof( seeds ) );
	for ( char *seed = strtok( seeds, ";" ); seed; seed = strtok( NULL, ";" ) ) {
	float o[3];
	if ( sscanf( seed, "%f %f %f", &o[0], &o[1], &o[2] ) != 3 ) continue;
	int start = locate( g, o );
	if ( start < 0 ) { printf( "nav component: no floor under %.0f %.0f %.0f\n", (double)(o[0]), (double)(o[1]), (double)(o[2]) ); continue; }
	std::vector<char> in( (unsigned long)(n), 0 );
	std::vector<int> q;
	q.push_back( start );
	in[(unsigned long)(start)] = 1;
	for ( size_t head = 0; head < q.size(); head++ ) {
		int a = q[head];
		for ( const Edge &e : outEdges( g, a ) ) {
			if ( e.kind != EK_WALK || in[(unsigned long)(e.to)] ) continue;
			in[(unsigned long)(e.to)] = 1;
			q.push_back( e.to );
		}
	}
	float lo[3] = { 1e30f, 1e30f, 1e30f }, hi[3] = { -1e30f, -1e30f, -1e30f };
	for ( int a : q ) {
		lo[0] = std::min( lo[0], g->x[(unsigned long)(a)] ); hi[0] = std::max( hi[0], g->x[(unsigned long)(a)] );
		lo[1] = std::min( lo[1], g->y[(unsigned long)(a)] ); hi[1] = std::max( hi[1], g->y[(unsigned long)(a)] );
		lo[2] = std::min( lo[2], g->z[(unsigned long)(a)] ); hi[2] = std::max( hi[2], g->z[(unsigned long)(a)] );
	}
	printf( "nav component at %.0f %.0f %.0f: %zu floors, x %.0f..%.0f y %.0f..%.0f z %.0f..%.0f\n",
		(double)(o[0]), (double)(o[1]), (double)(o[2]), q.size(), (double)(lo[0]), (double)(hi[0]), (double)(lo[1]), (double)(hi[1]), (double)(lo[2]), (double)(hi[2]) );
	for ( int a : q )
		printf( "  floor %.0f %.0f %.1f clear %.0f\n", (double)(g->x[(unsigned long)(a)]), (double)(g->y[(unsigned long)(a)]), (double)(g->z[(unsigned long)(a)]), (double)(g->clear[(unsigned long)(a)]) );
	for ( int t = 0; t < w->nTeleports; t++ ) {
		const simTeleport *tp = &w->teleports[t];
		int touch = 0;
		for ( int a : q )
			for ( int b = 0; b < tp->boxCount && !touch; b++ )
				if ( boxTouches( g, a, tp->boxMins[b], tp->boxMaxs[b], 0 ) ) touch++;
		printf( "  pad %d: %d floors touch, dest %.0f %.0f %.0f\n",
			t, touch, (double)(tp->dest[0]), (double)(tp->dest[1]), (double)(tp->dest[2]) );
	}
	printf( "  movers: none modeled\n" );
	float d0 = 1e30f, d1 = 1e30f;
	if ( g->legs > 0 ) for ( int a : q ) d0 = std::min( d0, g->dist[0][(unsigned long)(a)] );
	if ( g->legs > 1 ) for ( int a : q ) d1 = std::min( d1, g->dist[1][(unsigned long)(a)] );
	printf( "  cost to start %.0f, cost to finish %.0f%s%s\n", (double)(d0), (double)(d1),
		d0 < 1e29f ? "" : " (start unreachable)", d1 < 1e29f ? "" : " (finish unreachable)" );
	int exits = 0, byKind[5] = { 0, 0, 0, 0, 0 };
	for ( int a : q )
		for ( const Edge &e : outEdges( g, a ) ) {
			if ( in[(unsigned long)(e.to)] ) continue;
			byKind[e.kind]++;
			exits++;
		}
	printf( "  exits: %d (jump %d, teleport %d, push %d, launch %d)\n",
		exits, byKind[EK_JUMP], byKind[EK_TELEPORT], byKind[EK_PUSH], byKind[EK_LAUNCH] );
	for ( int a : q )
		for ( const Edge &e : outEdges( g, a ) ) {
			if ( in[(unsigned long)(e.to)] ) continue;
			printf( "  exit %s from %.0f %.0f %.1f -> %.0f %.0f %.1f cost %.0f speed %.0f\n",
				kinds[e.kind], (double)(g->x[(unsigned long)(a)]), (double)(g->y[(unsigned long)(a)]), (double)(g->z[(unsigned long)(a)]), (double)(g->x[(unsigned long)(e.to)]), (double)(g->y[(unsigned long)(e.to)]), (double)(g->z[(unsigned long)(e.to)]),
				(double)(e.cost), (double)(e.minSpeed) );
		}
	}
}

/* With --movers: whether a func_bobbing's top can be boarded. The pmove
 * never collides with a brush entity, and the map's three movers are
 * ±32 crushers whose tops sit 336 to 724 units above every floor near
 * them, so this prints 0 boardable and the graph needs no ride edges. */
extern "C" void navMoverReport( const navGraph *g, const simWorld *w ) {
	int n = ( int )g->x.size();
	for ( int i = 0; i < w->nMovers; i++ ) {
		const simMover *m = &w->movers[i];
		float topLow = m->maxs[2] - ( m->axis == 0 ? m->height : 0.0f );
		float topHigh = m->maxs[2] + ( m->axis == 0 ? m->height : 0.0f );
		int near = 0, board = 0, above = 0;
		float climb = 1e30f, drop = 1e30f;
		for ( int a = 0; a < n; a++ ) {
			if ( g->x[(unsigned long)(a)] < m->mins[0] - 64.0f || g->x[(unsigned long)(a)] > m->maxs[0] + 64.0f ) continue;
			if ( g->y[(unsigned long)(a)] < m->mins[1] - 64.0f || g->y[(unsigned long)(a)] > m->maxs[1] + 64.0f ) continue;
			float up = topLow - g->z[(unsigned long)(a)];
			if ( up >= -24.0f && up <= kClimb ) board++;
			if ( g->z[(unsigned long)(a)] >= topHigh - 24.0f ) above++;
			if ( up > 0.0f ) climb = std::min( climb, up );
			if ( -up > 0.0f ) drop = std::min( drop, -up );
			near++;
		}
		printf( "nav mover %d: x %.0f..%.0f y %.0f..%.0f top %.0f..%.0f, %d floors near\n",
			i, (double)(m->mins[0]), (double)(m->maxs[0]), (double)(m->mins[1]), (double)(m->maxs[1]), (double)(topLow), (double)(topHigh), near );
		printf( "  %d boardable, %d above the top; nearest floor %.0f below, %.0f above\n",
			board, above, climb < 1e29f ? (double)(climb) : (double)(-1.0f), drop < 1e29f ? (double)(drop) : (double)(-1.0f) );
	}
}

extern "C" float navCostToGo( const navGraph *g, int leg, const float *origin ) {
	if ( leg < 0 || leg >= g->legs ) return -1;
	int n = locate( g, origin );
	if ( n < 0 || g->dist[leg][(unsigned long)(n)] >= kInf ) return -1;
	return g->dist[leg][(unsigned long)(n)];
}

/* When the start cannot reach the finish: the floors the runner can
 * reach after the start (forward from the start's goal floors) that come
 * closest to floors with a route to the finish. The pair names the move
 * the graph lacks: a climb too high, a gap too wide, a launch. */
static void reportGaps( const navGraph *g ) {
	int n = ( int )g->x.size();
	std::vector<char> fromStart( (unsigned long)(n), 0 );
	std::vector<int> stack;
	for ( int a = 0; a < n; a++ ) if ( g->dist[0][(unsigned long)(a)] <= 0 ) { fromStart[(unsigned long)(a)] = 1; stack.push_back( a ); }
	while ( !stack.empty() ) {
		int a = stack.back();
		stack.pop_back();
		for ( const Edge &e : outEdges( g, a ) ) if ( !fromStart[(unsigned long)(e.to)] ) { fromStart[(unsigned long)(e.to)] = 1; stack.push_back( e.to ); }
	}
	/* nearest column holding a floor that reaches the finish, by a
	 * multi-source breadth-first sweep over the column grid */
	int cols = g->w * g->h;
	std::vector<int> near( (unsigned long)(cols), -1 );
	std::vector<int> queue;
	for ( int c = 0; c < cols; c++ )
		for ( int i = 0; i < g->cellCount[(unsigned long)(c)]; i++ )
			if ( g->dist[1][(unsigned long)(g->cellFirst[(unsigned long)(c)] + i)] < kInf ) { near[(unsigned long)(c)] = c; queue.push_back( c ); break; }
	for ( size_t q = 0; q < queue.size(); q++ ) {
		int c = queue[q], cx = c % g->w, cy = c / g->w;
		for ( int d = 0; d < 8; d++ ) {
			static const int ox[8] = { 1, -1, 0, 0, 1, 1, -1, -1 }, oy[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
			int nx = cx + ox[d], ny = cy + oy[d];
			if ( nx < 0 || ny < 0 || nx >= g->w || ny >= g->h ) continue;
			int nc = nx + ny * g->w;
			if ( near[(unsigned long)(nc)] >= 0 ) continue;
			near[(unsigned long)(nc)] = near[(unsigned long)(c)];
			queue.push_back( nc );
		}
	}
	struct Gap { float score; int a, b; };
	std::vector<Gap> gaps;
	for ( int a = 0; a < n; a++ ) {
		if ( !fromStart[(unsigned long)(a)] || g->dist[1][(unsigned long)(a)] < kInf || near[(unsigned long)(g->col[(unsigned long)(a)])] < 0 ) continue;
		int c = near[(unsigned long)(g->col[(unsigned long)(a)])], best = -1;
		float bestS = kInf;
		for ( int i = 0; i < g->cellCount[(unsigned long)(c)]; i++ ) {
			int b = g->cellFirst[(unsigned long)(c)] + i;
			if ( g->dist[1][(unsigned long)(b)] >= kInf ) continue;
			float sc = hypotf( g->x[(unsigned long)(b)] - g->x[(unsigned long)(a)], g->y[(unsigned long)(b)] - g->y[(unsigned long)(a)] ) + fabsf( g->z[(unsigned long)(b)] - g->z[(unsigned long)(a)] ) * 0.5f;
			if ( sc < bestS ) { bestS = sc; best = b; }
		}
		if ( best >= 0 ) gaps.push_back( { bestS, a, best } );
	}
	std::sort( gaps.begin(), gaps.end(), []( const Gap &l, const Gap &r ) { return l.score < r.score; } );
	fprintf( stderr, "nav: closest approaches from the start's side to floors that reach the finish:\n" );
	int shown = 0;
	std::vector<int> used;
	for ( const Gap &gp : gaps ) {
		bool dup = false;
		for ( int u : used ) if ( hypotf( g->x[(unsigned long)(u)] - g->x[(unsigned long)(gp.a)], g->y[(unsigned long)(u)] - g->y[(unsigned long)(gp.a)] ) < 128 ) dup = true;
		if ( dup ) continue;
		used.push_back( gp.a );
		fprintf( stderr, "  %.0f %.0f z %.1f -> %.0f %.0f z %.1f (%.0f across, %+.0f up)\n",
			(double)(g->x[(unsigned long)(gp.a)]), (double)(g->y[(unsigned long)(gp.a)]), (double)(g->z[(unsigned long)(gp.a)]), (double)(g->x[(unsigned long)(gp.b)]), (double)(g->y[(unsigned long)(gp.b)]), (double)(g->z[(unsigned long)(gp.b)]),
			(double)(hypotf( g->x[(unsigned long)(gp.b)] - g->x[(unsigned long)(gp.a)], g->y[(unsigned long)(gp.b)] - g->y[(unsigned long)(gp.a)] )), (double)(g->z[(unsigned long)(gp.b)] - g->z[(unsigned long)(gp.a)]) );
		if ( ++shown == 6 ) break;
	}
}

extern "C" [[nodiscard]] int navWriteRuler( const navGraph *g, const simWorld *w, const char *path, const float *from ) {
	if ( g->legs < 2 ) return -1;
	float spawn[3] = { w->spawnOrigin[0], w->spawnOrigin[1], w->spawnOrigin[2] };
	int a = locate( g, from ? from : spawn );
	int firstLeg = from ? 1 : 0;
	if ( a < 0 || g->dist[firstLeg][(unsigned long)(a)] >= kInf ) {
		fprintf( stderr, "nav: the finish is unreachable from %s\n",
			from ? "the requested point" : "the spawn" );
		return -1;
	}
	std::vector<int> chain;
	int forced = -1;   /* a chain index the string-pulling must keep */
	/* through a haste pickup first, when one is reachable and the start
	 * is reachable from it */
	if ( !from && !g->hasteDist.empty() && g->hasteDist[(unsigned long)(a)] < kInf ) {
		int h = a;
		std::vector<int> pre;
		while ( true ) {
			pre.push_back( h );
			if ( g->hasteDist[(unsigned long)(h)] <= 0 || g->hasteNext[(unsigned long)(h)] < 0 ) break;
			h = g->hasteNext[(unsigned long)(h)];
		}
		if ( g->dist[0][(unsigned long)(h)] < kInf ) {
			chain.insert( chain.end(), pre.begin(), pre.end() - 1 );
			forced = ( int )chain.size();
			printf( "nav: route takes the haste at %.0f %.0f first\n", (double)(g->x[(unsigned long)(h)]), (double)(g->y[(unsigned long)(h)]) );
			a = h;
		}
	}
	for ( int leg = firstLeg; leg < 2; leg++ ) {
		if ( g->dist[leg][(unsigned long)(a)] >= kInf ) {
			fprintf( stderr, "nav: the finish is unreachable from the route start (%.0f %.0f %.0f)\n", (double)(g->x[(unsigned long)(a)]), (double)(g->y[(unsigned long)(a)]), (double)(g->z[(unsigned long)(a)]) );
			reportGaps( g );
			return -1;
		}
		while ( true ) {
			chain.push_back( a );
			if ( g->dist[leg][(unsigned long)(a)] <= 0 || g->next[leg][(unsigned long)(a)] < 0 ) break;
			a = g->next[leg][(unsigned long)(a)];
		}
	}

	/* string-pull: keep a point only where the straight line to the next
	 * kept one would leave its floors, or at a jump or trigger edge */
	auto edgeKind = [&]( int from, int to ) {
		for ( const Edge &e : outEdges( g, from ) ) if ( e.to == to ) return e.kind;
		return EK_WALK;
	};
	auto straight = [&]( int i, int j ) {
		if ( forced > i && forced < j ) return false;
		for ( int k = i; k < j; k++ ) if ( edgeKind( chain[(unsigned long)(k)], chain[(unsigned long)(k + 1)] ) != EK_WALK ) return false;
		float x0 = g->x[(unsigned long)(chain[(unsigned long)(i)])], y0 = g->y[(unsigned long)(chain[(unsigned long)(i)])], z0 = g->z[(unsigned long)(chain[(unsigned long)(i)])];
		float x1 = g->x[(unsigned long)(chain[(unsigned long)(j)])], y1 = g->y[(unsigned long)(chain[(unsigned long)(j)])], z1 = g->z[(unsigned long)(chain[(unsigned long)(j)])];
		float len = hypotf( x1 - x0, y1 - y0 );
		int steps = ( int )( len / ( g->cs * 0.5f ) ) + 1;
		for ( int s = 1; s < steps; s++ ) {
			float f = ( float )s / (float)(steps);
			float p[3] = { x0 + ( x1 - x0 ) * f, y0 + ( y1 - y0 ) * f, z0 + ( z1 - z0 ) * f + kOriginOffset };
			int c = column( g, p[0], p[1] );
			if ( c < 0 ) return false;
			bool on = false;
			for ( int q = 0; q < g->cellCount[(unsigned long)(c)] && !on; q++ )
				if ( fabsf( g->z[(unsigned long)(g->cellFirst[(unsigned long)(c)] + q)] - ( p[2] - kOriginOffset ) ) <= 18.0f ) on = true;
			if ( !on ) return false;
		}
		return true;
	};
	std::vector<int> keep;
	size_t i = 0;
	keep.push_back( 0 );
	while ( i + 1 < chain.size() ) {
		size_t j = i + 1;
		while ( j + 1 < chain.size() && j - i < 400 && straight( ( int )i, ( int )j + 1 ) ) j++;
		keep.push_back( ( int )j );
		i = j;
	}

	FILE *f = fopen( path, "w" );
	if ( !f ) { fprintf( stderr, "nav: cannot write %s\n", path ); return -1; }
	if ( from )
		fprintf( f, "# nav ruler: from %.0f %.0f %.0f to the finish\n", (double)(from[0]), (double)(from[1]), (double)(from[2]) );
	else
		fprintf( f, "# nav ruler: spawn to the start trigger, then to the finish\n" );
	fprintf( f, "# columns: x y z clear [air]. z is the origin height over the floor;\n" );
	fprintf( f, "# clear is the open height above the segment starting here; air marks a\n" );
	fprintf( f, "# launch flight sample, which is no place to run to.\n" );
	/* The search rebuilds this graph for its field; a cap or pad set that
	 * let the ruler through must not change under it. Defaults write
	 * nothing, so existing rulers stay byte-identical. */
	if ( g->maxLaunchSpeed != 1600.0f )
		fprintf( f, "# nav max-launch-speed %.0f\n", (double)(g->maxLaunchSpeed) );
	if ( g->pads )
		fprintf( f, "# nav pads 1\n" );
	for ( size_t k = 0; k < keep.size(); k++ ) {
		int n = chain[(unsigned long)(keep[k])];
		float clear = g->clear[(unsigned long)(n)];
		if ( k + 1 < keep.size() )
			for ( int q = keep[k]; q <= keep[k + 1]; q++ ) clear = std::min( clear, g->clear[(unsigned long)(chain[(unsigned long)(q)])] );
		fprintf( f, "%.1f %.1f %.1f %.1f\n", (double)(g->x[(unsigned long)(n)]), (double)(g->y[(unsigned long)(n)]), (double)(g->z[(unsigned long)(n)] + kOriginOffset), (double)(clear) );
		/* a launch: the flight the sim flew, so the line runs into the
		 * ramp and up the shaft instead of straight at the landing */
		if ( k + 1 < keep.size() && keep[k + 1] == keep[k] + 1 ) {
			for ( const Edge &e : outEdges( g, n ) ) {
				if ( e.to != chain[(unsigned long)(keep[k + 1])] ) continue;
				if ( e.kind == EK_TELEPORT ) {
					/* the game moves the runner: no ground between the two
					 * points. A flight approach also carries the heading and
					 * its samples, so the hop runs into the pad instead of
					 * aiming straight at the destination across the map. */
					if ( e.path >= 0 ) {
						fprintf( f, "# teleport yaw %.0f\n", (double)(g->flightYaw[(unsigned long)(e.path)]) );
						for ( const auto &pt : g->flights[(unsigned long)(e.path)] )
							fprintf( f, "%.1f %.1f %.1f %.1f 1\n", (double)(pt[0]), (double)(pt[1]), (double)(pt[2]), (double)(510.0f) );
					} else
						fprintf( f, "# teleport\n" );
					break;
				}
				if ( e.kind == EK_PUSH ) {
					fprintf( f, "# push\n" );
					break;
				}
				if ( e.kind == EK_LAUNCH && e.path >= 0 ) {
					/* the flight's own heading: a node can be several sites,
					 * and launchYaw keeps only the first one's */
					int steer = e.path < ( int )g->flightSteer.size() ? g->flightSteer[(unsigned long)(e.path)] : -1;
					int pre = e.path < ( int )g->flightPre.size() ? g->flightPre[(unsigned long)(e.path)] : -1;
					fprintf( f, "# launch at %.0f ups yaw %.0f steer %d pre %d\n", (double)(e.minSpeed), (double)(g->flightYaw[(unsigned long)(e.path)]), steer, pre );
					for ( const auto &pt : g->flights[(unsigned long)(e.path)] )
						fprintf( f, "%.1f %.1f %.1f %.1f 1\n", (double)(pt[0]), (double)(pt[1]), (double)(pt[2]), (double)(510.0f) );
				}
			}
		}
	}
	fclose( f );
	{
		float total = 0;
		for ( size_t k = 1; k < chain.size(); k++ )
			total += hypotf( g->x[(unsigned long)(chain[k])] - g->x[(unsigned long)(chain[k - 1])], g->y[(unsigned long)(chain[k])] - g->y[(unsigned long)(chain[k - 1])] );
		printf( "nav: route %zu floors, %.0f units, %zu ruler points -> %s\n", chain.size(), (double)(total), keep.size(), path );
	}
	return ( int )keep.size();
}

extern "C" [[nodiscard]] int navWriteFieldPng( const navGraph *g, int leg, const char *path, float zmin, float zmax ) {
	if ( leg < 0 || leg >= g->legs ) return -1;
	float maxD = 0;
	for ( float d : g->dist[leg] ) if ( d < kInf ) maxD = std::max( maxD, d );
	std::vector<unsigned char> px( (unsigned long)(g->w * g->h * 3), 0 );
	for ( int cy = 0; cy < g->h; cy++ ) {
		for ( int cx = 0; cx < g->w; cx++ ) {
			int c = cx + cy * g->w, best = -1;
			for ( int i = 0; i < g->cellCount[(unsigned long)(c)]; i++ ) {
				int n = g->cellFirst[(unsigned long)(c)] + i;
				if ( g->z[(unsigned long)(n)] >= zmin && g->z[(unsigned long)(n)] <= zmax ) best = n;
			}
			if ( best < 0 ) continue;
			unsigned char *p = &px[(unsigned long)(( ( g->h - 1 - cy ) * g->w + cx ) * 3)];
			float d = g->dist[leg][(unsigned long)(best)];
			if ( d >= kInf ) { p[0] = 110; p[1] = 0; p[2] = 0; continue; }
			int r, gg, b;
			heightColor( d / std::max( 1.0f, maxD ), &r, &gg, &b );
			p[0] = (unsigned char)(r); p[1] = (unsigned char)(gg); p[2] = (unsigned char)(b);
		}
	}
	printf( "nav: field %d, cost-to-go 0 (white) .. %.0f (dark blue), dark red unreachable\n", leg, (double)(maxD) );
	return viewWritePng( path, g->w, g->h, px.data(), g->bmin[0], g->bmin[1], g->cs );
}
