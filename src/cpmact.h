/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The CPM air action model, derived from the pmove's own arithmetic.
 *
 * bg_pmove_cpm.c PM_AirMove selects one of three air key patterns:
 *
 *   pure side strafe   (fwd 0, side +-127): movementDir 2/6, so
 *                      wishspeed = min(scale, 30) and accel = 70. The
 *                      push is min(70*30*dt, 30 - v.wishdir): 16.8 ups
 *                      per 8 ms, and the clamp is v.wishdir = 13.2.
 *                      wishdir is 90 degrees off the view, so the
 *                      speed-optimal view sits 90 - asin(13.2/|v|) off
 *                      the velocity, on the strafe's side.
 *   forward only       (fwd +-127): air control turns the horizontal
 *                      velocity toward wishdir by k = 32*150*dot^2*dt,
 *                      keeps the speed, and PM_Accelerate adds at most
 *                      accel 1 * 320 * dt = 2.56 ups while below 320.
 *   diagonal           (fwd + side): accel 1, wishspeed 320 (416 with
 *                      haste), a 2.56 (3.33) ups push. The push is small
 *                      but the wish speed is the full 320, so at the
 *                      clamp boundary it gains about L(2w-L)/(2|v|) a
 *                      move: 0.82 ups at 1,000 (1.38 with haste), against
 *                      0.36 for the side strafe. It is the straight-line
 *                      gainer; the side strafe is the turner. (This line
 *                      once said the diagonal had no gain at speed, and
 *                      the hop search side-strafed only because of it.)
 *
 * These are the numbers the planners' analytic yaw laws use. */
#ifndef PUFFLING_CPMACT_H
#define PUFFLING_CPMACT_H

#include "sim.h"

/* df_promode 1's air settings, read from the pinned QVM
 * (0f0e21d1...): PM_AirMove fn@27932 takes accel 2.5 when the velocity
 * projection is negative and pm_airaccelerate (data 0x14b0 = 1.0)
 * otherwise, and overrides both to 70 / wishspeed 30 for movementDir 2
 * and 6. CPM_PM_Aircontrol fn@6683 turns with k = 4800*dot^2*frametime
 * (4800 = 32*150) and only for movementDir 0 or 4. PM_Friction fn@25995
 * uses pm_friction (data 0x14bc = 6.0) and pm_stopspeed (0x149c = 100.0).
 * The df_promode command sets g_gravity 800. */
#define CPM_ACT_WISHSPEED 30.0f
#define CPM_ACT_STRAFE_ACCEL 70.0f
#define CPM_ACT_AIR_ACCEL 1.0f
#define CPM_ACT_AIRSTOP_ACCEL 2.5f
#define CPM_ACT_AIRCONTROL 150.0f

/* The ups a full pure-side strafe adds in one step: 70 * 30 * dt. */
float cpmActStrafePush( int stepMs );
/* The velocity projection at which the push starts to be clamped:
 * wishspeed - push (13.2 ups at 8 ms). */
float cpmActStrafeClamp( int stepMs );

/* The view yaw of the speed-optimal pure-side strafe: wishdir sits at the
 * clamp boundary (90 - asin(clamp/|v|) off the velocity) on the side's
 * half of the circle. At rest it points wishdir along the velocity, which
 * is the only push that adds at all. */
float cpmActStrafeYaw( const playerState_t *ps, int side, float fallbackYaw );

/* The view yaw whose pure-side push points along dv, the velocity change
 * the caller wants: view = angle(dv) - side*90. When the wanted change is
 * bigger than the push the pmove clamps it, which is the hardest turn this
 * pattern can make; the solver still uses it as a candidate. */
float cpmActStrafeYawToward( int side, const float dv[2], float fallbackYaw );

/* The horizontal velocity one pure-side strafe at this view yaw leaves,
 * before collision, the way the pmove floats it; the 16-bit angle
 * quantization applies. Used by the snapping scan. */
void cpmActStrafeVelocity( const playerState_t *ps, int side, float yaw,
	float *vx, float *vy );

/* The pre-move velocity's projection on the pure-side wishdir. The push
 * is min(70*30*dt, 30 - this), so a projection near 30 - push is the
 * clamp boundary where a one-ups difference changes the push. */
float cpmActStrafeProjection( const playerState_t *ps, int side, float yaw );

/* PM_CmdScale's wish speed for W+strafe (+ optional jump), from the QVM:
 * total = sqrt(127^2 + 127^2 + up^2), max = 127, |wishvel| = 127*sqrt2,
 * so wishspeed = ps.speed * 127*sqrt2 / total. Without the jump key it is
 * ps.speed; with it 0.816*ps.speed. Haste matters: ps.speed is 416. */
float cpmActWishSpeed( const playerState_t *ps, int upKey );

/* The diagonal (W+strafe) keeps pm_airaccelerate = 1.0 and the full
 * ps.speed wish speed in CPM, so its clamp boundary is
 * acos((wishspeed - accel*dt*wishspeed)/|v|) on the wishdir, and the view
 * is 45 degrees short of that. This is the straight-line gainer, and it
 * gains 30% more with haste. */
float cpmActDiagonalYaw( const playerState_t *ps, int side, int upKey,
	float fallbackYaw );
void cpmActDiagonalVelocity( const playerState_t *ps, int side, int upKey,
	float yaw, float *vx, float *vy );

/* The view yaw an air-control (forward-only) move should hold to turn the
 * velocity toward targetHeading: the pmove turns toward wishdir, so the
 * view is the target. Returned with the turn budget in degrees the move
 * can deliver from the current state, so a caller can tell whether one
 * step is enough. */
float cpmActAirControlYaw( const playerState_t *ps, float targetHeading,
	float *turnOut );

#endif
