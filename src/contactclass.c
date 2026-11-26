/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "contactclass.h"

int simContactClassify( int entityNum, int contents, float normalZ,
	float loss, float zDelta, float slamSpeed ) {
	/* another player, or a map brush carrying a body: not world geometry */
	if ( entityNum != ENTITYNUM_WORLD || ( contents & CONTENTS_BODY ) )
		return SIM_CONTACT_ENTITY;
	/* bg_local.h's MIN_WALK_NORMAL: standable surface, so never a wall */
	if ( normalZ >= SIM_WALK_NORMAL )
		return SIM_CONTACT_FLOOR;
	if ( normalZ <= -0.5f )
		return SIM_CONTACT_CEILING;
	if ( loss >= slamSpeed )
		return SIM_CONTACT_WALL;
	/* a rise the step move resolved; the walk normal already excluded
	 * floors, so this is a stair or ledge */
	if ( zDelta >= 2.0f )
		return SIM_CONTACT_STEP;
	return SIM_CONTACT_GRAZE;
}
