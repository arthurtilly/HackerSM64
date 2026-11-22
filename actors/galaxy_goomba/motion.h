#ifndef GALAXY_GOOMBA_MOTION_H
#define GALAXY_GOOMBA_MOTION_H

#include "types.h"

enum GalaxyGoombaTrackId {
    GALAXY_GOOMBA_CHILD_OFFSETS = 0,
    GALAXY_GOOMBA_EYE_STATE = 9,
    GALAXY_GOOMBA_OUTER_SCALE = 10,
    GALAXY_GOOMBA_TRACK_COUNT = 13
};

struct GalaxyGoombaTrack {
    u16 count;
    u16 offset;
};

extern const s16 galaxy_goomba_motion_values[];
extern const struct GalaxyGoombaTrack galaxy_goomba_motion_index[][GALAXY_GOOMBA_TRACK_COUNT];
Gfx *geo_galaxy_goomba_prepare(s32 callContext, struct GraphNode *node, Mat4 parentMatrix);

#endif
