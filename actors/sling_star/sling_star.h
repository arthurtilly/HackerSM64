#ifndef SLING_STAR_H
#define SLING_STAR_H

#include <ultra64.h>
struct GraphNode;
struct Object;

enum SlingStarPhase {
    SLING_STAR_IDLE, SLING_STAR_REVEAL, SLING_STAR_CAPTURE,
    SLING_STAR_WINDUP, SLING_STAR_COOLDOWN, SLING_STAR_HIDDEN, SLING_STAR_RELEASED
};

#define SLING_STAR_SPEED(speed) ((u32)(speed) << 16)
#define SLING_STAR_FROM_LUMA (1u << 24)
Gfx *geo_sling_star_turn(s32 context, struct GraphNode *node, void *matrix);
Gfx *geo_sling_star_two_sided_normals(s32 context, struct GraphNode *node, void *matrix);
Gfx *geo_sling_star_draw(s32 context, struct GraphNode *node, void *matrix);
Gfx *geo_sling_star_shadow(s32 context, struct GraphNode *node, void *matrix);
void update_star_capture_halos(struct Object *star, s32 emit);
Gfx *geo_star_capture_halos(s32 context, struct GraphNode *node, void *matrix);

#endif
