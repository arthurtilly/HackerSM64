#include <PR/ultratypes.h>
#include <PR/gbi.h>

#include "engine/math_util.h"
#include "engine/graph_node.h"
#include "engine/surface_collision.h"
#include "behavior_data.h"
#include "level_table.h"
#include "memory.h"
#include "level_update.h"
#include "object_helpers.h"
#include "object_list_processor.h"
#include "segment2.h"
#include "shadow.h"
#include "sm64.h"

/**
 * @file shadow.c
 * This file implements a self-contained subsystem used to draw shadows.
 */

/**
 * An array consisting of all the hardcoded rectangle shadows in the game.
 */
static const Vec2f sShadowRectangles[] = {
    { 7.2f, 4.6f }, // Spindel
    { 4.0f, 3.6f }, // Whomp
};

static s32 shadow_solidity(const struct Object *obj, s32 solidity, f32 fade) {
    if (obj == gMarioObject) {
        s32 frame = obj->header.gfx.animInfo.animFrame;
        switch (obj->header.gfx.animInfo.animID) {
            case MARIO_ANIM_IDLE_ON_LEDGE:    return 0;
            case MARIO_ANIM_FAST_LEDGE_GRAB:  return solidity * CLAMP(frame - 5, 0, 9) / 9;
            case MARIO_ANIM_SLOW_LEDGE_GRAB:  return solidity * CLAMP(frame - 21, 0, 12) / 12;
            case MARIO_ANIM_CLIMB_DOWN_LEDGE: return solidity * CLAMP(5 - frame, 0, 5) / 5;
        }
    }
    return solidity > 120 ? lerpf(solidity, 120.0f, fade) : solidity;
}

#ifdef ENABLE_VANILLA_LEVEL_SPECIFIC_CHECKS
/**
 * Slightly change the height of a shadow in levels with lava.
 */
static f32 lava_shadow_height(f32 floorHeight) {
    if (gCurrLevelNum == LEVEL_BITFS) {
        if (floorHeight < -3000.0f) return -3062.0f;
        if (floorHeight > 3400.0f) return 3492.0f;
    } else if (gCurrLevelNum == LEVEL_LLL && gCurrAreaIndex == 1) {
        return 5.0f;
    }
    return floorHeight;
}
#endif

// A graphics or animation offset can move the caster past the edge of its physics floor.
static s32 shadow_over_actor_floor(const struct Object *obj, const Vec3f pos, const Vec3f feet) {
    if (obj->gravityDir[1] == -1.0f) return pos[0] == feet[0] && pos[2] == feet[2];
    Vec3f delta, lateral;
    vec3_diff(delta, pos, feet);
    vec3_cross(lateral, delta, obj->gravityDir);
    return vec3_sumsq(lateral) < 0.0001f;
}

static struct Surface *find_shadow_floor(const struct Object *obj, const Vec3f pos, f32 range, f32 *distance) {
    s32 mario = obj == gMarioObject;
    struct Surface *floor = mario ? gMarioState->floor : obj->oFloor;
    const f32 *feet = mario ? gMarioState->pos : &obj->oPosVec;
    if (floor != NULL && obj->oHeldState == HELD_FREE && obj_normal_up(obj, floor->normal) > 0.0f
        && shadow_over_actor_floor(obj, pos, feet)) {
        *distance = obj_height(obj, pos) - (mario ? gMarioState->floorHeight : obj->oFloorHeight);
        return floor;
    }

    // Start slightly above the caster so graphics that dip into a slope still cast a shadow.
    Vec3f origin;
    struct SurfaceContact hit;
    obj_offset_up(obj, origin, pos, FIND_FLOOR_BUFFER);
    *distance = collision_raycast(origin, obj->gravityDir, range + FIND_FLOOR_BUFFER, 0.0f,
                                  COLLISION_FLAGS_NONE, &hit) - FIND_FLOOR_BUFFER;
    return hit.surface;
}

s32 project_shadow(const struct Object *obj, Vec3f pos, Vec3f normal, f32 range, f32 *distance) {
    struct Surface *floor = find_shadow_floor(obj, pos, range, distance);
    f32 waterRange = floor == NULL ? range : MIN(*distance, range);
    f32 water = raycast_water_surface(pos, obj->gravityDir, waterRange, normal);

    if (water >= 0.0f) {
        *distance = water;
    } else {
        if (floor == NULL) return FALSE;
        vec3_set(normal, floor->normal.x, floor->normal.y, floor->normal.z);
        if (floor->object != NULL && floor->object->behavior == segmented_to_virtual(bhvPlatformOnTrack)
            && floor->object->oPlatformOnTrackType == PLATFORM_ON_TRACK_TYPE_CARPET) {
            *distance -= 5.0f;
#ifdef ENABLE_VANILLA_LEVEL_SPECIFIC_CHECKS
        } else if (floor->type == SURFACE_BURNING && floor->normal.y == 1.0f && obj->gravityDir[1] < 0.0f) {
            f32 lavaY = pos[1] + obj->gravityDir[1] * *distance;
            *distance += (lava_shadow_height(lavaY) - lavaY) / obj->gravityDir[1];
#endif
        }
    }
    if (*distance < -80.0f || *distance > range) return FALSE;
    obj_add_up(obj, pos, -*distance);
    // Lift the translucent quad off the receiver to avoid z-fighting on the supporting face.
    for (s32 i = 0; i < 3; i++) pos[i] += 2.0f * normal[i];
    return TRUE;
}

Gfx *create_shadow(const struct Object *obj, const struct GraphNodeShadow *node, Vec3f pos, Mat4 transform) {
    if (obj->header.gfx.transformFlags & GRAPH_OBJ_NO_SHADOW) return NULL;
    Vec3f normal, forward;
    f32 distance;
    s32 fixedSize = node->shadowType == SHADOW_SQUARE_FIXED_SIZE;
    f32 range = obj == gMarioObject ? LEVEL_RAY_LENGTH : 1024.0f;
    if (!project_shadow(obj, pos, normal, range, &distance)) return NULL;
    s32 fixed = fixedSize || node->shadowType == SHADOW_SQUARE_PERMANENT || node->shadowType == SHADOW_CIRCLE_FIXED;
    f32 fade = fixed ? 0.0f : CLAMP(distance / 600.0f, 0.0f, 1.0f);
    s32 solidity = shadow_solidity(obj, node->shadowSolidity, fade);
    if (!solidity) return NULL;

    f32 radius = 0.5f * node->shadowScale;
    if (!fixedSize) radius *= obj->header.gfx.scale[0] * (1.0f - 0.5f * fade);
    Vec3f scale = { radius, radius, radius };
    if (node->shadowType >= SHADOW_RECTANGLE_HARDCODED_OFFSET) {
        const f32 *size = sShadowRectangles[node->shadowType - SHADOW_RECTANGLE_HARDCODED_OFFSET];
        scale[0] *= size[0];
        scale[2] *= size[1];
    }
    obj_yaw_direction(obj, forward, obj->header.gfx.angle[1]);
    mtxf_shadow(transform, normal, obj->gravityDir, forward, pos, scale);

    Gfx *displayList = alloc_display_list(4 * sizeof(Gfx));
    if (displayList == NULL) return NULL;
    s32 circle = node->shadowType == SHADOW_CIRCLE || node->shadowType == SHADOW_CIRCLE_FIXED;
    gSPDisplayList(&displayList[0], circle ? dl_shadow_circle : dl_shadow_square);
    gDPSetEnvColor(&displayList[1], 255, 255, 255, solidity);
    gSPDisplayList(&displayList[2], dl_shadow_end);
    gSPEndDisplayList(&displayList[3]);
    return displayList;
}
