#ifndef SHADOW_H
#define SHADOW_H

#include <PR/ultratypes.h>
#include <PR/gbi.h>

#include "types.h"

/**
 * Shadow types. Circles, squares and hardcoded rectangles share one quad.
 */
enum ShadowType {
#ifdef LEGACY_SHADOW_IDS
    LEGACY_SHADOW_CIRCLE_9_VERTS             =  0,
    LEGACY_SHADOW_CIRCLE_4_VERTS             =  1,
    LEGACY_SHADOW_CIRCLE_4_VERTS_FLAT_UNUSED =  2,
    LEGACY_SHADOW_SQUARE_PERMANENT           = 10,
    LEGACY_SHADOW_SQUARE_SCALABLE            = 11,
    LEGACY_SHADOW_SQUARE_TOGGLABLE           = 12,
    LEGACY_SHADOW_CIRCLE_PLAYER              = 99,

    SHADOW_CIRCLE           = 5,
    SHADOW_CIRCLE_PLAYER    = SHADOW_CIRCLE,
    SHADOW_CIRCLE_4_VERTS   = SHADOW_CIRCLE,
    SHADOW_CIRCLE_9_VERTS   = SHADOW_CIRCLE,
    SHADOW_SQUARE           = 6,
    SHADOW_SQUARE_PERMANENT = 7,
    SHADOW_SQUARE_SCALABLE  = SHADOW_SQUARE,
    SHADOW_SQUARE_TOGGLABLE = SHADOW_SQUARE,
#else
    SHADOW_CIRCLE           = 0,
    SHADOW_CIRCLE_PLAYER    = SHADOW_CIRCLE,
    SHADOW_CIRCLE_4_VERTS   = SHADOW_CIRCLE,
    SHADOW_CIRCLE_9_VERTS   = SHADOW_CIRCLE,
    SHADOW_SQUARE           = 1,
    SHADOW_SQUARE_PERMANENT = 2,
    SHADOW_SQUARE_SCALABLE  = SHADOW_SQUARE,
    SHADOW_SQUARE_TOGGLABLE = SHADOW_SQUARE,
#endif
    SHADOW_CIRCLE_FIXED = 8, // Galaxy volume shadows keep their footprint as the caster rises.
    SHADOW_SQUARE_FIXED_SIZE = 9, // Authored world size, independent of the animated joint scale.
    /**
     * This defines an offset after which rectangular shadows with custom
     * widths and heights can be defined.
     */
    SHADOW_RECTANGLE_HARDCODED_OFFSET = 50,
    SHADOW_RECTANGLE_SPINDEL          = (0 + SHADOW_RECTANGLE_HARDCODED_OFFSET),
    SHADOW_RECTANGLE_WHOMP            = (1 + SHADOW_RECTANGLE_HARDCODED_OFFSET),
};

struct GraphNodeShadow;
s32 project_shadow(const struct Object *obj, Vec3f pos, Vec3f normal, f32 range, f32 *distance);

// Project pos along gravity and build the shadow's world transform and display list.
Gfx *create_shadow(const struct Object *obj, const struct GraphNodeShadow *node, Vec3f pos, Mat4 transform);

#endif // SHADOW_H
