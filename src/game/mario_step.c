#include <ultra64.h>

#include "sm64.h"
#include "engine/math_util.h"
#include "engine/surface_collision.h"
#include "mario.h"
#include "audio/external.h"
#include "game_init.h"
#include "interaction.h"
#include "object_helpers.h"
#include "mario_step.h"

#include "config.h"

static s16 sMovingSandSpeeds[] = { 12, 8, 4, 0 };

f32 mario_floor_with_water(struct MarioState *m, const Vec3f pos, f32 waterLevel, f32 height, struct SurfaceContact *floor) {
    f32 upY = -m->marioObj->gravityDir[1];
    if (!(m->action & ACT_FLAG_RIDING_SHELL) || waterLevel <= FLOOR_LOWER_LIMIT || upY <= WALL_MAX_UP) return height;
    f32 waterHeight = obj_height(m->marioObj, pos) + (waterLevel - pos[1]) / upY;
    if (floor->surface != NULL && waterHeight <= height) return height;
    static struct Surface water = { .type = SURFACE_VERY_SLIPPERY, .normal = { 0.0f, 1.0f, 0.0f } };
    water.originOffset = -waterLevel;
    *floor = (struct SurfaceContact){ .normal = water.normal, .type = water.type, .surface = &water };
    return waterHeight;
}

void mario_bonk_reflection(struct MarioState *m, u32 negateSpeed) {
    if (m->hasWall) {
        s16 wallAngle = m->wallYaw;
        m->faceAngle[1] = wallAngle - (s16)(m->faceAngle[1] - wallAngle);

        play_sound((m->flags & MARIO_METAL_CAP) ? SOUND_ACTION_METAL_BONK : SOUND_ACTION_BONK,
                   m->marioObj->header.gfx.cameraToObject);
    } else {
        play_sound(SOUND_ACTION_HIT, m->marioObj->header.gfx.cameraToObject);
    }

    if (negateSpeed) {
        mario_set_forward_vel(m, -m->forwardVel);
    } else {
        m->faceAngle[1] += 0x8000;
    }
}

u32 mario_update_quicksand(struct MarioState *m, f32 sinkingSpeed) {
    if (m->action & ACT_FLAG_RIDING_SHELL) {
        m->quicksandDepth = 0.0f;
    } else {
        if (m->quicksandDepth < 1.1f) {
            m->quicksandDepth = 1.1f;
        }

        switch (m->floorType) {
            case SURFACE_SHALLOW_QUICKSAND:
                if ((m->quicksandDepth += sinkingSpeed) >= 10.0f) {
                    m->quicksandDepth = 10.0f;
                }
                break;

            case SURFACE_SHALLOW_MOVING_QUICKSAND:
                if ((m->quicksandDepth += sinkingSpeed) >= 25.0f) {
                    m->quicksandDepth = 25.0f;
                }
                break;

            case SURFACE_QUICKSAND:
            case SURFACE_MOVING_QUICKSAND:
                if ((m->quicksandDepth += sinkingSpeed) >= 60.0f) {
                    m->quicksandDepth = 60.0f;
                }
                break;

            case SURFACE_DEEP_QUICKSAND:
            case SURFACE_DEEP_MOVING_QUICKSAND:
                if ((m->quicksandDepth += sinkingSpeed) >= 160.0f) {
                    update_mario_sound_and_camera(m);
                    return drop_and_set_mario_action(m, ACT_QUICKSAND_DEATH, 0);
                }
                break;

            case SURFACE_INSTANT_QUICKSAND:
            case SURFACE_INSTANT_MOVING_QUICKSAND:
                update_mario_sound_and_camera(m);
                return drop_and_set_mario_action(m, ACT_QUICKSAND_DEATH, 0);
                break;

            default:
                m->quicksandDepth = 0.0f;
                break;
        }
    }

    return FALSE;
}

u32 mario_push_off_steep_floor(struct MarioState *m, u32 action, u32 actionArg) {
    s16 floorDYaw = m->floorYaw - m->faceAngle[1];

    if (floorDYaw > -0x4000 && floorDYaw < 0x4000) {
        m->forwardVel = 16.0f;
        m->faceAngle[1] = m->floorYaw;
    } else {
        m->forwardVel = -16.0f;
        m->faceAngle[1] = m->floorYaw + 0x8000;
    }

    return set_mario_action(m, action, actionArg);
}

s32 mario_apply_floor_force(struct MarioState *m) {
    f32 speed;
    switch (m->floorType) {
        case SURFACE_DEEP_MOVING_QUICKSAND:
        case SURFACE_SHALLOW_MOVING_QUICKSAND:
        case SURFACE_MOVING_QUICKSAND:
        case SURFACE_INSTANT_MOVING_QUICKSAND:
            speed = sMovingSandSpeeds[m->floor->force >> 8];
            break;
        case SURFACE_HORIZONTAL_WIND:
            speed = 3.2f + (gGlobalTimer % 4);
            break;
        default:
            return FALSE;
    }
    s16 yaw = obj_yaw_in_frame(m->marioObj, NULL, (u16) m->floor->force << 8);
    if (m->floorType == SURFACE_HORIZONTAL_WIND && (m->action & ACT_FLAG_MOVING)) {
        speed = (m->forwardVel > 0.0f ? m->forwardVel * 0.5f : 8.0f) * absf(coss(m->faceAngle[1] - yaw));
    }
    m->vel[0] += speed * sins(yaw);
    m->vel[2] += speed * coss(yaw);
    return TRUE;
}

static void snap_stationary_mario(struct MarioState *m) {
    // A push off a ledge can leave the next floor far below Mario.
    if (m->floor != NULL && obj_height(m->marioObj, m->pos) <= m->floorHeight + 160.0f) {
        obj_set_height(m->marioObj, m->pos, m->floorHeight);
    }
    vec3f_copy(m->marioObj->header.gfx.pos, m->pos);
    vec3s_set(m->marioObj->header.gfx.angle, 0, m->faceAngle[1], 0);
}

void stop_and_set_height_to_floor(struct MarioState *m) {
    mario_set_forward_vel(m, 0.0f);
    m->vel[1] = 0.0f;
    snap_stationary_mario(m);
}

s32 stationary_ground_step(struct MarioState *m) {
    mario_set_forward_vel(m, 0.0f);
    if (mario_apply_floor_force(m)) return perform_ground_step(m);
    snap_stationary_mario(m);
    return GROUND_STEP_NONE;
}

enum MarioMovement { MOVE_GROUND, MOVE_AIR, MOVE_SWIM };

static const struct ActorShape sMarioShapes[] = {
    [MOVE_GROUND] = { 50.0f, 100.0f, 100.0f, 160.0f },
    [MOVE_AIR]    = { 50.0f,  50.0f, 110.0f, 160.0f },
    [MOVE_SWIM]   = { 110.0f, 80.0f,  80.0f, 160.0f },
};

static const struct ActorShape *mario_shape(struct MarioState *m, enum MarioMovement mode) {
    // Both ground probes clear the same 50-unit riser. The short one fits beneath a low lintel.
    static const struct ActorShape crawling = { 23.0f, 73.0f, 73.0f, 2 * MARIO_CRAWL_RADIUS };
    if (mode == MOVE_GROUND && (m->action & ACT_FLAG_SHORT_HITBOX)) return &crawling;
    return &sMarioShapes[mode];
}

void resolve_mario_ground_walls(struct MarioState *m) {
    const struct ActorShape *shape = mario_shape(m, MOVE_GROUND);
    resolve_actor_wall(m->marioObj, m->pos, shape->lowerOffset, shape->radius, 1.0f, NULL);
}

struct MarioSweep {
    Vec3f pos;
    struct SurfaceContact wall, floor, ceil;
    s32 atBoundary;
};

static s32 clamp_to_level(Vec3f pos) {
    if (!is_outside_level_bounds(pos[0], pos[2])) return FALSE;
    f32 limit = LEVEL_BOUNDARY_MAX - 1.0f;
    pos[0] = CLAMP(pos[0], -limit, limit);
    pos[2] = CLAMP(pos[2], -limit, limit);
    return TRUE;
}

static void sweep_mario(struct MarioState *m, enum MarioMovement mode, const Vec3f displacement, struct MarioSweep *result) {
    struct ActorShape shape = *mario_shape(m, mode);
    Vec3f move, end, up;
    vec3_scale_dest(up, m->marioObj->gravityDir, -1.0f);
    vec3_copy(move, displacement);
    vec3_copy(result->pos, m->pos);
    result->floor.surface = result->ceil.surface = result->wall.surface = NULL;
    result->atBoundary = FALSE;

    for (s32 i = 0; i <= 3 && vec3_sumsq(move) > 0.000001f; i++) {
        struct SweepHit hit;
        if (i == 3) {
            // Wedged between walls, Mario can still rise to a ceiling or fall to a floor.
            f32 vertical = vec3_dot(move, up);
            if (absf(vertical) <= 0.001f) break;
            vec3_scale_dest(move, up, vertical);
            shape.radius = 0.0f;
        }
        vec3_sum(end, result->pos, move);
        if (clamp_to_level(end)) {
            result->atBoundary = TRUE;
            vec3_diff(move, end, result->pos);
        }
        if (!sweep_actor(result->pos, move, up, &shape, &hit)) {
            vec3_copy(result->pos, end);
            break;
        }
        for (s32 axis = 0; axis < 3; axis++) result->pos[axis] += move[axis] * hit.time;
        vec3_scale(move, 1.0f - hit.time);
        f32 inward = MIN(vec3_dot(move, hit.normal), 0.0f);

        f32 faceUp = obj_normal_up(m->marioObj, hit.face.normal);
        f32 contactUp = vec3_dot(hit.normal, up);
        s32 wall = absf(faceUp) <= WALL_MAX_UP;
        if (!wall) {
            if (faceUp > 0.0f) result->floor = hit.face;
            else result->ceil = hit.face;
            if (mode == MOVE_AIR) break;
            vec3_scale_dest(hit.normal, up, 1.0f / contactUp);
        } else {
            if (mode == MOVE_SWIM || (absf(faceUp) <= WALL_KICK_MAX_UP && absf(contactUp) <= WALL_KICK_MAX_UP)) {
                result->wall = hit.face;
            }
            // Near the pole of a sphere the edge normal has little sideways direction.
            if (1.0f - sqr(contactUp) < 0.25f) {
                vec3_set(hit.normal, hit.face.normal.x, hit.face.normal.y, hit.face.normal.z);
                contactUp = faceUp;
            }
            for (s32 axis = 0; axis < 3; axis++) hit.normal[axis] -= up[axis] * contactUp;
            vec3_scale(hit.normal, 1.0f / (1.0f - sqr(contactUp)));
        }
        f32 push = wall ? hit.depth + 0.02f : 0.0f;
        for (s32 axis = 0; axis < 3; axis++) {
            result->pos[axis] += hit.normal[axis] * push;
            move[axis] -= hit.normal[axis] * inward;
        }
        result->atBoundary |= clamp_to_level(result->pos);
    }
}

static f32 find_step_floor(struct MarioState *m, Vec3f pos, struct SurfaceContact *floor) {
    f32 height = find_actor_floor(m->marioObj, pos, 0.0f, floor);
    if (m->action & ACT_FLAG_RIDING_SHELL) {
        height = mario_floor_with_water(m, pos, find_water_level(pos[0], pos[1], pos[2]), height, floor);
    }
    return height;
}

s32 perform_ground_step(struct MarioState *m) {
    struct MarioSweep step;
    const struct Normal *n = &m->floorNormal;
    Vec3f move = { n->y * m->vel[0], -(n->x * m->vel[0] + n->z * m->vel[2]), n->y * m->vel[2] };
    obj_local_to_world(m->marioObj, move, move);
    sweep_mario(m, MOVE_GROUND, move, &step);
    set_mario_wall(m, &step.wall);

    struct SurfaceContact floor, ceil;
    f32 floorHeight = find_step_floor(m, step.pos, &floor);
    f32 height = obj_height(m->marioObj, step.pos);
    s32 leftGround = floor.surface == NULL || height > floorHeight + 100.0f;
    if (!leftGround) height = floorHeight;
    f32 clearance = mario_shape(m, MOVE_GROUND)->height;
    f32 ceilHeight = find_actor_ceil(m->marioObj, step.pos, floorHeight, clearance, &ceil);
    s32 result = GROUND_STEP_NONE;
    if (ceil.surface != NULL && height + clearance > ceilHeight) {
        result = GROUND_STEP_HIT_WALL;
    } else {
        obj_set_height(m->marioObj, step.pos, height);
        vec3_copy(m->pos, step.pos);
        set_mario_floor(m, &floor, floorHeight);
        if (leftGround) {
            result = GROUND_STEP_LEFT_GROUND;
        } else if (step.atBoundary || step.ceil.surface != NULL) {
            result = GROUND_STEP_HIT_WALL;
        } else if (m->hasWall) {
            s16 difference = abs_angle_diff(m->wallYaw, m->faceAngle[1]);
            if (difference < DEGREES(60) || difference > DEGREES(120)) result = GROUND_STEP_HIT_WALL;
        }
    }
    m->terrainSoundAddend = mario_get_terrain_sound_addend(m);
    vec3f_copy(m->marioObj->header.gfx.pos, m->pos);
    vec3s_set(m->marioObj->header.gfx.angle, 0, m->faceAngle[1], 0);
    return result;
}

static s32 try_ledge_grab(struct MarioState *m, const struct SurfaceContact *wall) {
    struct Normal n = obj_local_normal(m->marioObj, wall->normal);
    if (m->vel[1] > 0.0f || n.x * m->vel[0] + n.z * m->vel[2] > 0.0f) return FALSE;
    Vec3f ledge, hands, reach = { -n.x, 0.0f, -n.z };
    obj_offset_local(m->marioObj, ledge, m->pos, reach[0] * 60.0f, sMarioShapes[MOVE_AIR].height, reach[2] * 60.0f);
    obj_local_to_world(m->marioObj, reach, reach);
    if (is_outside_level_bounds(ledge[0], ledge[2])) return FALSE;
    struct SurfaceContact floor;
    f32 distance = collision_raycast(ledge, m->marioObj->gravityDir, 60.0f, WALL_MAX_UP, 0, &floor);
    if (distance < 0.0f) return FALSE;
#ifdef DONT_LEDGE_GRAB_STEEP_SLOPES
    if (obj_normal_up(m->marioObj, floor.normal) < COS25) return FALSE;
#endif
    obj_add_up(m->marioObj, ledge, -distance);
    f32 height = obj_height(m->marioObj, ledge);
    vec3_copy(hands, m->pos);
    obj_set_height(m->marioObj, hands, height + 3.0f);
    if (collision_raycast(hands, reach, 60.0f, 0.0f, 0, NULL) >= 0.0f) return FALSE;
    vec3_copy(m->pos, ledge);
    set_mario_floor(m, &floor, height);
    m->faceAngle[0] = 0;
    m->faceAngle[1] = atan2s(n.z, n.x) + 0x8000;
    return TRUE;
}

static s32 move_mario_in_air(struct MarioState *m, u32 stepArg) {
    struct MarioSweep step;
    Vec3f move;
    obj_local_to_world(m->marioObj, move, m->vel);
    if (m->gravityTurnLift != 0.f) {
        obj_add_up(m->marioObj, move, m->gravityTurnLift);
        m->gravityTurnLift = 0.f;
    }
    sweep_mario(m, MOVE_AIR, move, &step);
    vec3_copy(m->pos, step.pos);
    set_mario_wall(m, &step.wall);
    if (step.floor.surface != NULL) {
        set_mario_floor(m, &step.floor, obj_height(m->marioObj, m->pos));
        return AIR_STEP_LANDED;
    }

    struct SurfaceContact floor;
    f32 floorHeight = find_step_floor(m, m->pos, &floor);
    set_mario_floor(m, &floor, floorHeight);
    if (floor.surface != NULL && m->vel[1] <= 0.0f && obj_height(m->marioObj, m->pos) <= floorHeight) {
        obj_set_height(m->marioObj, m->pos, floorHeight);
        return AIR_STEP_LANDED;
    }
    if (step.ceil.surface != NULL) {
        m->ceil = step.ceil.surface;
        m->ceilHeight = obj_height(m->marioObj, m->pos) + sMarioShapes[MOVE_AIR].height;
        if (m->vel[1] < 0.0f) return AIR_STEP_HIT_CEILING;
        struct Object *ceilingObj = m->ceil->object;
        if (m->vel[1] > 0.0f && step.ceil.type == SURFACE_BUMPABLE && ceilingObj && !ceilingObj->oIntangibleTimer) {
            attack_object(ceilingObj, INT_HIT_FROM_BELOW);
            hit_object_from_below(m, ceilingObj);
        }
        m->vel[1] = 0.0f;
#ifdef HANGING_FIX
        if (!(m->prevAction & ACT_FLAG_HANGING) && step.ceil.type == SURFACE_HANGABLE) return AIR_STEP_GRABBED_CEILING;
#else
        if ((stepArg & AIR_STEP_CHECK_HANG) && step.ceil.type == SURFACE_HANGABLE) return AIR_STEP_GRABBED_CEILING;
#endif
    }
    if (m->hasWall) {
        if ((stepArg & AIR_STEP_CHECK_LEDGE_GRAB) && try_ledge_grab(m, &step.wall)) return AIR_STEP_GRABBED_LEDGE;
        if (step.wall.type == SURFACE_BURNING) return AIR_STEP_HIT_LAVA_WALL;
        if (abs_angle_diff(m->wallYaw, m->faceAngle[1]) > DEGREES(180 - WALL_KICK_DEGREES)
            && m->vel[0] * sins(m->wallYaw) + m->vel[2] * coss(m->wallYaw) < 0.0f) {
            m->flags |= MARIO_AIR_HIT_WALL;
            return AIR_STEP_HIT_WALL;
        }
    }
    return AIR_STEP_NONE;
}

s32 move_mario_in_water(struct MarioState *m, const Vec3f move) {
    struct MarioSweep step;
    struct SurfaceContact floor, ceil;
    f32 height = sMarioShapes[MOVE_SWIM].height;
    sweep_mario(m, MOVE_SWIM, move, &step);
    f32 floorHeight = find_step_floor(m, step.pos, &floor);
    f32 ceilHeight = find_actor_ceil(m->marioObj, step.pos, floorHeight, height, &ceil);
    if (floor.surface != NULL && ceil.surface != NULL && ceilHeight - floorHeight < height) return WATER_STEP_CANCELLED;

    s32 result = WATER_STEP_NONE;
    if (floor.surface != NULL && obj_height(m->marioObj, step.pos) < floorHeight) {
        obj_set_height(m->marioObj, step.pos, floorHeight);
        result = WATER_STEP_HIT_FLOOR;
    } else if (ceil.surface != NULL && obj_height(m->marioObj, step.pos) + height > ceilHeight) {
        obj_set_height(m->marioObj, step.pos, ceilHeight - height);
        result = WATER_STEP_HIT_CEILING;
    } else if (step.floor.surface != NULL) {
        result = WATER_STEP_HIT_FLOOR;
    } else if (step.ceil.surface != NULL) {
        result = WATER_STEP_HIT_CEILING;
    } else if (step.wall.surface != NULL) {
        result = WATER_STEP_HIT_WALL;
    } else if (step.atBoundary) {
        result = WATER_STEP_CANCELLED;
    }
    set_mario_floor(m, &floor, floorHeight);
    vec3_copy(m->pos, step.pos);
    return result;
}

static s32 should_shorten_jump(struct MarioState *m) {
    return (m->flags & MARIO_JUMPING) && (m->action & ACT_FLAG_CONTROL_JUMP_HEIGHT)
        && !(m->action & (ACT_FLAG_INTANGIBLE | ACT_FLAG_INVULNERABLE))
        && !(m->input & INPUT_A_DOWN) && m->vel[1] > 20.f;
}

static void apply_gravity(struct MarioState *m, f32 scale) {
    f32 acceleration = 4.f;
    f32 terminal = -75.f;
    if (m->action == ACT_TWIRLING && m->vel[1] < 0.f) {
        f32 weight = m->angleVel[1] > 1024 ? 1024.f / m->angleVel[1] : 1.f;
#ifdef Z_TWIRL
        if (m->input & INPUT_Z_DOWN) weight *= 4.f;
#endif
        terminal *= weight;
        acceleration *= weight;
    } else if (m->action == ACT_SHOT_FROM_CANNON) {
        acceleration = 1.f;
    } else if (m->action == ACT_SLING_STAR_LAUNCH) {
        acceleration = 3.6f; // Mario's Galaxy power jump uses 0.9 units per Wii tick squared.
    } else if (m->action == ACT_LONG_JUMP || m->action == ACT_SLIDE_KICK || m->action == ACT_BBH_ENTER_SPIN) {
        acceleration = 2.f;
    } else if (m->action == ACT_LAVA_BOOST || m->action == ACT_FALL_AFTER_STAR_GRAB) {
        acceleration = 3.2f;
        terminal = -65.f;
    } else if (m->action == ACT_GETTING_BLOWN) {
        acceleration = m->windGravity;
    } else if (should_shorten_jump(m)) {
        m->vel[1] *= 0.25f;
        m->flags &= ~MARIO_JUMPING;
        return;
    } else if (m->action & ACT_FLAG_METAL_WATER) {
        acceleration = 1.6f;
        terminal = -16.f;
    } else if ((m->flags & MARIO_WING_CAP) && m->vel[1] < 0.f && (m->input & INPUT_A_DOWN)) {
        m->marioBodyState->wingFlutter = TRUE;
        acceleration = 2.f;
        terminal = -37.5f;
    }
    // A fast tangent velocity can already exceed terminal speed along the new down.
    m->vel[1] += CLAMP(terminal - m->vel[1], -acceleration, acceleration) * scale;
    if (m->vel[1] <= 20.f) m->flags &= ~MARIO_JUMPING;
}

void apply_vertical_wind(struct MarioState *m) {
    f32 maxVelY;

    if (m->action != ACT_GROUND_POUND) {
        f32 offsetY = m->pos[1] - -1500.0f;

        if (m->floorType == SURFACE_VERTICAL_WIND && -3000.0f < offsetY && offsetY < 2000.0f) {
            if (offsetY >= 0.0f) {
                maxVelY = 10000.0f / (offsetY + 200.0f);
            } else {
                maxVelY = 50.0f;
            }

            if (m->vel[1] < maxVelY) {
                if ((m->vel[1] += maxVelY / 8.0f) > maxVelY) {
                    m->vel[1] = maxVelY;
                }
            }
        }
    }
}

s32 perform_air_step(struct MarioState *m, u32 stepArg) {
    f32 gravityScale = 1.f;
    if (stepArg & AIR_STEP_GRAVITY_TURN) {
        // Galaxy lets Mario coast through a flip and pushes him off a nearby floor.
        f32 height = m->floor ? obj_height(m->marioObj, m->pos) - m->floorHeight : LEVEL_RAY_LENGTH;
        gravityScale = height < 300.f ? 0.f : 0.3f;
        if (height < 200.f) {
            m->vel[1] = 0.f;
            gravityScale = -0.1f;
        }
    }
    s32 stepResult = move_mario_in_air(m, stepArg);

    if (m->vel[1] >= 0.0f) {
        m->peakHeight = obj_height(m->marioObj, m->pos);
    }

    m->terrainSoundAddend = mario_get_terrain_sound_addend(m);

    if (m->action != ACT_FLYING) {
        apply_gravity(m, gravityScale);
    }
    apply_vertical_wind(m);

    vec3f_copy(m->marioObj->header.gfx.pos, m->pos);
    vec3s_set(m->marioObj->header.gfx.angle, 0, m->faceAngle[1], 0);

    return stepResult;
}
