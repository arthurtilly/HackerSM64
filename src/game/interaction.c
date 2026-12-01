#include <PR/ultratypes.h>

#include "area.h"
#include "actors/common1.h"
#include "audio/external.h"
#include "behavior_actions.h"
#include "behavior_data.h"
#include "camera.h"
#include "course_table.h"
#include "dialog_ids.h"
#include "engine/math_util.h"
#include "engine/surface_collision.h"
#include "game_init.h"
#include "interaction.h"
#include "level_update.h"
#include "mario.h"
#include "mario_step.h"
#include "memory.h"
#include "obj_behaviors.h"
#include "object_helpers.h"
#include "object_collision.h"
#include "save_file.h"
#include "seq_ids.h"
#include "sm64.h"
#include "sound_init.h"
#include "rumble_init.h"
#include "config.h"

static u8 sDelayInvincTimer;
static u8 sInvulnerable;

static u32 sForwardKnockbackActions[][3] = {
//    Soft                        Normal                 Hard
    { ACT_SOFT_FORWARD_GROUND_KB, ACT_FORWARD_GROUND_KB, ACT_HARD_FORWARD_GROUND_KB }, // Ground
    { ACT_FORWARD_AIR_KB,         ACT_FORWARD_AIR_KB,    ACT_HARD_FORWARD_AIR_KB    }, // Air
    { ACT_FORWARD_WATER_KB,       ACT_FORWARD_WATER_KB,  ACT_FORWARD_WATER_KB       }, // Water
};

static u32 sBackwardKnockbackActions[][3] = {
//    Soft                         Normal                  Hard
    { ACT_SOFT_BACKWARD_GROUND_KB, ACT_BACKWARD_GROUND_KB, ACT_HARD_BACKWARD_GROUND_KB }, // Ground
    { ACT_BACKWARD_AIR_KB,         ACT_BACKWARD_AIR_KB,    ACT_HARD_BACKWARD_AIR_KB    }, // Air
    { ACT_BACKWARD_WATER_KB,       ACT_BACKWARD_WATER_KB,  ACT_BACKWARD_WATER_KB       }, // Water
};

static u8 sDisplayingDoorText = FALSE;
static u8 sJustTeleported = FALSE;
static u8 sPssSlideStarted = FALSE;

/**
 * Returns the type of cap Mario is wearing.
 */
u32 get_mario_cap_flag(struct Object *capObject) {
    const BehaviorScript *script = virtual_to_segmented(SEGMENT_BEHAVIOR_DATA, capObject->behavior);

    if (script == bhvNormalCap) {
        return MARIO_NORMAL_CAP;
    } else if (script == bhvMetalCap) {
        return MARIO_METAL_CAP;
    } else if (script == bhvWingCap) {
        return MARIO_WING_CAP;
    } else if (script == bhvVanishCap) {
        return MARIO_VANISH_CAP;
    }

    return 0;
}

/**
 * Returns true if the passed in object has a moving angle yaw
 * in the angular range given towards Mario.
 */
u32 object_facing_mario(struct MarioState *m, struct Object *obj, s16 angleRange) {
    Vec3f direction;
    vec3_diff(direction, m->pos, &obj->oPosVec);
    return abs_angle_diff(obj_yaw_from_direction(obj, direction), obj->oMoveAngleYaw) <= angleRange;
}

s16 mario_obj_angle_to_object(struct MarioState *m, struct Object *obj) {
    Vec3f direction;
    vec3_diff(direction, &obj->oPosVec, m->pos);
    return obj_yaw_from_direction(m->marioObj, direction);
}

/**
 * Determines Mario's interaction with a given object depending on their proximity,
 * action, speed, and position.
 */
u32 determine_interaction(struct MarioState *m, struct Object *obj) {
    u32 action = m->action;
    if (action & ACT_FLAG_ATTACKING) {
        switch (action) {
            case ACT_PUNCHING:
            case ACT_MOVE_PUNCHING:
            case ACT_JUMP_KICK:
                if (m->flags & (MARIO_PUNCHING | MARIO_KICKING | MARIO_TRIPPING)) {
                    s32 angle = abs_angle_diff(mario_obj_angle_to_object(m, obj), m->faceAngle[1]);
                    if ((m->flags & MARIO_TRIPPING) && angle <= 0x4000) return INT_TRIP;
                    if (angle <= 0x2AAA) {
                        if (m->flags & MARIO_KICKING) return INT_KICK;
                        if (m->flags & MARIO_PUNCHING) return INT_PUNCH;
                    }
                }
                break;
            case ACT_GROUND_POUND_LAND:
            case ACT_TWIRL_LAND:
                if (m->actionState != 0) break;
                // fall through
            case ACT_GROUND_POUND:
            case ACT_TWIRLING:
                if (m->vel[1] < 0.0f) return INT_GROUND_POUND_OR_TWIRL;
                break;
            case ACT_SLIDE_KICK:
            case ACT_SLIDE_KICK_SLIDE:
                return INT_SLIDE_KICK;
            default:
                if ((action & ACT_FLAG_RIDING_SHELL) || absf(m->forwardVel) >= 26.0f) return INT_FAST_ATTACK_OR_SHELL;
        }
    }
    if (action & ACT_FLAG_AIR) {
        f32 height = obj_height_difference(m->marioObj, m->pos, &obj->oPosVec);
        if (m->vel[1] < 0.0f && height > 0.0f) return INT_HIT_FROM_ABOVE;
        if (m->vel[1] >= 0.0f && height < 0.0f) return INT_HIT_FROM_BELOW;
    }
    return INT_NONE;
}

void mario_stop_riding_object(struct MarioState *m) {
    if (m->riddenObj != NULL) {
        m->riddenObj->oInteractStatus = INT_STATUS_STOP_RIDING;
        stop_shell_music();
        m->riddenObj = NULL;
    }
}

void mario_grab_used_object(struct MarioState *m) {
    if (!m->heldObj) {
        m->heldObj = m->usedObj;
        m->heldObj->parentObj = m->marioObj;
        m->heldObj->oHeldState = HELD_HELD;
    }
}

void mario_release_held_object(struct MarioState *m, s32 state) {
    struct Object *obj = m->heldObj;
    if (!obj) return;
    if (obj_has_behavior(obj, bhvKoopaShellUnderwater)) stop_shell_music();

    if (state == HELD_THROWN) {
        obj_offset_forward(m->marioObj, &obj->oPosVec, m->marioBodyState->heldObjLastPosition,
                           m->faceAngle[1], 32.0f, 0.0f);
    } else {
        vec3_copy(&obj->oPosVec, m->marioBodyState->heldObjLastPosition);
        obj_set_height(m->marioObj, &obj->oPosVec, obj_height(m->marioObj, m->pos));
    }
    obj->oMoveAngleYaw = obj_yaw_in_frame(obj, m->marioObj, m->faceAngle[1]);
    obj->parentObj = m->marioObj;
    obj->oHeldState = state;
    m->heldObj = NULL;
}

void mario_stop_riding_and_holding(struct MarioState *m) {
    mario_release_held_object(m, HELD_DROPPED);
    mario_stop_riding_object(m);

    if (m->action == ACT_RIDING_HOOT) {
        m->usedObj->oInteractStatus = FALSE;
        m->usedObj->oHootMarioReleaseTime = gGlobalTimer;
    }
}

u32 does_mario_have_normal_cap_on_head(struct MarioState *m) {
    return (m->flags & (MARIO_CAPS | MARIO_CAP_ON_HEAD)) == (MARIO_NORMAL_CAP | MARIO_CAP_ON_HEAD);
}

#ifdef PREVENT_CAP_LOSS
UNUSED void mario_blow_off_cap(UNUSED struct MarioState *m, UNUSED f32 capSpeed) {
}

Bool32 mario_lose_cap_to_enemy(UNUSED u32 enemyType) {
    return FALSE;
}
#else
void mario_blow_off_cap(struct MarioState *m, f32 capSpeed) {
    struct Object *capObject;

    if (does_mario_have_normal_cap_on_head(m)) {
        save_file_set_cap_pos(m->pos[0], m->pos[1], m->pos[2]);

        m->flags &= ~(MARIO_NORMAL_CAP | MARIO_CAP_ON_HEAD);

        capObject = spawn_object(m->marioObj, MODEL_MARIOS_CAP, bhvNormalCap);

        obj_add_up(capObject, &capObject->oPosVec, (m->action & ACT_FLAG_SHORT_HITBOX) ? 120.0f : 180.0f);
        capObject->oForwardVel = capSpeed;
        capObject->oMoveAngleYaw = (s16)(m->faceAngle[1] + 0x400);

        if (m->forwardVel < 0.0f) {
            capObject->oMoveAngleYaw = (s16)(capObject->oMoveAngleYaw + 0x8000);
        }
    }
}

Bool32 mario_lose_cap_to_enemy(u32 enemyType) {
    if (does_mario_have_normal_cap_on_head(gMarioState)) {
        save_file_set_flags(enemyType == 1 ? SAVE_FLAG_CAP_ON_KLEPTO : SAVE_FLAG_CAP_ON_UKIKI);
        gMarioState->flags &= ~(MARIO_NORMAL_CAP | MARIO_CAP_ON_HEAD);
        return TRUE;
    }

    return FALSE;
}
#endif

void mario_retrieve_cap(void) {
    mario_release_held_object(gMarioState, HELD_DROPPED);
    save_file_clear_flags(SAVE_FLAG_CAP_ON_KLEPTO | SAVE_FLAG_CAP_ON_UKIKI);
    gMarioState->flags &= ~MARIO_CAP_ON_HEAD;
    gMarioState->flags |= MARIO_NORMAL_CAP | MARIO_CAP_IN_HAND;
}

u32 mario_check_object_grab(struct MarioState *m) {
    if (!(m->input & INPUT_INTERACT_OBJ_GRABBABLE)) return FALSE;
    struct Object *obj = m->interactObj;
    if (obj_has_behavior(obj, bhvBowser)) {
        s16 yaw = obj_yaw_in_frame(m->marioObj, obj, obj->oMoveAngleYaw);
        if (abs_angle_diff(yaw, m->faceAngle[1]) > 0x5555) return FALSE;
        m->faceAngle[1] = yaw;
        m->usedObj = obj;
        if (m->floor) obj_set_height(m->marioObj, m->pos, m->floorHeight);
        m->vel[1] = 0.0f;
        return set_mario_action(m, ACT_PICKING_UP_BOWSER, 0);
    }
    if (abs_angle_diff(mario_obj_angle_to_object(m, obj), m->faceAngle[1]) > 0x2AAA) return FALSE;
    m->usedObj = obj;
    if (!(m->action & ACT_FLAG_AIR)) {
        set_mario_action(m, (m->action & ACT_FLAG_DIVING) ? ACT_DIVE_PICKING_UP : ACT_PICKING_UP, 0);
    }
    return TRUE;
}

// Resolve the sideways impulse along the contact direction in each actor's tangent plane.
static f32 bully_contact_speed(struct Object *obj, const Vec3f delta, s16 yaw, f32 speed, Vec3f axis, Vec3f vel) {
    obj_world_to_local(obj, axis, delta);
    axis[1] = 0.0f;
    f32 length = sqrtf(sqr(axis[0]) + sqr(axis[2]));
    if (length > 0.001f) {
        vec3_scale(axis, 1.0f / length);
    } else {
        vec3_zero(axis);
    }
    vec3_set(vel, speed * sins(yaw), 0.0f, speed * coss(yaw));
    return vec3_dot(vel, axis);
}

u32 bully_knock_back_mario(struct MarioState *mario) {
    struct Object *bully = mario->interactObj;
    Vec3f delta, marioAxis, bullyAxis, marioVel, bullyVel;
    vec3_diff(delta, &bully->oPosVec, mario->pos);
    f32 marioSpeed = bully_contact_speed(mario->marioObj, delta, mario->faceAngle[1], mario->forwardVel, marioAxis, marioVel);
    f32 bullySpeed = bully_contact_speed(bully, delta, bully->oMoveAngleYaw, bully->oForwardVel, bullyAxis, bullyVel);
    f32 toMario = bullySpeed * (bully->oWallHitboxRadius * 3.0f / 53.0f) - marioSpeed;
    f32 toBully = marioSpeed * (53.0f / bully->oWallHitboxRadius) - bullySpeed;
    marioVel[0] += marioAxis[0] * toMario;
    marioVel[2] += marioAxis[2] * toMario;
    bullyVel[0] += bullyAxis[0] * toBully;
    bullyVel[2] += bullyAxis[2] * toBully;
    s16 newMarioYaw = atan2s(marioVel[2], marioVel[0]);
    s16 marioDYaw = newMarioYaw - mario->faceAngle[1];
    mario->faceAngle[1] = newMarioYaw;
    mario->forwardVel = sqrtf(sqr(marioVel[0]) + sqr(marioVel[2]));
    bully->oMoveAngleYaw = atan2s(bullyVel[2], bullyVel[0]);
    bully->oForwardVel = sqrtf(sqr(bullyVel[0]) + sqr(bullyVel[2]));

    u32 bonkAction;
    if (marioDYaw < -0x4000 || marioDYaw > 0x4000) {
        mario->faceAngle[1] += 0x8000;
        mario->forwardVel *= -1.0f;

        if (mario->action & ACT_FLAG_AIR) {
            bonkAction = ACT_BACKWARD_AIR_KB;
        } else {
            bonkAction = ACT_SOFT_BACKWARD_GROUND_KB;
        }
    } else {
        if (mario->action & ACT_FLAG_AIR) {
            bonkAction = ACT_FORWARD_AIR_KB;
        } else {
            bonkAction = ACT_SOFT_FORWARD_GROUND_KB;
        }
    }

    return bonkAction;
}

void bounce_off_object(struct MarioState *m, struct Object *obj, f32 velY) {
    struct Object *mario = m->marioObj;
    Vec3f center, delta;
    obj_sphere_center(obj, &obj->oPosVec, obj->hitboxOffset, center);
    obj_sphere_center(mario, m->pos, mario->hitboxOffset, delta);
    vec3_diff(delta, delta, center);
    f32 height = -vec3_dot(delta, mario->gravityDir);
    f32 lateralSq = MAX(0.0f, vec3_sumsq(delta) - sqr(height));
    f32 surface = sqrtf(MAX(0.0f, sqr(mario->hitboxRadius + obj->hitboxRadius) - lateralSq));
    f32 lift = MAX(0.0f, surface - height);
    obj_add_up(mario, m->pos, lift);
    m->vel[1] = velY;

    m->flags &= ~MARIO_JUMPING;

    play_sound(SOUND_ACTION_BOUNCE_OFF_OBJECT, m->marioObj->header.gfx.cameraToObject);
}

static u32 determine_knockback_action(struct MarioState *m) {
    s32 terrain = 0;
    s32 damage = m->interactObj->oDamageOrCoinValue;
    s32 strength = (m->health < 0x100 || damage >= 4) ? 2 : (damage >= 2);
    s16 yaw = mario_obj_angle_to_object(m, m->interactObj);
    s32 backward = abs_angle_diff(yaw, m->faceAngle[1]) <= 0x4000;
    m->faceAngle[1] = yaw;

    if (m->action & (ACT_FLAG_SWIMMING | ACT_FLAG_METAL_WATER)) {
        terrain = 2;
        if (obj_height_difference(m->marioObj, m->pos, &m->interactObj->oPosVec) >= 0.0f) {
            m->vel[1] = MAX(m->vel[1], 20.0f);
        } else {
            m->vel[1] = MIN(m->vel[1], 0.0f);
        }
    } else if (m->action & (ACT_FLAG_AIR | ACT_FLAG_ON_POLE | ACT_FLAG_HANGING)) {
        terrain = 1;
    }
    f32 minSpeed = terrain == 2 ? 28.0f : 16.0f;
    if (m->forwardVel < minSpeed) mario_set_forward_vel(m, minSpeed);
    if (backward) {
        m->forwardVel = -m->forwardVel;
        return sBackwardKnockbackActions[terrain][strength];
    }
    m->faceAngle[1] += 0x8000;
    return sForwardKnockbackActions[terrain][strength];
}

void push_mario_out_of_object(struct MarioState *m, struct Object *obj, f32 padding) {
    Vec3f pos;
    struct SurfaceContact floor;
    if (!obj_sphere_push(m->marioObj, m->pos, obj, padding, FALSE, pos)) return;
    vec3_add(pos, m->pos);
    resolve_actor_wall(m->marioObj, pos, 60.0f, 50.0f, 1.0f, NULL);
    if (is_outside_level_bounds(pos[0], pos[2])) return;
    vec3_copy(m->pos, pos);
    f32 height = find_actor_floor(m->marioObj, pos, 0.0f, &floor);
    set_mario_floor(m, &floor, height);
}

void mario_attack_object(struct MarioState *m, struct Object *obj, u32 attack) {
    obj->oInteractStatus = INT_STATUS_INTERACTED | INT_STATUS_WAS_ATTACKED | attack;
    if (attack & INT_MELEE) {
        if (m->action == ACT_PUNCHING) m->action = ACT_MOVE_PUNCHING;
        mario_set_forward_vel(m, (m->action & ACT_FLAG_AIR) ? -16.0f : -48.0f);
        set_camera_shake_from_hit(SHAKE_ATTACK);
        m->particleFlags |= PARTICLE_TRIANGLE;
    }
    if (attack & (INT_MELEE | INT_FAST_ATTACK_OR_SHELL)) {
        play_sound(SOUND_ACTION_HIT_2, m->marioObj->header.gfx.cameraToObject);
    } else if (attack == INT_HIT_FROM_BELOW) {
        m->vel[1] = 0.0f;
        set_camera_shake_from_hit(SHAKE_HIT_FROM_BELOW);
    }
}

u32 should_push_or_pull_door(struct MarioState *m, struct Object *obj) {
    Vec3f delta;
    vec3_diff(delta, &obj->oPosVec, m->pos);
    s16 dYaw = abs_angle_diff(obj->oMoveAngleYaw, obj_yaw_from_direction(obj, delta));

    return (dYaw <= 0x4000) ? WARP_FLAG_DOOR_PULLED : WARP_FLAG_DOOR_FLIP_MARIO;
}

static u32 interact_damage(struct MarioState *m, struct Object *obj) {
    u32 subtype = obj->oInteractionSubtype;
    if (subtype & INT_SUBTYPE_EATS_MARIO) {
        obj->oInteractStatus = INT_STATUS_INTERACTED;
        m->interactObj = obj;
        return set_mario_action(m, ACT_EATEN_BY_BUBBA, 0);
    }
    if (obj->marioDamageBlocked
        || ((subtype & INT_SUBTYPE_PARENT_HITBOX) && (obj->parentObj->oInteractStatus & INT_STATUS_WAS_ATTACKED))) return FALSE;
    if (sInvulnerable || (m->flags & MARIO_VANISH_CAP)) {
        sDelayInvincTimer = TRUE;
        return FALSE;
    }
    if (obj->oInteractType == INTERACT_SNUFIT_BULLET && (m->flags & MARIO_METAL_CAP)) {
        obj->oInteractStatus = INT_STATUS_INTERACTED | INT_STATUS_WAS_ATTACKED | INT_FAST_ATTACK_OR_SHELL;
        play_sound(SOUND_ACTION_SNUFFIT_BULLET_HIT_METAL, m->marioObj->header.gfx.cameraToObject);
        return FALSE;
    }

    obj->oInteractStatus = INT_STATUS_INTERACTED | INT_STATUS_ATTACKED_MARIO;
    m->interactObj = obj;
    s32 damage = obj->oDamageOrCoinValue;
    s32 hurt = damage > 0 && !(m->flags & MARIO_METAL_CAP) && mario_take_hit(m);
    queue_rumble_data(5, 80);
    set_camera_shake_from_hit(damage >= 4 ? SHAKE_LARGE_DAMAGE : damage >= 2 ? SHAKE_MED_DAMAGE : SHAKE_SMALL_DAMAGE);
    if (damage > 0) play_sound(SOUND_MARIO_ATTACKED, m->marioObj->header.gfx.cameraToObject);

    if (obj->oInteractType == INTERACT_SHOCK) {
        queue_rumble_data(70, 60);
        if (m->action & (ACT_FLAG_SWIMMING | ACT_FLAG_METAL_WATER)) return drop_and_set_mario_action(m, ACT_WATER_SHOCKED, 0);
        update_mario_sound_and_camera(m);
        return drop_and_set_mario_action(m, ACT_SHOCKED, !(m->action & (ACT_FLAG_AIR | ACT_FLAG_ON_POLE | ACT_FLAG_HANGING)));
    }
    if (subtype & INT_SUBTYPE_BIG_KNOCKBACK) m->forwardVel = 40.0f;
    update_mario_sound_and_camera(m);
    return drop_and_set_mario_action(m, determine_knockback_action(m), hurt);
}

void reset_mario_pitch(struct MarioState *m) {
    if (m->action == ACT_WATER_JUMP || m->action == ACT_SHOT_FROM_CANNON || m->action == ACT_FLYING) {
        set_camera_mode(m->area->camera, m->area->camera->defMode);
        m->faceAngle[0] = 0;
    }
}

static u32 interact_coin(struct MarioState *m, struct Object *obj) {
    if (!obj_has_behavior(obj, bhvRedCoin)) {
        play_sound(SOUND_MENU_COLLECT_COIN, gGlobalSoundSource);
    }
    m->numCoins += obj->oDamageOrCoinValue;
    m->healCounter += 4 * obj->oDamageOrCoinValue;
#ifdef BREATH_METER
    m->breathCounter += (4 * obj->oDamageOrCoinValue);
#endif
    obj->oInteractStatus = INT_STATUS_INTERACTED;

#ifdef X_COIN_STAR
    if (COURSE_IS_MAIN_COURSE(gCurrCourseNum) && m->numCoins - obj->oDamageOrCoinValue < X_COIN_STAR
        && m->numCoins >= X_COIN_STAR && !g100CoinStarSpawned) {
        bhv_spawn_star_no_level_exit(STAR_BP_ACT_100_COINS);
        g100CoinStarSpawned = TRUE;
    }
#endif
    if (obj->oDamageOrCoinValue >= 2) {
        queue_rumble_data(5, 80);
    }

    return FALSE;
}

static u32 interact_water_ring(struct MarioState *m, struct Object *obj) {
#ifdef BREATH_METER
    m->breathCounter += 4 * obj->oDamageOrCoinValue;
#else
    m->healCounter += 4 * obj->oDamageOrCoinValue;
#endif
    obj->oInteractStatus = INT_STATUS_INTERACTED;
    return FALSE;
}

static u32 interact_star_or_key(struct MarioState *m, struct Object *obj) {
    u32 starIndex;
    u32 starGrabAction = ACT_STAR_DANCE_EXIT;
#ifdef NON_STOP_STARS
 #ifdef KEYS_EXIT_LEVEL
    u32 noExit = !obj_has_model(obj, MODEL_BOWSER_KEY);
 #else
    u32 noExit = TRUE;
 #endif
#else // !NON_STOP_STARS
    u32 noExit = (obj->oInteractionSubtype & INT_SUBTYPE_NO_EXIT) != 0;
#endif // !NON_STOP_STARS
    u32 grandStar = (obj->oInteractionSubtype & INT_SUBTYPE_GRAND_STAR) != 0;

    if (m->health >= 0x100) {
        mario_stop_riding_and_holding(m);
        queue_rumble_data(5, 80);

#ifdef POWER_STARS_HEAL
        m->hurtCounter = 0;
        m->healCounter = MARIO_FULL_HEAL_TICKS;
 #ifdef BREATH_METER
        m->breathCounter = 31;
 #endif
        if (!noExit) {
#else // !POWER_STARS_HEAL
        if (!noExit) {
            m->hurtCounter = 0;
            m->healCounter = 0;
 #ifdef BREATH_METER
            m->breathCounter = 0;
 #endif
#endif // !POWER_STARS_HEAL
            if (m->capTimer > 1) {
                m->capTimer = 1;
            }
        }

        if (noExit) {
            starGrabAction = ACT_STAR_DANCE_NO_EXIT;
        }

        if (m->action & ACT_FLAG_SWIMMING) {
            starGrabAction = ACT_STAR_DANCE_WATER;
        }

        if (m->action & ACT_FLAG_METAL_WATER) {
            starGrabAction = ACT_STAR_DANCE_WATER;
        }

        if (m->action & ACT_FLAG_AIR) {
            starGrabAction = ACT_FALL_AFTER_STAR_GRAB;
        }

        spawn_object(obj, MODEL_NONE, bhvStarKeyCollectionPuffSpawner);

        obj->oInteractStatus = INT_STATUS_INTERACTED;
        m->interactObj       = obj;
        m->usedObj           = obj;

        gStarModelLastCollected = obj_get_model_id(obj);

#ifdef GLOBAL_STAR_IDS
        starIndex = (obj->oBehParams >> 24) & 0xFF;
#else
        starIndex = (obj->oBehParams >> 24) & 0x1F;
#endif
        save_file_collect_star_or_key(m->numCoins, starIndex);

        m->numStars =
            save_file_get_total_star_count(gCurrSaveFileNum - 1, COURSE_MIN - 1, COURSE_MAX - 1);

        if (!noExit) {
            drop_queued_background_music();
            fadeout_level_music(126);
        }

        play_sound(SOUND_MENU_STAR_SOUND, m->marioObj->header.gfx.cameraToObject);
        update_mario_sound_and_camera(m);

        if (grandStar) {
            return set_mario_action(m, ACT_JUMBO_STAR_CUTSCENE, 0);
        }

        return set_mario_action(m, starGrabAction, noExit + 2 * grandStar);
    }

    return FALSE;
}

static u32 interact_cannon_or_entrance(struct MarioState *m, struct Object *obj) {
    u32 action = ACT_IN_CANNON;
    if (obj->oInteractType == INTERACT_BBH_ENTRANCE) {
        if (m->action == ACT_BBH_ENTER_SPIN || m->action == ACT_BBH_ENTER_JUMP) return FALSE;
        action = (m->action & ACT_FLAG_AIR) ? ACT_BBH_ENTER_SPIN : ACT_BBH_ENTER_JUMP;
    } else if (m->action == ACT_IN_CANNON) {
        return FALSE;
    }
    mario_stop_riding_and_holding(m);
    obj->oInteractStatus = INT_STATUS_INTERACTED;
    m->interactObj = m->usedObj = obj;
    return set_mario_action(m, action, 0);
}

static u32 interact_warp(struct MarioState *m, struct Object *obj) {
    u32 action;

    if (obj->oInteractionSubtype & INT_SUBTYPE_FADING_WARP) {
        action = m->action;

        if (action == ACT_TELEPORT_FADE_IN) {
            sJustTeleported = TRUE;

        } else if (!sJustTeleported) {
            if (action == ACT_IDLE || action == ACT_PANTING || action == ACT_STANDING_AGAINST_WALL || action == ACT_CROUCHING) {
                m->interactObj = obj;
                m->usedObj     = obj;

                sJustTeleported = TRUE;
                return set_mario_action(m, ACT_TELEPORT_FADE_OUT, 0);
            }
        }
    } else {
        if (m->action != ACT_EMERGE_FROM_PIPE) {
            obj->oInteractStatus = INT_STATUS_INTERACTED;
            m->interactObj       = obj;
            m->usedObj           = obj;

            play_sound(SOUND_MENU_ENTER_HOLE, m->marioObj->header.gfx.cameraToObject);
            queue_rumble_data(12, 80);

            mario_stop_riding_object(m);
            return set_mario_action(m, ACT_DISAPPEARED, (WARP_OP_WARP_OBJECT << 16) + 2);
        }
    }

    return FALSE;
}

u32 get_door_save_file_flag(struct Object *door) {
    switch (GET_BPARAM1(door->oBehParams)) {
        case 1:  return door->oPosY > 500.0f ? SAVE_FLAG_UNLOCKED_PSS_DOOR : SAVE_FLAG_UNLOCKED_WF_DOOR;
        case 3:  return door->oPosX < 0.0f ? SAVE_FLAG_UNLOCKED_CCM_DOOR : SAVE_FLAG_UNLOCKED_JRB_DOOR;
        case 8:  return SAVE_FLAG_UNLOCKED_BITDW_DOOR;
        case 30: return SAVE_FLAG_UNLOCKED_BITFS_DOOR;
        case 50: return SAVE_FLAG_UNLOCKED_50_STAR_DOOR;
    }
    return 0;
}

static u32 interact_door(struct MarioState *m, struct Object *obj) {
    s32 warp = obj->oInteractType == INTERACT_WARP_DOOR;
    s32 requirement = GET_BPARAM1(obj->oBehParams);
    u32 action = ACT_UNINITIALIZED;
    if (m->action != ACT_WALKING && m->action != ACT_DECELERATING) {
        if (warp || m->action != ACT_IDLE || !sDisplayingDoorText || requirement != 70) return FALSE;
        action = ACT_ENTERING_STAR_DOOR;
    } else if (warp) {
#ifndef UNLOCK_ALL
        u32 flags = save_file_get_flags();
        if ((requirement == 1 && !(flags & SAVE_FLAG_UNLOCKED_UPSTAIRS_DOOR))
            || (requirement == 2 && !(flags & SAVE_FLAG_UNLOCKED_BASEMENT_DOOR))) {
            u32 key = requirement == 1 ? SAVE_FLAG_HAVE_KEY_2 : SAVE_FLAG_HAVE_KEY_1;
            if (!(flags & key)) {
                if (sDisplayingDoorText) return FALSE;
                sDisplayingDoorText = TRUE;
                return set_mario_action(m, ACT_READING_AUTOMATIC_DIALOG,
                                        flags & (SAVE_FLAG_HAVE_KEY_1 | SAVE_FLAG_HAVE_KEY_2) ? DIALOG_023 : DIALOG_022);
            }
            action = ACT_UNLOCKING_KEY_DOOR;
        }
#endif
    } else {
        if (obj->oInteractionSubtype & INT_SUBTYPE_STAR_DOOR) action = ACT_ENTERING_STAR_DOOR;
#ifndef UNLOCK_ALL
        if (m->numStars < requirement) {
            if (sDisplayingDoorText) return FALSE;
            s32 dialog = DIALOG_022;
            switch (requirement) {
                case 1:  dialog = DIALOG_024; break;
                case 3:  dialog = DIALOG_025; break;
                case 8:  dialog = DIALOG_026; break;
                case 30: dialog = DIALOG_027; break;
                case 50: dialog = DIALOG_028; break;
                case 70: dialog = DIALOG_029; break;
            }
            sDisplayingDoorText = TRUE;
            return set_mario_action(m, ACT_READING_AUTOMATIC_DIALOG, (dialog << 16) | (requirement - m->numStars));
        }
        if (get_door_save_file_flag(obj) & ~save_file_get_flags()) action = ACT_UNLOCKING_STAR_DOOR;
#endif
    }

    u32 arg = should_push_or_pull_door(m, obj);
    if (!action) action = (arg & WARP_FLAG_DOOR_PULLED) ? ACT_PULLING_DOOR : ACT_PUSHING_DOOR;
    m->interactObj = m->usedObj = obj;
    return set_mario_action(m, action, warp ? arg | WARP_FLAG_DOOR_IS_WARP : arg);
}

static u32 interact_igloo_barrier(struct MarioState *m, struct Object *obj) {
    Mat4 doorway;
    Vec3f local;
    obj_build_transform(obj, doorway);
    vec3_diff(local, m->pos, doorway[3]);
    linear_mtxf_transpose_mul_vec3(doorway, local, local);
    if (local[1] >= 103.0f) return FALSE; // On the roof.
    if (m->action == ACT_CRAWLING || m->action == ACT_START_CRAWLING || m->action == ACT_STOP_CRAWLING
        || m->action == ACT_CROUCHING || m->action == ACT_START_CROUCHING) {
        // The doorway is 144 units wide. The warp is just inside the back of the tunnel.
        if (absf(local[0]) <= 72.0f && local[2] >= -100.0f) return FALSE;
    }
    push_mario_out_of_object(m, obj, 5.0f);
    return FALSE;
}

static u32 interact_vortex(struct MarioState *m, struct Object *obj) {
    s32 tornado = obj->oInteractType == INTERACT_TORNADO;
    u32 action = tornado ? ACT_TORNADO_TWIRLING : ACT_CAUGHT_IN_WHIRLPOOL;
    if (m->action == action || (tornado && m->action == ACT_SQUISHED)) return FALSE;

    mario_stop_riding_and_holding(m);
    obj->oInteractStatus = INT_STATUS_INTERACTED;
    m->interactObj = m->usedObj = obj;
    f32 height = obj_height_difference(obj, m->pos, &obj->oPosVec);
    if (tornado) {
        mario_set_forward_vel(m, 0.0f);
        update_mario_sound_and_camera(m);
        m->marioObj->oMarioTornadoYawVel = 0x400;
        m->marioObj->oMarioTornadoPosY = height;
    } else {
        m->forwardVel = 0.0f;
        m->marioObj->oMarioWhirlpoolPosY = height;
    }
    play_sound(SOUND_MARIO_WAAAOOOW, m->marioObj->header.gfx.cameraToObject);
    queue_rumble_data(30, 60);
    return set_mario_action(m, action, tornado && m->action == ACT_TWIRLING);
}

static u32 interact_strong_wind(struct MarioState *m, struct Object *obj) {
    if (m->action != ACT_GETTING_BLOWN) {
        mario_stop_riding_and_holding(m);
        obj->oInteractStatus = INT_STATUS_INTERACTED;
        m->interactObj = obj;
        m->usedObj     = obj;

        m->faceAngle[1] = obj_yaw_in_frame(m->marioObj, obj, obj->oMoveAngleYaw) + 0x8000;
        m->windGravity = 0.4f;
        m->forwardVel = -24.0f;
        m->vel[1] = 12.0f;

        play_sound(SOUND_MARIO_WAAAOOOW, m->marioObj->header.gfx.cameraToObject);
        update_mario_sound_and_camera(m);
        return set_mario_action(m, ACT_GETTING_BLOWN, 0);
    }

    return FALSE;
}

static u32 interact_flame(struct MarioState *m, struct Object *obj) {
    u32 burningAction = ACT_BURNING_JUMP;

    if (!sInvulnerable && !(m->flags & MARIO_METAL_CAP) && !(m->flags & MARIO_VANISH_CAP)
        && !obj->marioDamageBlocked) {
        queue_rumble_data(5, 80);
        obj->oInteractStatus = INT_STATUS_INTERACTED;
        m->interactObj       = obj;

        if ((m->action & (ACT_FLAG_SWIMMING | ACT_FLAG_METAL_WATER))
            || m->waterLevel - m->pos[1] > 50.0f) {
            play_sound(SOUND_GENERAL_FLAME_OUT, m->marioObj->header.gfx.cameraToObject);
        } else {
            mario_take_hit(m);
            m->marioObj->oMarioBurnTimer = 0;
            update_mario_sound_and_camera(m);
            play_sound(SOUND_MARIO_ON_FIRE, m->marioObj->header.gfx.cameraToObject);

            if ((m->action & ACT_FLAG_AIR) && m->vel[1] <= 0.0f) {
                burningAction = ACT_BURNING_FALL;
            }

            return drop_and_set_mario_action(m, burningAction, 1);
        }
    }

    return FALSE;
}

static u32 interact_bully(struct MarioState *m, struct Object *obj) {
    u32 interaction;
    if (m->flags & MARIO_METAL_CAP) {
        interaction = INT_FAST_ATTACK_OR_SHELL;
    } else {
        interaction = determine_interaction(m, obj);
    }

    m->interactObj = obj;

    if (interaction & INT_ATTACK_NOT_FROM_BELOW) {
        queue_rumble_data(5, 80);
        push_mario_out_of_object(m, obj, 5.0f);

        m->forwardVel = -16.0f;
        obj->oMoveAngleYaw = obj_yaw_in_frame(obj, m->marioObj, m->faceAngle[1]);
        obj->oForwardVel = 3392.0f / obj->oWallHitboxRadius;

        mario_attack_object(m, obj, interaction);
        return TRUE;
    } else if (!sInvulnerable && !(m->flags & MARIO_VANISH_CAP)
             && !obj->marioDamageBlocked) {
        obj->oInteractStatus = INT_STATUS_INTERACTED;
        m->invincTimer = 2;

        update_mario_sound_and_camera(m);
        play_sound(SOUND_MARIO_EEUH, m->marioObj->header.gfx.cameraToObject);
        play_sound(SOUND_OBJ_BULLY_METAL, m->marioObj->header.gfx.cameraToObject);

        push_mario_out_of_object(m, obj, 5.0f);
        drop_and_set_mario_action(m, bully_knock_back_mario(m), 0);
        queue_rumble_data(5, 80);
        return TRUE;
    }

    return FALSE;
}

static u32 interact_enemy(struct MarioState *m, struct Object *obj) {
    u32 mask = obj->oAttackMask;
    u32 attack = (m->flags & MARIO_METAL_CAP) && (mask & INT_FAST_ATTACK_OR_SHELL)
               ? INT_FAST_ATTACK_OR_SHELL : determine_interaction(m, obj) & mask;
    if (!attack) {
        if (obj->oInteractionSubtype & INT_SUBTYPE_PUSH_ONLY) {
            push_mario_out_of_object(m, obj, 0.0f);
            return FALSE;
        }
        return interact_damage(m, obj);
    }

    queue_rumble_data(5, 80);
    mario_attack_object(m, obj, attack);
    if (!obj->marioDamageBlocked) sDelayInvincTimer = TRUE;
    if (attack == INT_HIT_FROM_ABOVE) {
        if (obj->oInteractionSubtype & INT_SUBTYPE_TWIRL_BOUNCE) {
            bounce_off_object(m, obj, 80.0f);
            reset_mario_pitch(m);
            play_sound(SOUND_MARIO_TWIRL_BOUNCE, m->marioObj->header.gfx.cameraToObject);
            return drop_and_set_mario_action(m, ACT_TWIRLING, 0);
        }
        bounce_off_object(m, obj, 30.0f);
    }
    return TRUE;
}

static u32 interact_breakable(struct MarioState *m, struct Object *obj) {
    u32 interaction = determine_interaction(m, obj);
    u32 accepted = obj->oAttackMask;
    u32 attack = interaction;
    if (interaction == INT_GROUND_POUND_OR_TWIRL && (m->action == ACT_TWIRLING || m->action == ACT_TWIRL_LAND)) {
        attack = BREAK_FROM_TWIRL;
    } else if ((accepted & BREAK_FROM_DIVE) && (m->action == ACT_DIVE || m->action == ACT_DIVE_SLIDE)) {
        attack = BREAK_FROM_DIVE;
        interaction = INT_FAST_ATTACK_OR_SHELL;
    }

    if (attack & accepted) {
        mario_attack_object(m, obj, interaction);
        m->interactObj = obj;

        return TRUE;
    }

    return FALSE;
}

static u32 interact_koopa_shell(struct MarioState *m, struct Object *obj) {
    if (!(m->action & ACT_FLAG_RIDING_SHELL)) {
        u32 interaction = determine_interaction(m, obj);

        if (interaction == INT_HIT_FROM_ABOVE || m->action == ACT_WALKING
            || m->action == ACT_HOLD_WALKING) {
            m->interactObj = obj;
            m->usedObj = obj;
            m->riddenObj = obj;

            mario_attack_object(m, obj, interaction);
            update_mario_sound_and_camera(m);
            play_shell_music();
            mario_release_held_object(m, HELD_DROPPED);

            //! Puts Mario in ground action even when in air, making it easy to
            // escape air actions into crouch slide (shell cancel)
            return set_mario_action(m, ACT_RIDING_SHELL_GROUND, 0);
        }

        push_mario_out_of_object(m, obj, 2.0f);
    }

    return FALSE;
}

static u32 interact_pole(struct MarioState *m, struct Object *obj) {
    u32 id = m->action & ACT_ID_MASK;
    if (id < ACT_GROUP_AIRBORNE || id >= (ACT_HOLD_JUMP & ACT_ID_MASK)
        || ((m->prevAction & ACT_FLAG_ON_POLE) && m->usedObj == obj)) return FALSE;
    f32 speed = m->forwardVel;
    mario_stop_riding_and_holding(m);
    m->interactObj = m->usedObj = obj;
    m->vel[1] = m->forwardVel = 0.0f;
    f32 height = obj_local_height(obj, m->pos);
    m->marioObj->oMarioPolePos = MAX(height, obj_trigger_bottom(obj));
    if (speed <= 10.0f) return set_mario_action(m, ACT_GRAB_POLE_SLOW, 0);
#if defined(VERSION_SH) || defined(SHINDOU_POLES)
    m->angleVel[1] = (s32)(speed * 0x100 + 0x1000);
#else
    m->angleVel[1] = 0x1000;
#endif
    reset_mario_pitch(m);
    queue_rumble_data(5, 80);
    return set_mario_action(m, ACT_GRAB_POLE_FAST, 0);
}

static u32 interact_hoot(struct MarioState *m, struct Object *obj) {
    s32 actionId = m->action & ACT_ID_MASK;

    //! Can pause to advance the global timer without falling too far, allowing
    // you to regrab after letting go.
    if (
        actionId >= (ACT_JUMP & ACT_ID_MASK)
        && actionId <  (ACT_SHOT_FROM_CANNON & ACT_ID_MASK)
        && gGlobalTimer - obj->oHootMarioReleaseTime > 30
    ) {
        mario_stop_riding_and_holding(m);

        obj->oInteractStatus = TRUE; //! Note: Not a flag, treated as a TRUE/FALSE statement
        m->interactObj = obj;
        m->usedObj     = obj;

        queue_rumble_data(5, 80);
        update_mario_sound_and_camera(m);
        return set_mario_action(m, ACT_RIDING_HOOT, 0);
    }

    return FALSE;
}

static u32 interact_cap(struct MarioState *m, struct Object *obj) {
    u32 capFlag = get_mario_cap_flag(obj);
    u16 capMusic = 0;
    u16 capTime = 0;

    if (m->action != ACT_GETTING_BLOWN && capFlag != 0) {
        m->interactObj = obj;
        obj->oInteractStatus = INT_STATUS_INTERACTED;

        m->flags &= ~MARIO_CAP_ON_HEAD & ~MARIO_CAP_IN_HAND;
        m->flags |= capFlag;

        switch (capFlag) {
            case MARIO_VANISH_CAP: capTime =  600; capMusic = SEQUENCE_ARGS(4, SEQ_EVENT_POWERUP  ); break;
            case MARIO_METAL_CAP:  capTime =  600; capMusic = SEQUENCE_ARGS(4, SEQ_EVENT_METAL_CAP); break;
            case MARIO_WING_CAP:   capTime = 1800; capMusic = SEQUENCE_ARGS(4, SEQ_EVENT_POWERUP  ); break;
        }

        if (capTime > m->capTimer) {
            m->capTimer = capTime;
        }

        if ((m->action & ACT_FLAG_IDLE) || m->action == ACT_WALKING) {
            m->flags |= MARIO_CAP_IN_HAND;
            set_mario_action(m, ACT_PUTTING_ON_CAP, 0);
        } else {
            m->flags |= MARIO_CAP_ON_HEAD;
        }

        play_sound(SOUND_MENU_STAR_SOUND, m->marioObj->header.gfx.cameraToObject);
        play_sound(SOUND_MARIO_HERE_WE_GO, m->marioObj->header.gfx.cameraToObject);

        if (capMusic != 0) {
            play_cap_music(capMusic);
        }

        return TRUE;
    }

    return FALSE;
}

static u32 interact_grabbable(struct MarioState *m, struct Object *obj) {
    u32 subtype = obj->oInteractionSubtype;
    if (subtype & INT_SUBTYPE_KICKABLE) {
        u32 attack = determine_interaction(m, obj) & (INT_KICK | INT_TRIP);
        if (attack) {
            mario_attack_object(m, obj, attack);
            return TRUE;
        }
    }
    if ((subtype & INT_SUBTYPE_GRABS_MARIO)
        && (!sInvulnerable || !(m->action & (ACT_FLAG_AIR | ACT_FLAG_INVULNERABLE | ACT_FLAG_ATTACKING)))
        && object_facing_mario(m, obj, DEGREES(60))) {
        mario_stop_riding_and_holding(m);
        obj->oInteractStatus = INT_STATUS_INTERACTED | INT_STATUS_GRABBED_MARIO;
        m->faceAngle[1] = obj_yaw_in_frame(m->marioObj, obj, obj->oMoveAngleYaw);
        m->interactObj = m->usedObj = obj;
        update_mario_sound_and_camera(m);
        play_sound(SOUND_MARIO_OOOF, m->marioObj->header.gfx.cameraToObject);
        queue_rumble_data(5, 80);
        return set_mario_action(m, ACT_GRABBED, 0);
    }
    if ((obj->oFlags & OBJ_FLAG_HOLDABLE) && !(subtype & INT_SUBTYPE_NOT_GRABBABLE)
        && (((m->action == ACT_DIVE || m->action == ACT_DIVE_SLIDE) && !(subtype & INT_SUBTYPE_GRABS_MARIO))
            || ((m->action == ACT_PUNCHING || m->action == ACT_MOVE_PUNCHING) && m->actionArg < 2))) {
        m->interactObj = obj;
        m->input |= INPUT_INTERACT_OBJ_GRABBABLE;
        return TRUE;
    }
    if (!obj_has_behavior(obj, bhvBowser)) push_mario_out_of_object(m, obj, -5.0f);
    return FALSE;
}

static u32 dialog_action(struct MarioState *m, struct Object *obj, s32 sign) {
    s32 pressed = m->input & (INPUT_A_PRESSED | INPUT_B_PRESSED);
#if !defined(EASIER_DIALOG_TRIGGER) || !defined(DIALOG_INDICATOR)
    if (!pressed) return 0;
#endif
    u32 action = m->action;
#ifdef EASIER_DIALOG_TRIGGER
    if (action == ACT_FIRST_PERSON || (action & (ACT_FLAG_AIR | ACT_FLAG_SHORT_HITBOX | ACT_FLAG_RIDING_SHELL
        | ACT_FLAG_BUTT_OR_STOMACH_SLIDE | ACT_FLAG_DIVING | ACT_FLAG_ON_POLE | ACT_FLAG_HANGING | ACT_FLAG_INTANGIBLE))) return 0;
    if (!(action & (ACT_FLAG_IDLE | ACT_FLAG_STATIONARY | ACT_FLAG_ALLOW_FIRST_PERSON))
        && action != ACT_WALKING && action != ACT_DECELERATING && action != ACT_BRAKING && action != ACT_BRAKING_STOP) return 0;
    if (abs_angle_diff(mario_obj_angle_to_object(m, obj), m->faceAngle[1]) > DEGREES(90)) return 0;
#else
    if (!(action & ACT_FLAG_IDLE)) {
        if (action != ACT_WALKING) return 0;
        s32 anim = m->marioObj->header.gfx.animInfo.animID;
        if (sign && anim != MARIO_ANIM_SIDESTEP_RIGHT && anim != MARIO_ANIM_SIDESTEP_LEFT && anim != MARIO_ANIM_PUSHING) return 0;
    }
    if (!sign && abs_angle_diff(mario_obj_angle_to_object(m, obj), m->faceAngle[1]) > DEGREES(90)) return 0;
#endif
    s16 yaw = 0;
    if (sign) {
        yaw = obj_yaw_in_frame(m->marioObj, obj, obj->oMoveAngleYaw + 0x8000) - m->faceAngle[1];
        if (yaw < -DEGREES(90) || yaw > DEGREES(90) || !object_facing_mario(m, obj, DEGREES(90))) return 0;
    }
#if defined(EASIER_DIALOG_TRIGGER) && defined(DIALOG_INDICATOR)
    if (!pressed) {
        s32 y = 160, z = sign ? 8 : 0;
        if (sign && obj_has_behavior(obj, bhvSignOnWall)) {
            y = 180;
            z = 32;
        } else if (!sign && obj_has_behavior(obj, bhvYoshi)) {
            y = 256;
            z = 64;
        }
        spawn_object_relative(ORANGE_NUMBER_A, 0, y, z, obj, MODEL_NUMBER, bhvOrangeNumber);
        return 0;
    }
#endif
    if (!sign) {
        obj->oInteractStatus = INT_STATUS_INTERACTED;
        return ACT_WAITING_FOR_DIALOG;
    }
    Vec3f target;
    obj_offset_forward(obj, target, &obj->oPosVec, obj->oMoveAngleYaw, 105.0f, 0.0f);
    vec3_sub(target, m->pos);
    obj_world_to_local(m->marioObj, target, target);
    m->marioObj->oMarioReadingSignDYaw = yaw;
    m->marioObj->oMarioReadingSignDPosX = target[0];
    m->marioObj->oMarioReadingSignDPosZ = target[2];
    return ACT_READING_SIGN;
}

static u32 interact_spring(struct MarioState *m, struct Object *obj) {
    if ((m->action & ACT_GROUP_MASK) != ACT_GROUP_AIRBORNE || m->vel[1] >= 0.f) return FALSE;
    u32 jump = m->heldObj ? ACT_HOLD_JUMP : ACT_JUMP;
    if (m->action & ACT_FLAG_RIDING_SHELL) jump = ACT_RIDING_SHELL_JUMP;
    set_mario_action(m, jump, 0);
    m->vel[1] = (m->input & INPUT_A_DOWN) ? 46.f : 38.f;
    m->flags &= ~MARIO_JUMPING;
    play_sound_if_no_flag(m, SOUND_ACTION_BOUNCE_OFF_OBJECT, MARIO_ACTION_SOUND_PLAYED);
    obj->oInteractStatus = INT_STATUS_WAS_ATTACKED;
    return TRUE;
}

static u32 interact_text(struct MarioState *m, struct Object *obj) {
    u32 subtype = obj->oInteractionSubtype;
    if (!(subtype & (INT_SUBTYPE_SIGN | INT_SUBTYPE_NPC))) {
        push_mario_out_of_object(m, obj, 2.0f);
        return FALSE;
    }
    u32 action = dialog_action(m, obj, subtype & INT_SUBTYPE_SIGN);
    if (!(subtype & (INT_SUBTYPE_SIGN | INT_SUBTYPE_NPC_NO_PUSH))) push_mario_out_of_object(m, obj, -10.0f);
    if (!action) return FALSE;
    m->interactObj = m->usedObj = obj;
    return set_mario_action(m, action, 0);
}

static u32 (*const sInteractionHandlers[])(struct MarioState *, struct Object *) = {
    [INTERACT_COIN]          = interact_coin,
    [INTERACT_WATER_RING]    = interact_water_ring,
    [INTERACT_STAR_OR_KEY]   = interact_star_or_key,
    [INTERACT_BBH_ENTRANCE]  = interact_cannon_or_entrance,
    [INTERACT_WARP]          = interact_warp,
    [INTERACT_WARP_DOOR]     = interact_door,
    [INTERACT_DOOR]          = interact_door,
    [INTERACT_CANNON_BASE]   = interact_cannon_or_entrance,
    [INTERACT_IGLOO_BARRIER] = interact_igloo_barrier,
    [INTERACT_TORNADO]       = interact_vortex,
    [INTERACT_WHIRLPOOL]     = interact_vortex,
    [INTERACT_STRONG_WIND]   = interact_strong_wind,
    [INTERACT_FLAME]         = interact_flame,
    [INTERACT_SNUFIT_BULLET] = interact_damage,
    [INTERACT_BULLY]         = interact_bully,
    [INTERACT_SHOCK]         = interact_damage,
    [INTERACT_ENEMY]         = interact_enemy,
    [INTERACT_DAMAGE]        = interact_damage,
    [INTERACT_POLE]          = interact_pole,
    [INTERACT_HOOT]          = interact_hoot,
    [INTERACT_BREAKABLE]     = interact_breakable,
    [INTERACT_KOOPA_SHELL]   = interact_koopa_shell,
    [INTERACT_CAP]           = interact_cap,
    [INTERACT_GRABBABLE]     = interact_grabbable,
    [INTERACT_SPRING]        = interact_spring,
    [INTERACT_TEXT]          = interact_text,
};

void mario_process_interactions(struct MarioState *m) {
    struct Object *mario = m->marioObj;
    sDelayInvincTimer = FALSE;
    sInvulnerable = (m->action & ACT_FLAG_INVULNERABLE) || m->invincTimer != 0;
    if (!(m->action & ACT_FLAG_INTANGIBLE)) {
        for (s32 i = 0; i < mario->numCollidedObjs; i++) {
            struct Object *obj = mario->collidedObjs[i];
            if (obj->oInteractType && !(obj->oInteractStatus & INT_STATUS_INTERACTED)
                && sInteractionHandlers[obj->oInteractType](m, obj)) break;
        }
    }
    if (m->invincTimer > 0 && !sDelayInvincTimer) m->invincTimer--;

    if (m->flags & (MARIO_PUNCHING | MARIO_KICKING | MARIO_TRIPPING)) {
        Vec3f pos;
        obj_offset_forward(mario, pos, m->pos, m->faceAngle[1], 50.0f, 0.0f);
        if ((m->action != ACT_MOVE_PUNCHING || m->forwardVel >= 0.0f)
            && resolve_actor_wall(mario, pos, 80.0f, 5.0f, WALL_KICK_MAX_UP, NULL)) {
            if (m->action == ACT_PUNCHING) m->action = ACT_MOVE_PUNCHING;
            mario_set_forward_vel(m, -48.0f);
            play_sound(SOUND_ACTION_HIT_2, mario->header.gfx.cameraToObject);
            m->particleFlags |= PARTICLE_TRIANGLE;
        }
        m->flags &= ~(MARIO_PUNCHING | MARIO_KICKING | MARIO_TRIPPING);
    }
    if (sDisplayingDoorText && !obj_find_collision(mario, INTERACT_WARP_DOOR) && !obj_find_collision(mario, INTERACT_DOOR)) {
        sDisplayingDoorText = FALSE;
    }
    if (sJustTeleported && !obj_find_collision(mario, INTERACT_WARP)) sJustTeleported = FALSE;
}

void check_death_barrier(struct MarioState *m) {
    if (obj_height(m->marioObj, m->pos) < m->floorHeight + 2048.0f) {
        if (level_trigger_warp(m, WARP_OP_WARP_FLOOR) == 20 && !(m->flags & MARIO_FALL_SOUND_PLAYED)) {
            play_sound(SOUND_MARIO_WAAAOOOW, m->marioObj->header.gfx.cameraToObject);
        }
    }
}

void check_lava_boost(struct MarioState *m) {
    if (!(m->action & ACT_FLAG_RIDING_SHELL) && obj_height(m->marioObj, m->pos) < m->floorHeight + 10.0f) {
        if (!(m->flags & MARIO_METAL_CAP)) {
            mario_take_hit(m);
        }

        update_mario_sound_and_camera(m);
        drop_and_set_mario_action(m, ACT_LAVA_BOOST, 0);
    }
}

void pss_begin_slide(UNUSED struct MarioState *m) {
    if (!(gHudDisplay.flags & HUD_DISPLAY_FLAG_TIMER)) {
        level_control_timer(TIMER_CONTROL_SHOW);
        level_control_timer(TIMER_CONTROL_START);
        sPssSlideStarted = TRUE;
    }
}

void pss_end_slide(struct MarioState *m) {
    //! This flag isn't set on death or level entry, allowing double star spawn
    if (sPssSlideStarted) {
        u16 slideTime = level_control_timer(TIMER_CONTROL_STOP);
        if (slideTime < 630) {
            m->marioObj->oBehParams = (1 << 24);
            spawn_default_star(-6358.0f, -4300.0f, 4700.0f);
        }
        sPssSlideStarted = FALSE;
    }
}

void mario_handle_special_floors(struct MarioState *m) {
    if ((m->action & ACT_GROUP_MASK) == ACT_GROUP_CUTSCENE) {
        return;
    }

    if (m->floor != NULL) {
        s32 floorType = m->floorType;

        switch (floorType) {
            case SURFACE_DEATH_PLANE:
            case SURFACE_VERTICAL_WIND:
                check_death_barrier(m);
                break;

            case SURFACE_LOOK_UP_WARP:
#ifndef UNLOCK_ALL
                if (m->numStars < 10) break;
#endif
                if (m->action == ACT_FIRST_PERSON && m->statusForCamera->headRotation[0] <= -0x1800) {
                    level_trigger_warp(m, WARP_OP_LOOK_UP);
                }
                break;

            case SURFACE_WARP:
                level_trigger_warp(m, WARP_OP_WARP_FLOOR);
                break;

            case SURFACE_TIMER_START:
                pss_begin_slide(m);
                break;

            case SURFACE_TIMER_END:
                pss_end_slide(m);
                break;
        }

        if (!(m->action & (ACT_FLAG_AIR | ACT_FLAG_SWIMMING))) {
            struct Object *pipe = m->floor->object;
            if (floorType == SURFACE_WARP_PIPE && pipe && !(pipe->oInteractStatus & INT_STATUS_INTERACTED)
                && m->floorNormal.y > 0.95f && absf(obj_height(m->marioObj, m->pos) - m->floorHeight) < 4.f
                && area_get_warp_node(GET_BPARAM2(pipe->oBehParams))) {
                mario_stop_riding_and_holding(m);
                m->usedObj = m->interactObj = pipe;
                set_mario_action(m, ACT_ENTER_PIPE, 0);
                return;
            }
            if (floorType == SURFACE_BURNING) {
                check_lava_boost(m);
            }
        }
    }
}
