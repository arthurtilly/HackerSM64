#include "actors/galaxy_goomba/motion.h"

static struct ObjectHitbox sGoombaHitbox = { INTERACT_BOUNCE_TOP, 1, 0, 1, 75, 75, 45, 75 };
#ifdef FLOOMBAS
static struct ObjectHitbox sFloombaHitbox = { INTERACT_BOUNCE_TOP, 1, 0, 1, 38, 37, 30, 37 };
#endif

static const struct {
    f32 scale;
    s16 drawDistance;
    s8 damage;
} sGoombaProperties[] = {
    { 1.5f, 4000, 1 }, { 3.5f, 4000, 2 }, { 0.5f, 1500, 0 },
};

void bhv_goomba_triplet_spawner_update(void) {
    if (o->oAction == GOOMBA_TRIPLET_SPAWNER_ACT_UNLOADED) {
        if (o->oDistanceToMario >= 3000.0f) return;

        s32 count = ((o->oBehParams2ndByte & GOOMBA_TRIPLET_SPAWNER_BP_EXTRA_GOOMBAS_MASK) >> 2) + 3;
        const BehaviorScript *behavior = bhvGoomba;
#ifdef FLOOMBAS
        if (o->oIsFloomba) behavior = bhvFloomba;
#endif
        for (s32 i = 0; i < count; i++) {
            // The behavior parameter has room for six persistent defeat flags.
            u32 flag = i < 6 ? 1u << (8 + i) : 0;
            if (!(o->oBehParams & flag)) {
                s16 angle = i * (0x10000 / count);
                s32 params = (o->oBehParams2ndByte & GOOMBA_TRIPLET_SPAWNER_BP_SIZE_MASK) | (flag >> 6);
                spawn_object_relative(params, 500 * coss(angle), 0, 500 * sins(angle), o, MODEL_GOOMBA, behavior);
            }
        }
        o->oAction++;
    } else if (o->oDistanceToMario > 4000.0f) {
        o->oAction = GOOMBA_TRIPLET_SPAWNER_ACT_UNLOADED;
    }
}

static void mark_goomba_as_dead(void) {
    s32 flag = o->oBehParams2ndByte & GOOMBA_BP_TRIPLET_FLAG_MASK;
    if (o->parentObj != o && flag) {
        set_object_respawn_info_bits(o->parentObj, flag >> 2);
        o->parentObj->oBehParams |= flag << 6;
    }
}

static s32 goomba_mario_overlap(struct Object *goomba, UNUSED const Vec3f marioCenter) {
    struct MarioState *m = gMarioState;
    Vec3f delta, center;
    vec3_diff(delta, &goomba->oPosVec, &m->marioObj->oPosVec);
    // Enclose the body sphere and the longest descending attack before looking up the actor's up axis.
    f32 reach = MAX(180.f, 140.f - 0.5f * m->vel[1]);
    if (vec3_sumsq(delta) >= sqr(goomba->hitboxOffset + MAX(goomba->hitboxRadius, goomba->hurtboxRadius) + reach)) return FALSE;

    s32 damage;
    obj_sphere_center(goomba, &goomba->oPosVec, goomba->hitboxOffset, center);
    goomba->marioAttackMask = mario_sphere_attacks(m, &m->marioObj->oPosVec, center, goomba->hitboxRadius,
                                                   goomba->hurtboxRadius, &damage);
    damage = damage && goomba->oAction != GOOMBA_ACT_ATTACKED_MARIO && !(m->action == ACT_GROUND_POUND && m->vel[1] < 0.f);
    COND_BIT(!damage, goomba->oInteractionSubtype, INT_SUBTYPE_DELAY_INVINCIBILITY);
    return damage || goomba->marioAttackMask != INT_NONE;
}

void bhv_goomba_init(void) {
    s32 size = o->oBehParams2ndByte & GOOMBA_BP_SIZE_MASK;
    if (size > GOOMBA_SIZE_TINY) size = GOOMBA_SIZE_REGULAR;
    o->oGoombaSize = size;
    // Kuribo's sensors use placement scale. Only the exported mesh needs the extra factor of two.
    f32 sensorScale = sGoombaProperties[size].scale / sGoombaProperties[GOOMBA_SIZE_REGULAR].scale;
    struct ObjectHitbox *hitbox = &sGoombaHitbox;
    o->oGoombaScale = 2.0f * sensorScale;
#ifdef FLOOMBAS
    if (o->oIsFloomba) {
        hitbox = &sFloombaHitbox;
        sensorScale = o->oGoombaScale = sGoombaProperties[size].scale;
        o->oAnimations = (struct Animation **) goomba_seg8_anims_0801DA4C;
    } else
#endif
    {
        o->oMarioOverlap = goomba_mario_overlap;
        o->oWallHitboxOffset = o->oWallHitboxRadius = 70.0f * sensorScale;
    }
    cur_obj_scale(sensorScale);
    obj_set_hitbox(o, hitbox);
    cur_obj_scale(o->oGoombaScale);
    o->oDamageOrCoinValue = sGoombaProperties[size].damage;
    o->oDrawingDistance = sGoombaProperties[size].drawDistance;
    o->oDeathSound = SOUND_GALAXY_GOOMBA_DEATH;
    o->oGravity = -6.0f;
    o->oBounciness = 0.0f;
    o->oDragStrength = 0.0f;
#if defined(FLOOMBAS) && defined(INTRO_FLOOMBAS)
    if (o->oAction == FLOOMBA_ACT_STARTUP) {
        o->oZoomPosZ = o->oPosZ;
        cur_obj_hide();
        cur_obj_become_intangible();
    }
#endif
}

static void goomba_animate(s32 clip) {
#ifdef FLOOMBAS
    if (o->oIsFloomba) clip = 0;
#endif
    cur_obj_init_animation_with_sound(clip);
}

static s32 goomba_sees_mario(void) {
    return o->oDistanceToMario < 1000.0f
        && abs_angle_diff(o->oMoveAngleYaw, o->oAngleToMario) <= DEGREES(70)
        && absf(obj_height_difference(o, &gMarioObject->oPosVec, &o->oPosVec)) <= o->oDistanceToMario * 0.5f;
}

static void goomba_wander(void) {
    if (o->oAction == GOOMBA_ACT_WAIT) {
        goomba_animate(GALAXY_GOOMBA_ANIM_WAIT);
        if (o->oTimer >= 60) {
            obj_offset_forward(o, &o->oGoombaTargetVec, &o->oHomeVec, random_u16(), random_float() * 500.0f, 0);
            o->oAction = GOOMBA_ACT_WALK;
        }
    } else {
        Vec3f delta;
        obj_local_delta(o, delta, &o->oGoombaTargetVec, &o->oPosVec);
        s16 target = atan2s(delta[2], delta[0]);
        goomba_animate(GALAXY_GOOMBA_ANIM_WALK);
        cur_obj_rotate_yaw_toward(target, DEGREES(6));
        if (abs_angle_diff(o->oMoveAngleYaw, target) <= DEGREES(8)) o->oForwardVel += 0.83f;
        if ((o->oMoveFlags & (OBJ_MOVE_HIT_EDGE | OBJ_MOVE_HIT_WALL)) || o->oTimer >= 60
            || sqr(delta[0]) + sqr(delta[2]) < sqr(20.0f)) {
            o->oAction = GOOMBA_ACT_WAIT;
        }
    }
    if (goomba_sees_mario()) o->oAction = GOOMBA_ACT_TURN;
}

static void goomba_move(void) {
    switch (o->oAction) {
        case GOOMBA_ACT_WAIT:
        case GOOMBA_ACT_WALK:
            goomba_wander();
            break;
        case GOOMBA_ACT_TURN:
            goomba_animate(GALAXY_GOOMBA_ANIM_TURN);
            cur_obj_rotate_yaw_toward(o->oAngleToMario, DEGREES(10));
            if (o->oTimer >= 15) o->oAction = GOOMBA_ACT_JUMP_START;
            break;
        case GOOMBA_ACT_JUMP_START:
            goomba_animate(GALAXY_GOOMBA_ANIM_JUMPSTART);
            if (o->oTimer >= 2) o->oAction = GOOMBA_ACT_JUMP;
            break;
        case GOOMBA_ACT_JUMP:
            goomba_animate(GALAXY_GOOMBA_ANIM_JUMP);
            if (!o->oTimer) {
                cur_obj_play_sound_2(SOUND_GALAXY_GOOMBA_FIND);
                o->oVelY = 40.0f;
            } else if (o->oTimer >= 3 && (o->oMoveFlags & OBJ_MOVE_MASK_ON_GROUND)) {
                o->oAction = GOOMBA_ACT_LAND;
            }
            break;
        case GOOMBA_ACT_LAND:
            goomba_animate(GALAXY_GOOMBA_ANIM_LAND);
            if (o->oTimer >= 3) o->oAction = GOOMBA_ACT_CHASE;
            break;
        case GOOMBA_ACT_CHASE: {
            s32 inSight = goomba_sees_mario();
            goomba_animate(GALAXY_GOOMBA_ANIM_RUN);
            if (inSight) cur_obj_rotate_yaw_toward(o->oAngleToMario, DEGREES(4));
            o->oForwardVel += 1.66f;
            if (o->oMoveFlags & OBJ_MOVE_MASK_ON_GROUND) {
                // Four footfalls in the exported 15-frame double run cycle.
                if ((o->oTimer % 15) % 4 == 0) cur_obj_play_sound_2(SOUND_GALAXY_GOOMBA_DASH);
            }
            if (o->oTimer >= 150 || (o->oTimer >= 65 && !inSight)
                || (o->oMoveFlags & (OBJ_MOVE_HIT_EDGE | OBJ_MOVE_HIT_WALL))) {
                o->oAction = GOOMBA_ACT_CHASE_END;
            }
            break;
        }
        case GOOMBA_ACT_CHASE_END:
            goomba_animate(GALAXY_GOOMBA_ANIM_WAIT);
            if (o->oTimer >= 15) {
                vec3_copy(&o->oHomeVec, &o->oPosVec);
                o->oAction = GOOMBA_ACT_WAIT;
            }
            break;
        case GOOMBA_ACT_ATTACKED_MARIO:
            goomba_animate(GALAXY_GOOMBA_ANIM_HIT);
            cur_obj_rotate_yaw_toward(o->oAngleToMario, DEGREES(10));
            if (o->oTimer >= 30) o->oAction = GOOMBA_ACT_WAIT;
            break;
    }
    // Two ticks of Galaxy's ground or air friction per 30 Hz update.
    o->oForwardVel *= (o->oMoveFlags & OBJ_MOVE_MASK_ON_GROUND) ? 0.93f * 0.93f : 0.99f * 0.99f;
    obj_resolve_object_collisions(NULL);
    cur_obj_move_standard(-78);
}

static void goomba_handle_attack(void) {
    u32 status = o->oInteractStatus;
    s32 attack = status & INT_STATUS_ATTACK_MASK;
    o->oInteractStatus = INT_STATUS_NONE;
    if (!(status & INT_STATUS_INTERACTED)) return;

    if (status & INT_STATUS_ATTACKED_MARIO) {
        if (o->oGoombaSize == GOOMBA_SIZE_TINY) {
#ifndef TINY_GOOMBA_ALWAYS_DROPS_COIN
            o->oNumLootCoins = 0;
#endif
            mark_goomba_as_dead();
            obj_die_if_health_non_positive();
        } else {
            o->oAction = GOOMBA_ACT_ATTACKED_MARIO;
        }
        return;
    }

    if (attack == ATTACK_FROM_ABOVE || attack == ATTACK_GROUND_POUND_OR_TWIRL) {
        s32 groundPound = attack == ATTACK_GROUND_POUND_OR_TWIRL;
        goomba_animate(groundPound ? GALAXY_GOOMBA_ANIM_HIPDROPDOWN : GALAXY_GOOMBA_ANIM_FLATDOWN);
        if (groundPound && o->oGoombaSize == GOOMBA_SIZE_HUGE) o->oNumLootCoins = -1;
        o->oAction = OBJ_ACT_SQUISHED;
        o->oForwardVel = o->oVelY = 0.0f;
        o->oGoombaDefeatFrames = groundPound ? 20 : 10;
    } else if (attack >= ATTACK_PUNCH && attack <= ATTACK_FROM_BELOW) {
        if (o->oGoombaSize == GOOMBA_SIZE_HUGE) {
            o->oAction = GOOMBA_ACT_ATTACKED_MARIO;
            return;
        }
        obj_set_knockback_action(attack);
        o->oForwardVel = 36.f;
        o->oVelY = 30.f;
        goomba_animate(GALAXY_GOOMBA_ANIM_BLOW);
    } else {
        return;
    }
    cur_obj_become_intangible();
    cur_obj_play_sound_2(SOUND_GALAXY_GOOMBA_CRASH);
    mark_goomba_as_dead();
}

static void goomba_knockback(void) {
    for (s32 tick = 0; tick < 2; tick++) {
        cur_obj_update_floor_and_walls();
        if (2 * o->oTimer + tick >= 31) {
            obj_spawn_star_bits(o, 3);
            o->oNumLootCoins = 0;
            obj_die_if_health_non_positive();
            return;
        }
        s32 grounded = (o->oMoveFlags & OBJ_MOVE_MASK_ON_GROUND) && o->oVelY <= 0.f;
        f32 friction = grounded ? 0.93f : 0.99f;
        o->oGravity = grounded ? 0.f : -1.5f * friction;
        o->oForwardVel *= friction;
        o->oVelY *= friction;
        cur_obj_move_standard(78);
    }
}

void bhv_goomba_update(void) {
#if defined(FLOOMBAS) && defined(INTRO_FLOOMBAS)
    if (o->oAction == FLOOMBA_ACT_STARTUP) {
        cur_obj_init_animation_with_accel_and_sound(0, GET_BPARAM1(o->oBehParams) / 16.0f);
        if (GET_BPARAM3(o->oBehParams) & GOOMBA_BP3_FLOOMBA_MIRRORED_STARTUP_ANIM) {
            s32 half = o->header.gfx.animInfo.curAnim->loopEnd / 2;
            o->header.gfx.animInfo.animFrameAccelAssist += half << 16;
            o->header.gfx.animInfo.animFrame += half;
            NAND_BPARAM3(o->oBehParams, GOOMBA_BP3_FLOOMBA_MIRRORED_STARTUP_ANIM);
        }
        if (GET_BPARAM4(o->oBehParams)) {
            o->oBehParams--;
        } else {
            u32 duration = GET_BPARAM3(o->oBehParams);
            f32 t = o->oZoomCounter < duration ? (f32)o->oZoomCounter++ / duration : 1.0f;
            cur_obj_unhide();
            cur_obj_scale(o->oGoombaScale * sqr(t));
            o->oPosZ = o->oZoomPosZ - 300.0f * (1.0f - t);
            obj_update_blinking(&o->oGoombaBlinkTimer, 30, 50, 5);
        }
        return;
    }
#endif
    if (o->oAction >= OBJ_ACT_HORIZONTAL_KNOCKBACK) {
        if (o->oAction == OBJ_ACT_SQUISHED) finish_squished_enemy(o->oGoombaDefeatFrames, 0.f);
        else goomba_knockback();
        return;
    }
    if (o->parentObj != o && o->parentObj->oAction == GOOMBA_TRIPLET_SPAWNER_ACT_UNLOADED) {
        const BehaviorScript *spawner = bhvGoombaTripletSpawner;
#ifdef FLOOMBAS
        if (o->oIsFloomba) spawner = bhvFloombaTripletSpawner;
#endif
        if (obj_has_behavior(o->parentObj, spawner)) {
            obj_mark_for_deletion(o);
            return;
        }
    }
#ifdef FLOOMBAS
    if (o->oIsFloomba) obj_update_blinking(&o->oGoombaBlinkTimer, 30, 50, 5);
#endif
    cur_obj_update_floor_and_walls();
    if (obj_die_if_above_lava_and_health_non_positive()) {
        mark_goomba_as_dead();
        return;
    }
    goomba_move();
    goomba_handle_attack();
}

static s16 sample_track(const struct GalaxyGoombaTrack *track, const s16 *values, s32 frame) {
    return values[track->offset + MIN(frame, track->count - 1)];
}

Gfx *geo_galaxy_goomba_prepare(s32 callContext, struct GraphNode *node, Mat4 parentMatrix) {
    static Gfx *const heads[] = {
        galaxy_goomba_Head_mesh_layer_1_with_revert, galaxy_goomba_Head_Half, galaxy_goomba_Head_Closed
    };
    Vec3s offsets[] = { { 60, -25, -23 }, { -60, -25, -23 }, { 0, 74, -1 } };
    s32 eye = 0;

    if (callContext != GEO_CONTEXT_RENDER || gCurGraphNodeObject == NULL) return NULL;

    struct Object *obj = gCurGraphNodeObjectNode;
    s32 clip = obj->oSoundStateID;
    if (obj->header.gfx.animInfo.curAnim && (u32)clip < GALAXY_GOOMBA_ANIM_COUNT
        && obj->oAnimations == (struct Animation **)galaxy_goomba_anims) {
        const struct GalaxyGoombaTrack (*index)[GALAXY_GOOMBA_TRACK_COUNT] = segmented_to_virtual(galaxy_goomba_motion_index);
        const struct GalaxyGoombaTrack *tracks = index[clip];
        const s16 *values = segmented_to_virtual(galaxy_goomba_motion_values);
        s32 frame = MAX(0, obj->header.gfx.animInfo.animFrame);
        if (clip == GALAXY_GOOMBA_ANIM_FLATDOWN || clip == GALAXY_GOOMBA_ANIM_HIPDROPDOWN) {
            Vec3f scale;
            for (s32 axis = 0; axis < 3; axis++) {
                scale[axis] = sample_track(&tracks[GALAXY_GOOMBA_OUTER_SCALE + axis], values, frame) / 4096.0f;
            }
            mtxf_scale_vec3f(parentMatrix, parentMatrix, scale);
        }
        for (s32 part = 0; part < ARRAY_COUNT(offsets); part++) {
            for (s32 axis = 0; axis < 3; axis++) {
                offsets[part][axis] = sample_track(&tracks[GALAXY_GOOMBA_CHILD_OFFSETS + 3 * part + axis], values, frame);
            }
        }
        eye = sample_track(&tracks[GALAXY_GOOMBA_EYE_STATE], values, frame);
    }

    struct GraphNode *child = node->next->children;
    for (s32 i = 0; i < ARRAY_COUNT(offsets); i++) {
        struct GraphNodeAnimatedPart *part = (struct GraphNodeAnimatedPart *) child;
        vec3s_copy(part->translation, offsets[i]);
        if (i == 2) part->displayList = heads[eye];
        child = child->next;
    }
    return NULL;
}
