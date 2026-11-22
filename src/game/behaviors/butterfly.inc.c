#include "actors/butterfly/anims/table_enum.h"

enum ButterflyAction {
    BUTTERFLY_HOVER,
    BUTTERFLY_APPROACH_CAP,
    BUTTERFLY_LAND,
    BUTTERFLY_PERCH,
};

void bhv_butterfly_init(void) {
    struct AnimInfo *anim = &o->header.gfx.animInfo;
    o->oAnimState = o->oBehParams2ndByte < 4 ? o->oBehParams2ndByte : 0;
    cur_obj_init_animation_with_accel_and_sound(GALAXY_BUTTERFLY_ANIM_FLIGHT, 1.f);
    anim->animFrame = random_u16() % anim->curAnim->loopEnd;
    anim->animFrameAccelAssist = anim->animFrame << 16;
}

// The Wii updates twice per game frame. Velocities double and accelerations quadruple.
static void butterfly_steer(Vec3f delta, f32 accel) {
    vec3_normalize(delta);
    vec3_scale(delta, accel);
    vec3_add(&o->oVelVec, delta);
    vec3_set_max_dist(&o->oVelVec, 4.f);
}

static void butterfly_try_drop_star_bit(void) {
    if (!GET_BPARAM1(o->oBehParams) || GET_BPARAM3(o->oBehParams)) return;

    Vec3f center, delta, body;
    obj_sphere_center(gMarioObject, gMarioState->pos, gMarioObject->hitboxOffset, center);
    obj_local_delta(o, delta, &o->oPosVec, center);
    // The body joint is stored on the same eight-steps-per-Galaxy-unit grid as the wings.
    geo_retreive_animation_translation(&o->header.gfx, body);
    vec3_scale(body, 1.f / 8.f);
    delta[0] += coss(o->oMoveAngleYaw) * body[0];
    delta[1] += body[1];
    delta[2] -= sins(o->oMoveAngleYaw) * body[0];
    if (vec3_sumsq(delta) <= sqr(gMarioObject->hitboxRadius + 30.f)) {
        obj_spawn_star_bits(o, 1);
        OR_BPARAM3(o->oBehParams, 1);
        set_object_respawn_info_bits(o, 1);
    }
}

void bhv_butterfly_loop(void) {
    Vec3f delta;
    f32 rate = 1.f;
    s32 clip = GALAXY_BUTTERFLY_ANIM_FLIGHT;
    s32 sleeping = gMarioState->action == ACT_SLEEPING;
    if (!sleeping && o->oAction >= BUTTERFLY_APPROACH_CAP) o->oAction = BUTTERFLY_HOVER;

    switch (o->oAction) {
        case BUTTERFLY_HOVER:
            if (sleeping && o->oDistanceToMario < 500.f) {
                vec3_zero(&o->oVelVec);
                o->oAction = BUTTERFLY_APPROACH_CAP;
                break;
            }
            if (!sleeping && o->oDistanceToMario < 250.f) butterfly_try_drop_star_bit();
            obj_local_delta(o, delta, &o->oHomeVec, &o->oPosVec);
            vec3_scale(&o->oVelVec, 0.9801f);
            butterfly_steer(delta, 0.04f);
            break;
        case BUTTERFLY_APPROACH_CAP:
            if (o->oTimer < 150) break;
            // A sleeping Mario outside the camera may not have drawn his cap yet.
            vec3_diff(delta, gMarioSleepingCapPos, gMarioState->pos);
            if (vec3_sumsq(delta) > sqr(200.f)) break;
            obj_local_delta(o, delta, gMarioSleepingCapPos, &o->oPosVec);
            if (vec3_sumsq(delta) < sqr(10.f)) {
                vec3_zero(&o->oVelVec);
                o->oAction = BUTTERFLY_LAND;
            } else {
                butterfly_steer(delta, 0.2f);
            }
            break;
        case BUTTERFLY_LAND:
            rate = 0.5f;
            for (s32 i = 0; i < 3; i++) {
                (&o->oPosX)[i] = lerpf((&o->oPosX)[i], gMarioSleepingCapPos[i], 0.91f);
            }
            if (cur_obj_check_anim_frame(0)) o->oAction = BUTTERFLY_PERCH;
            break;
        case BUTTERFLY_PERCH:
            clip = GALAXY_BUTTERFLY_ANIM_PERCH;
            vec3_copy(&o->oPosVec, gMarioSleepingCapPos);
            break;
    }

    f32 prevRate = o->header.gfx.animInfo.animAccel / 65536.f;
    cur_obj_init_animation_with_accel_and_sound(clip, approach_f32_symmetric(prevRate, rate, 0.04f));
    if (vec3_sumsq(&o->oVelVec) > 0.f) {
        if (sqr(o->oVelX) + sqr(o->oVelZ) >= 1.f) {
            cur_obj_rotate_yaw_toward(atan2s(o->oVelZ, o->oVelX), DEGREES(8.88));
        }
        cur_obj_move_using_vel();
        resolve_actor_wall(o, &o->oPosVec, 0.f, 30.f, 1.f, NULL);
        f32 floor = find_actor_floor(o, &o->oPosVec, 0.f, NULL);
        if (obj_height(o, &o->oPosVec) < floor) {
            obj_set_height(o, &o->oPosVec, floor);
            o->oVelY = MAX(o->oVelY, 0.f);
        }
    }
}
