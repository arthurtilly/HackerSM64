enum OctoombaAction {
    OCTOOMBA_ACT_WAIT, OCTOOMBA_ACT_MOVE, OCTOOMBA_ACT_ATTACK, OCTOOMBA_ACT_HIT_REACTION
};

// Whole-actor XZ and Y scale from Galaxy's Press, sampled at 30 Hz in percent.
static const u8 sOctoombaPressScale[][2] = {
    {100, 100}, {133, 42}, {147, 18}, {130, 38}, {130, 38},
    {147, 18},  {150, 12}, {140, 20}, {139, 20}, {150, 11},
    {152,  9},  {144, 13}, {143, 13}, {152, 10}, {157,  8},
};

void bhv_octoomba_init(void) {
    s32 mode = BPARAM4 & 3;
    s32 distance = GET_BPARAM12(o->oBehParams);
    s16 yaw = o->oFaceAngleYaw;
    if (mode == OCTOOMBA_RIGHT || mode == OCTOOMBA_LEFT) yaw += 0x4000;
    obj_yaw_direction(o, &o->oOctoombaPatrolAxis, yaw);
    o->oOctoombaPatrolEnd = distance ? distance : 500;
    if (mode == OCTOOMBA_LEFT || mode == OCTOOMBA_BACKWARD) o->oOctoombaPatrolEnd *= -1;
    o->oDeathSound = SOUND_GALAXY_GOOMBA_DEATH;
}

static void octoomba_patrol(void) {
    Vec3f delta;
    if (o->oTimer == 0) {
        vec3_diff(delta, &o->oPosVec, &o->oHomeVec);
        o->oOctoombaPatrolStart = vec3_dot(delta, &o->oOctoombaPatrolAxis);
    }
    s32 speed = BPARAM4 >> 2;
    f32 length = absf(o->oOctoombaPatrolEnd - o->oOctoombaPatrolStart);
    f32 travel = (o->oTimer + 1) * (speed ? speed : 5) * (2.0f / 1.3f);
    f32 offset = o->oOctoombaPatrolEnd;
    if (travel < length) {
        f32 t = (1.0f - coss((s32)(0x8000 * travel / length))) * 0.5f;
        offset = lerpf(o->oOctoombaPatrolStart, offset, t);
    } else {
        o->oOctoombaPatrolEnd = -offset;
        o->oTimer = -1; // Begin the return leg on the next update.
    }
    vec3_scale_dest(delta, &o->oOctoombaPatrolAxis, offset);
    vec3_sum(&o->oPosVec, &o->oHomeVec, delta);

    if (o->oDistanceToMario < 800.0f) {
        // Galaxy turns 0.05 radians per tick, or 0.1 per SM64 frame.
        o->oFaceAngleYaw = approach_s16_symmetric(o->oFaceAngleYaw, o->oAngleToMario, 0x413);
        if (o->oDistanceToMario < 250.0f && abs_angle_diff(o->oFaceAngleYaw, o->oAngleToMario) < 0x413) {
            o->oAction = OCTOOMBA_ACT_ATTACK;
        }
    }
}

void bhv_octoomba_headbutt_update(void) {
    // Hear joint plus its (10, 2, 0) sensor offset at Wii ticks 86 and 88.
    static const Vec3s centers[] = { {18, 138, 103}, {19, 97, 152} };
    struct Object *parent = o->parentObj;
    if (parent->oAction != OCTOOMBA_ACT_ATTACK || o->oTimer >= (s32)ARRAY_COUNT(centers)) {
        obj_mark_for_deletion(o);
        return;
    }
    const s16 *center = centers[o->oTimer];
    s16 yaw = parent->oFaceAngleYaw;
    obj_offset_forward(parent, &o->oPosVec, &parent->oPosVec, yaw, center[2], center[1]);
    obj_offset_forward(parent, &o->oPosVec, &o->oPosVec, yaw + 0x4000, center[0], 0);
}

static void octoomba_knockback(void) {
    // The headbutter drops bits on Wii tick 21, or at the first earlier impact.
    for (s32 tick = 0; tick < 2; tick++) {
        s32 step = 2 * o->oTimer + tick;
        cur_obj_update_floor_and_walls();
        s32 landed = (o->oMoveFlags & OBJ_MOVE_MASK_ON_GROUND) && o->oVelY <= 0.f;
        s32 end = step >= 23 || (step > 1 && (landed || (o->oMoveFlags & OBJ_MOVE_HIT_WALL)));
        if (step == 21 || (end && step < 21)) obj_spawn_star_bits(o, 3);
        if (end) {
            o->oNumLootCoins = 0;
            obj_die_if_health_non_positive();
            return;
        }
        o->oGravity = -1.5f;
        cur_obj_move_standard(78);
    }
}

void bhv_octoomba_update(void) {
    u32 status = o->oInteractStatus;
    o->oInteractStatus = INT_STATUS_NONE;
    if (o->oAction >= OBJ_ACT_HORIZONTAL_KNOCKBACK) {
        if (o->oAction == OBJ_ACT_SQUISHED) {
            // Frame zero was displayed when the stomp selected Press.
            s32 frame = MIN(o->oTimer + 1, (s32)ARRAY_COUNT(sOctoombaPressScale) - 1);
            const u8 *scale = sOctoombaPressScale[frame];
            obj_scale_xyz(o, scale[0] * 0.02f, scale[1] * 0.02f, scale[0] * 0.02f);
            finish_squished_enemy(15, 80.f);
        } else {
            octoomba_knockback();
        }
        return;
    }

    if (status & INT_STATUS_WAS_ATTACKED) {
        s32 attack = status & INT_STATUS_ATTACK_MASK;
        if (attack == ATTACK_FROM_ABOVE || attack == ATTACK_GROUND_POUND_OR_TWIRL) {
            o->oAction = OBJ_ACT_SQUISHED;
            cur_obj_init_animation_with_sound(OCTOOMBA_ANIM_PRESS);
        } else {
            obj_set_knockback_action(attack);
            o->oForwardVel = 20.f;
            o->oVelY = 35.f;
            cur_obj_init_animation_with_sound(OCTOOMBA_ANIM_HITPUNCH);
        }
        cur_obj_become_intangible();
        cur_obj_play_sound_2(SOUND_GALAXY_GOOMBA_CRASH);
        return;
    }
    if (status & INT_STATUS_ATTACKED_MARIO) {
        cur_obj_init_animation_with_sound(OCTOOMBA_ANIM_HITREACTION);
        o->oAction = OCTOOMBA_ACT_HIT_REACTION;
    } else {
        switch (o->oAction) {
            case OCTOOMBA_ACT_WAIT:
                cur_obj_init_animation_with_sound(OCTOOMBA_ANIM_WAIT);
                if (o->oTimer >= 30) o->oAction = OCTOOMBA_ACT_MOVE;
                break;
            case OCTOOMBA_ACT_MOVE:
                octoomba_patrol();
                break;
            case OCTOOMBA_ACT_ATTACK:
                cur_obj_init_animation_with_sound(OCTOOMBA_ANIM_ATTACK);
                if (o->oTimer == 43) {
                    spawn_object(o, MODEL_NONE, bhvOctoombaHeadbutt);
                    cur_obj_play_sound_2(SOUND_ACTION_SPIN);
                }
                if (o->oTimer >= 68) o->oAction = OCTOOMBA_ACT_WAIT;
                break;
            case OCTOOMBA_ACT_HIT_REACTION:
                if (o->oTimer >= 24) o->oAction = OCTOOMBA_ACT_WAIT;
                break;
        }
    }
    COND_BIT(o->oAction == OCTOOMBA_ACT_WAIT || o->oAction == OCTOOMBA_ACT_HIT_REACTION,
             o->oInteractionSubtype, INT_SUBTYPE_PUSH_ONLY);
}
