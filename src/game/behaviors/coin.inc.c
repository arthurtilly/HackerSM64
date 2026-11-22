// coin.inc.c

struct ObjectHitbox sYellowCoinHitbox = {
    /* interactType:      */ INTERACT_COIN,
    /* damageOrCoinValue: */ 1,
    /* health:            */ 0,
    /* numLootCoins:      */ 0,
    /* radius:            */ 76,
    /* offset:            */ 14,
    /* hurtboxRadius:     */ 0,
    /* hurtboxOffset:     */ 0,
};

/**
 *     3
 *   4   6
 * 5   2   7
 * 
 *     1
 * 
 *     0
 **/
s16 sCoinArrowPositions[][2] = {
    { 0, -150 },
    { 0, -50 },
    { 0, 50 },
    { 0, 150 },
    { -50, 100 },
    { -100, 50 },
    { 50, 100 },
    { 100, 50 },
};

const struct GeoMaterial *coin_frame(s32 timer, s32 color, const Gfx **mesh) {
    s32 frame = timer & 7;
#ifdef IA8_30FPS_COINS
    if (frame > 4) {
        frame = 8 - frame;
        color += COIN_COLOR_COUNT;
    }
#else
    frame >>= 1;
#endif
    *mesh = coin_meshes[color];
    return segmented_to_virtual(&coin_materials[frame]);
}

Gfx *geo_draw_coin(s32 callContext, struct GraphNode *node, UNUSED void *context) {
    if (callContext == GEO_CONTEXT_RENDER) {
        const Gfx *mesh;
        s32 color = ((struct GraphNodeGenerated *) node)->parameter;
        const struct GeoMaterial *material = coin_frame(gAreaUpdateCounter, color, &mesh);
        geo_append_material(mesh, LAYER_OCCLUDE_SILHOUETTE_ALPHA, material, COLOR_RGBA32_WHITE);
    }
    return NULL;
}

s32 bhv_coin_sparkles_init(void) {
    if (o->oInteractStatus & INT_STATUS_INTERACTED
        && !(o->oInteractStatus & INT_STATUS_TOUCHED_BOB_OMB)) {
        try_to_spawn_object(0, 1.f, o, MODEL_SPARKLES, bhvCoinSparklesSpawner);
        obj_mark_for_deletion(o);
        return TRUE;
    }

    o->oInteractStatus = INT_STATUS_NONE;

    return FALSE;
}

void bhv_yellow_coin_init(void) {
    cur_obj_set_behavior(bhvYellowCoin);
    obj_set_hitbox(o, &sYellowCoinHitbox);
    cur_obj_update_floor_height();

    if (500.0f < absf(obj_height(o, &o->oPosVec) - o->oFloorHeight)) {
        if (cur_obj_has_model(MODEL_YELLOW_COIN)) {
            cur_obj_set_model(MODEL_YELLOW_COIN_NO_SHADOW);
        } else if (cur_obj_has_model(MODEL_BLUE_COIN)) {
            cur_obj_set_model(MODEL_BLUE_COIN_NO_SHADOW);
        } else if (cur_obj_has_model(MODEL_RED_COIN)) {
            cur_obj_set_model(MODEL_RED_COIN_NO_SHADOW);
#ifdef IA8_30FPS_COINS
        } else if (cur_obj_has_model(MODEL_SILVER_COIN)) {
            cur_obj_set_model(MODEL_SILVER_COIN_NO_SHADOW);
#endif
        }
    }

    if (o->oFloor == NULL) {
        obj_mark_for_deletion(o);
    }
}

void bhv_yellow_coin_loop(void) {
    bhv_coin_sparkles_init();
}

void bhv_temp_coin_loop(void) {
    if (cur_obj_wait_then_blink(200, 20)) {
        obj_mark_for_deletion(o);
    }

    bhv_coin_sparkles_init();
}

void bhv_coin_init(void) {
    o->oVelY = random_float() * 10.0f + 30 + o->oCoinBaseYVel;
    o->oForwardVel = random_float() * 10.0f;
    o->oMoveAngleYaw = random_u16();

    cur_obj_set_behavior(bhvYellowCoin);
    obj_set_hitbox(o, &sYellowCoinHitbox);
    cur_obj_become_intangible();
}

static s32 spawn_galaxy_coin_at(struct Object *parent, const Vec3f pos, s32 sampleGravity) {
    struct Object *coin = spawn_object_if_available(parent, MODEL_YELLOW_COIN, bhvGalaxyCoinDrop);
    if (!coin) return FALSE;
    vec3_copy(&coin->oPosVec, pos);
    if (sampleGravity && gZoneGravity) apply_zone_gravity(coin);
    vec3_scale_dest(&coin->oVelVec, coin->gravityDir, -25.f);
    return TRUE;
}

s32 obj_spawn_galaxy_coin(struct Object *parent, f32 offset) {
    Vec3f pos;
    obj_offset_up(parent, pos, &parent->oPosVec, offset);
    return spawn_galaxy_coin_at(parent, pos, offset != 0.f);
}

static void spawn_box_coin_circle(s32 count) {
    if (count == 1) {
        obj_spawn_galaxy_coin(o, 0.f);
        return;
    }

    // CoinHolder rotates projected galaxy +Z about gravity, falling back to +X at the pole.
    Vec3f axis, tangent;
    for (s32 i = 0; i < 2; i++) {
        vec3_set(axis, i, 0, 1 - i);
        if (gCurrentArea->planet) quat_unrotate_vec3f(axis, &gCurrentArea->planet->rotation, axis);
        obj_add_up(o, axis, vec3_dot(axis, o->gravityDir));
        if (vec3_sumsq(axis) > NEAR_ZERO) break;
    }
    vec3_normalize(axis);
    vec3_cross(tangent, o->gravityDir, axis);
    f32 rise = 30.f / sqrtf(1.f + 0.25f * 0.25f);
    for (s32 i = 0; i < count; i++) {
        struct Object *coin = spawn_object_if_available(o, MODEL_YELLOW_COIN, bhvGalaxyCoinDrop);
        if (!coin) break;
        s16 angle = i * 0x10000 / count;
        for (s32 j = 0; j < 3; j++) {
            (&coin->oVelVec)[j] = rise * (0.25f * (coss(angle) * axis[j] + sins(angle) * tangent[j]) - o->gravityDir[j]);
        }
    }
}

void bhv_galaxy_coin_init(void) {
    o->gravityTurnStep = GRAVITY_TURN_STEP / 2;
    cur_obj_set_behavior(bhvYellowCoin);
    vec3_zero(&o->oFaceAngleVec);
    o->oGravity = galaxy_item_in_water(&o->oPosVec) ? -0.3f : -1.f;
    cur_obj_play_sound_2(SOUND_GENERAL_COIN_SPURT);
}

void bhv_galaxy_coin_loop(void) {
    for (s32 tick = 0; tick < 2; tick++) {
        if (tick && gZoneGravity) apply_zone_gravity(o);
        f32 drag = o->oGravity == -0.3f ? 0.8f : (o->oMoveFlags & OBJ_MOVE_ON_GROUND ? 0.9f : 0.995f);
        obj_add_up(o, &o->oVelVec, o->oGravity);
        vec3_scale(&o->oVelVec, drag);
        struct SweepHit hit;
        o->oMoveFlags = 0;
        if (move_galaxy_item(70.f, 55.f, &hit)) {
            Vec3f normal;
            vec3_copy(normal, hit.normal);
            f32 impact = -vec3_dot(normal, &o->oVelVec);
            f32 bounce = 0.6f;
            if (vec3_dot(normal, o->gravityDir) < -WALL_MAX_UP) {
                if (galaxy_item_hit_hazard(&hit)) {
                    obj_mark_for_deletion(o);
                    return;
                }
                bounce = impact >= 2.f ? 0.75f : 0.f;
                if (bounce) cur_obj_play_sound_2(SOUND_GENERAL_COIN_DROP);
                else o->oMoveFlags = OBJ_MOVE_ON_GROUND;
                vec3_scale_dest(normal, o->gravityDir, -1.f);
                impact = -vec3_dot(normal, &o->oVelVec);
            }
            if (impact > 0.f) {
                for (s32 i = 0; i < 3; i++) {
                    (&o->oVelVec)[i] = 0.5f * (&o->oVelVec)[i] + (0.5f + bounce) * impact * normal[i];
                }
            }
        }
    }
    cur_obj_wait_then_blink(280, 20);
    if (o->oTimer >= 300) obj_mark_for_deletion(o);
    bhv_coin_sparkles_init();
}

void bhv_coin_loop(void) {
    cur_obj_update_floor_and_bounce_off_walls();
    cur_obj_move_standard(-62);

    struct Surface *floor = o->oFloor;

    if (floor != NULL) {
        switch (o->oAction) {
            case BOUNCING_COIN_ACT_FALLING:
                if (o->oTimer == 0) {
                    cur_obj_play_sound_2(SOUND_GENERAL_COIN_SPURT);
                }
                if (o->oMoveFlags & OBJ_MOVE_LANDED) {
                    o->oAction = BOUNCING_COIN_ACT_BOUNCING;
                }
                
                break;

            case BOUNCING_COIN_ACT_BOUNCING:
                o->oBounciness = 0;
                if (obj_normal_up(o, floor->normal) < 0.9f) {
                    struct Normal n = obj_local_normal(o, floor->normal);
                    s16 targetYaw = atan2s(n.z, n.x);
                    cur_obj_rotate_yaw_toward(targetYaw, 0x400);
                }
                break;

            case OBJ_ACT_LAVA_DEATH:
#ifdef COIN_LAVA_FLICKER
                obj_flicker_and_disappear(o, 0);
#else
                obj_mark_for_deletion(o);
#endif
                break;
        }
    }

    if (o->oVelY <= 0) {
        cur_obj_become_tangible();
    }

    if (o->oMoveFlags & OBJ_MOVE_LANDED) {
        if (o->oMoveFlags & OBJ_MOVE_ABOVE_DEATH_BARRIER) {
            obj_mark_for_deletion(o);
        } else if (o->oMoveFlags & OBJ_MOVE_ABOVE_LAVA) {
            o->oAction = OBJ_ACT_LAVA_DEATH;
        }
    }

    if (o->oMoveFlags & OBJ_MOVE_BOUNCE) {
        if (o->oCoinBounceTimer < 5) {
            cur_obj_play_sound_2(SOUND_GENERAL_COIN_DROP);
        }
        o->oCoinBounceTimer++;
    }

    if (cur_obj_wait_then_blink(400, 20)) {
        obj_mark_for_deletion(o);
    }

    bhv_coin_sparkles_init();
}

void bhv_coin_formation_spawned_coin_loop(void) {
    if (o->oTimer == 0) {
        cur_obj_set_behavior(bhvYellowCoin);
        obj_set_hitbox(o, &sYellowCoinHitbox);
        if (o->oCoinSnapToGround) {
            obj_add_up(o, &o->oPosVec, 300.0f);
            cur_obj_update_floor_height();

            if (obj_height(o, &o->oPosVec) + FIND_FLOOR_BUFFER < o->oFloorHeight || o->oFloor == NULL) {
                obj_mark_for_deletion(o);
            } else {
                obj_set_height(o, &o->oPosVec, o->oFloorHeight);
            }
        } else {
            cur_obj_update_floor_height();

            if (absf(obj_height(o, &o->oPosVec) - o->oFloorHeight) > 250.0f) {
                cur_obj_set_model(MODEL_YELLOW_COIN_NO_SHADOW);
            }
        }
    } else if (bhv_coin_sparkles_init()) {
        o->parentObj->oCoinRespawnBits |= (1 << o->oBehParams2ndByte);
    }
    if (o->parentObj->oAction == COIN_FORMATION_ACT_DEACTIVATE) {
        obj_mark_for_deletion(o);
    }
}

void spawn_coin_in_formation(s32 index, s32 shape) {
    Vec3i pos = { 0, 0, 0 };
    s32 spawnCoin    = TRUE;
    s32 snapToGround = TRUE;

    switch (shape & COIN_FORMATION_BP_SHAPE_MASK) {
        case COIN_FORMATION_BP_SHAPE_HORIZONTAL_LINE:
            pos[2] = 160 * (index - 2);
            if (index > 4) spawnCoin = FALSE;
            break;
        case COIN_FORMATION_BP_SHAPE_VERTICAL_LINE:
            snapToGround = FALSE;
            pos[1] = index << 7;
            if (index > 4) spawnCoin = FALSE;
            break;
        case COIN_FORMATION_BP_SHAPE_HORIZONTAL_RING:
            pos[0] = sins(index << 13) * 300.0f;
            pos[2] = coss(index << 13) * 300.0f;
            break;
        case COIN_FORMATION_BP_SHAPE_VERTICAL_RING:
            snapToGround = FALSE;
            pos[0] = coss(index << 13) * 200.0f;
            pos[1] = sins(index << 13) * 200.0f + 200.0f;
            break;
        case COIN_FORMATION_BP_SHAPE_ARROW:
            pos[0] = sCoinArrowPositions[index][0];
            pos[2] = sCoinArrowPositions[index][1];
            break;
    }

    if (shape & COIN_FORMATION_BP_FLYING) {
        snapToGround = FALSE;
    }

    if (spawnCoin) {
        struct Object *newCoin =
            spawn_object_relative(index, pos[0], pos[1], pos[2], o,
                                  MODEL_YELLOW_COIN, bhvCoinFormationSpawnedCoin);
        newCoin->oCoinSnapToGround = snapToGround;
    }
}

void bhv_coin_formation_init(void) {
    o->oCoinRespawnBits = GET_BPARAM3(o->oBehParams);
}

void bhv_coin_formation_loop(void) {
    s32 bitIndex;

    switch (o->oAction) {
        case COIN_FORMATION_ACT_INACTIVE:
            if (o->oDistanceToMario < COIN_FORMATION_DISTANCE) {
                for (bitIndex = 0; bitIndex < 8; bitIndex++) {
                    if (!(o->oCoinRespawnBits & (1 << bitIndex))) {
                        spawn_coin_in_formation(bitIndex, o->oBehParams2ndByte);
                    }
                }
                o->oAction = COIN_FORMATION_ACT_ACTIVE;
            }
            break;
        case COIN_FORMATION_ACT_ACTIVE:
            if (o->oDistanceToMario > (COIN_FORMATION_DISTANCE + 100.0f)) {
                o->oAction = COIN_FORMATION_ACT_DEACTIVATE;
            }
            break;
        case COIN_FORMATION_ACT_DEACTIVATE:
            o->oAction = COIN_FORMATION_ACT_INACTIVE;
            break;
    }

    // Casting to u8 doesn't seem to match
    set_object_respawn_info_bits(o, o->oCoinRespawnBits & RESPAWN_INFO_DONT_RESPAWN);
}

void coin_inside_boo_act_dropped(void) {
    cur_obj_update_floor_and_bounce_off_walls();

    if (o->oMoveFlags & OBJ_MOVE_BOUNCE) {
        cur_obj_play_sound_2(SOUND_GENERAL_COIN_DROP);
    }

    if (o->oTimer > 90 || o->oMoveFlags & OBJ_MOVE_LANDED) {
        obj_set_hitbox(o, &sYellowCoinHitbox);
        cur_obj_become_tangible();
        cur_obj_set_behavior(bhvYellowCoin);
    }

    cur_obj_move_standard(-30);
    bhv_coin_sparkles_init();

    if (cur_obj_has_model(MODEL_BLUE_COIN)) {
        o->oDamageOrCoinValue = 5;
    }

    if (cur_obj_wait_then_blink(400, 20)) {
        obj_mark_for_deletion(o);
    }
}

void coin_inside_boo_act_carried(void) {
    struct Object *parent = o->parentObj;

    cur_obj_become_intangible();
    if (o->oTimer == 0 && GET_BPARAM1(parent->oBehParams) != COIN_INSIDE_BOO_BP_YELLOW_COIN) {
        cur_obj_set_model(MODEL_BLUE_COIN);
        cur_obj_scale(0.7f);
    }

    obj_copy_pos(o, parent);

    if (parent->oBooDeathStatus == BOO_DEATH_STATUS_DYING) {
        o->oAction = COIN_INSIDE_BOO_ACT_DROPPED;
        s16 marioMoveYaw = obj_yaw_in_frame(o, gMarioObject, gMarioObject->oMoveAngleYaw);
        o->oVelX = sins(marioMoveYaw) * 3.0f;
        o->oVelZ = coss(marioMoveYaw) * 3.0f;
        o->oVelY = 35.0f;
    }
}

ObjActionFunc sCoinInsideBooActions[] = {
    coin_inside_boo_act_carried,
    coin_inside_boo_act_dropped
};

void bhv_coin_inside_boo_loop(void) {
    cur_obj_call_action_function(sCoinInsideBooActions);
}

void bhv_coin_sparkles_loop(void) {
    cur_obj_scale(0.6f);
}

void bhv_golden_coin_sparkles_loop(void) {
    struct Object *sparkleObj = try_to_spawn_object(0, 1.f, o, MODEL_SPARKLES, bhvCoinSparkles);
    if (!sparkleObj) return;
    sparkleObj->oPosX += random_float() * 30.0f - 15.0f;
    sparkleObj->oPosZ += random_float() * 30.0f - 15.0f;
}
