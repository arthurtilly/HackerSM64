enum StarBitAction {
    STAR_BIT_FLOATING,
    STAR_BIT_DROPPED,
    STAR_BIT_FLYING,
    STAR_BIT_HOP,
    STAR_BIT_COLLECTED,
};

// Galaxy's StarPiece material colors, in Obj_arg3 order.
static const u8 sStarBitColors[][3] = {
    { 0x80, 0x00, 0x99 }, { 0xE6, 0xA0, 0x00 }, { 0x46, 0xA1, 0x08 },
    { 0x37, 0x5A, 0xA0 }, { 0xBE, 0x33, 0x0B }, { 0x80, 0x80, 0x80 },
};

static Gfx *draw_star_bit(struct GraphNode *node, const u8 *color, s32 frame) {
    Gfx *list = alloc_display_list(4 * sizeof(Gfx));
    if (list == NULL) return NULL;

    Gfx *dl = list;
    u8 base[3], bias[3];
    for (s32 i = 0; i < 3; i++) {
        // Additive channels above 128 can wrap on the RDP. Pivot those around mid-gray.
        s32 lift = CLAMP(color[i] - 128, 0, 63);
        base[i] = MIN(color[i] + lift, 255);
        bias[i] = 2 * lift;
    }
    SET_GRAPH_NODE_LAYER(node->flags, LAYER_OCCLUDE_SILHOUETTE_ALPHA);
    gDPPipeSync(dl++);
    gDPSetPrimColor(dl++, 0, 0, base[0], base[1], base[2], 255);
    gDPSetEnvColor(dl++, bias[0], bias[1], bias[2], 255);
    gSPBranchList(dl, star_bit_frame_dl[frame]);
    return list;
}

Gfx *geo_draw_star_bit(s32 callContext, struct GraphNode *node, UNUSED void *context) {
    if (callContext != GEO_CONTEXT_RENDER) return NULL;
    struct Object *bit = gCurGraphNodeObjectNode;
    s32 frame = bit->oAction == STAR_BIT_HOP ? (gGlobalTimer >> 1) & 3 : (u16) bit->oFaceAngleYaw >> 14;
    SET_GRAPH_NODE_LAYER(node->flags, LAYER_OCCLUDE_SILHOUETTE_ALPHA);
    return segmented_to_virtual(star_bit_draws[bit->oAnimState][frame]);
}

static s32 scatter_star_bits(struct Object *parent, const Vec3f pos, s32 count, f32 spread, s32 trackDrops) {
    s32 inWater = galaxy_item_in_water(pos ? pos : &parent->oPosVec);
    s32 i;
    for (i = 0; i < count; i++) {
        struct Object *bit = spawn_object_if_available(parent, MODEL_STAR_BIT, bhvStarBit);
        if (!bit) break;
        if (trackDrops) {
            bit->oStarBitSource = parent;
            parent->oShootingStarAvailable--;
        }
        bit->oAction = STAR_BIT_DROPPED;
        // Drops at the actor's feet inherit its current gravity, including mid-turn.
        if (pos) {
            vec3_copy(&bit->oPosVec, pos);
            if (gZoneGravity) apply_zone_gravity(bit);
        }
        // Galaxy scatters each axis independently before the stage's rotation into planet coordinates.
        Vec3f scatter;
        for (s32 axis = 0; axis < 3; axis++) scatter[axis] = random_f32_around_zero(spread);
        if (gCurrentArea->planet) quat_unrotate_vec3f(scatter, &gCurrentArea->planet->rotation, scatter);
        vec3_copy(&bit->oVelVec, scatter);
        obj_add_up(bit, &bit->oVelVec, 40.f);
        bit->oGravity = -1.f;
        if (inWater) {
            vec3_scale(&bit->oVelVec, 0.5f);
            bit->oGravity = -0.1f;
        }
        if (i == 0) {
            vec3_copy(bit->header.gfx.cameraToObject, parent->header.gfx.cameraToObject);
            play_sound(SOUND_STAR_BIT_BURST, bit->header.gfx.cameraToObject);
        }
    }
    return i;
}

s32 obj_spawn_star_bits(struct Object *parent, s32 count) {
    return scatter_star_bits(parent, NULL, count, 20.f, FALSE);
}

void bhv_star_bit_init(void) {
    s32 color = o->oBehParams2ndByte - 1;
    if (color < 0 || color >= (s32) ARRAY_COUNT(sStarBitColors)) {
        color = random_u16() % ARRAY_COUNT(sStarBitColors);
    }
    o->oAnimState = color;

    // StarPiece starts facing galaxy +Z. A drop launched at a Z pole uses the swapped gravity axes.
    Vec3f front = { 0.f, 0.f, 1.f };
    const struct PlanetSystem *planet = gCurrentArea->planet;
    if (o->oAction == STAR_BIT_DROPPED) {
        Vec3f down;
        o->gravityTurnStep = GRAVITY_TURN_STEP / 2;
        vec3_copy(down, o->gravityDir);
        if (planet) quat_rotate_vec3f(down, &planet->rotation, down);
        if (absf(down[0]) <= 0.01f && absf(down[1]) <= 0.01f) vec3_set(front, down[0], down[2], down[1]);
    }
    if (planet) quat_unrotate_vec3f(front, &planet->rotation, front);
    vec3_copy(&o->oStarBitHeading, front);
}

static void steer_star_bit(Vec3f heading, const Vec3f targetDir, f32 turn) {
    Vec3f axis;
    vec3_cross(axis, heading, targetDir);
    f32 sine = vec3_mag(axis);
    f32 dot = vec3_dot(heading, targetDir);
    u16 halfAngle = (u16) atan2s(dot, sine) * (0.5f * turn) + 8.f; // Round to the nearest sine table entry.
    if (sine <= NEAR_ZERO) {
        if (dot >= 0.f) return;
        // Give an exactly head-on reversal a turn axis so the bit can still reach Mario.
        vec3_cross(axis, heading, (absf(heading[1]) < 0.9f ? gVec3fY : gVec3fX));
        sine = vec3_mag(axis);
    }
    vec3_scale(axis, sins(halfAngle) / sine);
    Quat rotation = { axis[0], axis[1], axis[2], coss(halfAngle) };
    quat_rotate_vec3f(heading, &rotation, heading);
    vec3_normalize(heading);
}

static void star_bit_flash(void) {
    // StarPieceTouchLight keeps the flash at least ten Wii pixels per 30-unit radius.
    f32 depth = get_dist_from_camera(&o->oPosVec);
    f32 scale = 3.f * MAX(1.f, depth * tans(DEGREES(sFOVState.fov * 0.5f)) / 684.f);
    struct Object *flash = try_to_spawn_object(0, scale, o, MODEL_SPARKLES_ANIMATION, bhvStarBitSparkle);
    if (flash) {
        flash->header.gfx.transformFlags |= GRAPH_OBJ_BILLBOARD_ROLL;
        flash->oStarBitSparkleScale = scale;
    }
}

void bhv_star_bit_sparkle_loop(void) {
    if (o->oTimer >= 4) {
        obj_mark_for_deletion(o);
        return;
    }
    cur_obj_scale(o->oStarBitSparkleScale * (1.f - 0.25f * o->oTimer));
}

static void star_bit_pickup_tick(const Vec3f center, const Vec3f marioVel, f32 marioSpeed) {
    s32 step = o->oStarBitStep++;
    if (o->oAction == STAR_BIT_COLLECTED) {
        if (step == 0) {
            vec3_diff(&o->oHomeVec, &o->oPosVec, center);
            vec3_zero(&o->oVelVec);
        }
        f32 scale = MAX(0.f, 1.f - step * 0.1f);
        cur_obj_scale(scale);
        vec3_scale_dest(&o->oPosVec, &o->oHomeVec, scale);
        vec3_add(&o->oPosVec, center);
        if (step >= 10) obj_mark_for_deletion(o);
        return;
    }

    if (step == 0) vec3_zero(&o->oVelVec);
    o->oFaceAngleYaw += DEGREES(15);
    Vec3f toMario;
    vec3_diff(toMario, center, &o->oPosVec);
    if (vec3_sumsq(toMario) < sqr(160.f)) {
        struct Object *source = o->oStarBitSource;
        if (source) {
            u8 collected = GET_BPARAM3(source->oBehParams) + 1;
            SET_BPARAM3(source->oBehParams, collected);
            if (source->respawnInfo) *source->respawnInfo = collected;
        }
        if (gMarioState->numStarBits < 999) gMarioState->numStarBits++;
        play_sound(SOUND_STAR_BIT_GET, gGlobalSoundSource);
        star_bit_flash();
        o->oAction = STAR_BIT_COLLECTED;
        o->oStarBitStep = 0;
    } else {
        f32 turn = MIN(1.f, 0.03f + 0.01f * step);
        f32 speedRate = MIN(1.f, 0.03f * (step + 1));
        vec3_normalize(toMario);
        f32 *heading = &o->oStarBitHeading;
        steer_star_bit(heading, toMario, turn);
        vec3_scale_dest(&o->oVelVec, heading, 1.f + 85.f * speedRate);
        if (marioSpeed > NEAR_ZERO) {
            f32 follow = MAX(0.f, vec3_dot(heading, marioVel) / marioSpeed) * speedRate;
            for (s32 i = 0; i < 3; i++) (&o->oVelVec)[i] += marioVel[i] * follow;
        }
    }
    // LiveActor applies the previous velocity once more on the touch tick.
    vec3_add(&o->oPosVec, &o->oVelVec);
}

void bhv_star_bit_loop(void) {
    if (o->oAction == STAR_BIT_HOP) {
        if (o->oTimer == 0) {
            if (gMarioState->numStarBits < 999) gMarioState->numStarBits++;
            play_sound(SOUND_STAR_BIT_GET, gGlobalSoundSource);
        }
        // StarPiece::exeHop awards on appearance and travels unbound for 32 Wii ticks.
        for (s32 tick = 0; tick < 2; tick++) {
            vec3_add(&o->oVelVec, &o->oHomeVec);
            vec3_add(&o->oPosVec, &o->oVelVec);
        }
        if (o->oTimer == 15) obj_mark_for_deletion(o);
        return;
    }
    if (o->oAction == STAR_BIT_DROPPED || o->oAction == STAR_BIT_FLOATING) o->oFaceAngleYaw += DEGREES(30);
    if (o->oAction == STAR_BIT_DROPPED) {
        // Cap a projected 30-unit radius at 30 pixels on Galaxy's 456-line framebuffer.
        f32 depth = get_dist_from_camera(&o->oPosVec);
        f32 scale = depth > 0.f ? MIN(1.f, depth * tans(DEGREES(sFOVState.fov * 0.5f)) / 228.f) : 1.f;
        cur_obj_scale(scale);
        for (s32 tick = 0; tick < 2; tick++) {
            if (tick && gZoneGravity) apply_zone_gravity(o);
            vec3_scale(&o->oVelVec, 0.97f);
            obj_add_up(o, &o->oVelVec, o->oGravity);
            struct SweepHit hit;
            s32 collided = move_galaxy_item(0.f, 40.f * scale, &hit);
            s32 ground = collided && vec3_dot(hit.normal, o->gravityDir) < -WALL_MAX_UP;
            if (o->oTimer >= 300 || (ground && galaxy_item_hit_hazard(&hit))) {
                if (o->oStarBitSource) o->oStarBitSource->oShootingStarAvailable++;
                try_to_spawn_object(0, 1.f, o, MODEL_NONE, bhvSparkleSpawn);
                create_sound_spawner(SOUND_STAR_BIT_BREAK);
                obj_mark_for_deletion(o);
                return;
            }
            if (collided) {
                f32 impact = -vec3_dot(&o->oVelVec, hit.normal);
                for (s32 i = 0; i < 3; i++) (&o->oVelVec)[i] += 1.99f * impact * hit.normal[i];
                if (ground) {
                    f32 alongGravity = vec3_dot(&o->oVelVec, o->gravityDir);
                    vec3_scale_dest(&o->oVelVec, o->gravityDir, alongGravity);
                }
                f32 speed = vec3_mag(&o->oVelVec);
                f32 minSpeed = o->oGravity == -0.1f ? 10.f : 20.f;
                if (speed > 0.f && speed < minSpeed) vec3_scale(&o->oVelVec, minSpeed / speed);
                cur_obj_play_sound_2(SOUND_STAR_BIT_HIT);
            }
        }
    }

    if (gMarioObject == NULL) return;
    Vec3f target;
    obj_sphere_center(gMarioObject, gMarioState->pos, gMarioObject->hitboxOffset, target);
    if (o->oAction == STAR_BIT_FLOATING || o->oAction == STAR_BIT_DROPPED) {
        f32 attractionRadius = 560.f;
        if (o->oAction == STAR_BIT_DROPPED) {
            attractionRadius = lerpf(40.f, attractionRadius, MIN(o->oTimer, 60) / 60.f);
        }
        Vec3f delta;
        vec3_diff(delta, target, &o->oPosVec);
        if (vec3_sumsq(delta) <= sqr(attractionRadius) && gMarioState->health >= 0x100) {
            o->oAction = STAR_BIT_FLYING;
            o->gravityTurnStep = GRAVITY_TURN_STEP;
            o->header.gfx.transformFlags |= GRAPH_OBJ_NO_SHADOW;
            star_bit_flash();
            vec3_copy(&o->oVelVec, &o->oStarBitHeading);
            vec3_add(&o->oPosVec, &o->oVelVec);
            cur_obj_play_sound_2(SOUND_STAR_BIT_FLY);
        }
        return;
    }

    Vec3f midpoint, marioVel;
    for (s32 i = 0; i < 3; i++) {
        midpoint[i] = target[i] - 0.5f * (gMarioState->pos[i] - gMarioState->prevPos[i]);
    }
    obj_local_to_world(gMarioObject, marioVel, gMarioState->vel);
    vec3_scale(marioVel, 0.5f);
    f32 marioSpeed = vec3_mag(marioVel);
    star_bit_pickup_tick(midpoint, marioVel, marioSpeed);
    star_bit_pickup_tick(target, marioVel, marioSpeed);
}
