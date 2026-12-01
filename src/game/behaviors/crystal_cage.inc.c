#include "actors/crystal_cage/placement.h"

static const Vec3f sCrystalItemCenter = { -30.f, 100.f, -30.f };
static const Vec3f sCrystalCoinOrigin = { -30.f, 30.f, -30.f };

static void crystal_world_pos(Vec3f dest, const Vec3f local) {
    quat_rotate_vec3f(dest, &o->orientation, local);
    vec3_add(dest, &o->oPosVec);
}

static void crystal_set_broken(void) {
    Vec3f up, down, start, forward;
    struct SurfaceContact floor;
    quat_rotate_vec3f(up, &o->orientation, gVec3fY);
    vec3_scale_dest(down, up, -1.f);
    vec3_scale_dest(start, up, 300.f);
    vec3_add(start, &o->oPosVec);
    f32 dist = collision_raycast(start, down, 600.f, 0.f, COLLISION_FLAG_EXCLUDE_DYNAMIC, &floor);
    if (dist >= 0.f) {
        vec3_scale_dest(&o->oPosVec, down, dist);
        vec3_add(&o->oPosVec, start);
        quat_rotate_vec3f(forward, &o->orientation, gVec3fZ);
        Vec3f normal = { floor.normal.x, floor.normal.y, floor.normal.z };
        quat_from_up_forward(&o->orientation, normal, forward);
    }
    o->oAction = 1;
    cur_obj_become_intangible();
    cur_obj_set_model(MODEL_CRYSTAL_CAGE_BROKEN);
}

void bhv_crystal_cage_init(void) {
    // The stage rotation already includes the wall tilt. Keep it in zone axes.
    const struct CrystalCagePlacement *placement = NULL;
    if (o->oCrystalPlacements) {
        const struct CrystalCagePlacement *table = segmented_to_virtual(o->oCrystalPlacements);
        placement = &table[BPARAM1];
        o->orientation = placement->rotation;
    } else {
        Vec3s angles;
        vec3i_to_vec3s(angles, &o->oFaceAngleVec);
        quat_from_zxy(&o->orientation, angles);
    }
    o->header.gfx.rotation = &o->orientation;
    if (BPARAM3 & RESPAWN_INFO_COINS_DROPPED) {
        crystal_set_broken();
        return;
    }
    o->oCrystalCollisionTree = cache_object_collision_model();
    if (BPARAM4 == MODEL_STAR_BIT) {
        if (placement) {
            vec3_copy(&o->oHomeVec, placement->starBitOrigin);
        } else {
            crystal_world_pos(&o->oHomeVec, sCrystalItemCenter);
        }
        o->oAnimState = 1;
    } else if (BPARAM4 == MODEL_YELLOW_COIN) {
        crystal_world_pos(&o->oHomeVec, sCrystalCoinOrigin);
        o->oAnimState = 2;
    }
}

static void crystal_release_reward(void) {
    if (BPARAM4 == MODEL_STAR_BIT) {
        scatter_star_bits(o, &o->oHomeVec, BPARAM2, 15.f, FALSE);
    } else if (BPARAM4 == MODEL_YELLOW_COIN) {
        for (u32 i = 0; i < BPARAM2; i++) spawn_galaxy_coin_at(o, &o->oHomeVec, TRUE);
    }
}

// Starting positions and launch velocities from the eight CrystalCageSBreak joints.
// Velocities span two Wii ticks per game frame.
static const struct { Vec3f pos, velocity; } sCrystalShards[] = {
    { { 0, 78.7f, 0 },           { 18.7f, 15.8f, -6.8f } },
    { { 54, 157.4f, -14.1f },    { 5.7f, 25.4f, 20.1f } },
    { { -35.2f, 290.5f, -35.2f }, { -16.4f, 31.4f, -13.3f } },
    { { -35.2f, 129.6f, -35.2f }, { 8.2f, 38.2f, 2.6f } },
    { { -32.9f, 81, -32.9f },    { 0.6f, 23.6f, 3.8f } },
    { { -42.3f, 213, 28.2f },    { -5.5f, 40.f, -8.3f } },
    { { 25.8f, 76.4f, 11.7f },   { 0.2f, 24.6f, -1.2f } },
    { { 42.3f, 257, 18.8f },     { -8.8f, 23.8f, 5.6f } },
};

void bhv_crystal_chunk_loop(void) {
    obj_add_up(o, &o->oVelVec, -3.f);
    vec3_add(&o->oPosVec, &o->oVelVec);
    vec3i_add(&o->oFaceAngleVec, &o->oAngleVelVec);
    if (o->oTimer >= 16) cur_obj_scale((25 - o->oTimer) / 9.f);
    if (o->oTimer >= 24) obj_mark_for_deletion(o);
}

void bhv_crystal_cage_loop(void) {
    o->header.gfx.rotation = &o->orientation;
    if (o->oAction) return;

    o->hitboxRadius = 130.f;
    o->hitboxOffset = CLAMP(obj_local_height(o, gMarioState->pos), -40.f, 140.f);
    if (!(o->oInteractStatus & INT_STATUS_WAS_ATTACKED)) {
        load_cached_object_collision_model(o->oCrystalCollisionTree);
        return;
    }

    crystal_release_reward();
    for (u32 i = 0; i < ARRAY_COUNT(sCrystalShards); i++) {
        struct Object *piece = try_to_spawn_object(0, 1.f, o, MODEL_CRYSTAL_CAGE_CHUNK, bhvCrystalChunk);
        if (!piece) break;
        crystal_world_pos(&piece->oPosVec, sCrystalShards[i].pos);
        quat_rotate_vec3f(&piece->oVelVec, &o->orientation, sCrystalShards[i].velocity);
        piece->oAngleVelPitch = random_u16() / 8 - 0x1000;
        piece->oAngleVelRoll = random_u16() / 8 - 0x1000;
    }
    cur_obj_play_sound_2(SOUND_CRYSTAL_CAGE_BREAK);
    set_object_respawn_info_bits(o, RESPAWN_INFO_COINS_DROPPED);
    crystal_set_broken();
}
