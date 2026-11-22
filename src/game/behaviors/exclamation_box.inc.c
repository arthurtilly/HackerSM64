#include "actors/common0.h"

static const struct {
    ModelID32 model;
    const BehaviorScript *behavior;
    u8 star;
} sBoxContents[] = {
    [EXCLAMATION_BOX_BP_WING_CAP]         = { MODEL_MARIOS_WING_CAP,  bhvWingCap,        0 },
    [EXCLAMATION_BOX_BP_METAL_CAP]        = { MODEL_MARIOS_METAL_CAP, bhvMetalCap,       0 },
    [EXCLAMATION_BOX_BP_VANISH_CAP]       = { MODEL_MARIOS_CAP,       bhvVanishCap,      0 },
    [EXCLAMATION_BOX_BP_KOOPA_SHELL]      = { MODEL_KOOPA_SHELL,      bhvKoopaShell,     0 },
    [EXCLAMATION_BOX_BP_1UP_WALKING]      = { MODEL_1UP,              bhv1upWalking,     0 },
    [EXCLAMATION_BOX_BP_1UP_RUNNING_AWAY] = { MODEL_1UP,              bhv1upRunningAway, 0 },
    [EXCLAMATION_BOX_BP_STAR_1]           = { MODEL_STAR,             bhvSpawnedStar,    0 },
    [EXCLAMATION_BOX_BP_STAR_2]           = { MODEL_STAR,             bhvSpawnedStar,    1 },
    [EXCLAMATION_BOX_BP_STAR_3]           = { MODEL_STAR,             bhvSpawnedStar,    2 },
    [EXCLAMATION_BOX_BP_STAR_4]           = { MODEL_STAR,             bhvSpawnedStar,    3 },
    [EXCLAMATION_BOX_BP_STAR_5]           = { MODEL_STAR,             bhvSpawnedStar,    4 },
    [EXCLAMATION_BOX_BP_STAR_6]           = { MODEL_STAR,             bhvSpawnedStar,    5 },
};

// CoinBlock's root joint at Wii ticks 0, 2, 4 and 6 (XZ scale, Y scale, local Y).
static const Vec3f sBoxAppear[] = {
    { 1.23889f, 0.71971f,  41.54486f }, { 1.20156f, 0.76351f, 84.41115f },
    { 1.11944f, 0.85986f, 104.42524f }, { 1.03733f, 0.95621f, 89.00223f },
};
static const Vec3f sBoxBomb[] = {
    { 1.23889f, 0.71971f, 21.80099f }, { 0.87778f, 1.12576f, 48.36009f },
    { 0.87387f, 1.13361f, 74.91918f }, { 0.93693f, 1.06681f, 74.91918f },
};

static void release_box_contents(u32 kind) {
    static const u8 coinCounts[] = { 1, 3, 10 };
    if (kind >= EXCLAMATION_BOX_BP_COINS_1 && kind <= EXCLAMATION_BOX_BP_COINS_10) {
        spawn_box_coin_circle(coinCounts[kind - EXCLAMATION_BOX_BP_COINS_1]);
    } else if (kind < ARRAY_COUNT(sBoxContents)) {
        struct Object *item = spawn_object(o, sBoxContents[kind].model, sBoxContents[kind].behavior);
        item->oVelY = 20.f;
        item->oForwardVel = 3.f;
        item->oMoveAngleYaw = obj_yaw_in_frame(item, gMarioObject, gMarioObject->oMoveAngleYaw);
        if (sBoxContents[kind].model == MODEL_STAR) {
            OR_BPARAM1(o->oBehParams, sBoxContents[kind].star);
            o->oFlags |= OBJ_FLAG_PERSISTENT_RESPAWN;
        }
    }
}

static void release_box_star_bits(void) {
    Vec3f pos;
    obj_offset_up(o, pos, &o->oHomeVec, 100.f);
    if (o->oBoxSingleBits == 9) {
        scatter_star_bits(o, pos, 11, 20.f, FALSE); // Galaxy adds -10..10 on each axis.
        o->oBoxTimeLeft = 0;
    } else {
        struct Object *bit = spawn_object_if_available(o, MODEL_STAR_BIT, bhvStarBit);
        if (!bit) return;
        vec3_copy(&bit->oPosVec, pos);
        vec3_copy(&bit->oHomeVec, o->gravityDir); // Hop keeps the launch gravity until it vanishes.
        vec3_scale_dest(&bit->oVelVec, o->gravityDir, -30.f);
        bit->oAction = STAR_BIT_HOP;
        bit->header.gfx.transformFlags |= GRAPH_OBJ_NO_SHADOW;
        cur_obj_play_sound_2(SOUND_STAR_BIT_BURST);
        o->oBoxSingleBits++;
    }
}

void bhv_exclamation_box_loop(void) {
    u32 kind = o->oBehParams2ndByte;
    s32 timed = kind == EXCLAMATION_BOX_BP_TIMER_STAR_BITS;
    s32 frame = 0;
    o->oAnimState = (o->oAnimState + 1) % 60;

    switch (o->oAction) {
        case EXCLAMATION_BOX_ACT_CHECK_SWITCH:
#ifndef UNLOCK_ALL
            if (kind < EXCLAMATION_BOX_BP_KOOPA_SHELL && GET_BPARAM1(o->oBehParams) == EXCLAMATION_BOX_BP1_NEEDS_SWITCH
                && !(save_file_get_flags() & sCapSaveFlags[kind])) {
                cur_obj_hide();
                return;
            }
#endif
            cur_obj_unhide();
            cur_obj_become_tangible();
            if (timed) o->hitboxRadius = 0.f; // The timed block takes only a jump into its bottom face.
            o->oAction = EXCLAMATION_BOX_ACT_ACTIVE;
            break;

        case EXCLAMATION_BOX_ACT_ACTIVE:
            if (timed && o->oBoxTimeLeft > 0) o->oBoxTimeLeft--;
            if (timed ? (o->oInteractStatus & INT_STATUS_ATTACK_MASK) != ATTACK_FROM_BELOW
                      : !cur_obj_was_attacked_or_ground_pounded()) break;
            o->oInteractStatus = INT_STATUS_NONE;
            cur_obj_become_intangible();
            queue_rumble_data(5, 80);
            if (timed) {
                if (!o->oBoxSingleBits) o->oBoxTimeLeft = 120;
                release_box_star_bits();
            }
            o->oAction = o->oBoxTimeLeft ? EXCLAMATION_BOX_ACT_APPEAR_ITEM : EXCLAMATION_BOX_ACT_BOMB;
            break;

        case EXCLAMATION_BOX_ACT_APPEAR_ITEM:
        case EXCLAMATION_BOX_ACT_BOMB:
            frame = o->oTimer + 1;
            if (o->oBoxTimeLeft > 0) o->oBoxTimeLeft--;
            if (frame == ARRAY_COUNT(sBoxAppear)) {
                cur_obj_scale(1.f);
                vec3_copy(&o->oPosVec, &o->oHomeVec);
                if (o->oBoxTimeLeft) {
                    o->oAction = EXCLAMATION_BOX_ACT_ACTIVE;
                    cur_obj_become_tangible();
                    break;
                }
                if (!timed) release_box_contents(kind);
                spawn_mist_particles_variable(0, 75, 46.f);
                create_sound_spawner(SOUND_GALAXY_GOOMBA_DEATH);
                if (kind <= EXCLAMATION_BOX_BP_KOOPA_SHELL) {
                    cur_obj_hide();
                    o->oAction = EXCLAMATION_BOX_ACT_WAIT_FOR_RESPAWN;
                } else {
                    obj_mark_for_deletion(o);
                }
                return;
            }
            break;

        case EXCLAMATION_BOX_ACT_WAIT_FOR_RESPAWN:
            if (o->oTimer > 300) o->oAction = EXCLAMATION_BOX_ACT_CHECK_SWITCH;
            return;
    }

    if (o->oAction == EXCLAMATION_BOX_ACT_APPEAR_ITEM || o->oAction == EXCLAMATION_BOX_ACT_BOMB) {
        const f32 *pose = o->oAction == EXCLAMATION_BOX_ACT_BOMB ? sBoxBomb[frame] : sBoxAppear[frame];
        obj_scale_xyz(o, pose[0], pose[1], pose[0]);
        obj_offset_up(o, &o->oPosVec, &o->oHomeVec, pose[2]);
    }
    load_object_collision_model();
}

/* Primitive RGB follows CoinBlock's 120-tick BRK, sampled at 30 Hz. */
static const u8 sGlyphColor[][3] = {
    {255, 255, 255}, {255, 255, 255}, {255, 255, 255}, {255, 255, 244},
    {255, 255, 228}, {255, 255, 210}, {255, 254, 192}, {255, 246, 174},
    {255, 240, 156}, {255, 236, 138}, {252, 230, 120}, {252, 224, 100},
    {250, 220,  82}, {248, 212,  62}, {246, 208,  44}, {244, 202,  26},
    {242, 198,   6}, {240, 192,   0}, {238, 186,   0}, {236, 180,   0},
    {234, 176,   0}, {232, 170,   0}, {230, 164,   0}, {228, 156,   0},
    {224, 150,   0}, {222, 144,   0}, {218, 138,   0}, {216, 130,   0},
    {212, 124,   0}, {208, 116,   0}, {208, 116,   0}, {212, 124,   0},
    {216, 130,   0}, {218, 138,   0}, {222, 144,   0}, {224, 150,   0},
    {226, 156,   0}, {228, 162,   0}, {232, 168,   0}, {232, 174,   0},
    {234, 180,   0}, {238, 184,   0}, {240, 190,   0}, {240, 196,   0},
    {244, 200,  16}, {244, 206,  34}, {246, 210,  52}, {248, 216,  70},
    {250, 220,  88}, {252, 226, 106}, {254, 232, 124}, {254, 236, 142},
    {255, 242, 160}, {255, 248, 176}, {255, 254, 194}, {255, 255, 212},
    {255, 255, 228}, {255, 255, 244}, {255, 255, 255}, {255, 255, 255},
};

static const ColorRGB sShellColors[] = {
    [EXCLAMATION_BOX_BP_WING_CAP]   = { 216,  47,  39 },
    [EXCLAMATION_BOX_BP_METAL_CAP]  = {  51, 174,  66 },
    [EXCLAMATION_BOX_BP_VANISH_CAP] = {  37, 129, 218 },
    [EXCLAMATION_BOX_BP_KOOPA_SHELL] = { 224, 183,   3 },
};

static const ColorRGB sCapGlyphColors[] = {
    [EXCLAMATION_BOX_BP_WING_CAP]   = { 156,  20,  54 },
    [EXCLAMATION_BOX_BP_METAL_CAP]  = {  15, 103,  55 },
    [EXCLAMATION_BOX_BP_VANISH_CAP] = {  25,  63, 163 },
};

/* A full I4 mask multiplies by 255/256. Reserve one end code so every
 * shell RGB can produce the exact same glyph at full mask coverage. */
static u8 glyph_register(u8 glyph, u8 shell) {
    s32 target = glyph == 0 ? 1 : (glyph == 255 ? 254 : glyph);
    s32 difference = target - shell;
    return target + (difference > 128) - (difference <= -128);
}

// Only the shell and collision follow the bouncing joint. Project from the placed base.
Gfx *geo_question_block_shadow_origin(s32 context, UNUSED struct GraphNode *node, Mat4 matrix) {
    if (context == GEO_CONTEXT_RENDER) vec3_copy(matrix[3], &gCurGraphNodeObjectNode->oHomeVec);
    return NULL;
}

Gfx *geo_draw_question_block(s32 context, struct GraphNode *node, UNUSED void *matrix) {
    if (context != GEO_CONTEXT_RENDER) return NULL;
    Gfx *dl = alloc_display_list(8 * sizeof(*dl));
    if (dl == NULL) return NULL;

    struct Object *block = gCurGraphNodeObjectNode;
    u8 kind = block->oBehParams2ndByte;
    const u8 *shell = sShellColors[MIN(kind, EXCLAMATION_BOX_BP_KOOPA_SHELL)];
    const u8 *ink = sGlyphColor[block->oAnimState];
    ColorRGB capInk;
    if (kind < ARRAY_COUNT(sCapGlyphColors)) {
        // The Wii pulse loses 441 RGB levels from white to its deepest amber (208, 116, 0).
        s32 fade = 3 * 255 - ink[0] - ink[1] - ink[2];
        for (s32 i = 0; i < 3; i++) {
            capInk[i] = 255 - (fade * (255 - sCapGlyphColors[kind][i]) + 220) / 441;
        }
        ink = capInk;
    }
    SET_GRAPH_NODE_LAYER(node->flags, LAYER_OPAQUE);
    gDPPipeSync(dl);
    gDPSetPrimColor(dl + 1, 0, 0, glyph_register(ink[0], shell[0]), glyph_register(ink[1], shell[1]),
                    glyph_register(ink[2], shell[2]), 255);
    gDPSetEnvColor(dl + 2, shell[0], shell[1], shell[2], 255);
    gSPDisplayList(dl + 3, galaxy_question_block_galaxy_question_block_mesh);
    gDPPipeSync(dl + 4);
    gDPSetPrimColor(dl + 5, 0, 0, 255, 255, 255, 255);
    gDPSetEnvColor(dl + 6, 255, 255, 255, 255);
    gSPEndDisplayList(dl + 7);
    return dl;
}
