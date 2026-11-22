#include "game/shadow.h"
#include "actors/common1.h"

/* Wait.bpk sampled at 30 Hz. Blue and alpha stay at 255. */
static const u8 sIdleTint[30][2] = {
    {255,255}, {251,245}, {240,220}, {225,186}, {210,149}, {195,115},
    {184, 90}, {180, 80}, {184, 89}, {193,111}, {206,142}, {221,176},
    {236,210}, {247,237}, {254,253}, {254,253}, {247,237}, {236,210},
    {221,176}, {206,142}, {193,111}, {184, 89}, {180, 80}, {183, 88},
    {192,107}, {204,135}, {218,168}, {231,200}, {243,228}, {252,247},
};

/* Uniform object size, including the short overshoot at Wii tick three. */
static const f32 sRevealSize[7] = {
    .001f, .912616f, 1.013820f, .945672f, .991973f, .956347f, .987059f,
};

void bhv_sling_star_init(void) {
    if ((o->oBehParams & SLING_STAR_FROM_LUMA) && !(BPARAM3 & 1)) {
        f32 distance;
        struct Object *luma = cur_obj_find_nearest_object_with_behavior(bhvLuma, &distance);
        if (luma && distance < 240.f && luma->oLumaSlingStar == NULL) {
            luma->oLumaSlingStar = o;
            o->oAction = SLING_STAR_HIDDEN;
            cur_obj_hide();
        }
    }
}

enum { STAR_HALO_LIFETIME = 60 }; // 120 Wii ticks at 30 Hz.

void update_star_capture_halos(struct Object *star, s32 emit) {
    if (star->oStarHaloGoldLife > 0) star->oStarHaloGoldLife--;
    if (star->oStarHaloWhiteLife > 0) star->oStarHaloWhiteLife--;
    if (!emit) return;
    if (star->oStarHaloGoldLife == 0 && star->oStarHaloWhiteLife <= STAR_HALO_LIFETIME / 2) {
        star->oStarHaloGoldLife = STAR_HALO_LIFETIME;
    } else if (star->oStarHaloWhiteLife == 0 && star->oStarHaloGoldLife <= STAR_HALO_LIFETIME / 2) {
        star->oStarHaloWhiteLife = STAR_HALO_LIFETIME;
    }
}

// Galaxy tests its 300-unit binder against Mario's feet, body and head,
// including the wider contact cylinder used by MarioActor::cylinderPushCheck.
static s32 sling_star_in_reach(struct MarioState *m, const Vec3f offset, f32 distanceSq) {
    if (distanceSq >= sqr(300.f + 120.f)) return FALSE;
    f32 height = vec3_dot(offset, m->marioObj->gravityDir);
    f32 lateralSq = distanceSq - sqr(height);
    f32 top = m->action & ACT_FLAG_AIR ? 70.f : 60.f;
    if (height >= -300.f && height < 300.f + top && lateralSq < sqr(300.f + 55.f)) return TRUE;
    return lateralSq + sqr(MAX(absf(height) - MARIO_BODY_RADIUS, 0.f)) < sqr(300.f);
}

void bhv_sling_star_update(void) {
    struct MarioState *m = gMarioState;
    f32 push = 0.f;
    if (o->oAction == SLING_STAR_HIDDEN) return;
    if (o->oSlingStarShineTimer > 0) o->oSlingStarShineTimer--;
    switch (o->oAction) {
        case SLING_STAR_REVEAL:
            cur_obj_unhide();
            if (o->oTimer == 0) cur_obj_play_sound_2(SOUND_SLING_STAR_APPEAR);
            cur_obj_init_animation(SLING_STAR_ANIM_APPEAR);
            o->oAnimState = -1;
            if (o->oTimer < (s32)ARRAY_COUNT(sRevealSize)) {
                cur_obj_scale(sRevealSize[o->oTimer]);
            } else {
                cur_obj_scale(1.f);
                o->oAction = SLING_STAR_IDLE;
            }
            break;
        case SLING_STAR_IDLE:
        case SLING_STAR_RELEASED: {
            cur_obj_init_animation(SLING_STAR_ANIM_WAIT);
            o->oAnimState = o->oTimer % 30;
            u32 group = m->action & ACT_GROUP_MASK;
            if (group == ACT_GROUP_CUTSCENE || group == ACT_GROUP_AUTOMATIC || group == ACT_GROUP_SUBMERGED
                || (m->action & (ACT_FLAG_INTANGIBLE | ACT_FLAG_INVULNERABLE))) break;
            Vec3f center;
            obj_offset_up(m->marioObj, center, m->pos, MARIO_BODY_RADIUS);
            vec3_sub(center, &o->oPosVec);
            f32 distanceSq = vec3_sumsq(center);
            if (o->oAction == SLING_STAR_RELEASED
                && (group != ACT_GROUP_AIRBORNE || dist_between_objects_squared(o, m->marioObj) > sqr(350.f))) {
                o->oAction = SLING_STAR_IDLE;
            }
            if (!sling_star_in_reach(m, center, distanceSq)) break;
            o->oSlingStarShineTimer = 30;
            if (!(m->input & INPUT_B_PRESSED)
                && (group != ACT_GROUP_AIRBORNE || distanceSq >= sqr(240.f) || o->oAction == SLING_STAR_RELEASED)) break;
            // The capture spring runs at 60 Hz, including its initial velocity.
            obj_local_to_world(m->marioObj, &o->oVelVec, m->vel);
            f32 speed = vec3_mag(&o->oVelVec);
            vec3_scale(&o->oVelVec, speed > 80.f ? 40.f / speed : .5f);
            mario_stop_riding_and_holding(m);
            m->usedObj = o;
            set_mario_action(m, ACT_IN_SLING_STAR, m->input & INPUT_B_PRESSED);
            mario_set_forward_vel(m, 0.f);
            m->vel[1] = 0.f;
            o->oAction = SLING_STAR_CAPTURE;
            break;
        }
        case SLING_STAR_CAPTURE:
        case SLING_STAR_WINDUP:
            if (m->action != ACT_IN_SLING_STAR || m->usedObj != o) {
                o->oAction = SLING_STAR_COOLDOWN;
                break;
            }
            cur_obj_init_animation(SLING_STAR_ANIM_ACTIVE);
            if (o->oAction == SLING_STAR_CAPTURE) {
                o->oSlingStarShineTimer = 30;
                o->oAnimState = (o->oAnimState + 1) % 30;
            } else {
                o->oSlingStarShineTimer = 0;
                o->oAnimState = -1;
                push = .04f;
            }
            break;
        case SLING_STAR_COOLDOWN:
            o->oAnimState = o->oTimer % 30;
            if (o->oTimer >= 30) o->oAction = SLING_STAR_IDLE;
            break;
    }
    update_star_capture_halos(o, o->oSlingStarShineTimer > 0);
    if (o->oSlingStarShineTimer > 0) push = .008f;
    for (s32 tick = 0; tick < 2; tick++) {
        o->oSlingStarTurn += o->oSlingStarSpinSpeed;
        if (o->oSlingStarTurn >= 32768.f) o->oSlingStarTurn -= 65536.f;
        o->oSlingStarSpinSpeed = .95f * o->oSlingStarSpinSpeed + (32768.f / M_PI) * push;
    }
}

Gfx *geo_sling_star_turn(s32 context, struct GraphNode *node, UNUSED void *matrix) {
    if (context == GEO_CONTEXT_RENDER && gCurGraphNodeObject != NULL) {
        struct Object *obj = (struct Object *)gCurGraphNodeObject;
        struct GraphNodeRotation *turn = (struct GraphNodeRotation *)node->next;
        turn->rotation[1] = (s16)(s32)obj->oSlingStarTurn;
    }
    return NULL;
}

Gfx *geo_sling_star_two_sided_normals(s32 context, UNUSED struct GraphNode *node, void *matrix) {
    f32 (*m)[4] = matrix;
    if (context != GEO_CONTEXT_RENDER) return NULL;
    // Gravity's model matrix is in world space. The sheet has no Y thickness.
    Vec3f eye;
    vec3_diff(eye, gCurGraphNodeCamera->pos, m[3]);
    if (vec3_dot(m[1], eye) < 0.f) vec3_scale(m[1], -1.f);
    return NULL;
}

Gfx *geo_sling_star_draw(s32 context, struct GraphNode *node, void *matrix) {
    Gfx *dl;
    s32 frame;
    u8 red = 255, green = 255;
    (void)matrix;
    if (context != GEO_CONTEXT_RENDER || gCurGraphNodeObject == NULL) return NULL;
    dl = alloc_display_list(6 * sizeof(*dl));
    if (dl == NULL) return NULL;
    frame = ((struct Object *)gCurGraphNodeObject)->oAnimState;
    if (frame >= 0 && frame < 30) {
        red = sIdleTint[frame][0];
        green = sIdleTint[frame][1];
    }
    SET_GRAPH_NODE_LAYER(node->flags, LAYER_OPAQUE);
    gDPPipeSync(dl);
    gDPSetPrimColor(dl + 1, 0, 0, red, green, 255, 255);
    gSPDisplayList(dl + 2, sling_star_Ring_mesh_layer_1_with_revert);
    gDPPipeSync(dl + 3);
    gDPSetPrimColor(dl + 4, 0, 0, 255, 255, 255, 255);
    gSPEndDisplayList(dl + 5);
    return dl;
}

Gfx *geo_sling_star_shadow(s32 context, struct GraphNode *node, void *matrix) {
#ifndef DISABLE_SHADOWS
    if (context != GEO_CONTEXT_RENDER) return NULL;
    struct Object *star = gCurGraphNodeObjectNode;
    Mat4 projected;
    mtxf_copy(projected, matrix);
    Vec3f normal;
    f32 distance;
    if (!project_shadow(star, projected[3], normal, 1500.f, &distance)) return NULL;
    f32 dot = vec3_dot(normal, star->gravityDir);
    if (dot >= -0.01f) return NULL;
    // Project the animated ring's two in-plane axes onto the receiving surface.
    for (s32 axis = 0; axis <= 2; axis += 2) {
        f32 slope = vec3_dot(normal, projected[axis]) / dot;
        for (s32 i = 0; i < 3; i++) projected[axis][i] -= slope * star->gravityDir[i];
    }
    struct { Mtx transform; Gfx dl[4]; } *packet = alloc_display_list(sizeof(*packet));
    if (!packet) return NULL;
    mtxf_to_mtx(&packet->transform, projected);
    SET_GRAPH_NODE_LAYER(node->flags, LAYER_TRANSPARENT);
    Gfx *dl = packet->dl;
    gSPMatrix(dl++, VIRTUAL_TO_PHYSICAL(&packet->transform), G_MTX_MODELVIEW | G_MTX_LOAD | G_MTX_PUSH);
    gSPDisplayList(dl++, sling_star_shadow_mesh);
    gSPPopMatrix(dl++, G_MTX_MODELVIEW);
    gSPEndDisplayList(dl);
    return packet->dl;
#else
    return NULL;
#endif
}

Gfx *geo_star_capture_halos(s32 context, struct GraphNode *node, UNUSED void *matrix) {
    if (context != GEO_CONTEXT_RENDER) return NULL;
    struct Object *star = gCurGraphNodeObjectNode;
    if (!star->oStarHaloGoldLife && !star->oStarHaloWhiteLife) return NULL;
    struct { Vtx v[8]; Gfx dl[6]; } *packet = alloc_display_list(sizeof(*packet));
    if (!packet) return NULL;
    SET_GRAPH_NODE_LAYER(node->flags, LAYER_TRANSPARENT);
    Gfx *dl = packet->dl;
    gSPDisplayList(dl++, star_capture_halo_material);
    f32 scale = ((struct GraphNodeGenerated *)node)->parameter * .01f;
    for (s32 gold = 0; gold < 2; gold++) {
        s32 life = gold ? star->oStarHaloGoldLife : star->oStarHaloWhiteLife;
        if (life == 0) continue;
        f32 remaining = (f32)life / STAR_HALO_LIFETIME;
        f32 age = 1.f - remaining;
        s32 radius = round_float(240.f * scale * remaining);
        f32 peak = gold ? .5f : .7534f;
        s32 alpha = round_float((gold ? 82.f : 58.f) * MIN(age / peak, remaining / (1.f - peak)));
        Vtx *v = &packet->v[4 * gold];
        for (s32 j = 0; j < 4; j++) {
            make_vertex(v, j, j & 1 ? radius : -radius, j & 2 ? radius : -radius, 0,
                        j & 1 ? 4080 : -16, j & 2 ? 4080 : -16, 255, 255, gold ? 96 : 255, alpha);
        }
        gSPVertex(dl++, VIRTUAL_TO_PHYSICAL(v), 4, 0);
        gSP2Triangles(dl++, 0, 1, 2, 0, 2, 1, 3, 0);
    }
    gSPBranchList(dl, shooting_star_glow_end);
    return packet->dl;
}
