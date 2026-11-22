#include "game/memory.h"

Gfx *geo_draw_warp_pipe(s32 callContext, struct GraphNode *node, UNUSED void *context) {
    static Gfx *const meshes[] = {
        [PIPE_GREEN] = galaxy_warp_pipe_green_dl,
        [PIPE_ORANGE] = galaxy_warp_pipe_orange_dl,
        [PIPE_SKIRT] = warp_pipe_skirt_dl,
    };
    if (callContext != GEO_CONTEXT_RENDER) return NULL;
    struct { Gfx dl[6]; LookAt axes; } *draw = alloc_display_list(sizeof(*draw));
    if (draw == NULL) return NULL;
    SET_GRAPH_NODE_LAYER(node->flags, LAYER_OPAQUE);

    // The pipe's stock-SM64 reflection map puts screen up on S and screen right on T.
    draw->axes = (LookAt) { 0 };
    for (s32 i = 0; i < 3; i++) {
        draw->axes.l[0].l.dir[i] = round_float(127.f * gCameraTransform[i][1]);
        draw->axes.l[1].l.dir[i] = round_float(127.f * gCameraTransform[i][0]);
    }
    Gfx *dl = draw->dl;
    gSPLookAt(dl++, VIRTUAL_TO_PHYSICAL(&draw->axes));
    gSPDisplayList(dl++, meshes[((struct GraphNodeGenerated *)node)->parameter]);
#ifdef F3DEX_GBI_2
    gSPLookAt(dl++, VIRTUAL_TO_PHYSICAL(gCurLookAt));
#else
    static const LookAt stockLookAt = gdSPDefLookAt(0, 127, 0, 127, 0, 0);
    gSPLookAt(dl++, VIRTUAL_TO_PHYSICAL(&stockLookAt));
#endif
    gSPEndDisplayList(dl);
    return draw->dl;
}

// The radius parameter describes a patch of floor, including level-wide warps.
static void set_warp_trigger(f32 defaultRadius) {
    if (o->oTimer == 0) {
        u32 param = GET_BPARAM1(o->oBehParams);
        f32 radius = param == 0 ? defaultRadius : param == 0xFF ? 10000.0f : param * 10.0f;
        obj_set_interaction_volume(o, MAX(1.0f, radius - 28.0f), 0.0f, 50.0f);
    }
    o->oInteractStatus = INT_STATUS_NONE;
}

void bhv_warp_loop(void) {
    set_warp_trigger(50.0f);
}

void bhv_warp_pipe_init(void) {
    Vec3f base;
    vec3_copy(base, &o->oPosVec);
    obj_add_up(o, &o->oPosVec, -50.f);
    o->header.gfx.scale[1] = (WARP_PIPE_HEIGHT(o->oBehParams) + 50) / 100.f;
    load_object_static_model();
    vec3_copy(&o->oPosVec, base);
    o->header.gfx.scale[1] = 1.f;
    o->oGraphYOffset = GET_BPARAM4(o->oBehParams);
    obj_update_gfx_pos_and_angle(o);
}

void bhv_warp_pipe_loop(void) {
    if (gMarioState->floor && gMarioState->floor->object != o) o->oInteractStatus = INT_STATUS_NONE;
}

void bhv_fading_warp_loop(void) {
    set_warp_trigger(85.0f);
}
