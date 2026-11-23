#include <PR/ultratypes.h>

#include "area.h"
#include "camera.h"
#include "engine/colors.h"
#include "engine/math_util.h"
#include "engine/surface_collision.h"
#include "game_init.h"
#include "gfx_dimensions.h"
#include "main.h"
#include "memory.h"
#include "print.h"
#include "rendering_graph_node.h"
#include "object_helpers.h"
#include "object_list_processor.h"
#include "object_collision.h"
#include "interaction.h"
#include "mario_misc.h"
#include "shadow.h"
#include "sm64.h"
#include "game_init.h"
#include "puppyprint.h"
#include "debug_box.h"
#include "level_update.h"
#include "level_table.h"
#include "behavior_data.h"
#include "string.h"
#include "color_presets.h"
#include "emutest.h"

#include "config.h"
#include "config/config_world.h"

/**
 * This file contains the code that processes the scene graph for rendering.
 * The scene graph is responsible for drawing everything except the HUD / text boxes.
 * First the root of the scene graph is processed when geo_process_root
 * is called from level_script.c. The rest of the tree is traversed recursively
 * using the function geo_process_node_and_siblings, which switches over all
 * geo node types and calls a specialized function accordingly.
 * The types are defined in engine/graph_node.h
 *
 * The scene graph typically looks like:
 * - Root (viewport)
 *  - Master list
 *   - Ortho projection
 *    - Background (skybox)
 *  - Master list
 *   - Perspective
 *    - Camera
 *     - <area-specific display lists>
 *     - Object parent
 *      - <allocated object nodes>
 *  - Master list
 *   - Script node (Cannon overlay)
 *
 */

s16 gMatStackIndex = 0;
static Vp *sAreaViewport;
ALIGNED16 Mat4 gMatStack[32];
ALIGNED16 Mtx *gMatStackFixed[32];

enum AnimTranslation {
    ANIM_TRANSLATE_Y   = (1 << 1),
    ANIM_TRANSLATE_XZ  = (1 << 0) | (1 << 2),
    ANIM_ROTATION_ONLY = (1 << 3), // Root translation channels already consumed.
};

struct GeoAnimState {
    u8 translationAxes;
    u8 enabled;
    s16 frame;
    f32 translationMultiplier;
    const u16 *attribute;
    const s16 *data;
};

static struct GeoAnimState sAnim;

struct AllocOnlyPool *gDisplayListHeap;

/* Rendermode settings for cycle 1 for all 8 or 13 layers. */
struct RenderModeContainer renderModeTable_1Cycle[2] = { 
    [RENDER_NO_ZB] = { {
        [LAYER_FORCE] = G_RM_OPA_SURF,
        [LAYER_OPAQUE] = G_RM_AA_OPA_SURF,
        [LAYER_OPAQUE_INTER] = G_RM_AA_OPA_SURF,
        [LAYER_OPAQUE_DECAL] = G_RM_AA_OPA_SURF,
        [LAYER_ALPHA] = G_RM_AA_TEX_EDGE,
#if SILHOUETTE
        [LAYER_ALPHA_DECAL] = G_RM_AA_TEX_EDGE | ZMODE_DEC,
        [LAYER_SILHOUETTE_OPAQUE] = G_RM_AA_OPA_SURF,
        [LAYER_SILHOUETTE_ALPHA] = G_RM_AA_TEX_EDGE,
        [LAYER_OCCLUDE_SILHOUETTE_OPAQUE] = G_RM_AA_OPA_SURF,
        [LAYER_OCCLUDE_SILHOUETTE_ALPHA] = G_RM_AA_TEX_EDGE,
#endif
        [LAYER_TRANSPARENT_DECAL] = G_RM_AA_XLU_SURF,
        [LAYER_TRANSPARENT] = G_RM_AA_XLU_SURF,
        [LAYER_TRANSPARENT_INTER] = G_RM_AA_XLU_SURF,
    } },
    [RENDER_ZB] = { {
        [LAYER_FORCE] = G_RM_ZB_OPA_SURF,
        [LAYER_OPAQUE] = G_RM_AA_ZB_OPA_SURF,
        [LAYER_OPAQUE_INTER] = G_RM_AA_ZB_OPA_INTER,
        [LAYER_OPAQUE_DECAL] = G_RM_AA_ZB_OPA_DECAL,
        [LAYER_ALPHA] = G_RM_AA_ZB_TEX_EDGE,
#if SILHOUETTE
        [LAYER_ALPHA_DECAL] = G_RM_AA_ZB_TEX_EDGE | ZMODE_DEC,
        [LAYER_SILHOUETTE_OPAQUE] = G_RM_AA_ZB_OPA_SURF,
        [LAYER_SILHOUETTE_ALPHA] = G_RM_AA_ZB_TEX_EDGE,
        [LAYER_OCCLUDE_SILHOUETTE_OPAQUE] = G_RM_AA_ZB_OPA_SURF,
        [LAYER_OCCLUDE_SILHOUETTE_ALPHA] = G_RM_AA_ZB_TEX_EDGE,
#endif
        [LAYER_TRANSPARENT_DECAL] = G_RM_AA_ZB_XLU_DECAL,
        [LAYER_TRANSPARENT] = G_RM_AA_ZB_XLU_SURF,
        [LAYER_TRANSPARENT_INTER] = G_RM_AA_ZB_XLU_INTER,
    } } };

/* Rendermode settings for cycle 2 for all 13 layers. */
struct RenderModeContainer renderModeTable_2Cycle[2] = {
    [RENDER_NO_ZB] = { {
        [LAYER_FORCE] = G_RM_OPA_SURF2,
        [LAYER_OPAQUE] = G_RM_AA_OPA_SURF2,
        [LAYER_OPAQUE_INTER] = G_RM_AA_OPA_SURF2,
        [LAYER_OPAQUE_DECAL] = G_RM_AA_OPA_SURF2,
        [LAYER_ALPHA] = G_RM_AA_TEX_EDGE2,
#if SILHOUETTE
        [LAYER_ALPHA_DECAL] = G_RM_AA_TEX_EDGE2 | ZMODE_DEC,
        [LAYER_SILHOUETTE_OPAQUE] = G_RM_AA_OPA_SURF2,
        [LAYER_SILHOUETTE_ALPHA] = G_RM_AA_TEX_EDGE2,
        [LAYER_OCCLUDE_SILHOUETTE_OPAQUE] = G_RM_AA_OPA_SURF2,
        [LAYER_OCCLUDE_SILHOUETTE_ALPHA] = G_RM_AA_TEX_EDGE2,
#endif
        [LAYER_TRANSPARENT_DECAL] = G_RM_AA_XLU_SURF2,
        [LAYER_TRANSPARENT] = G_RM_AA_XLU_SURF2,
        [LAYER_TRANSPARENT_INTER] = G_RM_AA_XLU_SURF2,
    } },
    [RENDER_ZB] = { {
        [LAYER_FORCE] = G_RM_ZB_OPA_SURF2,
        [LAYER_OPAQUE] = G_RM_AA_ZB_OPA_SURF2,
        [LAYER_OPAQUE_INTER] = G_RM_AA_ZB_OPA_INTER2,
        [LAYER_OPAQUE_DECAL] = G_RM_AA_ZB_OPA_DECAL2,
        [LAYER_ALPHA] = G_RM_AA_ZB_TEX_EDGE2,
#if SILHOUETTE
        [LAYER_ALPHA_DECAL] = G_RM_AA_ZB_TEX_EDGE2 | ZMODE_DEC,
        [LAYER_SILHOUETTE_OPAQUE] = G_RM_AA_ZB_OPA_SURF2,
        [LAYER_SILHOUETTE_ALPHA] = G_RM_AA_ZB_TEX_EDGE2,
        [LAYER_OCCLUDE_SILHOUETTE_OPAQUE] = G_RM_AA_ZB_OPA_SURF2,
        [LAYER_OCCLUDE_SILHOUETTE_ALPHA] = G_RM_AA_ZB_TEX_EDGE2,
#endif
        [LAYER_TRANSPARENT_DECAL] = G_RM_AA_ZB_XLU_DECAL2,
        [LAYER_TRANSPARENT] = G_RM_AA_ZB_XLU_SURF2,
        [LAYER_TRANSPARENT_INTER] = G_RM_AA_ZB_XLU_INTER2,
    } } };

ALIGNED16 struct GraphNodeRoot *gCurGraphNodeRoot = NULL;
ALIGNED16 struct GraphNodeMasterList *gCurGraphNodeMasterList = NULL;
ALIGNED16 struct GraphNodePerspective *gCurGraphNodeCamFrustum = NULL;
ALIGNED16 struct GraphNodeCamera *gCurGraphNodeCamera = NULL;
ALIGNED16 struct GraphNodeObject *gCurGraphNodeObject = NULL;
static s16 sObjectMatrixIndex;
static const struct ZoneLight sNeutralLight = { .color = COLOR_RGB_WHITE };
const Color *gCurActorLight = sNeutralLight.color;
ALIGNED16 struct GraphNodeHeldObject *gCurGraphNodeHeldObject = NULL;
u16 gAreaUpdateCounter = 0;
LookAt* gCurLookAt;

#if SILHOUETTE
// AA_EN        Enable anti aliasing (not actually used for AA in this case).
// IM_RD        Enable reading coverage value.
// CLR_ON_CVG   Don't change the color unless coverage overflows. This helps prevent triangle overlap.
// CVG_DST_WRAP Wrap the coverage value on overflow.
// CVG_X_ALPHA  Coverage and alpha will be multiplied and both will be the same. This makes texture alpha work (eg. Wing Cap wings).
// FORCE_BL     Force Blending.
#define SIL_CVG_THRESHOLD    0x3F // 32..255, 63 seems to give best results
#define SCHWA (AA_EN | IM_RD | CLR_ON_CVG | CVG_DST_WRAP | CVG_X_ALPHA | FORCE_BL)
static const Gfx dl_silhouette_begin[] = {
    gsDPPipeSync(),
    // Set the render mode for the silhouette so that it gets its color and alpha from the fog register.
    gsDPSetRenderMode((SCHWA | GBL_c1(G_BL_CLR_FOG, G_BL_A_FOG, G_BL_CLR_MEM, G_BL_1MA)),
                      (SCHWA | GBL_c2(G_BL_CLR_FOG, G_BL_A_FOG, G_BL_CLR_MEM, G_BL_1MA))),
    // Set the silhouette's color & alpha.
    gsDPSetFogColor(0, 0, 0, SILHOUETTE),
    // Hacky way to prevent triangle overlap. 32..255. 63 seems to give best results.
    gsDPSetEnvColor(0, 0, 0, 0x3F),
    gsSPEndDisplayList(),
};

static const Gfx dl_silhouette_end[] = {
    gsDPPipeSync(),
    gsDPSetFogColor(  0,   0,   0, 255), // Reset fog color & alpha
    gsDPSetEnvColor(255, 255, 255, 255), // Reset env color & alpha
    gsSPEndDisplayList(),
};
#undef SCHWA
#endif

struct RenderPhase {
    u8 startLayer;
    u8 endLayer;
};

static struct RenderPhase sRenderPhases[] = {
#if SILHOUETTE
    [RENDER_PHASE_ZEX_BEFORE_SILHOUETTE]   = {
        .startLayer = LAYER_FIRST,
        .endLayer   = LAYER_LAST_BEFORE_SILHOUETTE,
    },

    [RENDER_PHASE_ZEX_SILHOUETTE]          = {
        .startLayer = LAYER_SILHOUETTE_FIRST,
        .endLayer   = LAYER_SILHOUETTE_LAST,
    },

    [RENDER_PHASE_ZEX_NON_SILHOUETTE]      = {
        .startLayer = LAYER_SILHOUETTE_FIRST,
        .endLayer   = LAYER_SILHOUETTE_LAST,
    },

    [RENDER_PHASE_ZEX_OCCLUDE_SILHOUETTE]  = {
        .startLayer = LAYER_OCCLUDE_SILHOUETTE_FIRST,
        .endLayer   = LAYER_OCCLUDE_SILHOUETTE_LAST,
    },

    [RENDER_PHASE_ZEX_AFTER_SILHOUETTE]    = {
        .startLayer = LAYER_NON_ZB_FIRST,
        .endLayer   = LAYER_LAST,
    },
#else
    [RENDER_PHASE_ZEX_ALL]                 = {
        .startLayer = LAYER_FIRST,
        .endLayer   = LAYER_LAST,
    },
#endif
};

extern const Gfx init_rsp[];

#define UPPER_FIXED(x) ((int)((unsigned int)((x) * 0x10000) >> 16))
#define LOWER_FIXED(x) ((int)((unsigned int)((x) * 0x10000) & 0xFFFF))

// Fixed-point identity matrix with the inverse of world scale
Mtx identityMatrixWorldScale = {{
    {UPPER_FIXED(1.0f / WORLD_SCALE) << 16, 0x00000000,
     UPPER_FIXED(1.0f / WORLD_SCALE) <<  0, 0x00000000},
    {0x00000000,                            UPPER_FIXED(1.0f / WORLD_SCALE) << 16,
     0x00000000,                            UPPER_FIXED(1.0f)               <<  0},
    {LOWER_FIXED(1.0f / WORLD_SCALE) << 16, 0x00000000,
     LOWER_FIXED(1.0f / WORLD_SCALE) <<  0, 0x00000000},
    {0x00000000,                            LOWER_FIXED(1.0f / WORLD_SCALE) << 16,
     0x00000000,                            LOWER_FIXED(1.0f)               <<  0}
}};

struct DisplayListDraw {
    Mtx *transform;
    const void *displayList;
    union {
        const Color *actorLight;
        RGBA32 envColor;
    };
};

// A run owns one material. Its first packet points to its last so adding draws
// to an earlier opaque run never moves the intervening runs.
struct DisplayListBatch {
    struct DisplayListBatch *next;
    struct DisplayListBatch *lastPacket;
    const struct GeoMaterial *material;
    u16 count, capacity;
    struct DisplayListDraw draws[];
};

static Gfx *geo_emit_layer(Gfx *head, struct DisplayListBatch *packet, UNUSED s32 silhouette) {
    const Color *light = sNeutralLight.color;
    const struct GeoMaterial *material = NULL;
    RGBA32 envColor = COLOR_RGBA32_WHITE;

    for (; packet; packet = packet->next) {
        if (material && material != packet->material) {
            gSPDisplayList(head++, material->end);
            material = NULL;
        }
        struct DisplayListDraw *end = packet->draws + packet->count;
        for (struct DisplayListDraw *draw = packet->draws; draw < end; draw++) {
            if (packet->material) {
                if (!material || envColor != draw->envColor) {
                    envColor = draw->envColor;
                    gDPPipeSync(head++);
                    gDPSetColor(head++, G_SETENVCOLOR, envColor);
                }
                light = NULL;
            } else if (light != draw->actorLight) {
                light = draw->actorLight;
                gDPPipeSync(head++);
                gDPSetEnvColor(head++, light[0], light[1], light[2], 255);
            }
            gSPMatrix(head++, VIRTUAL_TO_PHYSICAL(draw->transform), G_MTX_MODELVIEW | G_MTX_LOAD | G_MTX_NOPUSH);
#if SILHOUETTE
            if (silhouette) gSPDisplayList(head++, dl_silhouette_begin);
#endif
            if (packet->material && !material) {
                material = packet->material;
                gSPDisplayList(head++, material->begin);
            }
            gSPDisplayList(head++, draw->displayList);
#if SILHOUETTE
            if (silhouette) {
                if (material) {
                    gSPDisplayList(head++, material->end);
                    material = NULL;
                }
                gSPDisplayList(head++, dl_silhouette_end);
            }
#endif
        }
    }
    if (material) gSPDisplayList(head++, material->end);
    if (light != sNeutralLight.color) {
        gDPPipeSync(head++);
        gDPSetEnvColor(head++, 255, 255, 255, 255);
    }
    return head;
}

// Emit each layer in order, replaying the silhouette layers when enabled.
void geo_process_master_list_sub(struct GraphNodeMasterList *node) {
    s32 zBuffer = (node->node.flags & GRAPH_RENDER_Z_BUFFER) != 0;
    s32 phaseCount = zBuffer ? RENDER_PHASE_END : 1;
    Gfx *head = gDisplayListHead;

#ifdef F3DEX_GBI_2
    gSPLookAt(head++, VIRTUAL_TO_PHYSICAL(gCurLookAt));
#endif
    for (s32 phase = RENDER_PHASE_FIRST; phase < phaseCount; phase++) {
        s32 first = LAYER_FORCE, last = LAYER_TRANSPARENT;
        if (zBuffer) {
            first = sRenderPhases[phase].startLayer;
            last = sRenderPhases[phase].endLayer;
            gDPPipeSync(head++);
            gSPSetGeometryMode(head++, G_ZBUFFER);
        }
        for (s32 layer = first; layer <= last; layer++) {
            struct DisplayListBatch *packet = node->layers[layer].head;
            // Preserve the render mode inherited by code following the master list.
            if (!packet && !(phase == phaseCount - 1 && layer == last)) continue;
            u32 mode1 = renderModeTable_1Cycle[zBuffer].modes[layer];
            u32 mode2 = renderModeTable_2Cycle[zBuffer].modes[layer];
#if SILHOUETTE && !defined(DISABLE_AA)
            if (phase == RENDER_PHASE_NON_SILHOUETTE) {
                mode1 &= ~IM_RD;
                mode2 &= ~IM_RD;
            }
#endif
            gDPSetRenderMode(head++, mode1, mode2);
#if SILHOUETTE
            head = geo_emit_layer(head, packet, phase == RENDER_PHASE_SILHOUETTE);
#else
            head = geo_emit_layer(head, packet, FALSE);
#endif
        }
    }
    if (zBuffer) {
        gDPPipeSync(head++);
        gSPClearGeometryMode(head++, G_ZBUFFER);
#ifdef VISUAL_DEBUG
        gSPMatrix(head++, &identityMatrixWorldScale, G_MTX_MODELVIEW | G_MTX_LOAD | G_MTX_NOPUSH);
        if (surfaceView) visual_surface_loop(&head);
        render_debug_boxes(&head);
#endif
    }
    gDisplayListHead = head;
}

// A transform-only joint needs a float matrix for its children. Produce its RSP
// matrix only when geometry uses this stack level, and share it across draws.
static Mtx *geo_get_fixed_matrix(void) {
    Mtx *mtx = gMatStackFixed[gMatStackIndex];
    if (!mtx) {
        mtx = alloc_display_list(sizeof(*mtx));
        mtxf_to_mtx(mtx, gMatStack[gMatStackIndex]);
        gMatStackFixed[gMatStackIndex] = mtx;
    }
    return mtx;
}

static struct DisplayListDraw *geo_queue_display_list(const void *displayList, s32 layer,
                                                      const struct GeoMaterial *material) {
#if SILHOUETTE
    if (gCurGraphNodeObject != NULL) {
        if (gCurGraphNodeObject->node.flags & GRAPH_RENDER_SILHOUETTE) {
            switch (layer) {
                case LAYER_OPAQUE: layer = LAYER_SILHOUETTE_OPAQUE; break;
                case LAYER_ALPHA:  layer = LAYER_SILHOUETTE_ALPHA;  break;
            }
        }
        if (gCurGraphNodeObject->node.flags & GRAPH_RENDER_OCCLUDE_SILHOUETTE) {
            switch (layer) {
                case LAYER_OPAQUE: layer = LAYER_OCCLUDE_SILHOUETTE_OPAQUE; break;
                case LAYER_ALPHA:  layer = LAYER_OCCLUDE_SILHOUETTE_ALPHA;  break;
            }
        }
    }
#endif
    if (!gCurGraphNodeMasterList) return NULL;
    struct DisplayListLayer *queue = &gCurGraphNodeMasterList->layers[layer];
    struct DisplayListBatch *run = queue->lastRun;
    if (run && run->material != material) {
        run = NULL;
        if (material && (gCurGraphNodeMasterList->node.flags & GRAPH_RENDER_Z_BUFFER)
            && (layer == LAYER_ALPHA || layer == LAYER_OPAQUE
                || layer == LAYER_OCCLUDE_SILHOUETTE_ALPHA || layer == LAYER_OCCLUDE_SILHOUETTE_OPAQUE)) {
            run = queue->head;
            while (run && run->material != material) run = run->lastPacket->next;
        }
    }

    struct DisplayListBatch *packet = run ? run->lastPacket : NULL;
    if (!packet || packet->count == packet->capacity) {
        // Most layers have a few draws. Larger continuations amortize the allocation
        // and leave the inner emission loop reading adjacent 12-byte records.
        u32 capacity = run ? 12 : 4;
        struct DisplayListBatch *next = alloc_only_pool_alloc(gDisplayListHeap,
            sizeof(*next) + capacity * sizeof(next->draws[0]));
        if (!next) return NULL;
        next->material = material;
        next->count = 0;
        next->capacity = capacity;
        if (run) {
            next->next = packet->next;
            packet->next = next;
            run->lastPacket = next;
        } else {
            next->next = NULL;
            next->lastPacket = next;
            if (queue->lastRun) queue->lastRun->lastPacket->next = next;
            else queue->head = next;
            queue->lastRun = next;
        }
        packet = next;
    }
    struct DisplayListDraw *draw = &packet->draws[packet->count++];
    draw->transform = geo_get_fixed_matrix();
    draw->displayList = displayList;
    return draw;
}

void geo_append_material(const Gfx *displayList, s32 layer, const struct GeoMaterial *material, RGBA32 envColor) {
    struct DisplayListDraw *draw = geo_queue_display_list(displayList, layer, material);
    if (draw) draw->envColor = envColor;
}

static void geo_append_display_list(const void *displayList, s32 layer, const Color *actorLight) {
    struct DisplayListDraw *draw = geo_queue_display_list(displayList, layer, NULL);
    if (draw) draw->actorLight = actorLight;
}

static void push_mat_stack(void) {
    gMatStackFixed[++gMatStackIndex] = NULL;
}

static void geo_process_transformed_node(struct GraphNodeDisplayList *node) {
    push_mat_stack();
    if (node->displayList != NULL) {
        geo_append_display_list(node->displayList, GET_GRAPH_NODE_LAYER(node->node.flags), gCurActorLight);
    }
    if (node->node.children != NULL) {
        geo_process_node_and_siblings(node->node.children);
    }
    gMatStackIndex--;
}

/**
 * Process the master list node.
 */
void geo_process_master_list(struct GraphNodeMasterList *node) {
    if (gCurGraphNodeMasterList == NULL && node->node.children != NULL) {
        gCurGraphNodeMasterList = node;
        bzero(node->layers, sizeof(node->layers));
        geo_process_node_and_siblings(node->node.children);
        geo_process_master_list_sub(gCurGraphNodeMasterList);
        gCurGraphNodeMasterList = NULL;
    }
}

/**
 * Process an orthographic projection node.
 */
 void geo_process_ortho_projection(struct GraphNodeOrthoProjection *node) {
    if (node->node.children != NULL) {
        Mtx *mtx = alloc_display_list(sizeof(*mtx));
        f32 scale = node->scale / 2.0f;
        f32 left = (gCurGraphNodeRoot->x - gCurGraphNodeRoot->width) * scale;
        f32 right = (gCurGraphNodeRoot->x + gCurGraphNodeRoot->width) * scale;
        f32 top = (gCurGraphNodeRoot->y - gCurGraphNodeRoot->height) * scale;
        f32 bottom = (gCurGraphNodeRoot->y + gCurGraphNodeRoot->height) * scale;

        guOrtho(mtx, left, right, bottom, top, -2.0f, 2.0f, 1.0f);
        gSPPerspNormalize(gDisplayListHead++, 0xFFFF);
        gSPMatrix(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(mtx), G_MTX_PROJECTION | G_MTX_LOAD | G_MTX_NOPUSH);

        geo_process_node_and_siblings(node->node.children);
    }
}

/**
 * Process a perspective projection node.
 */
void geo_process_perspective(struct GraphNodePerspective *node) {
    if (node->fnNode.func != NULL) {
        node->fnNode.func(GEO_CONTEXT_RENDER, &node->fnNode.node, gMatStack[gMatStackIndex]);
    }
    if (node->fnNode.node.children != NULL) {
        u16 perspNorm;
        Mtx *mtx = alloc_display_list(sizeof(*mtx));
        f32 aspect = 4.0f / 3.0f;
#ifdef WIDE
        if (gConfig.widescreen && gCurrLevelNum != LEVEL_UNKNOWN_1) {
            aspect = 16.0f / 9.0f;
        }
#endif

        // Allow one degree for projection rounding at the screen edges.
        f32 vHalfFov = DEGREES(node->fov * 0.5f + 1.0f);
        node->halfFovHorizontal = tans(vHalfFov * aspect);
        node->sphereSlope[1] = tans(vHalfFov);
        node->sphereSlope[0] = aspect * node->sphereSlope[1];
        for (s32 i = 0; i < 2; i++) {
            node->sphereExtent[i] = sqrtf(1.f + sqr(node->sphereSlope[i]));
        }

        // With low fovs, coordinate overflow can occur more easily. This slightly reduces precision only while zoomed in.
        f32 scale = node->fov < 28.0f ? remap(MAX(node->fov, 15), 15, 28, 0.5f, 1.0f): 1.0f;
        guPerspective(mtx, &perspNorm, node->fov, aspect, node->near / WORLD_SCALE, node->far / WORLD_SCALE, scale);

        gSPPerspNormalize(gDisplayListHead++, perspNorm);

        gSPMatrix(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(mtx), G_MTX_PROJECTION | G_MTX_LOAD | G_MTX_NOPUSH);

        gCurGraphNodeCamFrustum = node;
        geo_process_node_and_siblings(node->fnNode.node.children);
        gCurGraphNodeCamFrustum = NULL;
    }
}

f32 get_dist_from_camera(const Vec3f pos) {
    return -((gCameraTransform[0][2] * pos[0])
           + (gCameraTransform[1][2] * pos[1])
           + (gCameraTransform[2][2] * pos[2])
           +  gCameraTransform[3][2]);
}

/**
 * Process a level of detail node. From the current transformation matrix,
 * the perpendicular distance to the camera is extracted and the children
 * of this node are only processed if that distance is within the render
 * range of this node.
 */
void geo_process_level_of_detail(struct GraphNodeLevelOfDetail *node) {
#ifdef AUTO_LOD
    f32 distanceFromCam = (gEmulator & EMU_CONSOLE) ? get_dist_from_camera(gMatStack[gMatStackIndex][3]) : 50.0f;
#else
    f32 distanceFromCam = get_dist_from_camera(gMatStack[gMatStackIndex][3]);
#endif

    if ((f32)node->minDistance <= distanceFromCam
        && distanceFromCam < (f32)node->maxDistance
        && node->node.children != 0) {
        geo_process_node_and_siblings(node->node.children);
    }
}

static void geo_process_node(struct GraphNode *node);

// A switch renders exactly one child from its circular sibling list.
void geo_process_switch(struct GraphNodeSwitchCase *node) {
    struct GraphNode *selectedChild = node->fnNode.node.children;
    s32 i;

    if (node->fnNode.func != NULL) {
        node->fnNode.func(GEO_CONTEXT_RENDER, &node->fnNode.node, gMatStack[gMatStackIndex]);
    }
    for (i = 0; selectedChild != NULL && node->selectedCase > i; i++) {
        selectedChild = selectedChild->next;
    }
    if (selectedChild != NULL) {
        geo_process_node(selectedChild);
    }
}

Mat4 gCameraTransform;
static Vec3f sHorizonRight, sHorizonUp;
static const f32 *sCameraVertical;

Lights1 defaultLight = gdSPDefLights1(
    0x3F, 0x3F, 0x3F, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00
);

Vec3f globalLightDirection = { 0x28, 0x28, 0x28 };

void setup_global_light() {
    Lights1* curLight = (Lights1*)alloc_display_list(sizeof(Lights1));
    bcopy(&defaultLight, curLight, sizeof(Lights1));

#ifdef WORLDSPACE_LIGHTING
    curLight->l->l.dir[0] = (s8)(globalLightDirection[0]);
    curLight->l->l.dir[1] = (s8)(globalLightDirection[1]);
    curLight->l->l.dir[2] = (s8)(globalLightDirection[2]);
#else
    Vec3f transformedLightDirection;
    linear_mtxf_transpose_mul_vec3f(gCameraTransform, transformedLightDirection, globalLightDirection);
    curLight->l->l.dir[0] = (s8)(transformedLightDirection[0]);
    curLight->l->l.dir[1] = (s8)(transformedLightDirection[1]);
    curLight->l->l.dir[2] = (s8)(transformedLightDirection[2]);
#endif

    gSPSetLights1(gDisplayListHead++, (*curLight));
}

Mat4 gSkyboxTransform;

static void draw_sky_model(const Gfx *model, const Quat *rotation, const Vec3f pos, f32 scale, Mat4 transform) {
    Mtx *matrix = alloc_display_list(sizeof(*matrix));
    mtxf_from_quat(transform, rotation, pos);
    for (s32 axis = 0; axis < 3; axis++) vec3_scale(transform[axis], scale);
    mtxf_to_mtx(matrix, transform);
    gSPMatrix(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(matrix), G_MTX_MODELVIEW | G_MTX_LOAD | G_MTX_NOPUSH);
    gSPDisplayList(gDisplayListHead++, model);
}

static void draw_planet_sky(const struct Area *area, const Vec3f eye) {
    const struct PlanetSystem *active = area->planet;
    const Gfx *skybox = area->zone ? area->zone->skybox : NULL;
    Quat inverse = { -active->rotation.x, -active->rotation.y, -active->rotation.z, active->rotation.w };
    Vp *sky = NULL;
    f32 horizon = MIN(gCurGraphNodeCamFrustum->far * 0.75f, 16000.0f);
    if (skybox) {
        // Express the galaxy-space eye in local axes. Bound the lag so even a faraway system stays inside the shell.
        Vec3f offset;
        vec3i_to_vec3f(offset, active->origin);
        quat_rotate_vec3f(offset, &inverse, offset);
        vec3_add(offset, eye);
        f32 parallax = 64.0f / (16384.0f + vec3_mag(offset));
        vec3_scale(offset, parallax);
        vec3_diff(offset, eye, offset);

        gDPPipeSync(gDisplayListHead++);
        gSPClearGeometryMode(gDisplayListHead++, G_ZBUFFER);
        gDPSetRenderMode(gDisplayListHead++, G_RM_OPA_SURF, G_RM_OPA_SURF2);
        draw_sky_model(skybox, &inverse, offset, 0.5f, gSkyboxTransform);
    }
    for (const struct PlanetSystem *other = active->skyGroup ? gPlanetSystems : NULL; other; other = other->next) {
        if (other == active || other->skyGroup != active->skyGroup || !other->distantModel) continue;
        if (!sky) {
            // Reserve the far end of the depth buffer for scenery behind the playable system.
            sky = alloc_display_list(2 * sizeof(Vp));
            sky[0] = sky[1] = *sAreaViewport;
            s16 range = sAreaViewport->vp.vscale[2];
            s16 skyRange = range / 8;
            sky[0].vp.vscale[2] = skyRange;
            sky[0].vp.vtrans[2] += range - skyRange;
            sky[1].vp.vscale[2] -= skyRange + 1;
            sky[1].vp.vtrans[2] -= skyRange + 1;
            gSPViewport(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(&sky[0]));
            gDPPipeSync(gDisplayListHead++);
            gSPSetGeometryMode(gDisplayListHead++, G_ZBUFFER);
            gDPSetRenderMode(gDisplayListHead++, G_RM_AA_ZB_OPA_SURF, G_RM_AA_ZB_OPA_SURF2);
        }

        Vec3f offset;
        for (s32 axis = 0; axis < 3; axis++) {
            offset[axis] = (s64) other->origin[axis] - active->origin[axis];
        }
        quat_rotate_vec3f(offset, &inverse, offset);
        vec3_sub(offset, eye);
        // Move and scale together about the eye to preserve the apparent size and parallax.
        f32 scale = horizon / (horizon + vec3_mag(offset));
        vec3_scale(offset, scale);
        vec3_add(offset, eye);
        Quat rotation;
        quat_mul(&rotation, &inverse, &other->rotation);
        Mat4 transform;
        draw_sky_model(other->distantModel, &rotation, offset, scale, transform);
    }
    if (sky) {
        gSPViewport(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(&sky[1]));
    }
    if (sky || skybox) {
        gSPMatrix(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(geo_get_fixed_matrix()), G_MTX_MODELVIEW | G_MTX_LOAD | G_MTX_NOPUSH);
    }
}

#define NO_CULLING_EMULATOR_WHITELIST (EMU_PROJECT64 | EMU_PARALLEL_LAUNCHER | EMU_MUPEN)
enum { OCCLUSION_COLS = 14, OCCLUSION_ROWS = 10 };

static struct OcclusionView {
    Vec3f eye, right, up, forward;
    Vec2f step, scale;
    f32 near, far;
} sOcclusionView;

static struct OcclusionRay {
    struct Surface *blocker;
    f32 depth;
    u32 view;
    u16 frame;
} sOcclusionRays[OCCLUSION_ROWS + 1][OCCLUSION_COLS + 1];
static u32 sOcclusionViewId;
static u16 sOcclusionFrame;
static s32 sOcclusionRaysLeft;

void geo_reset_occlusion(void) {
    if (ACTOR_OCCLUSION_CULLING) {
        bzero(sOcclusionRays, sizeof(sOcclusionRays));
        sOcclusionViewId = 0;
    }
}

static void geo_update_occlusion_view(struct GraphNodeCamera *camera) {
    struct GraphNodePerspective *f = gCurGraphNodeCamFrustum;
    struct OcclusionView view;
    vec3_copy(view.eye, camera->pos);
    f32 s = sins(camera->rollScreen), c = coss(camera->rollScreen);
    for (s32 i = 0; i < 3; i++) {
        view.right[i] = c * gCameraTransform[i][0] - s * gCameraTransform[i][1];
        view.up[i] = s * gCameraTransform[i][0] + c * gCameraTransform[i][1];
        view.forward[i] = -gCameraTransform[i][2];
    }
    view.step[0] = (2.f / OCCLUSION_COLS) * f->sphereSlope[0];
    view.step[1] = (2.f / OCCLUSION_ROWS) * f->sphereSlope[1];
    view.near = f->near + 1.f;
    view.far = f->far * 1.0625f;
    // The sphere padding below covers subpixel jitter about the cached view.
    Vec3f shift, turn, tilt;
    vec3_diff(shift, view.eye, sOcclusionView.eye);
    vec3_diff(turn, view.right, sOcclusionView.right);
    vec3_diff(tilt, view.up, sOcclusionView.up);
    f32 travelSq = vec3_sumsq(shift), turnSq = MAX(vec3_sumsq(turn), vec3_sumsq(tilt));
    if (!sOcclusionViewId || sOcclusionFrame != gAreaUpdateCounter) {
        sOcclusionFrame = gAreaUpdateCounter;
        // Fill in the remaining rays as the camera settles. A fast pan gets a smaller budget.
        sOcclusionRaysLeft = travelSq < 64.f && turnSq < .0001f ? 12 : 5;
    }
    if (sOcclusionViewId && view.near == sOcclusionView.near && view.far == sOcclusionView.far
        && view.step[0] == sOcclusionView.step[0] && view.step[1] == sOcclusionView.step[1]
        && travelSq < 1.f && turnSq < .000001f) return;
    view.scale[0] = 1.f / view.step[0];
    view.scale[1] = 1.f / view.step[1];
    sOcclusionView = view;
    sOcclusionViewId++;
}

// All actors share these screen-space rays. Reuse a clear ray briefly while the camera moves.
static f32 geo_occlusion_depth(s32 x, s32 y) {
    struct OcclusionRay *sample = &sOcclusionRays[y][x];
    struct OcclusionView *view = &sOcclusionView;
    if (sample->view == sOcclusionViewId) return sample->depth;
    if (!sample->blocker && (!sOcclusionRaysLeft
        || (sample->view && (u16)(gAreaUpdateCounter - sample->frame) < 8))) return view->far;
    f32 u = (x - 0.5f * OCCLUSION_COLS) * view->step[0];
    f32 v = (y - 0.5f * OCCLUSION_ROWS) * view->step[1];
    Vec3f ray;
    for (s32 i = 0; i < 3; i++) ray[i] = view->forward[i] + u * view->right[i] + v * view->up[i];
    sample->depth = collision_occlusion_depth(view->eye, ray, view->near, view->far, &sample->blocker, &sOcclusionRaysLeft);
    if (sample->depth < 0.f) {
        sample->view = 0;
        return view->far;
    }
    sample->view = sOcclusionViewId;
    sample->frame = gAreaUpdateCounter;
    return sample->depth;
}

s32 geo_sphere_is_occluded(const Vec3f center, f32 radius) {
    if (!ACTOR_OCCLUSION_CULLING || !sOcclusionViewId || !gCurGraphNodeCamera || !gCurGraphNodeCamFrustum
        || !gCurGraphNodeMasterList || !(gCurGraphNodeMasterList->node.flags & GRAPH_RENDER_Z_BUFFER)
        || gCurGraphNodeObject == &gMirrorMario || gCurGraphNodeHeldObject) return FALSE;
#if SILHOUETTE
    if (gCurGraphNodeObject && (gCurGraphNodeObject->node.flags & GRAPH_RENDER_SILHOUETTE)) return FALSE;
#endif
    struct OcclusionView *view = &sOcclusionView;
    Vec3f to;
    vec3_diff(to, center, view->eye);
    f32 z = vec3_dot(to, view->forward);
    if (z - radius <= view->near) return FALSE;
    radius += 2.f + .003f * z;
    f32 xy[2] = { vec3_dot(to, view->right), vec3_dot(to, view->up) };
    f32 invZ = 1.f / z;
    s32 lo[2], hi[2];
    for (s32 axis = 0; axis < 2; axis++) {
        s32 cells = axis ? OCCLUSION_ROWS : OCCLUSION_COLS;
        f32 scale = invZ * view->scale[axis];
        f32 mid = 0.5f * cells + xy[axis] * scale;
        f32 extent = radius * gCurGraphNodeCamFrustum->sphereExtent[axis] * scale;
#ifndef CULLING_ON_EMULATOR
        if ((gEmulator & NO_CULLING_EMULATOR_WHITELIST) && (mid - extent < 0.f || mid + extent > cells)) return FALSE;
#endif
        if (mid + extent < 0.f || mid - extent > cells) return TRUE;
        // Round out to enclose the visible silhouette, including on a diagonal wall edge.
        lo[axis] = (s32)MAX(0.f, mid - extent);
        hi[axis] = cells - (s32)MAX(0.f, cells - (mid + extent));
    }
    // The surface of the sphere recedes from its nearest point toward the silhouette.
    f32 edgeDepth = z - 0.75f * radius;
    return geo_occlusion_depth((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2) < z - radius
        && geo_occlusion_depth(lo[0], lo[1]) < edgeDepth && geo_occlusion_depth(hi[0], lo[1]) < edgeDepth
        && geo_occlusion_depth(lo[0], hi[1]) < edgeDepth && geo_occlusion_depth(hi[0], hi[1]) < edgeDepth;
}

void geo_process_camera(struct GraphNodeCamera *node) {
    Mtx *viewMtx = alloc_display_list(sizeof(Mtx));

    if (node->fnNode.func != NULL) {
        node->fnNode.func(GEO_CONTEXT_RENDER, &node->fnNode.node, gMatStack[gMatStackIndex]);
    }
    if (node->rollScreen) {
        Mtx *rollMtx = alloc_display_list(sizeof(*rollMtx));
        mtxf_rotate_xy(rollMtx, node->rollScreen);
        gSPMatrix(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(rollMtx), G_MTX_PROJECTION | G_MTX_MUL | G_MTX_NOPUSH);
    }

    mtxf_lookat(gCameraTransform, node->pos, node->focus, node->up);
    if (ACTOR_OCCLUSION_CULLING && gCurGraphNodeCamFrustum) geo_update_occlusion_view(node);

    // Measure sprite roll in a level view, then carry that roll into the pitched view.
    sCameraVertical = node->fnNode.func == geo_camera_main ? node->config.camera->frame[1] : node->up;
    Vec3f back = { gCameraTransform[0][2], gCameraTransform[1][2], gCameraTransform[2][2] };
    vec3_cross(sHorizonRight, sCameraVertical, back);
    if (vec3_sumsq(sHorizonRight) > NEAR_ZERO) {
        vec3_normalize(sHorizonRight);
        vec3_cross(sHorizonUp, back, sHorizonRight);
    } else {
        sCameraVertical = NULL;
    }

    // Calculate the lookAt
#ifdef F3DEX_GBI_2
    // @bug This is where the LookAt values should be calculated but aren't.
    // As a result, environment mapping is broken on Fast3DEX2 without the
    // changes below.
    Mat4* cameraMatrix = &gCameraTransform;
    /**
    * HackerSM64 2.1: Now uses the correct "up" vector for the guLookAtReflect call in geo_process_master_list_sub.
    * It was originally sideways in vanilla, with vanilla's environment map textures sideways to accommodate, but those
    * textures are now rotated automatically on extraction to allow for this to be fixed.
    */
    gCurLookAt->l[0].l.dir[0] = (s8)(127.0f * (*cameraMatrix)[0][0]);
    gCurLookAt->l[0].l.dir[1] = (s8)(127.0f * (*cameraMatrix)[1][0]);
    gCurLookAt->l[0].l.dir[2] = (s8)(127.0f * (*cameraMatrix)[2][0]);
    gCurLookAt->l[1].l.dir[0] = (s8)(127.0f * -(*cameraMatrix)[0][1]);
    gCurLookAt->l[1].l.dir[1] = (s8)(127.0f * -(*cameraMatrix)[1][1]);
    gCurLookAt->l[1].l.dir[2] = (s8)(127.0f * -(*cameraMatrix)[2][1]);
#endif // F3DEX_GBI_2

#if WORLD_SCALE > 1
    // Make a copy of the view matrix and scale its translation based on WORLD_SCALE
    Mat4 scaledCamera;
    mtxf_copy(scaledCamera, gCameraTransform);
    for (int i = 0; i < 3; i++) {
        scaledCamera[3][i] /= WORLD_SCALE;
    }

    // Convert the scaled matrix to fixed-point and integrate it into the projection matrix stack
    guMtxF2L(scaledCamera, viewMtx);
#else
    guMtxF2L(gCameraTransform, viewMtx);
#endif
    gSPMatrix(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(viewMtx), G_MTX_PROJECTION | G_MTX_MUL | G_MTX_NOPUSH);
    setup_global_light();
    if (gCurrentArea && gCurrentArea->planet && gCurGraphNodeCamFrustum) {
        draw_planet_sky(gCurrentArea, node->pos);
    }

    if (node->fnNode.node.children != 0) {
        gCurGraphNodeCamera = node;
        node->matrixPtr = &gCameraTransform;
        geo_process_node_and_siblings(node->fnNode.node.children);
        gCurGraphNodeCamera = NULL;
    }
}

void geo_process_translation_rotation(struct GraphNodeTranslationRotation *node) {
    Vec3f translation;

    vec3s_to_vec3f(translation, node->translation);
    mtxf_rotate_zxy_and_translate_and_mul(node->rotation, translation, gMatStack[gMatStackIndex + 1], gMatStack[gMatStackIndex]);

    geo_process_transformed_node((struct GraphNodeDisplayList *) node);
}

void geo_process_translation(struct GraphNodeTranslation *node) {
    Vec3f translation;

    vec3s_to_vec3f(translation, node->translation);
    mtxf_rotate_zxy_and_translate_and_mul(gVec3sZero, translation, gMatStack[gMatStackIndex + 1], gMatStack[gMatStackIndex]);

    geo_process_transformed_node((struct GraphNodeDisplayList *) node);
}

void geo_process_rotation(struct GraphNodeRotation *node) {
    mtxf_rotate_zxy_and_translate_and_mul(node->rotation, gVec3fZero, gMatStack[gMatStackIndex + 1], gMatStack[gMatStackIndex]);

    geo_process_transformed_node((struct GraphNodeDisplayList *) node);
}

void geo_process_scale(struct GraphNodeScale *node) {
    Vec3f scaleVec;

    vec3f_set(scaleVec, node->scale, node->scale, node->scale);
    mtxf_scale_vec3f(gMatStack[gMatStackIndex + 1], gMatStack[gMatStackIndex], scaleVec);

    geo_process_transformed_node((struct GraphNodeDisplayList *) node);
}

void geo_process_billboard(struct GraphNodeBillboard *node) {
    Vec3f translation, axis;
    f32 *up = NULL;
    Vec3f scale = { 1.0f, 1.0f, 1.0f };

    vec3s_to_vec3f(translation, node->translation);
    if (translation[0] || translation[1] || translation[2]) {
        linear_mtxf_mul_vec3f(gMatStack[gMatStackIndex], translation, translation);
    }
    if (gCurGraphNodeHeldObject != NULL) {
        vec3f_copy(scale, gCurGraphNodeHeldObject->objNode->header.gfx.scale);
    } else if (gCurGraphNodeObject != NULL) {
        vec3f_copy(scale, gCurGraphNodeObject->scale);
    }

    if (node->axis[0] || node->axis[1] || node->axis[2]) {
        linear_mtxf_mul_vec3(gMatStack[gMatStackIndex], axis, node->axis);
        if (!node->isCylindrical && sCameraVertical != NULL) {
            f32 x = vec3_dot(axis, sHorizonRight);
            f32 y = vec3_dot(axis, sCameraVertical);
            if (sqr(x) + sqr(y) <= NEAR_ZERO * vec3_sumsq(axis)) {
                // A wall facing the level view head-on still has a horizontal sprite.
                x = axis[0] * gCameraTransform[0][2] + axis[1] * gCameraTransform[1][2] + axis[2] * gCameraTransform[2][2];
            }
            for (s32 i = 0; i < 3; i++) axis[i] = x * sHorizonRight[i] + y * sHorizonUp[i];
        }
        up = axis;
    }
    mtxf_billboard_generic(gMatStack[gMatStackIndex + 1], gMatStack[gMatStackIndex], up, translation, scale, node->isCylindrical);

    geo_process_transformed_node((struct GraphNodeDisplayList *) node);
}

/**
 * Process a display list node. It draws a display list without first pushing
 * a transformation on the stack, so all transformations are inherited from the
 * parent node. It processes its children if it has them.
 */
void geo_process_display_list(struct GraphNodeDisplayList *node) {
    if (node->displayList) {
        s32 layer = GET_GRAPH_NODE_LAYER(node->node.flags);
        if (node->material) {
            geo_append_material(node->displayList, layer, node->material, COLORRGB1_TO_RGBA32(gCurActorLight));
        } else {
            geo_append_display_list(node->displayList, layer, gCurActorLight);
        }
    }
    if (node->node.children) geo_process_node_and_siblings(node->node.children);
}

/**
 * Process a generated list. Instead of storing a pointer to a display list,
 * the list is generated on the fly by a function.
 */
void geo_process_generated_list(struct GraphNodeGenerated *node) {
    if (node->fnNode.func != NULL) {
        Gfx *list = node->fnNode.func(GEO_CONTEXT_RENDER, &node->fnNode.node, (struct AllocOnlyPool *) gMatStack[gMatStackIndex]);

        if (list != NULL) {
            geo_append_display_list((void *) VIRTUAL_TO_PHYSICAL(list), GET_GRAPH_NODE_LAYER(node->fnNode.node.flags), gCurActorLight);
        }
    }
    if (node->fnNode.node.children != NULL) {
        geo_process_node_and_siblings(node->fnNode.node.children);
    }
}

/**
 * Process a background node. Tries to retrieve a background display list from
 * the function of the node. If that function is null or returns null, a black
 * rectangle is drawn instead.
 */
void geo_process_background(struct GraphNodeBackground *node) {
    Gfx *list = NULL;

    if (node->fnNode.func != NULL) {
        list = node->fnNode.func(GEO_CONTEXT_RENDER, &node->fnNode.node,
                                 (struct AllocOnlyPool *) gMatStack[gMatStackIndex]);
    }
    if (list != NULL) {
        geo_append_display_list((void *) VIRTUAL_TO_PHYSICAL(list), GET_GRAPH_NODE_LAYER(node->fnNode.node.flags), sNeutralLight.color);
    } else if (gCurGraphNodeMasterList != NULL) {
#ifndef F3DEX_GBI_2E
        Gfx *gfxStart = alloc_display_list(sizeof(Gfx) * 7);
#else
        Gfx *gfxStart = alloc_display_list(sizeof(Gfx) * 8);
#endif
        Gfx *gfx = gfxStart;

        gDPPipeSync(gfx++);
        gDPSetCycleType(gfx++, G_CYC_FILL);
        gDPSetFillColor(gfx++, node->background);
        gDPFillRectangle(gfx++, GFX_DIMENSIONS_RECT_FROM_LEFT_EDGE(0), gBorderHeight,
        GFX_DIMENSIONS_RECT_FROM_RIGHT_EDGE(0) - 1, SCREEN_HEIGHT - gBorderHeight - 1);
        gDPPipeSync(gfx++);
        gDPSetCycleType(gfx++, G_CYC_1CYCLE);
        gSPEndDisplayList(gfx++);

        geo_append_display_list((void *) VIRTUAL_TO_PHYSICAL(gfxStart), LAYER_FORCE, sNeutralLight.color);
    }
    if (node->fnNode.node.children != NULL) {
        geo_process_node_and_siblings(node->fnNode.node.children);
    }
}

/**
 * Render an animated part. The current animation state is not part of the node
 * but set in global variables. If an animated part is skipped, everything afterwards desyncs.
 */
void geo_process_animated_part(struct GraphNodeAnimatedPart *node) {
    Vec3s rotation = { 0, 0, 0 };
    Vec3f translation = { node->translation[0], node->translation[1], node->translation[2] };

    const u16 *attribute = sAnim.attribute;
    if (attribute) {
        if (sAnim.translationAxes != ANIM_ROTATION_ONLY) {
            for (s32 axis = 0; axis < 3; axis++) {
                if (sAnim.translationAxes & (1 << axis)) {
                    translation[axis] += animation_value(sAnim.data, attribute + 2 * axis, sAnim.frame)
                                       * sAnim.translationMultiplier;
                }
            }
            attribute += 6;
            sAnim.translationAxes = ANIM_ROTATION_ONLY;
        }
        for (s32 axis = 0; axis < 3; axis++) {
            rotation[axis] = animation_value(sAnim.data, attribute + 2 * axis, sAnim.frame);
        }
        sAnim.attribute = attribute + 6;
    }

    mtxf_rotate_xyz_and_translate_and_mul(rotation, translation, gMatStack[gMatStackIndex + 1], gMatStack[gMatStackIndex]);

    geo_process_transformed_node((struct GraphNodeDisplayList *) node);
}

/**
 * Initialize the animation-related global variables for the currently drawn
 * object's animation.
 */
static void geo_set_animation_globals(struct GraphNodeObject *object, s32 visible) {
    struct AnimInfo *node = &object->animInfo;
    struct Animation *anim = node->curAnim;

    if (object->node.flags & GRAPH_RENDER_HAS_ANIMATION) {
        node->animFrame = geo_update_animation_frame(node, &node->animFrameAccelAssist);
    }
    node->animTimer = gAreaUpdateCounter;
    if (!visible) return;
    if (anim->flags & ANIM_FLAG_HOR_TRANS) {
        sAnim.translationAxes = ANIM_TRANSLATE_Y;
    } else if (anim->flags & ANIM_FLAG_VERT_TRANS) {
        sAnim.translationAxes = ANIM_TRANSLATE_XZ;
    } else if (anim->flags & ANIM_FLAG_NO_TRANS) {
        sAnim.translationAxes = 0;
    } else {
        sAnim.translationAxes = ANIM_TRANSLATE_XZ | ANIM_TRANSLATE_Y;
    }

    sAnim.frame = node->animFrame;
    sAnim.enabled = (anim->flags & ANIM_FLAG_DISABLED) == 0;
    sAnim.attribute = segmented_to_virtual((void *) anim->index);
    sAnim.data = segmented_to_virtual((void *) anim->values);

    if (anim->animYTransDivisor == 0) {
        sAnim.translationMultiplier = 1.0f;
    } else {
        sAnim.translationMultiplier = (f32) node->animYTrans / (f32) anim->animYTransDivisor;
    }
}

/**
 * Process a shadow node. Renders a shadow under an object offset by the
 * translation of the first animated component and rotated according to
 * the floor below it.
 */
void geo_process_shadow(struct GraphNodeShadow *node) {
#ifndef DISABLE_SHADOWS
    if (gCurGraphNodeCamera != NULL && gCurGraphNodeObject != NULL) {
        s32 mirrored = gCurGraphNodeObject == &gMirrorMario;
        struct Object *obj = gCurGraphNodeHeldObject != NULL ? gCurGraphNodeHeldObject->objNode
                           : mirrored ? gMarioState->marioObj : gCurGraphNodeObjectNode;
        Mat4 *transform = &gMatStack[gMatStackIndex];
        Vec3f pos;
        vec3_copy(pos, (*transform)[3]);

        if (sAnim.attribute && sAnim.enabled && (sAnim.translationAxes & ANIM_TRANSLATE_XZ)) {
            f32 x = animation_value(sAnim.data, sAnim.attribute, sAnim.frame);
            f32 z = animation_value(sAnim.data, sAnim.attribute + 4, sAnim.frame);
            if (x != 0.0f || z != 0.0f) {
                struct GraphNode *child = node->node.children;
                f32 scale = sAnim.translationMultiplier;
                if (child != NULL && child->type == GRAPH_NODE_TYPE_SCALE) scale *= ((struct GraphNodeScale *) child)->scale;
                for (s32 i = 0; i < 3; i++) pos[i] += scale * (x * (*transform)[0][i] + z * (*transform)[2][i]);
            }
        }

        // The mirror has no collision geometry of its own. Reflect the real shadow with the model.
        if (mirrored) pos[0] = 2.0f * CASTLE_MIRROR_X - pos[0];
        Mat4 *shadow = &gMatStack[gMatStackIndex + 1];
        s32 opacity = create_shadow(obj, node, pos, *shadow);
        if (opacity) {
            static const struct GeoMaterial circle = { dl_shadow_circle, dl_shadow_end };
            static const struct GeoMaterial square = { dl_shadow_square, dl_shadow_end };
            s32 round = node->shadowType == SHADOW_CIRCLE || node->shadowType == SHADOW_CIRCLE_FIXED;
            if (mirrored) {
                for (s32 i = 0; i < 3; i++) (*shadow)[i][0] = -(*shadow)[i][0];
                (*shadow)[3][0] = 2.0f * CASTLE_MIRROR_X - (*shadow)[3][0];
            }
            push_mat_stack();
            geo_append_material(dl_shadow_quad, LAYER_TRANSPARENT, round ? &circle : &square, 0xFFFFFF00 | opacity);
            gMatStackIndex--;
        }
    }
#endif
    if (node->node.children != NULL) {
        geo_process_node_and_siblings(node->node.children);
    }
}

static s32 obj_is_in_view(struct GraphNodeObject *node) {
    struct GraphNode *geo = node->sharedChild;
    struct GraphNodePerspective *frustum = gCurGraphNodeCamFrustum;
    f32 depth = -node->cameraToObject[2];
    f32 radius = DEFAULT_CULLING_RADIUS;
    s32 sphere = FALSE;
    f32 near = 100.f, far = 20000.f;

    if (geo && geo->type == GRAPH_NODE_TYPE_CULLING_RADIUS) {
        struct GraphNodeCullingRadius *bounds = (struct GraphNodeCullingRadius *) geo;
        if (bounds->cullingRadius < 0) return TRUE;
        radius = bounds->cullingRadius + ABS(bounds->yOffset);
        sphere = bounds->cullingFlags & (GEO_CULL_SPHERE | GEO_FRUSTUM_SPHERE);
        if (sphere) {
            // The local bound doesn't cover attachments or scale inherited from a parent.
            if (node->node.children || (node->transformFlags & GRAPH_OBJ_PARENT)) return TRUE;
            radius *= max_3f(absf(node->scale[0]), absf(node->scale[1]), absf(node->scale[2]));
            // Some microcodes omit near clipping. Allow slack at the fixed-point far plane.
            near = 0.f;
            far = frustum->far * 1.0625f;
        }
    }

    if (depth < near - radius || depth > far + radius) return FALSE;
#ifndef CULLING_ON_EMULATOR
    if (gEmulator & NO_CULLING_EMULATOR_WHITELIST) return TRUE;
#endif
    f32 x = node->cameraToObject[0], y = node->cameraToObject[1];
    if (sphere) {
        s16 roll = gCurGraphNodeCamera ? gCurGraphNodeCamera->rollScreen : 0;
        if (roll) {
            f32 s = sins(roll), c = coss(roll);
            f32 screenX = x * c - y * s;
            y = x * s + y * c;
            x = screenX;
        }
        // The side-plane normal has length sqrt(1 + slope^2) in camera space.
        return absf(x) <= depth * frustum->sphereSlope[0] + radius * frustum->sphereExtent[0]
            && absf(y) <= depth * frustum->sphereSlope[1] + radius * frustum->sphereExtent[1];
    }
#ifdef VERTICAL_CULLING
    if (y < -depth * frustum->sphereSlope[1] - radius) return FALSE;
#endif
    return absf(x) <= depth * frustum->halfFovHorizontal + radius;
}

static s32 geo_model_is_occluded(struct GraphNodeCullingRadius *bounds) {
    struct GraphNodeObject *obj = gCurGraphNodeObject;
    if (!obj || gMatStackIndex != sObjectMatrixIndex || (obj->transformFlags & GRAPH_OBJ_PARENT)) return FALSE;
    Mat4 *world = &gMatStack[gMatStackIndex];
    Vec3f center;
    vec3_copy(center, (*world)[3]);
    if (bounds->yOffset) {
        for (s32 i = 0; i < 3; i++) center[i] += (*world)[1][i] * bounds->yOffset;
    }
    f32 radius = bounds->cullingRadius * max_3f(absf(obj->scale[0]), absf(obj->scale[1]), absf(obj->scale[2])) + 1.f;
    return geo_sphere_is_occluded(center, radius);
}

static void geo_process_culling_radius(struct GraphNodeCullingRadius *bounds) {
    if (!bounds->node.children) return;
    if (ACTOR_OCCLUSION_CULLING && (bounds->cullingFlags & GEO_CULL_SPHERE) && geo_model_is_occluded(bounds)) return;
    geo_process_node_and_siblings(bounds->node.children);
}

#ifdef VISUAL_DEBUG
static void visualise_object_hitbox(struct Object *obj) {
    Vec3f center, bounds;
    if (obj->oIntangibleTimer == -1) {
        vec3_set(bounds, 30, 30, 30);
        debug_box_color(COLOR_RGBA32_DEBUG_POSITION);
        debug_box(&obj->oPosVec, bounds, DEBUG_SHAPE_BOX);
        return;
    }
    debug_box_color(obj->oInteractType & (INTERACT_WARP | INTERACT_WARP_DOOR)
                    ? COLOR_RGBA32_DEBUG_WARP : COLOR_RGBA32_DEBUG_HITBOX);
    vec3_set(bounds, obj->hitboxRadius, obj->hitboxRadius, obj->hitboxRadius);
    if (obj->interactionHalfHeight > 0.0f) {
        Vec3f up;
        obj_hitbox_up(obj, up);
        obj_sphere_center(obj, &obj->oPosVec, obj_trigger_bottom(obj), center);
        bounds[1] = 2.0f * obj->interactionHalfHeight;
        debug_cylinder(center, bounds, up);
    } else {
        obj_sphere_center(obj, &obj->oPosVec, obj->hitboxOffset, center);
        debug_box(center, bounds, DEBUG_SHAPE_SPHERE);
    }
    if (obj->hurtboxRadius > 0.0f) {
        debug_box_color(COLOR_RGBA32_DEBUG_HURTBOX);
        obj_sphere_center(obj, &obj->oPosVec, obj->hurtboxOffset, center);
        vec3_set(bounds, obj->hurtboxRadius, obj->hurtboxRadius, obj->hurtboxRadius);
        debug_box(center, bounds, DEBUG_SHAPE_SPHERE);
    }
}
#endif

static void geo_process_actor_model(struct Object *obj, struct GraphNode *model) {
    const Color *previous = gCurActorLight;
    if (gCurrentArea && gCurrentArea->lights && !(obj->oFlags & OBJ_FLAG_IGNORE_LIGHT_ZONES)) {
        Vec3f pos;
        vec3_copy(pos, gMatStack[gMatStackIndex][3]);
        if (gCurGraphNodeObject == &gMirrorMario) pos[0] = 2.f * CASTLE_MIRROR_X - pos[0];
        const struct ZoneLight *zone = area_light_at(pos);
        if (!zone) zone = &sNeutralLight;
        const Color *target = (obj->oFlags & OBJ_FLAG_USE_STRONG_LIGHT) && zone->strongColor[3]
                            ? zone->strongColor : zone->color;
        if (obj->lightZone != zone) {
            obj->lightFramesLeft = obj->lightZone ? zone->transitionFrames : 0;
            if (!obj->lightFramesLeft) vec3_copy(obj->lightColor, target);
            obj->lightZone = zone;
            obj->lightTimer = gAreaUpdateCounter - 1;
        }
        if (obj->lightFramesLeft && obj->lightTimer != gAreaUpdateCounter) {
            u16 elapsed = (u16)(gAreaUpdateCounter - obj->lightTimer);
            s32 step = MIN(elapsed, obj->lightFramesLeft);
            for (s32 i = 0; i < 3; i++) {
                obj->lightColor[i] += (target[i] - obj->lightColor[i]) * step / obj->lightFramesLeft;
            }
            obj->lightFramesLeft -= step;
            obj->lightTimer = gAreaUpdateCounter;
        }
    } else {
        vec3_copy(obj->lightColor, sNeutralLight.color);
        obj->lightZone = NULL;
    }
    gCurActorLight = obj->lightColor;
    geo_process_node_and_siblings(model);
    gCurActorLight = previous;
}

static Mtx *geo_build_object_pose(struct GraphNodeObject *node, Mat4 world) {
    s32 index = node->restPoseIndex;
    if (!index || (node->transformFlags & GRAPH_OBJ_DYNAMIC_POSE) || !gCurrentArea->restPoses) {
        obj_build_gfx_transform(node, world);
        return NULL;
    }

    // Capture after spawn setup. The rest matrix stays immutable for queued RSP tasks.
    struct ObjectRestPose *pose = &gCurrentArea->restPoses[ABS(index) - 1];
    if (index < 0) {
        obj_build_gfx_transform(node, pose->world);
        mtxf_to_mtx(&pose->fixed, pose->world);
        node->restPoseIndex = -index;
    }
    mtxf_copy(world, pose->world);
    return &pose->fixed;
}

void geo_process_object(struct GraphNodeObject *node) {
    if (node->areaIndex != gCurGraphNodeRoot->areaIndex) return;

    s32 invisible = node->node.flags & GRAPH_RENDER_INVISIBLE;
    s32 parented = node->transformFlags & GRAPH_OBJ_PARENT;
    s32 billboard = !parented && !node->rotation && (node->node.flags & GRAPH_RENDER_BILLBOARD);
    Mat4 *transform = &gMatStack[gMatStackIndex + 1];
    const f32 *pos = node->pos;
    if (!invisible && parented) {
        // Only the composed parent transform gives the object's world position.
        obj_build_gfx_transform(node, *transform);
        pos = (*transform)[3];
    } else if (!invisible && billboard) {
        vec3_sum((*transform)[3], node->pos, gMatStack[gMatStackIndex][3]);
        pos = (*transform)[3];
    }
    // Sound and animation timers also follow objects outside the frustum.
    linear_mtxf_mul_vec3f_and_translate(gCameraTransform, node->cameraToObject, pos);
    s32 visible = !invisible && (node->sharedChild || node->node.children) && obj_is_in_view(node);
    if (node->animInfo.curAnim) geo_set_animation_globals(node, visible);
    if (visible) {
        Mtx *fixed = NULL;
        if (billboard) {
            mtxf_billboard(*transform, gMatStack[gMatStackIndex], node->pos, node->scale);
            if (node->transformFlags & GRAPH_OBJ_BILLBOARD_ROLL) {
                f32 sine = sins(node->angle[2]), cosine = coss(node->angle[2]);
                for (s32 i = 0; i < 3; i++) {
                    f32 right = gCameraTransform[i][0], up = gCameraTransform[i][1];
                    (*transform)[0][i] = node->scale[0] * (cosine * right + sine * up);
                    (*transform)[1][i] = node->scale[1] * (cosine * up - sine * right);
                }
            }
        } else if (!parented) {
            fixed = geo_build_object_pose(node, *transform);
        }
        gMatStackFixed[++gMatStackIndex] = fixed;

        if (node->sharedChild != NULL) {
            struct GraphNodeObject *previousObject = gCurGraphNodeObject;
            s16 previousMatrixIndex = sObjectMatrixIndex;
#ifdef VISUAL_DEBUG
            if (hitboxView && node != &gMirrorMario) visualise_object_hitbox((struct Object *) node);
#endif
            gCurGraphNodeObject = node;
            sObjectMatrixIndex = gMatStackIndex;
            node->sharedChild->parent = &node->node;
            struct Object *obj = node == &gMirrorMario ? gMarioState->marioObj : (struct Object *) node;
            geo_process_actor_model(obj, node->sharedChild);
            node->sharedChild->parent = NULL;
            sObjectMatrixIndex = previousMatrixIndex;
            gCurGraphNodeObject = previousObject;
        }
        if (node->node.children != NULL) {
            geo_process_node_and_siblings(node->node.children);
        }
        gMatStackIndex--;
    }
    sAnim.attribute = NULL;
}

/**
 * Process an object parent node. Temporarily assigns itself as the parent of
 * the subtree rooted at 'sharedChild' and processes the subtree, after which the
 * actual children are be processed. (in practice they are null though)
 */
void geo_process_object_parent(struct GraphNodeObjectParent *node) {
    if (node->sharedChild != NULL) {
        node->sharedChild->parent = (struct GraphNode *) node;
        geo_process_node_and_siblings(node->sharedChild);
        node->sharedChild->parent = NULL;
    }
    if (node->node.children != NULL) {
        geo_process_node_and_siblings(node->node.children);
    }
}

/**
 * Process a held object node.
 */
void geo_process_held_object(struct GraphNodeHeldObject *node) {
    Vec3f translation;

    if (node->fnNode.func != NULL) {
        node->fnNode.func(GEO_CONTEXT_RENDER, &node->fnNode.node, gMatStack[gMatStackIndex]);
    }
    if (node->objNode != NULL && node->objNode->header.gfx.sharedChild != NULL) {
        vec3_scale_dest(translation, node->translation, 0.25f);

        // Use the holder's orientation and the animated hand's position.
        Mat4 *held = &gMatStack[gMatStackIndex + 1];
        mtxf_scale_vec3f(*held, gMatStack[sObjectMatrixIndex], node->objNode->header.gfx.scale);
        linear_mtxf_mul_vec3(gMatStack[sObjectMatrixIndex], (*held)[3], translation);
        vec3_add((*held)[3], gMatStack[gMatStackIndex][3]);

        if (node->fnNode.func != NULL) {
            node->fnNode.func(GEO_CONTEXT_HELD_OBJ, &node->fnNode.node, (struct AllocOnlyPool *) gMatStack[gMatStackIndex + 1]);
        }

        push_mat_stack();
        struct GeoAnimState savedAnim = sAnim;
        sAnim.attribute = NULL;
        gCurGraphNodeHeldObject = (void *) node;
        if (node->objNode->header.gfx.animInfo.curAnim != NULL) {
            geo_set_animation_globals(&node->objNode->header.gfx, TRUE);
        }

        geo_process_actor_model(node->objNode, node->objNode->header.gfx.sharedChild);
        gCurGraphNodeHeldObject = NULL;
        sAnim = savedAnim;
        gMatStackIndex--;
    }

    if (node->fnNode.node.children != NULL) {
        geo_process_node_and_siblings(node->fnNode.node.children);
    }
}

/**
 * Processes the children of the given GraphNode if it has any
 */
void geo_try_process_children(struct GraphNode *node) {
    if (node->children != NULL) {
        geo_process_node_and_siblings(node->children);
    }
}

typedef void (*GeoProcessFunc)(struct GraphNode *);

// See enum 'GraphNodeTypes' in 'graph_node.h'.
static GeoProcessFunc GeoProcessJumpTable[] = {
    [GRAPH_NODE_TYPE_ORTHO_PROJECTION    ] = (GeoProcessFunc) geo_process_ortho_projection,
    [GRAPH_NODE_TYPE_PERSPECTIVE         ] = (GeoProcessFunc) geo_process_perspective,
    [GRAPH_NODE_TYPE_MASTER_LIST         ] = (GeoProcessFunc) geo_process_master_list,
    [GRAPH_NODE_TYPE_LEVEL_OF_DETAIL     ] = (GeoProcessFunc) geo_process_level_of_detail,
    [GRAPH_NODE_TYPE_SWITCH_CASE         ] = (GeoProcessFunc) geo_process_switch,
    [GRAPH_NODE_TYPE_CAMERA              ] = (GeoProcessFunc) geo_process_camera,
    [GRAPH_NODE_TYPE_TRANSLATION_ROTATION] = (GeoProcessFunc) geo_process_translation_rotation,
    [GRAPH_NODE_TYPE_TRANSLATION         ] = (GeoProcessFunc) geo_process_translation,
    [GRAPH_NODE_TYPE_ROTATION            ] = (GeoProcessFunc) geo_process_rotation,
    [GRAPH_NODE_TYPE_OBJECT              ] = (GeoProcessFunc) geo_process_object,
    [GRAPH_NODE_TYPE_ANIMATED_PART       ] = (GeoProcessFunc) geo_process_animated_part,
    [GRAPH_NODE_TYPE_BILLBOARD           ] = (GeoProcessFunc) geo_process_billboard,
    [GRAPH_NODE_TYPE_DISPLAY_LIST        ] = (GeoProcessFunc) geo_process_display_list,
    [GRAPH_NODE_TYPE_SCALE               ] = (GeoProcessFunc) geo_process_scale,
    [GRAPH_NODE_TYPE_SHADOW              ] = (GeoProcessFunc) geo_process_shadow,
    [GRAPH_NODE_TYPE_OBJECT_PARENT       ] = (GeoProcessFunc) geo_process_object_parent,
    [GRAPH_NODE_TYPE_GENERATED_LIST      ] = (GeoProcessFunc) geo_process_generated_list,
    [GRAPH_NODE_TYPE_BACKGROUND          ] = (GeoProcessFunc) geo_process_background,
    [GRAPH_NODE_TYPE_HELD_OBJ            ] = (GeoProcessFunc) geo_process_held_object,
    [GRAPH_NODE_TYPE_CULLING_RADIUS      ] = (GeoProcessFunc) geo_process_culling_radius,
    [GRAPH_NODE_TYPE_ROOT                ] = (GeoProcessFunc) geo_try_process_children,
    [GRAPH_NODE_TYPE_START               ] = (GeoProcessFunc) geo_try_process_children,
};

static void geo_process_node(struct GraphNode *node) {
    if (!(node->flags & GRAPH_RENDER_ACTIVE)) return;
    if (node->flags & GRAPH_RENDER_CHILDREN_FIRST) {
        if (node->type == GRAPH_NODE_TYPE_SWITCH_CASE) {
            // Bypassing a switch skips its selector and visits only its first case.
            if (node->children) geo_process_node(node->children);
        } else {
            geo_try_process_children(node);
        }
    } else {
        GeoProcessJumpTable[node->type](node);
    }
}

void geo_process_node_and_siblings(struct GraphNode *firstNode) {
    struct GraphNode *node = firstNode;
    do {
        geo_process_node(node);
        node = node->next;
    } while (node != firstNode);
}

/**
 * Process a root node. This is the entry point for processing the scene graph.
 * The root node itself sets up the viewport, then all its children are processed
 * to set up the projection and draw display lists.
 */
void geo_process_root(struct GraphNodeRoot *node, Vp *b, Vp *c, s32 clearColor) {
    if (node->node.flags & GRAPH_RENDER_ACTIVE) {
        Vp *viewport = alloc_display_list(sizeof(*viewport));

        gDisplayListHeap = alloc_only_pool_init(main_pool_available() - sizeof(struct AllocOnlyPool), MEMORY_POOL_LEFT);
        gCurLookAt = (LookAt*)alloc_display_list(sizeof(LookAt));
        bzero(gCurLookAt, sizeof(LookAt));

        gMatStackIndex = 0;
        sAnim.attribute = NULL;
        vec3s_set(viewport->vp.vtrans, node->x * 4, node->y * 4, 511);
        vec3s_set(viewport->vp.vscale, node->width * 4, node->height * 4, 511);

        if (b != NULL) {
            clear_framebuffer(clearColor);
            make_viewport_clip_rect(b);
            *viewport = *b;
        }

        else if (c != NULL) {
            clear_framebuffer(clearColor);
            make_viewport_clip_rect(c);
        }

        mtxf_identity(gMatStack[gMatStackIndex]);
        gMatStackFixed[gMatStackIndex] = &identityMatrixWorldScale;
        gSPViewport(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(viewport));
        gSPMatrix(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(gMatStackFixed[gMatStackIndex]),
                  G_MTX_MODELVIEW | G_MTX_LOAD | G_MTX_NOPUSH);
        gCurGraphNodeRoot = node;
        sAreaViewport = viewport;
        if (node->node.children != NULL) {
            geo_process_node_and_siblings(node->node.children);
        }
        gCurGraphNodeRoot = NULL;
#ifdef VANILLA_DEBUG
        if (gShowDebugText) {
            print_text_fmt_int(180, 36, "MEM %d", gDisplayListHeap->totalSpace - gDisplayListHeap->usedSpace);
        }
#endif
        main_pool_free(gDisplayListHeap);
    }
}
