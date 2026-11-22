#include <ultra64.h>
#include "sm64.h"
#include "engine/math_util.h"
#include "engine/surface_collision.h"
#include "game/emutest.h"
#include "game/game_init.h"
#include "game/geo_misc.h"
#include "game/main.h"
#include "game/memory.h"
#include "game/rendering_graph_node.h"
#include "levels/good_egg/header.h"

// Intersection of the two SunHalo mirror axes in the exported sky mesh.
static const Vec3f sSunCenter = { -2678.7f, -46.1f, -2854.3f };

static f32 sun_visibility(const Vec3f sun, s32 x, s32 y) {
    static u32 lastFrame;
    static Vec2s lastPixel;
    static f32 visibility;
    s32 consecutive = gGlobalTimer == lastFrame + 1;
    s32 px = lastPixel[0], py = lastPixel[1];
    lastFrame = gGlobalTimer;
    lastPixel[0] = x;
    lastPixel[1] = y;

    // DP completion posts this message. Until the next task is submitted, its Z image
    // and the previous frame's projected disc belong together, even during a camera pan.
    if (consecutive && gGfxVblankQueue.validCount && (gEmulator & EMU_CONSOLE)) {
        static const s8 taps[][2] = { {0, 0}, {-4, 0}, {4, 0}, {0, -4}, {0, 4} };
        const volatile u16 *z = OS_PHYSICAL_TO_K1(gPhysicalZBuffer);
        s32 clear = 0;
        for (u32 i = 0; i < ARRAY_COUNT(taps); i++) {
            x = px + taps[i][0];
            y = py + taps[i][1];
            if ((u32)x < SCREEN_WIDTH && y >= gBorderHeight && y < SCREEN_HEIGHT - gBorderHeight) {
                clear += z[y * SCREEN_WIDTH + x] == GPACK_ZDZ(G_MAXFBZ, 0);
            }
        }
        visibility = clear * (1.0f / ARRAY_COUNT(taps));
        return visibility;
    }

    // The first view, a late graphics task, and HLE plugins can all use the collision BVH.
    Vec3f ray;
    vec3_diff(ray, sun, gCurGraphNodeCamera->pos);
    vec3f_normalize(ray);
    f32 target = collision_raycast(gCurGraphNodeCamera->pos, ray, gCurGraphNodeCamFrustum->far,
                                   0, COLLISION_FLAG_TWO_SIDED, NULL) < 0.0f;
    visibility = consecutive ? approach_f32_symmetric(visibility, target, 0.5f) : target;
    return visibility;
}

// LensFlare.bck moves each joint linearly along the sun-to-screen-center axis.
// Travel is in half-diagonals. Radii are in pixels at 240 lines.
static const struct {
    f32 travel, radius;
    u8 s, t;
} sGhosts[] = {
    { 0.943f, 13.5f, 16, 0 }, { 1.372f, 3.0f, 24, 0 }, { 0.674f, 10.0f, 16, 8 },
    { 0.515f,  1.3f, 24, 0 }, { 0.252f, 2.3f, 16, 0 },
};

static Gfx *draw_reflections(Gfx *dl, Vtx *v, f32 dx, f32 dy, f32 falloff, u8 alpha) {
    // An octagonal annulus contains the circular rainbow band and skips the empty center.
    f32 cx = dx * 1.688f, cy = dy * 1.688f;
    f32 scale = 4.0f * falloff; // Quarter pixels.
    for (s32 i = 0; i < 8; i++) {
        f32 x = coss(i * 0x2000), y = sins(i * 0x2000);
        for (s32 j = 0; j < 2; j++) {
            f32 r = j ? 1.04f : 0.60f;
            make_vertex(v, 2*i + j, cx + x*r*scale*56, cy + y*r*scale*56, 0,
                        absf(x)*r*464, absf(y)*r*464, 255, 255, 255, alpha);
        }
    }
    gSPVertex(dl++, VIRTUAL_TO_PHYSICAL(v), 16, 0);
    gSPDisplayList(dl++, good_egg_flare_ring);
    v += 16;
    // The smaller ghosts merge into the white disc as their centers converge.
    alpha *= MIN(1.0f, (1.0f - falloff) * 8.0f);
    if (alpha == 0) return dl;
    for (u32 i = 0; i < ARRAY_COUNT(sGhosts); i++) {
        f32 r = sGhosts[i].radius * scale;
        if (r < 2.5f) continue; // Less than 1.25 pixels across.
        cx = dx * sGhosts[i].travel;
        cy = dy * sGhosts[i].travel;
        s16 s = sGhosts[i].s * 32, t = sGhosts[i].t * 32;
        make_vertex(v, 0, cx - r, cy - r, 0, s,       t,       255, 255, 255, alpha);
        make_vertex(v, 1, cx + r, cy - r, 0, s + 224, t,       255, 255, 255, alpha);
        make_vertex(v, 2, cx + r, cy + r, 0, s + 224, t + 224, 255, 255, 255, alpha);
        make_vertex(v, 3, cx - r, cy + r, 0, s,       t + 224, 255, 255, 255, alpha);
        gSPVertex(dl++, VIRTUAL_TO_PHYSICAL(v), 4, 0);
        gSP2Triangles(dl++, 0, 1, 2, 0, 0, 2, 3, 0);
        v += 4;
    }
    return dl;
}

Gfx *geo_good_egg_sun(s32 context, struct GraphNode *node, void *matrix) {
    if (context != GEO_CONTEXT_RENDER) return NULL;

    Vec3f sun, view;
    linear_mtxf_mul_vec3f_and_translate(gSkyboxTransform, sun, sSunCenter);
    linear_mtxf_mul_vec3f_and_translate(gCameraTransform, view, sun);
    f32 depth = -view[2];
    if (depth <= 1.0f) return NULL;

    f32 focal = SCREEN_CENTER_Y / tans(DEGREES(gCurGraphNodeCamFrustum->fov * 0.5f));
    f32 x = view[0] * focal / depth, y = view[1] * focal / depth;
    f32 halfWidth = SCREEN_CENTER_X;
#ifdef WIDE
    if (gConfig.widescreen) halfWidth = SCREEN_CENTER_Y * (16.0f / 9.0f);
#endif
    s16 roll = gCurGraphNodeCamera->rollScreen;
    f32 screenX = x * coss(roll) - y * sins(roll);
    f32 screenY = x * sins(roll) + y * coss(roll);
    f32 edgeX = halfWidth - absf(screenX);
    f32 edgeY = SCREEN_CENTER_Y - absf(screenY);
    f32 edge = MIN(edgeX, edgeY);
    if (edge <= -4.0f) return NULL;

    f32 visibility = sun_visibility(sun, SCREEN_CENTER_X + screenX * SCREEN_CENTER_X / halfWidth,
                                    SCREEN_CENTER_Y - screenY) * MIN(1.0f, (edge + 4.0f) / 8.0f);
    if (visibility == 0.0f) return NULL;
    f32 falloff = 1.0f - sqrtf((sqr(x) + sqr(y)) / (sqr(halfWidth) + sqr(SCREEN_CENTER_Y)));
    f32 glare = visibility * MIN(1.0f, 2.0f * falloff);
    if (glare < 1.0f / 145.0f) return NULL;

    struct {
        Mtx matrix;
        Vtx glow[8];
        Vtx reflections[16 + 4 * ARRAY_COUNT(sGhosts)];
        Gfx dl[36];
    } *frame = alloc_display_list(sizeof(*frame));
    if (frame == NULL) return NULL;

    Vec3f up;
    linear_mtxf_mul_vec3f(gCameraTransform, up, gSkyboxTransform[1]);
    // Keep the roll continuous when the sun crosses the exact center of the screen.
    s16 angle = atan2s(up[1], -up[0]) + (s16)(x * 40.0f + y * 16.0f);
    f32 c = coss(angle), s = sins(angle);
    f32 unit = depth / (4.0f * focal);
    Mat4 billboard;
    mtxf_billboard(billboard, matrix, sun, gVec3fOne);
    for (s32 i = 0; i < 3; i++) {
        f32 right = billboard[0][i], top = billboard[1][i];
        billboard[0][i] = unit * (right * c + top * s);
        billboard[1][i] = unit * (top * c - right * s);
    }
    mtxf_to_mtx(&frame->matrix, billboard);

    SET_GRAPH_NODE_LAYER(node->flags, LAYER_TRANSPARENT_INTER);
    Gfx *dl = frame->dl;
    gSPMatrix(dl++, VIRTUAL_TO_PHYSICAL(&frame->matrix), G_MTX_MODELVIEW | G_MTX_LOAD | G_MTX_NOPUSH);
    gDPPipeSync(dl++);
    gDPSetPrimColor(dl++, 0, 0, 255, 255, 255, (u8)(145 * glare));
    gSPDisplayList(dl++, good_egg_sun_rays);

    // One turn in 2,400 Wii ticks. Rotate the primary in UV space. The six-lobed
    // secondary moves twice as fast backwards inside that rotating texture.
    s16 turn = (gGlobalTimer % 1200) * 0x10000 / 1200;
    for (s32 i = 0; i < 8; i++) {
        s16 a = i * 0x2000;
        make_vertex(frame->glow, i, 208 * coss(a), 208 * sins(a), 0,
                    496 + 496 * coss(a - turn), 496 - 496 * sins(a - turn), 255, 255, 255, 255);
    }
    u32 phase = (gGlobalTimer % 100) * (8 * 256) / 100;
    gDPPipeSync(dl++);
    gDPSetPrimColor(dl++, 0, phase & 255, 255, 255, 255, (u8)(175 * glare));
    gDPSetTextureImage(dl++, G_IM_FMT_I, G_IM_SIZ_16b, 1, good_egg_glow_frames[phase >> 8]);
    gSPVertex(dl++, VIRTUAL_TO_PHYSICAL(frame->glow), 8, 0);
    gSPDisplayList(dl++, good_egg_sun_glow_material);

    u8 ringAlpha = 40 * visibility * falloff;
    if (ringAlpha != 0) {
        gSPDisplayList(dl++, good_egg_flare_material);
        dl = draw_reflections(dl, frame->reflections, -4 * (x*c + y*s), -4 * (y*c - x*s), falloff, ringAlpha);
    }
    gSPDisplayList(dl++, good_egg_sun_end);
    gSPEndDisplayList(dl);
    return frame->dl;
}
