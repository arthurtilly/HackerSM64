#include <PR/ultratypes.h>

#include "area.h"
#include "engine/math_util.h"
#include "geo_misc.h"
#include "gfx_dimensions.h"
#include "level_update.h"
#include "memory.h"
#include "skybox.h"
#include "segment2.h"
#include "sm64.h"
#include "geo_commands.h"
#include "color_presets.h"

// The panorama has eight unique columns and two repeated columns per row.
typedef const Texture *const SkyboxTexture[80 * SKYBOX_SIZE * SKYBOX_SIZE];

extern SkyboxTexture bbh_skybox_ptrlist;
extern SkyboxTexture bidw_skybox_ptrlist;
extern SkyboxTexture bitfs_skybox_ptrlist;
extern SkyboxTexture bits_skybox_ptrlist;
extern SkyboxTexture ccm_skybox_ptrlist;
extern SkyboxTexture cloud_floor_skybox_ptrlist;
extern SkyboxTexture clouds_skybox_ptrlist;
extern SkyboxTexture ssl_skybox_ptrlist;
extern SkyboxTexture water_skybox_ptrlist;
extern SkyboxTexture wdw_skybox_ptrlist;

static SkyboxTexture *const sSkyboxTextures[] = {
    &water_skybox_ptrlist,
    &bitfs_skybox_ptrlist,
    &wdw_skybox_ptrlist,
    &cloud_floor_skybox_ptrlist,
    &ccm_skybox_ptrlist,
    &ssl_skybox_ptrlist,
    &bbh_skybox_ptrlist,
    &bidw_skybox_ptrlist,
    &clouds_skybox_ptrlist,
    &bits_skybox_ptrlist,
};

/**
 * The skybox color mask.
 * The final color of each pixel is computed from the bitwise AND of the color and the texture.
 */
static const ColorRGB sSkyboxColors[] = {
    COLOR_RGB_JRB_SKY,
    COLOR_RGB_WHITE,
};

#define SKYBOX_WIDTH       (4 * SCREEN_WIDTH)
#define SKYBOX_HEIGHT      (4 * SCREEN_HEIGHT)
#define SKYBOX_TILE_WIDTH  (SCREEN_WIDTH / (2 * SKYBOX_SIZE))
#define SKYBOX_TILE_HEIGHT (SCREEN_HEIGHT / (2 * SKYBOX_SIZE))
#define SKYBOX_ROWS        (8 * SKYBOX_SIZE)
#define SKYBOX_COLS        (10 * SKYBOX_SIZE)
#define SKYBOX_WRAP        (8 * SKYBOX_SIZE)

static void make_skybox_rect(Vtx *v, s16 x, s16 y, const u8 *color) {
    make_vertex(v, 0, x, y, -1, 0, 0, color[0], color[1], color[2], 255);
    make_vertex(v, 1, x, y - SKYBOX_TILE_HEIGHT, -1, 0, 31 << 5, color[0], color[1], color[2], 255);
    make_vertex(v, 2, x + SKYBOX_TILE_WIDTH, y - SKYBOX_TILE_HEIGHT, -1, 31 << 5, 31 << 5, color[0], color[1], color[2], 255);
    make_vertex(v, 3, x + SKYBOX_TILE_WIDTH, y, -1, 31 << 5, 0, color[0], color[1], color[2], 255);
}

Gfx *create_skybox_facing_camera(s8 background, const Vec3f pos, const Vec3f focus, const Vec3f up) {
    Vec3f back;
    vec3_diff(back, pos, focus);
    f32 horizontal = sqrtf(sqr(back[0]) + sqr(back[2]));
    s16 yaw = atan2s(-back[2], -back[0]);
    if (horizontal < NEAR_ZERO && back[1] != 0.f) {
        yaw = atan2s(up[2], up[0]) + (back[1] < 0.f ? 0x8000 : 0);
    }
    s16 pitch = atan2s(horizontal, -back[1]);
    f32 co = 1.f, si = 0.f;
    if (up[1] != 1.f) {
        // Project the camera's up onto the panorama's east and north at the view center.
        Vec3f east = { -coss(yaw), 0.f, sins(yaw) }, north;
        vec3_normalize(back);
        vec3_cross(north, back, east);
        co = vec3_dot(up, north);
        si = vec3_dot(up, east);
        f32 length = sqrtf(co * co + si * si);
        if (length > NEAR_ZERO) {
            co /= length;
            si /= length;
        } else {
            co = 1.f;
            si = 0.f;
        }
    }

    f32 aspect = GFX_DIMENSIONS_ASPECT_RATIO;
    f32 halfWidth = SCREEN_CENTER_X;
#ifdef WIDESCREEN
    halfWidth *= MIN(1.f, (4.f / 3.f) / aspect);
#endif
    f32 halfHeight = SCREEN_CENTER_Y;
    // Cover all four corners of the rolled viewport, including across the panorama seam.
    f32 extentX = halfWidth * (absf(co) + absf(si) / aspect);
    f32 height = halfHeight * (absf(co) + absf(si) * aspect);
    s32 extentY = (s32)height + (height > (s32)height);
    s32 cx = 2 * SKYBOX_WIDTH + SCREEN_CENTER_X - (s32)((u16)yaw * (SKYBOX_WIDTH / 65536.f) + 0.5f);
    s32 cy = SKYBOX_HEIGHT / 2 + (s32)roundf(pitch * (360.f / 16384.f));
    cy = CLAMP(cy, extentY, SKYBOX_HEIGHT - extentY);
    s32 firstCol = (s32)(cx - extentX) / SKYBOX_TILE_WIDTH;
    s32 lastCol = (s32)(cx + extentX) / SKYBOX_TILE_WIDTH;
    s32 firstRow = (SKYBOX_HEIGHT - cy - extentY) / SKYBOX_TILE_HEIGHT;
    s32 lastRow = MIN((SKYBOX_HEIGHT - cy + extentY) / SKYBOX_TILE_HEIGHT, SKYBOX_ROWS - 1);
    s32 tiles = (lastCol - firstCol + 1) * (lastRow - firstRow + 1);

    Gfx *list = alloc_display_list((5 + tiles * 7) * sizeof(*list));
    Vtx *vertices = alloc_display_list(tiles * 4 * sizeof(*vertices));
    Mtx *projection = alloc_display_list(sizeof(*projection));
    if (!list || !vertices || !projection) return NULL;

    Mat4 ortho = {
        { co / halfWidth, si * aspect / halfWidth, 0.f, 0.f },
        { -si / (aspect * halfHeight), co / halfHeight, 0.f, 0.f },
        { 0.f, 0.f, -2.f / 3.f, 0.f },
        { 0.f, 0.f, -1.f, 1.f },
    };
    guMtxF2L(ortho, projection);
    const u8 *color = sSkyboxColors[1];
#ifdef ENABLE_VANILLA_LEVEL_SPECIFIC_CHECKS
    if (background == BACKGROUND_ABOVE_CLOUDS && gCurrActNum == 1) color = sSkyboxColors[0];
#endif
    SkyboxTexture *textures = segmented_to_virtual(sSkyboxTextures[background]);
    Gfx *dl = list;
    gSPDisplayList(dl++, dl_skybox_begin);
    gSPMatrix(dl++, VIRTUAL_TO_PHYSICAL(projection), G_MTX_PROJECTION | G_MTX_MUL | G_MTX_NOPUSH);
    gSPDisplayList(dl++, dl_skybox_tile_tex_settings);
    for (s32 row = firstRow; row <= lastRow; row++) {
        for (s32 col = firstCol; col <= lastCol; col++) {
            s32 tile = row * SKYBOX_COLS + col % SKYBOX_WRAP;
            make_skybox_rect(vertices, col * SKYBOX_TILE_WIDTH - cx,
                             SKYBOX_HEIGHT - row * SKYBOX_TILE_HEIGHT - cy, color);
            gLoadBlockTexture(dl++, 32, 32, G_IM_FMT_RGBA, (*textures)[tile]);
            gSPVertex(dl++, VIRTUAL_TO_PHYSICAL(vertices), 4, 0);
            gSPDisplayList(dl++, dl_draw_quad_verts_0123);
            vertices += 4;
        }
    }
    gSPDisplayList(dl++, dl_skybox_end);
    gSPEndDisplayList(dl);
    return list;
}
