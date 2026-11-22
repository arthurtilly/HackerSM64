#include "levels/good_egg/skybox/sun_textures.inc.c"

// Two tapered triangles per axis, in quarter pixels.
#define RAY(dx, dy, wx, wy) \
    {{{-(wx), -(wy), 0}, 0, {0, 0},     {255, 255, 255, 255}}}, \
    {{{  wx,    wy,  0}, 0, {480, 0},   {255, 255, 255, 255}}}, \
    {{{  dx,    dy,  0}, 0, {240, 480}, {255, 156, 138, 255}}}, \
    {{{-(dx), -(dy), 0}, 0, {240, 480}, {255, 156, 138, 255}}}
static const Vtx sRays[] = {
    RAY(0, 608, 22, 0),
    RAY(527, 304, 11, -19),
    RAY(527, -304, -11, -19),
};
#undef RAY

Gfx good_egg_sun_rays[] = {
    gsDPPipeSync(),
    gsSPClearGeometryMode(G_ZBUFFER | G_LIGHTING | G_CULL_BOTH | G_FOG | G_TEXTURE_GEN | G_TEXTURE_GEN_LINEAR),
    gsDPSetCycleType(G_CYC_1CYCLE),
    gsDPSetRenderMode(G_RM_XLU_SURF, G_RM_XLU_SURF2),
    gsDPSetTextureFilter(G_TF_BILERP),
    gsDPSetTextureLUT(G_TT_NONE),
    gsDPSetEnvColor(171, 240, 255, 255),
    gsDPSetCombineLERP(ENVIRONMENT, SHADE, TEXEL0, SHADE, TEXEL0, 0, PRIMITIVE, 0,
                       ENVIRONMENT, SHADE, TEXEL0, SHADE, TEXEL0, 0, PRIMITIVE, 0),
    gsSPTexture(0xFFFF, 0xFFFF, 0, 0, G_ON),
    gsDPLoadTextureBlock(sRayIA8, G_IM_FMT_IA, G_IM_SIZ_8b, 16, 16, 0,
                         G_TX_CLAMP, G_TX_CLAMP, 4, 4, 0, 0),
    gsSPVertex(sRays, 12, 0),
    gsSP2Triangles(0, 1, 2, 0, 1, 0, 3, 0),
    gsSP2Triangles(4, 5, 6, 0, 5, 4, 7, 0),
    gsSP2Triangles(8, 9, 10, 0, 9, 8, 11, 0),
    gsSPEndDisplayList(),
};

Gfx good_egg_sun_glow_material[] = {
    gsDPPipeSync(),
    gsDPSetCycleType(G_CYC_2CYCLE),
    gsDPSetRenderMode(G_RM_PASS, G_RM_XLU_SURF2),
    gsDPSetCombineLERP(0, 0, 0, PRIMITIVE, TEXEL1, TEXEL0, PRIM_LOD_FRAC, TEXEL0,
                       0, 0, 0, PRIMITIVE, COMBINED, 0, PRIMITIVE, 0),
    // One 32x64 I4 load supplies two adjacent 32x32 frames.
    gsDPSetTile(G_IM_FMT_I, G_IM_SIZ_16b, 0, 0, G_TX_LOADTILE, 0, 0, 0, 0, 0, 0, 0),
    gsDPLoadSync(),
    gsDPLoadBlock(G_TX_LOADTILE, 0, 0, 511, CALC_DXT_4b(32)),
    gsDPPipeSync(),
    gsDPSetTile(G_IM_FMT_I, G_IM_SIZ_4b, 2, 0,  0, 0, G_TX_CLAMP, 5, 0, G_TX_CLAMP, 5, 0),
    gsDPSetTileSize(0, 0, 0, 124, 124),
    gsDPSetTile(G_IM_FMT_I, G_IM_SIZ_4b, 2, 64, 1, 0, G_TX_CLAMP, 5, 0, G_TX_CLAMP, 5, 0),
    gsDPSetTileSize(1, 0, 0, 124, 124),
    gsSP2Triangles(0, 1, 2, 0, 0, 2, 3, 0),
    gsSP2Triangles(0, 3, 4, 0, 0, 4, 5, 0),
    gsSP2Triangles(0, 5, 6, 0, 0, 6, 7, 0),
    gsSPEndDisplayList(),
};

Gfx good_egg_flare_material[] = {
    gsDPPipeSync(),
    gsDPSetCycleType(G_CYC_1CYCLE),
    gsDPSetRenderMode(G_RM_XLU_SURF, G_RM_XLU_SURF2),
    gsDPSetCombineMode(G_CC_MODULATEIA, G_CC_MODULATEIA),
    gsDPLoadTextureBlock(sFlareRGBA32, G_IM_FMT_RGBA, G_IM_SIZ_32b, 32, 16, 0,
                         G_TX_CLAMP, G_TX_CLAMP, 5, 4, 0, 0),
    gsSPEndDisplayList(),
};

Gfx good_egg_flare_ring[] = {
#define RING_QUAD(a, b) gsSP2Triangles(a, (a)+1, (b)+1, 0, a, (b)+1, b, 0)
    RING_QUAD(0, 2), RING_QUAD(2, 4), RING_QUAD(4, 6), RING_QUAD(6, 8),
    RING_QUAD(8, 10), RING_QUAD(10, 12), RING_QUAD(12, 14), RING_QUAD(14, 0),
#undef RING_QUAD
    gsSPEndDisplayList(),
};

Gfx good_egg_sun_end[] = {
    gsDPPipeSync(),
    gsDPSetCycleType(G_CYC_1CYCLE),
    gsDPSetRenderMode(G_RM_AA_ZB_XLU_INTER, G_RM_AA_ZB_XLU_INTER2),
    gsDPSetCombineMode(G_CC_SHADE, G_CC_SHADE),
    gsDPSetPrimColor(0, 0, 255, 255, 255, 255),
    gsDPSetEnvColor(255, 255, 255, 255),
    gsSPTexture(0xFFFF, 0xFFFF, 0, 0, G_OFF),
    gsSPSetGeometryMode(G_ZBUFFER | G_LIGHTING | G_CULL_BACK),
    gsSPEndDisplayList(),
};
