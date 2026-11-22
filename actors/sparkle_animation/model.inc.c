// Sparkles Animation

// 0x04032A48
static const Vtx sparkles_animation_seg4_vertex_04032A48[] = {
    {{{   -32,      0,      0}, 0, {     0,    992}, {0xff, 0xff, 0x64, 0xff}}},
    {{{    32,      0,      0}, 0, {   992,    992}, {0xff, 0xff, 0x64, 0xff}}},
    {{{    32,     64,      0}, 0, {   992,      0}, {0xff, 0xff, 0x64, 0xff}}},
    {{{   -32,     64,      0}, 0, {     0,      0}, {0xff, 0xff, 0x64, 0xff}}},
};

static const Vtx sparkle_centered_vertices[] = {
    {{{ -32, -32, 0 }, 0, {   0, 992 }, { 255, 255, 100, 255 }}},
    {{{  32, -32, 0 }, 0, { 992, 992 }, { 255, 255, 100, 255 }}},
    {{{  32,  32, 0 }, 0, { 992,   0 }, { 255, 255, 100, 255 }}},
    {{{ -32,  32, 0 }, 0, {   0,   0 }, { 255, 255, 100, 255 }}},
};

// 0x04032A88
ALIGNED8 static const Texture sparkles_animation_seg4_texture_04032A88[] = {
#include "actors/sparkle_animation/sparkle_animation_0.ia16.inc.c"
};

// 0x04033288
ALIGNED8 static const Texture sparkles_animation_seg4_texture_04033288[] = {
#include "actors/sparkle_animation/sparkle_animation_1.ia16.inc.c"
};

// 0x04033A88
ALIGNED8 static const Texture sparkles_animation_seg4_texture_04033A88[] = {
#include "actors/sparkle_animation/sparkle_animation_2.ia16.inc.c"
};

// 0x04034288
ALIGNED8 static const Texture sparkles_animation_seg4_texture_04034288[] = {
#include "actors/sparkle_animation/sparkle_animation_3.ia16.inc.c"
};

// 0x04034A88
ALIGNED8 static const Texture sparkles_animation_seg4_texture_04034A88[] = {
#include "actors/sparkle_animation/sparkle_animation_4.ia16.inc.c"
};

static const Gfx sparkles_animation_draw[] = {
    gsDPSetTile(G_IM_FMT_IA, G_IM_SIZ_16b, 0, 0, G_TX_LOADTILE, 0, G_TX_CLAMP, 5, G_TX_NOLOD, G_TX_CLAMP, 5, G_TX_NOLOD),
    gsDPLoadSync(),
    gsDPLoadBlock(G_TX_LOADTILE, 0, 0, 32 * 32 - 1, CALC_DXT(32, G_IM_SIZ_16b_BYTES)),
    gsDPSetTile(G_IM_FMT_IA, G_IM_SIZ_16b, 8, 0, G_TX_RENDERTILE, 0, G_TX_CLAMP, 5, G_TX_NOLOD, G_TX_CLAMP, 5, G_TX_NOLOD),
    gsDPSetTileSize(0, 0, 0, (32 - 1) << G_TEXTURE_IMAGE_FRAC, (32 - 1) << G_TEXTURE_IMAGE_FRAC),
    gsSP2Triangles( 0,  1,  2, 0x0,  0,  2,  3, 0x0),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_OFF),
    gsSPSetGeometryMode(G_LIGHTING),
    gsDPPipeSync(),
    gsDPSetCombineMode(G_CC_SHADE, G_CC_SHADE),
    gsSPEndDisplayList(),
};

const Gfx sparkles_animation_seg4_dl_04035288[] = {
    gsDPSetCombineMode(G_CC_MODULATEIA, G_CC_MODULATEIA),
    gsSPClearGeometryMode(G_LIGHTING),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_ON),
    gsSPVertex(sparkles_animation_seg4_vertex_04032A48, 4, 0),
    gsSPBranchList(sparkles_animation_draw),
};

// 0x04035300 - 0x04035318
const Gfx sparkles_animation_seg4_dl_04035300[] = {
    gsDPPipeSync(),
    gsDPSetTextureImage(G_IM_FMT_IA, G_IM_SIZ_16b, 1, sparkles_animation_seg4_texture_04032A88),
    gsSPBranchList(sparkles_animation_seg4_dl_04035288),
};

// 0x04035318 - 0x04035330
const Gfx sparkles_animation_seg4_dl_04035318[] = {
    gsDPPipeSync(),
    gsDPSetTextureImage(G_IM_FMT_IA, G_IM_SIZ_16b, 1, sparkles_animation_seg4_texture_04033288),
    gsSPBranchList(sparkles_animation_seg4_dl_04035288),
};

// 0x04035330 - 0x04035348
const Gfx sparkles_animation_seg4_dl_04035330[] = {
    gsDPPipeSync(),
    gsDPSetTextureImage(G_IM_FMT_IA, G_IM_SIZ_16b, 1, sparkles_animation_seg4_texture_04033A88),
    gsSPBranchList(sparkles_animation_seg4_dl_04035288),
};

// 0x04035348 - 0x04035360
const Gfx sparkles_animation_seg4_dl_04035348[] = {
    gsDPPipeSync(),
    gsDPSetTextureImage(G_IM_FMT_IA, G_IM_SIZ_16b, 1, sparkles_animation_seg4_texture_04034288),
    gsSPBranchList(sparkles_animation_seg4_dl_04035288),
};

// 0x04035360 - 0x04035378
const Gfx sparkles_animation_seg4_dl_04035360[] = {
    gsDPPipeSync(),
    gsDPSetTextureImage(G_IM_FMT_IA, G_IM_SIZ_16b, 1, sparkles_animation_seg4_texture_04034A88),
    gsSPBranchList(sparkles_animation_seg4_dl_04035288),
};

const Gfx sparkles_animation_blue_white[] = {
    gsDPPipeSync(),
    gsDPSetPrimColor(0, 0, 0x00, 0x55, 0xff, 0xff),
    gsDPSetCombineLERP(TEXEL0, PRIMITIVE, TEXEL0_ALPHA, PRIMITIVE, 0, 0, 0, TEXEL0,
                       TEXEL0, PRIMITIVE, TEXEL0_ALPHA, PRIMITIVE, 0, 0, 0, TEXEL0),
    gsDPSetTextureImage(G_IM_FMT_IA, G_IM_SIZ_16b, 1, sparkles_animation_seg4_texture_04034A88),
    gsSPClearGeometryMode(G_LIGHTING),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_ON),
    gsSPVertex(sparkle_centered_vertices, 4, 0),
    gsSPBranchList(sparkles_animation_draw),
};

const Gfx sparkles_animation_yellow_centered[] = {
    gsDPPipeSync(),
    gsDPSetCombineMode(G_CC_MODULATEIA, G_CC_MODULATEIA),
    gsDPSetTextureImage(G_IM_FMT_IA, G_IM_SIZ_16b, 1, sparkles_animation_seg4_texture_04032A88),
    gsSPClearGeometryMode(G_LIGHTING),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_ON),
    gsSPVertex(sparkle_centered_vertices, 4, 0),
    gsSPBranchList(sparkles_animation_draw),
};
