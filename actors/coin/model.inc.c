#include "config.h"

// Coin

#ifdef IA8_30FPS_COINS

// YELLOW
// 0x030056C0
static const Vtx coin_seg3_vertex_yellow[] = {
    {{{   -32,      0,      0}, 0, {   -16,   4080}, {0xff, 0xff, 0x00, 0xff}}},
    {{{    32,      0,      0}, 0, {  4080,   4080}, {0xff, 0xff, 0x00, 0xff}}},
    {{{    32,     64,      0}, 0, {  4080,    -16}, {0xff, 0xff, 0x00, 0xff}}},
    {{{   -32,     64,      0}, 0, {   -16,    -16}, {0xff, 0xff, 0x00, 0xff}}},
};

// BLUE
// 0x03005700
static const Vtx coin_seg3_vertex_blue[] = {
    {{{   -48,      0,      0}, 0, {   -16,   4080}, {0x80, 0x80, 0xff, 0xff}}},
    {{{    48,      0,      0}, 0, {  4080,   4080}, {0x80, 0x80, 0xff, 0xff}}},
    {{{    48,     96,      0}, 0, {  4080,    -16}, {0x80, 0x80, 0xff, 0xff}}},
    {{{   -48,     96,      0}, 0, {   -16,    -16}, {0x80, 0x80, 0xff, 0xff}}},
};

// RED
// 0x03005740
static const Vtx coin_seg3_vertex_red[] = {
    {{{   -36,      0,      0}, 0, {   -16,   4080}, {0xff, 0x00, 0x00, 0xff}}},
    {{{    36,      0,      0}, 0, {  4080,   4080}, {0xff, 0x00, 0x00, 0xff}}},
    {{{    36,     72,      0}, 0, {  4080,    -16}, {0xff, 0x00, 0x00, 0xff}}},
    {{{   -36,     72,      0}, 0, {   -16,    -16}, {0xff, 0x00, 0x00, 0xff}}},
};

// SECRET
// 0x03005780
static const Vtx coin_seg3_vertex_secret[] = {
    {{{   -36,      0,      0}, 0, {   -16,   4080}, {0xff, 0xff, 0xff, 0xff}}},
    {{{    36,      0,      0}, 0, {  4080,   4080}, {0xff, 0xff, 0xff, 0xff}}},
    {{{    36,     72,      0}, 0, {  4080,    -16}, {0xff, 0xff, 0xff, 0xff}}},
    {{{   -36,     72,      0}, 0, {   -16,    -16}, {0xff, 0xff, 0xff, 0xff}}},
};

// YELLOW REV
// 0x030056C0
static const Vtx coin_seg3_vertex_yellow_r[] = {
    {{{   -32,      0,      0}, 0, {  4080,   4080}, {0xff, 0xff, 0x00, 0xff}}},
    {{{    32,      0,      0}, 0, {   -16,   4080}, {0xff, 0xff, 0x00, 0xff}}},
    {{{    32,     64,      0}, 0, {   -16,    -16}, {0xff, 0xff, 0x00, 0xff}}},
    {{{   -32,     64,      0}, 0, {  4080,    -16}, {0xff, 0xff, 0x00, 0xff}}},
};

// BLUE REV
// 0x03005700
static const Vtx coin_seg3_vertex_blue_r[] = {
    {{{   -48,      0,      0}, 0, {  4080,   4080}, {0x80, 0x80, 0xff, 0xff}}},
    {{{    48,      0,      0}, 0, {   -16,   4080}, {0x80, 0x80, 0xff, 0xff}}},
    {{{    48,     96,      0}, 0, {   -16,    -16}, {0x80, 0x80, 0xff, 0xff}}},
    {{{   -48,     96,      0}, 0, {  4080,    -16}, {0x80, 0x80, 0xff, 0xff}}},
};

// RED REV
// 0x03005740
static const Vtx coin_seg3_vertex_red_r[] = {
    {{{   -36,      0,      0}, 0, {  4080,   4080}, {0xff, 0x00, 0x00, 0xff}}},
    {{{    36,      0,      0}, 0, {   -16,   4080}, {0xff, 0x00, 0x00, 0xff}}},
    {{{    36,     72,      0}, 0, {   -16,    -16}, {0xff, 0x00, 0x00, 0xff}}},
    {{{   -36,     72,      0}, 0, {  4080,    -16}, {0xff, 0x00, 0x00, 0xff}}},
};

// SECRET REV
// 0x03005780
static const Vtx coin_seg3_vertex_secret_r[] = {
    {{{   -36,      0,      0}, 0, {  4080,   4080}, {0xff, 0xff, 0xff, 0xff}}},
    {{{    36,      0,      0}, 0, {   -16,   4080}, {0xff, 0xff, 0xff, 0xff}}},
    {{{    36,     72,      0}, 0, {   -16,    -16}, {0xff, 0xff, 0xff, 0xff}}},
    {{{   -36,     72,      0}, 0, {  4080,    -16}, {0xff, 0xff, 0xff, 0xff}}},
};

// 0x03005780
ALIGNED8 static const Texture coin_seg3_texture_0_ia8[] = {
#include "actors/coin/coin_0.ia8.inc.c"
};

// 0x03005F80
ALIGNED8 static const Texture coin_seg3_texture_22_5_ia8[] = {
#include "actors/coin/coin_22_5.ia8.inc.c"
};

// 0x03006780
ALIGNED8 static const Texture coin_seg3_texture_45_ia8[] = {
#include "actors/coin/coin_45.ia8.inc.c"
};

// 0x03006F80
ALIGNED8 static const Texture coin_seg3_texture_67_5_ia8[] = {
#include "actors/coin/coin_67_5.ia8.inc.c"
};

// 0x03007
ALIGNED8 static const Texture coin_seg3_texture_90_ia8[] = {
#include "actors/coin/coin_90.ia8.inc.c"
};

#else
#ifdef IA8_COINS
// 0x030056C0
static const Vtx coin_seg3_vertex_yellow[] = {
    {{{   -32,      0,      0}, 0, {     0,   4032}, {0xff, 0xff, 0x00, 0xff}}},
    {{{    32,      0,      0}, 0, {  4032,   4032}, {0xff, 0xff, 0x00, 0xff}}},
    {{{    32,     64,      0}, 0, {  4032,      0}, {0xff, 0xff, 0x00, 0xff}}},
    {{{   -32,     64,      0}, 0, {     0,      0}, {0xff, 0xff, 0x00, 0xff}}},
};

// 0x03005700
static const Vtx coin_seg3_vertex_blue[] = {
    {{{   -50,      0,      0}, 0, {     0,   4032}, {0x78, 0x78, 0xff, 0xff}}},
    {{{    50,      0,      0}, 0, {  4032,   4032}, {0x78, 0x78, 0xff, 0xff}}},
    {{{    50,    100,      0}, 0, {  4032,      0}, {0x78, 0x78, 0xff, 0xff}}},
    {{{   -50,    100,      0}, 0, {     0,      0}, {0x78, 0x78, 0xff, 0xff}}},
};

// 0x03005740
static const Vtx coin_seg3_vertex_red[] = {
    {{{   -35,      0,      0}, 0, {     0,   4032}, {0xff, 0x00, 0x00, 0xff}}},
    {{{    35,      0,      0}, 0, {  4032,   4032}, {0xff, 0x00, 0x00, 0xff}}},
    {{{    35,     70,      0}, 0, {  4032,      0}, {0xff, 0x00, 0x00, 0xff}}},
    {{{   -35,     70,      0}, 0, {     0,      0}, {0xff, 0x00, 0x00, 0xff}}},
};
#else
// The Galaxy frames store reflected light. Vertex RGB supplies the metal's base color.
static const Vtx coin_seg3_vertex_yellow[] = {
    {{{   -50,    -50,      0}, 0, {   -32,   2016}, {0x5a, 0x34, 0x1f, 0xff}}},
    {{{    50,    -50,      0}, 0, {  2016,   2016}, {0x5e, 0x35, 0x26, 0xff}}},
    {{{    50,     50,      0}, 0, {  2016,    -32}, {0x5d, 0x48, 0x1e, 0xff}}},
    {{{   -50,     50,      0}, 0, {   -32,    -32}, {0x59, 0x49, 0x1d, 0xff}}},
};

// 0x03005700
static const Vtx coin_seg3_vertex_blue[] = {
    {{{   -50,      0,      0}, 0, {   -32,   2016}, {0x26, 0x2a, 0x5a, 0xff}}},
    {{{    50,      0,      0}, 0, {  2016,   2016}, {0x2b, 0x2e, 0x5e, 0xff}}},
    {{{    50,    100,      0}, 0, {  2016,    -32}, {0x2d, 0x33, 0x5d, 0xff}}},
    {{{   -50,    100,      0}, 0, {   -32,    -32}, {0x2c, 0x33, 0x59, 0xff}}},
};

// 0x03005740
static const Vtx coin_seg3_vertex_red[] = {
    {{{   -35,      0,      0}, 0, {   -32,   2016}, {0x5a, 0x27, 0x24, 0xff}}},
    {{{    35,      0,      0}, 0, {  2016,   2016}, {0x5e, 0x2c, 0x29, 0xff}}},
    {{{    35,     70,      0}, 0, {  2016,    -32}, {0x5d, 0x2e, 0x27, 0xff}}},
    {{{   -35,     70,      0}, 0, {   -32,    -32}, {0x59, 0x2e, 0x27, 0xff}}},
};
#endif

// 0x03005780
#ifdef IA8_COINS
ALIGNED8 static const Texture coin_seg3_texture_front[] = {
#include "actors/coin/coin_front.ia8.inc.c"
};

// 0x03005F80
ALIGNED8 static const Texture coin_seg3_texture_tilt_right[] = {
#include "actors/coin/coin_tilt_right.ia8.inc.c"
};

// 0x03006780
ALIGNED8 static const Texture coin_seg3_texture_side[] = {
#include "actors/coin/coin_side.ia8.inc.c"
};

// 0x03006F80
ALIGNED8 static const Texture coin_seg3_texture_tilt_left[] = {
#include "actors/coin/coin_tilt_left.ia8.inc.c"
};
#else
ALIGNED8 static const Texture coin_seg3_texture_front[] = {
#include "actors/coin/galaxy_coin_front.ia8.inc.c"
};

ALIGNED8 static const Texture coin_seg3_texture_tilt_right[] = {
#include "actors/coin/galaxy_coin_tilt_right.ia8.inc.c"
};

ALIGNED8 static const Texture coin_seg3_texture_side[] = {
#include "actors/coin/galaxy_coin_side.ia8.inc.c"
};

ALIGNED8 static const Texture coin_seg3_texture_tilt_left[] = {
#include "actors/coin/galaxy_coin_tilt_left.ia8.inc.c"
};
#endif
#endif // IA8_30FPS_COINS

static const Gfx coin_setup[] = {
    gsSPClearGeometryMode(G_LIGHTING),
#if defined(IA8_30FPS_COINS) || defined(IA8_COINS)
    gsDPSetCombineMode(G_CC_MODULATEIA, G_CC_MODULATEIA),
#else
    gsDPSetCombineLERP(TEXEL0, 0, PRIMITIVE, SHADE, 0, 0, 0, TEXEL0,
                       TEXEL0, 0, PRIMITIVE, SHADE, 0, 0, 0, TEXEL0),
#endif
#ifdef IA8_30FPS_COINS
    gsSPTexture(0x7FFF, 0x7FFF, 0, G_TX_RENDERTILE, G_ON),
#else
    gsSPTexture(0x8000, 0x8000, 0, G_TX_RENDERTILE, G_ON),
#endif
    gsSPEndDisplayList(),
};

#define COIN_FRAME(texture, size, mask) { \
    gsDPPipeSync(), \
    gsDPLoadTextureBlock(coin_seg3_texture_##texture, G_IM_FMT_IA, G_IM_SIZ_8b, size, size, 0, \
                         G_TX_CLAMP, G_TX_CLAMP, mask, mask, G_TX_NOLOD, G_TX_NOLOD), \
    gsSPBranchList(coin_setup), \
}
static const Gfx coin_begin[][9] = {
#ifdef IA8_30FPS_COINS
    COIN_FRAME(0_ia8, 64, 6),    COIN_FRAME(22_5_ia8, 64, 6), COIN_FRAME(45_ia8, 64, 6),
    COIN_FRAME(67_5_ia8, 64, 6), COIN_FRAME(90_ia8, 64, 6),
#elif defined(IA8_COINS)
    COIN_FRAME(front, 64, 6), COIN_FRAME(tilt_right, 64, 6), COIN_FRAME(side, 64, 6), COIN_FRAME(tilt_left, 64, 6),
#else
    COIN_FRAME(front, 32, 5), COIN_FRAME(tilt_right, 32, 5), COIN_FRAME(side, 32, 5), COIN_FRAME(tilt_left, 32, 5),
#endif
};
#undef COIN_FRAME

static const Gfx coin_end[] = {
    gsSPTexture(1, 1, 0, G_TX_RENDERTILE, G_OFF),
    gsDPPipeSync(),
#if !defined(IA8_30FPS_COINS) && !defined(IA8_COINS)
    gsDPSetPrimColor(0, 0, 255, 255, 255, 255),
#endif
    gsDPSetCombineMode(G_CC_SHADE, G_CC_SHADE),
    gsSPSetGeometryMode(G_LIGHTING),
    gsSPEndDisplayList(),
};

const struct GeoMaterial coin_materials[] = {
    { coin_begin[0], coin_end }, { coin_begin[1], coin_end },
    { coin_begin[2], coin_end }, { coin_begin[3], coin_end },
#ifdef IA8_30FPS_COINS
    { coin_begin[4], coin_end },
#endif
};

#define COIN_QUAD(color) \
    gsSPVertex(coin_seg3_vertex_##color, 4, 0), gsSP2Triangles(0, 1, 2, 0, 0, 2, 3, 0), gsSPEndDisplayList()
const Gfx coin_meshes[][4] = {
#if defined(IA8_30FPS_COINS) || defined(IA8_COINS)
    { COIN_QUAD(yellow) }, { COIN_QUAD(blue) }, { COIN_QUAD(red) },
#ifdef IA8_30FPS_COINS
    { COIN_QUAD(secret) },
    { COIN_QUAD(yellow_r) }, { COIN_QUAD(blue_r) }, { COIN_QUAD(red_r) }, { COIN_QUAD(secret_r) },
#endif
#else
    { gsDPSetPrimColor(0, 0, 255, 204, 44, 255),  COIN_QUAD(yellow) },
    { gsDPSetPrimColor(0, 0, 100, 124, 255, 255), COIN_QUAD(blue) },
    { gsDPSetPrimColor(0, 0, 255, 105, 79, 255),  COIN_QUAD(red) },
#endif
};
#undef COIN_QUAD
