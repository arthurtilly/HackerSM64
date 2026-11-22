ALIGNED8 static const Texture star_bit_frames[4][32 * 32] = {
    {
#include "actors/star_bit/frame_0.ia8.inc.c"
    }, {
#include "actors/star_bit/frame_1.ia8.inc.c"
    }, {
#include "actors/star_bit/frame_2.ia8.inc.c"
    }, {
#include "actors/star_bit/frame_3.ia8.inc.c"
    },
};

static const Vtx star_bit_vertices[] = {
    {{{-49, -50, 0}, 0, { -16, 1008}, {255, 255, 255, 255}}},
    {{{ 49, -50, 0}, 0, {1008, 1008}, {255, 255, 255, 255}}},
    {{{ 49,  47, 0}, 0, {1008,  -16}, {255, 255, 255, 255}}},
    {{{-49,  47, 0}, 0, { -16,  -16}, {255, 255, 255, 255}}},
};

static const Gfx star_bit_quad[] = {
    gsSPClearGeometryMode(G_LIGHTING),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_ON),
    gsDPSetCombineLERP(TEXEL0, ENVIRONMENT, TEXEL0, PRIMITIVE, 0, 0, 0, TEXEL0,
                       TEXEL0, ENVIRONMENT, TEXEL0, PRIMITIVE, 0, 0, 0, TEXEL0),
    gsSPVertex(star_bit_vertices, 4, 0),
    gsSP2Triangles(0, 1, 2, 0, 0, 2, 3, 0),
    gsSPTexture(0, 0, 0, G_TX_RENDERTILE, G_OFF),
    gsDPPipeSync(),
    gsDPSetEnvColor(255, 255, 255, 255),
    gsDPSetCombineMode(G_CC_SHADE, G_CC_SHADE),
    gsSPSetGeometryMode(G_LIGHTING),
    gsSPEndDisplayList(),
};

#define BIT_FRAME(n) { \
    gsDPLoadTextureBlock(star_bit_frames[n], G_IM_FMT_IA, G_IM_SIZ_8b, 32, 32, 0, \
                         G_TX_CLAMP, G_TX_CLAMP, 5, 5, G_TX_NOLOD, G_TX_NOLOD), \
    gsSPBranchList(star_bit_quad), \
}
const Gfx star_bit_frame_dl[4][8] = { BIT_FRAME(0), BIT_FRAME(1), BIT_FRAME(2), BIT_FRAME(3) };
#undef BIT_FRAME

// The RDP combiner pivots channels above mid-gray to avoid additive overflow.
#define BIT_LIFT(c) ((c) <= 128 ? 0 : (c) >= 191 ? 63 : (c) - 128)
#define BIT_BASE(c) ((c) + BIT_LIFT(c) > 255 ? 255 : (c) + BIT_LIFT(c))
#define BIT_DRAW(r, g, b, frame) { \
    gsDPPipeSync(), gsDPSetPrimColor(0, 0, BIT_BASE(r), BIT_BASE(g), BIT_BASE(b), 255), \
    gsDPSetEnvColor(2 * BIT_LIFT(r), 2 * BIT_LIFT(g), 2 * BIT_LIFT(b), 255), \
    gsSPBranchList(star_bit_frame_dl[frame]), \
}
#define BIT_COLOR(r, g, b) { BIT_DRAW(r, g, b, 0), BIT_DRAW(r, g, b, 1), BIT_DRAW(r, g, b, 2), BIT_DRAW(r, g, b, 3) }
const Gfx star_bit_draws[][4][4] = {
    BIT_COLOR(0x80, 0x00, 0x99), BIT_COLOR(0xE6, 0xA0, 0x00), BIT_COLOR(0x46, 0xA1, 0x08),
    BIT_COLOR(0x37, 0x5A, 0xA0), BIT_COLOR(0xBE, 0x33, 0x0B), BIT_COLOR(0x80, 0x80, 0x80),
};
const Gfx crystal_green_star_bit[] = BIT_DRAW(0x30, 0x80, 0x00, 0);
#undef BIT_COLOR
#undef BIT_DRAW
#undef BIT_BASE
#undef BIT_LIFT

ALIGNED8 static const Texture shooting_star_glow[] = {
#include "actors/star_bit/light_quarter_circle.ia16.inc.c"
};

static const Vtx shooting_star_halo_vertices[] = {
    {{{-132, -132, -4}, 0, { -16, 2032}, {255, 255, 240, 225}}},
    {{{ 132, -132, -4}, 0, {2032, 2032}, {255, 255, 240, 225}}},
    {{{ 132,  132, -4}, 0, {2032,  -16}, {255, 255, 240, 225}}},
    {{{-132,  132, -4}, 0, { -16,  -16}, {255, 255, 240, 225}}},
};

const Gfx shooting_star_halo[] = {
    gsDPPipeSync(),
    gsSPClearGeometryMode(G_LIGHTING | G_CULL_BACK),
    gsDPSetCombineMode(G_CC_MODULATEIA, G_CC_MODULATEIA),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_ON),
    gsDPLoadTextureBlock(shooting_star_glow, G_IM_FMT_IA, G_IM_SIZ_16b, 32, 32, 0,
                         G_TX_WRAP | G_TX_MIRROR, G_TX_WRAP | G_TX_MIRROR, 5, 5, G_TX_NOLOD, G_TX_NOLOD),
    gsSPVertex(shooting_star_halo_vertices, 4, 0),
    gsSP2Triangles(0, 1, 2, 0, 0, 2, 3, 0),
    gsSPEndDisplayList(),
};

const Gfx shooting_star_glow_end[] = {
    gsSPTexture(0, 0, 0, G_TX_RENDERTILE, G_OFF),
    gsDPPipeSync(),
    gsDPSetCombineMode(G_CC_SHADE, G_CC_SHADE),
    gsSPSetGeometryMode(G_LIGHTING | G_CULL_BACK),
    gsSPEndDisplayList(),
};
