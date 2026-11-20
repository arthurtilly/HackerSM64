static const Vtx bowser_1_sphere_vertices[] = {
    {{{   -76,    -76,      0}, 0, {     0,    992}, {0xff, 0xff, 0xff, 0xff}}},
    {{{    77,    -76,      0}, 0, {   992,    992}, {0xff, 0xff, 0xff, 0xff}}},
    {{{    77,     77,      0}, 0, {   992,      0}, {0xff, 0xff, 0xff, 0xff}}},
    {{{   -76,     77,      0}, 0, {     0,      0}, {0xff, 0xff, 0xff, 0xff}}},
};

ALIGNED8 static const Texture bowser_1_sphere_texture[] = {
#include "actors/yellow_sphere_small/small_yellow_sphere.rgba16.inc.c"
};

const Gfx bowser_1_dl_yellow_sphere[] = {
    gsDPPipeSync(),
    gsDPSetCombineMode(G_CC_DECALRGBA, G_CC_DECALRGBA),
    gsSPClearGeometryMode(G_LIGHTING),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_ON),
    gsDPLoadTextureBlock(bowser_1_sphere_texture, G_IM_FMT_RGBA, G_IM_SIZ_16b, 32, 32, 0,
                         G_TX_CLAMP, G_TX_CLAMP, 5, 5, G_TX_NOLOD, G_TX_NOLOD),
    gsSPVertex(bowser_1_sphere_vertices, 4, 0),
    gsSP2Triangles(0, 1, 2, 0, 0, 2, 3, 0),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_OFF),
    gsDPPipeSync(),
    gsDPSetCombineMode(G_CC_SHADE, G_CC_SHADE),
    gsSPSetGeometryMode(G_LIGHTING),
    gsSPEndDisplayList(),
};
