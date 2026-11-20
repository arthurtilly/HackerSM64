// 0x0700DC58 - 0x0700DD48
static const Vtx rr_seg7_vertex_0700DC58[] = {
    {{{  3048,   2244,  -2882}, 0, {   990,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  2678,   2505,  -3107}, 0, {     0,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3036,   2521,  -3108}, 0, {   990,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  2678,   2505,  -1609}, 0, {     0,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  2690,   2228,  -1835}, 0, {     0,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3048,   2244,  -1835}, 0, {   990,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3036,   2521,  -1608}, 0, {   990,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3292,   2532,  -1608}, 0, {     0,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3304,   2255,  -1834}, 0, {     0,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3661,   2270,  -1833}, 0, {   990,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3649,   2547,  -1607}, 0, {   990,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  4277,   2561,  -1620}, 0, {   990,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3919,   2545,  -1621}, 0, {     0,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  4289,   2284,  -1846}, 0, {   990,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3931,   2268,  -1847}, 0, {     0,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
};

// 0x0700DD48 - 0x0700DDF8
static const Vtx rr_seg7_vertex_0700DD48[] = {
    {{{  4289,   2284,  -2891}, 0, {   990,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3931,   2268,  -2890}, 0, {     0,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3919,   2545,  -3116}, 0, {     0,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3048,   2244,  -2882}, 0, {   990,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  2690,   2228,  -2881}, 0, {     0,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  2678,   2505,  -3107}, 0, {     0,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3661,   2270,  -2883}, 0, {   990,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3304,   2255,  -2882}, 0, {     0,    990}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3292,   2532,  -3108}, 0, {     0,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  3649,   2547,  -3109}, 0, {   990,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
    {{{  4277,   2561,  -3117}, 0, {   990,      0}, {0xeb, 0xeb, 0x79, 0xff}}},
};

// 0x0700DDF8 - 0x0700DE88
static const Gfx rr_seg7_dl_0700DDF8[] = {
    gsDPSetTextureImage(G_IM_FMT_RGBA, G_IM_SIZ_16b, 1, texture_metal_hole),
    gsDPLoadSync(),
    gsDPLoadBlock(G_TX_LOADTILE, 0, 0, 32 * 32 - 1, CALC_DXT(32, G_IM_SIZ_16b_BYTES)),
    gsSPVertex(rr_seg7_vertex_0700DC58, 15, 0),
    gsSP2Triangles( 0,  1,  2, 0x0,  3,  4,  5, 0x0),
    gsSP2Triangles( 6,  3,  5, 0x0,  7,  8,  9, 0x0),
    gsSP2Triangles(10,  7,  9, 0x0, 11, 12, 13, 0x0),
    gsSP1Triangle(12, 14, 13, 0x0),
    gsSPVertex(rr_seg7_vertex_0700DD48, 11, 0),
    gsSP2Triangles( 0,  1,  2, 0x0,  3,  4,  5, 0x0),
    gsSP2Triangles( 6,  7,  8, 0x0,  6,  8,  9, 0x0),
    gsSP1Triangle( 0,  2, 10, 0x0),
    gsSPEndDisplayList(),
};

// 0x0700DE88 - 0x0700DEF8
const Gfx rr_seg7_dl_0700DE88[] = {
    gsDPPipeSync(),
    gsDPSetCombineMode(G_CC_MODULATERGBA, G_CC_MODULATERGBA),
    gsSPClearGeometryMode(G_LIGHTING),
    gsDPSetTile(G_IM_FMT_RGBA, G_IM_SIZ_16b, 0, 0, G_TX_LOADTILE, 0, G_TX_WRAP | G_TX_NOMIRROR, G_TX_NOMASK, G_TX_NOLOD, G_TX_WRAP | G_TX_NOMIRROR, G_TX_NOMASK, G_TX_NOLOD),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_ON),
    gsDPTileSync(),
    gsDPSetTile(G_IM_FMT_RGBA, G_IM_SIZ_16b, 8, 0, G_TX_RENDERTILE, 0, G_TX_CLAMP, 5, G_TX_NOLOD, G_TX_CLAMP, 5, G_TX_NOLOD),
    gsDPSetTileSize(0, 0, 0, (32 - 1) << G_TEXTURE_IMAGE_FRAC, (32 - 1) << G_TEXTURE_IMAGE_FRAC),
    gsSPDisplayList(rr_seg7_dl_0700DDF8),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_OFF),
    gsDPPipeSync(),
    gsDPSetCombineMode(G_CC_SHADE, G_CC_SHADE),
    gsSPSetGeometryMode(G_LIGHTING),
    gsSPEndDisplayList(),
};
