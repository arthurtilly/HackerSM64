// 0x07008DB8 - 0x07008EA8
static const Vtx bits_seg7_vertex_07008DB8[] = {
    {{{ -5003,   -407,  -1094}, 0, {  -788,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -4270,   -306,  -1854}, 0, {  8758,      0}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -5003,   -306,  -1094}, 0, {  -788,      0}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -2704,   -407,  -1496}, 0, {  8598,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -2704,   -306,  -1496}, 0, {  8598,      0}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -3417,   -306,   -480}, 0, {   582,      0}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -3417,   -407,   -480}, 0, {   582,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -5003,   -407,   -480}, 0, {  -644,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -3417,   -407,   -480}, 0, { 10596,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -3417,   -306,   -480}, 0, { 10596,      0}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -5003,   -306,   -480}, 0, {  -644,      0}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -4270,   -407,  -1854}, 0, {  -644,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -2704,   -407,  -1854}, 0, { 10596,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -2704,   -306,  -1854}, 0, { 10596,      0}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -4270,   -306,  -1854}, 0, {  -644,      0}, {0xff, 0xd4, 0x00, 0xff}}},
};

// 0x07008EA8 - 0x07008F58
static const Vtx bits_seg7_vertex_07008EA8[] = {
    {{{ -3878,  -1534,   -634}, 0, {     0,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -3567,  -1534,   -634}, 0, {  3034,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -3567,  -1431,   -634}, 0, {  3034,      0}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -5003,   -407,  -1094}, 0, {  -788,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -4270,   -407,  -1854}, 0, {  8758,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -4270,   -306,  -1854}, 0, {  8758,      0}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -3878,  -1534,   -942}, 0, {     0,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -3567,  -1431,   -942}, 0, {  3034,      0}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -3878,  -1431,   -942}, 0, {     0,      0}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -3567,  -1534,   -942}, 0, {  3034,    990}, {0xff, 0xd4, 0x00, 0xff}}},
    {{{ -3878,  -1431,   -634}, 0, {     0,      0}, {0xff, 0xd4, 0x00, 0xff}}},
};

// 0x07008F58 - 0x07008FE8
static const Gfx bits_seg7_dl_07008F58[] = {
    gsDPSetTextureImage(G_IM_FMT_RGBA, G_IM_SIZ_16b, 1, sky_09005000),
    gsDPLoadSync(),
    gsDPLoadBlock(G_TX_LOADTILE, 0, 0, 32 * 32 - 1, CALC_DXT(32, G_IM_SIZ_16b_BYTES)),
    gsSPVertex(bits_seg7_vertex_07008DB8, 15, 0),
    gsSP2Triangles( 0,  1,  2, 0x0,  3,  4,  5, 0x0),
    gsSP2Triangles( 6,  3,  5, 0x0,  7,  8,  9, 0x0),
    gsSP2Triangles( 7,  9, 10, 0x0, 11, 12, 13, 0x0),
    gsSP1Triangle(11, 13, 14, 0x0),
    gsSPVertex(bits_seg7_vertex_07008EA8, 11, 0),
    gsSP2Triangles( 0,  1,  2, 0x0,  3,  4,  5, 0x0),
    gsSP2Triangles( 6,  7,  8, 0x0,  6,  9,  7, 0x0),
    gsSP1Triangle( 0,  2, 10, 0x0),
    gsSPEndDisplayList(),
};

// 0x07008FE8 - 0x07009058
const Gfx bits_seg7_dl_07008FE8[] = {
    gsDPPipeSync(),
    gsDPSetCombineMode(G_CC_MODULATERGBA, G_CC_MODULATERGBA),
    gsSPClearGeometryMode(G_LIGHTING | G_CULL_BACK),
    gsDPSetTile(G_IM_FMT_RGBA, G_IM_SIZ_16b, 0, 0, G_TX_LOADTILE, 0, G_TX_WRAP | G_TX_NOMIRROR, G_TX_NOMASK, G_TX_NOLOD, G_TX_WRAP | G_TX_NOMIRROR, G_TX_NOMASK, G_TX_NOLOD),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_ON),
    gsDPTileSync(),
    gsDPSetTile(G_IM_FMT_RGBA, G_IM_SIZ_16b, 8, 0, G_TX_RENDERTILE, 0, G_TX_CLAMP, 5, G_TX_NOLOD, G_TX_WRAP | G_TX_NOMIRROR, 5, G_TX_NOLOD),
    gsDPSetTileSize(0, 0, 0, (32 - 1) << G_TEXTURE_IMAGE_FRAC, (32 - 1) << G_TEXTURE_IMAGE_FRAC),
    gsSPDisplayList(bits_seg7_dl_07008F58),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_OFF),
    gsDPPipeSync(),
    gsDPSetCombineMode(G_CC_SHADE, G_CC_SHADE),
    gsSPSetGeometryMode(G_LIGHTING | G_CULL_BACK),
    gsSPEndDisplayList(),
};
