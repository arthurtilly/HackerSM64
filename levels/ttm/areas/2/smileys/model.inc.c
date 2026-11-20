static const Vtx ttm_smiley_vertices[] = {
    {{{  512, 1024, 0}, 0, {990,   0}, {0xff, 0xff, 0xff, 0xff}}},
    {{{ -512, 1024, 0}, 0, {  0,   0}, {0xff, 0xff, 0xff, 0xff}}},
    {{{ -512,    0, 0}, 0, {  0, 990}, {0xff, 0xff, 0xff, 0xff}}},
    {{{  512,    0, 0}, 0, {990, 990}, {0xff, 0xff, 0xff, 0xff}}},
};

static const Gfx ttm_dl_smiley[] = {
    gsDPSetCombineMode(G_CC_DECALRGBA, G_CC_DECALRGBA),
    gsSPClearGeometryMode(G_LIGHTING),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_ON),
    gsDPSetTile(G_IM_FMT_RGBA, G_IM_SIZ_16b, 0, 0, G_TX_LOADTILE, 0,
                G_TX_WRAP, G_TX_NOMASK, G_TX_NOLOD, G_TX_WRAP, G_TX_NOMASK, G_TX_NOLOD),
    gsDPLoadSync(),
    gsDPLoadBlock(G_TX_LOADTILE, 0, 0, 32 * 32 - 1, CALC_DXT(32, G_IM_SIZ_16b_BYTES)),
    gsDPPipeSync(),
    gsDPSetTile(G_IM_FMT_RGBA, G_IM_SIZ_16b, 8, 0, G_TX_RENDERTILE, 0,
                G_TX_CLAMP, 5, G_TX_NOLOD, G_TX_CLAMP, 5, G_TX_NOLOD),
    gsDPSetTileSize(G_TX_RENDERTILE, 0, 0, 31 << G_TEXTURE_IMAGE_FRAC, 31 << G_TEXTURE_IMAGE_FRAC),
    gsSPVertex(ttm_smiley_vertices, 4, 0),
    gsSP2Triangles(0, 1, 2, 0, 0, 2, 3, 0),
    gsSPTexture(0xFFFF, 0xFFFF, 0, G_TX_RENDERTILE, G_OFF),
    gsDPPipeSync(),
    gsDPSetCombineMode(G_CC_SHADE, G_CC_SHADE),
    gsSPSetGeometryMode(G_LIGHTING),
    gsSPEndDisplayList(),
};

const Gfx ttm_dl_blue_smiley[] = {
    gsDPPipeSync(),
    gsDPSetTextureImage(G_IM_FMT_RGBA, G_IM_SIZ_16b, 1, mountain_09002800),
    gsSPBranchList(ttm_dl_smiley),
};

const Gfx ttm_dl_yellow_smiley[] = {
    gsDPPipeSync(),
    gsDPSetTextureImage(G_IM_FMT_RGBA, G_IM_SIZ_16b, 1, mountain_09003000),
    gsSPBranchList(ttm_dl_smiley),
};

const Gfx ttm_dl_star_smiley[] = {
    gsDPPipeSync(),
    gsDPSetTextureImage(G_IM_FMT_RGBA, G_IM_SIZ_16b, 1, mountain_09009800),
    gsSPBranchList(ttm_dl_smiley),
};

const Gfx ttm_dl_moon_smiley[] = {
    gsDPPipeSync(),
    gsDPSetTextureImage(G_IM_FMT_RGBA, G_IM_SIZ_16b, 1, mountain_0900B000),
    gsSPBranchList(ttm_dl_smiley),
};
