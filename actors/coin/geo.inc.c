const GeoLayout yellow_coin_no_shadow_geo[] = {
#if defined(IA8_COINS) || defined(IA8_30FPS_COINS)
    GEO_BILLBOARD_WITH_ROLL(0, 0, 0),
#else
    GEO_BILLBOARD_WITH_ROLL(0, 71, 0),
#endif
    GEO_OPEN_NODE(),
        GEO_ASM(COIN_YELLOW, geo_draw_coin),
    GEO_CLOSE_NODE(),
    GEO_END(),
};

const GeoLayout yellow_coin_geo[] = {
#if defined(IA8_COINS) || defined(IA8_30FPS_COINS)
    GEO_SHADOW(SHADOW_CIRCLE_4_VERTS, 0xB4, 50),
#else
    GEO_SHADOW(SHADOW_CIRCLE_FIXED, 0xB4, 100),
#endif
    GEO_OPEN_NODE(),
        GEO_BRANCH_AND_LINK(yellow_coin_no_shadow_geo),
    GEO_CLOSE_NODE(),
    GEO_END(),
};

const GeoLayout blue_coin_no_shadow_geo[] = {
    GEO_BILLBOARD_WITH_ROLL(0, 0, 0),
    GEO_OPEN_NODE(),
        GEO_ASM(COIN_BLUE, geo_draw_coin),
    GEO_CLOSE_NODE(),
    GEO_END(),
};

const GeoLayout blue_coin_geo[] = {
    GEO_SHADOW(SHADOW_CIRCLE_4_VERTS, 0xB4, 80),
    GEO_OPEN_NODE(),
        GEO_BRANCH_AND_LINK(blue_coin_no_shadow_geo),
    GEO_CLOSE_NODE(),
    GEO_END(),
};

const GeoLayout red_coin_no_shadow_geo[] = {
    GEO_BILLBOARD_WITH_ROLL(0, 0, 0),
    GEO_OPEN_NODE(),
        GEO_ASM(COIN_RED, geo_draw_coin),
    GEO_CLOSE_NODE(),
    GEO_END(),
};

const GeoLayout red_coin_geo[] = {
    GEO_SHADOW(SHADOW_CIRCLE_4_VERTS, 0xB4, 80),
    GEO_OPEN_NODE(),
        GEO_BRANCH_AND_LINK(red_coin_no_shadow_geo),
    GEO_CLOSE_NODE(),
    GEO_END(),
};

#ifdef IA8_30FPS_COINS
const GeoLayout silver_coin_no_shadow_geo[] = {
    GEO_BILLBOARD_WITH_ROLL(0, 0, 0),
    GEO_OPEN_NODE(),
        GEO_ASM(COIN_SILVER, geo_draw_coin),
    GEO_CLOSE_NODE(),
    GEO_END(),
};

const GeoLayout silver_coin_geo[] = {
    GEO_SHADOW(SHADOW_CIRCLE_4_VERTS, 0xB4, 80),
    GEO_OPEN_NODE(),
        GEO_BRANCH_AND_LINK(silver_coin_no_shadow_geo),
    GEO_CLOSE_NODE(),
    GEO_END(),
};
#endif
