#define COIN_FRAME(color, frame) GEO_DISPLAY_LIST(LAYER_OCCLUDE_SILHOUETTE_ALPHA, coin_seg3_dl_##color##_##frame)

#ifdef IA8_30FPS_COINS
#define COIN_FRAMES(color) \
    COIN_FRAME(color, 0),    COIN_FRAME(color, 22_5),   COIN_FRAME(color, 45),   COIN_FRAME(color, 67_5), \
    COIN_FRAME(color, 90),   COIN_FRAME(color, 67_5_r), COIN_FRAME(color, 45_r), COIN_FRAME(color, 22_5_r)
#else
#define COIN_FRAMES(color) \
    COIN_FRAME(color, front), COIN_FRAME(color, front), COIN_FRAME(color, tilt_right), COIN_FRAME(color, tilt_right), \
    COIN_FRAME(color, side),  COIN_FRAME(color, side),  COIN_FRAME(color, tilt_left),  COIN_FRAME(color, tilt_left)
#endif

const GeoLayout yellow_coin_no_shadow_geo[] = {
#if defined(IA8_COINS) || defined(IA8_30FPS_COINS)
    GEO_BILLBOARD_WITH_ROLL(0, 0, 0),
#else
    GEO_BILLBOARD_WITH_ROLL(0, 71, 0),
#endif
    GEO_OPEN_NODE(),
        GEO_SWITCH_CASE(8, geo_switch_anim_state),
        GEO_OPEN_NODE(),
            COIN_FRAMES(yellow),
        GEO_CLOSE_NODE(),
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
        GEO_SWITCH_CASE(8, geo_switch_anim_state),
        GEO_OPEN_NODE(),
            COIN_FRAMES(blue),
        GEO_CLOSE_NODE(),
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
        GEO_SWITCH_CASE(8, geo_switch_anim_state),
        GEO_OPEN_NODE(),
            COIN_FRAMES(red),
        GEO_CLOSE_NODE(),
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
        GEO_SWITCH_CASE(8, geo_switch_anim_state),
        GEO_OPEN_NODE(),
            COIN_FRAMES(secret),
        GEO_CLOSE_NODE(),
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

#undef COIN_FRAMES
#undef COIN_FRAME
