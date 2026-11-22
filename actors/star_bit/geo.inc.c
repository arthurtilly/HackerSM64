const GeoLayout star_bit_geo[] = {
    GEO_SHADOW(SHADOW_CIRCLE_FIXED, 0x80, 60),
    GEO_OPEN_NODE(),
        GEO_BILLBOARD_WITH_ROLL(0, 0, 0),
        GEO_OPEN_NODE(),
            GEO_ASM(-1, geo_draw_star_bit),
        GEO_CLOSE_NODE(),
    GEO_CLOSE_NODE(),
    GEO_END(),
};

const GeoLayout shooting_star_geo[] = {
    GEO_CULLING_RADIUS(850),
    GEO_OPEN_NODE(),
        GEO_SHADOW(SHADOW_CIRCLE_FIXED, 0x80, 60),
        GEO_BILLBOARD(),
        GEO_OPEN_NODE(),
            GEO_ASM(1, geo_draw_shooting_star),
        GEO_CLOSE_NODE(),
        GEO_BILLBOARD_WITH_ROLL(0, 0, 0),
        GEO_OPEN_NODE(),
            GEO_SCALE(LAYER_FORCE, 0x16000), // 113-unit ShootingStar body, 82-unit StarPiece sprite.
            GEO_OPEN_NODE(),
                GEO_ASM(0, geo_draw_shooting_star),
            GEO_CLOSE_NODE(),
        GEO_CLOSE_NODE(),
    GEO_CLOSE_NODE(),
    GEO_END(),
};
