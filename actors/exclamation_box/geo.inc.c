const GeoLayout exclamation_box_geo[] = {
    GEO_CULLING_SPHERE(170, 120),
    GEO_OPEN_NODE(),
#ifndef DISABLE_SHADOWS
        GEO_SHADOW(SHADOW_SQUARE_FIXED_SIZE, 0x80, 150),
#endif
        GEO_TRANSLATE_NODE(LAYER_FORCE, 0, 0, 0),
        GEO_OPEN_NODE(),
            GEO_ASM(0, geo_draw_question_block),
        GEO_CLOSE_NODE(),
    GEO_CLOSE_NODE(),
    GEO_END(),
};
