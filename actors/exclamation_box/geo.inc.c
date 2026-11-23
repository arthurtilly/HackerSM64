const GeoLayout exclamation_box_geo[] = {
    GEO_CULLING_SPHERE(130, 75),
    GEO_OPEN_NODE(),
        GEO_ASM(0, geo_draw_question_block),
#ifndef DISABLE_SHADOWS
        GEO_TRANSLATE_NODE(LAYER_FORCE, 0, 0, 0),
        GEO_OPEN_NODE(),
            GEO_ASM(0, geo_question_block_shadow_origin),
            GEO_SHADOW(SHADOW_SQUARE_FIXED_SIZE, 0x80, 150),
        GEO_CLOSE_NODE(),
#endif
    GEO_CLOSE_NODE(),
    GEO_END(),
};
