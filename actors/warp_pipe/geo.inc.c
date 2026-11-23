const GeoLayout warp_pipe_geo[] = {
    GEO_CULLING_RADIUS_FLAGS(160, GEO_CULL_SPHERE),
    GEO_OPEN_NODE(),
        GEO_SCALE(LAYER_OPAQUE, 2 << 16),
        GEO_OPEN_NODE(),
            GEO_ASM(PIPE_GREEN, geo_draw_warp_pipe),
        GEO_CLOSE_NODE(),
    GEO_CLOSE_NODE(),
    GEO_END(),
};

const GeoLayout tall_warp_pipe_geo[] = {
    GEO_CULLING_RADIUS_FLAGS(160, GEO_CULL_SPHERE),
    GEO_OPEN_NODE(),
        GEO_SCALE(LAYER_OPAQUE, 2 << 16),
        GEO_OPEN_NODE(),
            GEO_TRANSLATE_NODE(LAYER_OPAQUE, 0, -37, 0),
            GEO_OPEN_NODE(),
                GEO_ASM(PIPE_SKIRT, geo_draw_warp_pipe),
            GEO_CLOSE_NODE(),
            GEO_ASM(PIPE_GREEN, geo_draw_warp_pipe),
        GEO_CLOSE_NODE(),
    GEO_CLOSE_NODE(),
    GEO_END(),
};

const GeoLayout orange_warp_pipe_geo[] = {
    GEO_CULLING_RADIUS_FLAGS(160, GEO_CULL_SPHERE),
    GEO_OPEN_NODE(),
        GEO_SCALE(LAYER_OPAQUE, 2 << 16),
        GEO_OPEN_NODE(),
            GEO_ASM(PIPE_ORANGE, geo_draw_warp_pipe),
        GEO_CLOSE_NODE(),
    GEO_CLOSE_NODE(),
    GEO_END(),
};
