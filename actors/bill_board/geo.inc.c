const GeoLayout bill_board_geo[] = {
	GEO_SHADOW(SHADOW_CIRCLE_FIXED, 0xB4, 60),
	GEO_OPEN_NODE(),
		GEO_SCALE_WITH_DL(LAYER_OPAQUE, 32768, bill_board_SignBoard_mesh_layer_1_with_revert),
	GEO_CLOSE_NODE(),
	GEO_END(),
};
