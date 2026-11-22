const GeoLayout butterfly_geo[] = {
	// Eight exported units per world unit.
	GEO_SCALE(LAYER_OPAQUE, 8192),
	GEO_OPEN_NODE(),
		GEO_ANIMATED_PART(LAYER_ALPHA, 0, 0, 0, NULL),
		GEO_OPEN_NODE(),
			GEO_SWITCH_CASE(4, geo_switch_anim_state),
			GEO_OPEN_NODE(),
				GEO_DISPLAY_LIST(LAYER_ALPHA, butterfly_golden_violet),
				GEO_DISPLAY_LIST(LAYER_ALPHA, butterfly_crimson_cyan),
				GEO_DISPLAY_LIST(LAYER_ALPHA, butterfly_scarlet_indigo),
				GEO_DISPLAY_LIST(LAYER_ALPHA, butterfly_leaf_green),
			GEO_CLOSE_NODE(),
			GEO_ANIMATED_PART(LAYER_ALPHA, 0, 0, 0, galaxy_butterfly_Wing_L_mesh_layer_4),
			GEO_ANIMATED_PART(LAYER_ALPHA, 0, 0, 0, galaxy_butterfly_Wing_R_mesh_layer_4_with_revert),
		GEO_CLOSE_NODE(),
	GEO_CLOSE_NODE(),
	GEO_END(),
};
