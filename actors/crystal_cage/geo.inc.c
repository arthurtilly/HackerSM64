const GeoLayout crystal_cage_geo[] = {
	GEO_NODE_START(),
	GEO_OPEN_NODE(),
		GEO_SWITCH_CASE(3, geo_switch_anim_state),
		GEO_OPEN_NODE(),
			GEO_NODE_START(), // Empty cage.
			GEO_NODE_START(),
			GEO_OPEN_NODE(),
				// Visible StarPieceDummy joints and colors from Freeze.bck.
				GEO_BILLBOARD_WITH_ROLL_AND_DL(LAYER_OCCLUDE_SILHOUETTE_ALPHA, -5, 106, -9, star_bit_draws[4][0]),
				GEO_BILLBOARD_WITH_ROLL_AND_DL(LAYER_OCCLUDE_SILHOUETTE_ALPHA, 58, 41, 6, star_bit_draws[2][0]),
				GEO_BILLBOARD_WITH_ROLL_AND_DL(LAYER_OCCLUDE_SILHOUETTE_ALPHA, -63, 125, -60, star_bit_draws[1][0]),
				GEO_BILLBOARD_WITH_ROLL_AND_DL(LAYER_OCCLUDE_SILHOUETTE_ALPHA, -37, 48, -47, crystal_green_star_bit),
				GEO_BILLBOARD_WITH_ROLL(-32, 41, 102),
				GEO_OPEN_NODE(),
					GEO_SCALE_WITH_DL(LAYER_OCCLUDE_SILHOUETTE_ALPHA, 57672, star_bit_draws[5][0]),
				GEO_CLOSE_NODE(),
				GEO_BILLBOARD_WITH_ROLL_AND_DL(LAYER_OCCLUDE_SILHOUETTE_ALPHA, -46, 191, -24, star_bit_draws[0][0]),
			GEO_CLOSE_NODE(),
#if defined(IA8_30FPS_COINS)
			GEO_BILLBOARD_WITH_ROLL_AND_DL(LAYER_OCCLUDE_SILHOUETTE_ALPHA, -30, 30, -30, coin_seg3_dl_yellow_0),
#elif defined(IA8_COINS)
			GEO_BILLBOARD_WITH_ROLL_AND_DL(LAYER_OCCLUDE_SILHOUETTE_ALPHA, -30, 30, -30, coin_seg3_dl_yellow_front),
#else
			GEO_BILLBOARD_WITH_ROLL_AND_DL(LAYER_OCCLUDE_SILHOUETTE_ALPHA, -30, 101, -30, coin_seg3_dl_yellow_front),
#endif
		GEO_CLOSE_NODE(),
		GEO_SCALE(LAYER_FORCE, 0x20000),
		GEO_OPEN_NODE(),
			GEO_DISPLAY_LIST(LAYER_OPAQUE, crystal_cage_roots),
			GEO_DISPLAY_LIST(LAYER_TRANSPARENT, crystal_cage_crystal_cage_mesh_layer_5_with_revert),
			GEO_DISPLAY_LIST(LAYER_OPAQUE, crystal_cage_Rear_crystal_wall_mesh_layer_1_with_revert),
		GEO_CLOSE_NODE(),
	GEO_CLOSE_NODE(),
	GEO_END(),
};
