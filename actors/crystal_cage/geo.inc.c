#define CAGED_STAR_BIT(x, y, z, color) \
    GEO_BILLBOARD_WITH_ROLL(x, y, z), GEO_OPEN_NODE(), GEO_ASM(color, geo_draw_star_bit), GEO_CLOSE_NODE()

const GeoLayout crystal_cage_geo[] = {
	GEO_CULLING_SPHERE(215, 65),
	GEO_OPEN_NODE(),
		GEO_SWITCH_CASE(3, geo_switch_anim_state),
		GEO_OPEN_NODE(),
			GEO_NODE_START(), // Empty cage.
			GEO_NODE_START(),
			GEO_OPEN_NODE(),
				// Visible StarPieceDummy joints and colors from Freeze.bck.
				CAGED_STAR_BIT(-5, 106, -9, STAR_BIT_RED),
				CAGED_STAR_BIT(58, 41, 6, STAR_BIT_GREEN),
				CAGED_STAR_BIT(-63, 125, -60, STAR_BIT_YELLOW),
				CAGED_STAR_BIT(-37, 48, -47, STAR_BIT_CRYSTAL_GREEN),
				GEO_BILLBOARD_WITH_ROLL(-32, 41, 102),
				GEO_OPEN_NODE(),
					GEO_SCALE(LAYER_FORCE, 57672),
					GEO_OPEN_NODE(),
						GEO_ASM(STAR_BIT_SILVER, geo_draw_star_bit),
					GEO_CLOSE_NODE(),
				GEO_CLOSE_NODE(),
				CAGED_STAR_BIT(-46, 191, -24, STAR_BIT_PURPLE),
			GEO_CLOSE_NODE(),
#if defined(IA8_30FPS_COINS) || defined(IA8_COINS)
			GEO_BILLBOARD_WITH_ROLL(-30, 30, -30),
#else
			GEO_BILLBOARD_WITH_ROLL(-30, 101, -30),
#endif
			GEO_OPEN_NODE(),
				GEO_DISPLAY_LIST_WITH_MATERIAL(LAYER_OCCLUDE_SILHOUETTE_ALPHA, coin_meshes[COIN_YELLOW], &coin_materials[0]),
			GEO_CLOSE_NODE(),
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

#undef CAGED_STAR_BIT
