#include "actors/galaxy_goomba/motion.h"

const GeoLayout galaxy_goomba_geo[] = {
	GEO_CULLING_SPHERE(85, 20),
	GEO_OPEN_NODE(),
		GEO_SHADOW(SHADOW_CIRCLE_4_VERTS, 0x96, 100),
		GEO_OPEN_NODE(),
			GEO_SCALE(LAYER_FORCE, 16384),
			GEO_OPEN_NODE(),
				GEO_ASM(0, geo_galaxy_goomba_prepare),
				GEO_ANIMATED_PART(LAYER_OPAQUE, 0, 52, 0, galaxy_goomba_Body_mesh_layer_1),
				GEO_OPEN_NODE(),
					GEO_ANIMATED_PART(LAYER_OPAQUE, 60, -25, -23, galaxy_goomba_Foot_L_mesh_layer_1),
					GEO_ANIMATED_PART(LAYER_OPAQUE, -60, -25, -23, galaxy_goomba_Foot_R_mesh_layer_1),
					GEO_ANIMATED_PART(LAYER_OPAQUE, 0, 74, -1, galaxy_goomba_Head_mesh_layer_1_with_revert),
				GEO_CLOSE_NODE(),
			GEO_CLOSE_NODE(),
		GEO_CLOSE_NODE(),
	GEO_CLOSE_NODE(),
	GEO_END(),
};
