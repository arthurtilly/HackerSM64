static const struct GeoMaterial galaxy_vegetation_material = { galaxy_vegetation_begin, galaxy_vegetation_end };

const GeoLayout galaxy_cut_bush_geo[] = {
	GEO_CULLING_RADIUS_FLAGS(175, GEO_FRUSTUM_SPHERE | GEO_CACHE_REST_POSE),
	GEO_OPEN_NODE(),
		GEO_DISPLAY_LIST_WITH_MATERIAL(LAYER_ALPHA, galaxy_cut_bush_dl, &galaxy_vegetation_material),
	GEO_CLOSE_NODE(),
	GEO_END(),
};

const GeoLayout galaxy_flower_geo[] = {
	GEO_CULLING_RADIUS_FLAGS(125, GEO_FRUSTUM_SPHERE | GEO_CACHE_REST_POSE),
	GEO_OPEN_NODE(),
		GEO_DISPLAY_LIST_WITH_MATERIAL(LAYER_ALPHA, galaxy_flower_dl, &galaxy_vegetation_material),
	GEO_CLOSE_NODE(),
	GEO_END(),
};

const GeoLayout galaxy_flower_blue_geo[] = {
	GEO_CULLING_RADIUS_FLAGS(125, GEO_FRUSTUM_SPHERE | GEO_CACHE_REST_POSE),
	GEO_OPEN_NODE(),
		GEO_DISPLAY_LIST_WITH_MATERIAL(LAYER_ALPHA, galaxy_flower_blue_dl, &galaxy_vegetation_material),
	GEO_CLOSE_NODE(),
	GEO_END(),
};
