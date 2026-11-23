#include <ultra64.h>
#include "sm64.h"
#include "geo_commands.h"
#include "game/camera.h"
#include "levels/good_egg/header.h"
#include "actors/galaxy_vegetation/geo_header.h"
#include "actors/galaxy_vegetation/geo.inc.c"

const GeoLayout good_egg_dead_tree_geo[] = {
    GEO_CULLING_SPHERE(535, 455),
    GEO_OPEN_NODE(),
        GEO_DISPLAY_LIST(LAYER_OPAQUE, good_egg_dead_tree_good_egg_dead_tree_mesh),
    GEO_CLOSE_NODE(),
    GEO_END(),
};

const GeoLayout good_egg_garden_geo[] = {
    GEO_NODE_SCREEN_AREA(10, SCREEN_CENTER_X, SCREEN_CENTER_Y, SCREEN_CENTER_X, SCREEN_CENTER_Y),
    GEO_OPEN_NODE(),
        GEO_ZBUFFER(1),
        GEO_OPEN_NODE(),
            GEO_CAMERA_FRUSTUM_WITH_FUNC(45, 100, 20000, geo_camera_fov),
            GEO_OPEN_NODE(),
                GEO_CAMERA(CAMERA_MODE_FREE_ROAM, 0, 0, 0, 0, 0, -1, geo_camera_main),
                GEO_OPEN_NODE(),
                    GEO_DISPLAY_LIST(LAYER_OPAQUE, garden_garden_mesh),
                    GEO_ASM(0, geo_cull_plant_groups),
                    GEO_RENDER_OBJ(),
                    GEO_ASM(0, geo_good_egg_sun),
                GEO_CLOSE_NODE(),
            GEO_CLOSE_NODE(),
        GEO_CLOSE_NODE(),
    GEO_CLOSE_NODE(),
    GEO_END(),
};
