#include "levels/zone_data.h"
#include "game/level_update.h"
#include "object_constants.h"
#include "actors/luma/appearance.h"
#include "levels/good_egg/header.h"
#include "levels/good_egg/start.inc.h"

DECLARE_ZONE_BANK(good_egg, 1);

static const Collision terrain[] = {
    COL_INIT(),
#include "planets/garden/collision.inc.c"
    COL_TRI_STOP(),
    COL_END(),
};

#include "placements.inc.c"
#include "rails.inc.c"

// EggStarGalaxy, Layer A ScenarioStarter, CameraSetId 2 in cameraparam.bcam.
static const struct RailCameraShot scenarioStarterCamera2[] = {
    {
        .type = CAM_TYPE_POINT_FIX, .duration = 160,
        .point = { -1724.60858f, 1694.53125f, 18687.4373f },
        .pitch = -0.020709f, .yaw = -2.40068007f - degrees_to_radians(45), .distance = 2532.95898f,
    },
    {
        .type = CAM_TYPE_OBJ_PARALLEL, .duration = 160,
        .pitch = 1.323825f, .yaw = 3.08636999f, .distance = 852.050781f,
    },
    {
        .type = CAM_TYPE_EYEPOS_FIX, .duration = 50, .blend = 120,
        .point = { -1376.055f, 1568.69922f, 5492.57587f },
    },
};

LEVEL_ZONE(good_egg_garden) = {
    .terrain = ZONE_TABLE(terrain),
    .objects = ZONE_TABLE(objects),
    .gravity = ZONE_TABLE(gravity),
    .cameras = ZONE_TABLE(cameras),
    .rails = ZONE_TABLE(rails),
    .flyIn = {
        .railId = GARDEN_RAIL_FLY_IN, .flightTicks = 350, .initialYaw = 0,
        .shots = ZONE_TABLE(scenarioStarterCamera2), .musicLeadTicks = 20,
    },
    .lights = ZONE_TABLE(lights),
    .hudCounters = HUD_DISPLAY_FLAG_COIN_COUNT | HUD_DISPLAY_FLAG_STAR_BITS,
    .modelBank = ZONE_BANK(good_egg, 1),
    .skybox = good_egg_sky_good_egg_sky_mesh,
};
