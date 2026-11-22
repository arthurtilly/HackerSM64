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
#include "fly_in.inc.c"

LEVEL_ZONE(good_egg_garden) = {
    .terrain = ZONE_TABLE(terrain),
    .objects = ZONE_TABLE(objects),
    .gravity = ZONE_TABLE(gravity),
    .cameras = ZONE_TABLE(cameras),
    .flyIn = ZONE_TABLE(flyIn),
    .flyInMusicFrame = 165,
    .lights = ZONE_TABLE(lights),
    .hudCounters = HUD_DISPLAY_FLAG_COIN_COUNT | HUD_DISPLAY_FLAG_STAR_BITS,
    .modelBank = ZONE_BANK(good_egg, 1),
    .skybox = good_egg_sky_good_egg_sky_mesh,
};
