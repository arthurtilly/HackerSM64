#ifndef GOOD_EGG_HEADER_H
#define GOOD_EGG_HEADER_H

#include "types.h"
#include "level_zone.h"
#include "actors/crystal_cage/placement.h"

extern const LevelScript level_good_egg_entry[];
extern const struct CrystalCagePlacement good_egg_crystals[];
extern const GeoLayout good_egg_garden_geo[];
extern const GeoLayout good_egg_dead_tree_geo[];
extern const Collision good_egg_dead_tree_collision[];
extern Gfx good_egg_dead_tree_good_egg_dead_tree_mesh[];
extern const struct LevelZone good_egg_garden;
extern const struct GalaxyFlyIn good_egg_fly_in;
extern Gfx garden_garden_mesh[];
extern Gfx good_egg_sky_good_egg_sky_mesh[];
extern const u64 good_egg_glow_frames[][64];
extern Gfx good_egg_sun_rays[], good_egg_sun_glow_material[];
extern Gfx good_egg_flare_material[], good_egg_flare_ring[], good_egg_sun_end[];
Gfx *geo_good_egg_sun(s32 context, struct GraphNode *node, void *matrix);

#endif
