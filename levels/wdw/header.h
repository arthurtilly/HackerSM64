#ifndef WDW_HEADER_H
#define WDW_HEADER_H

#include "types.h"
#include "game/moving_texture.h"

#define WDW_TOWN_MAX_X 2304
#define WDW_TOWN_MAX_Y (-128)

static inline s32 wdw_is_downtown(const Vec3f pos) {
    return pos[1] <= WDW_TOWN_MAX_Y && pos[0] <= WDW_TOWN_MAX_X;
}

extern const struct LevelZone wdw_zone_1;

// geo
extern const GeoLayout wdw_geo_000580[];
extern const GeoLayout wdw_geo_000598[];
extern const GeoLayout wdw_geo_0005C0[];
extern const GeoLayout wdw_geo_0005E8[];
extern const GeoLayout wdw_geo_000610[];
extern const GeoLayout wdw_geo_000628[];
extern const GeoLayout wdw_geo_000640[];
extern const GeoLayout wdw_geo_000658[];

// leveldata
extern const Gfx wdw_seg7_dl_07009AB0[];
extern const Gfx wdw_seg7_dl_0700A138[];
extern const Gfx wdw_seg7_dl_07011E48[];
extern const Gfx wdw_seg7_dl_07012258[];
extern const Gfx wdw_seg7_dl_07012798[];
extern const Gfx wdw_seg7_dl_07012908[];
extern const Gfx wdw_seg7_dl_07012B90[];
extern const Gfx wdw_seg7_dl_07012E88[];
extern const Gfx wdw_seg7_dl_070131B8[];
extern const Gfx wdw_seg7_dl_07013490[];
extern const Gfx wdw_seg7_dl_07013B70[];
extern const Gfx wdw_seg7_dl_07013E40[];
extern const Gfx wdw_seg7_dl_070140E0[];
extern const Collision wdw_seg7_collision_square_floating_platform[];
extern const Collision wdw_seg7_collision_arrow_lift[];
extern const Collision wdw_seg7_collision_070184C8[];
extern const Collision wdw_seg7_collision_hidden_platform[];
extern const Collision wdw_seg7_collision_express_elevator_platform[];
extern const Collision wdw_seg7_collision_rect_floating_platform[];
extern const Collision wdw_seg7_collision_rotating_platform[];
extern const struct MovtexQuadCollection wdw_movtex_water[];

// script
extern const LevelScript level_wdw_entry[];

#endif
