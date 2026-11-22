#include "sm64.h"
#include "behavior_data.h"
#include "level_commands.h"
#include "model_ids.h"
#include "seq_ids.h"
#include "surface_terrains.h"
#include "segment_symbols.h"
#include "game/level_update.h"
#include "actors/common0.h"
#include "actors/common1.h"
#include "actors/galaxy.h"
#include "actors/galaxy_vegetation/geo_header.h"
#include "levels/good_egg/header.h"
#include "levels/good_egg/start.inc.h"

// The underside gravity flip preserves forward. The upright prop's +Z faces garden -Z at Wii yaw zero.
#define DEAD_TREE(x, y, z, yaw) OBJECT(MODEL_GOOD_EGG_DEAD_TREE, x, y, z, 0, (yaw) - 180, 0, 0, bhvGoodEggDeadTree)

const LevelScript level_good_egg_entry[] = {
    INIT_LEVEL(),
    LOAD_COMMON0(),
    LOAD_GROUPA(galaxy),
    ALLOC_LEVEL_POOL(),
    MARIO(MODEL_MARIO, 1, bhvMario),
    LOAD_MODEL_FROM_GEO(MODEL_EXCLAMATION_BOX, exclamation_box_geo),
    LOAD_MODEL_FROM_GEO(MODEL_GOOMBA, galaxy_goomba_geo),
    LOAD_MODEL_FROM_GEO(MODEL_OCTOOMBA, octoomba_geo),
    LOAD_MODEL_FROM_GEO(MODEL_LUMA, luma_geo),
    LOAD_MODEL_FROM_GEO(MODEL_SLING_STAR, sling_star_geo),
    LOAD_MODEL_FROM_GEO(MODEL_CRYSTAL_CAGE, crystal_cage_geo),
    LOAD_MODEL_FROM_GEO(MODEL_CRYSTAL_CAGE_BROKEN, crystal_cage_broken_geo),
    LOAD_MODEL_FROM_GEO(MODEL_CRYSTAL_CAGE_CHUNK, crystal_cage_chunk_geo),
    LOAD_MODEL_FROM_GEO(MODEL_GALAXY_CUT_BUSH, galaxy_cut_bush_geo),
    LOAD_MODEL_FROM_GEO(MODEL_GALAXY_FLOWER, galaxy_flower_geo),
    LOAD_MODEL_FROM_GEO(MODEL_GALAXY_FLOWER_BLUE, galaxy_flower_blue_geo),
    LOAD_MODEL_FROM_GEO(MODEL_GOOD_EGG_DEAD_TREE, good_egg_dead_tree_geo),
    LOAD_MODEL_FROM_GEO(MODEL_GOOD_EGG_GREEN_PIPE, tall_warp_pipe_geo),
    LOAD_MODEL_FROM_GEO(MODEL_GOOD_EGG_ORANGE_PIPE, orange_warp_pipe_geo),
    AREA(1, good_egg_garden_geo),
        ZONE(&good_egg_garden),
        GARDEN_SYSTEM,
        OBJECT(MODEL_SLING_STAR, -1479, -3178, 306, 0, 0, 0, SLING_STAR_FROM_LUMA | SLING_STAR_SPEED(40), bhvSlingStar),
        DEAD_TREE(   -4, -361,  1504,  0),
        DEAD_TREE(-2186, -431,  1504, 90),
        DEAD_TREE( -831, -411, -1225, 35),
        DEAD_TREE(-2576, -381,  -676, 90),
        WARP_NODE(0x0A, LEVEL_GOOD_EGG, 1, 0x0A, WARP_NO_CHECKPOINT),
        WARP_NODE(0x10, LEVEL_GOOD_EGG, 1, 0x11, WARP_NO_CHECKPOINT),
        WARP_NODE(0x11, LEVEL_GOOD_EGG, 1, 0x10, WARP_NO_CHECKPOINT),
        // Join the roof and underside until the bonus room is available.
        WARP_NODE(0x12, LEVEL_GOOD_EGG, 1, 0x13, WARP_NO_CHECKPOINT),
        WARP_NODE(0x13, LEVEL_GOOD_EGG, 1, 0x12, WARP_NO_CHECKPOINT),
        WARP_NODE(WARP_NODE_DEATH, LEVEL_GOOD_EGG, 1, 0x0B, WARP_NO_CHECKPOINT),
        SET_BACKGROUND_MUSIC(0, SEQ_LEVEL_GOOD_EGG),
        TERRAIN_TYPE(TERRAIN_GRASS),
    END_AREA(),
    FREE_LEVEL_POOL(),
    GARDEN_MARIO_POS,
    CALL(0, lvl_init_or_update),
    CALL_LOOP(1, lvl_init_or_update),
    CLEAR_LEVEL(),
    SLEEP_BEFORE_EXIT(1),
    EXIT(),
};
