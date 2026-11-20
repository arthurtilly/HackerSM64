#include "levels/zone_data.h"

#include "areas/1/collision.inc.c"

static const struct ZoneObject sArea1Objects[] = {
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ 0, -1535, 0, /*angle*/ 0, 90, 0, /*behParam*/ 0x000A0000, /*beh*/ bhvSwimmingWarp),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ 0, -1000, 0, /*angle*/ 0, 0, 0, /*behParam*/ 0x00100000, /*beh*/ bhvFishSpawner),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ 0, -1000, 0, /*angle*/ 0, 0, 0, /*behParam*/ 0x00020000, /*beh*/ bhvFishSpawner),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ 0, -4250, 0, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvHiddenRedCoinStar),
    ZONE_OBJECT(MODEL_NONE,     -1000, -4080, -1740, 0, 0, 0, FISH_SPAWNER_BP_FEW_CYAN << 16, bhvFishSpawner),
    ZONE_OBJECT(MODEL_NONE,         0, -3500,     0, 0, 0, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_HORIZONTAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_1UP,          0, -3800,     0, 0, 0, 0, 0x00010000, bhvHidden1up),
    ZONE_OBJECT(MODEL_NONE,         0, -3500,     0, 0, 0, 0, 0, bhvHidden1upTrigger),
    ZONE_OBJECT(MODEL_NONE,      1500, -2400,     0, 0, 0, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_NONE,         0, -2400,  1500, 0, 90, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_NONE,     -1500, -2400,     0, 0, 0, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_NONE,         0, -2400, -1500, 0, 90, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_NONE,      1927, -2909,     0, 0, 0, 0, FISH_SPAWNER_BP_FEW_BLUE << 16, bhvFishSpawner),
    ZONE_OBJECT(MODEL_RED_COIN,  1500, -2200,     0, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,     0, -2200,  1500, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN, -1500, -2200,     0, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,     0, -2200, -1500, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,  2400, -4607, -2400, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,  2400, -4607,  2400, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN, -2400, -4607,  2400, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN, -2400, -4607, -2400, 0, 0, 0, 0, bhvRedCoin),
};

LEVEL_ZONE(sa_zone_1) = {
    .terrain = ZONE_TABLE(sa_seg7_collision),
    .objects = ZONE_TABLE(sArea1Objects),
};
