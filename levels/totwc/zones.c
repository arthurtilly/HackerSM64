#include "levels/zone_data.h"

#include "areas/1/collision.inc.c"

static const struct ZoneObject sArea1Objects[] = {
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ -4095, 2935, 0, /*angle*/ 0, 90, 0, /*behParam*/ 0x000A0000, /*beh*/ bhvFlyingWarp),
    ZONE_OBJECT(/*model*/ MODEL_NONE,       /*pos*/ 800, -1700,  0, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvHiddenRedCoinStar),
    ZONE_OBJECT(/*model*/ MODEL_CAP_SWITCH, /*pos*/   0, -2047, 10, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvCapSwitch),
    ZONE_OBJECT(MODEL_YELLOW_COIN,       -1760,  2800,   600, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,        -960,  2600,  1040, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,         -40,  2400,  1520, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,         920,  2200,  1920, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,        2080,  2000,  2080, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,        3680,  1800,  1439, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,       -1144,  -600,  2742, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,       -3056,  -200,  1310, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,       -2197,  -400,  2142, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,       -3231,   200, -1514, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,       -1485,   600, -3628, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,       -2657,   400, -2742, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,        1554,  1000, -3680, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,        3954,  1400, -1817, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_YELLOW_COIN,        2913,  1200, -2941, 0, 0, 0, 0, bhvYellowCoin),
    ZONE_OBJECT(MODEL_RED_COIN,           4500,  1600,   100, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,           -100,  -800,  3000, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,          -3500,     0,  -100, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,            100,   800, -4000, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,           4500,  1600,  -100, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,            100,  -800,  3000, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,          -3500,     0,   100, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,           -100,   800, -4000, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_NONE,                  0,   600, -4000, 0, 90, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_NONE,               4500,  1400,     0, 0, 0, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_NONE,              -3500,  -200,     0, 0, 0, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_NONE,                  0, -1000,  3000, 0, 90, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_EXCLAMATION_BOX,       0, -1760,  -600, 0, 0, 0, EXCLAMATION_BOX_BP_WING_CAP << 16, bhvExclamationBox),
};

LEVEL_ZONE(totwc_zone_1) = {
    .terrain = ZONE_TABLE(totwc_seg7_collision),
    .objects = ZONE_TABLE(sArea1Objects),
};
