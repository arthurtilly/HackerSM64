#include "levels/zone_data.h"

#include "areas/1/collision.inc.c"

static const struct ZoneObject sArea1Objects[] = {
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ -67, 2669, -16, /*angle*/ 0, 270, 0, /*behParam*/ 0x000A0000, /*beh*/ bhvAirborneWarp),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/  3996, -2739,  5477, /*angle*/ 0, 0, 0, /*behParam*/ 0x00520000, /*beh*/ bhvPoleGrabbing),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ -2911,  3564, -3967, /*angle*/ 0, 0, 0, /*behParam*/ 0x00540000, /*beh*/ bhvPoleGrabbing),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ -3258,  3359, -3946, /*angle*/ 0, 0, 0, /*behParam*/ 0x00690000, /*beh*/ bhvPoleGrabbing),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ -2639,  3154, -4369, /*angle*/ 0, 0, 0, /*behParam*/ 0x007D0000, /*beh*/ bhvPoleGrabbing),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ -2980,  4048, -4248, /*angle*/ 0, 0, 0, /*behParam*/ 0x00240000, /*beh*/ bhvPoleGrabbing),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ -3290,  3636, -4477, /*angle*/ 0, 0, 0, /*behParam*/ 0x004D0000, /*beh*/ bhvPoleGrabbing),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ -160, 1950, -470, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvHiddenRedCoinStar),
    ZONE_OBJECT(MODEL_1UP,             -3260,  3370, -3945, 0, 0, 0, MUSHROOM_BP_REQUIRES_NONE << 16, bhv1Up),
    ZONE_OBJECT(MODEL_NONE,             2350,  2300,   240, 0, 0, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_NONE,             1710,  -650,  4850, 0, 84.375, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_NONE,            -2850,  1550,  2280, 0, 39.375, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_NONE,              -50,  2180,  1900, 0, 0, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_VERTICAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_RED_COIN,        -2560,  4600, -4800, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,          320,  1725,    40, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_1UP,             -3630,  -430,  3180, 0, 0, 0, MUSHROOM_BP_REQUIRES_NONE << 16, bhv1Up),
    ZONE_OBJECT(MODEL_EXCLAMATION_BOX, -2760,  2320, -4080, 0, 0, 0, EXCLAMATION_BOX_BP_WING_CAP << 16, bhvExclamationBox),
    ZONE_OBJECT(MODEL_EXCLAMATION_BOX, -3200,  4880, -4040, 0, 0, 0, EXCLAMATION_BOX_BP_WING_CAP << 16, bhvExclamationBox),
    ZONE_OBJECT(MODEL_EXCLAMATION_BOX,  3960,   520,   440, 0, 0, 0, EXCLAMATION_BOX_BP_WING_CAP << 16, bhvExclamationBox),
    ZONE_OBJECT(MODEL_EXCLAMATION_BOX,  3600, -2480,  5440, 0, 0, 0, EXCLAMATION_BOX_BP_WING_CAP << 16, bhvExclamationBox),
    ZONE_OBJECT(MODEL_EXCLAMATION_BOX,  -240, -1080,  4520, 0, 0, 0, EXCLAMATION_BOX_BP_WING_CAP << 16, bhvExclamationBox),
    ZONE_OBJECT(MODEL_EXCLAMATION_BOX,  -400,  1960,  -120, 0, 0, 0, EXCLAMATION_BOX_BP_WING_CAP << 16, bhvExclamationBox),
    ZONE_OBJECT(MODEL_RED_COIN,         -600, -1360,  5040, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,         3440, -2680,  5240, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,         4400,   240,    80, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,        -3640,  4600, -4200, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,         2735,  3140, -3085, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,        -2980,  3990, -4248, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_NONE,             3995, -1850,  5478, 0, 0, 0, 0, bhvHidden1upInPoleSpawner),
    ZONE_OBJECT(MODEL_EXCLAMATION_BOX, -2744,  4899, -4439, 0, 0, 0, EXCLAMATION_BOX_BP_1UP_WALKING << 16, bhvExclamationBox),
    ZONE_OBJECT(MODEL_NONE,            -3050,  2100, -4200, 0, 0, 0, (COIN_FORMATION_BP_FLYING | COIN_FORMATION_BP_SHAPE_HORIZONTAL_RING) << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_BOBOMB_BUDDY,     3684, -2712,  4660, 0, 0, 0, 0, bhvBobombBuddyOpensCannon),
    ZONE_OBJECT(MODEL_DL_CANNON_LID,    3712, -2740,  5200, 0, 0, 0, 0x00800000, bhvCannonClosed),
    ZONE_OBJECT(MODEL_DL_CANNON_LID,   -4456,   827,   191, 0, 0, 0, 0, bhvCannonClosed),
};

LEVEL_ZONE(wmotr_zone_1) = {
    .terrain = ZONE_TABLE(wmotr_seg7_collision),
    .objects = ZONE_TABLE(sArea1Objects),
};
