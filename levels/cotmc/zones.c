#include "levels/zone_data.h"

#include "areas/1/collision.inc.c"

static const struct ZoneObject sArea1Objects[] = {
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ -4185, 1020, -47, /*angle*/ 0, 90, 0, /*behParam*/ 0x000A0000, /*beh*/ bhvAirborneWarp),
    ZONE_OBJECT(/*model*/ MODEL_NONE,       /*pos*/ 0, -200, -7000, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvHiddenRedCoinStar),
    ZONE_OBJECT(/*model*/ MODEL_CAP_SWITCH, /*pos*/ 0,  363, -6144, /*angle*/ 0, 0, 0, /*behParam*/ 0x00010000, /*beh*/ bhvCapSwitch),
    ZONE_OBJECT(/*model*/ MODEL_NONE,       /*pos*/ 0,  500, -7373, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvWaterfallSoundLoop),
    ZONE_OBJECT(/*model*/ MODEL_NONE,       /*pos*/ 0,  500,  3584, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvWaterfallSoundLoop),
    ZONE_OBJECT(MODEL_EXCLAMATION_BOX,   -20,   180,  2060, 0, 0, 0, EXCLAMATION_BOX_BP_1UP_RUNNING_AWAY << 16, bhvExclamationBox),
    ZONE_OBJECT(MODEL_RED_COIN,          980,   260, -3810, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,          540,  -361, -6340, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,          250,   450, -6400, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,         -200,  -400, -6680, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,         -300,   450, -6240, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,         -540,  -352, -5940, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,          980,   260, -3430, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_RED_COIN,          200,  -291, -5600, 0, 0, 0, 0, bhvRedCoin),
    ZONE_OBJECT(MODEL_WOODEN_SIGNPOST,   -71,    20,   720, 0, 270, 0, DIALOG_123 << 16, bhvMessagePanel),
    ZONE_OBJECT(MODEL_NONE,              -20,  -211, -3940, 0, 0, 0, 0, bhvCoinFormation),
    ZONE_OBJECT(MODEL_NONE,                0,  -170, -1660, 0, 0, 0, 0, bhvCoinFormation),
    ZONE_OBJECT(MODEL_1UP,               900,   260, -3620, 0, 0, 0, MUSHROOM_BP_REQUIRES_NONE << 16, bhv1Up),
    ZONE_OBJECT(MODEL_NONE,                0,  -450, -7000, 0, 0, 0, COIN_FORMATION_BP_SHAPE_HORIZONTAL_RING << 16, bhvCoinFormation),
    ZONE_OBJECT(MODEL_SNUFIT,           -340,   260, -2620, 0, 0, 0, 0, bhvSnufit),
    ZONE_OBJECT(MODEL_EXCLAMATION_BOX,   300,   620, -5280, 0, 0, 0, EXCLAMATION_BOX_BP_METAL_CAP << 16, bhvExclamationBox),
    ZONE_OBJECT(MODEL_NONE,              400,   256, -4300, 0, 0, 0, 0, bhvCoinFormation),
    ZONE_OBJECT(MODEL_SNUFIT,            360,   200, -1120, 0, 0, 0, 0, bhvSnufit),
    ZONE_OBJECT(MODEL_EXCLAMATION_BOX,  -360,   300,  -200, 0, 0, 0, EXCLAMATION_BOX_BP_METAL_CAP << 16, bhvExclamationBox),
    ZONE_OBJECT(MODEL_SNUFIT,          -1380,   240,   740, 0, 0, 0, 0, bhvSnufit),
    ZONE_OBJECT(MODEL_SNUFIT,          -2920,   220,   -20, 0, 0, 0, 0, bhvSnufit),
};

LEVEL_ZONE(cotmc_zone_1) = {
    .terrain = ZONE_TABLE(cotmc_seg7_collision_level),
    .objects = ZONE_TABLE(sArea1Objects),
};
