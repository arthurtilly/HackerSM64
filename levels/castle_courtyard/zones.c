#include "levels/zone_data.h"

#include "areas/1/collision.inc.c"

static const struct ZoneObject sArea1Objects[] = {
    ZONE_OBJECT(/*model*/ MODEL_BOO,  /*pos*/ -2360, -100, -2712, /*angle*/ 0,   0, 0, /*behParam*/ 0x01050000, /*beh*/ bhvBooWithCage),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/     0,   51, -1000, /*angle*/ 0, 180, 0, /*behParam*/ 0x000A0000, /*beh*/ bhvLaunchStarCollectWarp),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/     0,   51, -1000, /*angle*/ 0, 180, 0, /*behParam*/ 0x000B0000, /*beh*/ bhvLaunchDeathWarp),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/     0, 200, -1652, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvAmbientSounds),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ -2700,   0, -1652, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvBirdsSoundLoop),
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/  2700,   0, -1652, /*angle*/ 0, 0, 0, /*behParam*/ 0x00010000, /*beh*/ bhvBirdsSoundLoop),
    ZONE_OBJECT(/*model*/ MODEL_BOO, /*pos*/ -3217, 100,  -101, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvCourtyardBooTriplet),
    ZONE_OBJECT(/*model*/ MODEL_BOO, /*pos*/  3317, 100, -1701, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvCourtyardBooTriplet),
    ZONE_OBJECT(/*model*/ MODEL_BOO, /*pos*/   -71,   1, -1387, /*angle*/ 0, 0, 0, /*behParam*/ 0x00000000, /*beh*/ bhvCourtyardBooTriplet),
    ZONE_OBJECT(MODEL_WOODEN_SIGNPOST,        -300,     0, -3600, 0, 0, 0, DIALOG_160 << 16, bhvMessagePanel),
    ZONE_OBJECT(MODEL_WOODEN_SIGNPOST,         300,     0, -3600, 0, 0, 0, DIALOG_102 << 16, bhvMessagePanel),
    ZONE_OBJECT(MODEL_WOODEN_SIGNPOST,       -3180,    20,   330, 0, 135, 0, DIALOG_159 << 16, bhvMessagePanel),
    ZONE_OBJECT(MODEL_WOODEN_SIGNPOST,        3180,    20,   330, 0, 225, 0, DIALOG_158 << 16, bhvMessagePanel),
    ZONE_OBJECT(MODEL_COURTYARD_WOODEN_DOOR,     0,     0,   461, 0, 0, 0, 0x00010000, bhvDoorWarp),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,  -1868,  -214,   -45, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,  -2820,  -214, -1317, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,  -2446,  -214, -1786, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,  -2732,  -214, -2166, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,  -1640,  -214, -3228, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,  -2537,  -214,  -759, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,    824,    10, -3633, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,   2042,  -214, -3032, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,   2444,  -214, -2330, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,   2769,  -214, -1523, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,   -817,    10, -3630, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,   2382,  -214,  -843, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,   1681,  -214,  -132, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,   -820,    10,   201, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,    818,    10,   203, 0, 0, 0, 0, bhvTree),
    ZONE_OBJECT(MODEL_COURTYARD_SPIKY_TREE,   2272,  -214, -1432, 0, 0, 0, 0, bhvTree),
};

LEVEL_ZONE(castle_courtyard_zone_1) = {
    .terrain = ZONE_TABLE(castle_courtyard_seg7_collision),
    .objects = ZONE_TABLE(sArea1Objects),
};
