#include "levels/zone_data.h"

#include "areas/1/collision.inc.c"

static const struct ZoneObject sArea1Objects[] = {
    ZONE_OBJECT(/*model*/ MODEL_NONE, /*pos*/ 0, 1307, 0, /*angle*/ 0, 180, 0, /*behParam*/ 0x000A0000, /*beh*/ bhvSpinAirborneCircleWarp),
    ZONE_OBJECT(MODEL_BOWSER,                0,   300, -1000, 0, 0, 0, BOWSER_BP_BITDW << 16, bhvBowser),
    ZONE_OBJECT(MODEL_BOWSER_BOMB,       -2949,   589,     0, 0, 0, 0, 0, bhvBowserBomb),
    ZONE_OBJECT(MODEL_BOWSER_BOMB,           0,   589,  2949, 0, 0, 0, 0, bhvBowserBomb),
    ZONE_OBJECT(MODEL_BOWSER_BOMB,           0,   589, -2949, 0, 0, 0, 0, bhvBowserBomb),
    ZONE_OBJECT(MODEL_BOWSER_BOMB,        2949,   589,     0, 0, 0, 0, 0, bhvBowserBomb),
};

LEVEL_ZONE(bowser_1_zone_1) = {
    .terrain = ZONE_TABLE(bowser_1_seg7_collision_level),
    .objects = ZONE_TABLE(sArea1Objects),
};
