#ifndef LEVEL_ZONE_H
#define LEVEL_ZONE_H

#include "types.h"

// Tables in levels/<level>/zones.c are addressed by ROM offset on the N64.
// Only the descriptor is part of the resident level script.
struct ZoneTable {
    const void *data;
    u32 size;
};

#define ZONE_TABLE(array) { (array), sizeof(array) }
#define LEVEL_ZONE(name) const struct LevelZone name __attribute__((section(".zone_headers")))

// Optional segment 7 bank built from levels/<level>/areas/<area>/leveldata.c.
#define DECLARE_ZONE_BANK(level, area) extern u8 _##level##_area_##area##SegmentRomStart[], _##level##_area_##area##SegmentRomEnd[]
#define ZONE_BANK(level, area) { _##level##_area_##area##SegmentRomStart, _##level##_area_##area##SegmentRomEnd }

struct LevelZone {
    struct ZoneTable terrain;
    struct ZoneTable objects;
    struct ZoneTable gravity;
    struct ZoneTable surfaceRooms; // Visibility and event tags for the original indoor maps.
    struct { u8 *start, *end; } modelBank;
};

struct ZoneObject {
    Vec3s pos;
    Vec3s angle;
    ModelID16 model;
    u8 acts;
    u32 params;
    const BehaviorScript *behavior;
};

#define ZONE_OBJECT_WITH_ACTS(model, x, y, z, rx, ry, rz, params, behavior, acts) \
    { { x, y, z }, { DEGREES(rx), DEGREES(ry), DEGREES(rz) }, model, acts, params, behavior }
#define ZONE_OBJECT(model, x, y, z, rx, ry, rz, params, behavior) \
    ZONE_OBJECT_WITH_ACTS(model, x, y, z, rx, ry, rz, params, behavior, ALL_ACTS)

enum ZoneGravityType {
    ZONE_GRAVITY_PARALLEL,
    ZONE_GRAVITY_POINT
};

struct ZoneGravity {
    Vec3f center;
    f32 radius;    // Zero covers the whole zone.
    Vec3f down;    // Unit direction for parallel fields.
    s16 priority;  // Equal priorities combine.
    u8 type;
};

// Local axes are the gameplay axes. This placement is used only between systems.
struct PlanetSystem {
    struct PlanetSystem *next;
    Vec3i origin;
    Quat rotation;
    Gfx *distantModel;
    u16 skyGroup;
};

#endif
