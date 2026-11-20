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
    struct ZoneTable cameras;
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

enum ZoneCameraType {
    CAM_TYPE_FOLLOW,
    CAM_TYPE_WONDER_PLANET,
    CAM_TYPE_TOWER,
};

struct ZoneCamera {
    Vec3s center;
    Vec3s halfSize; // Zero for an unbounded volume.
    union {
        Vec3s boxAngle; // Z-X-Y rotation of the trigger box.
        Quat worldToBox; // Prepared in place when the area loads.
    };
    Vec3s angle; // Orientation of the camera's frame, independent of the box.
    s16 priority;
    u16 nearDistance, farDistance; // Zero uses the normal zoom settings.
    Vec3s towerPoint; // A point on the tower axis in area coordinates.
    Vec3s towerAxis;  // Direction in the camera frame. Zero uses its +Y axis.
    s16 pitch;        // Tower elevation or minimum planet elevation, in engine angles.
    u8 type;
    u8 transitionFrames; // Zero uses the normal 16-frame blend.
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
