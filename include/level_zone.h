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

struct ZoneRailPoint {
    Vec3f pos;
    Vec3f incoming, outgoing; // Bezier handles relative to pos, in zone axes.
    f32 distance; // Cumulative rail distance, filled when the zone loads.
};

struct ZoneRail {
    u16 id, pointCount;
    const struct ZoneRailPoint *points;
};

#define ZONE_RAIL(id, points) { (id), ARRAY_COUNT(points), (points) }

struct RailCameraShot {
    Vec3f point; // Zone-space focus for POINT_FIX or eye for EYEPOS_FIX.
    f32 pitch, yaw, distance; // Radians in the zone or OBJ_PARALLEL target frame.
    u16 duration, blend; // Galaxy's evfrm and camint, in 60 Hz ticks.
    u8 type;
};

struct GalaxyFlyIn {
    struct ZoneTable shots;
    u16 railId, flightTicks;
    s16 initialYaw;
    u16 musicLeadTicks;
};

struct LevelZone {
    struct ZoneTable terrain;
    struct ZoneTable objects;
    struct ZoneTable gravity;
    struct ZoneTable cameras;
    struct ZoneTable surfaceRooms; // Visibility and event tags for the original indoor maps.
    struct { u8 *start, *end; } modelBank;
    const Gfx *skybox; // Camera-relative shell authored in galaxy axes.
    struct ZoneTable lights;
    struct ZoneTable rails;
    u16 hudCounters; // Currency counters shown even with an empty wallet.
    struct GalaxyFlyIn flyIn;
};

enum ZoneLightShape {
    ZONE_LIGHT_BOX,
    ZONE_LIGHT_CYLINDER,
    ZONE_LIGHT_DEFAULT,
};

// First containing volume wins. Put the stage default last.
struct ZoneLight {
    Vec3f center, halfSize;
    union {
        Vec3s angle;
        Quat worldToBox;
    };
    ColorRGB color;
    u8 transitionFrames;
    u8 shape;
    ColorRGBA strongColor; // Optional tint for Galaxy's Strong light group. Zero alpha inherits color.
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
    ZONE_GRAVITY_POINT,
    ZONE_GRAVITY_DISC,
    ZONE_GRAVITY_PARALLEL_BOX,
    ZONE_GRAVITY_SEGMENT,
};

enum ZoneGravityFlags {
    ZONE_GRAVITY_INVERSE       = 1 << 0,
    ZONE_GRAVITY_ONE_SIDED     = 1 << 1,
    ZONE_GRAVITY_NO_RIM        = 1 << 2,
    ZONE_GRAVITY_NO_START_CAP  = 1 << 3,
    ZONE_GRAVITY_NO_END_CAP    = 1 << 4,
};

enum ZoneGravityDistanceAxis {
    ZONE_GRAVITY_CONSTANT,
    ZONE_GRAVITY_DISTANCE_X,
    ZONE_GRAVITY_DISTANCE_Y,
    ZONE_GRAVITY_DISTANCE_Z,
};

struct ZoneGravity {
    union { Vec3f center, base; }; // Boxes and segments start at their base and extend along local +Y.
    union { f32 radius, rangeSq; }; // Zero radius is unbounded. Prepared in place on load.
    f32 distant; // Galaxy's distance offset for range and falloff.
    s16 priority;
    u8 type, flags;
    union {
        Vec3f down;    // Direction for parallel fields.
        Vec3s angle;   // X-Y-Z placement rotation in engine angles.
        Quat rotation; // Prepared local-to-area rotation.
    };
    union {
        struct {
            f32 extent; // Disc radius or segment length.
            union { s16 arcDegrees; f32 sectorCosSq; }; // Zero or 360 degrees covers all sides.
        };
        struct {
            Vec3f halfSize;
            s16 baseDistance;
            u8 distanceAxis;
        } box;
    };
};

enum ZoneCameraType {
    CAM_TYPE_FOLLOW,
    CAM_TYPE_WONDER_PLANET,
    CAM_TYPE_TOWER,
    CAM_TYPE_EYEPOS_FIX,
    CAM_TYPE_XZ_PARA,
    CAM_TYPE_POINT_FIX,
    CAM_TYPE_OBJ_PARALLEL,
};

enum CameraEyeUp {
    CAM_EYE_UP_ZONE,
    CAM_EYE_UP_TURN,
    CAM_EYE_UP_PLAYER,
};

enum ZoneCameraFlags {
    ZONE_CAMERA_CYLINDER = 1 << 0, // Radius in halfSize[0], half-height in halfSize[1].
    ZONE_CAMERA_TARGET_OFFSET = 1 << 1,
    ZONE_CAMERA_INVERT_UP = 1 << 2, // Half-turn roll about the sightline.
    ZONE_CAMERA_START = 1 << 3, // Initial view before entering the gameplay volumes.
    ZONE_CAMERA_NO_COLLISION = 1 << 4,
    ZONE_CAMERA_FOLLOW_GRAVITY = 1 << 5, // Orbit in Mario's gravity frame.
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
    union {
        struct {
            Vec3s towerPoint; // A point on the tower axis in area coordinates.
            Vec3s towerAxis;  // Direction in the camera frame. Zero uses its +Y axis.
        };
        struct {
            Vec3s eyePos; // Area coordinates, independent of the trigger box.
            u8 eyeUp;     // CameraEyeUp.
        };
        struct {
            s16 azimuth;  // Galaxy angleA. Zero places the eye on local -X.
            u16 distance;
            u8 allowTurn;
        };
    };
    Vec3s targetOffset; // From Mario in area axes, or in his frame with FOLLOW_GRAVITY.
    s16 forwardOffset;  // Additional displacement along Mario's facing direction.
    s16 pitch; // Elevation, or minimum elevation for Wander Planet.
    u8 type;
    u8 transitionFrames; // Zero uses the normal 16-frame blend.
    u8 flags;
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
