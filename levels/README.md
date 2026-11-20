# Level zones

A zone is the unit of simulation and loading. Put planets that Mario can walk, jump or fall between in one zone. Give another system its own zone when travel to it can switch the active collision and actors. An interior uses the same loader and can have its own geometry, camera and skybox.

## Coordinates and travel

Author terrain, objects, gravity fields, camera paths and warp destinations relative to the center of their zone. Mario's position stays in that frame for the whole visit. A system's placement in the galaxy has a signed 32-bit integer center and a rotation. The renderer subtracts the centers before converting to floats and expresses the result in the active system's axes.

Two exterior systems can see each other's opaque distant models when they share a nonzero sky group. Put those small display lists and any vertices or textures they reference in a level-resident segment. For example, `geo.c` can hold them in segment 0x0E. The active system draws its usual detailed geo layout. An area without `PLANET_SYSTEM` draws just its own scene and backdrop.

```c
AREA(1, garden_geo),
    ZONE(&garden),
    PLANET_SYSTEM(1, 2000000000, 0, 0, 0, 0, 0, garden_distant_dl),
    WARP_NODE(0x20, LEVEL_EXAMPLE, 2, 0x0A, WARP_NO_CHECKPOINT),
END_AREA(),
AREA(2, moon_geo),
    ZONE(&moon),
    PLANET_SYSTEM(1, 2000024000, 0, -8000, 0, 90, 0, moon_distant_dl),
    WARP_NODE(0x30, LEVEL_EXAMPLE, 3, 0x0A, WARP_NO_CHECKPOINT),
END_AREA(),
AREA(3, cavern_geo),
    ZONE(&cavern),
END_AREA(),
```

A warp uses the destination marker's local position and facing. In this example, the moon and cavern each need a marker with warp ID 0x0A. The same zone descriptor can serve multiple placements, each with its own area ID and revisit state.

## Zone data and memory

Define the zone in `levels/<level>/zones.c` and declare it in the level header. Each table is optional. This example gives a small moon radial gravity and a stronger parallel field around its landing pad.

```c
#include "levels/zone_data.h"
#include "areas/2/collision.inc.c"

static const struct ZoneObject moonObjects[] = {
    ZONE_OBJECT(MODEL_NONE, 0, 640, 0, 0, 90, 0, 0x000A0000, bhvInstantActiveWarp),
};

static const struct ZoneGravity moonGravity[] = {
    { .center = { 0, 0, 0 }, .type = ZONE_GRAVITY_POINT },
    { .center = { 0, 640, 0 }, .radius = 300, .down = { 0, -1, 0 },
      .priority = 1, .type = ZONE_GRAVITY_PARALLEL },
};

static const struct ZoneCamera moonCameras[] = {
    { .type = CAM_TYPE_WONDER_PLANET, .nearDistance = 500, .farDistance = 1400,
      .pitch = DEGREES(35) },
    { .type = CAM_TYPE_TOWER, .center = { 800, 640, 0 }, .halfSize = { 400, 800, 400 },
      .towerPoint = { 740, 0, 0 }, .pitch = DEGREES(15), .priority = 1 },
    { .type = CAM_TYPE_FOLLOW, .center = { 0, 640, 0 }, .halfSize = { 350, 200, 600 },
      .boxAngle = { 0, DEGREES(30), 0 }, .angle = { 0, 0, DEGREES(90) },
      .priority = 2, .nearDistance = 450, .farDistance = 1200 },
};

LEVEL_ZONE(moon) = {
    .terrain = ZONE_TABLE(moon_collision),
    .objects = ZONE_TABLE(moonObjects),
    .gravity = ZONE_TABLE(moonGravity),
    .cameras = ZONE_TABLE(moonCameras),
};
```

A positive radius bounds a field to a sphere. Radius zero covers the entire zone. Point fields pull toward their center. Parallel fields take a unit down vector. At a position, the highest-priority fields contribute and equal priorities combine. The fallback is local down `(0, -1, 0)`, which all stock maps use without a gravity table.

### Camera zones

Mario's position selects the highest-priority camera box containing him. The first entry wins a tie. Give a box a `center` and three positive half-extents in area coordinates. `boxAngle` rotates the box about its center. All-zero half-extents cover the whole area. Every stock area uses the shared, unbounded, upright Follow camera, which also fills gaps between authored boxes.

| Camera type | Placement and behavior |
| --- | --- |
| `CAM_TYPE_FOLLOW` | `angle` orients the camera frame. Local +Y is up and +Z is yaw zero. Mario's movement turns the camera as he travels past it. When he stops, it eases behind him. Lakitu's view holds the selected bearing. |
| `CAM_TYPE_WONDER_PLANET` | Wander Planet uses Mario's gravity to measure elevation. In Mario view at wide zoom, he can move between `nearDistance` and `farDistance` before the camera has to move. Close zoom holds the near distance. Lakitu view holds the selected orbit. The horizon follows changes in sightline as Mario circles the planet. Switching back to Mario view with R recenters behind him and levels the horizon. `pitch` sets the minimum elevation and defaults to 45 degrees. |
| `CAM_TYPE_TOWER` | The camera looks inward from Mario's side of an axis through `towerPoint` in area coordinates. `towerAxis` is a direction in the camera frame. Its default is local +Y. The frame's `angle` sets the horizon independently of the tower axis. `pitch` raises the eye above the outward radial direction. C-left and C-right turn in 45-degree steps up to 90 degrees either side. |

Use engine angles for `pitch` and the Z-X-Y rotations. Zero zoom distances select the defaults. On entry, `transitionFrames` blends the view rotation, distance and focus around Mario. Zero selects 16 frames. Crossing another boundary during the blend starts from the current view.

Only the current zone has a live scene graph, camera, collision BVH, actors, gravity fields and camera boxes. The loader releases the source triangle and placement tables after use. The level keeps its warp definitions. Visited zones retain a byte of respawn state per object placement and their water heights. The original castle, haunted house and Hazy Maze Cave also use their surface tags for indoor visibility and events.

For large systems, put detailed models, textures and moving-object collision in `levels/<level>/areas/<id>/leveldata.c`. The build packs it as a separate segment 7 bank. In `zones.c`, add `DECLARE_ZONE_BANK(level, id);` and set `.modelBank = ZONE_BANK(level, id)` on the descriptor. That bank lives in RAM only while the zone is active. Stock courses keep their shared level art and actor libraries. A zone with its own bank can still refer to assets in shared texture and actor segments.

## Porting a Galaxy stage

| Galaxy data | Native representation |
| --- | --- |
| Scenario archive `ZoneList` and `ScenarioData` | Read the participating zones and each mission's layer masks. Include Common and the enabled LayerA through LayerP entries. |
| `StageObjInfo` | Compose parent and child placements during conversion. Choose the system center once. Keep each member's geometry and placements relative to that center. Convert rotation to the engine's Z-X-Y convention, in degrees for `PLANET_SYSTEM`. |
| `ObjInfo`, `StartInfo`, `MapPartsInfo` | Map actors and spawn points to behaviors and warp markers. Bake static map parts into local geometry and collision. Use zone objects for moving parts. |
| `AreaObjInfo` camera volumes and `CameraParam.bcam` | Resolve the volume's camera ID in its Galaxy zone. Convert the trigger to a centered box. Follow and Tower take their frame from the placed Galaxy zone. Convert Tower's point to area coordinates and its axis to that frame. Wander Planet uses Galaxy's data name `CAM_TYPE_WONDER_PLANET`. |
| `PlanetObjInfo` | Map supported point and parallel gravity objects to local fields. More specialized Galaxy gravity shapes need their own implementation. |

When several missions share collision, combine the active missions for each placement in `ZONE_OBJECT_WITH_ACTS`. For a mission that changes terrain or gravity, select the corresponding zone descriptor in the level script. Galaxy object names, behavior parameters and art still need a mapping to native assets.

Galaxy's cube camera selects the camera parameter entry. Follow computes its orbit in the placed zone's frame. Wander Planet carries the horizon around the target, and Tower projects the target off its axis. [CubeCamera](https://github.com/SMGCommunity/Petari/blob/master/src/Game/AreaObj/CubeCamera.cpp) [CameraManGame](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Camera/CameraManGame.cpp) [CameraFollow](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Camera/CameraFollow.cpp) [CameraWonderPlanet](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Camera/CameraWonderPlanet.cpp) [CameraTower](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Camera/CameraTower.cpp)

The stage loader and editor show how the source archives organize placements and layers. [Galaxy stage loader](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Scene/StageDataHolder.cpp) [Whitehole scenario reader](https://github.com/SMGCommunity/Whitehole-Neo/blob/master/src/whitehole/smg/GalaxyArchive.java) [Whitehole zone reader](https://github.com/SMGCommunity/Whitehole-Neo/blob/master/src/whitehole/smg/StageArchive.java)
