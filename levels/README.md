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
    { .type = CAM_TYPE_EYEPOS_FIX, .center = { -900, 200, 0 }, .halfSize = { 300, 250, 300 },
      .eyePos = { -1200, 500, 800 }, .eyeUp = CAM_EYE_UP_PLAYER, .priority = 1 },
    { .type = CAM_TYPE_XZ_PARA, .center = { 1400, 200, 0 }, .halfSize = { 300, 250, 300 },
      .azimuth = DEGREES(90), .pitch = DEGREES(20), .distance = 1100, .allowTurn = 1, .priority = 1 },
};

LEVEL_ZONE(moon) = {
    .terrain = ZONE_TABLE(moon_collision),
    .objects = ZONE_TABLE(moonObjects),
    .gravity = ZONE_TABLE(moonGravity),
    .cameras = ZONE_TABLE(moonCameras),
};
```

### Gravity fields

Mario and objects sample the highest-priority fields containing their position. Overlapping fields at the same priority combine with Galaxy's inverse-square weighting. This changes the direction of pull while each actor keeps its own acceleration. Stock maps use local down `(0, -1, 0)` without allocating a gravity table.

| Galaxy placement | Native field |
| --- | --- |
| `GlobalPointGravity` | `ZONE_GRAVITY_POINT` pulls toward `center` from every direction. For a spherical planet, set `distant` to its surface radius. Galaxy defaults this to 500 times placement scale X and lets `Distant` override it. |
| `GlobalPlaneGravity` | `ZONE_GRAVITY_PARALLEL` applies `down` inside a sphere about `center`. |
| `GlobalDiskGravity` | `ZONE_GRAVITY_DISC` pulls toward the nearer face or the rim. Set `center` to the disc center and `extent` to its physical radius (500 times the largest placement scale). A zero `Obj_arg0` sets `ZONE_GRAVITY_ONE_SIDED`, and a zero `Obj_arg1` sets `ZONE_GRAVITY_NO_RIM`. `Obj_arg2` sets the arc. |
| `GlobalPlaneGravityInBox` | `ZONE_GRAVITY_PARALLEL_BOX` applies local -Y inside a rotated box. Set `base` to the center of the bottom face and `box.halfSize` to 500 times the placement scale on each axis. `box.baseDistance` takes `Obj_arg0` (-1 selects 2000). For `Obj_arg1` of 0, 1, or 2, set `box.distanceAxis` to `ZONE_GRAVITY_DISTANCE_X`, `_Y`, or `_Z` to add the distance from the box center along that axis when blending. The default uses the base distance alone. |
| `GlobalSegmentGravity` | `ZONE_GRAVITY_SEGMENT` pulls toward the nearest point on a line from `base` along local +Y. Its `extent` is the segment length (1000 times placement scale Y). Both endcaps attract by default. Use `ZONE_GRAVITY_NO_START_CAP` or `ZONE_GRAVITY_NO_END_CAP` to cut off the field at that end. |

Use `DEGREES()` for each component of `angle`. Gravity placements use Galaxy's X-Y-Z rotation order. Discs and segments also accept `arcDegrees`, a sweep from local +X toward -Z. Zero or 360 covers the full circle. For a segment, `Obj_arg1` supplies the arc and `Obj_arg0` selects the caps (0 for neither, 1 for start, 2 for end, -1 or 3 for both). A positive `Inverse` sets `ZONE_GRAVITY_INVERSE`. [Galaxy gravity creators](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Gravity/GravityCreator.cpp)

For points, discs and segments, a positive `radius` sets the reach beyond `distant`, measured from the nearest point on the shape. Zero leaves reach unlimited. For a parallel field, `radius` measures from its center. A box is bounded by its faces. For overlapping fields, `distant` is subtracted from the blending distance, with a one-unit minimum.

Good Egg's starting planet, `DiskGardenZone`, uses one two-sided disc of radius 2050, seven oriented parallel boxes and two 90-degree segments. Both segments disable their endcaps. This is its outward-pushing segment in zone-local coordinates. [DiskGardenZone placement archive](https://z.noclip.website/SuperMarioGalaxy/StageData/DiskGardenZone.arc)

```c
{
    .type = ZONE_GRAVITY_SEGMENT, .priority = 11,
    .base = { -2706.52f, -1060.f, 671.21f }, .angle = { DEGREES(-90), 0, DEGREES(90) },
    .extent = 650.f, .arcDegrees = 90, .radius = 310.f, .distant = 310.f,
    .flags = ZONE_GRAVITY_INVERSE | ZONE_GRAVITY_NO_START_CAP | ZONE_GRAVITY_NO_END_CAP,
}
```

### Camera zones

Mario's position selects the highest-priority camera box containing him. The first entry wins a tie. Give a box a `center` and three positive half-extents in area coordinates. `boxAngle` rotates the box about its center. All-zero half-extents cover the whole area. Every stock area uses the shared, unbounded, upright Follow camera, which also fills gaps between authored boxes.

| Camera type | Placement and behavior |
| --- | --- |
| `CAM_TYPE_FOLLOW` | `angle` orients the camera frame. Local +Y is up and +Z is yaw zero. Mario's movement turns the camera as he travels past it. When he stops, it eases behind him. Lakitu's view holds the selected bearing. |
| `CAM_TYPE_WONDER_PLANET` | Wander Planet uses Mario's gravity to measure elevation. In Mario view at wide zoom, he can move between `nearDistance` and `farDistance` before the camera has to move. Close zoom holds the near distance. Lakitu view holds the selected orbit. The horizon follows changes in sightline as Mario circles the planet. Switching back to Mario view with R recenters behind him and levels the horizon. `pitch` sets the minimum elevation and defaults to 45 degrees. |
| `CAM_TYPE_TOWER` | The camera looks inward from Mario's side of an axis through `towerPoint` in area coordinates. `towerAxis` is a direction in the camera frame. Its default is local +Y. The frame's `angle` sets the horizon independently of the tower axis. `pitch` raises the eye above the outward radial direction. C-left and C-right turn in 45-degree steps up to 90 degrees either side. |
| `CAM_TYPE_EYEPOS_FIX` | Place `eyePos` in area coordinates. The eye stays there and looks at Mario. `eyeUp` selects the zone's +Y (`CAM_EYE_UP_ZONE`, default), carries the previous horizon as the sightline turns (`CAM_EYE_UP_TURN`), or follows Mario's up (`CAM_EYE_UP_PLAYER`). |
| `CAM_TYPE_XZ_PARA` | The eye follows Mario at the same angle and `distance` in the zone frame. `azimuth` runs from local -X at zero to +Z at 90 degrees. Positive `pitch` raises the eye. Distance defaults to 1200 and has a minimum of 300. With `allowTurn = 1`, C-left and C-right rotate in 45-degree steps and R returns to the authored bearing. |

Use engine angles for `pitch` and the Z-X-Y rotations. Zero zoom distances select the defaults. On entry, `transitionFrames` blends the view rotation, distance and focus around Mario. Zero selects 16 frames. Crossing another boundary during the blend starts from the current view.

Swimming and flying keep the fixed-eye or parallel view. C-up opens first person when Mario's action allows it. Camera collision can pull the rendered eye forward while scenery blocks Mario.

Only the current zone has a live scene graph, camera, collision BVH, actors, gravity fields and camera boxes. The loader releases the source triangle and placement tables after use. The level keeps its warp definitions. Visited zones retain a byte of respawn state per object placement and their water heights. The original castle, haunted house and Hazy Maze Cave also use their surface tags for indoor visibility and events.

For large systems, put detailed models, textures and moving-object collision in `levels/<level>/areas/<id>/leveldata.c`. The build packs it as a separate segment 7 bank. In `zones.c`, add `DECLARE_ZONE_BANK(level, id);` and set `.modelBank = ZONE_BANK(level, id)` on the descriptor. That bank lives in RAM only while the zone is active. Stock courses keep their shared level art and actor libraries. A zone with its own bank can still refer to assets in shared texture and actor segments.

## Porting a Galaxy stage

| Galaxy data | Native representation |
| --- | --- |
| Scenario archive `ZoneList` and `ScenarioData` | Read the participating zones and each mission's layer masks. Include Common and the enabled LayerA through LayerP entries. |
| `StageObjInfo` | Compose parent and child placements during conversion. Choose the system center once. Keep each member's geometry and placements relative to that center. Convert rotation to the engine's Z-X-Y convention, in degrees for `PLANET_SYSTEM`. |
| `ObjInfo`, `StartInfo`, `MapPartsInfo` | Map actors and spawn points to behaviors and warp markers. Bake static map parts into local geometry and collision. Use zone objects for moving parts. |
| `AreaObjInfo` camera volumes and `CameraParam.bcam` | Resolve the volume's camera ID in its Galaxy zone. Convert the trigger to a centered box. Follow and Tower take their frame from the placed Galaxy zone. Convert Tower's point to area coordinates and its axis to that frame. Wander Planet uses Galaxy's data name `CAM_TYPE_WONDER_PLANET`. |
| `PlanetObjInfo` | Convert gravity placements using the table above. Preserve their priorities, distance offsets, rotation and shape arguments. |

For `CAM_TYPE_EYEPOS_FIX`, transform BCAM's `wpoint` by the Galaxy zone placement into area coordinates for `eyePos`. Copy `num1` to `eyeUp` (0, 1 or 2). [Fixed-eye translator](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Camera/CamTranslatorFixedPoint.cpp)

For `CAM_TYPE_XZ_PARA`, store the placed zone rotation in `angle`. Convert `angleA` and `angleB` from radians to engine angles for `azimuth` and `pitch`. A missing `angleB` defaults to 0.3 radians. Clamp an explicit `dist` to at least 300 for `distance` and enable `allowTurn` when `num1 == 1`. [Parallel translator](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Camera/CamTranslatorParallel.cpp) [BCAM defaults](https://github.com/SMGCommunity/Petari/blob/master/include/Game/Camera/CameraParamChunk.hpp)

When several missions share collision, combine the active missions for each placement in `ZONE_OBJECT_WITH_ACTS`. For a mission that changes terrain or gravity, select the corresponding zone descriptor in the level script. Galaxy object names, behavior parameters and art still need a mapping to native assets.

Galaxy's cube camera selects the camera parameter entry. Follow computes its orbit in the placed zone's frame. Wander Planet carries the horizon around the target, and Tower projects the target off its axis. [CubeCamera](https://github.com/SMGCommunity/Petari/blob/master/src/Game/AreaObj/CubeCamera.cpp) [CameraManGame](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Camera/CameraManGame.cpp) [CameraFollow](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Camera/CameraFollow.cpp) [CameraWonderPlanet](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Camera/CameraWonderPlanet.cpp) [CameraTower](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Camera/CameraTower.cpp)

The stage loader and editor show how the source archives organize placements and layers. [Galaxy stage loader](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Scene/StageDataHolder.cpp) [Whitehole scenario reader](https://github.com/SMGCommunity/Whitehole-Neo/blob/master/src/whitehole/smg/GalaxyArchive.java) [Whitehole zone reader](https://github.com/SMGCommunity/Whitehole-Neo/blob/master/src/whitehole/smg/StageArchive.java)
