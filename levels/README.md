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

LEVEL_ZONE(moon) = {
    .terrain = ZONE_TABLE(moon_collision),
    .objects = ZONE_TABLE(moonObjects),
    .gravity = ZONE_TABLE(moonGravity),
};
```

A positive radius bounds a field to a sphere. Radius zero covers the entire zone. Point fields pull toward their center. Parallel fields take a unit down vector. At a position, the highest-priority fields contribute and equal priorities combine. The fallback is local down `(0, -1, 0)`, which all stock maps use without a gravity table.

Only the current zone has a live scene graph, camera, collision BVH, actors and gravity table. The loader releases the source triangle and placement tables after use. The level keeps its warp definitions. Visited zones retain a byte of respawn state per object placement and their water heights. The original castle, haunted house and Hazy Maze Cave also use their surface tags for indoor visibility and events.

For large systems, put detailed models, textures and moving-object collision in `levels/<level>/areas/<id>/leveldata.c`. The build packs it as a separate segment 7 bank. In `zones.c`, add `DECLARE_ZONE_BANK(level, id);` and set `.modelBank = ZONE_BANK(level, id)` on the descriptor. That bank lives in RAM only while the zone is active. Stock courses keep their shared level art and actor libraries. A zone with its own bank can still refer to assets in shared texture and actor segments.

## Porting a Galaxy stage

| Galaxy data | Native representation |
| --- | --- |
| Scenario archive `ZoneList` and `ScenarioData` | Read the participating zones and each mission's layer masks. Include Common and the enabled LayerA through LayerP entries. |
| `StageObjInfo` | Compose parent and child placements during conversion. Choose the system center once. Keep each member's geometry and placements relative to that center. Convert rotation to the engine's Z-X-Y convention, in degrees for `PLANET_SYSTEM`. |
| `ObjInfo`, `StartInfo`, `MapPartsInfo` | Map actors and spawn points to behaviors and warp markers. Bake static map parts into local geometry and collision. Use zone objects for moving parts. |
| `PlanetObjInfo` | Map supported point and parallel gravity objects to local fields. More specialized Galaxy gravity shapes need their own implementation. |

When several missions share collision, combine the active missions for each placement in `ZONE_OBJECT_WITH_ACTS`. For a mission that changes terrain or gravity, select the corresponding zone descriptor in the level script. Galaxy object names, behavior parameters and art still need a mapping to native assets.

The stage loader and editor show how the source archives organize placements and layers. [Galaxy stage loader](https://github.com/SMGCommunity/Petari/blob/master/src/Game/Scene/StageDataHolder.cpp) [Whitehole scenario reader](https://github.com/SMGCommunity/Whitehole-Neo/blob/master/src/whitehole/smg/GalaxyArchive.java) [Whitehole zone reader](https://github.com/SMGCommunity/Whitehole-Neo/blob/master/src/whitehole/smg/StageArchive.java)
