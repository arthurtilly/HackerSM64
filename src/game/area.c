#include <PR/ultratypes.h>

#include "config.h"
#include "area.h"
#include "sm64.h"
#include "gfx_dimensions.h"
#include "behavior_data.h"
#include "game_init.h"
#include "object_list_processor.h"
#include "engine/surface_load.h"
#include "ingame_menu.h"
#include "screen_transition.h"
#include "mario.h"
#include "mario_actions_cutscene.h"
#include "print.h"
#include "hud.h"
#include "audio/external.h"
#include "engine/math_util.h"
#include "debugger/assert.h"
#include "object_helpers.h"
#include "platform_displacement.h"
#include "rendering_graph_node.h"
#include "level_update.h"
#include "engine/geo_layout.h"
#include "save_file.h"
#include "level_table.h"
#include "dialog_ids.h"
#include "puppyprint.h"
#include "debug_box.h"
#include "engine/colors.h"
#include "profiling.h"
#ifdef S2DEX_TEXT_ENGINE
#include "s2d_engine/init.h"
#endif

struct SpawnInfo gPlayerSpawnInfos[1];
struct GraphNode *gGraphNodePointers[MODEL_ID_COUNT];
struct Area *gAreas[AREA_COUNT];
struct PlanetSystem *gPlanetSystems;

struct WarpTransition gWarpTransition;

s16 gCurrCourseNum;
s16 gCurrActNum = 1;
s16 gCurrAreaIndex;
s16 gSavedCourseNum;
s16 gMenuOptSelectIndex;
s16 gSaveOptSelectIndex;

struct SpawnInfo *gMarioSpawnInfo = &gPlayerSpawnInfos[0];
struct GraphNode **gLoadedGraphNodes = gGraphNodePointers;
struct Area *gCurrentArea = NULL;
const struct ZoneGravity *gZoneGravity;
static s32 sZoneGravityCount;
static void *sLevelSkybox;
static void *sLevelModelBank;
struct CreditsEntry *gCurrCreditsEntry = NULL;

Vp *gViewportOverride = NULL;
Vp *gViewportClip = NULL;
s16 gWarpTransDelay = 0;
RGBA16FILL gFBSetColor = 0;
RGBA16FILL gWarpTransFBSetColor = 0;
Color gWarpTransRed= 0;
Color gWarpTransGreen = 0;
Color gWarpTransBlue = 0;
s16 gCurrSaveFileNum = 1;
s16 gCurrLevelNum = LEVEL_MIN;

/*
 * The following two tables are used in get_mario_spawn_type() to determine spawn type
 * from warp behavior.
 * When looping through sWarpBhvSpawnTable, if the behavior function in the table matches
 * the spawn behavior executed, the index of that behavior is used with sSpawnTypeFromWarpBhv
*/

const BehaviorScript *sWarpBhvSpawnTable[] = {
    bhvDoorWarp,                bhvStar,                   bhvExitPodiumWarp,          bhvWarp,
    bhvWarpPipe,                bhvFadingWarp,             bhvInstantActiveWarp,       bhvAirborneWarp,
    bhvHardAirKnockBackWarp,    bhvSpinAirborneCircleWarp, bhvDeathWarp,               bhvSpinAirborneWarp,
    bhvFlyingWarp,              bhvSwimmingWarp,           bhvPaintingStarCollectWarp, bhvPaintingDeathWarp,
    bhvAirborneStarCollectWarp, bhvAirborneDeathWarp,      bhvLaunchStarCollectWarp,   bhvLaunchDeathWarp,
    bhvGalaxyFlyInWarp,
};

u8 sSpawnTypeFromWarpBhv[] = {
    MARIO_SPAWN_DOOR_WARP,             MARIO_SPAWN_IDLE,                 MARIO_SPAWN_PIPE,                  MARIO_SPAWN_PIPE,
    MARIO_SPAWN_WARP_PIPE,             MARIO_SPAWN_TELEPORT,             MARIO_SPAWN_INSTANT_ACTIVE,        MARIO_SPAWN_AIRBORNE,
    MARIO_SPAWN_HARD_AIR_KNOCKBACK,    MARIO_SPAWN_SPIN_AIRBORNE_CIRCLE, MARIO_SPAWN_DEATH,                 MARIO_SPAWN_SPIN_AIRBORNE,
    MARIO_SPAWN_FLYING,                MARIO_SPAWN_SWIMMING,             MARIO_SPAWN_PAINTING_STAR_COLLECT, MARIO_SPAWN_PAINTING_DEATH,
    MARIO_SPAWN_AIRBORNE_STAR_COLLECT, MARIO_SPAWN_AIRBORNE_DEATH,       MARIO_SPAWN_LAUNCH_STAR_COLLECT,   MARIO_SPAWN_LAUNCH_DEATH,
    MARIO_SPAWN_GALAXY_FLY_IN,
};

Vp gViewport = { {
    { 640, 480, 511, 0 },
    { 640, 480, 511, 0 },
} };

#if MULTILANG
const char *gNoControllerMsg[] = {
    "NO CONTROLLER",
    "MANETTE DEBRANCHEE",
    "CONTROLLER FEHLT",
};
#endif

void override_viewport_and_clip(Vp *vpOverride, Vp *vpClip, Color red, Color green, Color blue) {
    RGBA16 color = ((red >> 3) << IDX_RGBA16_R) | ((green >> 3) << IDX_RGBA16_G) | ((blue >> 3) << IDX_RGBA16_B) | MSK_RGBA16_A;

    gFBSetColor = (color << 16) | color;
    gViewportOverride = vpOverride;
    gViewportClip = vpClip;
}

void set_warp_transition_rgb(Color red, Color green, Color blue) {
    RGBA16 warpTransitionRGBA16 = ((red >> 3) << IDX_RGBA16_R) | ((green >> 3) << IDX_RGBA16_G) | ((blue >> 3) << IDX_RGBA16_B) | MSK_RGBA16_A;

    gWarpTransFBSetColor = (warpTransitionRGBA16 << 16) | warpTransitionRGBA16;
    gWarpTransRed = red;
    gWarpTransGreen = green;
    gWarpTransBlue = blue;
}

void print_intro_text(void) {
#if MULTILANG
    s32 language = eu_get_language();
#endif
    if ((gGlobalTimer & 31) < 20) {
        if (gControllerBits == 0) {
#if MULTILANG
            print_text_centered(SCREEN_CENTER_X, 20, gNoControllerMsg[language]);
#else
            print_text_centered(SCREEN_CENTER_X, 20, "NO CONTROLLER");
#endif
        } else {
#ifdef VERSION_EU
            print_text(20, 20, "START");
#else
            print_text_centered(60, 38, "PRESS");
            print_text_centered(60, 20, "START");
#endif
        }
    }
}

u32 get_mario_spawn_type(struct Object *obj) {
    s32 i;
    const BehaviorScript *behavior = virtual_to_segmented(SEGMENT_BEHAVIOR_DATA, obj->behavior);

    for (i = 0; i < ARRAY_COUNT(sWarpBhvSpawnTable); i++) {
        if (sWarpBhvSpawnTable[i] == behavior) {
            return sSpawnTypeFromWarpBhv[i];
        }
    }
    return MARIO_SPAWN_NONE;
}

struct ObjectWarpNode *area_get_warp_node(u8 id) {
    struct ObjectWarpNode *node = NULL;

    for (node = gCurrentArea->warpNodes; node != NULL; node = node->next) {
        if (node->node.id == id) {
            break;
        }
    }
    return node;
}

struct Object *get_destination_warp_object(u8 warpDestId) {
    struct Object *children = (struct Object *) gObjParentGraphNode.children;
    if (!children) return NULL;

    do {
        struct Object *obj = children;

        u8 bparam2 = GET_BPARAM2(obj->oBehParams);
        if (warpDestId == bparam2 && obj->activeFlags != ACTIVE_FLAG_DEACTIVATED && get_mario_spawn_type(obj) != MARIO_SPAWN_NONE) {
            return obj;
        }
    } while ((children = (struct Object *) children->header.gfx.node.next)
             != (struct Object *) gObjParentGraphNode.children);

    return NULL;
}

void clear_areas(void) {
    gCurrentArea = NULL;
    gZoneGravity = NULL;
    sZoneGravityCount = 0;
    gWarpTransition.isActive = FALSE;
    gWarpTransition.pauseRendering = FALSE;
    gMarioSpawnInfo->areaIndex = -1;
    gCamera = NULL;

    gPlanetSystems = NULL;
    bzero(gAreas, sizeof(gAreas));
}

static void *read_zone_table(const struct ZoneTable *table, s32 side) {
    if (!table->size) return NULL;
    void *data = main_pool_alloc(table->size, side);
    aggressf(data != NULL, "Zone table exceeds available memory");
#ifdef NO_SEGMENTED_MEMORY
    bcopy(table->data, data, table->size);
#else
    dma_read(data, (u8 *) table->data, (u8 *) table->data + table->size);
#endif
    return data;
}

const struct ZoneRail *area_get_rail(const struct Area *area, u32 id) {
    for (s32 i = 0; i < area->railCount; i++) {
        const struct ZoneRail *rail = &area->rails[i];
        if (rail->id == id && rail->pointCount >= 2) return rail;
    }
    return NULL;
}

static void load_zone_rails(struct Area *area) {
    const struct LevelZone *zone = area->zone;
    struct ZoneRail *rails = read_zone_table(&zone->rails, MEMORY_POOL_LEFT);
    area->rails = rails;
    area->railCount = zone->rails.size / sizeof(*rails);
    for (s32 i = 0; i < area->railCount; i++) {
        struct ZoneRail *rail = &rails[i];
        struct ZoneTable table = { rail->points, rail->pointCount * sizeof(*rail->points) };
        struct ZoneRailPoint *points = read_zone_table(&table, MEMORY_POOL_LEFT);
        rail_prepare(points, rail->pointCount);
        rail->points = points;
    }
    if (zone->flyIn.flightTicks) {
        area->flyInRail = area_get_rail(area, zone->flyIn.railId);
        area->flyInShots = read_zone_table(&zone->flyIn.shots, MEMORY_POOL_LEFT);
        area->flyInShotCount = zone->flyIn.shots.size / sizeof(*area->flyInShots);
    }
}

static void prepare_gravity_field(struct ZoneGravity *field) {
    f32 range = field->radius;
    if (field->type != ZONE_GRAVITY_PARALLEL) range += field->distant;
    field->rangeSq = field->radius > 0.f ? sqr(range) : 0.f;
    if (field->type == ZONE_GRAVITY_POINT) return;
    if (field->type == ZONE_GRAVITY_PARALLEL) {
        vec3_normalize(field->down);
        return;
    }

    Mat4 frame;
    mtxf_rotate_xyz_and_translate(frame, gVec3fZero, field->angle);
    quat_from_up_forward(&field->rotation, frame[1], frame[2]);
    if (field->type == ZONE_GRAVITY_PARALLEL_BOX) {
        for (s32 i = 0; i < 3; i++) field->center[i] += frame[1][i] * field->box.halfSize[1];
        field->rangeSq = vec3_sumsq(field->box.halfSize);
        if (field->box.baseDistance < 0) field->box.baseDistance = 2000;
    } else {
        // Put local +X on the sector bisector. Its signed squared cosine avoids normalizing each sample.
        s32 arc = field->arcDegrees;
        field->sectorCosSq = -1.f;
        if (arc > 0 && arc < 360) {
            s16 half = DEGREES(arc) / 2;
            Quat turn;
            quat_from_yaw(&turn, half);
            quat_mul(&field->rotation, &field->rotation, &turn);
            f32 cosine = coss(half);
            field->sectorCosSq = cosine * absf(cosine);
        }
    }
}

static void load_zone_gravity(const struct ZoneTable *table) {
    struct ZoneGravity *fields = read_zone_table(table, MEMORY_POOL_LEFT);
    sZoneGravityCount = table->size / sizeof(*fields);
    gZoneGravity = fields;
    // Keep the highest priorities first so each actor can stop after the first matching group.
    for (s32 i = 0; i < sZoneGravityCount; i++) {
        struct ZoneGravity field = fields[i];
        prepare_gravity_field(&field);
        s32 j = i;
        while (j > 0 && fields[j - 1].priority < field.priority) {
            fields[j] = fields[j - 1];
            j--;
        }
        fields[j] = field;
    }
}

static f32 radial_gravity(const struct ZoneGravity *field, Vec3f down) {
    f32 distSq = vec3_sumsq(down);
    if (distSq < NEAR_ZERO || (field->rangeSq && distSq > field->rangeSq)) return -1.f;
    f32 distance = sqrtf(distSq);
    vec3_scale(down, 1.f / distance);
    return distance;
}

static f32 axial_gravity(const struct ZoneGravity *field, const Vec3f local, Vec3f down) {
    f32 x = local[0], y = local[1], z = local[2];
    f32 radialSq = sqr(x) + sqr(z);
    if (x * absf(x) < field->sectorCosSq * MAX(radialSq, NEAR_ZERO)) return -1.f;
    if (field->type == ZONE_GRAVITY_DISC) {
        if (y < 0.f && (field->flags & ZONE_GRAVITY_ONE_SIDED)) return -1.f;
        if (radialSq <= sqr(field->extent)) {
            if (field->rangeSq && sqr(y) > field->rangeSq) return -1.f;
            vec3_set(down, 0.f, y >= 0.f ? -1.f : 1.f, 0.f);
            return absf(y);
        }
        if (field->flags & ZONE_GRAVITY_NO_RIM) return -1.f;
        f32 rim = field->extent / sqrtf(radialSq) - 1.f;
        vec3_set(down, x * rim, -y, z * rim);
    } else {
        if ((y < 0.f && (field->flags & ZONE_GRAVITY_NO_START_CAP))
            || (y > field->extent && (field->flags & ZONE_GRAVITY_NO_END_CAP))) return -1.f;
        vec3_set(down, -x, CLAMP(y, 0.f, field->extent) - y, -z);
    }
    return radial_gravity(field, down);
}

// Return the distance used for blending, or a negative distance outside the field.
static f32 sample_gravity_field(const struct ZoneGravity *field, const Vec3f pos, Vec3f down) {
    Vec3f local;
    vec3_diff(local, pos, field->center);
    if (field->type == ZONE_GRAVITY_POINT) {
        vec3_scale_dest(down, local, -1.f);
        return radial_gravity(field, down);
    }
    if (field->type == ZONE_GRAVITY_PARALLEL) {
        if (field->rangeSq && vec3_sumsq(local) > field->rangeSq) return -1.f;
        vec3_copy(down, field->down);
        return 2000.f;
    }
    if (field->type == ZONE_GRAVITY_PARALLEL_BOX && vec3_sumsq(local) > field->rangeSq) return -1.f;
    if (field->rotation.w != 1.f) quat_unrotate_vec3f(local, &field->rotation, local);
    f32 distance;
    if (field->type == ZONE_GRAVITY_PARALLEL_BOX) {
        for (s32 i = 0; i < 3; i++) {
            if (absf(local[i]) > field->box.halfSize[i]) return -1.f;
        }
        distance = field->box.baseDistance;
        u32 axis = field->box.distanceAxis - 1;
        if (axis < 3) distance += absf(local[axis]);
        vec3_copy(down, gVec3fNY);
    } else {
        distance = axial_gravity(field, local, down);
        if (distance < 0.f) return -1.f;
    }
    if (field->rotation.w != 1.f) quat_rotate_vec3f(down, &field->rotation, down);
    return distance;
}

static void sample_zone_gravity(const Vec3f pos, Vec3f sum) {
    vec3_copy(sum, gVec3fNY);
    s32 priority = S32_MIN;
    f32 firstDistance = 0.f;
    for (s32 i = 0; i < sZoneGravityCount; i++) {
        const struct ZoneGravity *field = &gZoneGravity[i];
        if (field->priority < priority) break;
        Vec3f down;
        f32 distance = sample_gravity_field(field, pos, down);
        if (distance < 0.f) continue;
        distance = MAX(1.f, distance - field->distant);
        f32 sign = (field->flags & ZONE_GRAVITY_INVERSE) ? -1.f : 1.f;
        if (field->priority != priority) {
            priority = field->priority;
            firstDistance = distance;
            vec3_scale_dest(sum, down, sign);
        } else {
            // Only the direction matters. Use the first field as the unit of inverse-square strength.
            f32 ratio = firstDistance / distance;
            f32 weight = sign * sqr(ratio);
            for (s32 j = 0; j < 3; j++) sum[j] += weight * down[j];
        }
    }
}

static void normalize_gravity_sample(Vec3f down) {
    f32 lengthSq = vec3_sumsq(down);
    if (lengthSq <= NEAR_ZERO) {
        vec3_zero(down);
    } else {
        vec3_scale(down, 1.f / sqrtf(lengthSq));
    }
}

void apply_zone_gravity(struct Object *obj) {
    if (obj == gMarioObject && gMarioState->action == ACT_GALAXY_FLY_IN) return;
    s32 useMarioCenter = obj == gMarioObject && obj->gravityTurnStep != 0;
    if (useMarioCenter && gMarioState->gravityTurnTicks) return;
    Vec3f down;
    sample_zone_gravity(&obj->oPosVec, down);
    if (useMarioCenter) {
        Vec3f center, centerDown;
        f32 height = (gMarioState->action & ACT_FLAG_SHORT_HITBOX) ? 40.f : 60.f;
        obj_offset_up(obj, center, &obj->oPosVec, height);
        sample_zone_gravity(center, centerDown);
        normalize_gravity_sample(centerDown);
        normalize_gravity_sample(down);
        // Galaxy uses the center by default. At a sharp boundary, follow the previous pull.
        if (vec3_dot(centerDown, down) >= 0.9f
            || vec3_dot(obj->gravityDir, centerDown) >= vec3_dot(obj->gravityDir, down)) {
            vec3_copy(down, centerDown);
        }
    }
    obj_set_gravity_direction(obj, down);
    if (!obj->gravityTurnStep) obj->gravityTurnStep = GRAVITY_TURN_STEP;
}

static Quat world_to_zone_box(const Vec3s angle) {
    Quat q;
    quat_from_zxy(&q, angle);
    return (Quat){ -q.x, -q.y, -q.z, q.w };
}

const struct ZoneLight *area_light_at(const Vec3f pos) {
    for (s32 i = 0; i < gCurrentArea->lightCount; i++) {
        const struct ZoneLight *light = &gCurrentArea->lights[i];
        if (light->shape == ZONE_LIGHT_DEFAULT) return light;
        Vec3f p;
        vec3_diff(p, pos, light->center);
        if (light->worldToBox.w != 1.f) quat_rotate_vec3f(p, &light->worldToBox, p);
        const f32 *half = light->halfSize;
        if (light->shape == ZONE_LIGHT_CYLINDER) {
            if (absf(p[1]) <= half[1] && sqr(p[0]) + sqr(p[2]) < sqr(half[0])) return light;
        } else if (p[0] >= -half[0] && p[0] < half[0] && p[1] >= -half[1] && p[1] < half[1]
                && p[2] >= -half[2] && p[2] < half[2]) {
            return light;
        }
    }
    return NULL;
}

static void load_zone(struct Area *area) {
    const struct LevelZone *zone = area->zone;
    load_zone_rails(area);
    load_zone_gravity(&zone->gravity);
    struct ZoneLight *lights = read_zone_table(&zone->lights, MEMORY_POOL_LEFT);
    area->lights = lights;
    area->lightCount = zone->lights.size / sizeof(*lights);
    for (s32 i = 0; i < area->lightCount; i++) {
        lights[i].worldToBox = world_to_zone_box(lights[i].angle);
    }

    if (area->camera && zone->cameras.size) {
        struct ZoneCamera *zones = read_zone_table(&zone->cameras, MEMORY_POOL_LEFT);
        area->camera->zones = zones;
        area->camera->zoneCount = zone->cameras.size / sizeof(*zones);
        for (s32 i = 0; i < area->camera->zoneCount; i++) {
            zones[i].worldToBox = world_to_zone_box(zones[i].boxAngle);
        }
    }

    TerrainData *terrain = read_zone_table(&zone->terrain, MEMORY_POOL_RIGHT);
    RoomData *rooms = read_zone_table(&zone->surfaceRooms, MEMORY_POOL_RIGHT);
    load_area_terrain(terrain, rooms);
    if (gEnvironmentRegions) {
        u32 count = gEnvironmentRegions->count;
        size_t size = sizeof(*gEnvironmentRegions) + count * sizeof(struct EnvironmentRegion);
        struct EnvironmentRegions *regions = main_pool_alloc(size, MEMORY_POOL_LEFT);
        bcopy(gEnvironmentRegions, regions, size);
        gEnvironmentRegions = regions;
        if (area->waterHeights) {
            for (u32 i = 0; i < count; i++) {
                gEnvironmentLevels[i] = regions->boxes[i].height = area->waterHeights[i];
            }
        }
    }
    if (rooms) main_pool_free(rooms);
    if (terrain) main_pool_free(terrain);

    struct ZoneObject *objects = read_zone_table(&zone->objects, MEMORY_POOL_RIGHT);
    if (objects) {
        spawn_zone_objects(objects, zone->objects.size / sizeof(*objects), area->respawnBits);
        main_pool_free(objects);
    }
}

static void reserve_object_rest_poses(struct Area *area) {
    struct GraphNode *first = gObjParentGraphNode.children;
    if (!first) return;
    struct GraphNode *node = first;
    s32 count = 0;
    do {
        struct GraphNodeObject *obj = (struct GraphNodeObject *) node;
        struct GraphNode *model = obj->sharedChild;
        obj->restPoseIndex = 0;
        if (obj->areaIndex == area->index && model && model->type == GRAPH_NODE_TYPE_CULLING_RADIUS
            && (((struct GraphNodeCullingRadius *) model)->cullingFlags & GEO_CACHE_REST_POSE)) {
            obj->restPoseIndex = -(++count);
        }
        node = node->next;
    } while (node != first);
    if (count) area->restPoses = main_pool_alloc(count * sizeof(*area->restPoses), MEMORY_POOL_LEFT);
}

void load_area(s32 index) {
    if (gCurrentArea || (u32) index >= AREA_COUNT || !gAreas[index] || !gAreas[index]->layout) return;

    struct Area *area = gCurrentArea = gAreas[index];
    geo_reset_occlusion();
    if (area->zone && area->zone->objects.size && !area->respawnBits) {
        u32 count = area->zone->objects.size / sizeof(struct ZoneObject);
        area->respawnBits = main_pool_alloc(count, MEMORY_POOL_LEFT);
        bzero(area->respawnBits, count);
    }
    main_pool_push_state();
    gCurrAreaIndex = index;
    gMarioState->area = area;
    gObjectMemoryPool = mem_pool_init(OBJECT_MEMORY_POOL, MEMORY_POOL_LEFT);
    if (area->zone && area->zone->modelBank.start) {
        sLevelModelBank = get_segment_base_addr(SEGMENT_LEVEL_DATA);
        load_segment_decompress(SEGMENT_LEVEL_DATA, area->zone->modelBank.start, area->zone->modelBank.end);
    }
    struct AllocOnlyPool *pool = alloc_only_pool_init(main_pool_available() - sizeof(*pool), MEMORY_POOL_LEFT);
    area->graphNode = (struct GraphNodeRoot *) process_geo_layout(pool, area->layout);
    alloc_only_pool_resize(pool, pool->usedSpace);
    area->graphNode->areaIndex = index;
    struct GraphNodeCamera *camera = (struct GraphNodeCamera *) area->graphNode->views[0];
    area->camera = gCamera = camera ? camera->config.camera : NULL;
    gMarioCurrentRoom = 0;
    gTimeStopState = 0;
    gWDWWaterLevelChanging = FALSE;
    gMarioOnMerryGoRound = FALSE;
    clear_mario_platform();
    if (gCurrLevelNum == LEVEL_CCM && index == 2) gCCMEnteredSlide = TRUE;

    if (area->zone) {
        load_zone(area);
    } else {
        load_area_terrain(area->terrainData, NULL);
    }
    spawn_objects_from_info(area->objectSpawnInfos);
    reserve_object_rest_poses(area);
    if (area->skyboxStart) {
        sLevelSkybox = get_segment_base_addr(SEGMENT_SKYBOX);
        load_segment_decompress(SEGMENT_SKYBOX, area->skyboxStart, area->skyboxEnd);
    }
    geo_call_global_function_nodes(&area->graphNode->node, GEO_CONTEXT_AREA_LOAD);
}

void unload_area(void) {
    struct Area *area = gCurrentArea;
    if (!area) return;
    TerrainData heights[ARRAY_COUNT(gEnvironmentLevels)];
    s32 count = area->zone && gEnvironmentRegions ? gEnvironmentRegions->count : 0;
    for (s32 i = 0; i < count; i++) heights[i] = gEnvironmentRegions->boxes[i].height;

    unload_objects_from_area(0, area->index);
    geo_call_global_function_nodes(&area->graphNode->node, GEO_CONTEXT_AREA_UNLOAD);
    geo_call_global_function_nodes(&area->graphNode->node, GEO_CONTEXT_AREA_INIT);
    gMarioState->floor = gMarioState->ceil = NULL;
    gMarioState->hasWall = FALSE;
    gMarioState->heldObj = gMarioState->riddenObj = NULL;
    gMarioState->interactObj = gMarioState->usedObj = NULL;
    gMarioState->area = NULL;
    gSecondCameraFocus = NULL;
    gCutsceneFocus = NULL;
    if (gMarioObject) gMarioObject->oFloor = NULL;
    clear_mario_platform();
    gStaticSurfaceIndex = (struct SurfaceIndex){ 0 };
    gDynamicSurfaceIndex = (struct SurfaceIndex){ 0 };
    gEnvironmentRegions = NULL;
    gObjectMemoryPool = NULL;
    gZoneGravity = NULL;
    sZoneGravityCount = 0;
    // The preceding frame may still be reading the area's matrices or model banks.
    if (sLevelModelBank || sLevelSkybox || area->restPoses) wait_for_gfx_task();
    area->restPoses = NULL;
    if (sLevelModelBank) {
        set_segment_base_addr(SEGMENT_LEVEL_DATA, sLevelModelBank);
        sLevelModelBank = NULL;
    }
    if (sLevelSkybox) {
        set_segment_base_addr(SEGMENT_SKYBOX, sLevelSkybox);
        sLevelSkybox = NULL;
    }
    area->flags = AREA_FLAG_UNLOAD;
    area->graphNode = NULL;
    area->rails = area->flyInRail = NULL;
    area->railCount = area->flyInShotCount = 0;
    area->flyInShots = NULL;
    area->lights = NULL;
    area->lightCount = 0;
    area->camera = gCamera = NULL;
    gCurrentArea = NULL;
    gWarpTransition.isActive = FALSE;
    main_pool_pop_state();

    if (count) {
        if (!area->waterHeights) area->waterHeights = main_pool_alloc(count * sizeof(*heights), MEMORY_POOL_LEFT);
        bcopy(heights, area->waterHeights, count * sizeof(*heights));
    }
}

void load_mario_area(void) {
    stop_sounds_in_continuous_banks();
    load_area(gMarioSpawnInfo->areaIndex);

    if (gCurrentArea && gCurrentArea->index == gMarioSpawnInfo->areaIndex) {
        gCurrentArea->flags |= AREA_FLAG_LOAD;
        spawn_objects_from_info(gMarioSpawnInfo);
    }
}

void unload_mario_area(void) {
    if ((gCurrentArea != NULL) && (gCurrentArea->flags & AREA_FLAG_LOAD)) {
        unload_objects_from_area(0, gMarioSpawnInfo->activeAreaIndex);

        gCurrentArea->flags &= ~AREA_FLAG_LOAD;
        if (gCurrentArea->flags == AREA_FLAG_UNLOAD) {
            unload_area();
        }
    }
}

void area_update_objects(void) {
    gAreaUpdateCounter++;
    update_objects(0);
}

/*
 * Sets up the information needed to play a warp transition, including the
 * transition type, time in frames, and the RGB color that will fill the screen.
 */
void play_transition(s16 transType, s16 time, Color red, Color green, Color blue) {
#ifndef L3DEX2_ALONE
    gWarpTransition.isActive = TRUE;
    gWarpTransition.type = transType;
    gWarpTransition.time = time;
    gWarpTransition.pauseRendering = FALSE;

    // The lowest bit of transType determines if the transition is fading in or out.
    if (transType & WARP_TRANSITION_FADE_INTO) {
        set_warp_transition_rgb(red, green, blue);
    } else {
        red = gWarpTransRed, green = gWarpTransGreen, blue = gWarpTransBlue;
    }

    if (transType & WARP_TRANSITION_TYPE_COLOR) {
        gWarpTransition.data.red = red;
        gWarpTransition.data.green = green;
        gWarpTransition.data.blue = blue;
    } else { // if transition is textured
        set_and_reset_transition_fade_timer(0); // Reset transition timers by passing in 0 for time

        gWarpTransition.data.red = red;
        gWarpTransition.data.green = green;
        gWarpTransition.data.blue = blue;

        // Both the start and end textured transition are always located in the middle of the screen.
        // If you really wanted to, you could place the start at one corner and the end at
        // the opposite corner. This will make the transition image look like it is moving
        // across the screen.
        gWarpTransition.data.startTexX = SCREEN_CENTER_X;
        gWarpTransition.data.startTexY = SCREEN_CENTER_Y;
        gWarpTransition.data.endTexX = SCREEN_CENTER_X;
        gWarpTransition.data.endTexY = SCREEN_CENTER_Y;

        gWarpTransition.data.angleSpeed = DEGREES(0);

        s16 fullRadius = GFX_DIMENSIONS_FULL_RADIUS;

#ifdef POLISHED_TRANSITIONS
        switch (transType){
            case WARP_TRANSITION_TYPE_BOWSER:
            case WARP_TRANSITION_FADE_INTO_BOWSER:
                fullRadius *= 4;
            break;

            case WARP_TRANSITION_FADE_FROM_MARIO:
            case WARP_TRANSITION_FADE_INTO_MARIO:

            case WARP_TRANSITION_FADE_FROM_STAR:
            case WARP_TRANSITION_FADE_INTO_STAR:
                fullRadius *= 1.5f;
            break;
        }
#endif

        if (transType & WARP_TRANSITION_FADE_INTO) { // Is the image fading in?
            gWarpTransition.data.startTexRadius = fullRadius;
            gWarpTransition.data.endTexRadius = 0;

        } else { // The image is fading out. (Reverses start & end circles)
            gWarpTransition.data.startTexRadius = 0;
            gWarpTransition.data.endTexRadius = fullRadius;
        }
    }
#endif
}

/*
 * Sets up the information needed to play a warp transition, including the
 * transition type, time in frames, and the RGB color that will fill the screen.
 * The transition will play only after a number of frames specified by 'delay'
 */
void play_transition_after_delay(s16 transType, s16 time, u8 red, u8 green, u8 blue, s16 delay) {
    gWarpTransDelay = delay; // Number of frames to delay playing the transition.
    play_transition(transType, time, red, green, blue);
}

void render_game(void) {
    PROFILER_GET_SNAPSHOT_TYPE(PROFILER_DELTA_COLLISION);
    if (gCurrentArea != NULL && !gWarpTransition.pauseRendering) {
        if (gCurrentArea->graphNode) {
            geo_process_root(gCurrentArea->graphNode, gViewportOverride, gViewportClip, gFBSetColor);
        }
#ifdef PUPPYPRINT
        bzero(gCurrEnvCol, sizeof(ColorRGBA));
#endif

        gSPViewport(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(&gViewport));

        gDPSetScissor(gDisplayListHead++, G_SC_NON_INTERLACE, 0, gBorderHeight, SCREEN_WIDTH,
                      SCREEN_HEIGHT - gBorderHeight);
        render_hud();

        gDPSetScissor(gDisplayListHead++, G_SC_NON_INTERLACE, 0, 0, SCREEN_WIDTH, SCREEN_HEIGHT);
        render_text_labels();
#ifdef PUPPYPRINT
        puppyprint_print_deferred();
#endif
        do_cutscene_handler();
        print_displaying_credits_entry();
        gDPSetScissor(gDisplayListHead++, G_SC_NON_INTERLACE, 0, gBorderHeight, SCREEN_WIDTH,
                      SCREEN_HEIGHT - gBorderHeight);
        gMenuOptSelectIndex = render_menus_and_dialogs();

        if (gMenuOptSelectIndex != 0) {
            gSaveOptSelectIndex = gMenuOptSelectIndex;
        }

        if (gViewportClip != NULL) {
            make_viewport_clip_rect(gViewportClip);
        } else
            gDPSetScissor(gDisplayListHead++, G_SC_NON_INTERLACE, 0, gBorderHeight, SCREEN_WIDTH,
                          SCREEN_HEIGHT - gBorderHeight);

        if (gWarpTransition.isActive) {
            if (gWarpTransDelay == 0) {
                gWarpTransition.isActive = !render_screen_transition(gWarpTransition.type, gWarpTransition.time,
                                                                     &gWarpTransition.data);
                if (!gWarpTransition.isActive) {
                    if (gWarpTransition.type & WARP_TRANSITION_FADE_INTO) {
                        gWarpTransition.pauseRendering = TRUE;
                    } else {
                        set_warp_transition_rgb(0, 0, 0);
                    }
                }
            } else {
                gWarpTransDelay--;
            }
        }
#ifdef S2DEX_TEXT_ENGINE
        s2d_init();

        // place any custom text engine code here if not using deferred prints

        s2d_handle_deferred();
        s2d_stop();
#endif
    } else {
        render_text_labels();
#ifdef PUPPYPRINT
        puppyprint_print_deferred();
#endif
        if (gViewportClip != NULL) {
            clear_viewport(gViewportClip, gWarpTransFBSetColor);
        } else {
            clear_framebuffer(gWarpTransFBSetColor);
        }
    }

    gViewportOverride = NULL;
    gViewportClip     = NULL;

    profiler_update(PROFILER_TIME_GFX, profiler_get_delta(PROFILER_DELTA_COLLISION) - first);
    profiler_print_times();
#ifdef PUPPYPRINT_DEBUG
    puppyprint_render_profiler();
#endif
}
