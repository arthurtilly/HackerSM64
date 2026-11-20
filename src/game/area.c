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
};

u8 sSpawnTypeFromWarpBhv[] = {
    MARIO_SPAWN_DOOR_WARP,             MARIO_SPAWN_IDLE,                 MARIO_SPAWN_PIPE,                  MARIO_SPAWN_PIPE,
    MARIO_SPAWN_PIPE,                  MARIO_SPAWN_TELEPORT,             MARIO_SPAWN_INSTANT_ACTIVE,        MARIO_SPAWN_AIRBORNE,
    MARIO_SPAWN_HARD_AIR_KNOCKBACK,    MARIO_SPAWN_SPIN_AIRBORNE_CIRCLE, MARIO_SPAWN_DEATH,                 MARIO_SPAWN_SPIN_AIRBORNE,
    MARIO_SPAWN_FLYING,                MARIO_SPAWN_SWIMMING,             MARIO_SPAWN_PAINTING_STAR_COLLECT, MARIO_SPAWN_PAINTING_DEATH,
    MARIO_SPAWN_AIRBORNE_STAR_COLLECT, MARIO_SPAWN_AIRBORNE_DEATH,       MARIO_SPAWN_LAUNCH_STAR_COLLECT,   MARIO_SPAWN_LAUNCH_DEATH,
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

void apply_zone_gravity(struct Object *obj) {
    Vec3f sum = { 0, 0, 0 };
    s32 priority = -0x8001;
    for (s32 i = 0; i < sZoneGravityCount; i++) {
        const struct ZoneGravity *field = &gZoneGravity[i];
        if (field->priority < priority) continue;
        Vec3f down;
        vec3_diff(down, field->center, &obj->oPosVec);
        f32 distSq = vec3_sumsq(down);
        if (field->radius > 0 && distSq > sqr(field->radius)) continue;
        if (field->type == ZONE_GRAVITY_POINT) {
            if (distSq < NEAR_ZERO) continue;
            vec3_scale(down, 1.0f / sqrtf(distSq));
        } else {
            vec3_copy(down, field->down);
        }
        if (field->priority > priority) {
            vec3_copy(sum, down);
            priority = field->priority;
        } else {
            vec3_add(sum, down);
        }
    }
    obj_set_gravity_direction(obj, vec3_sumsq(sum) > NEAR_ZERO ? sum : gVec3fNY);
}

static void load_zone(struct Area *area) {
    const struct LevelZone *zone = area->zone;
    sZoneGravityCount = zone->gravity.size / sizeof(struct ZoneGravity);
    gZoneGravity = read_zone_table(&zone->gravity, MEMORY_POOL_LEFT);

    if (area->camera && zone->cameras.size) {
        struct ZoneCamera *zones = read_zone_table(&zone->cameras, MEMORY_POOL_LEFT);
        area->camera->zones = zones;
        area->camera->zoneCount = zone->cameras.size / sizeof(*zones);
        for (s32 i = 0; i < area->camera->zoneCount; i++) {
            Quat q;
            quat_from_zxy(&q, zones[i].boxAngle);
            zones[i].worldToBox = (Quat){ -q.x, -q.y, -q.z, q.w };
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

void load_area(s32 index) {
    if (gCurrentArea || (u32) index >= AREA_COUNT || !gAreas[index] || !gAreas[index]->layout) return;

    struct Area *area = gCurrentArea = gAreas[index];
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
    // The preceding frame may still be drawing from these banks.
    if (sLevelModelBank || sLevelSkybox) wait_for_gfx_task();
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
