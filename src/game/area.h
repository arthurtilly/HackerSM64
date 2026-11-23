#ifndef AREA_H
#define AREA_H

#include <PR/ultratypes.h>

#include "types.h"
#include "level_zone.h"
#include "camera.h"
#include "engine/graph_node.h"

struct WarpNode {
    /*00*/ u8 id;
    /*01*/ u8 destLevel;
    /*02*/ u8 destArea;
    /*03*/ u8 destNode;
};

struct ObjectWarpNode {
    /*0x00*/ struct WarpNode node;
    /*0x04*/ struct ObjectWarpNode *next;
};

struct SpawnInfo {
    /*0x00*/ Vec3s startPos;
    /*0x06*/ Vec3s startAngle;
    /*0x0C*/ s8 areaIndex;
    /*0x0D*/ s8 activeAreaIndex;
    u8 respawnBits;
    /*0x10*/ u32 behaviorArg;
    /*0x14*/ const void *behaviorScript;
    /*0x18*/ struct GraphNode *model;
    /*0x1C*/ struct SpawnInfo *next;
};

struct Whirlpool {
    struct Whirlpool *next;
    Vec3s pos;
    s16 strength;
    s16 radius;
};

enum AreaFlags {
    AREA_FLAG_UNLOAD,
    AREA_FLAG_LOAD
};

struct ObjectRestPose {
    Mat4 world;
    Mtx fixed;
};

struct Area {
    s8 index;
    s8 flags;
    TerrainData terrainType;
    void *layout;
    struct GraphNodeRoot *graphNode;
    struct Camera *camera;
    const struct LevelZone *zone;
    const struct ZoneRail *rails;
    const struct ZoneRail *flyInRail;
    const struct RailCameraShot *flyInShots;
    const struct ZoneLight *lights;
    struct ObjectRestPose *restPoses;
    u16 railCount, flyInShotCount, lightCount;
    struct PlanetSystem *planet;
    TerrainData *terrainData; // Inline terrain for the title and file menus.
    struct SpawnInfo *objectSpawnInfos;
    struct ObjectWarpNode *warpNodes;
    struct WarpNode *paintingWarpNodes;
    struct Whirlpool *whirlpools;
    u8 *respawnBits;
    TerrainData *waterHeights;
    u8 *skyboxStart, *skyboxEnd;
    u16 musicParam, musicParam2;
    u8 dialog[2];
    u8 useEchoOverride;
    s8 echoOverride;
#ifdef BETTER_REVERB
    u8 betterReverbPreset;
#endif
};

// All the transition data to be used in screen_transition.c
struct WarpTransitionData {
    /*0x00*/ u8 red;
    /*0x01*/ u8 green;
    /*0x02*/ u8 blue;

    /*0x04*/ s16 startTexRadius;
    /*0x06*/ s16 endTexRadius;
    /*0x08*/ s16 startTexX;
    /*0x0A*/ s16 startTexY;
    /*0x0C*/ s16 endTexX;
    /*0x0E*/ s16 endTexY;

    /*0x10*/ s16 angleSpeed;
};

enum WarpTransitionFadeDirections {
    WARP_TRANSITION_FADE_FROM,
    WARP_TRANSITION_FADE_INTO
};

enum WarpTransitionTypes {
    WARP_TRANSITION_TYPE_COLOR  = 0x00,
    WARP_TRANSITION_TYPE_STAR   = 0x08,
    WARP_TRANSITION_TYPE_CIRCLE = 0x0A,
    WARP_TRANSITION_TYPES_LARGE = 0x0E,
    WARP_TRANSITION_TYPE_MARIO  = 0x10,
    WARP_TRANSITION_TYPE_BOWSER = 0x12,
    WARP_TRANSITION_TYPES_MASK  = 0x1E
};


enum WarpTransitions {
    WARP_TRANSITION_FADE_FROM_COLOR  = (WARP_TRANSITION_TYPE_COLOR  | WARP_TRANSITION_FADE_FROM), // 0x00
    WARP_TRANSITION_FADE_INTO_COLOR  = (WARP_TRANSITION_TYPE_COLOR  | WARP_TRANSITION_FADE_INTO), // 0x01
    WARP_TRANSITION_FADE_FROM_STAR   = (WARP_TRANSITION_TYPE_STAR   | WARP_TRANSITION_FADE_FROM), // 0x08
    WARP_TRANSITION_FADE_INTO_STAR   = (WARP_TRANSITION_TYPE_STAR   | WARP_TRANSITION_FADE_INTO), // 0x09
    WARP_TRANSITION_FADE_FROM_CIRCLE = (WARP_TRANSITION_TYPE_CIRCLE | WARP_TRANSITION_FADE_FROM), // 0x0A
    WARP_TRANSITION_FADE_INTO_CIRCLE = (WARP_TRANSITION_TYPE_CIRCLE | WARP_TRANSITION_FADE_INTO), // 0x0B
    WARP_TRANSITION_FADES_FROM_LARGE = (WARP_TRANSITION_TYPES_LARGE | WARP_TRANSITION_FADE_FROM), // 0x0E
    WARP_TRANSITION_FADES_INTO_LARGE = (WARP_TRANSITION_TYPES_LARGE | WARP_TRANSITION_FADE_INTO), // 0x0F
    WARP_TRANSITION_FADE_FROM_MARIO  = (WARP_TRANSITION_TYPE_MARIO  | WARP_TRANSITION_FADE_FROM), // 0x10
    WARP_TRANSITION_FADE_INTO_MARIO  = (WARP_TRANSITION_TYPE_MARIO  | WARP_TRANSITION_FADE_INTO), // 0x11
    WARP_TRANSITION_FADE_FROM_BOWSER = (WARP_TRANSITION_TYPE_BOWSER | WARP_TRANSITION_FADE_FROM), // 0x12
    WARP_TRANSITION_FADE_INTO_BOWSER = (WARP_TRANSITION_TYPE_BOWSER | WARP_TRANSITION_FADE_INTO), // 0x13
};

struct WarpTransition {
    /*0x00*/ u8 isActive;       // Is the transition active. (either TRUE or FALSE)
    /*0x01*/ u8 type;           // Determines the type of transition to use (circle, star, etc.)
    /*0x02*/ u8 time;           // Amount of time to complete the transition (in frames)
    /*0x03*/ u8 pauseRendering; // Should the game stop rendering. (either TRUE or FALSE)
    /*0x04*/ struct WarpTransitionData data;
};

enum CurrSaveFileNum {
    SAVE_FILE_NUM_A = 0x1,
    SAVE_FILE_NUM_B,
    SAVE_FILE_NUM_C,
    SAVE_FILE_NUM_D,
};

enum MenuOption {
    MENU_OPT_NONE,
    MENU_OPT_1,
    MENU_OPT_2,
    MENU_OPT_3,
    MENU_OPT_DEFAULT = MENU_OPT_1,

    // Course Pause Menu
    MENU_OPT_CONTINUE = MENU_OPT_1,
    MENU_OPT_EXIT_COURSE = MENU_OPT_2,
    MENU_OPT_CAMERA_ANGLE_R = MENU_OPT_3,

    // Save Menu
    MENU_OPT_SAVE_AND_CONTINUE = MENU_OPT_1,
    MENU_OPT_SAVE_AND_QUIT = MENU_OPT_2,
    MENU_OPT_CONTINUE_DONT_SAVE = MENU_OPT_3
};

extern struct GraphNode **gLoadedGraphNodes;
extern struct SpawnInfo gPlayerSpawnInfos[];
extern struct GraphNode *gGraphNodePointers[MODEL_ID_COUNT];
extern struct WarpTransition gWarpTransition;
extern s16 gCurrCourseNum;
extern s16 gCurrActNum;
extern s16 gCurrAreaIndex;
extern s16 gSavedCourseNum;
extern s16 gMenuOptSelectIndex;
extern s16 gSaveOptSelectIndex;

extern struct SpawnInfo *gMarioSpawnInfo;

extern struct Area *gAreas[AREA_COUNT];
extern struct PlanetSystem *gPlanetSystems;
extern struct Area *gCurrentArea;

extern s16 gCurrSaveFileNum;
extern s16 gCurrLevelNum;


void override_viewport_and_clip(Vp *a, Vp *b, u8 c, u8 d, u8 e);
void print_intro_text(void);
u32 get_mario_spawn_type(struct Object *obj);
struct ObjectWarpNode *area_get_warp_node(u8 id);
struct Object *get_destination_warp_object(u8 warpDestId);
void clear_areas(void);
void load_area(s32 index);
void unload_area(void);
void load_mario_area(void);
void unload_mario_area(void);
void area_update_objects(void);
enum { GRAVITY_TURN_STEP = 0x400 }; // 5.625 degrees per 30 Hz frame.
void apply_zone_gravity(struct Object *obj);
const struct ZoneRail *area_get_rail(const struct Area *area, u32 id);
void rail_prepare(struct ZoneRailPoint *points, s32 count);
// Progress is a fraction of total rail distance. Direction is optional and has unit length on a moving span.
void rail_sample(const struct ZoneRail *rail, f32 progress, Vec3f pos, Vec3f direction);
// Start at zero, then carry the same frame through successive samples of a flight.
void rail_follow(const struct ZoneRail *rail, f32 progress, s16 initialYaw, Vec3f pos, Quat *frame);
const struct ZoneLight *area_light_at(const Vec3f pos);
extern const struct ZoneGravity *gZoneGravity;
void play_transition(s16 transType, s16 time, u8 red, u8 green, u8 blue);
void play_transition_after_delay(s16 transType, s16 time, u8 red, u8 green, u8 blue, s16 delay);
void render_game(void);

#endif // AREA_H
