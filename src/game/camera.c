#include <ultra64.h>

#include "sm64.h"
#include "camera.h"
#include "level_zone.h"
#include "seq_ids.h"
#include "dialog_ids.h"
#include "audio/external.h"
#include "mario_misc.h"
#include "game_init.h"
#include "hud.h"
#include "engine/math_util.h"
#include "area.h"
#include "engine/surface_collision.h"
#include "engine/behavior_script.h"
#include "level_update.h"
#include "ingame_menu.h"
#include "mario_actions_cutscene.h"
#include "save_file.h"
#include "object_helpers.h"
#include "object_collision.h"
#include "print.h"
#include "spawn_sound.h"
#include "behavior_actions.h"
#include "behavior_data.h"
#include "object_list_processor.h"
#include "paintings.h"
#include "engine/graph_node.h"
#include "config.h"
#include "puppyprint.h"
#include "profiling.h"

#define CBUTTON_MASK (U_CBUTTONS | D_CBUTTONS | L_CBUTTONS | R_CBUTTONS)
#define MARIO_CAMERA_ZOOMED_OUT_DISTANCE 1400.f

/**
 * @file camera.c
 * Implements camera controls, movement, and cutscenes.
 * Gameplay positions stay in world space. Orbit pitch and yaw use the active
 * camera frame, where +Y is up and yaw turns from +Z toward +X.
 */

// BSS
static Vec3f sLastMarioPos;
static struct {
    Vec3f lastPos, lastFocus;
    f32 posDist, focDist;
    s16 posPitch, posYaw, focPitch, focYaw;
    s16 framesLeft;
} sModeTransition;
/**
 * Global array of PlayerCameraState.
 * L is real.
 */
struct PlayerCameraState gPlayerCameraState[2];
/**
 * Direction controlled by player 2, moves the focus during the credits.
 */
Vec3f sPlayer2FocusOffset;
/**
 * The pitch used for the credits easter egg.
 */
s16 sCreditsPlayer2Pitch;
/**
 * The yaw used for the credits easter egg.
 */
s16 sCreditsPlayer2Yaw;
/**
 * Lakitu's position and focus.
 * @see LakituState
 */
struct LakituState gLakituState;
struct CameraFOVStatus sFOVState;
struct Camera *gCamera;
/**
 * The progress (from 0 to 1) through the current spline segment.
 * When it becomes >= 1, 1.0 is subtracted from it and sCutsceneSplineSegment is increased.
 */
f32 sCutsceneSplineSegmentProgress;

/**
 * The current segment of the CutsceneSplinePoint[] being used.
 */
s16 sCutsceneSplineSegment;

// Shaky Hand-held Camera effect variables
struct HandheldShakePoint sHandheldShakeSpline[4];
s16 sHandheldShakeMag;
f32 sHandheldShakeTimer;
f32 sHandheldShakeInc;
s16 sHandheldShakePitch;
s16 sHandheldShakeYaw;
s16 sHandheldShakeRoll;

/**
 * Controls which object to spawn in the intro and ending cutscenes.
 */
u32 gCutsceneObjSpawn;
/**
 * Controls when an object-based cutscene should end. It's only used in the star spawn cutscenes, but
 * Yoshi also toggles this.
 */
s32 gObjCutsceneDone;

/**
 * Determines which R-Trigger mode is selected in the pause menu.
 */
static s16 sSelectionFlags;

/**
 * Flags that determine what movements the camera should start / do this frame.
 */
s16 gCameraMovementFlags;

/**
 * Flags that change how modes operate and how Lakitu moves.
 * The most commonly used flag is CAM_FLAG_SMOOTH_MOVEMENT, which makes Lakitu fly to the next position,
 * instead of warping.
 */
s16 sStatusFlags;
/**
 * Flags that control buzzes and sounds that play, mostly for C-button input.
 */
s16 sCameraSoundFlags;
/**
 * Stores what C-Buttons are pressed this frame.
 */
u16 sCButtonsPressed;
/**
 * A copy of gDialogID, the dialog displayed during the cutscene.
 */
s16 sCutsceneDialogID;
/**
 * The currently playing shot in the cutscene.
 */
s16 sCutsceneShot;
/**
 * The current frame of the cutscene shot.
 */
s16 gCutsceneTimer;

s16 sCSideButtonYaw;

/**
 * Sound timer used to space out sounds in behind Mario mode
 */
s16 sBehindMarioSoundTimer;

/**
 * The camera's pitch in C-Up mode. Mainly controls Mario's head rotation.
 */
s16 sCUpCameraPitch;
/**
 * The current mode's yaw, which gets added to the camera's yaw.
 */
s16 sModeOffsetYaw;

// Player-selected orbit yaw, relative to the base bearing for Tower and Parallel.
s16 s8DirYaw;

/**
 * The distance that the camera will look ahead of Mario in the direction Mario is facing.
 */
f32 sPanDistance;

/**
 * When Mario gets in the cannon, it is pointing straight up and rotates down.
 * This is used to make the camera start up and rotate down, like the cannon.
 */
f32 sCannonYOffset;
// Each shot stores its working positions and angles here.
static struct CutsceneVariable sCutsceneVars[10];
static s16 sLastMode;
static struct {
    Vec3f pos, focus, up;
} sCameraStoreCUp;
static struct {
    Vec3f focus;
    f32 distance;
    s16 pitch, yaw, turn, roll, left, duration;
} sCUpEntry;

/**
 * The information stored during cutscenes
 */
struct CameraStoredInfo sCameraStoreCutscene;

// first iteration of data
struct Object *gCutsceneFocus = NULL;

/**
 * The information of a second focus camera used by some objects
 */
struct Object *gSecondCameraFocus = NULL;

/**
 * How fast the camera's yaw should approach the next yaw.
 */
s16 sYawSpeed = 0x400;

/**
 * A cutscene that plays when the player interacts with an object
 */
u8 sObjectCutscene = CUTSCENE_NONE;

/**
 * The ID of the cutscene that ended. It's set to 0 if no cutscene ended less than 8 frames ago.
 *
 * It is only used to prevent the same cutscene from playing twice before 8 frames have passed.
 */
u8 gRecentCutscene = CUTSCENE_NONE;

/**
 * A timer that increments for 8 frames when a cutscene ends.
 * When it reaches 8, it sets gRecentCutscene to 0.
 */
u8 sFramesSinceCutsceneEnded = 0;
/**
 * Mario's response to a dialog.
 * 0 = No response yet
 * 1 = Yes
 * 2 = No
 * 3 = Dialog doesn't have a response
 */
u8 sCutsceneDialogResponse = DIALOG_RESPONSE_NONE;
struct PlayerCameraState *sMarioCamState = &gPlayerCameraState[0];

/**
 * Starts a camera shake triggered by an interaction
 */
void set_camera_shake_from_hit(s16 shake) {
    switch (shake) {
        // Makes the camera stop for a bit
        case SHAKE_ATTACK:
            gLakituState.focHSpeed = 0;
            gLakituState.posHSpeed = 0;
            break;

        case SHAKE_FALL_DAMAGE:
            set_camera_pitch_shake(0x60, 0x3, 0x8000);
            set_camera_roll_shake(0x60, 0x3, 0x8000);
            break;

        case SHAKE_GROUND_POUND:
            set_camera_pitch_shake(0x60, 0xC, 0x8000);
            break;

        case SHAKE_SMALL_DAMAGE:
            if (sMarioCamState->action & (ACT_FLAG_SWIMMING | ACT_FLAG_METAL_WATER)) {
                set_camera_yaw_shake(0x200, 0x10, 0x1000);
                set_camera_roll_shake(0x400, 0x20, 0x1000);
                set_fov_shake(0x100, 0x30, 0x8000);
            } else {
                set_camera_yaw_shake(0x80, 0x8, 0x4000);
                set_camera_roll_shake(0x80, 0x8, 0x4000);
                set_fov_shake(0x100, 0x30, 0x8000);
            }

            gLakituState.focHSpeed = 0;
            gLakituState.posHSpeed = 0;
            break;

        case SHAKE_MED_DAMAGE:
            if (sMarioCamState->action & (ACT_FLAG_SWIMMING | ACT_FLAG_METAL_WATER)) {
                set_camera_yaw_shake(0x400, 0x20, 0x1000);
                set_camera_roll_shake(0x600, 0x30, 0x1000);
                set_fov_shake(0x180, 0x40, 0x8000);
            } else {
                set_camera_yaw_shake(0x100, 0x10, 0x4000);
                set_camera_roll_shake(0x100, 0x10, 0x4000);
                set_fov_shake(0x180, 0x40, 0x8000);
            }

            gLakituState.focHSpeed = 0;
            gLakituState.posHSpeed = 0;
            break;

        case SHAKE_LARGE_DAMAGE:
            if (sMarioCamState->action & (ACT_FLAG_SWIMMING | ACT_FLAG_METAL_WATER)) {
                set_camera_yaw_shake(0x600, 0x30, 0x1000);
                set_camera_roll_shake(0x800, 0x40, 0x1000);
                set_fov_shake(0x200, 0x50, 0x8000);
            } else {
                set_camera_yaw_shake(0x180, 0x20, 0x4000);
                set_camera_roll_shake(0x200, 0x20, 0x4000);
                set_fov_shake(0x200, 0x50, 0x8000);
            }

            gLakituState.focHSpeed = 0;
            gLakituState.posHSpeed = 0;
            break;

        case SHAKE_HIT_FROM_BELOW:
            gLakituState.focHSpeed = 0.07f;
            gLakituState.posHSpeed = 0.07f;
            break;

        case SHAKE_SHOCK:
            set_camera_pitch_shake(random_float() * 64.0f, 0x8, 0x8000);
            set_camera_yaw_shake(random_float() * 64.0f, 0x8, 0x8000);
            break;
    }
}

/**
 * Start a shake from the environment
 */
void set_environmental_camera_shake(s16 shake) {
    switch (shake) {
        case SHAKE_ENV_EXPLOSION:
            set_camera_pitch_shake(0x60, 0x8, 0x4000);
            break;

        case SHAKE_ENV_BOWSER_THROW_BOUNCE:
            set_camera_pitch_shake(0xC0, 0x8, 0x4000);
            break;

        case SHAKE_ENV_BOWSER_JUMP:
            set_camera_pitch_shake(0x100, 0x8, 0x3000);
            break;

        case SHAKE_ENV_UNUSED_6:
            set_camera_roll_shake(0x80, 0x10, 0x3000);
            break;

        case SHAKE_ENV_UNUSED_7:
            set_camera_pitch_shake(0x20, 0x8, 0x8000);
            break;

        case SHAKE_ENV_JRB_SHIP_DRAIN:
            set_camera_pitch_shake(0x20, 0x8, 0x8000);
            set_camera_roll_shake(0x400, 0x10, 0x100);
            break;

        case SHAKE_ENV_FALLING_BITS_PLAT:
            set_camera_pitch_shake(0x40, 0x2, 0x8000);
            break;

        case SHAKE_ENV_UNUSED_5:
            set_camera_yaw_shake(-0x200, 0x80, 0x200);
            break;
    }
}

/**
 * Starts a camera shake, but scales the amplitude by the point's distance from the camera
 */
void set_camera_shake_from_point(s16 shake, f32 posX, f32 posY, f32 posZ) {
    switch (shake) {
        case SHAKE_POS_BOWLING_BALL:
            set_pitch_shake_from_point(0x28, 0x8, 0x4000, 2000.0f, posX, posY, posZ);
            break;

        case SHAKE_POS_SMALL:
            set_pitch_shake_from_point(0x80, 0x8, 0x4000, 4000.0f, posX, posY, posZ);
            set_fov_shake_from_point_preset(SHAKE_FOV_SMALL, posX, posY, posZ);
            break;

        case SHAKE_POS_MEDIUM:
            set_pitch_shake_from_point(0xC0, 0x8, 0x4000, 6000.0f, posX, posY, posZ);
            set_fov_shake_from_point_preset(SHAKE_FOV_MEDIUM, posX, posY, posZ);
            break;

        case SHAKE_POS_LARGE:
            set_pitch_shake_from_point(0x100, 0x8, 0x3000, 8000.0f, posX, posY, posZ);
            set_fov_shake_from_point_preset(SHAKE_FOV_LARGE, posX, posY, posZ);
            break;
    }
}

static const struct ZoneCamera sDefaultFollowZone = { .type = CAM_TYPE_FOLLOW };
static struct {
    Quat view, gravity;
    Vec3f focusOffset;
    const f32 *up;
    f32 distance;
    s16 left, duration;
    u8 alignHorizon, followGravity;
} sZoneBlend;
static Vec3f sWarpPanUp, sWarpPanLocalUp;
static struct CameraOffset {
    s16 yaw, pitch;
    f32 pull;
} sCameraOffset;
static s16 sTowerBearing;

static s32 zone_has_fixed_zoom(const struct ZoneCamera *zone) {
    return zone->type == CAM_TYPE_EYEPOS_FIX || zone->type == CAM_TYPE_XZ_PARA;
}

static s32 zone_carries_horizon(const struct ZoneCamera *zone) {
    return zone->type == CAM_TYPE_WONDER_PLANET
        || (zone->type == CAM_TYPE_EYEPOS_FIX && zone->eyeUp == CAM_EYE_UP_TURN);
}

static const struct ZoneCamera *camera_zone_at(const struct Camera *c, const Vec3f pos) {
    const struct ZoneCamera *best = NULL;
    for (s32 i = 0; i < c->zoneCount; i++) {
        const struct ZoneCamera *zone = &c->zones[i];
        if (zone->flags & ZONE_CAMERA_START) {
            if ((gCameraMovementFlags & CAM_MOVE_INIT_CAMERA)
                || gMarioState->action == ACT_GALAXY_FLY_IN_LAND) return zone;
            continue;
        }
        if (best && zone->priority <= best->priority) continue;
        if (zone->halfSize[0]) {
            Vec3f delta;
            vec3_diff(delta, pos, zone->center);
            if (zone->worldToBox.w != 1.f) quat_rotate_vec3f(delta, &zone->worldToBox, delta);
            if (absf(delta[0]) > zone->halfSize[0] || absf(delta[1]) > zone->halfSize[1]
                || absf(delta[2]) > zone->halfSize[2]) continue;
            if ((zone->flags & ZONE_CAMERA_CYLINDER)
                && sqr(delta[0]) + sqr(delta[2]) > sqr((f32)zone->halfSize[0])) continue;
        }
        best = zone;
    }
    return best ? best : &sDefaultFollowZone;
}

// Unit direction from focus to eye. Keep a bearing even on a coincident cutscene frame.
static f32 camera_back(Vec3f back, const Vec3f pos, const Vec3f focus) {
    vec3_diff(back, pos, focus);
    f32 distance = vec3_mag(back);
    if (distance > NEAR_ZERO) {
        vec3_scale(back, 1.f / distance);
    } else {
        vec3_copy(back, gCamera->frame[2]);
    }
    return distance;
}

static void camera_screen_up(Vec3f up, const Vec3f back, const Vec3f reference) {
    Vec3f right;
    vec3_cross(right, reference, back);
    if (vec3_sumsq(right) < NEAR_ZERO) {
        if (absf(vec3_dot(back, gCamera->frame[1])) > 0.99f) {
            // A top-down placement still has an authored screen-right direction.
            Vec3f local = { coss(gCamera->nextYaw), 0.f, -sins(gCamera->nextYaw) };
            linear_mtxf_mul_vec3f(gCamera->frame, right, local);
        } else {
            vec3_cross(right, gCamera->frame[1], back);
        }
    }
    vec3_normalize(right);
    vec3_cross(up, back, right);
}

static void camera_zone_up(const struct Camera *c, Vec3f up) {
    if (sZoneBlend.up == sWarpPanUp) {
        linear_mtxf_mul_vec3f(c->frame, up, sWarpPanLocalUp);
    } else {
        vec3_scale_dest(up, c->frame[1], (c->zone->flags & ZONE_CAMERA_INVERT_UP) ? -1.f : 1.f);
    }
}

static const Quat *camera_player_frame(void) {
    return gMarioState->gravityTurnActive ? &gMarioState->drawGravity : &gMarioObject->gravityFrame;
}

static void update_camera_frame(struct Camera *c, const struct ZoneCamera *zone, s32 changed) {
    if (zone->type == CAM_TYPE_WONDER_PLANET) {
        mtxf_from_quat(c->frame, &gMarioObject->gravityFrame, gVec3fZero);
    } else if ((zone->type == CAM_TYPE_FOLLOW && (zone->flags & ZONE_CAMERA_FOLLOW_GRAVITY))
               || (zone->type == CAM_TYPE_EYEPOS_FIX && zone->eyeUp == CAM_EYE_UP_PLAYER)) {
        Vec3f arm;
        s32 follow = !changed && zone->type == CAM_TYPE_FOLLOW && !c->cutscene && c->mode == c->defMode;
        if (follow) {
            // Carry the previous eye around the curve before Follow accounts for Mario's step.
            vec3_diff(arm, gLakituState.goalPos, sLastMarioPos);
            linear_mtxf_transpose_mul_vec3f(c->frame, arm, arm);
        }
        mtxf_from_quat(c->frame, camera_player_frame(), gVec3fZero);
        if (follow) {
            linear_mtxf_mul_vec3f(c->frame, arm, arm);
            vec3_sum(gLakituState.goalPos, sLastMarioPos, arm);
        }
    } else if (changed) {
        Quat rotation;
        quat_from_zxy(&rotation, zone->angle);
        mtxf_from_quat(c->frame, &rotation, gVec3fZero);
    }
}

static void start_view_blend(struct Camera *c, s16 frames, const f32 *up, Vec3f back) {
    sZoneBlend.distance = camera_back(back, gLakituState.pos, gLakituState.focus);
    camera_screen_up(c->viewUp, back, c->viewUp);
    quat_from_up_forward(&sZoneBlend.view, c->viewUp, back);
    vec3_diff(sZoneBlend.focusOffset, gLakituState.focus, sLastMarioPos);
    sZoneBlend.left = sZoneBlend.duration = MAX(frames, 1);
    sZoneBlend.up = up;
    sZoneBlend.alignHorizon = up == NULL;
    sZoneBlend.followGravity = FALSE;
    vec3_copy(gLakituState.curPos, gLakituState.pos);
    vec3_copy(gLakituState.curFocus, gLakituState.focus);
    sCameraOffset = (struct CameraOffset) { 0 };
}

static void update_camera_zone(struct Camera *c, const struct ZoneCamera *zone, s32 recenter) {
    const struct ZoneCamera *previous = c->zone;
    s32 init = gCameraMovementFlags & CAM_MOVE_INIT_CAMERA;
    s32 changed = zone != previous || init;
    update_camera_frame(c, zone, changed);
    recenter = recenter && zone->type == CAM_TYPE_WONDER_PLANET && c->mode == c->defMode;
    if (!changed && !recenter) return;
    if (changed) sZoneBlend.up = NULL;
    c->zone = zone;
    sCSideButtonYaw = 0;
    if (zone_has_fixed_zoom(zone)) sPanDistance = 0.f;
    if (init) {
        sZoneBlend.left = 0;
        camera_zone_up(c, c->viewUp);
        return;
    }
    if (!c->cutscene && c->mode == CAMERA_MODE_C_UP) return;

    // A second boundary can interrupt a blend. Start from the view actually on screen.
    Vec3f back;
    start_view_blend(c, zone->transitionFrames ? zone->transitionFrames : 16, NULL, back);
    sZoneBlend.alignHorizon = !zone_carries_horizon(zone) || recenter;
    sZoneBlend.followGravity = (zone->flags & ZONE_CAMERA_FOLLOW_GRAVITY)
                            || (previous && (previous->flags & ZONE_CAMERA_FOLLOW_GRAVITY));
    if (sZoneBlend.followGravity) sZoneBlend.gravity = *camera_player_frame();

    f32 x = vec3_dot(back, c->frame[0]), z = vec3_dot(back, c->frame[2]);
    if (sqr(x) + sqr(z) < NEAR_ZERO) {
        Vec3f right;
        vec3_cross(right, c->viewUp, back);
        x = -vec3_dot(right, c->frame[2]);
        z = vec3_dot(right, c->frame[0]);
    }
    sTowerBearing = gLakituState.yaw = gLakituState.nextYaw = atan2s(z, x);
    s8DirYaw = (zone->type == CAM_TYPE_TOWER || zone->type == CAM_TYPE_XZ_PARA) ? 0 : gLakituState.nextYaw;
}

static void camera_orbit(const struct Camera *c, Vec3f dst, const Vec3f from, f32 distance, s16 pitch, s16 yaw) {
    Vec3f offset;
    vec3f_set_dist_and_angle(gVec3fZero, offset, distance, pitch, yaw);
    linear_mtxf_mul_vec3f(c->frame, offset, offset);
    vec3_sum(dst, from, offset);
}

void pan_camera_after_warp(struct Camera *c) {
    Vec3f back, travel;
    vec3_copy(sWarpPanUp, c->viewUp);
    vec3_diff(travel, sMarioCamState->pos, sLastMarioPos);
    vec3_add(gLakituState.goalFocus, travel);
    vec3_add(gLakituState.goalPos, travel);
    reset_camera(c);
    gCameraMovementFlags &= ~CAM_MOVE_INIT_CAMERA;
    c->cutscene = CUTSCENE_NONE;
    c->zone = NULL;
    update_camera_zone(c, camera_zone_at(c, sMarioCamState->pos), FALSE);
    // Keep the entry horizon in the exit camera's frame when the pan finishes.
    linear_mtxf_transpose_mul_vec3f(c->frame, sWarpPanLocalUp, sWarpPanUp);
    // sLastMarioPos already points at the exit. The blend includes the whole warp displacement.
    start_view_blend(c, 30, sWarpPanUp, back);
}

void release_pipe_camera(struct Camera *c) {
    if (sZoneBlend.up == sWarpPanUp) {
        Vec3f back;
        start_view_blend(c, c->zone->transitionFrames ? c->zone->transitionFrames : 16, NULL, back);
    }
}

static void camera_orbit_angles(const struct Camera *c, const Vec3f from, const Vec3f to,
                               f32 *dist, s16 *pitch, s16 *yaw) {
    Vec3f delta;
    vec3_diff(delta, to, from);
    linear_mtxf_transpose_mul_vec3f(c->frame, delta, delta);
    vec3f_get_dist_and_angle(gVec3fZero, delta, dist, pitch, yaw);
    if (sqr(delta[0]) + sqr(delta[2]) < NEAR_ZERO) *yaw = c->yaw;
}

static void blend_zone_view(struct Camera *c, Vec3f pos, Vec3f focus) {
    Vec3f back, up;
    Quat target;
    f32 distance = camera_back(back, pos, focus);
    if (sZoneBlend.followGravity) {
        const Quat *gravity = camera_player_frame();
        Quat turn = { -sZoneBlend.gravity.x, -sZoneBlend.gravity.y, -sZoneBlend.gravity.z, sZoneBlend.gravity.w };
        quat_mul(&turn, gravity, &turn);
        quat_rotate_vec3f(sZoneBlend.focusOffset, &turn, sZoneBlend.focusOffset);
        // Carry a trailing eye over the rim. An eye already facing the new shot can hold its bearing.
        Vec3f previousBack, turnedBack;
        quat_rotate_vec3f(previousBack, &sZoneBlend.view, gVec3fZ);
        quat_rotate_vec3f(turnedBack, &turn, previousBack);
        if (vec3_dot(turnedBack, back) > vec3_dot(previousBack, back)) {
            quat_mul(&sZoneBlend.view, &turn, &sZoneBlend.view);
        }
        sZoneBlend.gravity = *gravity;
    }
    if (sZoneBlend.up || sZoneBlend.alignHorizon) {
        if (!sZoneBlend.up) camera_zone_up(c, up);
        camera_screen_up(up, back, sZoneBlend.up ? sZoneBlend.up : up);
        quat_from_up_forward(&target, up, back);
    } else {
        Vec3f previous;
        Quat turn;
        quat_rotate_vec3f(previous, &sZoneBlend.view, gVec3fZ);
        quat_rotate_vec3f(up, &sZoneBlend.view, gVec3fY);
        quat_from_to(&turn, previous, back, up);
        quat_mul(&target, &turn, &sZoneBlend.view);
    }
    // Galaxy approaches the live pose at a squared rate, twice per 30 Hz frame.
    f32 rate = sqr(1.f - (f32)--sZoneBlend.left / sZoneBlend.duration);
    f32 t = rate * (2.f - rate);
    quat_nlerp(&sZoneBlend.view, &sZoneBlend.view, &target, t);
    quat_rotate_vec3f(back, &sZoneBlend.view, gVec3fZ);
    quat_rotate_vec3f(c->viewUp, &sZoneBlend.view, gVec3fY);
    sZoneBlend.distance = lerpf(sZoneBlend.distance, distance, t);
    for (s32 i = 0; i < 3; i++) {
        f32 offset = focus[i] - sMarioCamState->pos[i];
        sZoneBlend.focusOffset[i] = lerpf(sZoneBlend.focusOffset[i], offset, t);
        focus[i] = sMarioCamState->pos[i] + sZoneBlend.focusOffset[i];
        pos[i] = focus[i] + back[i] * sZoneBlend.distance;
    }
}

static void camera_offset_up(const struct Camera *c, Vec3f dst, const Vec3f from, f32 height) {
    for (s32 i = 0; i < 3; i++) dst[i] = from[i] + height * c->frame[1][i];
}

static void camera_mario_focus(Vec3f focus, f32 height) {
    if (gMarioState->gravityTurnActive) {
        for (s32 i = 0; i < 3; i++) focus[i] = sMarioCamState->pos[i] + height * gMarioState->drawCenter[i];
    } else {
        obj_offset_up(gMarioObject, focus, sMarioCamState->pos, height);
    }
}

static void camera_zone_focus(struct Camera *c) {
    const struct ZoneCamera *zone = c->zone;
    s32 authored = zone->flags & ZONE_CAMERA_TARGET_OFFSET;
    if (authored) {
        vec3s_to_vec3f(c->focus, zone->targetOffset);
        if (zone->flags & ZONE_CAMERA_FOLLOW_GRAVITY) linear_mtxf_mul_vec3f(c->frame, c->focus, c->focus);
        vec3_add(c->focus, sMarioCamState->pos);
    } else {
        camera_mario_focus(c->focus, 125.f);
    }
    if (zone->type == CAM_TYPE_FOLLOW || (!authored && zone->type != CAM_TYPE_EYEPOS_FIX)) {
        f32 drop = 180.f;
        if (gMarioState->floor) {
            f32 height = obj_height(gMarioObject, sMarioCamState->pos);
            drop = CLAMP(height - gMarioState->floorHeight, 0.f, drop);
        }
        obj_offset_up(gMarioObject, c->focus, c->focus, -drop);
    } else if (authored && zone->forwardOffset) {
        Vec3f front;
        obj_yaw_direction(gMarioObject, front, gMarioState->faceAngle[1]);
        for (s32 i = 0; i < 3; i++) c->focus[i] += front[i] * zone->forwardOffset;
    }
}

static void set_fixed_zone_view(struct Camera *c) {
    const struct ZoneCamera *zone = c->zone;
    camera_zone_focus(c);
    if (zone->type == CAM_TYPE_EYEPOS_FIX) {
        Vec3f back;
        vec3s_to_vec3f(c->pos, zone->eyePos);
        vec3_diff(back, c->pos, c->focus);
        f32 x = vec3_dot(back, c->frame[0]), z = vec3_dot(back, c->frame[2]);
        if (sqr(x) + sqr(z) > NEAR_ZERO) {
            c->nextYaw = atan2s(z, x);
        } else if (vec3_sumsq(back) < NEAR_ZERO) {
            // Keep looking in the last direction when Mario crosses the eye itself.
            camera_back(back, gLakituState.pos, gLakituState.focus);
            vec3_diff(c->focus, c->pos, back);
        }
    } else {
        s16 yaw = zone->azimuth - DEGREES(90) + s8DirYaw;
        if (zone->allowTurn && !sZoneBlend.left && !(gCameraMovementFlags & CAM_MOVE_INIT_CAMERA)) {
            yaw = approach_s16_symmetric(c->nextYaw, yaw, DEGREES(4.5f));
        }
        f32 distance = zone->distance ? MAX(zone->distance, 300) : 1200;
        camera_orbit(c, c->pos, c->focus, distance, zone->pitch, yaw);
        c->nextYaw = yaw;
    }
}

static s16 mario_yaw_in_camera(const struct Camera *c) {
    Vec3f forward;
    obj_yaw_direction(gMarioObject, forward, gMarioState->faceAngle[1]);
    f32 x = vec3_dot(forward, c->frame[0]);
    f32 z = vec3_dot(forward, c->frame[2]);
    return sqr(x) + sqr(z) < NEAR_ZERO ? c->nextYaw + 0x8000 : atan2s(z, x);
}

s32 snap_to_45_degrees(s16 angle) {
    if (angle % DEGREES(45)) {
        s16 d1 = ABS(angle) % DEGREES(45);
        s16 d2 = DEGREES(45) - d1;
        if (angle > 0) {
            if (d1 < d2) return angle - d1;
            else return angle + d2;
        } else {
            if (d1 < d2) return angle + d1;
            else return angle - d2;
        }
    }
    return angle;
}

/**
 * Updates the camera in BEHIND_MARIO mode.
 *
 * The C-Buttons rotate the camera 90 degrees left/right and 67.5 degrees up/down.
 */
static void mode_behind_mario_camera(struct Camera *c) {
    f32 dist;
    s16 pitch;
    s16 yaw;
    s16 goalPitch, marioYaw;
    Vec3f forward;
    vec3f_set_dist_and_angle(gVec3fZero, forward, 1.f, gMarioState->faceAngle[0], gMarioState->faceAngle[1]);
    obj_local_to_world(gMarioObject, forward, forward);
    camera_orbit_angles(c, gVec3fZero, forward, &dist, &goalPitch, &marioYaw);
    goalPitch = -goalPitch;
    marioYaw += 0x8000;
    s16 goalYawOff = 0;
    s32 marioView = sSelectionFlags & CAM_MODE_MARIO_ACTIVE;
    f32 maxDist = marioView ? 350.f : 800.f;
    s16 pitchInc = (sMarioCamState->action & (ACT_FLAG_SWIMMING | ACT_FLAG_METAL_WATER)) ? 32 : 128;

    camera_mario_focus(c->focus, marioView ? 120.f : 125.f);
    camera_orbit_angles(c, c->focus, c->pos, &dist, &pitch, &yaw);
    if (dist > maxDist) dist = maxDist;
    // Turn more slowly when looking steeply up or down.
    s16 yawSpeed = CLAMP(32 - ABS(pitch) / 0x200, 1, 32);

    if (sCSideButtonYaw != 0) {
        camera_approach_s16_symmetric_bool(&sCSideButtonYaw, 0, 1);
        yawSpeed = 8;
    }
    if (sBehindMarioSoundTimer != 0) {
        goalPitch = 0;
        camera_approach_s16_symmetric_bool(&sBehindMarioSoundTimer, 0, 1);
        pitchInc = 0x800;
    }

    if (sBehindMarioSoundTimer == 28) {
        if (sCSideButtonYaw < 5 || sCSideButtonYaw > 28) {
            play_sound_cbutton_up();
        }
    }
    if (sCSideButtonYaw == 28) {
        if (sBehindMarioSoundTimer < 5 || sBehindMarioSoundTimer > 28) {
            play_sound_cbutton_up();
        }
    }

    // Holding both axes extends the orbit once per axis.
    u16 horizontal = sCButtonsPressed & (L_CBUTTONS | R_CBUTTONS);
    if (horizontal) {
        if (gPlayer1Controller->buttonPressed & horizontal) play_sound_cbutton_side();
        if (dist < maxDist) camera_approach_f32_symmetric_bool(&dist, maxDist, 5.f);
        goalYawOff = (horizontal & R_CBUTTONS) ? 0x3FF8 : -0x3FF8;
        sCSideButtonYaw = 30;
        yawSpeed = 2;
    }
    u16 vertical = sCButtonsPressed & (U_CBUTTONS | D_CBUTTONS);
    if (vertical) {
        if (gPlayer1Controller->buttonPressed & (U_CBUTTONS | D_CBUTTONS)) play_sound_cbutton_side();
        if (dist < maxDist) camera_approach_f32_symmetric_bool(&dist, maxDist, 5.f);
        goalPitch = (vertical & U_CBUTTONS) ? 0x3000 : -0x3000;
        sBehindMarioSoundTimer = 30;
        pitchInc = 0x800;
    }

    approach_s16_asymptotic_bool(&yaw, marioYaw + goalYawOff, yawSpeed);
    camera_approach_s16_symmetric_bool(&pitch, goalPitch, pitchInc);
    if (dist < 300.f) {
        dist = 300.f;
    }
    camera_orbit(c, c->pos, c->focus, dist, pitch, yaw);
    c->nextYaw = yaw;
    gCameraMovementFlags &= ~CAM_MOVING_INTO_MODE;
    if (c->mode == CAMERA_MODE_WATER_SURFACE) {
        Vec3f probe, down, normal;
        camera_offset_up(c, probe, c->pos, 800.f);
        vec3_scale_dest(down, c->frame[1], -1.f);
        f32 depth = raycast_water_surface(probe, down, 1600.f, normal);
        if (depth >= 0.f) camera_offset_up(c, c->pos, probe, 120.f - depth);
    }
}

// The tower's axis and horizon can be tilted independently. Keep the last bearing
// within Mario's radius of the axis, where small steps could swing the view by 180 degrees.
static void tower_camera_angles(struct Camera *c, const Vec3f focus, s16 *pitch, s16 *yaw) {
    const struct ZoneCamera *zone = c->zone;
    Vec3f radial, axis;
    vec3_diff(radial, focus, zone->towerPoint);
    linear_mtxf_transpose_mul_vec3f(c->frame, radial, radial);
    vec3_copy(axis, zone->towerAxis);
    f32 axisSq = vec3_sumsq(axis);
    if (axisSq > 0.f) {
        f32 along = vec3_dot(radial, axis) / axisSq;
        for (s32 i = 0; i < 3; i++) radial[i] -= along * axis[i];
    } else {
        radial[1] = 0.f;
    }
    f32 flatSq = sqr(radial[0]) + sqr(radial[2]);
    if (flatSq > sqr(40.f)) sTowerBearing = atan2s(radial[2], radial[0]);
    s32 elevation = zone->pitch;
    if (vec3_sumsq(radial) > sqr(40.f)) elevation += atan2s(sqrtf(flatSq), radial[1]);
    *pitch = CLAMP(elevation, -DEGREES(80), DEGREES(80));
    *yaw = sTowerBearing + s8DirYaw;
}

static s16 update_mario_follow(const struct Camera *c, s16 facing, s16 pitch, f32 *distance, s32 zoomChanged) {
    s16 yaw = c->nextYaw;
    s16 turnSpeed = 0;
    if (gMarioState->forwardVel == 0.f) {
        turnSpeed = gPlayer1Controller->stickMag != 0.f ? 0x20 : 0x100;
    }
    // On entry the previous orbit belongs to the outgoing zone.
    if (!sZoneBlend.left || sZoneBlend.left < sZoneBlend.duration) {
        // Mario's travel changes the bearing to the previous eye, even during a skid.
        Vec3f back;
        vec3_diff(back, c->pos, c->focus);
        f32 x = vec3_dot(back, c->frame[0]), z = vec3_dot(back, c->frame[2]);
        f32 radiusSq = sqr(x) + sqr(z);
        if (radiusSq > NEAR_ZERO) yaw = atan2s(z, x);

        // Let Mario approach the eye. Turn it out of his path when he gets close.
        f32 cosPitch = coss(pitch), targetRadius = *distance * cosPitch;
        if (!zoomChanged && radiusSq < sqr(targetRadius)) {
            f32 radius = sqrtf(radiusSq);
            f32 clearance = MIN(250.f, targetRadius * 0.75f);
            if (radius < clearance) {
                radius = clearance;
                turnSpeed = 0x1000;
            }
            *distance = lerpf(radius / cosPitch, *distance, 0.05f);
        }
    }
    if (turnSpeed && !sCSideButtonYaw && get_dialog_id() == DIALOG_NONE) {
        yaw = approach_s16_symmetric(yaw, facing + 0x8000, turnSpeed);
    }
    return yaw;
}

static void set_zone_camera_goal(struct Camera *c) {
    const struct ZoneCamera *zone = c->zone;
    s32 wasWide = gCameraMovementFlags & CAM_MOVE_ZOOMED_OUT;
    gCameraMovementFlags &= ~CAM_MOVING_INTO_MODE;
    handle_c_button_movement(c);
    set_fov_function(CAM_FOV_DEFAULT);
    if (zone_has_fixed_zoom(zone)) {
        set_fixed_zone_view(c);
        return;
    }
    s32 marioView = sSelectionFlags & CAM_MODE_MARIO_ACTIVE;
    s32 marioFollow = marioView && zone->type == CAM_TYPE_FOLLOW;
    s16 facing = mario_yaw_in_camera(c);

#ifdef PARALLEL_LAKITU_CAM
    if (!marioView
#ifdef PUPPYPRINT_DEBUG
        && !sDebugMenu
#endif
    ) {
#ifndef ENABLE_DEBUG_FREE_MOVE
        if (gPlayer1Controller->buttonPressed & U_JPAD) s8DirYaw = zone->type == CAM_TYPE_TOWER ? 0 : facing + 0x8000;
#endif
        if (gPlayer1Controller->buttonPressed & D_JPAD) s8DirYaw = snap_to_45_degrees(s8DirYaw);
        s32 turn = ((gPlayer1Controller->buttonDown & R_JPAD) != 0) - ((gPlayer1Controller->buttonDown & L_JPAD) != 0);
        s8DirYaw += turn * DEGREES(2);
        if (zone->type == CAM_TYPE_TOWER) s8DirYaw = CLAMP(s8DirYaw, -0x4000, 0x4000);
    }
#endif
    s32 wide = gCameraMovementFlags & CAM_MOVE_ZOOMED_OUT;
    f32 far = zone->farDistance ? zone->farDistance : MARIO_CAMERA_ZOOMED_OUT_DISTANCE;
    f32 near = zone->nearDistance ? zone->nearDistance : (marioView ? 350.f : 1000.f);
    f32 distance = wide ? far : near;
    s16 pitch = wide ? (marioView ? DEGREES(25) : DEGREES(16)) : DEGREES(10);
    s16 yaw = c->nextYaw;

    if (zone->type == CAM_TYPE_WONDER_PLANET) {
        camera_mario_focus(c->focus, MARIO_BODY_RADIUS);
    } else {
        camera_zone_focus(c);
    }

    if (zone->type == CAM_TYPE_TOWER) {
        tower_camera_angles(c, c->focus, &pitch, &yaw);
        if (!sZoneBlend.left && !(sStatusFlags & CAM_FLAG_FRAME_AFTER_CAM_INIT)) {
            yaw = approach_s16_symmetric(c->nextYaw, yaw, 0x600);
        }
    } else {
        if (zone->type == CAM_TYPE_WONDER_PLANET) {
            // Let Mario roam relative to the previous world-space eye within the zoom range.
            camera_orbit_angles(c, c->focus, c->pos, &distance, &pitch, &yaw);
            near = zone->nearDistance ? zone->nearDistance : 500.f;
            if (!wide) distance = near;
            else if (!marioView || !wasWide) distance = far;
            else distance = CLAMP(distance, near, far);
            s16 minPitch = zone->pitch ? zone->pitch : DEGREES(45);
            if (sZoneBlend.left && sZoneBlend.alignHorizon) {
                yaw = facing + 0x8000;
                pitch = minPitch;
            }
            // Keep the orbit clear of the ground. The rendered eye turns toward it at a bounded rate.
            pitch = CLAMP(MAX(pitch, minPitch), -DEGREES(80), DEGREES(80));
        } else if (marioFollow) {
            yaw = update_mario_follow(c, facing, pitch, &distance, wide != wasWide);
        }
        if (!marioView) {
            yaw = s8DirYaw;
        } else if (sCSideButtonYaw) {
            s16 next = approach_s16_symmetric(sCSideButtonYaw, 0, 0x200);
            yaw += next - sCSideButtonYaw;
            sCSideButtonYaw = next;
        }
    }

    camera_orbit(c, c->pos, c->focus, distance, pitch, yaw);
    f32 lookAhead = 0.f;
    if (zone->type == CAM_TYPE_FOLLOW && !(sStatusFlags & CAM_FLAG_SLEEPING)) {
        f32 pan = distance * (marioView ? sins(0xC00) : 0.15f) + zone->forwardOffset;
        lookAhead = pan * sins(facing - yaw);
    }
    approach_f32_asymptotic_bool(&sPanDistance, lookAhead, marioFollow ? 0.025f : 0.05f);
    f32 x = coss(yaw) * sPanDistance, z = -sins(yaw) * sPanDistance;
    for (s32 i = 0; i < 3; i++) c->focus[i] += x * c->frame[0][i] + z * c->frame[2][i];
    c->nextYaw = yaw;
}

void store_lakitu_cam_info_for_c_up(struct Camera *c) {
    vec3_diff(sCameraStoreCUp.pos, c->pos, sMarioCamState->pos);
    vec3_diff(sCameraStoreCUp.focus, c->focus, sMarioCamState->pos);
    vec3_copy(sCameraStoreCUp.up, c->viewUp);
}

/**
 * Start C-Up mode. The actual mode change is handled in update_mario_inputs() in mario.c
 *
 * @see update_mario_inputs
 */
void set_mode_c_up(struct Camera *c) {
    if (!(gCameraMovementFlags & CAM_MOVE_C_UP_MODE)) {
        gCameraMovementFlags |= CAM_MOVE_C_UP_MODE;
        store_lakitu_cam_info_for_c_up(c);
        sCameraSoundFlags &= ~CAM_SOUND_C_UP_PLAYED;
    }
}

static void start_c_up(struct Camera *c, s16 frames) {
    const Quat *frame = camera_player_frame();
    Vec3f back, up, right;
    sCUpEntry.distance = camera_back(back, gLakituState.pos, gLakituState.focus);
    camera_screen_up(up, back, c->viewUp);
    vec3_cross(right, up, back);
    quat_unrotate_vec3f(right, frame, right);
    quat_unrotate_vec3f(up, frame, up);
    quat_unrotate_vec3f(back, frame, back);
    f32 horizontal = sqrtf(sqr(back[0]) + sqr(back[2]));
    sCUpEntry.pitch = atan2s(horizontal, back[1]);
    sCUpEntry.yaw = horizontal < NEAR_ZERO ? atan2s(right[0], -right[2]) : atan2s(back[2], back[0]);
    s16 behind = gMarioState->faceAngle[1] + 0x8000;
    sCUpEntry.turn = atan2s(coss(behind), sins(behind)) - sCUpEntry.yaw;
    sCUpEntry.roll = horizontal < NEAR_ZERO ? 0 : atan2s(up[1], -right[1]);
    vec3_diff(sCUpEntry.focus, gLakituState.focus, sMarioCamState->pos);
    quat_unrotate_vec3f(sCUpEntry.focus, frame, sCUpEntry.focus);
    sCUpEntry.left = sCUpEntry.duration = MAX(1, frames);
    sZoneBlend.left = 0;
    vec3_copy(gLakituState.curPos, gLakituState.pos);
    vec3_copy(gLakituState.curFocus, gLakituState.focus);
}

static void update_c_up(struct Camera *c) {
    const Quat *frame = camera_player_frame();
    Vec3f focus = { 0.f, 125.f, 0.f }, offset;
    s16 pitch = sCUpCameraPitch;
    s16 yaw = gMarioState->faceAngle[1] + sModeOffsetYaw + 0x8000;
    f32 distance = 250.f;
    if (sCUpEntry.left) {
        s32 step = sCUpEntry.duration - sCUpEntry.left;
        yaw = sCUpEntry.yaw + sCUpEntry.turn * step / sCUpEntry.duration;
        pitch = sCUpEntry.pitch - sCUpEntry.pitch * step / sCUpEntry.duration;
        distance = sCUpEntry.distance + (distance - sCUpEntry.distance) * step / sCUpEntry.duration;
        for (s32 i = 0; i < 3; i++) {
            focus[i] = sCUpEntry.focus[i] + (focus[i] - sCUpEntry.focus[i]) * step / sCUpEntry.duration;
        }
    }
    quat_rotate_vec3f(c->viewUp, frame, gVec3fY);
    quat_rotate_vec3f(focus, frame, focus);
    vec3_sum(c->focus, gMarioObject->header.gfx.pos, focus);
    vec3f_set_dist_and_angle(gVec3fZero, offset, distance, pitch, yaw);
    quat_rotate_vec3f(offset, frame, offset);
    vec3_sum(c->pos, c->focus, offset);
}

/**
 * Make Mario's head move in C-Up mode.
 */
void move_mario_head_c_up(struct Camera *c) {
    f32 yaw = -gPlayer1Controller->stickX, pitch = gPlayer1Controller->stickY;
    if (c->cutscene && (yaw || pitch) && (zone_carries_horizon(c->zone) || sZoneBlend.left)) {
        // Express screen-relative stick input in the orbit frame when the horizon is banked.
        Vec3f back, orbitUp, right, screenUp;
        camera_back(back, gLakituState.pos, gLakituState.focus);
        camera_screen_up(orbitUp, back, c->frame[1]);
        vec3_cross(right, orbitUp, back);
        camera_screen_up(screenUp, back, c->viewUp);
        f32 co = vec3_dot(screenUp, orbitUp), si = vec3_dot(screenUp, right);
        f32 x = yaw;
        yaw = x * co + pitch * si;
        pitch = pitch * co - x * si;
    }
    sCUpCameraPitch += (s16)(pitch * 10.f);
    sModeOffsetYaw += (s16)(yaw * 10.f);

    // Bound looking up to nearly 80 degrees.
    if (sCUpCameraPitch > 0x38E3) {
        sCUpCameraPitch = 0x38E3;
    }
    // Bound looking down to -45 degrees
    if (sCUpCameraPitch < -0x2000) {
        sCUpCameraPitch = -0x2000;
    }

    // Bound the camera yaw to +-120 degrees
    if (sModeOffsetYaw > 0x5555) {
        sModeOffsetYaw = 0x5555;
    }
    if (sModeOffsetYaw < -0x5555) {
        sModeOffsetYaw = -0x5555;
    }

    // Give Mario's neck natural-looking constraints
    sMarioCamState->headRotation[0] = sCUpCameraPitch * 3 / 4;
    sMarioCamState->headRotation[1] = sModeOffsetYaw * 3 / 4;
}

/**
 * The main update function for C-Up mode
 */
void mode_c_up_camera(struct Camera *c) {
    // Play a sound when entering C-Up mode
    if (!(sCameraSoundFlags & CAM_SOUND_C_UP_PLAYED)) {
        play_sound_cbutton_up();
        sCameraSoundFlags |= CAM_SOUND_C_UP_PLAYED;
    }

    if (sCUpEntry.left) sCUpEntry.left--;
    if (sCUpEntry.left) {
        update_c_up(c);
        if (sCUpEntry.left == 1) gCameraMovementFlags &= ~CAM_MOVING_INTO_MODE;
        return;
    }
    gCameraMovementFlags &= ~CAM_MOVING_INTO_MODE;
    move_mario_head_c_up(c);
    update_c_up(c);
    sPanDistance = 0.f;
    if (gPlayer1Controller->buttonPressed & (A_BUTTON | B_BUTTON | D_CBUTTONS | L_CBUTTONS | R_CBUTTONS)) {
        gCameraMovementFlags &= ~CAM_MOVE_C_UP_MODE;
        play_sound_cbutton_down();
    }
}

/**
 * Updates the camera when Mario is in a cannon.
 * sCannonYOffset is used to make the camera rotate down when Mario has just entered the cannon
 */
void mode_cannon_camera(struct Camera *c) {
    gCameraMovementFlags &= ~CAM_MOVING_INTO_MODE;
    Vec3f aim;
    vec3f_set_dist_and_angle(gVec3fZero, aim, 800.f, gMarioState->faceAngle[0], gMarioState->faceAngle[1]);
    obj_local_to_world(gMarioObject, aim, aim);
    obj_offset_up(gMarioObject, c->pos, sMarioCamState->pos, 125.f);
    vec3_sum(c->focus, c->pos, aim);
    camera_offset_up(c, c->pos, c->pos, sCannonYOffset);
    c->nextYaw = mario_yaw_in_camera(c) + 0x8000;
    if (gPlayer1Controller->buttonPressed & A_BUTTON) {
        set_camera_mode(c, CAMERA_MODE_BEHIND_MARIO, 1);
        sPanDistance = 0.f;
        sCannonYOffset = 0.f;
        sStatusFlags &= ~CAM_FLAG_BLOCK_SMOOTH_MOVEMENT;
    } else {
        sCannonYOffset = approach_f32(sCannonYOffset, 0.f, 100.f, 100.f);
    }
}

// Blend from the previous mode's eye and focus over the requested number of frames.
void transition_next_state(UNUSED struct Camera *c, s16 frames) {
    if (!(sStatusFlags & CAM_FLAG_FRAME_AFTER_CAM_INIT)) {
        sStatusFlags |= CAM_FLAG_START_TRANSITION;
        sModeTransition.framesLeft = frames;
    }
}

void set_camera_mode(struct Camera *c, s16 mode, s16 frames) {
    if (mode == -1) mode = sLastMode;
    if (mode == CAMERA_MODE_NONE) mode = c->defMode;
    if (mode == CAMERA_MODE_8_DIRECTIONS && c->mode != CAMERA_MODE_C_UP
        && (!c->zone || (c->zone->type != CAM_TYPE_TOWER && c->zone->type != CAM_TYPE_XZ_PARA))) {
        s8DirYaw = snap_to_45_degrees(c->yaw);
    }
    sLastMode = c->mode;
    c->mode = gLakituState.mode = mode;
    gCameraMovementFlags |= CAM_MOVING_INTO_MODE;
    sCUpCameraPitch = 0;
    sModeOffsetYaw = 0;
    sCSideButtonYaw = 0;
    Vec3f back;
    if (mode == CAMERA_MODE_C_UP) {
        sModeTransition.framesLeft = 0;
        sStatusFlags &= ~CAM_FLAG_START_TRANSITION;
        sMarioCamState->headRotation[0] = sMarioCamState->headRotation[1] = 0;
        gCameraMovementFlags |= CAM_MOVE_C_UP_MODE;
        start_c_up(c, frames);
    } else if (sLastMode == CAMERA_MODE_C_UP) {
        start_view_blend(c, 12, zone_carries_horizon(c->zone) ? sCameraStoreCUp.up : NULL, back);
        vec3_sum(gLakituState.goalPos, sCameraStoreCUp.pos, sMarioCamState->pos);
        vec3_sum(gLakituState.goalFocus, sCameraStoreCUp.focus, sMarioCamState->pos);
        f32 dist;
        s16 pitch;
        camera_orbit_angles(c, gLakituState.goalFocus, gLakituState.goalPos, &dist, &pitch, &gLakituState.nextYaw);
    }
}

// Bearing for stick down. Rotate the screen plane onto the walking plane, keeping its handedness.
s16 camera_control_yaw(const struct Object *obj, const s16 *heldYaw) {
    const struct Camera *c = gCamera;
    Vec3f view;
    s16 yaw;
    vec3_diff(view, gLakituState.pos, gLakituState.focus);
    if (view[1] >= 0.f && c->viewUp[1] == 1.f && !(obj->header.gfx.transformFlags & GRAPH_OBJ_GRAVITY_FRAME)
        && sqr(view[0]) + sqr(view[2]) > NEAR_ZERO) {
        yaw = atan2s(view[2], view[0]);
    } else {
        Vec3f right, top;
        vec3_normalize(view);
        vec3_cross(right, c->viewUp, view);
        if (vec3_sumsq(right) < NEAR_ZERO) {
            Vec3f tangent = { coss(c->yaw), 0.f, -sins(c->yaw) };
            linear_mtxf_mul_vec3f(c->frame, right, tangent);
        } else {
            vec3_normalize(right);
        }
        vec3_cross(top, view, right);
        obj_world_to_local(obj, right, right);
        obj_world_to_local(obj, top, top);

        // Both axes give a bearing for stick right. Their sum vanishes looking straight up
        // at Mario's feet. Carry a held stick through that view, or start along screen right.
        f32 x = right[0] - top[2], z = right[2] + top[0];
        if (sqr(x) + sqr(z) < 0.0625f) {
            if (heldYaw != NULL) return *heldYaw;
            x = right[0];
            z = right[2];
        }
        yaw = atan2s(z, x) - 0x4000;
    }
    return heldYaw ? approach_s16_symmetric(*heldYaw, yaw, DEGREES(15)) : yaw;
}

static void approach_camera_point(const Vec3f up, Vec3f dst, const Vec3f goal, f32 lateral, f32 vertical) {
    if (!(sStatusFlags & CAM_FLAG_SMOOTH_MOVEMENT)) {
        vec3_copy(dst, goal);
    } else {
        Vec3f delta;
        vec3_diff(delta, goal, dst);
        f32 lift = vec3_dot(delta, up) * (vertical - lateral);
        for (s32 i = 0; i < 3; i++) dst[i] += delta[i] * lateral + up[i] * lift;
    }
}

static s32 camera_uses_collision(const struct Camera *c) {
    switch (c->cutscene) {
        case CUTSCENE_NONE:
            return c->mode != CAMERA_MODE_C_UP && c->mode != CAMERA_MODE_INSIDE_CANNON
                && !(sCameraSoundFlags & CAM_SOUND_FIXED_ACTIVE) && !(c->zone->flags & ZONE_CAMERA_NO_COLLISION);
        case CUTSCENE_EXIT_PAINTING_SUCC:
        case CUTSCENE_DEATH_EXIT:
        case CUTSCENE_EXIT_SPECIAL_SUCC:
        case CUTSCENE_NONPAINTING_DEATH:
        case CUTSCENE_EXIT_BOWSER_SUCC:
            return TRUE;
    }
    return FALSE;
}

// Probe the size of the obstruction at the hit itself. A rail can pass through
// the sightline without masking a larger wall farther along it.
static f32 camera_obstruction(const Vec3f body, const Vec3f back, f32 length, Vec3f hitNormal) {
    const s32 flags = COLLISION_FLAG_CAMERA | COLLISION_FLAG_TWO_SIDED;
    struct SurfaceContact face;
    Vec3f origin;
    struct Surface *entry = NULL;
    f32 entryDepth = 0.f, facing = 0.f;
    vec3_copy(origin, body);
    for (f32 start = 0.f; start < length; ) {
        // Grazing a rail cap or skimming a wall does not cover the view.
        f32 hit = collision_raycast(origin, back, length - start, 0.25f, flags, &face);
        if (hit < 0.f) break;
        f32 depth = start + hit;
        Vec3f normal, side, rise, across, center;
        surface_normal_to_vec3f(normal, face.surface);
        f32 dot = vec3_dot(normal, back);
        if (dot < 0.f) {
            entry = face.surface;
            entryDepth = depth;
            facing = -dot;
        } else if (entry) {
            // A low ledge can be the entrance to the solid planet behind it.
            if ((depth - entryDepth) * facing > 4.f * MARIO_BODY_RADIUS) {
                if (hitNormal) surface_normal_to_vec3f(hitNormal, entry);
                return entryDepth;
            }
            entry = NULL;
        }
        vec3_cross(side, normal, gMarioObject->gravityDir);
        if (vec3_sumsq(side) < 0.18f) vec3_cross(side, back, normal);
        if (vec3_sumsq(side) < NEAR_ZERO) camera_screen_up(side, normal, gCamera->viewUp);
        else vec3_normalize(side);
        vec3_cross(rise, normal, side);
        if (-depth * vec3_dot(back, gMarioObject->gravityDir) > 3.f * MARIO_BODY_RADIUS) vec3_scale(rise, -1.f);
        vec3_scale_dest(across, normal, -1.f);
        for (s32 i = 0; i < 3; i++) {
            center[i] = body[i] + depth * back[i] + 3.f * MARIO_BODY_RADIUS * rise[i] + 80.f * normal[i];
        }
        s32 sign;
        for (sign = -1; sign <= 1; sign += 2) {
            for (s32 i = 0; i < 3; i++) origin[i] = center[i] + sign * 80.f * side[i];
            if (collision_raycast(origin, across, 160.f, 0.45f, flags, NULL) < 0.f) break;
        }
        if (sign > 1) {
            if (hitNormal) vec3_copy(hitNormal, normal);
            return depth;
        }
        start = depth + 4.f;
        for (s32 i = 0; i < 3; i++) origin[i] = body[i] + start * back[i];
    }
    return length;
}

static void avoid_camera_obstruction(Vec3f eye, Vec3f focus) {
    Vec3f body, ahead, back, normal;
    s16 pitch, yaw;
    f32 length;
    camera_mario_focus(body, gMarioObject->hitboxOffset);
    camera_orbit_angles(gCamera, body, eye, &length, &pitch, &yaw);
    f32 reach = length + 40.f;
    camera_orbit(gCamera, back, gVec3fZero, 1.f, pitch, yaw);
    const f32 *origin = body;
    f32 clear = camera_obstruction(body, back, reach, normal);
    if (clear == reach) {
        vec3_diff(ahead, sMarioCamState->pos, sLastMarioPos);
        // A step off a raised border must not put the predicted eye ray underground.
        f32 vertical = vec3_dot(ahead, gMarioObject->gravityDir);
        for (s32 i = 0; i < 3; i++) ahead[i] -= vertical * gMarioObject->gravityDir[i];
        if (vec3_sumsq(ahead) > 1.f) {
            vec3_scale(ahead, 6.f);
            vec3_set_max_dist(ahead, 160.f);
            vec3_add(ahead, body);
            origin = ahead;
            clear = camera_obstruction(ahead, back, reach, normal);
            // Anticipate walls. Ground clearance is measured from Mario's actual position.
            if (clear < reach && absf(vec3_dot(normal, gMarioObject->gravityDir)) > 0.7f) clear = reach;
        }
    }
    s16 turn = 0, lift = 0;
    f32 best = clear;
    if (clear < reach) {
        if (vec3_dot(normal, back) > 0.f) vec3_scale(normal, -1.f);
        s32 ground = absf(vec3_dot(normal, gMarioObject->gravityDir)) > 0.7f;
        linear_mtxf_transpose_mul_vec3f(gCamera->frame, normal, normal);
        f32 side = normal[0] * coss(yaw) - normal[2] * sins(yaw);
        if (sCameraOffset.yaw) side = sCameraOffset.yaw;
        s32 sign = side < 0.f ? -1 : 1;
        // Start with a small sideways nudge at the authored elevation.
        for (s32 degrees = 8; degrees <= 64 && best < reach; degrees *= 2) {
            s16 angle = sign * DEGREES(degrees);
            for (s32 i = 0; i < 2; i++, angle = -angle) {
                camera_orbit(gCamera, back, gVec3fZero, 1.f, pitch, yaw + angle);
                f32 room = camera_obstruction(origin, back, reach, NULL);
                if (room > best) {
                    best = room;
                    turn = angle;
                    if (room == reach) break;
                }
            }
        }
        if (best < reach && ground && absf(normal[1]) > 0.4f) {
            // The orbit can pass through the planet itself at a gravity transition.
            f32 slope = -(normal[0] * sins(yaw) + normal[2] * coss(yaw)) / normal[1];
            s16 tangent = atan2s(1.f, slope);
            camera_orbit(gCamera, back, gVec3fZero, 1.f, tangent, yaw);
            f32 room = camera_obstruction(origin, back, reach, NULL);
            if (room > best) {
                best = room;
                turn = 0;
                lift = tangent - pitch;
            }
        }
    }
    // Smooth the correction independently of the ordinary camera orbit.
    sCameraOffset.yaw = approach_angle(sCameraOffset.yaw, turn, DEGREES(1.5f));
    sCameraOffset.pitch = approach_angle(sCameraOffset.pitch, lift, DEGREES(2));
    sCameraOffset.pull = approach_f32_symmetric(sCameraOffset.pull, reach - best, 28.f);
    if (!(sCameraOffset.yaw || sCameraOffset.pitch || sCameraOffset.pull)) return;
    f32 distance = MAX(1.f, length - sCameraOffset.pull);
    s16 elevation = CLAMP(pitch + sCameraOffset.pitch, -DEGREES(89), DEGREES(89));
    camera_orbit(gCamera, eye, body, distance, elevation, yaw + sCameraOffset.yaw);
    f32 framing = length > 1.f ? distance / length : 1.f;
    for (s32 i = 0; i < 3; i++) focus[i] = lerpf(body[i], focus[i], framing);
}

// Limit the angular speed as the Wander Planet orbit follows a changing gravity frame.
static void approach_planet_eye(Vec3f pos, const Vec3f focus, const Vec3f oldBack, f32 oldDist) {
    Vec3f back;
    f32 distance = camera_back(back, pos, focus);
    f32 dot = vec3_dot(oldBack, back);
    if (dot < coss(DEGREES(5))) {
        Vec3f tangent;
        for (s32 i = 0; i < 3; i++) tangent[i] = back[i] - oldBack[i] * dot;
        if (vec3_sumsq(tangent) < NEAR_ZERO) camera_screen_up(tangent, oldBack, gCamera->viewUp);
        else vec3_normalize(tangent);
        for (s32 i = 0; i < 3; i++) back[i] = oldBack[i] * coss(DEGREES(5)) + tangent[i] * sins(DEGREES(5));
    }
    distance = MIN(distance, oldDist + 60.f);
    for (s32 i = 0; i < 3; i++) pos[i] = focus[i] + distance * back[i];
}

static s16 update_mode_transition(const struct Camera *c, Vec3f pos, Vec3f focus) {
    s16 yaw = c->nextYaw;
    s16 frames = sModeTransition.framesLeft;
    if (sStatusFlags & CAM_FLAG_START_TRANSITION) {
        Vec3f startPos, startFocus;
        // Carry the previous mode's view through Mario's movement on the first frame.
        for (s32 i = 0; i < 3; i++) {
            startPos[i] = sModeTransition.lastPos[i] + sMarioCamState->pos[i] - sLastMarioPos[i];
            startFocus[i] = sModeTransition.lastFocus[i] + sMarioCamState->pos[i] - sLastMarioPos[i];
        }
        camera_orbit_angles(c, c->focus, startPos, &sModeTransition.posDist,
                            &sModeTransition.posPitch, &sModeTransition.posYaw);
        camera_orbit_angles(c, c->focus, startFocus, &sModeTransition.focDist,
                            &sModeTransition.focPitch, &sModeTransition.focYaw);
        sStatusFlags &= ~CAM_FLAG_START_TRANSITION;
    }

    if (frames > 0) {
        f32 distance;
        s16 pitch, bearing;
        camera_orbit_angles(c, c->focus, c->pos, &distance, &pitch, &bearing);
        f32 distStep = absf(distance - sModeTransition.posDist) / frames;
        s16 pitchStep = ABS(pitch - sModeTransition.posPitch) / frames;
        s16 yawStep = ABS((s16)(bearing - sModeTransition.posYaw)) / frames;
        camera_approach_f32_symmetric_bool(&sModeTransition.posDist, distance, distStep);
        camera_approach_s16_symmetric_bool(&sModeTransition.posPitch, pitch, pitchStep);
        camera_approach_s16_symmetric_bool(&sModeTransition.posYaw, bearing, yawStep);
        camera_orbit(c, pos, c->focus, sModeTransition.posDist, sModeTransition.posPitch, sModeTransition.posYaw);

        camera_orbit_angles(c, c->pos, c->focus, &distance, &pitch, &bearing);
        camera_approach_s16_symmetric_bool(&sModeTransition.focPitch, pitch, sModeTransition.focPitch / frames);
        camera_approach_s16_symmetric_bool(&sModeTransition.focYaw, bearing, sModeTransition.focYaw / frames);
        camera_approach_f32_symmetric_bool(&sModeTransition.focDist, 0.f, sModeTransition.focDist / frames);
        camera_orbit(c, focus, c->focus, sModeTransition.focDist, sModeTransition.focPitch, sModeTransition.focYaw);
        camera_orbit_angles(c, focus, pos, &distance, &pitch, &yaw);
        sModeTransition.framesLeft--;
    } else {
        vec3_copy(pos, c->pos);
        vec3_copy(focus, c->focus);
    }
    vec3_copy(sModeTransition.lastPos, pos);
    vec3_copy(sModeTransition.lastFocus, focus);
    return yaw;
}

// Apply vanilla's final pitch clamp in Mario's gravity frame. Carry any bank from the outgoing shot through the zoom.
static void finish_c_up_view(struct Camera *c) {
    const Quat *frame = camera_player_frame();
    Vec3f look;
    f32 distance;
    s16 pitch, yaw;
    vec3_diff(look, gLakituState.focus, gLakituState.pos);
    quat_unrotate_vec3f(look, frame, look);
    vec3f_get_dist_and_angle(gVec3fZero, look, &distance, &pitch, &yaw);
    pitch = CLAMP(pitch, -0x3E00, 0x3E00);
    vec3f_set_dist_and_angle(gVec3fZero, look, distance, pitch, yaw);
    quat_rotate_vec3f(look, frame, look);
    vec3_sum(gLakituState.focus, gLakituState.pos, look);

    Vec3f up = { -sins(yaw) * sins(pitch), coss(pitch), -coss(yaw) * sins(pitch) };
    if (sCUpEntry.left && sCUpEntry.roll) {
        s16 roll = sCUpEntry.roll * sCUpEntry.left / sCUpEntry.duration;
        vec3_scale(up, coss(roll));
        up[0] -= coss(yaw) * sins(roll);
        up[2] += sins(yaw) * sins(roll);
    }
    quat_rotate_vec3f(c->viewUp, frame, up);
}

/**
 * Updates Lakitu's position/focus and applies camera shakes.
 */
void update_lakitu(struct Camera *c) {
    Vec3f newPos;
    Vec3f newFoc;
    s16 newYaw;
    Vec3f oldBack;
    s32 cUp = !c->cutscene && c->mode == CAMERA_MODE_C_UP;
    s32 blending = !cUp && sZoneBlend.left;
    s32 carryHorizon = !cUp && zone_carries_horizon(c->zone) && !blending
                    && !(gCameraMovementFlags & CAM_MOVE_PAUSE_SCREEN);
    f32 oldDist = carryHorizon ? camera_back(oldBack, gLakituState.pos, gLakituState.focus) : 0.f;

    if (!(gCameraMovementFlags & CAM_MOVE_PAUSE_SCREEN)) {
        newYaw = update_mode_transition(c, newPos, newFoc);
        set_or_approach_s16_symmetric(&c->yaw, newYaw, sYawSpeed);

        gLakituState.yaw = c->yaw;
        gLakituState.nextYaw = c->nextYaw;
        vec3f_copy(gLakituState.goalPos, c->pos);
        vec3f_copy(gLakituState.goalFocus, c->focus);

        if (blending) {
            blend_zone_view(c, newPos, newFoc);
        } else if (!cUp && !carryHorizon) {
            camera_zone_up(c, c->viewUp);
        }

        // Simulate Lakitu flying to the new position and turning towards the new focus
        const f32 *up = cUp ? c->viewUp : c->frame[1];
        approach_camera_point(up, gLakituState.curPos, newPos, gLakituState.posHSpeed, gLakituState.posVSpeed);
        if (c->zone->type == CAM_TYPE_XZ_PARA && !c->cutscene && !cUp && c->mode != CAMERA_MODE_INSIDE_CANNON) {
            // Move both ends at the same rate so walking across the view never pans it.
            approach_camera_point(up, gLakituState.curFocus, newFoc, gLakituState.posHSpeed, gLakituState.posVSpeed);
        } else {
            approach_camera_point(up, gLakituState.curFocus, newFoc, gLakituState.focHSpeed, gLakituState.focVSpeed);
        }
        // Adjust Lakitu's speed back to normal
        set_or_approach_f32_asymptotic(&gLakituState.focHSpeed, 0.8f, 0.05f);
        set_or_approach_f32_asymptotic(&gLakituState.focVSpeed, 0.3f, 0.05f);
        set_or_approach_f32_asymptotic(&gLakituState.posHSpeed, 0.3f, 0.05f);
        set_or_approach_f32_asymptotic(&gLakituState.posVSpeed, 0.3f, 0.05f);

        // Turn on smooth movement when it hasn't been blocked for 2 frames
        if (sStatusFlags & CAM_FLAG_BLOCK_SMOOTH_MOVEMENT) {
            sStatusFlags &= ~CAM_FLAG_BLOCK_SMOOTH_MOVEMENT;
        } else {
            sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
        }

        s32 collide = camera_uses_collision(c);
        if (collide && carryHorizon && !c->cutscene && c->zone->type == CAM_TYPE_WONDER_PLANET && c->mode == c->defMode) {
            approach_planet_eye(gLakituState.curPos, gLakituState.curFocus, oldBack, oldDist);
        }
        vec3f_copy(gLakituState.pos, gLakituState.curPos);
        vec3f_copy(gLakituState.focus, gLakituState.curFocus);
        if (!collide || (sStatusFlags & CAM_FLAG_FRAME_AFTER_CAM_INIT)) {
            sCameraOffset = (struct CameraOffset) { 0 };
        }
        if (collide) avoid_camera_obstruction(gLakituState.pos, gLakituState.focus);

        if (c->cutscene) {
            vec3f_add(gLakituState.focus, sPlayer2FocusOffset);
            vec3_zero(sPlayer2FocusOffset);
        }

        gLakituState.roll = 0;
        shake_camera_pitch(gLakituState.pos, gLakituState.focus);
        shake_camera_yaw(gLakituState.pos, gLakituState.focus);
        shake_camera_roll(&gLakituState.roll);
        shake_camera_handheld(gLakituState.pos, gLakituState.focus);
        if (sMarioCamState->action == ACT_DIVE && gLakituState.lastFrameAction != ACT_DIVE) {
            set_camera_shake_from_hit(SHAKE_HIT_FROM_BELOW);
        }
        gLakituState.roll += sHandheldShakeRoll + gLakituState.keyDanceRoll;

        vec3f_copy(sLastMarioPos, sMarioCamState->pos);
    }
    if (cUp) {
        finish_c_up_view(c);
    } else if (carryHorizon) {
        // Transport the horizon along the rendered sightline.
        Vec3f back, up;
        Quat turn;
        camera_back(back, gLakituState.pos, gLakituState.focus);
        camera_screen_up(up, oldBack, c->viewUp);
        quat_from_to(&turn, oldBack, back, up);
        quat_rotate_vec3f(c->viewUp, &turn, up);
    } else if (blending || zone_has_fixed_zoom(c->zone)) {
        Vec3f back;
        camera_back(back, gLakituState.pos, gLakituState.focus);
        if (blending && sZoneBlend.up == sWarpPanUp) {
            camera_screen_up(c->viewUp, back, sWarpPanUp);
            gLakituState.roll = 0;
        } else {
            camera_screen_up(c->viewUp, back, c->viewUp);
        }
    } else {
        clamp_pitch(gLakituState.pos, gLakituState.focus, 0x3E00, -0x3E00);
    }
    gLakituState.mode = c->mode;
}

static void handle_fixed_camera(struct Camera *c) {
    s32 fixed = c->cutscene == CUTSCENE_NONE && !zone_has_fixed_zoom(c->zone) && (gPlayer1Controller->buttonDown & R_TRIG)
             && cam_select_alt_mode(CAM_SELECTION_NONE) == CAM_SELECTION_FIXED;
    if (fixed != !!(sCameraSoundFlags & CAM_SOUND_FIXED_ACTIVE)) {
        play_sound_rbutton_changed();
        sCameraSoundFlags ^= CAM_SOUND_FIXED_ACTIVE;
    }
    if (fixed || sMarioCamState->action == ACT_GETTING_BLOWN) {
        gLakituState.posHSpeed = 0.f;
        gLakituState.posVSpeed = 0.f;
        f32 dist;
        s16 pitch;
        camera_orbit_angles(c, gLakituState.focus, gLakituState.pos, &dist, &pitch, &c->nextYaw);
        c->yaw = c->nextYaw;
    }
}

static void update_lakitu_goal(struct Camera *c) {
    vec3f_copy(c->pos, gLakituState.goalPos);
    vec3f_copy(c->focus, gLakituState.goalFocus);
    c->yaw = gLakituState.yaw;
    c->nextYaw = gLakituState.nextYaw;
    c->mode = gLakituState.mode;
    sCButtonsPressed = find_c_buttons_pressed(sCButtonsPressed, gPlayer1Controller->buttonPressed,
                                              gPlayer1Controller->buttonDown);

    if (c->cutscene != CUTSCENE_NONE) {
        sYawSpeed = 0;
        play_cutscene(c);
        if (c->cutscene != CUTSCENE_NONE) return;
        f32 distance;
        s16 pitch;
        camera_orbit_angles(c, c->focus, c->pos, &distance, &pitch, &c->nextYaw);
    }

    sYawSpeed = 0x400;
    switch (c->mode) {
        case CAMERA_MODE_C_UP:          mode_c_up_camera(c);        return;
        case CAMERA_MODE_INSIDE_CANNON: mode_cannon_camera(c);      return;
        case CAMERA_MODE_BEHIND_MARIO:
        case CAMERA_MODE_WATER_SURFACE:
            if (zone_has_fixed_zoom(c->zone)) break;
            mode_behind_mario_camera(c);
            return;
    }
    set_zone_camera_goal(c);
}

static struct {
    const struct RailCameraShot *shot;
    s32 shotsLeft, tick;
    Quat shotRotation, goal, view;
    Vec3f focusOffset, eye;
    f32 distance;
} sRailCamera;

void start_rail_camera(const struct RailCameraShot *shots, s32 count) {
    sRailCamera.shot = shots;
    sRailCamera.shotsLeft = count;
    sRailCamera.tick = -1;
}

void tick_rail_camera(const Vec3f target, const Quat *frame, s32 onRail) {
    if (!sRailCamera.shotsLeft) return;
    s32 cut = sRailCamera.tick < 0;
    const struct RailCameraShot *shot = sRailCamera.shot;
    if (++sRailCamera.tick >= shot->duration && onRail && !cut && sRailCamera.shotsLeft > 1) {
        shot = ++sRailCamera.shot;
        sRailCamera.shotsLeft--;
        sRailCamera.tick = 0;
        cut = shot->blend == 0;
    }

    Quat rotation;
    Vec3f back, offset = { 0 }, eye;
    f32 distance = shot->distance;
    if (shot->type == CAM_TYPE_EYEPOS_FIX) {
        Vec3f up;
        distance = camera_back(back, shot->point, target);
        camera_screen_up(up, back, gVec3fY);
        quat_from_up_forward(&rotation, up, back);
    } else {
        if (sRailCamera.tick == 0) {
            f32 halfPitch = .5f * (shot->type == CAM_TYPE_POINT_FIX ? -shot->pitch : shot->pitch);
            Quat pitch = { sinf(halfPitch), 0, 0, cosf(halfPitch) };
            Quat yaw = { 0, sinf(.5f * shot->yaw), 0, cosf(.5f * shot->yaw) };
            quat_mul(&sRailCamera.shotRotation, &yaw, &pitch);
        }
        if (shot->type == CAM_TYPE_POINT_FIX) {
            rotation = sRailCamera.shotRotation;
            vec3_diff(offset, shot->point, target);
        } else {
            quat_mul(&rotation, frame, &sRailCamera.shotRotation);
        }
    }

    if (!cut && sRailCamera.tick < shot->blend) {
        f32 rate = sqr((f32)sRailCamera.tick / shot->blend);
        quat_slerp(&sRailCamera.goal, &sRailCamera.goal, &rotation, rate);
        sRailCamera.distance = lerpf(sRailCamera.distance, distance, rate);
        for (s32 i = 0; i < 3; i++) {
            sRailCamera.focusOffset[i] = lerpf(sRailCamera.focusOffset[i], offset[i], rate);
        }
    } else {
        sRailCamera.goal = rotation;
        sRailCamera.distance = distance;
        vec3_copy(sRailCamera.focusOffset, offset);
    }
    quat_rotate_vec3f(back, &sRailCamera.goal, gVec3fZ);
    for (s32 i = 0; i < 3; i++) {
        eye[i] = target[i] + sRailCamera.focusOffset[i] + back[i] * sRailCamera.distance;
    }

    if (cut) {
        sRailCamera.view = sRailCamera.goal;
        vec3_copy(sRailCamera.eye, eye);
    } else {
        // CameraViewInterpolator damps the displayed view after blending the shot.
        quat_slerp(&sRailCamera.view, &sRailCamera.view, &sRailCamera.goal, .3f);
        for (s32 i = 0; i < 3; i++) sRailCamera.eye[i] = lerpf(sRailCamera.eye[i], eye[i], .3f);
    }
}

static void update_fly_in_camera(struct Camera *c, struct MarioState *m) {
    if (gCameraMovementFlags & CAM_MOVE_INIT_CAMERA) {
        update_camera_zone(c, &sDefaultFollowZone, FALSE);
        init_camera(c);
        gCameraMovementFlags &= ~CAM_MOVE_INIT_CAMERA;
    }
    Vec3f back;
    quat_rotate_vec3f(back, &sRailCamera.view, gVec3fZ);
    quat_rotate_vec3f(c->viewUp, &sRailCamera.view, gVec3fY);
    vec3_copy(c->pos, sRailCamera.eye);
    for (s32 i = 0; i < 3; i++) c->focus[i] = c->pos[i] - back[i] * sRailCamera.distance;
    vec3_copy(gLakituState.pos, c->pos);
    vec3_copy(gLakituState.goalPos, c->pos);
    vec3_copy(gLakituState.focus, c->focus);
    vec3_copy(gLakituState.goalFocus, c->focus);
    vec3_copy(sLastMarioPos, m->pos);
}

void update_camera(struct Camera *c) {
    PROFILER_GET_SNAPSHOT_TYPE(PROFILER_DELTA_COLLISION);
    gCamera = c;
    if ((gMarioState->action == ACT_GALAXY_FLY_IN
         || (gMarioState->action == ACT_GALAXY_FLY_IN_LAND && !gMarioState->actionState))
        && gMarioState->area->flyInShots) {
        update_fly_in_camera(c, gMarioState);
        profiler_update(PROFILER_TIME_CAMERA, profiler_get_delta(PROFILER_DELTA_COLLISION) - first);
        return;
    }
    const struct ZoneCamera *zone = camera_zone_at(c, gMarioState->pos);
    Vec3f travel;
    vec3_diff(travel, sMarioCamState->pos, sLastMarioPos);
    if (!c->cutscene && vec3_sumsq(travel) > sqr(2.f * MARIO_CAMERA_ZOOMED_OUT_DISTANCE)) {
        // A teleport has no continuous path for the eye to sweep. Start at the destination view.
        gCameraMovementFlags |= CAM_MOVE_INIT_CAMERA;
        sModeTransition.framesLeft = 0;
        sStatusFlags &= ~CAM_FLAG_START_TRANSITION;
    }
    s32 recenter = FALSE;
    if (c->cutscene == CUTSCENE_NONE && c->mode != CAMERA_MODE_INSIDE_CANNON) {
        if (gPlayer1Controller->buttonPressed & R_TRIG) {
            if (zone->type == CAM_TYPE_XZ_PARA && zone->allowTurn) {
                s8DirYaw = 0;
                play_sound_rbutton_changed();
            } else if (zone_has_fixed_zoom(zone)) {
                play_sound_button_change_blocked();
            } else if (cam_select_alt_mode(CAM_SELECTION_NONE) == CAM_SELECTION_MARIO) {
                recenter = !(sSelectionFlags & CAM_MODE_MARIO_ACTIVE);
                set_cam_angle(recenter ? CAM_ANGLE_MARIO : CAM_ANGLE_LAKITU);
            }
        }
        play_sound_if_cam_switched_to_lakitu_or_mario();
    }

    update_camera_zone(c, zone, recenter);
    sStatusFlags &= ~CAM_FLAG_FRAME_AFTER_CAM_INIT;
    if (gCameraMovementFlags & CAM_MOVE_INIT_CAMERA) {
        init_camera(c);
        gCameraMovementFlags &= ~CAM_MOVE_INIT_CAMERA;
        sStatusFlags |= CAM_FLAG_FRAME_AFTER_CAM_INIT;
    }

    if (c->cutscene != CUTSCENE_NONE) {
        sFramesSinceCutsceneEnded = 0;
    } else if (gRecentCutscene != CUTSCENE_NONE && ++sFramesSinceCutsceneEnded >= 8) {
        gRecentCutscene = CUTSCENE_NONE;
        sFramesSinceCutsceneEnded = 0;
    }
    gCollisionFlags |= COLLISION_FLAG_CAMERA;
    update_lakitu_goal(c);
    gCollisionFlags &= ~COLLISION_FLAG_CAMERA;
    start_cutscene(c, get_cutscene_from_mario_status(c));
    handle_fixed_camera(c);
    update_lakitu(c);
    update_camera_hud_status(c);
    gLakituState.lastFrameAction = sMarioCamState->action;
    profiler_update(PROFILER_TIME_CAMERA, profiler_get_delta(PROFILER_DELTA_COLLISION) - first);
}

/**
 * Reset all the camera variables to their arcane defaults
 */
void reset_camera(struct Camera *c) {
    gCamera = c;
    c->mode = c->defMode;
    gCutsceneTimer = 0;
    sCutsceneShot = 0;
    gCutsceneObjSpawn = CUTSCENE_OBJ_NONE;
    gObjCutsceneDone = FALSE;
    gCutsceneFocus = NULL;
    gSecondCameraFocus = NULL;
    sCButtonsPressed = 0;
    vec3f_copy(sLastMarioPos, sMarioCamState->pos);
    sModeTransition.framesLeft = 0;
    gCameraMovementFlags = CAM_MOVE_INIT_CAMERA | CAM_MOVE_ZOOMED_OUT;
    if (sSelectionFlags & CAM_MODE_MARIO_SELECTED) {
        sSelectionFlags |= CAM_MODE_MARIO_ACTIVE | CAM_MODE_LAKITU_WAS_ZOOMED_OUT;
    }
    sStatusFlags = 0;
    sCameraSoundFlags = 0;
    sCUpCameraPitch = 0;
    sModeOffsetYaw = 0;
    sPanDistance = 0.f;
    sCannonYOffset = 0.f;
    sBehindMarioSoundTimer = 0;
    sCSideButtonYaw = 0;
    sMarioCamState->headRotation[0] = 0;
    sMarioCamState->headRotation[1] = 0;
    // sLuigiCamState->headRotation[0] = 0;
    // sLuigiCamState->headRotation[1] = 0;
    sMarioCamState->cameraEvent = CAM_EVENT_NONE;
    sMarioCamState->usedObj = NULL;
    gLakituState.shakeMagnitude[0] = 0;
    gLakituState.shakeMagnitude[1] = 0;
    gLakituState.shakeMagnitude[2] = 0;
    gLakituState.lastFrameAction = 0;
    set_fov_function(CAM_FOV_DEFAULT);
    sFOVState.fov = 45.f;
    sFOVState.fovOffset = 0.f;
    sFOVState.shakeAmplitude = 0.f;
    sFOVState.shakePhase = 0;
    sObjectCutscene = CUTSCENE_NONE;
    gRecentCutscene = CUTSCENE_NONE;
}

void init_camera(struct Camera *c) {
    s32 i;

    sCreditsPlayer2Pitch = 0;
    sCreditsPlayer2Yaw = 0;
    gLakituState.mode = c->mode;
    gLakituState.posHSpeed = 0.3f;
    gLakituState.posVSpeed = 0.3f;
    gLakituState.focHSpeed = 0.8f;
    gLakituState.focVSpeed = 0.3f;
    gLakituState.roll = 0;
    gLakituState.keyDanceRoll = 0;
    sStatusFlags &= ~CAM_FLAG_SMOOTH_MOVEMENT;
    vec3_zero(sPlayer2FocusOffset);
    sCutsceneSplineSegment = 0;
    sCutsceneSplineSegmentProgress = 0.f;
    sHandheldShakeInc = 0.f;
    sHandheldShakeTimer = 0.f;
    sHandheldShakeMag = 0;
    for (i = 0; i < 4; i++) {
        sHandheldShakeSpline[i].index = -1;
    }
    sHandheldShakePitch = 0;
    sHandheldShakeYaw = 0;
    sHandheldShakeRoll = 0;
    c->cutscene = CUTSCENE_NONE;

    s16 yaw = mario_yaw_in_camera(c) + 0x8000;
    s8DirYaw = c->zone->type == CAM_TYPE_XZ_PARA ? 0 : snap_to_45_degrees(yaw);
    if (zone_has_fixed_zoom(c->zone)) {
        c->nextYaw = yaw;
        set_fixed_zone_view(c);
        yaw = c->nextYaw;
    } else {
        s16 pitch = DEGREES(25);
        f32 distance = c->zone->farDistance ? c->zone->farDistance : MARIO_CAMERA_ZOOMED_OUT_DISTANCE;
        obj_offset_up(gMarioObject, c->focus, sMarioCamState->pos, 125.f);
        if (c->zone->type == CAM_TYPE_TOWER) {
            s8DirYaw = 0;
            sTowerBearing = yaw;
            tower_camera_angles(c, c->focus, &pitch, &yaw);
        } else if (c->zone->type == CAM_TYPE_WONDER_PLANET) {
            pitch = c->zone->pitch ? c->zone->pitch : DEGREES(45);
        }
        camera_orbit(c, c->pos, c->focus, distance, pitch, yaw);
    }
    vec3f_copy(gLakituState.curPos, c->pos);
    vec3f_copy(gLakituState.curFocus, c->focus);
    vec3f_copy(gLakituState.goalPos, c->pos);
    vec3f_copy(gLakituState.goalFocus, c->focus);
    vec3f_copy(gLakituState.pos, c->pos);
    vec3f_copy(gLakituState.focus, c->focus);
    store_lakitu_cam_info_for_c_up(c);
    gLakituState.yaw = yaw;
    gLakituState.nextYaw = gLakituState.yaw;
    c->yaw = gLakituState.yaw;
    c->nextYaw = gLakituState.yaw;
}

/**
 * Allocate the GraphNodeCamera's config.camera, and copy `c`'s focus to the Camera's area center point.
 */
void create_camera(struct GraphNodeCamera *gc, struct AllocOnlyPool *pool) {
#ifdef FORCED_CAMERA_MODE
    gc->config.mode = FORCED_CAMERA_MODE;
#endif
    s16 mode = gc->config.mode;
    struct Camera *c = alloc_only_pool_alloc(pool, sizeof(struct Camera));

    gc->config.camera = c;
    c->mode = mode;
    c->defMode = mode;
    c->cutscene = CUTSCENE_NONE;
    vec3f_copy(c->areaCenter, gc->focus);
    c->yaw = c->nextYaw = 0;
    c->zone = c->zones = NULL;
    c->zoneCount = 0;
    mtxf_identity(c->frame);
    vec3_copy(c->viewUp, gVec3fY);
    vec3f_copy(c->pos, gc->pos);
    vec3f_copy(c->focus, gc->focus);
}

/**
 * Copy Lakitu's pos and foc into `gc`
 */
void update_graph_node_camera(struct GraphNodeCamera *gc) {
    gc->up = gc->config.camera->viewUp;
    gc->rollScreen = gLakituState.roll;
    vec3f_copy(gc->pos, gLakituState.pos);
    vec3f_copy(gc->focus, gLakituState.focus);
}

Gfx *geo_camera_main(s32 callContext, struct GraphNode *g, void *context) {
    struct GraphNodeCamera *gc = (struct GraphNodeCamera *) g;
    switch (callContext) {
        case GEO_CONTEXT_CREATE:
            create_camera(gc, context);
            break;
        case GEO_CONTEXT_RENDER:
            update_graph_node_camera(gc);
            break;
    }
    return NULL;
}

void object_pos_to_vec3f(Vec3f dst, struct Object *obj) {
    dst[0] = obj->oPosX;
    dst[1] = obj->oPosY;
    dst[2] = obj->oPosZ;
}

void vec3f_to_object_pos(struct Object *obj, Vec3f src) {
    obj->oPosX = src[0];
    obj->oPosY = src[1];
    obj->oPosZ = src[2];
}

/**
 * Produces values using a cubic b-spline curve. Basically Q is the used output,
 * u is a value between 0 and 1 that represents the position along the spline,
 * and a0-a3 are parameters that define the spline.
 *
 * The spline is described at www2.cs.uregina.ca/~anima/408/Notes/Interpolation/UniformBSpline.htm
 */
static void cubic_spline_weights(f32 u, f32 weights[4]) {
    u = MIN(u, 1.f);
    f32 v = 1.f - u;
    f32 u2 = u * u;
    f32 halfCube = u2 * u * 0.5f;

    weights[0] = v * v * v / 6.f;
    weights[1] = halfCube - u2 + 2.f / 3.f;
    weights[2] = -halfCube + u2 * 0.5f + u * 0.5f + 1.f / 6.f;
    weights[3] = halfCube / 3.f;
}

void evaluate_cubic_spline(f32 u, Vec3f dest, Vec3f a, Vec3f b, Vec3f c, Vec3f d) {
    f32 weights[4];
    cubic_spline_weights(u, weights);
    for (s32 i = 0; i < 3; i++) {
        dest[i] = weights[0] * a[i] + weights[1] * b[i] + weights[2] * c[i] + weights[3] * d[i];
    }
}

static f32 spline_progress_step(f32 progress, u8 frames, u8 nextFrames) {
    f32 speed = frames != 0 ? 1.f / frames : 0.f;
    f32 nextSpeed = nextFrames != 0 ? 1.f / nextFrames : 0.f;
    return speed + (nextSpeed - speed) * progress;
}

/**
 * Computes the point that is `progress` percent of the way through segment `splineSegment` of `spline`,
 * and stores the result in `p`. `progress` and `splineSegment` are updated if `progress` becomes >= 1.0.
 *
 * When neither of the next two points' speeds == 0, the number of frames is between 1 and 255. Otherwise
 * it's infinite.
 *
 * To calculate the number of frames it will take to progress through a spline segment:
 * If the next two speeds are the same and nonzero, it's 1.0 / firstSpeed.
 *
 * s1 and s2 are short hand for first/secondSpeed. The progress at any frame n is defined by a recurrency relation:
 *      p(n+1) = (s2 - s1 + 1) * p(n) + s1
 * Which can be written as
 *      p(n) = (s2 * ((s2 - s1 + 1)^(n) - 1)) / (s2 - s1)
 *
 * Solving for the number of frames:
 *      n = log(((s2 - s1) / s1) + 1) / log(s2 - s1 + 1)
 *
 * @return 1 if the point has reached the end of the spline, when `progress` reaches 1.0 or greater, and
 * the 4th CutsceneSplinePoint in the current segment away from spline[splineSegment] has an index of -1.
 */
s32 move_point_along_spline(Vec3f p, struct CutsceneSplinePoint spline[], s16 *splineSegment, f32 *progress) {
    s32 finished = FALSE;
    Vec3f controlPoints[4];
    s32 i = 0;
    f32 u = *progress;
    s32 segment = *splineSegment;

    if (segment < 0) {
        *splineSegment = segment = 0;
        *progress = u = 0.f;
    }
    if (spline[segment].index == -1 || spline[segment + 1].index == -1 || spline[segment + 2].index == -1) {
        return 1;
    }

    for (i = 0; i < 4; i++) {
        controlPoints[i][0] = spline[segment + i].point[0];
        controlPoints[i][1] = spline[segment + i].point[1];
        controlPoints[i][2] = spline[segment + i].point[2];
    }
    evaluate_cubic_spline(u, p, controlPoints[0], controlPoints[1], controlPoints[2], controlPoints[3]);

    *progress += spline_progress_step(u, spline[segment + 1].speed, spline[segment + 2].speed);
    if (*progress >= 1.f) {
        (*splineSegment)++;
        if (spline[*splineSegment + 3].index == -1) {
            *splineSegment = 0;
            finished = 1;
        }
        (*progress)--;
    }
    return finished;
}

/**
 * If `selection` is 0, just get the current selection
 * If `selection` is 1, select 'Mario' as the alt mode.
 * If `selection` is 2, select 'fixed' as the alt mode.
 *
 * @return the current selection
 */
s32 cam_select_alt_mode(s32 selection) {
    if (selection == CAM_SELECTION_MARIO) {
        sSelectionFlags |= CAM_MODE_MARIO_SELECTED;
    } else if (selection == CAM_SELECTION_FIXED) {
        set_cam_angle(CAM_ANGLE_LAKITU);
        sSelectionFlags &= ~CAM_MODE_MARIO_SELECTED;
    }
    return (sSelectionFlags & CAM_MODE_MARIO_SELECTED) ? CAM_SELECTION_MARIO : CAM_SELECTION_FIXED;
}

/**
 * Sets the camera angle to either Lakitu or Mario mode. Returns the current mode.
 *
 * If `mode` is 0, just returns the current mode.
 * If `mode` is 1, start Mario mode
 * If `mode` is 2, start Lakitu mode
 */
s32 set_cam_angle(s32 mode) {
    s32 curMode = CAM_ANGLE_LAKITU;

    // Switch to Mario mode
    if (mode == CAM_ANGLE_MARIO && !(sSelectionFlags & CAM_MODE_MARIO_ACTIVE)) {
        sSelectionFlags |= CAM_MODE_MARIO_ACTIVE;
        if (gCameraMovementFlags & CAM_MOVE_ZOOMED_OUT) {
            sSelectionFlags |= CAM_MODE_LAKITU_WAS_ZOOMED_OUT;
            gCameraMovementFlags &= ~CAM_MOVE_ZOOMED_OUT;
        }
        sCameraSoundFlags |= CAM_SOUND_MARIO_ACTIVE;
    }

    // Switch back to normal mode
    if (mode == CAM_ANGLE_LAKITU && (sSelectionFlags & CAM_MODE_MARIO_ACTIVE)) {
        sSelectionFlags &= ~CAM_MODE_MARIO_ACTIVE;
        if (sSelectionFlags & CAM_MODE_LAKITU_WAS_ZOOMED_OUT) {
            sSelectionFlags &= ~CAM_MODE_LAKITU_WAS_ZOOMED_OUT;
            gCameraMovementFlags |= CAM_MOVE_ZOOMED_OUT;
        } else {
            gCameraMovementFlags &= ~CAM_MOVE_ZOOMED_OUT;
        }
        sCameraSoundFlags |= CAM_SOUND_NORMAL_ACTIVE;
    }
    if (sSelectionFlags & CAM_MODE_MARIO_ACTIVE) {
        curMode = CAM_ANGLE_MARIO;
    }
    return curMode;
}

/**
 * Enables the handheld shake effect for this frame.
 *
 * @see shake_camera_handheld()
 */
void set_handheld_shake(u8 mode) {
    switch (mode) {
        // They're not in numerical order because that would be too simple...
        case HAND_CAM_SHAKE_CUTSCENE: // Lowest increment
            sHandheldShakeMag = 0x600;
            sHandheldShakeInc = 0.04f;
            break;
        case HAND_CAM_SHAKE_LOW: // Lowest magnitude
            sHandheldShakeMag = 0x300;
            sHandheldShakeInc = 0.06f;
            break;
        case HAND_CAM_SHAKE_HIGH: // Highest mag and inc
            sHandheldShakeMag = 0x1000;
            sHandheldShakeInc = 0.1f;
            break;
        case HAND_CAM_SHAKE_UNUSED: // Never used
            sHandheldShakeMag = 0x600;
            sHandheldShakeInc = 0.07f;
            break;
        case HAND_CAM_SHAKE_HANG_OWL: // exactly the same as UNUSED...
            sHandheldShakeMag = 0x600;
            sHandheldShakeInc = 0.07f;
            break;
        default:
            sHandheldShakeMag = 0x0;
            sHandheldShakeInc = 0.f;
    }
}

/**
 * When sHandheldShakeMag is nonzero, this function adds small random offsets to `focus` every time
 * sHandheldShakeTimer increases above 1.0, simulating the camera shake caused by unsteady hands.
 *
 * This function must be called every frame in order to actually apply the effect, since the effect's
 * mag and inc are set to 0 every frame at the end of this function.
 */
void shake_camera_handheld(Vec3f pos, Vec3f focus) {
    s32 i;
    Vec3f shakeOffset;
    Vec3f shakeSpline[4];
    f32 dist;
    s16 pitch, yaw;

    if (sHandheldShakeMag == 0) {
        vec3_zero(shakeOffset);
    } else {
        for (i = 0; i < 4; i++) {
            shakeSpline[i][0] = sHandheldShakeSpline[i].point[0];
            shakeSpline[i][1] = sHandheldShakeSpline[i].point[1];
            shakeSpline[i][2] = sHandheldShakeSpline[i].point[2];
        }
        evaluate_cubic_spline(sHandheldShakeTimer, shakeOffset, shakeSpline[0],
                              shakeSpline[1], shakeSpline[2], shakeSpline[3]);
        if (1.f <= (sHandheldShakeTimer += sHandheldShakeInc)) {
            // The first 3 control points are always (0,0,0), so the random spline is always just a
            // straight line
            for (i = 0; i < 3; i++) {
                vec3s_copy(sHandheldShakeSpline[i].point, sHandheldShakeSpline[i + 1].point);
            }
            random_vec3s(sHandheldShakeSpline[3].point, sHandheldShakeMag, sHandheldShakeMag, sHandheldShakeMag / 2);
            sHandheldShakeTimer -= 1.f;

            // Code dead, this is set to be 0 before it is used.
            sHandheldShakeInc = random_float() * 0.5f;
            if (sHandheldShakeInc < 0.02f) {
                sHandheldShakeInc = 0.02f;
            }
        }
    }

    approach_s16_asymptotic_bool(&sHandheldShakePitch, shakeOffset[0], 0x08);
    approach_s16_asymptotic_bool(&sHandheldShakeYaw, shakeOffset[1], 0x08);
    approach_s16_asymptotic_bool(&sHandheldShakeRoll, shakeOffset[2], 0x08);

    if (sHandheldShakePitch | sHandheldShakeYaw) {
        camera_orbit_angles(gCamera, pos, focus, &dist, &pitch, &yaw);
        pitch += sHandheldShakePitch;
        yaw += sHandheldShakeYaw;
        camera_orbit(gCamera, focus, pos, dist, pitch, yaw);
    }

    // Unless called every frame, the effect will stop after the first time.
    sHandheldShakeMag = 0;
    sHandheldShakeInc = 0.0f;
}

// The newest press wins on each axis. Simultaneous presses favor right and down.
s32 find_c_buttons_pressed(u16 currentState, u16 buttonsPressed, u16 buttonsDown) {
    if (buttonsPressed & (L_CBUTTONS | R_CBUTTONS)) {
        currentState &= ~(L_CBUTTONS | R_CBUTTONS);
        currentState |= (buttonsPressed & R_CBUTTONS) ? R_CBUTTONS : L_CBUTTONS;
    }
    if (buttonsPressed & (U_CBUTTONS | D_CBUTTONS)) {
        currentState &= ~(U_CBUTTONS | D_CBUTTONS);
        currentState |= (buttonsPressed & D_CBUTTONS) ? D_CBUTTONS : U_CBUTTONS;
    }
    return currentState & (buttonsDown | ~CBUTTON_MASK);
}

/**
 * Determine which icon to show on the HUD
 */
s32 update_camera_hud_status(struct Camera *c) {
    s16 status = CAM_STATUS_NONE;

    if (c->cutscene != CUTSCENE_NONE || (sCameraSoundFlags & CAM_SOUND_FIXED_ACTIVE)
        || c->zone->type == CAM_TYPE_EYEPOS_FIX || (c->zone->type == CAM_TYPE_XZ_PARA && !c->zone->allowTurn)) {
        status |= CAM_STATUS_FIXED;
    } else if (set_cam_angle(0) == CAM_ANGLE_MARIO) {
        status |= CAM_STATUS_MARIO;
    } else {
        status |= CAM_STATUS_LAKITU;
    }
    if ((gCameraMovementFlags & CAM_MOVE_ZOOMED_OUT) && !zone_has_fixed_zoom(c->zone)) {
        status |= CAM_STATUS_C_DOWN;
    }
    if (gCameraMovementFlags & CAM_MOVE_C_UP_MODE) {
        status |= CAM_STATUS_C_UP;
    }
    set_hud_camera_status(status);
    return status;
}

void clamp_pitch(Vec3f from, Vec3f to, s16 maxPitch, s16 minPitch) {
    s16 pitch;
    s16 yaw;
    f32 dist;

    camera_orbit_angles(gCamera, from, to, &dist, &pitch, &yaw);
    if (pitch < minPitch || pitch > maxPitch) camera_orbit(gCamera, to, from, dist, CLAMP(pitch, minPitch, maxPitch), yaw);
}

s32 set_or_approach_f32_asymptotic(f32 *dst, f32 goal, f32 scale) {
    if (sStatusFlags & CAM_FLAG_SMOOTH_MOVEMENT) {
        approach_f32_asymptotic_bool(dst, goal, scale);
    } else {
        *dst = goal;
    }
    return *dst != goal;
}

/**
 * Applies the approach_f32_asymptotic_bool function to each of the X, Y, & Z components of the given
 * vector.
 */
void approach_vec3f_asymptotic(Vec3f current, Vec3f target, f32 xMul, f32 yMul, f32 zMul) {
    approach_f32_asymptotic_bool(&current[0], target[0], xMul);
    approach_f32_asymptotic_bool(&current[1], target[1], yMul);
    approach_f32_asymptotic_bool(&current[2], target[2], zMul);
}

/**
 * Applies the approach_s32_asymptotic function to each of the X, Y, & Z components of the given
 * vector.
 */
void approach_vec3s_asymptotic(Vec3s current, Vec3s target, s16 xMul, s16 yMul, s16 zMul) {
    approach_s16_asymptotic_bool(&current[0], target[0], xMul);
    approach_s16_asymptotic_bool(&current[1], target[1], yMul);
    approach_s16_asymptotic_bool(&current[2], target[2], zMul);
}

s32 camera_approach_s16_symmetric(s16 current, s16 target, s16 increment) {
    s16 dist = target - current;
    increment = ABS(increment);
    if (dist > 0) {
        dist -= increment;
        if (dist >= 0) return (s16)(target - dist);
    } else {
        dist += increment;
        if (dist <= 0) return (s16)(target - dist);
    }
    return target;
}

s32 camera_approach_s16_symmetric_bool(s16 *current, s16 target, s16 increment) {
    *current = camera_approach_s16_symmetric(*current, target, increment);
    return *current != target;
}

s32 set_or_approach_s16_symmetric(s16 *current, s16 target, s16 increment) {
    if (sStatusFlags & CAM_FLAG_SMOOTH_MOVEMENT) {
        return camera_approach_s16_symmetric_bool(current, target, increment);
    }
    *current = target;
    return FALSE;
}

f32 camera_approach_f32_symmetric(f32 current, f32 target, f32 increment) {
    f32 dist = target - current;
    if (increment < 0.f) increment = -increment;
    if (dist > 0.f) {
        dist -= increment;
        if (dist > 0.f) return target - dist;
    } else {
        dist += increment;
        if (dist < 0.f) return target - dist;
    }
    return target;
}

s32 camera_approach_f32_symmetric_bool(f32 *current, f32 target, f32 increment) {
    *current = camera_approach_f32_symmetric(*current, target, increment);
    return *current != target;
}

/**
 * Generate a vector with all three values about zero. The
 * three ranges determine how wide the range about zero.
 */
void random_vec3s(Vec3s dst, s16 xRange, s16 yRange, s16 zRange) {
    f32 randomFloat;
    f32 tempXRange;
    f32 tempYRange;
    f32 tempZRange;

    randomFloat = random_float();
    tempXRange = xRange;
    dst[0] = randomFloat * tempXRange - tempXRange / 2;

    randomFloat = random_float();
    tempYRange = yRange;
    dst[1] = randomFloat * tempYRange - tempYRange / 2;

    randomFloat = random_float();
    tempZRange = zRange;
    dst[2] = randomFloat * tempZRange - tempZRange / 2;
}

/**
 * Decrease value by multiplying it by the distance from (`posX`, `posY`, `posZ`) to
 * the camera divided by `maxDist`
 *
 * @return the reduced value
 */
s16 reduce_by_dist_from_camera(s16 value, f32 maxDist, f32 posX, f32 posY, f32 posZ) {
    Vec3f pos;
    f32 dist;
    s16 pitch, yaw;
    s16 goalPitch, goalYaw;
    s16 result = 0;
    // Direction from pos to (Lakitu's) goalPos
    f32 goalDX = gLakituState.goalPos[0] - posX;
    f32 goalDY = gLakituState.goalPos[1] - posY;
    f32 goalDZ = gLakituState.goalPos[2] - posZ;

    dist = sqrtf(goalDX * goalDX + goalDY * goalDY + goalDZ * goalDZ);
    if (maxDist > dist) {
        pos[0] = posX;
        pos[1] = posY;
        pos[2] = posZ;
        vec3f_get_dist_and_angle(gLakituState.goalPos, pos, &dist, &pitch, &yaw);
        if (dist < maxDist) {
            calculate_angles(gLakituState.goalPos, gLakituState.goalFocus, &goalPitch, &goalYaw);
            pitch -= goalPitch;
            yaw -= goalYaw;
            dist -= 2000.f;
            if (dist < 0.f) {
                dist = 0.f;
            }
            maxDist -= 2000.f;
            if (maxDist < 2000.f) {
                maxDist = 2000.f;
            }
            result = value * (1.f - dist / maxDist);
            if (pitch < -0x1800 || pitch > 0x400 ||
                yaw   < -0x1800 || yaw >   0x1800) {
                result /= 2;
            }
        }
    }
    return result;
}

/**
 * Calculates the distance between two points and sets a vector to a point
 * scaled along a line between them. Typically, somewhere in the middle.
 */
void scale_along_line(Vec3f dst, Vec3f from, Vec3f to, f32 scale) {
    dst[0] = (to[0] - from[0]) * scale + from[0];
    dst[1] = (to[1] - from[1]) * scale + from[1];
    dst[2] = (to[2] - from[2]) * scale + from[2];
}

s16 calculate_pitch(Vec3f from, Vec3f to) {
    f32 dx = to[0] - from[0];
    f32 dy = to[1] - from[1];
    f32 dz = to[2] - from[2];
    s16 pitch = atan2s(sqrtf(dx * dx + dz * dz), dy);

    return pitch;
}

s16 calculate_yaw(Vec3f from, Vec3f to) {
    f32 dx = to[0] - from[0];
    // UNUSED f32 dy = to[1] - from[1];
    f32 dz = to[2] - from[2];

    return atan2s(dz, dx);
}

/**
 * Calculates the pitch and yaw between two vectors.
 */
void calculate_angles(Vec3f from, Vec3f to, s16 *pitch, s16 *yaw) {
    f32 dx = to[0] - from[0];
    f32 dy = to[1] - from[1];
    f32 dz = to[2] - from[2];

    *pitch = atan2s(sqrtf(sqr(dx) + sqr(dz)), dy);
    *yaw = atan2s(dz, dx);
}

/**
 * Finds the distance between two vectors.
 */
f32 calc_abs_dist(Vec3f a, Vec3f b) {
    register f32 distX = b[0] - a[0];
    register f32 distY = b[1] - a[1];
    register f32 distZ = b[2] - a[2];

    return sqrtf(sqr(distX) + sqr(distY) + sqr(distZ));
}

f32 calc_abs_dist_squared(Vec3f a, Vec3f b) {
    register f32 distX = b[0] - a[0];
    register f32 distY = b[1] - a[1];
    register f32 distZ = b[2] - a[2];

    return (sqr(distX) + sqr(distY) + sqr(distZ));
}

/**
 * Rotates a vector in the horizontal plane and copies it to a new vector.
 */
void rotate_in_xz(Vec3f dst, Vec3f src, s16 yaw) {
    register f32 x = src[0];
    register f32 z = src[2];
    register f32 sy = sins(yaw);
    register f32 cy = coss(yaw);

    dst[0] = z * sy + x * cy;
    dst[1] = src[1];
    dst[2] = z * cy - x * sy;
}

/**
 * Rotates a vector in the YZ plane and copies it to a new vector.
 *
 * Note: This function also flips the Z axis, so +Z moves forward, not backward like it would in world
 * space. If possible, use vec3f_set_dist_and_angle()
 */
void rotate_in_yz(Vec3f dst, Vec3f src, s16 pitch) {
    dst[2] = -(src[2] * coss(pitch) - src[1] * sins(pitch));
    dst[1] =   src[2] * sins(pitch) + src[1] * coss(pitch);
    dst[0] =   src[0];
}

/**
 * Start shaking the camera's pitch (up and down)
 */
void set_camera_pitch_shake(s16 mag, s16 decay, s16 inc) {
    if (gLakituState.shakeMagnitude[0] < mag) {
        gLakituState.shakeMagnitude[0] = mag;
        gLakituState.shakePitchDecay = decay;
        gLakituState.shakePitchVel = inc;
    }
}

/**
 * Start shaking the camera's yaw (side to side)
 */
void set_camera_yaw_shake(s16 mag, s16 decay, s16 inc) {
    if (abss(mag) > abss(gLakituState.shakeMagnitude[1])) {
        gLakituState.shakeMagnitude[1] = mag;
        gLakituState.shakeYawDecay = decay;
        gLakituState.shakeYawVel = inc;
    }
}

/**
 * Start shaking the camera's roll (rotate screen clockwise and counterclockwise)
 */
void set_camera_roll_shake(s16 mag, s16 decay, s16 inc) {
    if (gLakituState.shakeMagnitude[2] < mag) {
        gLakituState.shakeMagnitude[2] = mag;
        gLakituState.shakeRollDecay = decay;
        gLakituState.shakeRollVel = inc;
    }
}

/**
 * Start shaking the camera's pitch, but reduce `mag` by it's distance from the camera
 */
void set_pitch_shake_from_point(s16 mag, s16 decay, s16 inc, f32 maxDist, f32 posX, f32 posY, f32 posZ) {
    mag = reduce_by_dist_from_camera(mag, maxDist, posX, posY, posZ);
    if (mag != 0) {
        set_camera_pitch_shake(mag, decay, inc);
    }
}

/**
 * Start shaking the camera's yaw, but reduce `mag` by it's distance from the camera
 */
void set_yaw_shake_from_point(s16 mag, s16 decay, s16 inc, f32 maxDist, f32 posX, f32 posY, f32 posZ) {
    mag = reduce_by_dist_from_camera(mag, maxDist, posX, posY, posZ);
    if (mag != 0) {
        set_camera_yaw_shake(mag, decay, inc);
    }
}

/**
 * Update the shake offset by `increment`
 */
void increment_shake_offset(s16 *offset, s16 increment) {
    if (increment == -0x8000) {
        *offset = (*offset & 0x8000) + 0xC000;
    } else {
        *offset += increment;
    }
}

/**
 * Apply a vertical shake to the camera by adjusting its pitch
 */
void shake_camera_pitch(Vec3f pos, Vec3f focus) {
    f32 dist;
    s16 pitch, yaw;

    if (gLakituState.shakeMagnitude[0] | gLakituState.shakeMagnitude[1]) {
        camera_orbit_angles(gCamera, pos, focus, &dist, &pitch, &yaw);
        pitch += gLakituState.shakeMagnitude[0] * sins(gLakituState.shakePitchPhase);
        camera_orbit(gCamera, focus, pos, dist, pitch, yaw);
        increment_shake_offset(&gLakituState.shakePitchPhase, gLakituState.shakePitchVel);
        if (camera_approach_s16_symmetric_bool(&gLakituState.shakeMagnitude[0], 0,
                                               gLakituState.shakePitchDecay) == 0) {
            gLakituState.shakePitchPhase = 0;
        }
    }
}

/**
 * Apply a horizontal shake to the camera by adjusting its yaw
 */
void shake_camera_yaw(Vec3f pos, Vec3f focus) {
    f32 dist;
    s16 pitch, yaw;

    if (gLakituState.shakeMagnitude[1] != 0) {
        camera_orbit_angles(gCamera, pos, focus, &dist, &pitch, &yaw);
        yaw += gLakituState.shakeMagnitude[1] * sins(gLakituState.shakeYawPhase);
        camera_orbit(gCamera, focus, pos, dist, pitch, yaw);
        increment_shake_offset(&gLakituState.shakeYawPhase, gLakituState.shakeYawVel);
        if (camera_approach_s16_symmetric_bool(&gLakituState.shakeMagnitude[1], 0,
                                               gLakituState.shakeYawDecay) == 0) {
            gLakituState.shakeYawPhase = 0;
        }
    }
}

/**
 * Apply a rotational shake to the camera by adjusting its roll
 */
void shake_camera_roll(s16 *roll) {
    if (gLakituState.shakeMagnitude[2] != 0) {
        increment_shake_offset(&gLakituState.shakeRollPhase, gLakituState.shakeRollVel);
        *roll += gLakituState.shakeMagnitude[2] * sins(gLakituState.shakeRollPhase);
        if (camera_approach_s16_symmetric_bool(&gLakituState.shakeMagnitude[2], 0,
                                               gLakituState.shakeRollDecay) == 0) {
            gLakituState.shakeRollPhase = 0;
        }
    }
}

/**
 * Plays the background music that starts while peach reads the intro message.
 */
void cutscene_intro_peach_play_message_music(void) {
    play_music(SEQ_PLAYER_LEVEL, SEQUENCE_ARGS(4, SEQ_EVENT_PEACH_MESSAGE), 0);
}

/**
 * Plays the music that starts after peach fades and Lakitu appears.
 */
void cutscene_intro_peach_play_lakitu_flying_music(void) {
    play_music(SEQ_PLAYER_LEVEL, SEQUENCE_ARGS(15, SEQ_EVENT_CUTSCENE_INTRO), 0);
}

void play_sound_cbutton_up(void) {
    play_sound(SOUND_MENU_CAMERA_ZOOM_IN, gGlobalSoundSource);
}

void play_sound_cbutton_down(void) {
    play_sound(SOUND_MENU_CAMERA_ZOOM_OUT, gGlobalSoundSource);
}

void play_sound_cbutton_side(void) {
    play_sound(SOUND_MENU_CAMERA_TURN, gGlobalSoundSource);
}

void play_sound_button_change_blocked(void) {
    hud_camera_blocked();
    play_sound(SOUND_MENU_CAMERA_BUZZ, gGlobalSoundSource);
}

void play_sound_rbutton_changed(void) {
    play_sound(SOUND_MENU_CLICK_CHANGE_VIEW, gGlobalSoundSource);
}

void play_sound_if_cam_switched_to_lakitu_or_mario(void) {
    if (sCameraSoundFlags & CAM_SOUND_MARIO_ACTIVE) {
        play_sound_rbutton_changed();
    }
    if (sCameraSoundFlags & CAM_SOUND_NORMAL_ACTIVE) {
        play_sound_rbutton_changed();
    }
    sCameraSoundFlags &= ~(CAM_SOUND_MARIO_ACTIVE | CAM_SOUND_NORMAL_ACTIVE);
}

/**
 * Starts a cutscene dialog. Only has an effect when `trigger` is 1
 */
void trigger_cutscene_dialog(s32 trigger) {
    if (trigger == 1) start_object_cutscene_without_focus(CUTSCENE_READ_MESSAGE);
}

/**
 * Updates the camera based on which C buttons are pressed this frame
 */
void handle_c_button_movement(struct Camera *c) {
    u16 buttons = gPlayer1Controller->buttonPressed;
    s32 fixedZoom = zone_has_fixed_zoom(c->zone);
    if (buttons & U_CBUTTONS) {
        if (!fixedZoom && (gCameraMovementFlags & CAM_MOVE_ZOOMED_OUT)) {
            gCameraMovementFlags &= ~CAM_MOVE_ZOOMED_OUT;
            play_sound_cbutton_up();
        } else {
            set_mode_c_up(c);
        }
    }
    if (buttons & D_CBUTTONS) {
        if (fixedZoom || (gCameraMovementFlags & CAM_MOVE_ZOOMED_OUT)) {
            play_sound_button_change_blocked();
        } else {
            gCameraMovementFlags |= CAM_MOVE_ZOOMED_OUT;
            play_sound_cbutton_down();
        }
    }
    s16 turn = ((buttons & R_CBUTTONS) != 0) - ((buttons & L_CBUTTONS) != 0);
    if (turn) {
        if (vec3_dot(c->viewUp, c->frame[1]) < 0.f) turn = -turn;
        if (fixedZoom) {
            if (c->zone->type != CAM_TYPE_XZ_PARA || !c->zone->allowTurn) {
                play_sound_button_change_blocked();
                return;
            }
            s8DirYaw += turn * DEGREES(45);
        } else if (c->zone->type == CAM_TYPE_TOWER) {
            s16 next = CLAMP(s8DirYaw + turn * DEGREES(45), -0x4000, 0x4000);
            if (next == s8DirYaw) {
                play_sound_button_change_blocked();
                return;
            }
            s8DirYaw = next;
        } else if (sSelectionFlags & CAM_MODE_MARIO_ACTIVE) {
            sCSideButtonYaw = -turn * DEGREES(45);
        } else {
            s8DirYaw += turn * DEGREES(45);
        }
        play_sound_cbutton_side();
    }
}

/**
 * Start the cutscene, `cutscene`, if it is not already playing.
 */
void start_cutscene(struct Camera *c, u8 cutscene) {
    if (c->cutscene != cutscene) {
        c->cutscene = cutscene;
        bzero(sCutsceneVars, sizeof(sCutsceneVars));
    }
}

/**
 * If no cutscenes are playing, determines if a cutscene should play based on Mario's action and
 * cameraEvent
 *
 * @return the cutscene that should start, 0 if none
 */
u8 get_cutscene_from_mario_status(struct Camera *c) {
    u8 cutscene = c->cutscene;

    if (cutscene == CUTSCENE_NONE) {
        // A cutscene started by an object, if any, will start if nothing else happened
        cutscene = sObjectCutscene;
        sObjectCutscene = CUTSCENE_NONE;
        if (sMarioCamState->cameraEvent == CAM_EVENT_DOOR) {
            if (sMarioCamState->action == ACT_PULLING_DOOR) {
                cutscene = CUTSCENE_DOOR_PULL;
            } else if (sMarioCamState->action == ACT_PUSHING_DOOR) {
                cutscene = CUTSCENE_DOOR_PUSH;
            }
        }
        if (sMarioCamState->cameraEvent == CAM_EVENT_DOOR_WARP) {
            cutscene = CUTSCENE_DOOR_WARP;
        }
        if (sMarioCamState->cameraEvent == CAM_EVENT_CANNON) {
            cutscene = CUTSCENE_ENTER_CANNON;
        }
        if (SURFACE_IS_PAINTING_WARP(gMarioState->floorType)) {
            cutscene = CUTSCENE_ENTER_PAINTING;
        }
        switch (sMarioCamState->action) {
            case ACT_DEATH_EXIT:
                cutscene = CUTSCENE_DEATH_EXIT;
                break;
            case ACT_EXIT_AIRBORNE:
                cutscene = CUTSCENE_EXIT_PAINTING_SUCC;
                break;
            case ACT_SPECIAL_EXIT_AIRBORNE:
                cutscene = gStarModelLastCollected == MODEL_BOWSER_KEY ? CUTSCENE_EXIT_BOWSER_SUCC : CUTSCENE_EXIT_SPECIAL_SUCC;
                break;
            case ACT_SPECIAL_DEATH_EXIT:
                cutscene = CUTSCENE_NONPAINTING_DEATH;
                break;
            case ACT_ENTERING_STAR_DOOR:
                cutscene = CUTSCENE_SLIDING_DOORS_OPEN;
                break;
            case ACT_UNLOCKING_KEY_DOOR:
                cutscene = CUTSCENE_UNLOCK_KEY_DOOR;
                break;
            case ACT_WATER_DEATH:
                cutscene = CUTSCENE_WATER_DEATH;
                break;
            case ACT_DEATH_ON_BACK:
                cutscene = CUTSCENE_DEATH_ON_BACK;
                break;
            case ACT_DEATH_ON_STOMACH:
                cutscene = CUTSCENE_DEATH_ON_STOMACH;
                break;
            case ACT_STANDING_DEATH:
                cutscene = CUTSCENE_STANDING_DEATH;
                break;
            case ACT_SUFFOCATION:
                cutscene = CUTSCENE_SUFFOCATION_DEATH;
                break;
            case ACT_QUICKSAND_DEATH:
                cutscene = CUTSCENE_QUICKSAND_DEATH;
                break;
            case ACT_ELECTROCUTION:
                cutscene = CUTSCENE_STANDING_DEATH;
                break;
            case ACT_STAR_DANCE_EXIT:
            case ACT_STAR_DANCE_NO_EXIT:
            case ACT_STAR_DANCE_WATER:
                cutscene = CUTSCENE_DANCE_DEFAULT;
                if (!(gMarioState->actionArg & 1)) {
                    if (gStarModelLastCollected == MODEL_BOWSER_KEY) {
                        cutscene = CUTSCENE_KEY_DANCE;
                    } else if (sMarioCamState->action == ACT_STAR_DANCE_WATER) {
                        cutscene = CUTSCENE_DANCE_CLOSEUP;
                    }
                }
                break;
        }
        switch (sMarioCamState->cameraEvent) {
            case CAM_EVENT_START_INTRO:
                cutscene = CUTSCENE_INTRO_PEACH;
                break;
            case CAM_EVENT_START_GRAND_STAR:
                cutscene = CUTSCENE_GRAND_STAR;
                break;
            case CAM_EVENT_START_ENDING:
                cutscene = CUTSCENE_ENDING;
                break;
            case CAM_EVENT_START_END_WAVING:
                cutscene = CUTSCENE_END_WAVING;
                break;
            case CAM_EVENT_START_CREDITS:
                if (gCurrCreditsEntry != NULL && gCurrCreditsEntry->cameraPointCount != 0) {
                    cutscene = CUTSCENE_CREDITS;
                }
                break;
        }
    }
    return cutscene;
}

void offset_camera(Vec3f displacement) {
    vec3f_add(gLakituState.curPos, displacement);
    vec3f_add(gLakituState.curFocus, displacement);
    vec3f_add(gLakituState.goalPos, displacement);
    vec3f_add(gLakituState.goalFocus, displacement);
    vec3f_add(gLakituState.pos, displacement);
    vec3f_add(gLakituState.focus, displacement);
    vec3f_add(sModeTransition.lastPos, displacement);
    vec3f_add(sModeTransition.lastFocus, displacement);
    vec3f_add(sLastMarioPos, displacement);
}

/**
 * Rotates the offset `to` according to the pitch and yaw values in `rotation`.
 * Adds `from` to the rotated offset, and stores the result in `dst`.
 *
 * @warning Flips the Z axis, so that relative to `rotation`, -Z moves forwards and +Z moves backwards.
 */
void offset_rotated(Vec3f dst, Vec3f from, Vec3f to, Vec3s rotation) {
    Vec3f pitchRotated;

    // First rotate the direction by rotation's pitch
    //! The Z axis is flipped here.
    pitchRotated[2] = -(to[2] * coss(rotation[0]) - to[1] * sins(rotation[0]));
    pitchRotated[1] =   to[2] * sins(rotation[0]) + to[1] * coss(rotation[0]);
    pitchRotated[0] =   to[0];

    // Rotate again by rotation's yaw
    dst[0] = from[0] + pitchRotated[2] * sins(rotation[1]) + pitchRotated[0] * coss(rotation[1]);
    dst[1] = from[1] + pitchRotated[1];
    dst[2] = from[2] + pitchRotated[2] * coss(rotation[1]) - pitchRotated[0] * sins(rotation[1]);
}

/**
 * Rotates the offset defined by (`xTo`, `yTo`, `zTo`) according to the pitch and yaw values in `rotation`.
 * Adds `from` to the rotated offset, and stores the result in `dst`.
 *
 * @warning Flips the Z axis, so that relative to `rotation`, -Z moves forwards and +Z moves backwards.
 */
void offset_rotated_coords(Vec3f dst, Vec3f from, Vec3s rotation, f32 xTo, f32 yTo, f32 zTo) {
    Vec3f to;

    vec3f_set(to, xTo, yTo, zTo);
    offset_rotated(dst, from, to, rotation);
}

void determine_pushing_or_pulling_door(s16 *rotation) {
    if (sMarioCamState->action == ACT_PULLING_DOOR) {
        *rotation = 0;
    } else {
        *rotation = DEGREES(-180);
    }
}

struct CutsceneSplinePoint sIntroStartToPipePosition[] = {
    { 0, 0, { 2122, 8762, 9114 } },  { 0, 0, { 2122, 8762, 9114 } },  { 1, 0, { 2122, 7916, 9114 } },
    { 1, 0, { 2122, 7916, 9114 } },  { 2, 0, { 957, 5166, 8613 } },   { 3, 0, { 589, 4338, 7727 } },
    { 4, 0, { 690, 3366, 6267 } },   { 5, 0, { -1600, 2151, 4955 } }, { 6, 0, { -1557, 232, 1283 } },
    { 7, 0, { -6962, -295, 2729 } }, { 8, 0, { -6979, 131, 3246 } },  { 9, 0, { -6360, -283, 4044 } },
    { 0, 0, { -5695, -334, 5264 } }, { 1, 0, { -5568, -319, 7933 } }, { 2, 0, { -3848, -200, 6278 } },
    { 3, 0, { -965, -263, 6092 } },  { 4, 0, { 1607, 2465, 6329 } },  { 5, 0, { 2824, 180, 3548 } },
    { 6, 0, { 1236, 136, 945 } },    { 0, 0, { 448, 136, 564 } },     { 0, 0, { 448, 136, 564 } },
    { 0, 0, { 448, 136, 564 } },     { -1, 0, { 448, 136, 564 } }
};

struct CutsceneSplinePoint sIntroStartToPipeFocus[] = {
    { 0, 50, { 1753, 29800, 8999 } }, { 0, 50, { 1753, 29800, 8999 } },
    { 1, 50, { 1753, 8580, 8999 } },  { 1, 100, { 1753, 8580, 8999 } },
    { 2, 50, { 520, 5400, 8674 } },   { 3, 50, { 122, 4437, 7875 } },
    { 4, 50, { 316, 3333, 6538 } },   { 5, 36, { -1526, 2189, 5448 } },
    { 6, 50, { -1517, 452, 1731 } },  { 7, 50, { -6659, -181, 3109 } },
    { 8, 17, { -6649, 183, 3618 } },  { 9, 20, { -6009, -214, 4395 } },
    { 0, 50, { -5258, -175, 5449 } }, { 1, 36, { -5158, -266, 7651 } },
    { 2, 26, { -3351, -192, 6222 } }, { 3, 25, { -483, -137, 6060 } },
    { 4, 100, { 1833, 2211, 5962 } }, { 5, 26, { 3022, 207, 3090 } },
    { 6, 20, { 1250, 197, 449 } },    { 7, 50, { 248, 191, 227 } },
    { 7, 0, { 48, 191, 227 } },       { 7, 0, { 48, 191, 227 } },
    { -1, 0, { 48, 191, 227 } }
};

/**
 * Describes the spline the camera follows, starting when the camera jumps to Lakitu and ending after
 * Mario jumps out of the pipe when the first dialog opens.  This table specifically updates the
 * camera's position.
 */
struct CutsceneSplinePoint sIntroPipeToDialogPosition[] = {
    { 0, 0, { -785, 625, 4527 } },  { 1, 0, { -785, 625, 4527 } },  { 2, 0, { -1286, 644, 4376 } },
    { 3, 0, { -1286, 623, 4387 } }, { 4, 0, { -1286, 388, 3963 } }, { 5, 0, { -1286, 358, 4093 } },
    { 6, 0, { -1386, 354, 4159 } }, { 7, 0, { -1477, 306, 4223 } }, { 8, 0, { -1540, 299, 4378 } },
    { 9, 0, { -1473, 316, 4574 } }, { 0, 0, { -1328, 485, 5017 } }, { 0, 0, { -1328, 485, 5017 } },
    { 0, 0, { -1328, 485, 5017 } }, { -1, 0, { -1328, 485, 5017 } }
};

/**
 * Describes the spline that the camera's focus follows, during the same part of the intro as the above.
 */
#ifdef VERSION_EU
struct CutsceneSplinePoint sIntroPipeToDialogFocus[] = {
    { 0, 25, { -1248, 450, 4596 } }, { 1, 71, { -1258, 485, 4606 } }, { 2, 71, { -1379, 344, 4769 } },
    { 3, 22, { -1335, 366, 4815 } }, { 4, 23, { -1315, 370, 4450 } }, { 5, 40, { -1322, 333, 4591 } },
    { 6, 25, { -1185, 329, 4616 } }, { 7, 21, { -1059, 380, 4487 } }, { 8, 14, { -1086, 421, 4206 } },
    { 9, 21, { -1321, 346, 4098 } }, { 0, 0, { -1328, 385, 4354 } },  { 0, 0, { -1328, 385, 4354 } },
    { 0, 0, { -1328, 385, 4354 } },  { -1, 0, { -1328, 385, 4354 } }
};
#else
struct CutsceneSplinePoint sIntroPipeToDialogFocus[] = {
    { 0, 20, { -1248, 450, 4596 } }, { 1, 59, { -1258, 485, 4606 } }, { 2, 59, { -1379, 344, 4769 } },
    { 3, 20, { -1335, 366, 4815 } }, { 4, 23, { -1315, 370, 4450 } }, { 5, 40, { -1322, 333, 4591 } },
    { 6, 25, { -1185, 329, 4616 } }, { 7, 21, { -1059, 380, 4487 } }, { 8, 14, { -1086, 421, 4206 } },
    { 9, 21, { -1321, 346, 4098 } }, { 0, 0, { -1328, 385, 4354 } },  { 0, 0, { -1328, 385, 4354 } },
    { 0, 0, { -1328, 385, 4354 } },  { -1, 0, { -1328, 385, 4354 } }
};
#endif

struct CutsceneSplinePoint sEndingFlyToWindowPos[] = {
    { 0, 0, { -86, 876, 640 } },   { 1, 0, { -86, 876, 610 } },   { 2, 0, { -66, 945, 393 } },
    { 3, 0, { -80, 976, 272 } },   { 4, 0, { -66, 1306, -36 } },  { 5, 0, { -70, 1869, -149 } },
    { 6, 0, { -10, 2093, -146 } }, { 7, 0, { -10, 2530, -248 } }, { 8, 0, { -10, 2530, -263 } },
    { 9, 0, { -10, 2530, -273 } }
};

struct CutsceneSplinePoint sEndingFlyToWindowFocus[] = {
    { 0, 50, { -33, 889, -7 } },    { 1, 35, { -33, 889, -7 } },    { 2, 31, { -17, 1070, -193 } },
    { 3, 25, { -65, 1182, -272 } }, { 4, 20, { -64, 1559, -542 } }, { 5, 25, { -68, 2029, -677 } },
    { 6, 25, { -9, 2204, -673 } },  { 7, 25, { -8, 2529, -772 } },  { 8, 0, { -8, 2529, -772 } },
    { 9, 0, { -8, 2529, -772 } },   { -1, 0, { -8, 2529, -772 } }
};

struct CutsceneSplinePoint sEndingPeachDescentCamPos[] = {
    { 0, 50, { 1, 120, -1150 } },    { 1, 50, { 1, 120, -1150 } },    { 2, 40, { 118, 121, -1199 } },
    { 3, 40, { 147, 74, -1306 } },   { 4, 40, { 162, 95, -1416 } },   { 5, 40, { 25, 111, -1555 } },
    { 6, 40, { -188, 154, -1439 } }, { 7, 40, { -203, 181, -1242 } }, { 8, 40, { 7, 191, -1057 } },
    { 9, 40, { 262, 273, -1326 } },  { 0, 40, { -4, 272, -1627 } },   { 1, 35, { -331, 206, -1287 } },
    { 2, 30, { -65, 219, -877 } },   { 3, 25, { 6, 216, -569 } },     { 4, 25, { -8, 157, 40 } },
    { 5, 25, { -4, 106, 200 } },     { 6, 25, { -6, 72, 574 } },      { 7, 0, { -6, 72, 574 } },
    { 8, 0, { -6, 72, 574 } },       { -1, 0, { -6, 72, 574 } }
};

struct CutsceneSplinePoint sEndingMarioToPeachPos[] = {
    { 0, 0, { -130, 1111, -1815 } }, { 1, 0, { -131, 1052, -1820 } }, { 2, 0, { -271, 1008, -1651 } },
    { 3, 0, { -439, 1043, -1398 } }, { 4, 0, { -433, 1040, -1120 } }, { 5, 0, { -417, 1040, -1076 } },
    { 6, 0, { -417, 1040, -1076 } }, { 7, 0, { -417, 1040, -1076 } }, { -1, 0, { -417, 1040, -1076 } }
};

struct CutsceneSplinePoint sEndingMarioToPeachFocus[] = {
    { 0, 50, { -37, 1020, -1332 } }, { 1, 20, { -36, 1012, -1330 } }, { 2, 20, { -24, 1006, -1215 } },
    { 3, 20, { 28, 1002, -1224 } },  { 4, 24, { 45, 1013, -1262 } },  { 5, 35, { 34, 1000, -1287 } },
    { 6, 0, { 34, 1000, -1287 } },   { 7, 0, { 34, 1000, -1287 } },   { -1, 0, { 34, 1000, -1287 } }
};

struct CutsceneSplinePoint sEndingLookUpAtCastle[] = {
    { 0, 50, { 200, 1066, -1414 } }, { 0, 50, { 200, 1066, -1414 } }, { 0, 30, { 198, 1078, -1412 } },
    { 0, 33, { 15, 1231, -1474 } },  { 0, 39, { -94, 1381, -1368 } }, { 0, 0, { -92, 1374, -1379 } },
    { 0, 0, { -92, 1374, -1379 } },  { -1, 0, { -92, 1374, -1379 } }
};

struct CutsceneSplinePoint sEndingLookAtSkyFocus[] = {
#ifdef VERSION_EU
    { 0, 50, { 484, 1368, -868 } }, { 0, 72, { 479, 1372, -872 } }, { 0, 50, { 351, 1817, -918 } },
#else
    { 0, 50, { 484, 1368, -888 } }, { 0, 72, { 479, 1372, -892 } }, { 0, 50, { 351, 1817, -918 } },
#endif
    { 0, 50, { 351, 1922, -598 } }, { 0, 0, { 636, 2027, -415 } },  { 0, 0, { 636, 2027, -415 } },
    { -1, 0, { 636, 2027, -415 } }
};

/**
 * Start a cutscene focusing on an object
 * This will play if nothing else happened in the same frame, like exiting or warping.
 */
void start_object_cutscene(u8 cutscene, struct Object *obj) {
    sObjectCutscene = cutscene;
    gRecentCutscene = CUTSCENE_NONE;
    gCutsceneFocus = obj;
    gObjCutsceneDone = FALSE;
}

/**
 * Start a low-priority cutscene without focusing on an object
 * This will play if nothing else happened in the same frame, like exiting or warping.
 */
void start_object_cutscene_without_focus(u8 cutscene) {
    sObjectCutscene = cutscene;
    sCutsceneDialogResponse = DIALOG_RESPONSE_NONE;
}

UNUSED s32 unused_dialog_cutscene_response(u8 cutscene) {
    // if not in a cutscene, start this one
    if ((gCamera->cutscene == 0) && (sObjectCutscene == 0)) {
        sObjectCutscene = cutscene;
    }

    // if playing this cutscene and Mario responded, return the response
    if ((gCamera->cutscene == cutscene) && (sCutsceneDialogResponse)) {
        return sCutsceneDialogResponse;
    } else {
        return 0;
    }
}

s16 cutscene_object_with_dialog(u8 cutscene, struct Object *obj, s16 dialogID) {
    s16 response = DIALOG_RESPONSE_NONE;

    if ((gCamera->cutscene == CUTSCENE_NONE) && (sObjectCutscene == CUTSCENE_NONE)) {
        if (gRecentCutscene != cutscene) {
            start_object_cutscene(cutscene, obj);
            if (dialogID != DIALOG_NONE) {
                sCutsceneDialogID = dialogID;
            } else {
                sCutsceneDialogID = DIALOG_001;
            }
        } else {
            response = sCutsceneDialogResponse;
        }

        gRecentCutscene = CUTSCENE_NONE;
    }
    return response;
}

s16 cutscene_object_without_dialog(u8 cutscene, struct Object *obj) {
    return cutscene_object_with_dialog(cutscene, obj, DIALOG_NONE);
}

/**
 * @return 0 if not started, 1 if started, and -1 if finished
 */
s16 cutscene_object(u8 cutscene, struct Object *obj) {
    s16 status = 0;

    if ((gCamera->cutscene == 0) && (sObjectCutscene == 0)) {
        if (gRecentCutscene != cutscene) {
            start_object_cutscene(cutscene, obj);
            status = 1;
        } else {
            status = -1;
        }
    }
    return status;
}

/**
 * Update the camera's yaw and nextYaw. This is called from cutscenes to ignore the camera mode's yaw.
 */
void update_camera_yaw(struct Camera *c) {
    f32 dist;
    s16 pitch;
    camera_orbit_angles(c, c->focus, c->pos, &dist, &pitch, &c->nextYaw);
    c->yaw = c->nextYaw;
}

void cutscene_reset_spline(void) {
    sCutsceneSplineSegment = 0;
    sCutsceneSplineSegmentProgress = 0;
}

void stop_cutscene_and_retrieve_stored_info(struct Camera *c) {
    gCutsceneTimer = CUTSCENE_STOP;
    c->cutscene = 0;
    vec3f_copy(c->focus, sCameraStoreCutscene.focus);
    vec3f_copy(c->pos, sCameraStoreCutscene.pos);
}

void cap_switch_save(UNUSED s16 param) {
    save_file_do_save(gCurrSaveFileNum - 1);
}

/**
 * Triggers Mario to enter a dialog state. This is used to make Mario look at the focus of a cutscene,
 * for example, bowser.
 * @param state 0 = stop, 1 = start, 2 = start and look up, and 3 = start and look down
 *
 * @return if Mario left the dialog state, return CUTSCENE_LOOP, else return gCutsceneTimer
 */
s16 cutscene_common_set_dialog_state(s32 state) {
    s16 timer = gCutsceneTimer;
    // If the dialog ended, return CUTSCENE_LOOP, which would end the cutscene shot
    if (set_mario_npc_dialog(state) == MARIO_DIALOG_STATUS_SPEAK) {
        timer = CUTSCENE_LOOP;
    }
    return timer;
}

/**
 * Lower the volume (US only) and start the peach letter background music
 */
void cutscene_intro_peach_start_letter_music(UNUSED struct Camera *c) {
#if defined(VERSION_US) || defined(VERSION_SH)
    seq_player_lower_volume(SEQ_PLAYER_LEVEL, 60, 40);
#endif
    cutscene_intro_peach_play_message_music();
}

/**
 * Raise the volume (not in JP) and start the flying music.
 */
void cutscene_intro_peach_start_flying_music(UNUSED struct Camera *c) {
    seq_player_unlower_volume(SEQ_PLAYER_LEVEL, 60);
    cutscene_intro_peach_play_lakitu_flying_music();
}

#ifdef VERSION_EU
/**
 * Lower the volume for the letter background music. In US, this happens on the same frame as the music
 * starts.
 */
void cutscene_intro_peach_eu_lower_volume(UNUSED struct Camera *c) {
    seq_player_lower_volume(SEQ_PLAYER_LEVEL, 60, 40);
}
#endif

void reset_pan_distance(UNUSED struct Camera *c) {
    sPanDistance = 0;
}

/**
 * Easter egg: the player 2 controller can move the camera's focus in the ending and credits.
 */
void player2_rotate_cam(struct Camera *c, s16 minPitch, s16 maxPitch, s16 minYaw, s16 maxYaw) {
    f32 distCamToFocus;
    s16 pitch, yaw, pitchCap;

    // Change the camera rotation to match the 2nd player's stick
    approach_s16_asymptotic_bool(&sCreditsPlayer2Yaw, -(s16)(gPlayer2Controller->stickX * 250.f), 4);
    approach_s16_asymptotic_bool(&sCreditsPlayer2Pitch, -(s16)(gPlayer2Controller->stickY * 265.f), 4);
    vec3f_get_dist_and_angle(c->pos, c->focus, &distCamToFocus, &pitch, &yaw);

    pitchCap = 0x3800 - pitch;
    if (pitchCap < 0) {
        pitchCap = 0;
    }
    if (maxPitch > pitchCap) {
        maxPitch = pitchCap;
    }

    pitchCap = -0x3800 - pitch;
    if (pitchCap > 0) {
        pitchCap = 0;
    }
    if (minPitch < pitchCap) {
        minPitch = pitchCap;
    }

    if (sCreditsPlayer2Pitch > maxPitch) {
        sCreditsPlayer2Pitch = maxPitch;
    }
    if (sCreditsPlayer2Pitch < minPitch) {
        sCreditsPlayer2Pitch = minPitch;
    }

    if (sCreditsPlayer2Yaw > maxYaw) {
        sCreditsPlayer2Yaw = maxYaw;
    }
    if (sCreditsPlayer2Yaw < minYaw) {
        sCreditsPlayer2Yaw = minYaw;
    }

    pitch += sCreditsPlayer2Pitch;
    yaw += sCreditsPlayer2Yaw;
    vec3f_set_dist_and_angle(c->pos, sPlayer2FocusOffset, distCamToFocus, pitch, yaw);
    vec3f_sub(sPlayer2FocusOffset, c->focus);
}

/**
 * Store camera info for the cannon opening cutscene
 */
void store_info_cannon(struct Camera *c) {
    vec3f_copy(sCameraStoreCutscene.pos, c->pos);
    vec3f_copy(sCameraStoreCutscene.focus, c->focus);
    sCameraStoreCutscene.panDist = sPanDistance;
    sCameraStoreCutscene.cannonYOffset = sCannonYOffset;
}

/**
 * Retrieve camera info for the cannon opening cutscene
 */
void retrieve_info_cannon(struct Camera *c) {
    vec3f_copy(c->pos, sCameraStoreCutscene.pos);
    vec3f_copy(c->focus, sCameraStoreCutscene.focus);
    sPanDistance = sCameraStoreCutscene.panDist;
    sCannonYOffset = sCameraStoreCutscene.cannonYOffset;
}

/**
 * Store camera info for the star spawn cutscene
 */
void store_info_star(struct Camera *c) {
    reset_pan_distance(c);
    vec3f_copy(sCameraStoreCutscene.pos, c->pos);
    sCameraStoreCutscene.focus[0] = sMarioCamState->pos[0];
    sCameraStoreCutscene.focus[1] = c->focus[1];
    sCameraStoreCutscene.focus[2] = sMarioCamState->pos[2];
}

/**
 * Retrieve camera info for the star spawn cutscene
 */
void retrieve_info_star(struct Camera *c) {
    vec3f_copy(c->pos, sCameraStoreCutscene.pos);
    vec3f_copy(c->focus, sCameraStoreCutscene.focus);
}

/**
 * Rotate the camera's focus around the camera's position by incYaw and incPitch
 */
void pan_camera(struct Camera *c, s16 incPitch, s16 incYaw) {
    f32 distCamToFocus;
    s16 pitch, yaw;

    vec3f_get_dist_and_angle(c->pos, c->focus, &distCamToFocus, &pitch, &yaw);
    pitch += incPitch;
    yaw += incYaw;
    vec3f_set_dist_and_angle(c->pos, c->focus, distCamToFocus, pitch, yaw);
}

void cutscene_shake_explosion(UNUSED struct Camera *c) {
    set_environmental_camera_shake(SHAKE_ENV_EXPLOSION);
    cutscene_set_fov_shake_preset(1);
}

static UNUSED void unused_start_bowser_bounce_shake(UNUSED struct Camera *c) {
    set_environmental_camera_shake(SHAKE_ENV_BOWSER_THROW_BOUNCE);
}

/**
 * Change the spherical coordinates of `to` relative to `from` by `incDist`, `incPitch`, and `incYaw`
 *
 * @param from    the base position
 * @param[out] to the destination position
 */
void rotate_and_move_vec3f(Vec3f to, Vec3f from, f32 incDist, s16 incPitch, s16 incYaw) {
    f32 dist;
    s16 pitch, yaw;

    vec3f_get_dist_and_angle(from, to, &dist, &pitch, &yaw);
    pitch += incPitch;
    yaw += incYaw;
    dist += incDist;
    vec3f_set_dist_and_angle(from, to, dist, pitch, yaw);
}

void cutscene_soften_music(UNUSED struct Camera *c) {
    seq_player_lower_volume(SEQ_PLAYER_LEVEL, 60, 40);
}

void cutscene_unsoften_music(UNUSED struct Camera *c) {
    seq_player_unlower_volume(SEQ_PLAYER_LEVEL, 60);
}

static void cutscene_hold(UNUSED struct Camera *c) {
}

/**
 * Set the camera position and focus for when Mario falls from the sky.
 */
void cutscene_ending_mario_fall_start(struct Camera *c) {
    vec3f_set(c->focus, -26.f, 0.f, -137.f);
    vec3f_set(c->pos, 165.f, 4725.f, 324.f);
}

/**
 * Focus on Mario when he's falling from the sky.
 */
void cutscene_ending_mario_fall_focus_mario(struct Camera *c) {
    Vec3f offset;
    vec3f_set(offset, 0.f, 80.f, 0.f);

    offset[2] = ABS(sMarioCamState->pos[1] - c->pos[1]) * -0.1f;
    if (offset[2] > -100.f) {
        offset[2] = -100.f;
    }

    offset_rotated(c->focus, sMarioCamState->pos, offset, sMarioCamState->faceAngle);
}

/**
 * Mario falls from the sky after the grand star cutscene.
 */
void cutscene_ending_mario_fall(struct Camera *c) {
    cutscene_event(cutscene_ending_mario_fall_start, c, 0, 0);
    cutscene_event(cutscene_ending_mario_fall_focus_mario, c, 0, -1);
    player2_rotate_cam(c, -0x2000, 0x2000, -0x2000, 0x2000);
}

/**
 * Closeup of Mario as the wing cap fades and Mario looks up.
 */
void cutscene_ending_mario_land_closeup(struct Camera *c) {
    vec3f_set(c->focus, 85.f, 826.f, 250.f);
    vec3f_set(c->pos, -51.f, 988.f, -202.f);
    player2_rotate_cam(c, -0x2000, 0x2000, -0x2000, 0x2000);
}

/**
 * Reset the spline progress and cvar9.
 */
void cutscene_ending_reset_spline(UNUSED struct Camera *c) {
    sCutsceneVars[9].point[0] = 0.f;
    cutscene_reset_spline();
}

/**
 * Follow sEndingFlyToWindowPos/Focus up to the window.
 */
void cutscene_ending_fly_up_to_window(struct Camera *c) {
    move_point_along_spline(c->pos, sEndingFlyToWindowPos, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
    move_point_along_spline(c->focus, sEndingFlyToWindowFocus, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
}

/**
 * Move the camera up to the window as the star power frees peach.
 */
void cutscene_ending_stars_free_peach(struct Camera *c) {
    cutscene_event(cutscene_ending_reset_spline, c, 0, 0);
    cutscene_event(cutscene_ending_fly_up_to_window, c, 0, -1);
    player2_rotate_cam(c, -0x2000, 0x2000, -0x2000, 0x2000);
}

/**
 * Move the camera to the ground as Mario lands.
 */
void cutscene_ending_mario_land(struct Camera *c) {
    vec3f_set(c->focus, sEndingFlyToWindowFocus[0].point[0], sEndingFlyToWindowFocus[0].point[1] + 80.f, sEndingFlyToWindowFocus[0].point[2]);
    vec3f_set(c->pos, sEndingFlyToWindowPos[0].point[0], sEndingFlyToWindowPos[0].point[1], sEndingFlyToWindowPos[0].point[2] + 150.f);
    player2_rotate_cam(c, -0x800, 0x2000, -0x2000, 0x2000);
}

/**
 * Move the camera closer to peach appearing.
 */
void cutscene_ending_peach_appear_closeup(struct Camera *c) {
    vec3f_set(c->pos, 179.f, 2463.f, -1216.f);
    c->pos[1] = gCutsceneFocus->oPosY + 35.f;
    vec3f_set(c->focus, gCutsceneFocus->oPosX, gCutsceneFocus->oPosY + 125.f, gCutsceneFocus->oPosZ);
}

/**
 * Peach fades in, the camera focuses on her.
 */
void cutscene_ending_peach_appears(struct Camera *c) {
    cutscene_event(cutscene_ending_peach_appear_closeup, c, 0, 0);
    approach_f32_asymptotic_bool(&c->pos[1], gCutsceneFocus->oPosY + 35.f, 0.02f);
    approach_f32_asymptotic_bool(&c->focus[1], gCutsceneFocus->oPosY + 125.f, 0.15f);
    player2_rotate_cam(c, -0x2000, 0x2000, -0x2000, 0x2000);
}

/**
 * Reset spline progress, set cvar2 y offset.
 */
void cutscene_ending_peach_descends_start(UNUSED struct Camera *c) {
    cutscene_reset_spline();
    sCutsceneVars[2].point[1] = 150.f;
}

/**
 * Follow the sEndingPeachDescentCamPos spline, which rotates around peach.
 */
void cutscene_ending_follow_peach_descent(struct Camera *c) {
    move_point_along_spline(c->pos, sEndingPeachDescentCamPos, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
    c->pos[1] += gCutsceneFocus->oPosY + sCutsceneVars[3].point[1];
}

/**
 * Decrease cvar2's y offset while the camera flies backwards to Mario.
 */
void cutscene_ending_peach_descent_lower_focus(UNUSED struct Camera *c) {
    camera_approach_f32_symmetric_bool(&(sCutsceneVars[2].point[1]), 90.f, 0.5f);
}

/**
 * Keep following the sEndingPeachDescentCamPos spline, which leads back to Mario.
 */
void cutscene_ending_peach_descent_back_to_mario(struct Camera *c) {
    Vec3f pos;

    move_point_along_spline(pos, sEndingPeachDescentCamPos, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
    c->pos[0] = pos[0];
    c->pos[2] = pos[2];
    approach_f32_asymptotic_bool(&c->pos[1], (pos[1] += gCutsceneFocus->oPosY), 0.07f);
}

/**
 * Peach starts floating to the ground. Rotate the camera around her, then fly backwards to Mario when
 * she lands.
 */
void cutscene_ending_peach_descends(struct Camera *c) {
    cutscene_event(cutscene_ending_peach_descends_start, c, 0, 0);
    cutscene_event(cutscene_ending_follow_peach_descent, c, 0, 299);
    cutscene_event(cutscene_ending_peach_descent_back_to_mario, c, 300, -1);
    cutscene_event(cutscene_ending_peach_descent_lower_focus, c, 300, -1);
    vec3f_set(c->focus, gCutsceneFocus->oPosX, sCutsceneVars[2].point[1] + gCutsceneFocus->oPosY,
              gCutsceneFocus->oPosZ);
    player2_rotate_cam(c, -0x2000, 0x2000, -0x2000, 0x2000);
}

/**
 * Mario runs across the bridge to peach, and takes off his cap.
 * Follow the sEndingMarioToPeach* splines while Mario runs across.
 */
void cutscene_ending_mario_to_peach(struct Camera *c) {
    cutscene_event(cutscene_ending_reset_spline, c, 0, 0);
    move_point_along_spline(c->pos, sEndingMarioToPeachPos, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
    move_point_along_spline(c->focus, sEndingMarioToPeachFocus, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
    player2_rotate_cam(c, -0x2000, 0x2000, -0x2000, 0x2000);
}

/**
 * Make the focus follow the sEndingLookUpAtCastle spline.
 */
void cutscene_ending_look_up_at_castle(UNUSED struct Camera *c) {
    move_point_along_spline(c->focus, sEndingLookUpAtCastle, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
}

/**
 * Peach opens her eyes and the camera looks at the castle window again.
 */
void cutscene_ending_peach_wakeup(struct Camera *c) {
    cutscene_event(cutscene_ending_reset_spline, c, 0, 0);
    cutscene_event(cutscene_ending_look_up_at_castle, c, 0, 0);
#ifdef VERSION_EU
    cutscene_event(cutscene_ending_look_up_at_castle, c, 265, -1);
    cutscene_spawn_obj(7, 315);
    cutscene_spawn_obj(9, 355);
#else
    cutscene_event(cutscene_ending_look_up_at_castle, c, 250, -1);
    cutscene_spawn_obj(7, 300);
    cutscene_spawn_obj(9, 340);
#endif
    vec3f_set(c->pos, -163.f, 978.f, -1082.f);
    player2_rotate_cam(c, -0x800, 0x2000, -0x2000, 0x2000);
}

/**
 * Side view of peach and Mario. Peach thanks Mario for saving her.
 */
void cutscene_ending_dialog(struct Camera *c) {
    vec3f_set(c->focus, 11.f, 983.f, -1273.f);
    vec3f_set(c->pos, -473.f, 970.f, -1152.f);
    player2_rotate_cam(c, -0x800, 0x2000, -0x2000, 0x2000);
}

/**
 * Zoom in and move the camera close to Mario and peach.
 */
void cutscene_ending_kiss_closeup(struct Camera *c) {
    set_fov_function(CAM_FOV_SET_29);
    vec3f_set(c->focus, 350.f, 1034.f, -1216.f);
    vec3f_set(c->pos, -149.f, 1021.f, -1216.f);
}

/**
 * Fly back and zoom out for Mario's spin after the kiss.
 */
void cutscene_ending_kiss_here_we_go(struct Camera *c) {
    Vec3f pos, foc;

    set_fov_function(CAM_FOV_DEFAULT);
    vec3f_set(foc, 233.f, 1068.f, -1298.f);
    vec3f_set(pos, -250.f, 966.f, -1111.f);
    approach_vec3f_asymptotic(c->pos, pos, 0.2f, 0.1f, 0.2f);
    approach_vec3f_asymptotic(c->focus, foc, 0.2f, 0.1f, 0.2f);
}

/**
 * Peach kisses Mario on the nose.
 */
void cutscene_ending_kiss(struct Camera *c) {
    cutscene_event(cutscene_ending_kiss_closeup, c, 0, 0);
    cutscene_event(cutscene_ending_kiss_here_we_go, c, 155, -1);
    player2_rotate_cam(c, -0x800, 0x2000, -0x2000, 0x2000);
}

/**
 * Make the focus follow sEndingLookAtSkyFocus.
 */
void cutscene_ending_look_at_sky(struct Camera *c) {
    move_point_along_spline(c->focus, sEndingLookAtSkyFocus, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
    vec3f_set(c->pos, 699.f, 1680.f, -703.f);
}

/**
 * Zoom in the fov. The fovFunc was just set to default, so it wants to approach 45. But while this is
 * called, it will stay at about 37.26f
 */
void cutscene_ending_zoom_fov(UNUSED struct Camera *c) {
    sFOVState.fov = 37.f;
}

/**
 * Peach suggests baking a cake for Mario. Mario looks back at the camera before going inside the castle.
 */
void cutscene_ending_cake_for_mario(struct Camera *c) {
    cutscene_event(cutscene_ending_reset_spline, c, 0, 0);
    cutscene_event(cutscene_ending_look_at_sky, c, 0, 0);
    cutscene_event(cutscene_ending_zoom_fov, c, 0, 499);
    cutscene_event(cutscene_ending_look_at_sky, c, 500, -1);
    cutscene_spawn_obj(8, 600);
    cutscene_spawn_obj(8, 608);
    cutscene_spawn_obj(8, 624);
    cutscene_spawn_obj(8, 710);
}

/**
 * Stop the ending cutscene, reset the fov.
 */
void cutscene_ending_stop(struct Camera *c) {
    set_fov_function(CAM_FOV_SET_45);
    c->cutscene = 0;
    gCutsceneTimer = CUTSCENE_STOP;
}

/**
 * Start the grand star cutscene.
 * cvar0 is a relative offset from Mario.
 * cvar1 is the is the camera's goal position.
 */
void cutscene_grand_star_start(UNUSED struct Camera *c) {
    vec3f_set(sCutsceneVars[0].point, 0.f, 150.f, -600.f);
    offset_rotated(sCutsceneVars[1].point, sMarioCamState->pos, sCutsceneVars[0].point, sMarioCamState->faceAngle);
    sCutsceneVars[1].point[1] = 457.f;
}

/**
 * Make the camera fly to the front of Mario.
 */
void cutscene_grand_star_front_of_mario(struct Camera *c) {
    f32 goalDist;
    s16 goalPitch, goalYaw;
    f32 dist;
    s16 pitch, yaw;

    vec3f_get_dist_and_angle(sMarioCamState->pos, sCutsceneVars[1].point, &goalDist, &goalPitch, &goalYaw);
    vec3f_get_dist_and_angle(sMarioCamState->pos, c->pos, &dist, &pitch, &yaw);
    approach_f32_asymptotic_bool(&dist, goalDist, 0.1f);
    approach_s16_asymptotic_bool(&pitch, goalPitch, 32);
    approach_s16_asymptotic_bool(&yaw, goalYaw + 0x1200, 20);
    vec3f_set_dist_and_angle(sMarioCamState->pos, c->pos, dist, pitch, yaw);
}

/**
 * Started shortly after Mario starts the triple jump. Stores Mario's face angle and zeros cvar2.
 */
void cutscene_grand_star_mario_jump(UNUSED struct Camera *c) {
    vec3s_set(sCutsceneVars[0].angle, 0, sMarioCamState->faceAngle[1], 0);
    vec3_zero(sCutsceneVars[2].point);
}

/**
 * Accelerate cvar2 to point back and to the left (relative to the camera).
 */
void cutscene_grand_star_accel_cvar2(UNUSED struct Camera *c) {
    camera_approach_f32_symmetric_bool(&sCutsceneVars[2].point[2], -40.f, 2.0f);
    sCutsceneVars[2].point[0] = 5.0f;
}

/**
 * Decrease cvar2 offset, follow Mario by directly updating the camera's pos.
 */
void cutscene_grand_star_approach_mario(struct Camera *c) {
    camera_approach_f32_symmetric_bool(&sCutsceneVars[2].point[2], 0.f, 2.f);
    sCutsceneVars[2].point[0] = 0.f;
    approach_f32_asymptotic_bool(&c->pos[0], sMarioCamState->pos[0], 0.01f);
    approach_f32_asymptotic_bool(&c->pos[2], sMarioCamState->pos[2], 0.01f);
}

/**
 * Offset the camera's position by cvar2. Before Mario triple jumps, this moves back and to the left.
 * After the triple jump, cvar2 decelerates to 0.
 */
void cutscene_grand_star_move_cvar2(struct Camera *c) {
    offset_rotated(c->pos, c->pos, sCutsceneVars[2].point, sCutsceneVars[0].angle);
}

void cutscene_grand_star_focus_mario(struct Camera *c) {
    Vec3f foc;

    vec3f_set(foc, sMarioCamState->pos[0], (sMarioCamState->pos[1] - 307.f) * 0.5f + 407.f, sMarioCamState->pos[2]);
    approach_vec3f_asymptotic(c->focus, foc, 0.5f, 0.8f, 0.5f);
}

/**
 * The first part of the grand star cutscene, after Mario has collected the grand star.
 */
void cutscene_grand_star(struct Camera *c) {
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    cutscene_event(cutscene_grand_star_start, c, 0, 0);
    cutscene_event(cutscene_grand_star_front_of_mario, c, 0, 109);
    cutscene_event(cutscene_grand_star_focus_mario, c, 0, -1);
    cutscene_event(cutscene_grand_star_mario_jump, c, 110, 110);
    cutscene_event(cutscene_grand_star_accel_cvar2, c, 110, 159);
    cutscene_event(cutscene_grand_star_approach_mario, c, 160, -1);
    cutscene_event(cutscene_grand_star_move_cvar2, c, 110, -1);
}

/**
 * Zero the cvars that are used when Mario is flying.
 */
void cutscene_grand_star_fly_start(struct Camera *c) {
    //! cvar7 is unused in grand star
    vec3f_set(sCutsceneVars[7].point, 0.5f, 0.5f, 0.5f);
    //! cvar6 is unused in grand star
    vec3f_set(sCutsceneVars[6].point, 0.01f, 0.01f, 0.01f);
    vec3f_set(sCutsceneVars[4].point, 0.f, 0.f, 0.f);
    vec3f_set(sCutsceneVars[5].point, 0.f, c->focus[1] - sMarioCamState->pos[1], 0.f);
    sCutsceneVars[8].point[2] = 0.f;
    sCutsceneVars[8].point[0] = 0.f;
}

/**
 * Decrease the cvar offsets so that Lakitu flies closer to Mario.
 */
void cutscene_grand_star_fly_move_to_mario(UNUSED struct Camera *c) {
    Vec3f posOff;

    vec3f_set(posOff, -600.f, 0.f, -400.f);
    approach_vec3f_asymptotic(sCutsceneVars[4].point, posOff, 0.05f, 0.05f, 0.05f);
    camera_approach_f32_symmetric_bool(&sCutsceneVars[5].point[1], 0.f, 2.f);
    camera_approach_f32_symmetric_bool(&sCutsceneVars[5].point[2], -200.f, 6.f);
}

/**
 * Gradually increase the cvar offsets so Lakitu flies away. Mario flies offscreen to the right.
 *
 * cvar4 is the position offset from Mario.
 * cvar5 is the focus offset from Mario.
 * cvar8.point[0] is the approach velocity.
 */
void cutscene_grand_star_fly_mario_offscreen(UNUSED struct Camera *c) {
    camera_approach_f32_symmetric_bool(&sCutsceneVars[8].point[0], 15.f, 0.1f);

    camera_approach_f32_symmetric_bool(&sCutsceneVars[4].point[0], -2000.f, sCutsceneVars[8].point[0]);
    camera_approach_f32_symmetric_bool(&sCutsceneVars[4].point[1], 1200.f, sCutsceneVars[8].point[0] / 10.f);
    camera_approach_f32_symmetric_bool(&sCutsceneVars[4].point[2], 1000.f, sCutsceneVars[8].point[0] / 10.f);

    camera_approach_f32_symmetric_bool(&sCutsceneVars[5].point[0], 0.f, sCutsceneVars[8].point[0]);
    camera_approach_f32_symmetric_bool(&sCutsceneVars[5].point[1], 1200.f, sCutsceneVars[8].point[0] / 2);
    camera_approach_f32_symmetric_bool(&sCutsceneVars[5].point[2], 1000.f, sCutsceneVars[8].point[0] / 1.5f);
}

/**
 * Make Lakitu approach the cvars.
 * cvar4 is the position offset.
 * cvar5 is the focus offset.
 */
void cutscene_grand_star_fly_app_cvars(struct Camera *c) {
    Vec3f goalPos, goalFoc;
    f32 dist;
    s16 pitch, yaw;

    camera_approach_f32_symmetric_bool(&sCutsceneVars[8].point[2], 90.f, 2.5f);
    offset_rotated(goalPos, sMarioCamState->pos, sCutsceneVars[4].point, sMarioCamState->faceAngle);
    offset_rotated(goalFoc, sMarioCamState->pos, sCutsceneVars[5].point, sMarioCamState->faceAngle);

    // Move towards goalPos by cvar8's Z speed
    vec3f_get_dist_and_angle(goalPos, c->pos, &dist, &pitch, &yaw);
    camera_approach_f32_symmetric_bool(&dist, 0, sCutsceneVars[8].point[2]);
    vec3f_set_dist_and_angle(goalPos, c->pos, dist, pitch, yaw);

    approach_vec3f_asymptotic(c->pos, goalPos, 0.01f, 0.01f, 0.01f);
    approach_vec3f_asymptotic(c->focus, goalFoc, 0.5f, 0.8f, 0.5f);
}

/**
 * Part of the grand star cutscene, starts after Mario is flying.
 *
 * cvar4 and cvar5 are directions, relative to Mario:
 * cvar4 is used as the camera position's offset from Mario.
 * cvar5 is used as the camera focus's offset from Mario.
 *
 * cvar8.point[2] is Lakitu's speed.
 */
void cutscene_grand_star_fly(struct Camera *c) {
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    cutscene_event(cutscene_grand_star_fly_start, c, 0, 0);
    cutscene_event(cutscene_grand_star_fly_move_to_mario, c, 0, 140);
    cutscene_event(cutscene_grand_star_fly_mario_offscreen, c, 141, -1);
    cutscene_event(cutscene_grand_star_fly_app_cvars, c, 0, -1);
}

/**
 * Adjust the camera focus towards a point `dist` units in front of Mario.
 * @param dist distance in Mario's forward direction. Note that this is relative to Mario, so a negative
 *        distance will focus in front of Mario, and a positive distance will focus behind him.
 */
void focus_in_front_of_mario(struct Camera *c, f32 dist, f32 speed) {
    Vec3f goalFocus, offset;

    offset[0] = 0.f;
    offset[2] = dist;
    offset[1] = 100.f;

    offset_rotated(goalFocus, sMarioCamState->pos, offset, sMarioCamState->faceAngle);
    approach_vec3f_asymptotic(c->focus, goalFocus, speed, speed, speed);
}

/**
 * Approach Mario and look up. Since Mario faces the camera when he collects the star, there's no need
 * to worry about the camera's yaw.
 */
void cutscene_dance_move_to_mario(struct Camera *c) {
    s16 pitch, yaw;
    f32 dist;

    vec3f_get_dist_and_angle(sMarioCamState->pos, c->pos, &dist, &pitch, &yaw);
    approach_f32_asymptotic_bool(&dist, 600.f, 0.3f);
    approach_s16_asymptotic_bool(&pitch, 0x1000, 0x10);
    vec3f_set_dist_and_angle(sMarioCamState->pos, c->pos, dist, pitch, yaw);
}

/**
 * Slowly turn to the point 100 units in front of Mario
 */
void cutscene_dance_default_focus_mario(struct Camera *c) {
    focus_in_front_of_mario(c, -100.f, 0.2f);
}

void cutscene_dance_shake_fov(UNUSED struct Camera *c) {
    set_fov_shake(0x200, 0x28, 0x8000);
}

void cutscene_dance_default(struct Camera *c) {
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    sYawSpeed = 0;
    set_fov_function(CAM_FOV_DEFAULT);
    cutscene_event(cutscene_dance_default_focus_mario, c, 0, 20);
    cutscene_event(cutscene_dance_move_to_mario, c, 0, 39);
    // Shake the camera on the 4th beat of the music, when Mario gives the peace sign.
    cutscene_event(cutscene_dance_shake_fov, c, 40, 40);

    if ((sMarioCamState->action != ACT_STAR_DANCE_NO_EXIT)
        && (sMarioCamState->action != ACT_STAR_DANCE_WATER)
        && (sMarioCamState->action != ACT_STAR_DANCE_EXIT)) {
        gCutsceneTimer = CUTSCENE_STOP;
        c->cutscene = 0;
        transition_next_state(c, 20);
    }
}

void cutscene_dance_closeup_start(struct Camera *c) {
    vec3f_copy(sCutsceneVars[9].point, c->focus);
}

/**
 * Focus the camera on Mario eye height.
 */
void cutscene_dance_closeup_focus_mario(struct Camera *c) {
    Vec3f marioPos;

    vec3f_set(marioPos, sMarioCamState->pos[0], sMarioCamState->pos[1] + 125.f, sMarioCamState->pos[2]);
    approach_vec3f_asymptotic(sCutsceneVars[9].point, marioPos, 0.2f, 0.2f, 0.2f);
    vec3f_copy(c->focus, sCutsceneVars[9].point);
}

/**
 * Fly above Mario, looking down.
 */
void cutscene_dance_closeup_fly_above(struct Camera *c) {
    s16 pitch, yaw;
    f32 dist;
    vec3f_get_dist_and_angle(sMarioCamState->pos, c->pos, &dist, &pitch, &yaw);
    approach_f32_asymptotic_bool(&dist, 800.f, 0.05f);
    approach_s16_asymptotic_bool(&pitch, 0x1800, 16);
    approach_s16_asymptotic_bool(&yaw, c->yaw, 8);
    vec3f_set_dist_and_angle(sMarioCamState->pos, c->pos, dist, pitch, yaw);
}

/**
 * Fly closer right when Mario gives the peace sign.
 */
void cutscene_dance_closeup_fly_closer(struct Camera *c) {
    s16 pitch, yaw;
    f32 dist;

    vec3f_get_dist_and_angle(sMarioCamState->pos, c->pos, &dist, &pitch, &yaw);
    approach_f32_asymptotic_bool(&dist, 240.f, 0.4f);
    approach_s16_asymptotic_bool(&yaw, c->yaw, 8);
    approach_s16_asymptotic_bool(&pitch, 0x1000, 5);
    vec3f_set_dist_and_angle(sMarioCamState->pos, c->pos, dist, pitch, yaw);
}

/**
 * Zoom in by increasing fov to 80 degrees. Most dramatic zoom in the game.
 */
void cutscene_dance_closeup_zoom(UNUSED struct Camera *c) {
    set_fov_function(CAM_FOV_APP_80);
}

/**
 * Shake fov, starts on the first frame Mario has the peace sign up.
 */
void cutscene_dance_closeup_shake_fov(UNUSED struct Camera *c) {
    set_fov_shake(0x300, 0x30, 0x8000);
}

/**
 * The camera moves in for a closeup on Mario. Used for stars that are underwater or in tight places.
 */
void cutscene_dance_closeup(struct Camera *c) {
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    cutscene_event(cutscene_dance_closeup_start, c, 0, 0);
    cutscene_event(cutscene_dance_closeup_focus_mario, c, 0, -1);
    cutscene_event(cutscene_dance_closeup_fly_above, c, 0, 62);
    cutscene_event(cutscene_dance_closeup_fly_closer, c, 63, -1);
    cutscene_event(cutscene_dance_closeup_zoom, c, 63, 63);
    cutscene_event(cutscene_dance_closeup_shake_fov, c, 70, 70);
    set_handheld_shake(HAND_CAM_SHAKE_CUTSCENE);
}

/**
 * Jump the camera pos and focus to cvar 8 and 7.
 * Called every frame, starting after 10, so when these cvars are updated, the camera will jump.
 */
void cutscene_key_dance_jump_cvar(struct Camera *c) {
    offset_rotated(c->pos, sMarioCamState->pos, sCutsceneVars[8].point, sMarioCamState->faceAngle);
    offset_rotated(c->focus, sMarioCamState->pos, sCutsceneVars[7].point, sMarioCamState->faceAngle);
}

/**
 * Jump to a closeup view of Mario and the key.
 */
void cutscene_key_dance_jump_closeup(UNUSED struct Camera *c) {
    vec3f_set(sCutsceneVars[8].point, 38.f, 171.f, -248.f);
    vec3f_set(sCutsceneVars[7].point, -57.f, 51.f, 187.f);
}

/**
 * Jump to a view from the lower left (Mario's right).
 */
void cutscene_key_dance_jump_lower_left(UNUSED struct Camera *c) {
    vec3f_set(sCutsceneVars[8].point, -178.f, 62.f, -132.f);
    vec3f_set(sCutsceneVars[7].point, 299.f, 91.f, 58.f);
}

/**
 * Jump to a rotated view from above.
 */
void cutscene_key_dance_jump_above(UNUSED struct Camera *c) {
    gLakituState.keyDanceRoll = 0x2800;
    vec3f_set(sCutsceneVars[8].point, 89.f, 373.f, -304.f);
    vec3f_set(sCutsceneVars[7].point, 0.f, 127.f, 0.f);
}

/**
 * Finally, jump to a further view, slightly to Mario's left.
 */
void cutscene_key_dance_jump_last(UNUSED struct Camera *c) {
    gLakituState.keyDanceRoll = 0;
    vec3f_set(sCutsceneVars[8].point, 135.f, 158.f, -673.f);
    vec3f_set(sCutsceneVars[7].point, -20.f, 135.f, -198.f);
}

void cutscene_key_dance_shake_fov(UNUSED struct Camera *c) {
    set_fov_shake(0x180, 0x30, 0x8000);
}

void cutscene_key_dance_handheld_shake(UNUSED struct Camera *c) {
    set_handheld_shake(HAND_CAM_SHAKE_CUTSCENE);
}

void cutscene_key_dance_focus_mario(struct Camera *c) {
    focus_in_front_of_mario(c, 0, 0.2f);
}

/**
 * Cutscene that plays when Mario collects a key from bowser. It's basically a sequence of four jump
 * cuts.
 */
void cutscene_key_dance(struct Camera *c) {
    cutscene_event(cutscene_dance_move_to_mario, c, 0, 10);
    cutscene_event(cutscene_key_dance_focus_mario, c, 0, 10);
    cutscene_event(cutscene_key_dance_jump_closeup, c, 0, 0);
    cutscene_event(cutscene_key_dance_jump_lower_left, c, 20, 20);
    cutscene_event(cutscene_key_dance_jump_above, c, 35, 35);
    cutscene_event(cutscene_key_dance_jump_last, c, 52, 52);
    cutscene_event(cutscene_key_dance_jump_cvar, c, 11, -1);
    cutscene_event(cutscene_key_dance_shake_fov, c, 54, 54);
    cutscene_event(cutscene_key_dance_handheld_shake, c, 52, -1);
}

void cutscene_bowser_area_shake_fov(UNUSED struct Camera *c) {
    cutscene_set_fov_shake_preset(2);
}

/**
 * Set oBowserCamAct to 1, which causes bowser to start walking.
 */
void cutscene_bowser_area_start_bowser_walking(UNUSED struct Camera *c) {
    gSecondCameraFocus->oBowserCamAct = BOWSER_CAM_ACT_WALK;
}

/**
 * Offset the camera from bowser using cvar2 and cvar3
 */
void cutscene_bowser_arena_set_pos(struct Camera *c) {
    vec3f_copy(sCutsceneVars[2].point, &gSecondCameraFocus->oPosVec);
    vec3f_set_dist_and_angle(sCutsceneVars[2].point, c->pos, sCutsceneVars[3].point[2],
                             sCutsceneVars[3].angle[0], sCutsceneVars[3].angle[1]);
}

/**
 * Apply a sine wave to the focus's y coordinate.
 * The y offset starts at 120, then decreases to 0 before reaching ~240 on the last frame.
 */
void cutscene_bowser_arena_focus_sine(UNUSED struct Camera *c) {
    // cvar4 was zeroed when the cutscene started.
    f32 yOff = sins(sCutsceneVars[4].angle[1]) * 120.0f + 120.0f;
    sCutsceneVars[4].angle[1] -= 0x200;
    approach_f32_asymptotic_bool(&sCutsceneVars[0].point[1], yOff, 0.5f);
}

/**
 * Set the camera focus according to cvar0 and cvar2.
 */
void cutscene_bowser_arena_set_focus(struct Camera *c) {
    offset_rotated(c->focus, sCutsceneVars[2].point, sCutsceneVars[0].point, sCutsceneVars[2].angle);
}

/**
 * Adjust the cvar offsets, making the camera look up, move slightly further back, and focus a little
 * further in front of bowser.
 */
void cutscene_bowser_arena_adjust_offsets(UNUSED struct Camera *c) {
    approach_s16_asymptotic_bool(&sCutsceneVars[3].angle[0], 0x6C8, 30);
    approach_f32_asymptotic_bool(&sCutsceneVars[0].point[2], -200.f, 0.02f);
    approach_f32_asymptotic_bool(&sCutsceneVars[3].point[2], 550.f, 0.02f);
}

/**
 * Decrease cvar0's z offset, making the camera focus pan left towards bowser.
 */
void cutscene_bowser_arena_pan_left(UNUSED struct Camera *c) {
    approach_f32_asymptotic_bool(&sCutsceneVars[0].point[2], 0.f, 0.05f);
}

/**
 * Wait for Mario to face Bowser.
 */
void cutscene_bowser_arena_mario_dialog(UNUSED struct Camera *c) {
    cutscene_common_set_dialog_state(MARIO_DIALOG_LOOK_FRONT);
}

void cutscene_stop_dialog(UNUSED struct Camera *c) {
    cutscene_common_set_dialog_state(MARIO_DIALOG_STOP);
}

/**
 * Active for the first 5 frames of the cutscene.
 * cvar3 is the camera's polar offset from bowser
 * cvar2.angle is bowser's move angle
 *
 * cvar0 is the focus offset from bowser
 */
void cutscene_bowser_arena_start(struct Camera *c) {
    sCutsceneVars[3].point[2] = 430.f;
    sCutsceneVars[3].angle[1] = gSecondCameraFocus->oMoveAngleYaw - DEGREES(45);
    sCutsceneVars[3].angle[0] = 0xD90;

    vec3f_set(sCutsceneVars[0].point, 0.f, 120.f, -800.f);
    vec3s_set(sCutsceneVars[2].angle, gSecondCameraFocus->oMoveAnglePitch,
              gSecondCameraFocus->oMoveAngleYaw, gSecondCameraFocus->oMoveAngleRoll);

    // Set the camera's position and focus.
    cutscene_bowser_arena_set_pos(c);
    cutscene_bowser_arena_set_focus(c);
}

/**
 * Create the dialog box depending on which bowser fight Mario is in.
 */
void bowser_fight_intro_dialog(UNUSED struct Camera *c) {
    s16 dialog;

    switch (gSecondCameraFocus->oBehParams2ndByte) {
        case BOWSER_BP_BITDW:
            dialog = DIALOG_067;
            break;
        case BOWSER_BP_BITFS:
            dialog = DIALOG_092;
            break;
        default:
            dialog = DIALOG_093;
    }

    create_dialog_box(dialog);
}

/**
 * Create the dialog box and wait until it's gone.
 */
void cutscene_bowser_arena_dialog(struct Camera *c) {
    cutscene_event(bowser_fight_intro_dialog, c, 0, 0);

    if (get_dialog_id() == DIALOG_NONE) {
        gCutsceneTimer = CUTSCENE_LOOP;
    }
}

/**
 * End the bowser arena cutscene.
 */
void cutscene_bowser_arena_end(struct Camera *c) {
    cutscene_stop_dialog(c);
    c->cutscene = 0;
    transition_next_state(c, 20);
    gSecondCameraFocus->oBowserCamAct = BOWSER_CAM_ACT_END;
}

/**
 * Cutscene that plays when Mario enters a bowser fight.
 */
void cutscene_bowser_arena(struct Camera *c) {
    //! This does nothing, but may have been used in development
    cutscene_spawn_obj(CUTSCENE_OBJ_UNUSED_2, 0);

    if (gSecondCameraFocus != NULL) {
        cutscene_event(cutscene_bowser_arena_mario_dialog, c, 0, -1);
        cutscene_event(cutscene_bowser_arena_start, c, 0, 5);
        cutscene_event(cutscene_bowser_area_start_bowser_walking, c, 40, 40);
        cutscene_event(cutscene_bowser_area_shake_fov, c, 145, 145);
        cutscene_event(cutscene_bowser_arena_set_pos, c, 40, -1);
        cutscene_event(cutscene_bowser_arena_pan_left, c, 40, 99);
        cutscene_event(cutscene_bowser_arena_adjust_offsets, c, 100, -1);
        cutscene_event(cutscene_bowser_arena_focus_sine, c, 40, 140);
        cutscene_event(cutscene_bowser_arena_set_focus, c, 40, -1);
        cutscene_event(cutscene_shake_explosion, c, 60, 60);
        cutscene_event(cutscene_shake_explosion, c, 82, 82);
        cutscene_event(cutscene_shake_explosion, c, 109, 109);
        cutscene_event(cutscene_shake_explosion, c, 127, 127);
    }
}

void cutscene_star_spawn_store_info(struct Camera *c) {
    store_info_star(c);
}

/**
 * Focus on the top of the star.
 */
void cutscene_star_spawn_focus_star(struct Camera *c) {
    Vec3f starPos;

    if (gCutsceneFocus != NULL) {
        obj_sphere_center(gCutsceneFocus, &gCutsceneFocus->oPosVec, gCutsceneFocus->hitboxOffset, starPos);
        obj_offset_up(gCutsceneFocus, starPos, starPos, gCutsceneFocus->hitboxRadius);
        approach_vec3f_asymptotic(c->focus, starPos, 0.1f, 0.1f, 0.1f);
    }
}

/**
 * Fly back to the camera's previous pos and focus.
 */
void cutscene_star_spawn_fly_back(struct Camera *c) {
    retrieve_info_star(c);
    transition_next_state(c, 15);
}

/**
 * Plays when a star spawns (ie from a box).
 */
void cutscene_star_spawn(struct Camera *c) {
    cutscene_event(cutscene_star_spawn_store_info, c, 0, 0);
    cutscene_event(cutscene_star_spawn_focus_star, c, 0, -1);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;

    if (gObjCutsceneDone) {
        // Set the timer to CUTSCENE_LOOP, which start the next shot.
        gCutsceneTimer = CUTSCENE_LOOP;
    }
}

/**
 * Move the camera back to Mario.
 */
void cutscene_star_spawn_back(struct Camera *c) {
    cutscene_event(cutscene_star_spawn_fly_back, c, 0, 0);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
}

void cutscene_star_spawn_end(struct Camera *c) {
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    gCutsceneTimer = CUTSCENE_STOP;
    c->cutscene = 0;
}

/**
 * Start the red coin star spawning cutscene.
 */
void cutscene_red_coin_star_start(struct Camera *c) {
    object_pos_to_vec3f(sCutsceneVars[1].point, gCutsceneFocus);
    store_info_star(c);
    // Store the default fov for after the cutscene
    sCutsceneVars[2].point[2] = sFOVState.fov;
}

/**
 * Look towards the star's x and z position
 */
void cutscene_red_coin_star_focus_xz(struct Camera *c) {
    approach_f32_asymptotic_bool(&c->focus[0], gCutsceneFocus->oPosX, 0.15f);
    approach_f32_asymptotic_bool(&c->focus[2], gCutsceneFocus->oPosZ, 0.15f);
}

/**
 * Look towards the star's y position. Only active before the camera warp.
 */
void cutscene_red_coin_star_focus_y(struct Camera *c) {
    approach_f32_asymptotic_bool(&c->focus[1], gCutsceneFocus->oPosY, 0.1f);
}

/**
 * Look 80% up towards the star. Only active after the camera warp.
 */
void cutscene_red_coin_star_look_up_at_star(struct Camera *c) {
    c->focus[1] = sCutsceneVars[1].point[1] + (gCutsceneFocus->oPosY - sCutsceneVars[1].point[1]) * 0.8f;
}

/**
 * Warp the camera near the star's spawn point
 */
void cutscene_red_coin_star_warp(struct Camera *c) {
    f32 dist;
    s16 pitch, yaw, posYaw;
    struct Object *obj = gCutsceneFocus;

    vec3f_set(sCutsceneVars[1].point, obj->oHomeX, obj->oHomeY, obj->oHomeZ);
    vec3f_get_dist_and_angle(sCutsceneVars[1].point, c->pos, &dist, &pitch, &yaw);
    posYaw = calculate_yaw(sCutsceneVars[1].point, c->pos);
    yaw = calculate_yaw(sCutsceneVars[1].point, sMarioCamState->pos);

    if (ABS(yaw - posYaw + DEGREES(90)) < ABS(yaw - posYaw - DEGREES(90))) {
        yaw += DEGREES(90);
    } else {
        yaw -= DEGREES(90);
    }

    vec3f_set_dist_and_angle(sCutsceneVars[1].point, c->pos, 400.f, 0x1000, yaw);
    sStatusFlags &= ~CAM_FLAG_SMOOTH_MOVEMENT;
}

/**
 * Zoom out while looking at the star.
 */
void cutscene_red_coin_star_set_fov(UNUSED struct Camera *c) {
    sFOVState.fov = 60.f;
}

void cutscene_red_coin_star(struct Camera *c) {
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    cutscene_event(cutscene_red_coin_star_start, c, 0, 0);
    cutscene_event(cutscene_red_coin_star_warp, c, 30, 30);
    cutscene_event(cutscene_red_coin_star_focus_xz, c, 0, -1);
    cutscene_event(cutscene_red_coin_star_focus_y, c, 0, 29);
    cutscene_event(cutscene_red_coin_star_look_up_at_star, c, 30, -1);
    cutscene_event(cutscene_red_coin_star_set_fov, c, 30, -1);

    if (gObjCutsceneDone) {
        // Set the timer to CUTSCENE_LOOP, which start the next shot.
        gCutsceneTimer = CUTSCENE_LOOP;
    }
}

/**
 * End the red coin star spawning cutscene
 */
void cutscene_red_coin_star_end(struct Camera *c) {
    retrieve_info_star(c);
    gCutsceneTimer = CUTSCENE_STOP;
    c->cutscene = 0;
    // Restore the default fov
    sFOVState.fov = sCutsceneVars[2].point[2];
}

/**
 * Moves the camera towards the cutscene's focus, stored in sCutsceneVars[3].point
 *
 * sCutsceneVars[3].point is used as the target point
 * sCutsceneVars[0].point is used as the current camera focus during the transition
 *
 * @param rotPitch constant pitch offset to add to the camera's focus
 * @param rotYaw constant yaw offset to add to the camera's focus
 */
void cutscene_goto_cvar_pos(struct Camera *c, f32 goalDist, s16 goalPitch, s16 rotPitch, s16 rotYaw) {
    f32 nextDist;
    s16 nextPitch, nextYaw;
    // The next 2 polar coord points are only used in CUTSCENE_PREPARE_CANNON
    f32 cannonDist;
    s16 cannonPitch, cannonYaw;
    f32 curDist;
    s16 curPitch, curYaw;

    vec3f_get_dist_and_angle(sCutsceneVars[3].point, c->pos, &nextDist, &nextPitch, &nextYaw);

    // If over 8000 units away from the cannon, just teleport there
    if ((nextDist > 8000.f) && (c->cutscene == CUTSCENE_PREPARE_CANNON)) {
        nextDist = goalDist * 4.f;
        nextPitch = goalPitch;
        vec3f_copy(sCutsceneVars[0].point, sCutsceneVars[3].point);
        sStatusFlags &= ~CAM_FLAG_SMOOTH_MOVEMENT;
    } else {
        if (c->cutscene == CUTSCENE_PREPARE_CANNON) {
            vec3f_get_dist_and_angle(c->pos, sCutsceneVars[0].point, &curDist, &curPitch, &curYaw);
            vec3f_get_dist_and_angle(c->pos, sCutsceneVars[3].point, &cannonDist, &cannonPitch, &cannonYaw);
            approach_f32_asymptotic_bool(&curDist, cannonDist, 0.1f);
            approach_s16_asymptotic_bool(&curPitch, cannonPitch, 15);
            approach_s16_asymptotic_bool(&curYaw, cannonYaw, 15);
            // Move the current focus, sCutsceneVars[0].point, in the direction towards the cannon
            vec3f_set_dist_and_angle(c->pos, sCutsceneVars[0].point, curDist, curPitch, curYaw);
        } else {
            approach_vec3f_asymptotic(sCutsceneVars[0].point, sCutsceneVars[3].point, 0.1f, 0.1f, 0.1f);
        }
    }

    approach_f32_asymptotic_bool(&nextDist, goalDist, 0.05f);
    approach_s16_asymptotic_bool(&nextPitch, goalPitch, 0x20);

    vec3f_set_dist_and_angle(sCutsceneVars[3].point, c->pos, nextDist, nextPitch, nextYaw);
    vec3f_copy(c->focus, sCutsceneVars[0].point);

    // Apply the constant rotation given
    pan_camera(c, rotPitch, rotYaw);
    vec3f_get_dist_and_angle(c->pos, c->focus, &nextDist, &nextPitch, &nextYaw);

    if (nextPitch < -0x3000) {
        nextPitch = -0x3000;
    }
    if (nextPitch > 0x3000) {
        nextPitch = 0x3000;
    }

    vec3f_set_dist_and_angle(c->pos, c->focus, nextDist, nextPitch, nextYaw);
}

/**
 * Store the camera's pos and focus, and copy the cannon's position to cvars.
 */
void cutscene_prepare_cannon_start(struct Camera *c) {
    store_info_cannon(c);
    vec3f_copy(sCutsceneVars[0].point, c->focus);
    sCutsceneVars[2].point[0] = 30.f;
    // Store the cannon door's position in sCutsceneVars[3]'s point
    object_pos_to_vec3f(sCutsceneVars[3].point, gCutsceneFocus);
    vec3s_set(sCutsceneVars[5].angle, 0, 0, 0);
}

/**
 * Fly towards the cannon door.
 */
void cutscene_prepare_cannon_fly_to_cannon(struct Camera *c) {
    cutscene_goto_cvar_pos(c, 300.f, 0x2000, 0, sCutsceneVars[5].angle[1]);
    camera_approach_s16_symmetric_bool(&sCutsceneVars[5].angle[1], 0x400, 17);
    set_handheld_shake(HAND_CAM_SHAKE_CUTSCENE);
}

/**
 * Used in the cannon opening cutscene to fly back to the camera's last position and focus
 */
void cannon_approach_prev(f32 *value, f32 target) {
    f32 inc = absf(target - *value) / sCutsceneVars[2].point[0];
    camera_approach_f32_symmetric_bool(value, target, inc);
}

/**
 * Fly or warp back to the previous pos and focus, stored in sCameraStoreCutscene.
 */
void cutscene_prepare_cannon_fly_back(struct Camera *c) {
    f32 distToPrevPos = calc_abs_dist_squared(c->pos, sCameraStoreCutscene.pos);

    if (distToPrevPos < sqr(8000.f)) {
        cannon_approach_prev(&c->pos[0], sCameraStoreCutscene.pos[0]);
        cannon_approach_prev(&c->pos[1], sCameraStoreCutscene.pos[1]);
        cannon_approach_prev(&c->pos[2], sCameraStoreCutscene.pos[2]);
        cannon_approach_prev(&c->focus[0], sCameraStoreCutscene.focus[0]);
        cannon_approach_prev(&c->focus[1], sCameraStoreCutscene.focus[1]);
        cannon_approach_prev(&c->focus[2], sCameraStoreCutscene.focus[2]);
    } else {
        // If too far away, just warp back
        vec3f_copy(c->focus, sCameraStoreCutscene.focus);
        vec3f_copy(c->pos, sCameraStoreCutscene.pos);
        sStatusFlags &= ~CAM_FLAG_SMOOTH_MOVEMENT;
    }
    if (sCutsceneVars[2].point[0] > 1.f) {
        sCutsceneVars[2].point[0] -= 1.f;
    }
}

/**
 * Cutscene that plays when the cannon is opened.
 */
void cutscene_prepare_cannon(struct Camera *c) {
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    cutscene_event(cutscene_prepare_cannon_start, c, 0, 0);
    cutscene_event(cutscene_prepare_cannon_fly_to_cannon, c, 0, 140);
    cutscene_event(cutscene_prepare_cannon_fly_back, c, 141, -1);
}

/**
 * Stop the cannon opening cutscene.
 */
void cutscene_prepare_cannon_end(struct Camera *c) {
    gCutsceneTimer = CUTSCENE_STOP;
    c->cutscene = 0;
    retrieve_info_cannon(c);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
}

/**
 * Moves the camera to Mario's side when Mario starts ACT_WATER_DEATH
 * Note that ACT_WATER_DEATH only starts when Mario gets hit by an enemy under water. It does not start
 * when Mario drowns.
 */
void water_death_move_to_mario_side(struct Camera *c) {
    f32 dist;
    s16 pitch, yaw;

    vec3f_get_dist_and_angle(sMarioCamState->pos, c->pos, &dist, &pitch, &yaw);
    approach_s16_asymptotic_bool(&yaw, (sMarioCamState->faceAngle[1] - 0x3000), 8);
    vec3f_set_dist_and_angle(sMarioCamState->pos, c->pos, dist, pitch, yaw);
}

/**
 * Unnecessary, only used in cutscene_death_standing_goto_mario()
 */
void death_goto_mario(struct Camera *c) {
    cutscene_goto_cvar_pos(c, 400.f, 0x1000, 0x300, 0);
}

void cutscene_death_standing_start(struct Camera *c) {
    vec3f_copy(sCutsceneVars[0].point, c->focus);
    vec3f_copy(sCutsceneVars[3].point, sMarioCamState->pos);
    sCutsceneVars[3].point[1] += 70.f;
}

/**
 * Fly to Mario and turn on handheld shake.
 */
void cutscene_death_standing_goto_mario(struct Camera *c) {
    death_goto_mario(c);
    set_handheld_shake(HAND_CAM_SHAKE_HIGH);
}

/**
 * Cutscene that plays when Mario dies while standing.
 */
void cutscene_death_standing(struct Camera *c) {
    cutscene_event(cutscene_death_standing_start, c, 0, 0);
    cutscene_event(cutscene_death_standing_goto_mario, c, 0, -1);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
}

void cutscene_death_stomach_start(struct Camera *c) {
    Vec3f offset = { 0, 40.f, -60.f };

    offset_rotated(sCutsceneVars[3].point, sMarioCamState->pos, offset, sMarioCamState->faceAngle);
    vec3f_copy(sCutsceneVars[0].point, c->focus);
}

void cutscene_death_stomach_goto_mario(struct Camera *c) {
    cutscene_goto_cvar_pos(c, 400.f, 0x1800, 0, -0x400);
}

/**
 * Cutscene that plays when Mario dies on his stomach.
 */
void cutscene_death_stomach(struct Camera *c) {
    cutscene_event(cutscene_death_stomach_start, c, 0, 0);
    cutscene_event(cutscene_death_stomach_goto_mario, c, 0, -1);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    set_handheld_shake(HAND_CAM_SHAKE_CUTSCENE);
}

void cutscene_death_on_back_start(struct Camera *c) {
    Vec3f dir = { 0, 40.f, 60.f };

    offset_rotated(sCutsceneVars[3].point, sMarioCamState->pos, dir, sMarioCamState->faceAngle);
    vec3f_copy(sCutsceneVars[0].point, c->focus);
}

void cutscene_death_on_back_goto_mario(struct Camera *c) {
    cutscene_goto_cvar_pos(c, 400.f, 0x1800, 0, 0x400);
}

/**
 * Cutscene that plays when Mario falls onto his back.
 */
void cutscene_death_on_back(struct Camera *c) {
    cutscene_event(cutscene_death_on_back_start, c, 0, 0);
    cutscene_event(cutscene_death_on_back_goto_mario, c, 0, -1);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    set_handheld_shake(HAND_CAM_SHAKE_CUTSCENE);
}

/**
 * Copy the camera's focus to cvar0
 */
void cutscene_quicksand_death_start(struct Camera *c) {
    vec3f_copy(sCutsceneVars[0].point, c->focus);
}

/**
 * Fly closer to Mario. In WATER_DEATH, move to Mario's side.
 */
void cutscene_quicksand_death_goto_mario(struct Camera *c) {
    cutscene_goto_cvar_pos(c, 400.f, 0x2800, 0x200, 0);

    if (c->cutscene == CUTSCENE_WATER_DEATH) {
        water_death_move_to_mario_side(c);
    }
}

/**
 * Cutscene that plays when Mario dies in quicksand.
 */
void cutscene_quicksand_death(struct Camera *c) {
    sCutsceneVars[3].point[0] = sMarioCamState->pos[0];
    sCutsceneVars[3].point[1] = sMarioCamState->pos[1] + 20.f;
    sCutsceneVars[3].point[2] = sMarioCamState->pos[2];

    cutscene_event(cutscene_quicksand_death_start, c, 0, 0);
    cutscene_event(cutscene_quicksand_death_goto_mario, c, 0, -1);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    set_handheld_shake(HAND_CAM_SHAKE_HIGH);
}

/**
 * Fly away from Mario near the end of the cutscene.
 */
void cutscene_suffocation_fly_away(UNUSED struct Camera *c) {
    Vec3f target;
    Vec3f offset = { 0, 20.f, 120.f };

    offset_rotated(target, sMarioCamState->pos, offset, sMarioCamState->faceAngle);
    approach_vec3f_asymptotic(sCutsceneVars[3].point, target, 0.1f, 0.1f, 0.1f);
}

/**
 * Keep Lakitu above the gas level.
 */
void cutscene_suffocation_stay_above_gas(struct Camera *c) {
    cutscene_goto_cvar_pos(c, 400.f, 0x2800, 0x200, 0);
    f32 gasLevel = find_poison_gas_level(sMarioCamState->pos[0], sMarioCamState->pos[2]);

    if (gasLevel != FLOOR_LOWER_LIMIT) {
        if ((gasLevel += 130.f) > c->pos[1]) {
            c->pos[1] = gasLevel;
        }
    }
}

/**
 * Quickly rotate around Mario.
 */
void cutscene_suffocation_rotate(struct Camera *c) {
    f32 dist;
    s16 pitch, yaw;

    vec3f_get_dist_and_angle(sMarioCamState->pos, c->pos, &dist, &pitch, &yaw);
    yaw += 0x100;
    vec3f_set_dist_and_angle(sMarioCamState->pos, c->pos, dist, pitch, yaw);
}

/**
 * Cutscene that plays when Mario dies from suffocation (ie due to HMC gas).
 */
void cutscene_suffocation(struct Camera *c) {
    cutscene_event(cutscene_death_stomach_start, c, 0, 0);
    cutscene_event(cutscene_suffocation_rotate, c, 0, -1);
    cutscene_event(cutscene_suffocation_stay_above_gas, c, 0, -1);
    cutscene_event(cutscene_suffocation_fly_away, c, 50, -1);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    set_handheld_shake(HAND_CAM_SHAKE_HIGH);
}

/**
 * cvar8 is Mario's position and faceAngle
 *
 * cvar9.point is gCutsceneFocus's position
 * cvar9.angle[1] is the yaw between Mario and the gCutsceneFocus
 */
void cutscene_dialog_start(struct Camera *c) {
    s16 yaw;

    cutscene_soften_music(c);
    set_time_stop_flags(TIME_STOP_ENABLED | TIME_STOP_DIALOG);

    store_info_star(c);

    // Store Mario's position and faceAngle
    sCutsceneVars[8].angle[0] = 0;
    vec3f_copy(sCutsceneVars[8].point, sMarioCamState->pos);
    sCutsceneVars[8].point[1] += 125.f;

    // Store gCutsceneFocus's position and yaw
    obj_sphere_center(gCutsceneFocus, &gCutsceneFocus->oPosVec, gCutsceneFocus->hitboxOffset, sCutsceneVars[9].point);
    sCutsceneVars[9].point[1] += gCutsceneFocus->hitboxRadius + 200.f;
    sCutsceneVars[9].angle[1] = calculate_yaw(sCutsceneVars[8].point, sCutsceneVars[9].point);

    yaw = calculate_yaw(sMarioCamState->pos, gLakituState.pos);
    if ((yaw - sCutsceneVars[9].angle[1]) & 0x8000) {
        sCutsceneVars[9].angle[1] -= 0x6000;
    } else {
        sCutsceneVars[9].angle[1] += 0x6000;
    }
}

/**
 * Move closer to Mario and the object, adjusting to their difference in height.
 * The camera's generally ends up looking over Mario's shoulder.
 */
void cutscene_dialog_move_mario_shoulder(struct Camera *c) {
    f32 dist;
    s16 pitch, yaw;
    Vec3f focus, pos;

    scale_along_line(focus, sCutsceneVars[9].point, sMarioCamState->pos, 0.7f);
    vec3f_get_dist_and_angle(c->pos, focus, &dist, &pitch, &yaw);
    pitch = calculate_pitch(c->pos, sCutsceneVars[9].point);
    vec3f_set_dist_and_angle(c->pos, pos, dist, pitch, yaw);

    focus[1] = focus[1] + (sCutsceneVars[9].point[1] - focus[1]) * 0.1f;
    approach_vec3f_asymptotic(c->focus, focus, 0.2f, 0.2f, 0.2f);

    vec3f_copy(pos, c->pos);

    // Set y pos to cvar8's y (top of focus object)
    pos[1] = sCutsceneVars[8].point[1];
    vec3f_get_dist_and_angle(sCutsceneVars[8].point, pos, &dist, &pitch, &yaw);
    approach_s16_asymptotic_bool(&yaw, sCutsceneVars[9].angle[1], 0x10);
    approach_f32_asymptotic_bool(&dist, 180.f, 0.05f);
    vec3f_set_dist_and_angle(sCutsceneVars[8].point, pos, dist, pitch, yaw);

    // Move up if Mario is below the focus object, down is Mario is above
    pos[1] = sCutsceneVars[8].point[1]
              + sins(calculate_pitch(sCutsceneVars[9].point, sCutsceneVars[8].point)) * 100.f;

    approach_f32_asymptotic_bool(&c->pos[1], pos[1], 0.05f);
    c->pos[0] = pos[0];
    c->pos[2] = pos[2];
}

/**
 * Create the dialog with sCutsceneDialogID
 */
void cutscene_dialog_create_dialog_box(struct Camera *c) {
    if (c->cutscene == CUTSCENE_RACE_DIALOG) {
        create_dialog_box_with_response(sCutsceneDialogID);
    } else {
        create_dialog_box(sCutsceneDialogID);
    }

    //! Unused. This may have been used before sCutsceneDialogResponse was implemented.
    sCutsceneVars[8].angle[0] = DIALOG_RESPONSE_NOT_DEFINED;
}

/**
 * Cutscene that plays when Mario talks to an object.
 */
void cutscene_dialog(struct Camera *c) {
    cutscene_event(cutscene_dialog_start, c, 0, 0);
    cutscene_event(cutscene_dialog_move_mario_shoulder, c, 0, -1);
    cutscene_event(cutscene_dialog_create_dialog_box, c, 10, 10);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;

    if (gDialogResponse != DIALOG_RESPONSE_NONE) {
        sCutsceneDialogResponse = gDialogResponse;
    }

    if ((get_dialog_id() == DIALOG_NONE) && (sCutsceneVars[8].angle[0] != 0)) {
        if (c->cutscene != CUTSCENE_RACE_DIALOG) {
            sCutsceneDialogResponse = DIALOG_RESPONSE_NOT_DEFINED;
        }

        gCutsceneTimer = CUTSCENE_LOOP;
        retrieve_info_star(c);
        transition_next_state(c, 15);
        cutscene_unsoften_music(c);
    }
}

/**
 * Ends the dialog cutscene.
 */
void cutscene_dialog_end(struct Camera *c) {
    c->cutscene = 0;
    clear_time_stop_flags(TIME_STOP_ENABLED | TIME_STOP_DIALOG);
}

/**
 * Soften the music, clear cvar0
 *
 * In this cutscene, cvar0.angle[0] is used as a state variable.
 */
void cutscene_read_message_start(struct Camera *c) {
    cutscene_soften_music(c);
    transition_next_state(c, 30);
    reset_pan_distance(c);
    store_info_star(c);

    sCutsceneVars[1].angle[0] = sCUpCameraPitch;
    sCutsceneVars[1].angle[1] = sModeOffsetYaw;
    sCUpCameraPitch = -0x830;
    sModeOffsetYaw = 0;
    sCutsceneVars[0].angle[0] = 0;
}

UNUSED static void unused_cam_to_mario(struct Camera *c) {
    Vec3s dir;

    vec3s_set(dir, 0, sMarioCamState->faceAngle[1], 0);
    offset_rotated_coords(c->pos, sMarioCamState->pos, dir, 0, 100.f, 190.f);
    offset_rotated_coords(c->focus, sMarioCamState->pos, dir, 0, 70.f, -20.f);
}

/**
 * Cutscene that plays when Mario is reading a message (a sign or message on the wall)
 */
void cutscene_read_message(struct Camera *c) {
    cutscene_event(cutscene_read_message_start, c, 0, 0);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;

    switch (sCutsceneVars[0].angle[0]) {
        // Do nothing until message is gone.
        case 0:
            if (get_dialog_id() != DIALOG_NONE) {
                sCutsceneVars[0].angle[0]++;
                set_time_stop_flags(TIME_STOP_ENABLED | TIME_STOP_DIALOG);
            }
            break;
        // Leave the dialog.
        case 1:
            move_mario_head_c_up(c);
            camera_mario_focus(c->focus, 125.f);
            camera_orbit(c, c->pos, c->focus, 250.f, sCUpCameraPitch, mario_yaw_in_camera(c) + sModeOffsetYaw + 0x8000);

            // This could cause softlocks. If a message starts one frame after another one closes, the
            // cutscene will never end.
            if (get_dialog_id() == DIALOG_NONE) {
                gCutsceneTimer = CUTSCENE_LOOP;
                retrieve_info_star(c);
                transition_next_state(c, 15);
                clear_time_stop_flags(TIME_STOP_ENABLED | TIME_STOP_DIALOG);
                // Retrieve previous state
                sCUpCameraPitch = sCutsceneVars[1].angle[0];
                sModeOffsetYaw = sCutsceneVars[1].angle[1];
                cutscene_unsoften_music(c);
            }
    }
}

/**
 * End the message cutscene.
 */
void cutscene_read_message_end(struct Camera *c) {
    c->cutscene = 0;
}

/**
 * Set cvars:
 * cvar7 is Mario's pos and angle
 * cvar6 is the focus offset
 * cvar5 is the position offset
 */
void cutscene_exit_succ_start(UNUSED struct Camera *c) {
    vec3f_copy(sCutsceneVars[7].point, sMarioCamState->pos);
    vec3s_copy(sCutsceneVars[7].angle, sMarioCamState->faceAngle);
    vec3f_set(sCutsceneVars[6].point, 6.f, 363.f, 543.f);
    vec3f_set(sCutsceneVars[5].point, 137.f, 226.f, 995.f);
}

void cutscene_non_painting_set_cam_pos(struct Camera *c) {
    f32 floorHeight;
    offset_rotated(c->pos, sCutsceneVars[7].point, sCutsceneVars[5].point, sCutsceneVars[7].angle);
    floorHeight = find_floor_height(c->pos[0], c->pos[1] + 1000.f, c->pos[2]);
    if (floorHeight != FLOOR_LOWER_LIMIT) {
        c->pos[1] = floorHeight + 125.f;
    }
}

void cutscene_non_painting_set_cam_focus(struct Camera *c) {
    offset_rotated(c->focus, sCutsceneVars[7].point, sCutsceneVars[6].point, sCutsceneVars[7].angle);
    c->focus[1] = c->pos[1] + (sMarioCamState->pos[1] - c->pos[1]) * 0.2f;
}

/**
 * Focus slightly left of Mario. Perhaps to keep the bowser painting in view?
 */
void cutscene_exit_bowser_succ_focus_left(UNUSED struct Camera *c) {
    approach_f32_asymptotic_bool(&sCutsceneVars[6].point[0], -24.f, 0.05f);
}

/**
 * Instead of focusing on the key, just start a pitch shake. Clever!
 * The shake lasts 32 frames.
 */
void cutscene_exit_bowser_key_toss_shake(struct Camera *c) {
    //! Unnecessary check.
    if (c->cutscene == CUTSCENE_EXIT_BOWSER_SUCC) {
        set_camera_pitch_shake(0x800, 0x40, 0x800);
    }
}

/**
 * Start a camera shake when Mario lands on the ground.
 */
void cutscene_exit_succ_shake_landing(UNUSED struct Camera *c) {
    set_environmental_camera_shake(SHAKE_ENV_EXPLOSION);
}

/**
 * Cutscene that plays when Mario beats bowser and exits the level.
 */
void cutscene_exit_bowser_succ(struct Camera *c) {
    cutscene_event(cutscene_exit_succ_start, c, 0, 0);
    cutscene_event(cutscene_non_painting_set_cam_pos, c, 0, -1);
    cutscene_event(cutscene_exit_bowser_succ_focus_left, c, 18, -1);
    cutscene_event(cutscene_non_painting_set_cam_focus, c, 0, -1);
    cutscene_event(cutscene_exit_bowser_key_toss_shake, c, 125, 125);
    cutscene_event(cutscene_exit_succ_shake_landing, c, 41, 41);
}

/**
 * End a non-painting exit cutscene. Used by BBH and bowser courses.
 */
void cutscene_non_painting_end(struct Camera *c) {
    c->cutscene = 0;

    c->mode = c->defMode;

    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    transition_next_state(c, 60);
    update_camera_yaw(c);
}

/**
 * Override the position offset.
 */
void cutscene_exit_non_painting_succ_override_cvar(UNUSED struct Camera *c) {
    vec3f_set(sCutsceneVars[5].point, 137.f, 246.f, 1115.f);
}

/**
 * Cutscene that plays when Mario collects a star and leaves a non-painting course, like HMC or BBH.
 */
void cutscene_exit_non_painting_succ(struct Camera *c) {
    cutscene_event(cutscene_exit_succ_start, c, 0, 0);
    cutscene_event(cutscene_exit_non_painting_succ_override_cvar, c, 0, 0);
    cutscene_event(cutscene_non_painting_set_cam_pos, c, 0, -1);
    cutscene_event(cutscene_exit_bowser_succ_focus_left, c, 18, -1);
    cutscene_event(cutscene_non_painting_set_cam_focus, c, 0, -1);
    cutscene_event(cutscene_exit_succ_shake_landing, c, 41, 41);
    update_camera_yaw(c);
}

/**
 * Set cvar7 to Mario's pos and faceAngle
 * Set cvar6 to the focus offset from Mario.
 * Set cvar5 to the position offset from Mario.
 */
void cutscene_non_painting_death_start(UNUSED struct Camera *c) {
    vec3f_copy(sCutsceneVars[7].point, sMarioCamState->pos);
    vec3s_copy(sCutsceneVars[7].angle, sMarioCamState->faceAngle);
    vec3f_set(sCutsceneVars[6].point, -42.f, 350.f, 727.f);
    vec3f_set(sCutsceneVars[5].point, 107.f, 246.f, 1307.f);
}

/**
 * Cutscene played when Mario dies in a non-painting course, like HMC or BBH.
 */
void cutscene_non_painting_death(struct Camera *c) {
    cutscene_event(cutscene_non_painting_death_start, c, 0, 0);
    cutscene_event(cutscene_non_painting_set_cam_pos, c, 0, -1);
    cutscene_event(cutscene_non_painting_set_cam_focus, c, 0, -1);
}

/**
 * Set cvars:
 * cvar3 is an offset applied to the camera's rotation around Mario. It starts at 0x1200
 * cvar 1 is more complicated:
 *      First the yaw from Mario to the camera is calculated. cvar1 is the high byte of the difference
 *      between that yaw and Mario's faceAngle plus 0x1200. The reason for taking the high byte is
 *      because cvar1 rotates until is reaches 0, so it's important that it's a multiple of 0x100.
 */
void cutscene_cap_switch_press_start(struct Camera *c) {
    store_info_star(c);
    s16 yaw = calculate_yaw(sMarioCamState->pos, c->pos);
    sCutsceneVars[3].angle[1] = 0x1200;
    // Basically the amount of rotation to get from behind Mario to in front of Mario
    sCutsceneVars[1].angle[1] = (yaw - (sMarioCamState->faceAngle[1] + sCutsceneVars[3].angle[1])) & 0xFF00;
}

/**
 * Rotate around Mario. As each cvar stops updating, the rotation slows until the camera ends up in
 * front of Mario.
 */
void cutscene_cap_switch_press_rotate_around_mario(struct Camera *c) {
    f32 dist;
    s16 pitch, yaw;

    vec3f_get_dist_and_angle(sMarioCamState->pos, c->pos, &dist, &pitch, &yaw);

    // cvar3 wraps around until it reaches 0x1000
    if (sCutsceneVars[3].angle[1] != 0x1000) {
        sCutsceneVars[3].angle[1] += 0x100;
    }

    // cvar1 wraps until 0
    if (sCutsceneVars[1].angle[1] != 0) {
        sCutsceneVars[1].angle[1] += 0x100;
    }

    yaw = sMarioCamState->faceAngle[1] + sCutsceneVars[3].angle[1] + sCutsceneVars[1].angle[1];
    vec3f_set_dist_and_angle(sMarioCamState->pos, c->pos, dist, pitch, yaw);
}

/**
 * Move the camera slightly downwards.
 */
void cutscene_cap_switch_press_lower_cam(struct Camera *c) {
    rotate_and_move_vec3f(c->pos, sMarioCamState->pos, 0, -0x20, 0);
}

/**
 * Move the camera closer to Mario.
 */
void cutscene_cap_switch_press_approach_mario(struct Camera *c) {
    s16 pitch, yaw;
    f32 dist;

    vec3f_get_dist_and_angle(sMarioCamState->pos, c->pos, &dist, &pitch, &yaw);
    approach_f32_asymptotic_bool(&dist, 195.f, 0.2f);
    approach_s16_asymptotic_bool(&pitch, 0, 0x10);
    vec3f_set_dist_and_angle(sMarioCamState->pos, c->pos, dist, pitch, yaw);

    approach_f32_asymptotic_bool(&c->focus[0], sMarioCamState->pos[0], 0.1f);
    approach_f32_asymptotic_bool(&c->focus[1], sMarioCamState->pos[1] + 110.f, 0.1f);
    approach_f32_asymptotic_bool(&c->focus[2], sMarioCamState->pos[2], 0.1f);
}

/**
 * Pan the camera left so that Mario is on the right side of the screen when the camera stops spinning.
 */
void cutscene_cap_switch_press_pan_left(struct Camera *c) {
    vec3f_copy(c->focus, sMarioCamState->pos);
    c->focus[1] += 110.f;
    camera_approach_s16_symmetric_bool(&sCutsceneVars[0].angle[1], 0x800, 0x20);
    pan_camera(c, sCutsceneVars[0].angle[0], sCutsceneVars[0].angle[1]);
}

/**
 * Create a dialog box with the cap switch's text.
 */
void cutscene_cap_switch_press_create_dialog(UNUSED struct Camera *c) {
    create_dialog_box_with_response(gCutsceneFocus->oBehParams2ndByte + DIALOG_010);
}

static UNUSED void unused_cap_switch_retrieve_info(struct Camera *c) {
    retrieve_info_star(c);
    transition_next_state(c, 30);
}

/**
 * Cutscene that plays when Mario presses a cap switch.
 */
void cutscene_cap_switch_press(struct Camera *c) {
    f32 dist;
    s16 pitch, yaw;

    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;

    cutscene_event(cutscene_cap_switch_press_start, c, 0, 0);
    cutscene_event(cutscene_cap_switch_press_approach_mario, c, 0, 30);
    cutscene_event(cutscene_cap_switch_press_pan_left, c, 0, -1);
    cutscene_event(cutscene_cap_switch_press_rotate_around_mario, c, 30, -1);
    cutscene_event(cutscene_cap_switch_press_lower_cam, c, 10, 70);
    cutscene_event(cutscene_cap_switch_press_create_dialog, c, 10, 10);
    vec3f_get_dist_and_angle(sMarioCamState->pos, c->pos, &dist, &pitch, &yaw);

    if (gDialogResponse != DIALOG_RESPONSE_NONE) {
        sCutsceneVars[4].angle[0] = gDialogResponse;
    }

    if ((get_dialog_id() == DIALOG_NONE) && (sCutsceneVars[4].angle[0] != 0)) {
        sCutsceneDialogResponse = sCutsceneVars[4].angle[0];
        if (sCutsceneVars[4].angle[0] == 1) {
            cap_switch_save(gCutsceneFocus->oBehParams2ndByte);
        }
        stop_cutscene_and_retrieve_stored_info(c);
        transition_next_state(c, 30);
    }
}

/**
 * Sets cvars:
 * cvar0 is the camera's position
 * cvar1 is the camera's focus
 * cvar2 is the goal position
 * cvar3 is the goal focus
 */
void cutscene_unlock_key_door_start(struct Camera *c) {
    Vec3f posOff, focusOff;

    vec3f_copy(sCutsceneVars[0].point, c->pos);
    vec3f_copy(sCutsceneVars[1].point, c->focus);
    vec3f_set(posOff, -206.f, 108.f, 234.f);
    vec3f_set(focusOff, 48.f, 104.f, -193.f);
    offset_rotated(sCutsceneVars[2].point, sMarioCamState->pos, posOff, sMarioCamState->faceAngle);
    offset_rotated(sCutsceneVars[3].point, sMarioCamState->pos, focusOff, sMarioCamState->faceAngle);
}

/**
 * Move the camera to the cvars position and focus, closer to Mario.
 * Gives a better view of the key.
 */
void cutscene_unlock_key_door_approach_mario(struct Camera *c) {
    approach_vec3f_asymptotic(c->pos, sCutsceneVars[2].point, 0.1f, 0.1f, 0.1f);
    approach_vec3f_asymptotic(c->focus, sCutsceneVars[3].point, 0.1f, 0.1f, 0.1f);
}

/**
 * Move the camera focus up a bit, focusing on the key in the lock.
 */
void cutscene_unlock_key_door_focus_lock(UNUSED struct Camera *c) {
    approach_f32_asymptotic_bool(&sCutsceneVars[3].point[1], sMarioCamState->pos[1] + 140.f, 0.07f);
}

void cutscene_unlock_key_door_stub(UNUSED struct Camera *c) {
}

/**
 * Move back to the previous pos and focus, stored in cvar0 and cvar1.
 */
void cutscene_unlock_key_door_fly_back(struct Camera *c) {
    approach_vec3f_asymptotic(c->pos, sCutsceneVars[0].point, 0.1f, 0.1f, 0.1f);
    approach_vec3f_asymptotic(c->focus, sCutsceneVars[1].point, 0.1f, 0.1f, 0.1f);
}

/**
 * Shake the camera's fov when the key is put in the lock.
 */
void cutscene_unlock_key_door_fov_shake(UNUSED struct Camera *c) {
    cutscene_set_fov_shake_preset(1);
}

/**
 * Cutscene that plays when Mario unlocks a key door.
 */
void cutscene_unlock_key_door(UNUSED struct Camera *c) {
    cutscene_event(cutscene_unlock_key_door_start, c, 0, 0);
    cutscene_event(cutscene_unlock_key_door_approach_mario, c, 0, 123);
    cutscene_event(cutscene_unlock_key_door_fly_back, c, 124, -1);
    cutscene_event(cutscene_unlock_key_door_fov_shake, c, 79, 79);
    cutscene_event(cutscene_unlock_key_door_focus_lock, c, 70, 110);
    cutscene_event(cutscene_unlock_key_door_stub, c, 112, 112);
}

/**
 * Move the camera along `positionSpline` and point its focus at the corresponding point along
 * `focusSpline`. sCutsceneSplineSegmentProgress is updated after pos and focus are calculated.
 */
s32 intro_peach_move_camera_start_to_pipe(struct Camera *c, struct CutsceneSplinePoint positionSpline[],
                  struct CutsceneSplinePoint focusSpline[]) {
    Vec3f offset;
    s32 focusReturn = 0;

    /**
     * The position spline's speed parameters are all 0, so sCutsceneSplineSegmentProgress doesn't get
     * updated. Otherwise position would move two frames ahead, and c->focus would always be one frame
     * further along the spline than c->pos.
     */
    move_point_along_spline(c->pos, positionSpline, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
    focusReturn = move_point_along_spline(c->focus, focusSpline, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);

    // The two splines used by this function are reflected in the horizontal plane for some reason,
    // so they are rotated every frame. Why do this, Nintendo?
    rotate_in_xz(c->focus, c->focus, DEGREES(-180));
    rotate_in_xz(c->pos, c->pos, DEGREES(-180));

    vec3f_set(offset, -1328.f, 260.f, 4664.f);
    vec3f_add(c->focus, offset);
    vec3f_add(c->pos, offset);

    return focusReturn;
}

/**
 * Create a dialog box with the letter text
 */
void peach_letter_text(UNUSED struct Camera *c) {
    create_dialog_box(DIALOG_020);
}

#ifndef VERSION_JP
void play_sound_peach_reading_letter(UNUSED struct Camera *c) {
    play_sound(SOUND_PEACH_DEAR_MARIO, gGlobalSoundSource);
}
#endif

/**
 * Move the camera from peach reading the letter all the way to Mario's warp pipe. Follow the
 * sIntroStartToPipe splines.
 */
void cutscene_intro_peach_start_to_pipe_spline(struct Camera *c) {
    if (intro_peach_move_camera_start_to_pipe(c, sIntroStartToPipePosition, sIntroStartToPipeFocus) != 0) {
        gCameraMovementFlags &= ~CAM_MOVE_C_UP_MODE;
        gCutsceneTimer = CUTSCENE_LOOP;
    }
}

/**
 * Loop the cutscene until Mario exits the dialog.
 */
void cutscene_intro_peach_dialog(struct Camera *c) {
    if (get_dialog_id() == DIALOG_NONE) {
        vec3f_copy(gLakituState.goalPos, c->pos);
        vec3f_copy(gLakituState.goalFocus, c->focus);
        sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
        gCutsceneTimer = CUTSCENE_STOP;
        c->cutscene = 0;
    }
}

void cutscene_intro_peach_follow_pipe_spline(struct Camera *c) {
    move_point_along_spline(c->pos, sIntroPipeToDialogPosition, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
    move_point_along_spline(c->focus, sIntroPipeToDialogFocus, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
}

void cutscene_intro_peach_clear_cutscene_status(UNUSED struct Camera *c) {
    sMarioCamState->cameraEvent = CAM_EVENT_NONE;
}

/**
 * Set fov to 8 degrees, then zoom out to 30.
 */
void cutscene_intro_peach_zoom_fov(UNUSED struct Camera *c) {
    sFOVState.fov = 8.f;
    set_fov_function(CAM_FOV_ZOOM_30);
}

/**
 * Reset the spline progress, turn on handheld shake.
 */
void cutscene_intro_peach_reset_spline(UNUSED struct Camera *c) {
    sCutsceneSplineSegment = 0;
    sCutsceneSplineSegmentProgress = 0.1f;
    //! @bug since this event is only called for one frame, this handheld shake is turned off on the
    //! next frame.
    set_handheld_shake(HAND_CAM_SHAKE_HIGH);
}

/**
 * Turn off handheld shake. This was likely written before handheld shake was changed to turn off every
 * frame, as it's the only instance of HAND_CAM_SHAKE_OFF.
 */
void cutscene_intro_peach_handheld_shake_off(UNUSED struct Camera *c) {
    set_handheld_shake(HAND_CAM_SHAKE_OFF);
}

void intro_pipe_exit_text(UNUSED struct Camera *c) {
    create_dialog_box(DIALOG_033);
}

void play_sound_intro_turn_on_hud(UNUSED struct Camera *c) {
    play_sound_rbutton_changed();
}

/**
 * Fly to the pipe. Near the end, the camera jumps to Lakitu's position and the hud turns on.
 */
void cutscene_intro_peach_fly_to_pipe(struct Camera *c) {
    cutscene_event(play_sound_intro_turn_on_hud, c, 818, 818);
    cutscene_spawn_obj(6, 1);
    cutscene_event(cutscene_intro_peach_start_flying_music, c, 0, 0);
    cutscene_event(cutscene_intro_peach_start_to_pipe_spline, c, 0, -1);
    cutscene_event(cutscene_intro_peach_clear_cutscene_status, c, 717, 717);
    clamp_pitch(c->pos, c->focus, 0x3B00, -0x3B00);
    sCutsceneVars[1].point[1] = 400.f;
}

/**
 * Lakitu flies around the warp pipe, then Mario jumps out.
 */
void cutscene_intro_peach_mario_appears(struct Camera *c) {
    sMarioCamState->cameraEvent = 0;
    cutscene_event(cutscene_intro_peach_reset_spline, c, 0, 0);
    cutscene_event(cutscene_intro_peach_follow_pipe_spline, c, 0, -1);
    cutscene_event(cutscene_intro_peach_handheld_shake_off, c, 70, 70);
    cutscene_event(intro_pipe_exit_text, c, 250, 250);

    f32 floorHeight = find_floor_height(sMarioCamState->pos[0], sMarioCamState->pos[1] + 10.f, sMarioCamState->pos[2]);
    approach_f32_asymptotic_bool(&sCutsceneVars[1].point[1], 80.f + floorHeight +
                                 (sMarioCamState->pos[1] - floorHeight) * 1.1f, 0.4f);

    // Make the camera look up as Mario jumps out of the pipe
    if (c->focus[1] < sCutsceneVars[1].point[1]) {
        c->focus[1] = sCutsceneVars[1].point[1];
    }

}

/**
 * Reset the fov. This gives the effect of peach zooming out as she fades.
 */
void cutscene_intro_peach_reset_fov(UNUSED struct Camera *c) {
    set_fov_function(CAM_FOV_DEFAULT);
}

/**
 * Peach reads the letter to Mario.
 */
void cutscene_intro_peach_letter(struct Camera *c) {
    cutscene_spawn_obj(CUTSCENE_OBJ_BEGINNING_PEACH, 0);
    cutscene_event(cutscene_intro_peach_zoom_fov, c, 0, 0);
    cutscene_event(cutscene_intro_peach_start_letter_music, c, 65, 65);
    cutscene_event(cutscene_intro_peach_start_to_pipe_spline, c, 0, 0);
    cutscene_event(peach_letter_text, c, 65, 65);
#ifndef VERSION_JP
    cutscene_event(play_sound_peach_reading_letter, c, 83, 83);
#endif

    if ((gCutsceneTimer > 120) && (get_dialog_id() == DIALOG_NONE)) {
        // Start the next scene
        gCutsceneTimer = CUTSCENE_LOOP;
    }

    clamp_pitch(c->pos, c->focus, 0x3B00, -0x3B00);
}

/**
 * Reset the spline progress.
 */
void cutscene_end_waving_start(UNUSED struct Camera *c) {
    cutscene_reset_spline();
}

// 3rd part of data
struct CutsceneSplinePoint gIntroLakituStartToPipeFocus[] = {
    { 0, 32, { 58, -250, 346 } },    { 1, 50, { -159, -382, 224 } }, { 2, 37, { 0, -277, 237 } },
    { 3, 15, { 1, -44, 245 } },      { 4, 35, { 0, -89, 228 } },     { 5, 15, { 28, 3, 259 } },
    { 6, 25, { -38, -201, 371 } },   { 7, 20, { -642, 118, 652 } },  { 8, 25, { 103, -90, 861 } },
    { 9, 25, { 294, 145, 579 } },    { 10, 30, { 220, -42, 500 } },  { 11, 20, { 10, -134, 200 } },
    { 12, 20, { -143, -145, 351 } }, { 13, 14, { -256, -65, 528 } }, { 14, 20, { -251, -52, 459 } },
    { 15, 25, { -382, 520, 395 } },  { 16, 25, { -341, 240, 653 } }, { 17, 5, { -262, 700, 143 } },
    { 18, 15, { -760, 32, 27 } },    { 19, 20, { -756, -6, -26 } },  { 20, 20, { -613, 5, 424 } },
    { 21, 20, { -22, -100, 312 } },  { 22, 25, { 212, 80, 61 } },    { 23, 20, { 230, -28, 230 } },
    { 24, 35, { -83, -51, 303 } },   { 25, 17, { 126, 90, 640 } },   { 26, 9, { 158, 95, 763 } },
    { 27, 8, { 113, -25, 1033 } },   { 28, 20, { 57, -53, 1291 } },  { 29, 15, { 73, -34, 1350 } },
    { 30, 7, { 0, 96, 1400 } },      { 31, 8, { -59, 269, 1450 } },  { 32, 15, { 57, 1705, 1500 } },
    { 0, 15, { -227, 511, 1550 } },  { -1, 15, { -227, 511, 1600 } }
};

struct CutsceneSplinePoint gIntroLakituStartToPipeOffsetFromCamera[] = {
    { 0, 0, { -46, 87, -15 } },   { 1, 0, { -38, 91, -11 } },  { 2, 0, { -31, 93, -13 } },
    { 3, 0, { -50, 84, -16 } },   { 4, 0, { -52, 83, -17 } },  { 5, 0, { -10, 99, 3 } },
    { 6, 0, { -54, 83, -10 } },   { 7, 0, { -31, 85, -40 } },  { 8, 0, { -34, 91, 19 } },
    { 9, 0, { -9, 95, 28 } },     { 10, 0, { 17, 72, 66 } },   { 11, 0, { 88, -7, 45 } },
    { 12, 0, { 96, -6, -26 } },   { 13, 0, { 56, -1, -82 } },  { 14, 0, { 40, 65, -63 } },
    { 15, 0, { -26, -3, -96 } },  { 16, 0, { 92, 82, 19 } },   { 17, 0, { 92, 32, 19 } },
    { 18, 0, { 92, 32, 19 } },    { 19, 0, { 92, 102, 19 } },  { 20, 0, { -69, 59, -70 } },
    { 21, 0, { -77, 109, -61 } }, { 22, 0, { -87, 59, -46 } }, { 23, 0, { -99, -3, 11 } },
    { 24, 0, { -99, -11, 5 } },   { 25, 0, { -97, -6, 19 } },  { 26, 0, { -97, 22, -7 } },
    { 27, 0, { -98, -11, -13 } }, { 28, 0, { -97, -11, 19 } }, { 29, 0, { -91, -11, 38 } },
    { 30, 0, { -76, -11, 63 } },  { 31, 0, { -13, 33, 93 } },  { 32, 0, { 51, -11, 84 } },
    { 33, 0, { 51, -11, 84 } },   { -1, 0, { 51, -11, 84 } }
};

struct CutsceneSplinePoint gEndWavingPos[] = {
    { 0, 0, { -5, 975, -917 } },    { 0, 0, { -5, 975, -917 } },    { 0, 0, { -5, 975, -917 } },
    { 0, 0, { -76, 1067, 742 } },   { 0, 0, { -105, 1576, 3240 } }, { 0, 0, { -177, 1709, 5586 } },
    { 0, 0, { -177, 1709, 5586 } }, { 0, 0, { -177, 1709, 5586 } }, { 0, 0, { -177, 1709, 5586 } }
};

struct CutsceneSplinePoint gEndWavingFocus[] = {
    { 0, 50, { 18, 1013, -1415 } }, { 0, 100, { 17, 1037, -1412 } }, { 0, 100, { 16, 1061, -1408 } },
    { 0, 100, { -54, 1053, 243 } }, { 0, 100, { -84, 1575, 2740 } }, { 0, 50, { -156, 1718, 5086 } },
    { 0, 0, { -156, 1718, 5086 } }, { 0, 0, { -156, 1718, 5086 } },  { 0, 0, { -156, 1718, 5086 } }
};

void cutscene_end_waving(struct Camera *c) {
    cutscene_event(cutscene_end_waving_start, c, 0, 0);
    move_point_along_spline(c->pos, gEndWavingPos, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
    move_point_along_spline(c->focus, gEndWavingFocus, &sCutsceneSplineSegment, &sCutsceneSplineSegmentProgress);
    cutscene_spawn_obj(CUTSCENE_OBJ_BEGINNING_LAKITU, 120);
}

void cutscene_credits(struct Camera *c) {
    const struct CreditsCameraPoint *path = gCurrCreditsEntry->cameraPath;
    s32 last = gCurrCreditsEntry->cameraPointCount - 1;
    if (gCutsceneTimer == 0) cutscene_reset_spline();

    s32 segment = sCutsceneSplineSegment;
    f32 progress = sCutsceneSplineSegmentProgress;
    f32 weights[4];
    cubic_spline_weights(progress, weights);
    vec3_zero(c->pos);
    vec3_zero(c->focus);
    for (s32 i = 0; i < 4; i++) {
        // Repeat the endpoints so the camera eases into and out of the shot.
        const struct CreditsCameraPoint *key = &path[CLAMP(segment + i - 1, 0, last)];
        for (s32 axis = 0; axis < 3; axis++) {
            c->pos[axis] += weights[i] * key->pos[axis];
            c->focus[axis] += weights[i] * key->focus[axis];
        }
    }
    u8 nextFrames = segment < last ? path[segment + 1].frames : 0;
    progress += spline_progress_step(progress, path[segment].frames, nextFrames);
    if (progress >= 1.f && segment < last) {
        sCutsceneSplineSegment++;
        progress -= 1.f;
    }
    sCutsceneSplineSegmentProgress = progress;
    player2_rotate_cam(c, -0x2000, 0x2000, -0x4000, 0x4000);
}

/**
 * Set the camera pos relative to Mario.
 */
void cutscene_sliding_doors_open_start(struct Camera *c) {
    f32 dist;
    s16 pitch, yaw;

    vec3f_get_dist_and_angle(sMarioCamState->pos, c->pos, &dist, &pitch, &yaw);

    // If the camera is too close, warp it backwards set it to a better angle.
    if (dist < 500.f) {
        dist = 500.f;
        yaw = sMarioCamState->faceAngle[1] + 0x8800;
        pitch = 0x800;
    }

    vec3f_set_dist_and_angle(sMarioCamState->pos, c->pos, dist, pitch, yaw);
}

/**
 * cvar1: Mario's position
 * cvar0.angle: Mario's angle
 * cvar0.point: offset from Mario
 */
void cutscene_sliding_doors_open_set_cvars(UNUSED struct Camera *c) {
    vec3f_copy(sCutsceneVars[1].point, sMarioCamState->pos);
    vec3s_copy(sCutsceneVars[0].angle, sMarioCamState->faceAngle);
    vec3f_set(sCutsceneVars[0].point, 80.f, 325.f, 200.f);
}

/**
 * Decrease the cvar0 y offset to 75, which would simulate Lakitu flying under the doorway.
 * However, the initial y offset is too high for Lakitu to reach 75 in time.
 */
void cutscene_sliding_doors_go_under_doorway(UNUSED struct Camera *c) {
    camera_approach_f32_symmetric_bool(&sCutsceneVars[0].point[1], 75.f, 10.f);
}

/**
 * Approach a y offset of 125 again.
 */
void cutscene_sliding_doors_fly_back_up(UNUSED struct Camera *c) {
    camera_approach_f32_symmetric_bool(&sCutsceneVars[0].point[1], 125.f, 10.f);
}

/**
 * Follow Mario through the door, by approaching cvar1.point.
 */
void cutscene_sliding_doors_follow_mario(struct Camera *c) {
    Vec3f pos;
    vec3f_copy(pos, c->pos);

    // Update cvar1 with Mario's position (the y value doesn't change)
    sCutsceneVars[1].point[0] = sMarioCamState->pos[0];
    sCutsceneVars[1].point[2] = sMarioCamState->pos[2];

    // Decrease cvar0's offsets, moving the camera behind Mario at his eye height.
    approach_f32_asymptotic_bool(&sCutsceneVars[0].point[0], 0, 0.1f);
    camera_approach_f32_symmetric_bool(&sCutsceneVars[0].point[2], 125.f, 50.f);
    // Update cvar0's angle
    approach_vec3s_asymptotic(sCutsceneVars[0].angle, sMarioCamState->faceAngle, 16, 16, 16);

    // Apply the offset to the camera's position
    offset_rotated(pos, sCutsceneVars[1].point, sCutsceneVars[0].point, sCutsceneVars[0].angle);
    approach_vec3f_asymptotic(c->pos, pos, 0.15f, 0.05f, 0.15f);

    // Focus on Mario's eye height
    obj_offset_up(gMarioObject, c->focus, sMarioCamState->pos, 125.f);
}

/**
 * Plays when Mario opens the sliding doors.
 * Note: the star door unlocking event is not a cutscene, it's handled by Mario separately.
 */
void cutscene_sliding_doors_open(struct Camera *c) {
    reset_pan_distance(c);
    cutscene_event(cutscene_sliding_doors_open_start, c, 0, 8);
    cutscene_event(cutscene_sliding_doors_open_set_cvars, c, 8, 8);
    cutscene_event(cutscene_sliding_doors_go_under_doorway, c, 8, 28);
    cutscene_event(cutscene_sliding_doors_fly_back_up, c, 29, -1);
    cutscene_event(cutscene_sliding_doors_follow_mario, c, 8, -1);
}

/**
 * Ends the double door cutscene.
 */
void cutscene_double_doors_end(struct Camera *c) {
    c->mode = c->defMode;
    c->cutscene = 0;
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
}

void cutscene_enter_painting_stub(UNUSED struct Camera *c) {
}

/**
 * Plays when Mario enters a painting. The camera flies up to the painting's center, then it slowly
 * zooms in until the star select screen appears.
 */
void cutscene_enter_painting(struct Camera *c) {
    struct Surface *floor, *highFloor;
    Vec3f paintingPos, focus, focusOffset;
    Vec3s paintingAngle;
    f32 floorHeight;

    cutscene_event(cutscene_enter_painting_stub, c, 0, 0);
    // Zoom in
    set_fov_function(CAM_FOV_APP_20);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;

    if (gRipplingPainting != NULL) {
        paintingAngle[0] = 0;
        paintingAngle[1] = (s32)((gRipplingPainting->yaw / 360.f) * 65536.f); // convert degrees to IAU
        paintingAngle[2] = 0;

        focusOffset[0] = gRipplingPainting->size / 2;
        focusOffset[1] = focusOffset[0];
        focusOffset[2] = 0;

        paintingPos[0] = gRipplingPainting->posX;
        paintingPos[1] = gRipplingPainting->posY;
        paintingPos[2] = gRipplingPainting->posZ;

        offset_rotated(focus, paintingPos, focusOffset, paintingAngle);
        approach_vec3f_asymptotic(c->focus, focus, 0.1f, 0.1f, 0.1f);
        focusOffset[2] = -(((gRipplingPainting->size * 1000.f) / 2) / 307.f);
        offset_rotated(focus, paintingPos, focusOffset, paintingAngle);
        floorHeight = find_floor(focus[0], focus[1] + 500.f, focus[2], &highFloor) + 125.f;

        if (focus[1] < floorHeight) {
            focus[1] = floorHeight;
        }

        if (c->cutscene == CUTSCENE_ENTER_PAINTING) {
            approach_vec3f_asymptotic(c->pos, focus, 0.2f, 0.1f, 0.2f);
        } else {
            approach_vec3f_asymptotic(c->pos, focus, 0.9f, 0.9f, 0.9f);
        }

        find_floor(sMarioCamState->pos[0], sMarioCamState->pos[1] + 50.f, sMarioCamState->pos[2], &floor);

        if (floor == NULL || floor->type < SURFACE_PAINTING_WOBBLE_A6 || floor->type > SURFACE_PAINTING_WARP_F9) {
            c->cutscene = 0;
            gCutsceneTimer = CUTSCENE_STOP;
            sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
        }
    }
    c->mode = CAMERA_MODE_CLOSE;
}

/**
 * Warp the camera to Mario, then use his faceAngle to calculate the right relative position.
 *
 * cvar0.point is Mario's position
 * cvar0.angle is Mario's faceAngle
 *
 * cvar1 is the camera's position relative to Mario
 * cvar2 is the camera's focus relative to Mario
 */
void cutscene_exit_painting_start(struct Camera *c) {
    f32 floorHeight;

    vec3f_set(sCutsceneVars[2].point, 258.f, -352.f, 1189.f);
    vec3f_set(sCutsceneVars[1].point, 65.f, -155.f, 444.f);

    vec3f_copy(sCutsceneVars[0].point, sMarioCamState->pos);
    sCutsceneVars[0].angle[0] = 0;
    sCutsceneVars[0].angle[1] = sMarioCamState->faceAngle[1];
    sCutsceneVars[0].angle[2] = 0;
    offset_rotated(c->focus, sCutsceneVars[0].point, sCutsceneVars[1].point, sCutsceneVars[0].angle);
    offset_rotated(c->pos, sCutsceneVars[0].point, sCutsceneVars[2].point, sCutsceneVars[0].angle);
    floorHeight = find_floor_height(c->pos[0], c->pos[1] + 10.f, c->pos[2]);

    if (floorHeight != FLOOR_LOWER_LIMIT) {
        if (c->pos[1] < (floorHeight += 60.f)) {
            c->pos[1] = floorHeight;
        }
    }
}

/**
 * Decrease cvar2's x and z offset, moving closer to Mario.
 */
void cutscene_exit_painting_move_to_mario(struct Camera *c) {
    Vec3f pos;

    //! Tricky math: Since offset_rotated() flips Z offsets, you'd expect a positive Z offset to move
    //! the camera into the wall. However, Mario's faceAngle always points into the painting, so a
    //! positive Z offset moves the camera "behind" Mario, away from the painting.
    //!
    //! In the success cutscene, when Mario jumps out face-first, only his gfx angle is updated. His
    //! actual face angle isn't updated until after the cutscene.
    approach_f32_asymptotic_bool(&sCutsceneVars[2].point[0], 178.f, 0.05f);
    approach_f32_asymptotic_bool(&sCutsceneVars[2].point[2], 889.f, 0.05f);
    offset_rotated(pos, sCutsceneVars[0].point, sCutsceneVars[2].point, sCutsceneVars[0].angle);
    c->pos[0] = pos[0];
    c->pos[2] = pos[2];
}

/**
 * Move the camera down to the floor Mario lands on.
 */
void cutscene_exit_painting_move_to_floor(struct Camera *c) {
    struct Surface *floor;
    Vec3f floorHeight;

    vec3f_copy(floorHeight, sMarioCamState->pos);
    floorHeight[1] = find_floor(sMarioCamState->pos[0], sMarioCamState->pos[1] + 10.f, sMarioCamState->pos[2], &floor);

    if (floor != NULL) {
        floorHeight[1] = floorHeight[1] + (sMarioCamState->pos[1] - floorHeight[1]) * 0.7f + 125.f;
        approach_vec3f_asymptotic(c->focus, floorHeight, 0.2f, 0.2f, 0.2f);

        if (floorHeight[1] < c->pos[1]) {
            approach_f32_asymptotic_bool(&c->pos[1], floorHeight[1], 0.05f);
        }
    }
}

/**
 * Cutscene played when Mario leaves a painting, either due to death or collecting a star.
 */
void cutscene_exit_painting(struct Camera *c) {
    cutscene_event(cutscene_exit_painting_start, c, 0, 0);
    cutscene_event(cutscene_exit_painting_move_to_mario, c, 5, -1);
    cutscene_event(cutscene_exit_painting_move_to_floor, c, 5, -1);

    update_camera_yaw(c);
}

/**
 * Give control back to the player.
 */
void cutscene_exit_painting_end(struct Camera *c) {
    c->mode = c->defMode;
    c->cutscene = CUTSCENE_NONE;
    gCutsceneTimer = CUTSCENE_STOP;
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    sStatusFlags &= ~CAM_FLAG_BLOCK_SMOOTH_MOVEMENT;
    update_camera_yaw(c);
}

/**
 * End the cutscene, starting cannon mode.
 */
void cutscene_enter_cannon_end(struct Camera *c) {
    sStatusFlags &= ~CAM_FLAG_SMOOTH_MOVEMENT;
    sStatusFlags |= CAM_FLAG_BLOCK_SMOOTH_MOVEMENT;
    c->mode = CAMERA_MODE_INSIDE_CANNON;
    c->cutscene = CUTSCENE_NONE;
    sCannonYOffset = 800.f;
}

/**
 * Rotate around the cannon as it rises out of the hole.
 */
void cutscene_enter_cannon_raise(struct Camera *c) {
    struct Object *obj;
    f32 floorHeight;
    Vec3f cannonFocus;
    Vec3s cannonAngle;

    // Shake the camera when the cannon is fully raised
    cutscene_event(cutscene_shake_explosion, c, 70, 70);
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    camera_approach_s16_symmetric_bool(&sCutsceneVars[1].angle[0], 0, 0x80);
    camera_approach_s16_symmetric_bool(&sCutsceneVars[2].angle[0], 0, 0x80);
    // Move the camera around the cannon, gradually rotating and moving closer
    vec3f_set_dist_and_angle(sCutsceneVars[0].point, c->pos, sCutsceneVars[1].point[2], sCutsceneVars[1].angle[0],
                             sCutsceneVars[1].angle[1]);
    sCutsceneVars[1].point[2] = approach_f32(sCutsceneVars[1].point[2], 400.f, 5.f, 5.f);
    sCutsceneVars[1].angle[1] += 0x40;
    sCutsceneVars[3].point[1] += 2.f;
    c->pos[1] += sCutsceneVars[3].point[1];

    if ((obj = sMarioCamState->usedObj) != NULL) {
        sCutsceneVars[0].point[1] = obj->oPosY;
        cannonAngle[0] = obj->oMoveAnglePitch;
        cannonAngle[1] = obj->oMoveAngleYaw;
        cannonAngle[2] = obj->oMoveAngleRoll;
        c->focus[0] = obj->oPosX;
        c->focus[1] = obj->oPosY;
        c->focus[2] = obj->oPosZ;
        cannonFocus[0] = 0.f;
        cannonFocus[1] = 100.f;
        cannonFocus[2] = 0.f;
        offset_rotated(c->focus, c->focus, cannonFocus, cannonAngle);
    }

    floorHeight = find_floor_height(c->pos[0], c->pos[1] + 500.f, c->pos[2]) + 100.f;

    if (c->pos[1] < floorHeight) {
        c->pos[1] = floorHeight;
    }
}

/**
 * Start the cannon entering cutscene
 */
void cutscene_enter_cannon_start(struct Camera *c) {
    struct Object *obj;

    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    sMarioCamState->cameraEvent = 0;

    // Store the cannon's position and angle in cvar0
    if ((obj = sMarioCamState->usedObj) != NULL) {
        sCutsceneVars[0].point[0] = obj->oPosX;
        sCutsceneVars[0].point[1] = obj->oPosY;
        sCutsceneVars[0].point[2] = obj->oPosZ;
        sCutsceneVars[0].angle[0] = obj->oMoveAnglePitch;
        sCutsceneVars[0].angle[1] = obj->oMoveAngleYaw;
        sCutsceneVars[0].angle[2] = obj->oMoveAngleRoll;
    }

    // Store the camera's polar offset from the cannon in cvar1
    vec3f_get_dist_and_angle(sCutsceneVars[0].point, c->pos, &sCutsceneVars[1].point[2],
                             &sCutsceneVars[1].angle[0], &sCutsceneVars[1].angle[1]);
    sCutsceneVars[3].point[1] = 0.f;
    //! cvar4 is unused in this cutscene
    sCutsceneVars[4].point[1] = 0.f;
}

/**
 * Store the camera's pos and focus for the door cutscene
 */
void cutscene_door_start(struct Camera *c) {
    vec3f_copy(sCutsceneVars[0].point, c->pos);
    vec3f_copy(sCutsceneVars[1].point, c->focus);
}

/**
 * Fix the camera in place while the door opens.
 */
void cutscene_door_fix_cam(struct Camera *c) {
    vec3f_copy(c->pos, sCutsceneVars[0].point);
    vec3f_copy(c->focus, sCutsceneVars[1].point);
}

/**
 * Loop until Mario is no longer using the door.
 */
void cutscene_door_loop(struct Camera *c) {
    //! bitwise AND instead of boolean
    if ((sMarioCamState->action != ACT_PULLING_DOOR) & (sMarioCamState->action != ACT_PUSHING_DOOR)) {
        gCutsceneTimer = CUTSCENE_STOP;
        c->cutscene = 0;
    }
}

/**
 * Warp the camera behind Mario.
 */
void cutscene_door_move_behind_mario(struct Camera *c) {
    Vec3f camOffset;
    s16 doorRotation;

    reset_pan_distance(c);
    determine_pushing_or_pulling_door(&doorRotation);
    obj_offset_up(gMarioObject, c->focus, sMarioCamState->pos, 125.f);
    vec3s_set(sCutsceneVars[0].angle, 0, sMarioCamState->faceAngle[1] + doorRotation, 0);
    vec3f_set(camOffset, 0.f, 125.f, 250.f);

    offset_rotated(c->pos, sMarioCamState->pos, camOffset, sCutsceneVars[0].angle);
}

/**
 * Follow Mario through the door.
 */
void cutscene_door_follow_mario(struct Camera *c) {
    s16 pitch, yaw;
    f32 dist;

    obj_offset_up(gMarioObject, c->focus, sMarioCamState->pos, 125.f);
    vec3f_get_dist_and_angle(c->focus, c->pos, &dist, &pitch, &yaw);
    camera_approach_f32_symmetric_bool(&dist, 150.f, 7.f);
    vec3f_set_dist_and_angle(c->focus, c->pos, dist, pitch, yaw);
    update_camera_yaw(c);
}

/**
 * Resume the area camera after walking through a door.
 */
void cutscene_door_end(struct Camera *c) {
    c->mode = c->defMode;

    c->cutscene = CUTSCENE_NONE;
    gCutsceneTimer = CUTSCENE_STOP;
    sStatusFlags |= CAM_FLAG_SMOOTH_MOVEMENT;
    sStatusFlags &= ~CAM_FLAG_BLOCK_SMOOTH_MOVEMENT;
    update_camera_yaw(c);
}

/******************************************************************************************************
 * Cutscenes
 ******************************************************************************************************/

/**
 * Cutscene that plays when Mario beats the game.
 */
struct Cutscene sCutsceneEnding[] = {
    { cutscene_ending_mario_fall, 170 },
    { cutscene_ending_mario_land, 70 },
    { cutscene_ending_mario_land_closeup, 75 },
#ifdef VERSION_SH
    { cutscene_ending_stars_free_peach, 431 },
#else
    { cutscene_ending_stars_free_peach, 386 },
#endif
    { cutscene_ending_peach_appears, 139 },
    { cutscene_ending_peach_descends, 590 },
    { cutscene_ending_mario_to_peach, 95 },
#ifdef VERSION_SH
    { cutscene_ending_peach_wakeup, 455 },
    { cutscene_ending_dialog, 286 },
#else
    { cutscene_ending_peach_wakeup, 425 },
    { cutscene_ending_dialog, 236 },
#endif
    { cutscene_ending_kiss, 245 },
    { cutscene_ending_cake_for_mario, CUTSCENE_LOOP },
    { cutscene_ending_stop, 0 }
};

/**
 * Cutscene that plays when Mario collects the grand star from bowser.
 */
struct Cutscene sCutsceneGrandStar[] = {
    { cutscene_grand_star, 360 },
    { cutscene_grand_star_fly, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays when Mario enters a door that warps to another area.
 */
struct Cutscene sCutsceneDoorWarp[] = {
    { cutscene_door_start, 1 },
    { cutscene_door_loop, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays after the credits, when Lakitu is flying away from the castle.
 */
struct Cutscene sCutsceneEndWaving[] = {
    { cutscene_end_waving, CUTSCENE_LOOP }
};

/**
 * The game's credits.
 */
struct Cutscene sCutsceneCredits[] = {
    { cutscene_credits, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays when Mario pulls open a door.
 */
struct Cutscene sCutsceneDoorPull[] = {
    { cutscene_door_start, 1 },
    { cutscene_door_fix_cam, 30 },
    { cutscene_door_move_behind_mario, 1 },
    { cutscene_door_follow_mario, 50 },
    { cutscene_door_end, 0 }
};

/**
 * Cutscene that plays when Mario pushes open a door.
 */
struct Cutscene sCutsceneDoorPush[] = {
    { cutscene_door_start, 1 },
    { cutscene_door_fix_cam, 20 },
    { cutscene_door_move_behind_mario, 1 },
    { cutscene_door_follow_mario, 50 },
    { cutscene_door_end, 0 }
};

/**
 * Cutscene that plays when Mario enters the cannon and it rises out of the hole.
 */
struct Cutscene sCutsceneEnterCannon[] = {
    { cutscene_enter_cannon_start, 1 },
    { cutscene_enter_cannon_raise, 121 },
    { cutscene_enter_cannon_end, 0 }
};

/**
 * Cutscene that plays when a star spawns from ie a box or after a boss fight.
 */
struct Cutscene sCutsceneStarSpawn[] = {
    { cutscene_star_spawn, CUTSCENE_LOOP },
    { cutscene_star_spawn_back, 15 },
    { cutscene_star_spawn_end, 0 }
};

/**
 * Cutscene for the red coin star spawning. Compared to a regular star, this cutscene can warp long
 * distances.
 */
struct Cutscene sCutsceneRedCoinStarSpawn[] = {
    { cutscene_red_coin_star, CUTSCENE_LOOP },
    { cutscene_red_coin_star_end, 0 }
};

/**
 * Cutscene that plays when Mario enters a course painting.
 */
struct Cutscene sCutsceneEnterPainting[] = {
    { cutscene_enter_painting, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays when Mario dies and warps back to the castle.
 */
struct Cutscene sCutsceneDeathExit[] = {
    { cutscene_exit_painting, 118 },
    { cutscene_exit_painting_end, 0 }
};

/**
 * Cutscene that plays when Mario warps to the castle after collecting a star.
 */
struct Cutscene sCutsceneExitPaintingSuccess[] = {
    { cutscene_exit_painting, 180 },
    { cutscene_exit_painting_end, 0 }
};

/**
 * The intro of the game. Peach reads her letter and Lakitu flies down to Mario's warp pipe.
 */
struct Cutscene sCutsceneIntroPeach[] = {
    { cutscene_intro_peach_letter, CUTSCENE_LOOP },
    { cutscene_intro_peach_reset_fov, 35 },
#ifdef VERSION_EU
    { cutscene_intro_peach_fly_to_pipe, 675 },
#else
    { cutscene_intro_peach_fly_to_pipe, 820 },
#endif
    { cutscene_intro_peach_mario_appears, 270 },
    { cutscene_intro_peach_dialog, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays when a cannon door is opened.
 */
struct Cutscene sCutscenePrepareCannon[] = {
    { cutscene_prepare_cannon, 170 },
    { cutscene_prepare_cannon_end, 0 }
};

/**
 * Cutscene that plays when Mario dies while standing, or from electrocution.
 */
struct Cutscene sCutsceneStandingDeath[] = {
    { cutscene_death_standing, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays when Mario dies on his stomach.
 */
struct Cutscene sCutsceneDeathStomach[] = {
    { cutscene_death_stomach, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays when Mario dies on his back.
 */
struct Cutscene sCutsceneDeathOnBack[] = {
    { cutscene_death_on_back, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays when Mario dies in quicksand.
 */
struct Cutscene sCutsceneQuicksandDeath[] = {
    { cutscene_quicksand_death, CUTSCENE_LOOP },
};

/**
 * Unused cutscene for ACT_WATER_DEATH, which happens when Mario gets hit by an enemy under water.
 */
struct Cutscene sCutsceneWaterDeath[] = {
    { cutscene_quicksand_death, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays when Mario suffocates.
 */
struct Cutscene sCutsceneSuffocation[] = {
    { cutscene_suffocation, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays when entering bowser's arenas.
 */
struct Cutscene sCutsceneEnterBowserArena[] = {
    { cutscene_bowser_arena, 180 },
    { cutscene_bowser_arena_dialog, CUTSCENE_LOOP },
    { cutscene_bowser_arena_end, 0 }
};

// The dance cutscenes are automatically stopped since reset_camera() is called after Mario warps.

struct Cutscene sCutsceneDanceDefault[] = {
    { cutscene_dance_default, CUTSCENE_LOOP }
};

/**
 * Star dance cutscene.
 * The camera moves in for a closeup on Mario. Used when collecting a star underwater.
 */
struct Cutscene sCutsceneDanceCloseup[] = {
    { cutscene_dance_closeup, CUTSCENE_LOOP }
};

/**
 * Star dance cutscene.
 * The camera moves closer and rotates clockwise around Mario.
 */
struct Cutscene sCutsceneKeyDance[] = {
    { cutscene_key_dance, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays when Mario presses a cap switch.
 */
struct Cutscene sCutsceneCapSwitchPress[] = {
    { cutscene_cap_switch_press, CUTSCENE_LOOP }
};

/**
 * Cutscene that plays when Mario opens a sliding star door.
 */
struct Cutscene sCutsceneSlidingDoorsOpen[] = {
    { cutscene_sliding_doors_open, 50 },
    { cutscene_double_doors_end, 0 }
};

/**
 * Cutscene that plays when Mario unlocks the basement or upstairs key door.
 */
struct Cutscene sCutsceneUnlockKeyDoor[] = {
    { cutscene_unlock_key_door, 200 },
    { cutscene_double_doors_end, 0 }
};

/**
 * Cutscene that plays when Mario exits bowser's arena after getting the key.
 */
struct Cutscene sCutsceneExitBowserSuccess[] = {
    { cutscene_exit_bowser_succ, 190 },
    { cutscene_non_painting_end, 0 }
};

/**
 * Cutscene that plays when Mario exits a non-painting course, like HMC.
 */
struct Cutscene sCutsceneExitSpecialSuccess[] = {
    { cutscene_exit_non_painting_succ, 163 },
    { cutscene_non_painting_end, 0 }
};

/**
 * Cutscene that plays when Mario exits from dying in a non-painting course, like HMC.
 */
struct Cutscene sCutsceneNonPaintingDeath[] = {
    { cutscene_non_painting_death, 120 },
    { cutscene_non_painting_end, 0 }
};

/**
 * Cutscene that plays when Mario talks to a creature.
 */
struct Cutscene sCutsceneDialog[] = {
    { cutscene_dialog, CUTSCENE_LOOP },
    { cutscene_hold, 12 },
    { cutscene_dialog_end, 0 }
};

/**
 * Cutscene that plays when Mario reads a sign or message.
 */
struct Cutscene sCutsceneReadMessage[] = {
    { cutscene_read_message, CUTSCENE_LOOP },
    { cutscene_hold, 15 },
    { cutscene_read_message_end, 0 }
};

/**
 * Play the current cutscene until either gCutsceneTimer reaches the max time, or c->cutscene is set to 0
 *
 * Note that CAM_FLAG_SMOOTH_MOVEMENT is cleared while a cutscene is playing, so cutscenes set it for
 * the duration they want the flag to be active.
 */
void play_cutscene(struct Camera *c) {
    s16 cutsceneDuration;
    u8 oldCutscene = c->cutscene;

    sStatusFlags &= ~CAM_FLAG_SMOOTH_MOVEMENT;
    gCameraMovementFlags &= ~CAM_MOVING_INTO_MODE;

#define CUTSCENE(id, cutscene)                                                                            \
    case id:                                                                                              \
        cutsceneDuration = cutscene[sCutsceneShot].duration;                                              \
        cutscene[sCutsceneShot].shot(c);                                                                  \
        break;

    switch (c->cutscene) {
        CUTSCENE(CUTSCENE_STAR_SPAWN,           sCutsceneStarSpawn)
        CUTSCENE(CUTSCENE_RED_COIN_STAR_SPAWN,  sCutsceneRedCoinStarSpawn)
        CUTSCENE(CUTSCENE_ENDING,               sCutsceneEnding)
        CUTSCENE(CUTSCENE_GRAND_STAR,           sCutsceneGrandStar)
        CUTSCENE(CUTSCENE_DOOR_WARP,            sCutsceneDoorWarp)
        CUTSCENE(CUTSCENE_DOOR_PULL,            sCutsceneDoorPull)
        CUTSCENE(CUTSCENE_DOOR_PUSH,            sCutsceneDoorPush)
        CUTSCENE(CUTSCENE_ENTER_CANNON,         sCutsceneEnterCannon)
        CUTSCENE(CUTSCENE_ENTER_PAINTING,       sCutsceneEnterPainting)
        CUTSCENE(CUTSCENE_DEATH_EXIT,           sCutsceneDeathExit)
        CUTSCENE(CUTSCENE_EXIT_PAINTING_SUCC,   sCutsceneExitPaintingSuccess)
        CUTSCENE(CUTSCENE_INTRO_PEACH,          sCutsceneIntroPeach)
        CUTSCENE(CUTSCENE_ENTER_BOWSER_ARENA,   sCutsceneEnterBowserArena)
        CUTSCENE(CUTSCENE_DANCE_DEFAULT,        sCutsceneDanceDefault)
        CUTSCENE(CUTSCENE_DANCE_CLOSEUP,        sCutsceneDanceCloseup)
        CUTSCENE(CUTSCENE_KEY_DANCE,            sCutsceneKeyDance)
        CUTSCENE(CUTSCENE_END_WAVING,           sCutsceneEndWaving)
        CUTSCENE(CUTSCENE_CREDITS,              sCutsceneCredits)
        CUTSCENE(CUTSCENE_CAP_SWITCH_PRESS,     sCutsceneCapSwitchPress)
        CUTSCENE(CUTSCENE_SLIDING_DOORS_OPEN,   sCutsceneSlidingDoorsOpen)
        CUTSCENE(CUTSCENE_PREPARE_CANNON,       sCutscenePrepareCannon)
        CUTSCENE(CUTSCENE_UNLOCK_KEY_DOOR,      sCutsceneUnlockKeyDoor)
        CUTSCENE(CUTSCENE_STANDING_DEATH,       sCutsceneStandingDeath)
        CUTSCENE(CUTSCENE_WATER_DEATH,        sCutsceneWaterDeath)
        CUTSCENE(CUTSCENE_DEATH_ON_STOMACH,     sCutsceneDeathStomach)
        CUTSCENE(CUTSCENE_DEATH_ON_BACK,        sCutsceneDeathOnBack)
        CUTSCENE(CUTSCENE_QUICKSAND_DEATH,      sCutsceneQuicksandDeath)
        CUTSCENE(CUTSCENE_SUFFOCATION_DEATH,    sCutsceneSuffocation)
        CUTSCENE(CUTSCENE_EXIT_BOWSER_SUCC,     sCutsceneExitBowserSuccess)
        CUTSCENE(CUTSCENE_EXIT_SPECIAL_SUCC,    sCutsceneExitSpecialSuccess)
        CUTSCENE(CUTSCENE_NONPAINTING_DEATH,    sCutsceneNonPaintingDeath)
        CUTSCENE(CUTSCENE_DIALOG,               sCutsceneDialog)
        CUTSCENE(CUTSCENE_READ_MESSAGE,         sCutsceneReadMessage)
        CUTSCENE(CUTSCENE_RACE_DIALOG,          sCutsceneDialog)

        default:
            cutsceneDuration = 0;
            break;
    }

#undef CUTSCENE

    if ((cutsceneDuration != 0) && !(gCutsceneTimer & CUTSCENE_STOP)) {
        if (gCutsceneTimer < CUTSCENE_LOOP) {
            gCutsceneTimer++;
        }
        //! Because gCutsceneTimer is often set to 0x7FFF (CUTSCENE_LOOP), this conditional can only
        //! check for == due to overflow
        if (gCutsceneTimer == cutsceneDuration) {
            sCutsceneShot++;
            gCutsceneTimer = 0;
        }
    } else {
        sMarioCamState->cameraEvent = CAM_EVENT_NONE;
        sCutsceneShot = 0;
        gCutsceneTimer = 0;
    }


    // The cutscene just ended
    if ((c->cutscene == CUTSCENE_NONE) && (oldCutscene != 0)) {
        gRecentCutscene = oldCutscene;
    }
}

/**
 * Call the event while `start` <= gCutsceneTimer <= `end`
 * If `end` is -1, call for the rest of the shot.
 */
void cutscene_event(CameraEvent event, struct Camera *c, s16 start, s16 end) {
    if (start <= gCutsceneTimer) {
        if (end == -1 || end >= gCutsceneTimer) {
            event(c);
        }
    }
}

/**
 * Set gCutsceneObjSpawn when gCutsceneTimer == `frame`.
 *
 * @see intro_scene.inc.c for details on which objects are spawned.
 */
void cutscene_spawn_obj(u32 obj, s16 frame) {
    if (frame == gCutsceneTimer) {
        gCutsceneObjSpawn = obj;
    }
}

/**
 * Start shaking the camera's field of view.
 *
 * @param shakeSpeed How fast the shake should progress through its period. The shake offset is
 *                   calculated from coss(), so this parameter can be thought of as an angular velocity.
 */
void set_fov_shake(s16 amplitude, s16 decay, s16 shakeSpeed) {
    if (amplitude > sFOVState.shakeAmplitude) {
        sFOVState.shakeAmplitude = amplitude;
        sFOVState.decay = decay;
        sFOVState.shakeSpeed = shakeSpeed;
    }
}

/**
 * Start shaking the camera's field of view, but reduce `amplitude` by distance from camera
 */
void set_fov_shake_from_point(s16 amplitude, s16 decay, s16 shakeSpeed, f32 maxDist, f32 posX, f32 posY, f32 posZ) {
    amplitude = reduce_by_dist_from_camera(amplitude, maxDist, posX, posY, posZ);

    if (amplitude != 0) {
        set_fov_shake(amplitude, decay, shakeSpeed);
    }
}

/**
 * Add a cyclic offset to the camera's field of view based on a cosine wave
 */
void shake_camera_fov(struct GraphNodePerspective *perspective) {
    if (sFOVState.shakeAmplitude != 0.f) {
        sFOVState.fovOffset = coss(sFOVState.shakePhase) * sFOVState.shakeAmplitude / 0x100;
        sFOVState.shakePhase += sFOVState.shakeSpeed;
        camera_approach_f32_symmetric_bool(&sFOVState.shakeAmplitude, 0.f, sFOVState.decay);
        perspective->fov += sFOVState.fovOffset;
    } else {
        sFOVState.shakePhase = 0;
    }
}

static UNUSED void unused_deactivate_sleeping_camera(UNUSED struct MarioState *m) {
    sStatusFlags &= ~CAM_FLAG_SLEEPING;
}

void set_fov_30(UNUSED struct MarioState *m) {
    sFOVState.fov = 30.f;
}

void approach_fov_20(UNUSED struct MarioState *m) {
    camera_approach_f32_symmetric_bool(&sFOVState.fov, 20.f, 0.3f);
}

void set_fov_45(UNUSED struct MarioState *m) {
    sFOVState.fov = 45.f;
}

void set_fov_29(UNUSED struct MarioState *m) {
    sFOVState.fov = 29.f;
}

void zoom_fov_30(UNUSED struct MarioState *m) {
    // Pretty sure approach_f32_asymptotic_bool would do a much nicer job here, but you do you,
    // Nintendo.
    camera_approach_f32_symmetric_bool(&sFOVState.fov, 30.f, (30.f - sFOVState.fov) / 60.f);
}

/**
 * This is the default fov function. It makes fov approach 45 degrees, and it handles zooming in when
 * Mario falls a sleep.
 */
void fov_default(struct MarioState *m) {
    sStatusFlags &= ~CAM_FLAG_SLEEPING;

    if ((m->action == ACT_SLEEPING) || (m->action == ACT_START_SLEEPING)) {
        camera_approach_f32_symmetric_bool(&sFOVState.fov, 30.f, (30.f - sFOVState.fov) / 30.f);
        sStatusFlags |= CAM_FLAG_SLEEPING;
    } else {
        camera_approach_f32_symmetric_bool(&sFOVState.fov, 45.f, (45.f - sFOVState.fov) / 30.f);
    }
}

void approach_fov_60(UNUSED struct MarioState *m) {
    camera_approach_f32_symmetric_bool(&sFOVState.fov, 60.f, 1.f);
}

void approach_fov_80(UNUSED struct MarioState *m) {
    camera_approach_f32_symmetric_bool(&sFOVState.fov, 80.f, 3.5f);
}

/**
 * Sets the field of view for the GraphNodeCamera
 */
Gfx *geo_camera_fov(s32 callContext, struct GraphNode *g, UNUSED void *context) {
    struct GraphNodePerspective *perspective = (struct GraphNodePerspective *) g;
    struct MarioState *marioState = &gMarioStates[0];
    u8 fovFunc = sFOVState.fovFunc;

    if (callContext == GEO_CONTEXT_RENDER) {
        switch (fovFunc) {
            case CAM_FOV_SET_45:
                set_fov_45(marioState);
                break;
            case CAM_FOV_SET_29:
                set_fov_29(marioState);
                break;
            case CAM_FOV_ZOOM_30:
                zoom_fov_30(marioState);
                break;
            case CAM_FOV_DEFAULT:
                fov_default(marioState);
                break;
            case CAM_FOV_SET_30:
                set_fov_30(marioState);
                break;
            case CAM_FOV_APP_20:
                approach_fov_20(marioState);
                break;
            case CAM_FOV_APP_80:
                approach_fov_80(marioState);
                break;
            case CAM_FOV_APP_60:
                approach_fov_60(marioState);
                break;
            default:
                set_fov_45(marioState);
                break;
        }
    }

    perspective->fov = sFOVState.fov;
    shake_camera_fov(perspective);
    return NULL;
}

/**
 * Change the camera's FOV mode.
 *
 * @see geo_camera_fov
 */
void set_fov_function(u8 func) {
    sFOVState.fovFunc = func;
}

/**
 * Start a preset fov shake. Used in cutscenes
 */
void cutscene_set_fov_shake_preset(u8 preset) {
    switch (preset) {
        case 1:
            set_fov_shake(0x100, 0x30, 0x8000);
            break;
        case 2:
            set_fov_shake(0x400, 0x20, 0x4000);
            break;
    }
}

/**
 * Start a preset fov shake that is reduced by the point's distance from the camera.
 * Used in set_camera_shake_from_point
 *
 * @see set_camera_shake_from_point
 */
void set_fov_shake_from_point_preset(u8 preset, f32 posX, f32 posY, f32 posZ) {
    switch (preset) {
        case SHAKE_FOV_SMALL:
            set_fov_shake_from_point(0x100, 0x30, 0x8000, 3000.f, posX, posY, posZ);
            break;
        case SHAKE_FOV_MEDIUM:
            set_fov_shake_from_point(0x200, 0x30, 0x8000, 4000.f, posX, posY, posZ);
            break;
        case SHAKE_FOV_LARGE:
            set_fov_shake_from_point(0x300, 0x30, 0x8000, 6000.f, posX, posY, posZ);
            break;
        case SHAKE_FOV_UNUSED:
            set_fov_shake_from_point(0x800, 0x20, 0x4000, 3000.f, posX, posY, posZ);
            break;
    }
}

/**
 * Offset an object's position in a random direction within the given bounds.
 */
static UNUSED void unused_displace_obj_randomly(struct Object *obj, f32 xRange, f32 yRange, f32 zRange) {
    f32 rnd = random_float();

    obj->oPosX += (rnd * xRange - xRange / 2.f);
    obj->oPosY += (rnd * yRange - yRange / 2.f);
    obj->oPosZ += (rnd * zRange - zRange / 2.f);
}

/**
 * Rotate an object in a random direction within the given bounds.
 */
static UNUSED void unused_rotate_obj_randomly(struct Object *obj, f32 pitchRange, f32 yawRange) {
    f32 rnd = random_float();

    obj->oMoveAnglePitch += (s16)(rnd * pitchRange - pitchRange / 2.f);
    obj->oMoveAngleYaw   += (s16)(rnd *   yawRange -   yawRange / 2.f);
}

/**
 * Rotate the object towards the point `point`.
 */
void obj_rotate_towards_point(struct Object *obj, Vec3f point, s16 pitchOff, s16 yawOff, s16 pitchDiv, s16 yawDiv) {
    f32 dist;
    s16 pitch, yaw;
    Vec3f oPos;

    object_pos_to_vec3f(oPos, obj);
    vec3f_get_dist_and_angle(oPos, point, &dist, &pitch, &yaw);
    obj->oMoveAnglePitch = approach_s16_asymptotic(obj->oMoveAnglePitch, pitchOff - pitch, pitchDiv);
    obj->oMoveAngleYaw = approach_s16_asymptotic(obj->oMoveAngleYaw, yaw + yawOff, yawDiv);
}

#include "behaviors/intro_peach.inc.c"
#include "behaviors/intro_lakitu.inc.c"
#include "behaviors/end_birds_1.inc.c"
#include "behaviors/end_birds_2.inc.c"
#include "behaviors/intro_scene.inc.c"
