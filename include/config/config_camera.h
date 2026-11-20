#pragma once

/*******************
 * CAMERA SETTINGS *
 *******************/

/**
 * Overrides the level's default camera mode for the Lakitu view.
 */
#define FORCED_CAMERA_MODE        CAMERA_MODE_8_DIRECTIONS

/***** Movement specific camera modes: *****/
/**
 * Camera mode when Mario is < 400 units away from the water surface (default is CAMERA_MODE_WATER_SURFACE).
 */
#define WATER_SURFACE_CAMERA_MODE CAMERA_MODE_WATER_SURFACE
/**
 * Camera mode when Mario is > 800 units away from the water surface (default is CAMERA_MODE_BEHIND_MARIO).
 */
#define DEEP_WATER_CAMERA_MODE    CAMERA_MODE_BEHIND_MARIO
/**
 * Camera mode when Mario is flying (default is CAMERA_MODE_BEHIND_MARIO).
 */
#define FLYING_CAMERA_MODE        CAMERA_MODE_BEHIND_MARIO
/*******************************************/

/**
 * Enables "parallel lakitu camera" or "aglab cam" which lets you move the camera smoothly with the D-pad.
 */
#define PARALLEL_LAKITU_CAM
