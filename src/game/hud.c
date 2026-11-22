#include <PR/ultratypes.h>

#include "sm64.h"
#include "actors/common1.h"
#include "gfx_dimensions.h"
#include "game_init.h"
#include "level_update.h"
#include "camera.h"
#include "mario.h"
#include "print.h"
#include "ingame_menu.h"
#include "hud.h"
#include "segment2.h"
#include "area.h"
#include "engine/math_util.h"
#include "puppyprint.h"
#ifdef BREATH_METER
#include "engine/graph_node.h"
#include "main.h"
#endif

#include "config.h"

// ------------- FPS COUNTER ---------------
// To use it, call print_fps(x,y); every frame.
#define FRAMETIME_COUNT 30

OSTime frameTimes[FRAMETIME_COUNT];
u8 curFrameTimeIndex = 0;

#include "PR/os_convert.h"

#ifdef USE_PROFILER
float profiler_get_fps();
#else
// Call once per frame
f32 calculate_and_update_fps() {
    OSTime newTime = osGetTime();
    OSTime oldTime = frameTimes[curFrameTimeIndex];
    frameTimes[curFrameTimeIndex] = newTime;

    curFrameTimeIndex++;
    if (curFrameTimeIndex >= FRAMETIME_COUNT) {
        curFrameTimeIndex = 0;
    }
    return ((f32)FRAMETIME_COUNT * 1000000.0f) / (s32)OS_CYCLES_TO_USEC(newTime - oldTime);
}
#endif

void print_fps(s32 x, s32 y) {
#ifdef USE_PROFILER
    f32 fps = profiler_get_fps();
#else
    f32 fps = calculate_and_update_fps();
#endif
    char text[14];

    sprintf(text, "FPS %2.2f", fps);
#ifdef PUPPYPRINT
    print_small_text(x, y, text, PRINT_TEXT_ALIGN_LEFT, PRINT_ALL, FONT_OUTLINE);
#else
    print_text(x, y, text);
#endif
}

/**
 * @brief Print a large texture to the screen.
 * 
 * This function can render an image of any size to the screen, supporting scale adjustments if desirable.
 * Most of the primitive display list commands will still need to be set manually outside of this function
 * (e.g. combiner, envcolor, texture filter, etc.)
 * 
 * Note that 1-cycle must be used with this function, as it will not render correctly with copy mode.
 * 
 * Display List Example Setup:
 *   gDPPipeSync        (gDisplayListHead++);
 *   gDPSetTexturePersp (gDisplayListHead++, G_TP_NONE);
 *   gDPSetCombineMode  (gDisplayListHead++, G_CC_FADEA, G_CC_FADEA);
 *   gDPSetTextureFilter(gDisplayListHead++, G_TF_POINT);
 *   gDPSetCycleType    (gDisplayListHead++, G_CYC_1CYCLE);
 *   gDPSetRenderMode   (gDisplayListHead++, G_RM_XLU_SURF, G_RM_XLU_SURF2);
 *   gDPSetEnvColor     (gDisplayListHead++, 255, 255, 255, alpha);
 *
 *   draw_sprite(&gDisplayListHead, ...);
 *
 *   gDPPipeSync        (gDisplayListHead++);
 *   gDPSetTexturePersp (gDisplayListHead++, G_TP_PERSP);
 *   gDPSetCombineMode  (gDisplayListHead++, G_CC_SHADE, G_CC_SHADE);
 *   gDPSetTextureFilter(gDisplayListHead++, G_TF_BILERP);
 * 
 * Helper function initially provided by devwizard (this has since been modified).
 * 
 * @param dl The address of the display list head to use. Most commonly, this will be "&gDisplayListHead".
 * @param texture The address of the texture to be rendered to the screen.
 * @param dlImgFormat The display list image format to be used for the texture.
 *   This function does not currently support CI textures.
 *   Example: "G_IM_FMT_RGBA"
 * @param dlImgSize The bit depth to be used for the texture.
 *   Example: "G_IM_SIZ_32b" for RGBA32 textures
 * @param bilerp Boolean for whether bilinear filtering should be used instead of point filtering.
 *   The actual texture filter display list command will need to be applied outside of this function.
 * @param textureWidth The pixel width of the source texture file.
 * @param textureHeight The pixel height of the source texture file.
 * @param x The x position from the left side of the screen to the left side of the texture.
 * @param y The y position from the top of the screen to the top of the texture.
 * @param displayWidth How wide the image should render, in pixels. This should match textureWidth if no change.
 * @param displayHeight How tall the image should render, in pixels. This should match textureHeight if no change.
 */
void draw_sprite(Gfx **dl, const void *texture, s32 dlImgFormat, s32 dlImgSize, s32 bilerp,
        u32 textureWidth, u32 textureHeight, f32 x, f32 y, f32 displayWidth, f32 displayHeight) {
    Gfx *dlHead = *dl;
    s32 sizeLoad = dlImgSize;
    s32 sizeLine = dlImgSize;
    s32 shift = 0;

    if (displayWidth <= 0.0f || displayHeight <= 0.0f) {
        // Cannot display negative width/height
        return;
    }

    u32 shiftedDisplayWidth = (u32) roundf(displayWidth * 4.0f);
    u32 shiftedDisplayHeight = (u32) roundf(displayHeight * 4.0f);
    s32 shiftedX = roundf(x * 4.0f);
    s32 shiftedY = roundf(y * 4.0f);

    if (shiftedDisplayWidth == 0 || shiftedDisplayHeight == 0 || textureWidth == 0 || textureHeight == 0) {
        // Div by 0
        return;
    }

    u32 cw = 16 * (0x2448 >> (4 * dlImgSize) & 0xF);
    u32 ch = 16 * (0x2244 >> (4 * dlImgSize) & 0xF);
    u32 dsdx = ((0x400 * 4 * textureWidth ) + (shiftedDisplayWidth  / 2)) / shiftedDisplayWidth;
    u32 dtdy = ((0x400 * 4 * textureHeight) + (shiftedDisplayHeight / 2)) / shiftedDisplayHeight;

    if (dlImgSize == G_IM_SIZ_4b) {
        sizeLoad = G_IM_SIZ_8b;
        shift = 1;
    }
    if (dlImgSize == G_IM_SIZ_32b) {
        sizeLine = G_IM_SIZ_16b;
    }
    if (bilerp) {
        cw -= 2 << shift;
        ch -= 2 << shift;
    }

    gDPSetTextureImage(dlHead++, dlImgFormat, sizeLoad, textureWidth >> shift, texture);

    for (u32 ty = 0; ty < textureHeight; ty += ch) {
        u32 ult = ty;
        u32 lrt = ty + ch;
        if (lrt > textureHeight) {
            lrt = textureHeight;
        }

        s32 yl = shiftedY + ult * shiftedDisplayHeight / textureHeight;
        s32 yh = shiftedY + lrt * shiftedDisplayHeight / textureHeight;
        if (yh < 0 || yl > 4096) {
            continue;
        }

        s32 t = ult << 5;
        if (yl < 0) {
            t -= (yl * dtdy) >> 7;
            yl = 0;
        }

        if (bilerp) {
            if (ult > 0) {
                ult -= (1 << shift);
            }
            if (lrt < textureHeight) {
                lrt += (1 << shift);
            }
            t -= 16;
        }

        for (u32 tx = 0; tx < textureWidth; tx += cw) {
            u32 uls = tx;
            u32 lrs = tx + cw;
            if (lrs > textureWidth) {
                lrs = textureWidth;
            }

            s32 xl = shiftedX + uls * shiftedDisplayWidth / textureWidth;
            s32 xh = shiftedX + lrs * shiftedDisplayWidth / textureWidth;
            if (xh < 0 || xl > 4096) {
                continue;
            }

            s32 s = uls << 5;
            if (xl < 0) {
                s -= (xl * dsdx) >> 7;
                xl = 0;
            }

            if (bilerp) {
                if (uls > 0) {
                    uls -= (1 << shift);
                }
                if (lrs < textureWidth) {
                    lrs += (1 << shift);
                }
                s -= 16;
            }

            u32 line = (((lrs - uls) << sizeLine) + 14) >> 4;

            gDPPipeSync(dlHead++);
            gDPSetTile(dlHead++, dlImgFormat, sizeLoad, line, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            gDPLoadSync(dlHead++);
            gDPLoadTile(
                dlHead++, 0,
                (uls    ) << G_TEXTURE_IMAGE_FRAC >> shift,
                (ult    ) << G_TEXTURE_IMAGE_FRAC,
                (lrs - 1) << G_TEXTURE_IMAGE_FRAC >> shift,
                (lrt - 1) << G_TEXTURE_IMAGE_FRAC);
            gDPSetTile(
                dlHead++, dlImgFormat, dlImgSize, line, 0, 0, 0,
                G_TX_CLAMP, 0, 0, G_TX_CLAMP, 0, 0);
            gDPSetTileSize(
                dlHead++, 0,
                (uls    ) << G_TEXTURE_IMAGE_FRAC,
                (ult    ) << G_TEXTURE_IMAGE_FRAC,
                (lrs - 1) << G_TEXTURE_IMAGE_FRAC,
                (lrt - 1) << G_TEXTURE_IMAGE_FRAC);
            gSPTextureRectangle(dlHead++, xl, yl, xh, yh, 0, s, t, dsdx, dtdy);
        }
    }

    *dl = dlHead;
}

enum {
    HUD_FADE_FRAMES = 10,
    HUD_COUNTER_HOLD = 120,
    HUD_CAMERA_HOLD = 60,
    HUD_TILE_BYTES = 32 * 32 * 4,
};

struct HudCounter {
    s16 value;
    u8 frame, alpha, hold, flash;
};

static struct {
    struct HudCounter stars, coins, bits, lives;
    u8 initialized, idleFrames, groupVisible, groupHold;
    u8 health, lifeFrame, lifeHold, damageFrames;
    u8 cameraFrame, cameraHold, eyeFrame, blockedFrames;
#ifdef BREATH_METER
    u8 airFrame, airHold;
#endif
} sHud;

static s16 sCameraStatus;

// Galaxy layout alpha tracks sampled every two Wii frames for 30 Hz playback.
static const u8 sCounterAppear[] = { 0, 0, 1, 5, 14, 30, 53, 85, 129, 185, 255 };
static const u8 sCounterEnd[] = { 0, 4, 15, 33, 58, 88, 123, 163, 207, 255, 255 };
static const u8 sCameraAlpha[] = { 0, 67, 121, 164, 196, 220, 236, 247, 252, 255, 255 };

void reset_hud(void) {
    bzero(&sHud, sizeof(sHud));
    sCameraStatus = CAM_STATUS_NONE;
}

void set_hud_camera_status(s16 status) {
    sCameraStatus = status;
}

void hud_camera_blocked(void) {
    sHud.blockedFrames = 10;
}

static u8 advance_fade(u8 frame, s32 show) {
    return approach_s32_symmetric(frame, show ? HUD_FADE_FRAMES : 0, 1);
}

static void update_counter(struct HudCounter *counter, s16 target, s32 countDown) {
    if (target < counter->value && !countDown) counter->value = target;
    if (counter->hold) counter->hold--;
    if (counter->flash) counter->flash--;

    s32 changed = counter->value != target;
    s32 show = sHud.groupVisible || counter->hold || changed;
    counter->frame = advance_fade(counter->frame, show);
    if (show) {
        counter->alpha = MAX(counter->alpha, sCounterAppear[counter->frame]);
    } else {
        counter->alpha = MIN(counter->alpha, sCounterEnd[counter->frame]);
    }
    if (changed && counter->frame == HUD_FADE_FRAMES && !(gGlobalTimer & 1)) {
        counter->value += target > counter->value ? 1 : -1;
        counter->flash = 5;
        counter->hold = HUD_COUNTER_HOLD;
    }
}

static void update_hud_animation(void) {
    struct MarioState *m = gMarioState;
    s32 health = CLAMP(gHudDisplay.wedges, 0, MARIO_MAX_HP);
    if (!sHud.initialized) {
        sHud.stars.value = gHudDisplay.stars;
        sHud.coins.value = gHudDisplay.coins;
        sHud.bits.value = m->numStarBits;
        sHud.lives.value = gHudDisplay.lives;
        sHud.health = health;
        sHud.initialized = TRUE;
    }

    s32 idle = !gPlayer1Controller->buttonDown && !gPlayer1Controller->stickMag
               && !(m->action & (ACT_FLAG_AIR | ACT_FLAG_ON_POLE | ACT_FLAG_HANGING))
               && (m->action & ACT_GROUP_MASK) != ACT_GROUP_CUTSCENE
               && m->action != ACT_GRABBED && get_dialog_id() < 0;
    if (sHud.groupVisible) {
        if (sHud.groupHold) sHud.groupHold--;
        else if (!idle) sHud.groupVisible = FALSE;
    } else if (idle && ++sHud.idleFrames > 30) {
        sHud.groupVisible = TRUE;
        sHud.groupHold = HUD_COUNTER_HOLD;
        sHud.idleFrames = 0;
    } else if (!idle) {
        sHud.idleFrames = 0;
    }

    update_counter(&sHud.stars, gHudDisplay.stars, FALSE);
    update_counter(&sHud.coins, gHudDisplay.coins, FALSE);
    update_counter(&sHud.bits, m->numStarBits, TRUE);
#ifdef ENABLE_LIVES
    update_counter(&sHud.lives, gHudDisplay.lives, FALSE);
#endif

    if (sHud.lifeHold) sHud.lifeHold--;
    if (sHud.damageFrames) sHud.damageFrames--;
    if (health != sHud.health) {
        if (health < sHud.health) sHud.damageFrames = 13;
        sHud.lifeHold = HUD_COUNTER_HOLD;
        sHud.lifeFrame = HUD_FADE_FRAMES;
        sHud.health = health;
    }
    sHud.lifeFrame = advance_fade(sHud.lifeFrame, health < MARIO_MAX_HP || sHud.lifeHold || sHud.groupVisible);

    s32 eye = sCameraStatus & CAM_STATUS_C_UP;
    s32 pressed = gPlayer1Controller->buttonPressed & (U_CBUTTONS | D_CBUTTONS | L_CBUTTONS | R_CBUTTONS | R_TRIG);
    if (eye || pressed) sHud.cameraHold = HUD_CAMERA_HOLD;
    else if (sHud.cameraFrame == HUD_FADE_FRAMES && sHud.cameraHold) sHud.cameraHold--;
    sHud.eyeFrame = sHud.cameraFrame ? advance_fade(sHud.eyeFrame, eye) : (eye ? HUD_FADE_FRAMES : 0);
    sHud.cameraFrame = advance_fade(sHud.cameraFrame, sHud.cameraHold && sCameraStatus);
    if (sHud.blockedFrames && sHud.cameraFrame == HUD_FADE_FRAMES) sHud.blockedFrames--;

#ifdef BREATH_METER
    if ((m->action & ACT_FLAG_SWIMMING) && m->pos[1] < m->waterLevel - 80) sHud.airHold = 30;
    else if (gHudDisplay.breath < 8) sHud.airHold = 30;
    else if (sHud.airHold) sHud.airHold--;
    sHud.airFrame = advance_fade(sHud.airFrame, sHud.airHold);
#endif
}

static void hud_tint(s32 color, s32 alpha) {
    gDPPipeSync(gDisplayListHead++);
    gDPSetEnvColor(gDisplayListHead++, color, color, color, alpha);
}

// Flash.brlan brightens the dark parts of the digits for five game frames.
static void set_digit_flash(s32 frame) {
    static const u8 strength[] = { 0, 225, 241, 155, 51, 0 };
    gDPPipeSync(gDisplayListHead++);
    if (frame) {
        gDPSetPrimColor(gDisplayListHead++, 0, strength[frame], 255, 255, 160, 255);
        gDPSetCombineLERP(gDisplayListHead++, PRIMITIVE, TEXEL0, PRIM_LOD_FRAC, TEXEL0, TEXEL0, 0, ENVIRONMENT, 0,
                                             PRIMITIVE, TEXEL0, PRIM_LOD_FRAC, TEXEL0, TEXEL0, 0, ENVIRONMENT, 0);
    } else {
        gDPSetCombineMode(gDisplayListHead++, G_CC_FADEA, G_CC_FADEA);
    }
}

static void draw_counter(const struct HudCounter *counter, u8 icon, s32 y, s32 rightAligned) {
    if (!counter->alpha) return;
    const Texture *const *glyphs = segmented_to_virtual(main_hud_lut);
    char digits[8];
    s32 length = sprintf(digits, "%d", MAX(0, counter->value));
    s32 hidden = HUD_FADE_FRAMES - counter->frame;
    f32 slide = 0.26f * hidden * hidden;
    f32 x = rightAligned ? GFX_DIMENSIONS_RECT_FROM_RIGHT_EDGE(53 + (length - 1) * HUD_GLYPH_ADVANCE) + slide
                         : GFX_DIMENSIONS_RECT_FROM_LEFT_EDGE(24) - slide;
    f32 digitLift = 2.f * sins(counter->flash * 0x8000 / 5);

    for (s32 shadow = 1; shadow >= 0; shadow--) {
        f32 offset = shadow * 1.5f;
        f32 dx = x + offset, dy = y + offset;
        hud_tint(shadow ? 0 : 255, shadow ? counter->alpha * 100 / 255 : counter->alpha);
        draw_hud_tile(dx - 10.5f, dy - 10.5f, glyphs[icon], 32, 21.f);
        gDPPipeSync(gDisplayListHead++);
        gDPSetTextureFilter(gDisplayListHead++, G_TF_BILERP);
        draw_hud_tile(dx + 7.f, dy - 6.25f, glyphs[GLYPH_MULTIPLY], 32, 16.75f);
        gDPPipeSync(gDisplayListHead++);
        gDPSetTextureFilter(gDisplayListHead++, G_TF_POINT);
        if (!shadow && counter->flash) set_digit_flash(counter->flash);
        for (s32 i = 0; i < length; i++) {
            draw_hud_tile(dx + 22.25f + i * HUD_GLYPH_ADVANCE, dy - 8.5f - digitLift, glyphs[digits[i] - '0'], 32, 17);
        }
        if (!shadow && counter->flash) set_digit_flash(0);
    }
}

static void draw_life_meter(void) {
    s32 frame = sHud.lifeFrame;
    if (!frame) return;
    const Texture *const *glyphs = segmented_to_virtual(main_hud_lut);
    s32 hp = sHud.health;
    s32 alpha = frame * frame * (30 - 2 * frame) * 255 / 1000;
    s32 x = GFX_DIMENSIONS_RECT_FROM_RIGHT_EDGE(43) + (255 - alpha) * 26 / 255;
    s32 y = 47;
    s32 size = 51;
    if (sHud.damageFrames) {
        static const s8 shake[13][2] = {
            {0,0}, {4,4}, {0,8}, {-4,4}, {-1,0}, {3,3}, {0,5},
            {-3,3}, {-1,0}, {2,1}, {0,3}, {-1,1}, {0,0}
        };
        x += shake[13 - sHud.damageFrames][0];
        y += shake[13 - sHud.damageFrames][1];
    } else if (hp > 0 && hp < MARIO_MAX_HP) {
        s32 period = hp == 1 ? 6 : 12;
        size += (s32)(2.5f * (1.f - coss((gGlobalTimer % period) * 0x10000 / period)));
    }
    hud_tint(255, alpha);
    draw_hud_image(x - size * 46 / 96, y - size * 46 / 96, size, size,
                   galaxy_life_meter + hp * 96 * 96 * 4, 96, 96);
    s32 titleWidth = size * 2 / 3, digitSize = size * 24 / 51;
    draw_hud_image(x - titleWidth / 2, y - size * 60 / 96, titleWidth, titleWidth / 2, galaxy_life_label, 64, 32);
    f32 digitX = x - digitSize * 0.5f, digitY = y - digitSize * 0.5f;
    hud_tint(0, alpha * 100 / 255);
    draw_hud_tile(digitX + 2.f, digitY + 1.25f, glyphs[hp], 32, digitSize);
    hud_tint(255, alpha);
    s32 flash = MAX(0, (s32)sHud.lifeHold - (HUD_COUNTER_HOLD - 5));
    if (flash) set_digit_flash(flash);
    draw_hud_tile(digitX, digitY, glyphs[hp], 32, digitSize);
    if (flash) set_digit_flash(0);
}

static void draw_camera_status(void) {
    s32 frame = sHud.cameraFrame;
    if (!frame) return;
    const Texture *const *icons = segmented_to_virtual(main_hud_camera_lut);
    s32 alpha = sCameraAlpha[frame], eye = sHud.eyeFrame;
    s32 x = GFX_DIMENSIONS_RECT_FROM_RIGHT_EDGE(38) + (255 - alpha) * 18 / 255;
    s32 y = SCREEN_HEIGHT / 2 - 8;
    s32 blend = eye * eye * (30 - 2 * eye);
    for (s32 shadow = 1; shadow >= 0; shadow--) {
        s32 dx = x + shadow * 2, dy = y + shadow * 2;
        s32 opacity = shadow ? alpha * 2 / 5 : alpha;
        s32 color = shadow ? 0 : 255;
        if (eye < HUD_FADE_FRAMES) {
            hud_tint(color, opacity * (1000 - blend) / 1000);
            draw_hud_tile(dx - 12, dy - 12 + 21 * blend / 1000, icons[GLYPH_CAM_CAMERA], 32, 25);
        }
        if (eye) {
            hud_tint(color, opacity * blend / 1000);
            draw_hud_tile(dx - 11, dy - 28 + 20 * blend / 1000, icons[GLYPH_CAM_EYE], 32, 23);
        }
        s32 pad = 0;
        if (frame == HUD_FADE_FRAMES) {
            pad = eye == HUD_FADE_FRAMES ? 4 : ((sCameraStatus & CAM_STATUS_FIXED) ? 0 : 1)
                                                   + ((gMarioState->action & ACT_FLAG_ALLOW_FIRST_PERSON) ? 2 : 0);
        }
        hud_tint(color, opacity);
        draw_hud_tile(dx, dy + 3, icons[GLYPH_CAM_DPAD] + pad * HUD_TILE_BYTES, 32, 25);
        if ((sHud.blockedFrames >= 6 && sHud.blockedFrames <= 8)
            || (sHud.blockedFrames >= 1 && sHud.blockedFrames <= 3)) {
            draw_hud_tile(dx + 4, dy + 7, icons[GLYPH_CAM_FIXED], 32, 17);
        }
    }
}

#ifdef BREATH_METER
static void draw_air_meter(void) {
    if (!sHud.airFrame) return;
    Vec3f view;
    linear_mtxf_mul_vec3f_and_translate(gCameraTransform, view, gMarioState->pos);
    if (view[2] >= -1.f || sFOVState.fov <= 0.f) return;
    f32 scale = (SCREEN_HEIGHT / 2) / (-view[2] * tans(DEGREES(sFOVState.fov * 0.5f)));
    f32 viewX = view[0] * coss(gLakituState.roll) - view[1] * sins(gLakituState.roll);
    f32 viewY = view[0] * sins(gLakituState.roll) + view[1] * coss(gLakituState.roll);
#ifdef WIDE
    if (gConfig.widescreen) viewX *= 0.75f;
#endif
    s32 air = CLAMP(gHudDisplay.breath, 0, 8);
    s32 frame = sHud.airFrame;
    static const u8 widths[] = {0, 15, 15, 16, 20, 23, 22, 21, 21, 21, 21};
    static const u8 heights[] = {0, 10, 25, 26, 22, 19, 20, 21, 21, 21, 21};
    s32 w = sHud.airHold ? widths[frame] : 21 * frame / HUD_FADE_FRAMES;
    s32 h = sHud.airHold ? heights[frame] : w;
    if (air < 4 && frame == HUD_FADE_FRAMES) {
        s32 pulse = (s32)(1.5f * (1.f - coss(gGlobalTimer * (6 - air) * 0x400)));
        w += pulse;
        h += pulse;
    }
    s32 x = SCREEN_WIDTH / 2 + viewX * scale + 32;
    s32 y = SCREEN_HEIGHT / 2 - viewY * scale + 37 + (sHud.airHold ? 16 / (frame + 1) : 0);
    hud_tint(255, 255);
    draw_hud_image(x - w / 2, y - h / 2, w, h, galaxy_air_meter + air * HUD_TILE_BYTES, 32, 32);
}
#endif

#ifdef VANILLA_STYLE_CUSTOM_DEBUG
void render_debug_mode(void) {
    print_text(180, 40, "DEBUG MODE");
    print_text_fmt_int(5, 20, "Z %d", gMarioState->pos[2]);
    print_text_fmt_int(5, 40, "Y %d", gMarioState->pos[1]);
    print_text_fmt_int(5, 60, "X %d", gMarioState->pos[0]);
    print_text_fmt_int(10, 100, "SPD %d", (s32) gMarioState->forwardVel);
    print_text_fmt_int(10, 120, "ANG 0*%04x", (u16) gMarioState->faceAngle[1]);
    print_fps(10,80);
}
#endif

/**
 * Unused function that renders the amount of keys collected.
 * Leftover function from the beta version of the game.
 */
void render_hud_keys(void) {
    s16 i;

    for (i = 0; i < gHudDisplay.keys; i++) {
        print_text((i * 16) + 220, 142, "|"); // unused glyph - beta key
    }
}

/**
 * Renders the timer when Mario start sliding in PSS.
 */
void render_hud_timer(void) {
    s32 x = GFX_DIMENSIONS_RECT_FROM_LEFT_EDGE(20);
    u16 timerValFrames = gHudDisplay.timer;
    u16 timerMins = timerValFrames / (30 * 60);
    u16 timerSecs = (timerValFrames - (timerMins * 1800)) / 30;
    u16 timerFracSecs = ((timerValFrames - (timerMins * 1800) - (timerSecs * 30)) & 0xFFFF) / 3;

#if MULTILANG
    switch (eu_get_language()) {
        case LANGUAGE_ENGLISH: print_text(x, 185, "TIME"); break;
        case LANGUAGE_FRENCH:  print_text(x, 185, "TEMPS"); break;
        case LANGUAGE_GERMAN:  print_text(x, 185, "ZEIT"); break;
    }
#else
    print_text(x, 185, "TIME");
#endif

    print_text_fmt_int(x + 64, 185, "%0d", timerMins);
    print_text_fmt_int(x + 84, 185, "%02d", timerSecs);
    print_text_fmt_int(x + 118, 185, "%d", timerFracSecs);

    gSPDisplayList(gDisplayListHead++, dl_rgba16_text_begin);
    draw_hud_char(x + 74, 32, GLYPH_APOSTROPHE);
    draw_hud_char(x + 109, 32, GLYPH_DOUBLE_QUOTE);
    gSPDisplayList(gDisplayListHead++, dl_rgba16_text_end);
}

void render_hud(void) {
    s16 flags = gHudDisplay.flags;
    if (!flags || !gCurrentArea || !gCurrentArea->camera
        || gMarioState->action == ACT_GALAXY_FLY_IN || gMarioState->action == ACT_GALAXY_FLY_IN_LAND) return;

#ifdef VERSION_EU
    Mtx *mtx = alloc_display_list(sizeof(*mtx));
    if (mtx == NULL) return;
    create_dl_identity_matrix();
    guOrtho(mtx, -16.0f, SCREEN_WIDTH + 16, 0, SCREEN_HEIGHT, -10.0f, 10.0f, 1.0f);
    gSPPerspNormalize(gDisplayListHead++, 0xFFFF);
    gSPMatrix(gDisplayListHead++, VIRTUAL_TO_PHYSICAL(mtx), G_MTX_PROJECTION | G_MTX_MUL | G_MTX_NOPUSH);
#else
    create_dl_ortho_matrix();
#endif

    if (!gCurrentArea->camera->cutscene && sCurrPlayMode != PLAY_MODE_PAUSED) {
        if (sCurrPlayMode == PLAY_MODE_NORMAL) update_hud_animation();
        gSPDisplayList(gDisplayListHead++, dl_rgba16_text_begin);
        if (flags & HUD_DISPLAY_FLAG_STAR_COUNT) draw_counter(&sHud.stars, GLYPH_STAR, 29, FALSE);
        if (flags & HUD_DISPLAY_FLAG_COIN_COUNT) draw_counter(&sHud.coins, GLYPH_COIN, SCREEN_HEIGHT - 50, TRUE);
        if (flags & HUD_DISPLAY_FLAG_STAR_BITS) draw_counter(&sHud.bits, GLYPH_STAR_BIT, SCREEN_HEIGHT - 29, TRUE);
#ifdef ENABLE_LIVES
        if (flags & HUD_DISPLAY_FLAG_LIVES) draw_counter(&sHud.lives, GLYPH_MARIO_HEAD, SCREEN_HEIGHT - 29, FALSE);
#endif
        if (flags & HUD_DISPLAY_FLAG_CAMERA_AND_POWER) {
            draw_life_meter();
            draw_camera_status();
        }
#ifdef BREATH_METER
        if (flags & HUD_DISPLAY_FLAG_BREATH_METER) draw_air_meter();
#endif
        gSPDisplayList(gDisplayListHead++, dl_rgba16_text_end);
    }
    if (gCurrentArea->camera->mode == CAMERA_MODE_INSIDE_CANNON) render_hud_cannon_reticle();
    if (flags & HUD_DISPLAY_FLAG_KEYS) render_hud_keys();
    if (flags & HUD_DISPLAY_FLAG_TIMER) render_hud_timer();
#ifdef VANILLA_STYLE_CUSTOM_DEBUG
    if (gCustomDebugMode) render_debug_mode();
#endif
}
