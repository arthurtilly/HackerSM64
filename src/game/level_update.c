#include <ultra64.h>

#include "sm64.h"
#include "seq_ids.h"
#include "dialog_ids.h"
#include "audio/external.h"
#include "audio/synthesis.h"
#include "debugger/assert.h"
#include "game_init.h"
#include "hud.h"
#include "level_update.h"
#include "main.h"
#include "engine/math_util.h"
#include "engine/graph_node.h"
#include "area.h"
#include "save_file.h"
#include "sound_init.h"
#include "mario.h"
#include "camera.h"
#include "object_list_processor.h"
#include "ingame_menu.h"
#include "obj_behaviors.h"
#include "save_file.h"
#if MULTILANG
#include "memory.h"
#include "eu_translation.h"
#include "segment_symbols.h"
#endif
#include "level_table.h"
#include "course_table.h"
#include "rumble_init.h"
#include "puppyprint.h"
#include "level_commands.h"
#include "debug.h"

#include "config.h"

// HACKERSM64_DO: Make these ifdefs better
const char *credits01[] = { "1GAME DIRECTOR", "SHIGERU MIYAMOTO" };
const char *credits02[] = { "2ASSISTANT DIRECTORS", "YOSHIAKI KOIZUMI", "TAKASHI TEZUKA" };
const char *credits03[] = { "2SYSTEM PROGRAMMERS", "YASUNARI NISHIDA", "YOSHINORI TANIMOTO" };
const char *credits04[] = { "3PROGRAMMERS", "HAJIME YAJIMA", "DAIKI IWAMOTO", "TOSHIO IWAWAKI" };

#if defined(VERSION_JP) || defined(VERSION_SH)

const char *credits05[] = { "1CAMERA PROGRAMMER", "TAKUMI KAWAGOE" };
const char *credits06[] = { "1MARIO FACE PROGRAMMER", "GILES GODDARD" };
const char *credits07[] = { "2COURSE DIRECTORS", "YOICHI YAMADA", "YASUHISA YAMAMURA" };
const char *credits08[] = { "2COURSE DESIGNERS", "KENTA USUI", "NAOKI MORI" };
const char *credits09[] = { "3COURSE DESIGNERS", "YOSHIKI HARUHANA", "MAKOTO MIYANAGA", "KATSUHIKO KANNO" };
const char *credits10[] = { "1SOUND COMPOSER", "KOJI KONDO" };

// Shindou combines sound effects and sound programmer in order to make room for Mario voice and Peach voice
const char *credits11[] = { "4SOUND EFFECTS", "SOUND PROGRAMMER", "YOJI INAGAKI", "HIDEAKI SHIMIZU" };
const char *credits12[] = { "23D ANIMATORS", "YOSHIAKI KOIZUMI", "SATORU TAKIZAWA" };
const char *credits13[] = { "1CG DESIGNER", "MASANAO ARIMOTO" };
const char *credits14[] = { "3TECHNICAL SUPPORT", "TAKAO SAWANO", "HIROHITO YOSHIMOTO", "HIROTO YADA" };
const char *credits15[] = { "1TECHNICAL SUPPORT", "SGI. 64PROJECT STAFF" };
const char *credits16[] = { "2PROGRESS MANAGEMENT", "KIMIYOSHI FUKUI", "KEIZO KATO" };

#else // VERSION_US || VERSION_EU

// US and EU combine camera programmer and Mario face programmer...
const char *credits05[] = { "4CAMERA PROGRAMMER", "MARIO FACE PROGRAMMER", "TAKUMI KAWAGOE", "GILES GODDARD" };
const char *credits06[] = { "2COURSE DIRECTORS", "YOICHI YAMADA", "YASUHISA YAMAMURA" };
const char *credits07[] = { "2COURSE DESIGNERS", "KENTA USUI", "NAOKI MORI" };
const char *credits08[] = { "3COURSE DESIGNERS", "YOSHIKI HARUHANA", "MAKOTO MIYANAGA", "KATSUHIKO KANNO" };

#ifdef VERSION_US
const char *credits09[] = { "1SOUND COMPOSER", "KOJI KONDO" };
// ...as well as sound effects and sound programmer in order to make room for screen text writer, Mario voice, and Peach voice
const char *credits10[] = { "4SOUND EFFECTS", "SOUND PROGRAMMER", "YOJI INAGAKI", "HIDEAKI SHIMIZU" }; 
const char *credits11[] = { "23-D ANIMATORS", "YOSHIAKI KOIZUMI", "SATORU TAKIZAWA" };
const char *credits12[] = { "1ADDITIONAL GRAPHICS", "MASANAO ARIMOTO" };
const char *credits13[] = { "3TECHNICAL SUPPORT", "TAKAO SAWANO", "HIROHITO YOSHIMOTO", "HIROTO YADA" };
const char *credits14[] = { "1TECHNICAL SUPPORT", "SGI N64 PROJECT STAFF" };
const char *credits15[] = { "2PROGRESS MANAGEMENT", "KIMIYOSHI FUKUI", "KEIZO KATO" };
const char *credits16[] = { "5SCREEN TEXT WRITER", "TRANSLATION", "LESLIE SWAN", "MINA AKINO", "HIRO YAMADA" }; 
#else // VERSION_EU
// ...as well as sound composer, sound effects, and sound programmer, and...
const char *credits09[] = { "7SOUND COMPOSER", "SOUND EFFECTS", "SOUND PROGRAMMER", "KOJI KONDO", "YOJI INAGAKI", "HIDEAKI SHIMIZU" };
// ...3D animators and additional graphics in order to make room for screen text writer(s), Mario voice, and Peach voice
const char *credits10[] = { "63-D ANIMATORS", "ADDITIONAL GRAPHICS", "YOSHIAKI KOIZUMI", "SATORU TAKIZAWA", "MASANAO ARIMOTO" };
const char *credits11[] = { "3TECHNICAL SUPPORT", "TAKAO SAWANO", "HIROHITO YOSHIMOTO", "HIROTO YADA" };
const char *credits12[] = { "1TECHNICAL SUPPORT", "SGI N64 PROJECT STAFF" };
const char *credits13[] = { "2PROGRESS MANAGEMENT", "KIMIYOSHI FUKUI", "KEIZO KATO" };
const char *credits14[] = { "5SCREEN TEXT WRITER", "ENGLISH TRANSLATION", "LESLIE SWAN", "MINA AKINO", "HIRO YAMADA" };
const char *credits15[] = { "4SCREEN TEXT WRITER", "FRENCH TRANSLATION", "JULIEN BARDAKOFF", "KENJI HARAGUCHI" };
const char *credits16[] = { "4SCREEN TEXT WRITER", "GERMAN TRANSLATION", "THOMAS GOERG", "THOMAS SPINDLER" };
#endif

#endif

const char *credits17[] = { "4MARIO VOICE", "PEACH VOICE", "CHARLES MARTINET", "LESLIE SWAN" };

#if defined(VERSION_JP) || defined(VERSION_SH)
const char *credits18[] = { "3SPECIAL THANKS TO", "JYOHO KAIHATUBU", "ALL NINTENDO", "MARIO CLUB STAFF" };
#else // VERSION_US | VERSION_EU
const char *credits18[] = { "3SPECIAL THANKS TO", "EAD STAFF", "ALL NINTENDO PERSONNEL", "SUPER MARIO CLUB STAFF" };
#endif

const char *credits19[] = { "1PRODUCER", "SHIGERU MIYAMOTO" };
const char *credits20[] = { "1EXECUTIVE PRODUCER", "HIROSHI YAMAUCHI" };

static const struct CreditsCameraPoint sBobCreditsCamera[] = {
    { 30, { 5984, 3255, 4975 }, { 5817, 3306, 4507 } },
    { 40, { 4423, 3315, 1888 }, { 4025, 3378, 1593 } },
    { 50, { 776, 2740, -1825 }, { 1088, 2652, -2205 } },
    { 60, { -146, 3894, -3167 }, { 205, 3959, -3517 } },
    { 60, { 741, 4387, -5474 }, { 1231, 4400, -5649 } },
};

static const struct CreditsCameraPoint sWfCreditsCamera[] = {
    { 30, { -301, 1399, 2643 }, { -249, 1484, 2153 } },
    { 40, { -182, 2374, 4572 }, { -200, 2470, 4082 } },
    { 40, { 4696, 3864, 413 }, { 4200, 3916, 370 } },
    { 40, { 1738, 4891, -1516 }, { 1523, 4976, -1072 } },
    { 40, { 1783, 4891, -1516 }, { 1523, 4976, -1072 } },
};

static const struct CreditsCameraPoint sJrbCreditsCamera[] = {
    { 50, { 5538, -4272, 2376 }, { 5261, -4683, 2443 } },
    { 50, { 5997, -3303, 2261 }, { 5726, -3675, 2456 } },
    { 50, { 6345, -3255, 2179 }, { 6268, -2817, 2409 } },
    { 50, { 6345, -3255, 2179 }, { 6596, -2866, 2369 } },
    { 50, { 6694, -3203, 2116 }, { 7186, -3153, 2041 } },
};

static const struct CreditsCameraPoint sCcmSlideCreditsCamera[] = {
    { 50, { -6324, 6745, -5626 }, { -5911, 6758, -5908 } },
    { 50, { -6324, 6745, -5626 }, { -5911, 6758, -5908 } },
    { 50, { -6108, 6762, -5770 }, { -5652, 6814, -5968 } },
    { 50, { -5771, 6787, -5962 }, { -5277, 6801, -6043 } },
    { 50, { -5672, 6790, -5979 }, { -5179, 6804, -6060 } },
};

static const struct CreditsCameraPoint sBbhCreditsCamera[] = {
    { 50, { 1088, 341, 2447 }, { 1160, 263, 1958 } },
    { 50, { 1338, 610, 2808 }, { 1034, 472, 2436 } },
    { 50, { 2267, 1612, 2966 }, { 1915, 1833, 2688 } },
    { 50, { 2296, 1913, 2990 }, { 2134, 2316, 2742 } },
};

static const struct CreditsCameraPoint sHmcCreditsCamera[] = {
    { 210, { -5952, 1807, -5882 }, { -5952, 1884, -6376 } },
    { 58, { -5623, 1749, -4863 }, { -5891, 1711, -5283 } },
    { 30, { -5472, 1955, -2520 }, { -5595, 1699, -2108 } },
    { 31, { -5544, 1187, -1085 }, { -5546, 794, -777 } },
    { 31, { -5547, 391, -721 }, { -5548, -85, -572 } },
};

static const struct CreditsCameraPoint sThiWigglerCreditsCamera[] = {
    { 50, { -1411, 2474, -1276 }, { -1053, 2512, -928 } },
    { 50, { -1606, 2479, -434 }, { -1234, 2377, -114 } },
    { 50, { -1170, 2122, 1337 }, { -758, 2147, 1054 } },
};

static const struct CreditsCameraPoint sVolcanoCreditsCamera[] = {
    { 50, { -1445, 1094, 1617 }, { -1500, 757, 1251 } },
    { 50, { -1509, 649, 871 }, { -1401, 439, 431 } },
    { 50, { -1133, 420, -248 }, { -749, 270, -532 } },
    { 50, { -778, 359, -1052 }, { -396, 270, -1363 } },
    { 50, { -565, 260, -1730 }, { -321, 143, -2151 } },
    { 50, { 1274, 473, -275 }, { 1002, 460, -694 } },
};

static const struct CreditsCameraPoint sSslCreditsCamera[] = {
    { 50, { -4262, 4658, -5015 }, { -4083, 4277, -4745 } },
    { 50, { -3274, 2963, -4661 }, { -2975, 2574, -4759 } },
    { 50, { -2568, 812, -6528 }, { -2343, 736, -6088 } },
    { 50, { -414, 660, -7232 }, { -535, 572, -6755 } },
    { 50, { 1466, 660, -6898 }, { 1311, 597, -6427 } },
    { 50, { 2724, 660, -6298 }, { 2448, 612, -5884 } },
};

static const struct CreditsCameraPoint sDddCreditsCamera[] = {
    { 50, { -874, -4933, 366 }, { -1276, -4683, 622 } },
    { 50, { -1463, -4782, 963 }, { -1858, -4407, 1097 } },
    { 50, { -1893, -4684, 1303 }, { -2324, -4332, 1318 } },
    { 50, { -2818, -4503, 1583 }, { -3138, -4048, 1434 } },
    { 50, { -4095, -2924, 730 }, { -4353, -2444, 533 } },
    { 50, { -4737, -1594, -63 }, { -4807, -1169, -436 } },
    { 50, { -4681, -1084, -623 }, { -4665, -664, -1007 } },
};

static const struct CreditsCameraPoint sSlCreditsCamera[] = {
    { 50, { 939, 6654, 6196 }, { 875, 6411, 5763 } },
    { 50, { 1873, 5160, 3714 }, { 1659, 4951, 3313 } },
    { 50, { 3120, 3564, 1314 }, { 2630, 3565, 1215 } },
    { 50, { 2881, 4231, 573 }, { 2417, 4056, 639 } },
};

static const struct CreditsCameraPoint sWdwCreditsCamera[] = {
    { 50, { 3927, 2573, 3685 }, { 3637, 2460, 3294 } },
    { 50, { 2389, 2054, 1210 }, { 1984, 2067, 918 } },
    { 50, { 2309, 2069, 22 }, { 1941, 2255, -261 } },
    { 50, { 2122, 2271, -979 }, { 1779, 2587, -1158 } },
};

static const struct CreditsCameraPoint sTtmCreditsCamera[] = {
    { 50, { 386, 2535, 644 }, { 751, 2434, 318 } },
    { 50, { 1105, 2576, 918 }, { 768, 2382, 603 } },
    { 60, { 3565, 2261, 2098 }, { 3115, 2086, 1969 } },
    { 30, { 6715, -2791, 4554 }, { 6370, -3108, 4727 } },
    { 50, { 3917, -3130, 3656 }, { 4172, -3385, 4001 } },
    { 50, { 3917, -3130, 3656 }, { 4172, -3385, 4001 } },
};

static const struct CreditsCameraPoint sThiHugeCreditsCamera[] = {
    { 70, { 6990, -1000, -4858 }, { 7022, -965, -5356 } },
    { 40, { 7886, -1055, 2878 }, { 7799, -915, 2405 } },
    { 60, { 1952, -1481, 10920 }, { 1878, -1137, 10568 } },
    { 50, { -1684, -219, 2819 }, { -1931, -308, 2394 } },
    { 50, { -2427, -131, 2755 }, { -2066, -386, 2521 } },
    { 50, { -3246, 416, 3286 }, { -2875, 182, 3045 } },
    { 50, { -3246, 416, 3286 }, { -2875, 182, 3045 } },
};

static const struct CreditsCameraPoint sTtcCreditsCamera[] = {
    { 50, { -1724, 277, -994 }, { -1554, 742, -1063 } },
    { 50, { -1720, 456, -995 }, { -1245, 571, -1102 } },
    { 50, { -1655, 810, -1014 }, { -1220, 603, -1151 } },
    { 50, { -1753, 883, -1009 }, { -1412, 520, -1053 } },
};

static const struct CreditsCameraPoint sRrCreditsCamera[] = {
    { 50, { -1818, 4036, 97 }, { -1376, 3885, -81 } },
    { 50, { -575, 3460, -505 }, { -146, 3343, -734 } },
    { 50, { 1191, 3611, -1134 }, { 1570, 3446, -1415 } },
    { 50, { 2701, 3777, -3686 }, { 2794, 3627, -3218 } },
};

static const struct CreditsCameraPoint sSaCreditsCamera[] = {
    { 50, { -295, -396, -585 }, { -175, -594, -142 } },
    { 50, { -295, -396, -585 }, { -175, -594, -142 } },
    { 50, { -292, -856, -573 }, { -195, -956, -92 } },
    { 50, { -312, -856, -541 }, { -572, -956, -150 } },
    { 50, { 175, -856, -654 }, { -307, -956, -537 } },
};

static const struct CreditsCameraPoint sCotmcCreditsCamera[] = {
    { 50, { -296, 495, 1607 }, { -176, 483, 2092 } },
    { 50, { -430, 541, 654 }, { -122, 392, 1019 } },
    { 50, { -466, 601, -359 }, { -268, 450, -792 } },
    { 50, { -217, 433, -1549 }, { -172, 399, -2046 } },
    { 50, { -95, 366, -2922 }, { -51, 355, -3420 } },
};

static const struct CreditsCameraPoint sDddSubCreditsCamera[] = {
    { 50, { 12848, 2171, 5028 }, { 12704, 2183, 4549 } },
    { 50, { 12740, 1182, 4596 }, { 12519, 838, 4308 } },
    { 50, { 13199, 813, 3257 }, { 12966, 749, 2819 } },
    { 50, { 13873, 648, 1060 }, { 13471, 660, 763 } },
    { 50, { 12836, 774, 113 }, { 12386, 885, -75 } },
};

static const struct CreditsCameraPoint sCcmOutsideCreditsCamera[] = {
    { 50, { 1427, -1387, 5409 }, { 958, -1481, 5262 } },
    { 50, { -1646, -1536, 4526 }, { -2123, -1600, 4391 } },
    { 50, { -3852, -1448, 3913 }, { -3957, -1401, 3426 } },
    { 50, { -5199, -1366, 1886 }, { -4730, -1215, 1795 } },
};

#define CREDITS_SHOT(text, path) ARRAY_COUNT(path), text, path
struct CreditsEntry sCreditsSequence[] = {
    { LEVEL_CASTLE_GROUNDS, 1, 1, -128, { 0, 8000, 0 }, 0, NULL, NULL },
    { LEVEL_BOB, 1, 1, 117, { 713, 3918, -3889 }, CREDITS_SHOT(credits01, sBobCreditsCamera) },
    { LEVEL_WF, 1, 50, 46, { 347, 5376, 326 }, CREDITS_SHOT(credits02, sWfCreditsCamera) },
    { LEVEL_JRB, 1, 18, 22, { 3800, -4840, 2727 }, CREDITS_SHOT(credits03, sJrbCreditsCamera) },
    { LEVEL_CCM, 2, 34, 25, { -5464, 6656, -6575 }, CREDITS_SHOT(credits04, sCcmSlideCreditsCamera) },
    { LEVEL_BBH, 1, 1, 60, { 257, 1922, 2580 }, CREDITS_SHOT(credits05, sBbhCreditsCamera) },
    { LEVEL_HMC, 1, -15, 123, { -6469, 1616, -6054 }, CREDITS_SHOT(credits06, sHmcCreditsCamera) },
    { LEVEL_THI, 3, 17, -32, { 508, 1024, 1942 }, CREDITS_SHOT(credits07, sThiWigglerCreditsCamera) },
    { LEVEL_LLL, 2, 33, 124, { -73, 82, -1467 }, CREDITS_SHOT(credits08, sVolcanoCreditsCamera) },
    { LEVEL_SSL, 1, 65, 98, { -5906, 1024, -2576 }, CREDITS_SHOT(credits09, sSslCreditsCamera) },
    { LEVEL_DDD, 1, 50, 47, { -4884, -4607, -272 }, CREDITS_SHOT(credits10, sDddCreditsCamera) },
    { LEVEL_SL, 1, 17, -34, { 1925, 3328, 563 }, CREDITS_SHOT(credits11, sSlCreditsCamera) },
    { LEVEL_WDW, 1, 33, 105, { -537, 1850, 1818 }, CREDITS_SHOT(credits12, sWdwCreditsCamera) },
    { LEVEL_TTM, 1, 2, -33, { 2613, 313, 1074 }, CREDITS_SHOT(credits13, sTtmCreditsCamera) },
    { LEVEL_THI, 1, 51, 54, { -2609, 512, 856 }, CREDITS_SHOT(credits14, sThiHugeCreditsCamera) },
    { LEVEL_TTC, 1, 17, -72, { -1304, -71, -967 }, CREDITS_SHOT(credits15, sTtcCreditsCamera) },
    { LEVEL_RR, 1, 33, 64, { 1565, 1024, -148 }, CREDITS_SHOT(credits16, sRrCreditsCamera) },
    { LEVEL_SA, 1, 1, 24, { -1050, -1330, -1559 }, CREDITS_SHOT(credits17, sSaCreditsCamera) },
    { LEVEL_COTMC, 1, 49, -16, { -254, 415, -6045 }, CREDITS_SHOT(credits18, sCotmcCreditsCamera) },
    { LEVEL_DDD, 1, -111, -64, { 12140, 1185, -104 }, CREDITS_SHOT(credits19, sDddSubCreditsCamera) },
    { LEVEL_CCM, 1, 33, 31, { 3169, -4607, 5240 }, CREDITS_SHOT(credits20, sCcmOutsideCreditsCamera) },
    { LEVEL_CASTLE_GROUNDS, 1, 1, -128, { 0, 906, -1200 }, 0, NULL, NULL },
    { LEVEL_NONE, 0, 1, 0, { 0, 0, 0 }, 0, NULL, NULL },
};
#undef CREDITS_SHOT

struct MarioState gMarioStates[1];
struct HudDisplay gHudDisplay;
s16 sCurrPlayMode;
s16 sTransitionTimer;
void (*sTransitionUpdate)(s16 *);
struct WarpDest sWarpDest;
s16 sSpecialWarpDest;
s16 sDelayedWarpOp;
s16 sDelayedWarpTimer;
s16 sSourceWarpNodeId;
s32 sDelayedWarpArg;
s8 sTimerRunning;
s8 gNeverEnteredCastle;
// Prevent multiple 100 coin stars from spawning
u8 g100CoinStarSpawned = FALSE;

struct MarioState *gMarioState = &gMarioStates[0];
s8 sWarpCheckpointActive = FALSE;

u16 level_control_timer(s32 timerOp) {
    switch (timerOp) {
        case TIMER_CONTROL_SHOW:
            gHudDisplay.flags |= HUD_DISPLAY_FLAG_TIMER;
            sTimerRunning = FALSE;
            gHudDisplay.timer = 0;
            break;

        case TIMER_CONTROL_START:
            sTimerRunning = TRUE;
            break;

        case TIMER_CONTROL_STOP:
            sTimerRunning = FALSE;
            break;

        case TIMER_CONTROL_HIDE:
            gHudDisplay.flags &= ~HUD_DISPLAY_FLAG_TIMER;
            sTimerRunning = FALSE;
            gHudDisplay.timer = 0;
            break;
    }

    return gHudDisplay.timer;
}

u32 pressed_pause(void) {
    u32 dialogActive = get_dialog_id() >= 0;
    u32 intangible = (gMarioState->action & ACT_FLAG_INTANGIBLE) != 0;

#ifdef PUPPYPRINT_DEBUG
#ifdef BETTER_REVERB
    if (sPPDebugPage == PUPPYPRINT_PAGE_RAM || sPPDebugPage == PUPPYPRINT_PAGE_LEVEL_SELECT || sPPDebugPage == PUPPYPRINT_PAGE_BETTER_REVERB) {
#else
    if (sPPDebugPage == PUPPYPRINT_PAGE_RAM || sPPDebugPage == PUPPYPRINT_PAGE_LEVEL_SELECT) {
#endif
        return FALSE;
    }
#endif

    if (!intangible && !dialogActive && !gWarpTransition.isActive && sDelayedWarpOp == WARP_OP_NONE
        && (gPlayer1Controller->buttonPressed & START_BUTTON)) {
        return TRUE;
    }

    return FALSE;
}

void set_play_mode(s16 playMode) {
    sCurrPlayMode = playMode;
}

void warp_special(s32 arg) {
    set_play_mode(PLAY_MODE_CHANGE_LEVEL);
    sSpecialWarpDest = arg;
}

void fade_into_special_warp(u32 arg, u32 color) {
    if (color != 0) {
        color = 0xFF;
    }

    fadeout_music(190);
    play_transition(WARP_TRANSITION_FADE_INTO_COLOR, 0x10, color, color, color);
    level_set_transition(30, NULL);

    warp_special(arg);
}

void load_level_init_text(u32 arg) {
    s32 gotAchievement;
    u32 dialogID = gCurrentArea->dialog[arg];

    switch (dialogID) {
        case DIALOG_129:
            gotAchievement = save_file_get_flags() & SAVE_FLAG_HAVE_VANISH_CAP;
            break;

        case DIALOG_130:
            gotAchievement = save_file_get_flags() & SAVE_FLAG_HAVE_METAL_CAP;
            break;

        case DIALOG_131:
            gotAchievement = save_file_get_flags() & SAVE_FLAG_HAVE_WING_CAP;
            break;

        case (u8)DIALOG_NONE: // 255, cast value to u8 to match (-1)
            gotAchievement = TRUE;
            break;

        default:
            gotAchievement =
                save_file_get_star_flags(gCurrSaveFileNum - 1, COURSE_NUM_TO_INDEX(gCurrCourseNum));
            break;
    }

    if (!gotAchievement) {
        level_set_transition(-1, NULL);
        create_dialog_box(dialogID);
    }
}

void set_mario_initial_cap_powerup(struct MarioState *m) {
    u32 capCourseIndex = gCurrCourseNum - COURSE_CAP_COURSES;

    switch (capCourseIndex) {
        case COURSE_COTMC - COURSE_CAP_COURSES:
            m->flags |= MARIO_METAL_CAP | MARIO_CAP_ON_HEAD;
            m->capTimer = 600;
            break;

        case COURSE_TOTWC - COURSE_CAP_COURSES:
            m->flags |= MARIO_WING_CAP | MARIO_CAP_ON_HEAD;
            m->capTimer = 1200;
            break;

        case COURSE_VCUTM - COURSE_CAP_COURSES:
            m->flags |= MARIO_VANISH_CAP | MARIO_CAP_ON_HEAD;
            m->capTimer = 600;
            break;
    }
}

void set_mario_initial_action(struct MarioState *m, u32 spawnType, u32 actionArg) {
    switch (spawnType) {
        case MARIO_SPAWN_DOOR_WARP:
            set_mario_action(m, ACT_WARP_DOOR_SPAWN, actionArg);
            break;
        case MARIO_SPAWN_IDLE:
            set_mario_action(m, ACT_IDLE, 0);
            break;
        case MARIO_SPAWN_PIPE:
            set_mario_action(m, ACT_EMERGE_FROM_PIPE, 0);
            break;
        case MARIO_SPAWN_WARP_PIPE:
            set_mario_action(m, ACT_EXIT_PIPE, 0);
            break;
        case MARIO_SPAWN_TELEPORT:
            set_mario_action(m, ACT_TELEPORT_FADE_IN, 0);
            break;
        case MARIO_SPAWN_INSTANT_ACTIVE:
            set_mario_action(m, ACT_IDLE, 0);
            break;
        case MARIO_SPAWN_GALAXY_FLY_IN:
            set_mario_action(m, m->area->flyIn ? ACT_GALAXY_FLY_IN : ACT_IDLE, 0);
            break;
        case MARIO_SPAWN_AIRBORNE:
            set_mario_action(m, ACT_SPAWN_NO_SPIN_AIRBORNE, 0);
            break;
        case MARIO_SPAWN_HARD_AIR_KNOCKBACK:
            set_mario_action(m, ACT_HARD_BACKWARD_AIR_KB, 0);
            break;
        case MARIO_SPAWN_SPIN_AIRBORNE_CIRCLE:
            set_mario_action(m, ACT_SPAWN_SPIN_AIRBORNE, 0);
            break;
        case MARIO_SPAWN_DEATH:
            set_mario_action(m, ACT_FALLING_DEATH_EXIT, 0);
            break;
        case MARIO_SPAWN_SPIN_AIRBORNE:
            set_mario_action(m, ACT_SPAWN_SPIN_AIRBORNE, 0);
            break;
        case MARIO_SPAWN_FLYING:
            set_mario_action(m, ACT_FLYING, 2);
            break;
        case MARIO_SPAWN_SWIMMING:
            set_mario_action(m, ACT_WATER_IDLE, 1);
            break;
        case MARIO_SPAWN_PAINTING_STAR_COLLECT:
            set_mario_action(m, ACT_EXIT_AIRBORNE, 0);
            break;
        case MARIO_SPAWN_PAINTING_DEATH:
            set_mario_action(m, ACT_DEATH_EXIT, 0);
            break;
        case MARIO_SPAWN_AIRBORNE_STAR_COLLECT:
            set_mario_action(m, ACT_FALLING_EXIT_AIRBORNE, 0);
            break;
        case MARIO_SPAWN_AIRBORNE_DEATH:
            set_mario_action(m, ACT_UNUSED_DEATH_EXIT, 0);
            break;
        case MARIO_SPAWN_LAUNCH_STAR_COLLECT:
            set_mario_action(m, ACT_SPECIAL_EXIT_AIRBORNE, 0);
            break;
        case MARIO_SPAWN_LAUNCH_DEATH:
            set_mario_action(m, ACT_SPECIAL_DEATH_EXIT, 0);
            break;
    }

#ifdef PREVENT_DEATH_LOOP
    if (m->isDead) {
        m->health = MARIO_MAX_HEALTH;
        m->isDead = FALSE;
    }
#endif

    set_mario_initial_cap_powerup(m);
}

static void start_area_audio(void) {
#ifdef BETTER_REVERB
    gBetterReverbPresetValue = gCurrentArea->betterReverbPreset;
#endif
    if (gMarioState->action == ACT_GALAXY_FLY_IN) {
        sound_reset(gCurrentArea->musicParam);
    } else {
        set_background_music(gCurrentArea->musicParam, gCurrentArea->musicParam2, 0);
    }
}

void init_mario_after_warp(void) {
    struct Object *object = get_destination_warp_object(sWarpDest.nodeId);
    assertf(object, "No dest warp object found for: 0x%02X", sWarpDest.nodeId);

    u32 marioSpawnType = get_mario_spawn_type(object);

    if (gMarioState->action != ACT_UNINITIALIZED) {
        s16 yaw = object->oMoveAngleYaw;
        Vec3f pos;
        vec3_copy(pos, &object->oPosVec);
        if (marioSpawnType == MARIO_SPAWN_WARP_PIPE) {
            obj_add_up(object, pos, WARP_PIPE_HEIGHT(object->oBehParams));
        }
        if (marioSpawnType == MARIO_SPAWN_DOOR_WARP) {
            if (sWarpDest.arg & WARP_FLAG_DOOR_FLIP_MARIO) yaw += 0x8000;
            Vec3f forward;
            obj_yaw_direction(object, forward, yaw);
            vec3_scale(forward, 300.0f);
            vec3_add(pos, forward);
        }
        vec3f_to_vec3s(gPlayerSpawnInfos[0].startPos, pos);
        vec3s_set(gPlayerSpawnInfos[0].startAngle, 0, yaw, 0);

        if (sWarpDest.type == WARP_TYPE_CHANGE_LEVEL || sWarpDest.type == WARP_TYPE_CHANGE_AREA) {
            gPlayerSpawnInfos[0].areaIndex = sWarpDest.areaIdx;
            load_mario_area();
        }

        init_mario();
        gMarioState->faceAngle[1] = obj_yaw_in_frame(gMarioObject, object, yaw);
        set_mario_initial_action(gMarioState, marioSpawnType, sWarpDest.arg);

        gMarioState->interactObj = object;
        gMarioState->usedObj = object;
    }

    if (sWarpDest.arg & WARP_FLAG_CAMERA_PAN) {
        pan_camera_after_warp(gCurrentArea->camera);
    } else {
        reset_camera(gCurrentArea->camera);
        switch (marioSpawnType) {
            case MARIO_SPAWN_DOOR_WARP:
            case MARIO_SPAWN_SPIN_AIRBORNE_CIRCLE:
                play_transition(WARP_TRANSITION_FADE_FROM_CIRCLE, 0x10, 0x00, 0x00, 0x00);
                break;
            case MARIO_SPAWN_TELEPORT:
                play_transition(WARP_TRANSITION_FADE_FROM_COLOR, 0x14, 0xFF, 0xFF, 0xFF);
                break;
            case MARIO_SPAWN_SPIN_AIRBORNE:
                play_transition(WARP_TRANSITION_FADE_FROM_COLOR, 0x1A, 0xFF, 0xFF, 0xFF);
                break;
            case MARIO_SPAWN_FADE_FROM_BLACK:
            case MARIO_SPAWN_GALAXY_FLY_IN:
                play_transition(WARP_TRANSITION_FADE_FROM_COLOR, 0x10, 0x00, 0x00, 0x00);
                break;
            default:
                play_transition(WARP_TRANSITION_FADE_FROM_STAR, 0x10, 0x00, 0x00, 0x00);
                break;
        }
    }
    sWarpDest.type = WARP_TYPE_NOT_WARPING;
    sDelayedWarpOp = WARP_OP_NONE;

    if (gCurrDemoInput == NULL) {
        start_area_audio();

        if (gMarioState->flags & MARIO_METAL_CAP) {
            play_cap_music(SEQUENCE_ARGS(4, SEQ_EVENT_METAL_CAP));
        }

        if (gMarioState->flags & (MARIO_VANISH_CAP | MARIO_WING_CAP)) {
            play_cap_music(SEQUENCE_ARGS(4, SEQ_EVENT_POWERUP));
        }

#ifdef ENABLE_VANILLA_LEVEL_SPECIFIC_CHECKS
        if (gCurrLevelNum == LEVEL_BOB
            && get_current_background_music() != SEQUENCE_ARGS(4, SEQ_LEVEL_SLIDE) && sTimerRunning) {
            play_music(SEQ_PLAYER_LEVEL, SEQUENCE_ARGS(4, SEQ_LEVEL_SLIDE), 0);
        }

        if (sWarpDest.levelNum == LEVEL_CASTLE && sWarpDest.areaIdx == 1
            && (sWarpDest.nodeId == 32)
        ) {
            play_sound(SOUND_MENU_MARIO_CASTLE_WARP, gGlobalSoundSource);
        }

        if (sWarpDest.levelNum == LEVEL_CASTLE_GROUNDS && sWarpDest.areaIdx == 1
            && (sWarpDest.nodeId == 7 || sWarpDest.nodeId == 10 || sWarpDest.nodeId == 20
                || sWarpDest.nodeId == 30)) {
            play_sound(SOUND_MENU_MARIO_CASTLE_WARP, gGlobalSoundSource);
        }
#endif
#ifndef DISABLE_EXIT_COURSE
       if (sWarpDest.arg == WARP_FLAG_EXIT_COURSE) {
            play_sound(SOUND_MENU_MARIO_CASTLE_WARP, gGlobalSoundSource);
        }
#endif
    }
#ifdef PUPPYPRINT_DEBUG
    gPuppyWarp = 0;
    gLastWarpID = sWarpDest.nodeId;
    gPuppyWarpArea = 0;
#endif
}

// used for warps inside one level
void warp_area(void) {
    if (sWarpDest.type != WARP_TYPE_NOT_WARPING) {
        if (sWarpDest.type == WARP_TYPE_CHANGE_AREA) {
            level_control_timer(TIMER_CONTROL_HIDE);
            unload_mario_area();
            load_area(sWarpDest.areaIdx);
        }

        init_mario_after_warp();
    }
}

// used for warps between levels
void warp_level(void) {
    gCurrLevelNum = sWarpDest.levelNum;

    level_control_timer(TIMER_CONTROL_HIDE);

    load_area(sWarpDest.areaIdx);
    init_mario_after_warp();
}

void warp_credits(void) {
    s32 marioAction = ACT_UNINITIALIZED;

    switch (sWarpDest.nodeId) {
        case WARP_NODE_CREDITS_START:
            marioAction = ACT_END_PEACH_CUTSCENE;
            break;

        case WARP_NODE_CREDITS_NEXT:
            sEndCutsceneVp.vp.vscale[0] = 640;
            sEndCutsceneVp.vp.vscale[1] = VIEWPORT_SCALE_Y(360);
            sEndCutsceneVp.vp.vtrans[0] = 640;
            sEndCutsceneVp.vp.vtrans[1] = 480;
            marioAction = ACT_CREDITS_CUTSCENE;
            break;

        case WARP_NODE_CREDITS_END:
            marioAction = ACT_END_WAVING_CUTSCENE;
            break;
    }

    gCurrLevelNum = sWarpDest.levelNum;

    load_area(sWarpDest.areaIdx);

    vec3s_set(gPlayerSpawnInfos[0].startPos, gCurrCreditsEntry->marioPos[0],
              gCurrCreditsEntry->marioPos[1], gCurrCreditsEntry->marioPos[2]);

    vec3s_set(gPlayerSpawnInfos[0].startAngle, 0, 0x100 * gCurrCreditsEntry->marioAngle, 0);

    gPlayerSpawnInfos[0].areaIndex = sWarpDest.areaIdx;

    load_mario_area();
    init_mario();

    set_mario_action(gMarioState, marioAction, 0);

    reset_camera(gCurrentArea->camera);

    sWarpDest.type = WARP_TYPE_NOT_WARPING;
    sDelayedWarpOp = WARP_OP_NONE;

    play_transition(WARP_TRANSITION_FADE_FROM_COLOR, 0x14, 0x00, 0x00, 0x00);

    if (gCurrCreditsEntry == NULL || gCurrCreditsEntry == sCreditsSequence) {
#ifdef BETTER_REVERB
        gBetterReverbPresetValue = gCurrentArea->betterReverbPreset;
#endif
        set_background_music(gCurrentArea->musicParam, gCurrentArea->musicParam2, 0);
    }
}

#ifndef UNLOCK_ALL
static void loop_endless_stairs(struct MarioState *m) {
    if (gCurrLevelNum != LEVEL_CASTLE || gCurrAreaIndex != 2 || m->numStars >= 70
        || m->floor == NULL || m->floor->type != SURFACE_ENDLESS_STAIRS) return;

    Vec3f step = { 0, -205, 410 };
    vec3f_add(m->pos, step);
    vec3f_add(m->prevPos, step);
    m->peakHeight += step[1];
    vec3f_copy(&m->marioObj->oPosVec, m->pos);
    vec3f_copy(m->marioObj->header.gfx.pos, m->pos);
    offset_camera(step);
}
#endif

s16 music_unchanged_through_warp(s16 arg) {
    struct ObjectWarpNode *warpNode = area_get_warp_node(arg);
    assertf(warpNode, "No source warp node found for: 0x%02X", (u8) arg);

    s16 levelNum = warpNode->node.destLevel & 0x7F;

    s16 destArea = warpNode->node.destArea;
    s16 unchanged = TRUE;

#ifdef ENABLE_VANILLA_LEVEL_SPECIFIC_CHECKS
    s16 currBgMusic;
    if (levelNum == LEVEL_BOB && levelNum == gCurrLevelNum && destArea == gCurrAreaIndex) {
        currBgMusic = get_current_background_music();
        if (currBgMusic == SEQUENCE_ARGS(4, SEQ_EVENT_POWERUP | SEQ_VARIATION)
            || currBgMusic == SEQUENCE_ARGS(4, SEQ_EVENT_POWERUP)) {
            unchanged = FALSE;
        }
    } else {
#endif
        if (levelNum != gCurrLevelNum || (u32) destArea >= AREA_COUNT || !gAreas[destArea]) return FALSE;
        u16 destParam1 = gAreas[destArea]->musicParam;
        u16 destParam2 = gAreas[destArea]->musicParam2;
#ifdef BETTER_REVERB
        u16 destParam3 = gAreas[destArea]->betterReverbPreset;
        unchanged = destParam1 == gCurrentArea->musicParam
               && destParam2 == gCurrentArea->musicParam2 && destParam3 == gCurrentArea->betterReverbPreset;
#else
        unchanged = destParam1 == gCurrentArea->musicParam
               && destParam2 == gCurrentArea->musicParam2;
#endif

        if (get_current_background_music() != destParam2) {
            unchanged = FALSE;
        }
#ifdef ENABLE_VANILLA_LEVEL_SPECIFIC_CHECKS
    }
#endif
    return unchanged;
}

/**
 * Set the current warp type and destination level/area/node.
 */
void initiate_warp(s16 destLevel, s16 destArea, s16 destWarpNode, s32 warpFlags) {
    if (destWarpNode >= WARP_NODE_CREDITS_MIN) {
        sWarpDest.type = WARP_TYPE_CHANGE_LEVEL;
    } else if (warpFlags == WARP_FLAG_EXIT_COURSE) {
        sWarpDest.type = WARP_TYPE_CHANGE_LEVEL;
    } else if (destLevel != gCurrLevelNum) {
        sWarpDest.type = WARP_TYPE_CHANGE_LEVEL;
    } else if (destArea != gCurrentArea->index) {
        sWarpDest.type = WARP_TYPE_CHANGE_AREA;
    } else {
        sWarpDest.type = WARP_TYPE_SAME_AREA;
    }

    sWarpDest.levelNum = destLevel;
    sWarpDest.areaIdx = destArea;
    sWarpDest.nodeId = destWarpNode;
    sWarpDest.arg = warpFlags;
}

// From Surface 0xD3 to 0xFC
#define PAINTING_WARP_INDEX_START 0x00 // Value greater than or equal to Surface 0xD3
#define PAINTING_WARP_INDEX_FA 0x2A    // THI Huge Painting index left
#define PAINTING_WARP_INDEX_END 0x2D   // Value less than Surface 0xFD

/**
 * Check if Mario is above and close to a painting warp floor, and return the
 * corresponding warp node.
 */
struct WarpNode *get_painting_warp_node(void) {
    struct WarpNode *warpNode = NULL;
    s32 paintingIndex = gMarioState->floorType - SURFACE_PAINTING_WARP_D3;

    if (paintingIndex >= PAINTING_WARP_INDEX_START && paintingIndex < PAINTING_WARP_INDEX_END) {
        if (paintingIndex < PAINTING_WARP_INDEX_FA
            || obj_height(gMarioObject, gMarioState->pos) - gMarioState->floorHeight < 80.0f) {
            warpNode = &gCurrentArea->paintingWarpNodes[paintingIndex];
        }
    }

    return warpNode;
}

/**
 * Check is Mario has entered a painting, and if so, initiate a warp.
 */
void initiate_painting_warp(void) {
    if (gCurrentArea->paintingWarpNodes != NULL && gMarioState->floor != NULL) {
        struct WarpNode warpNode;
        struct WarpNode *pWarpNode = get_painting_warp_node();

        if (pWarpNode != NULL) {
            if (gMarioState->action & ACT_FLAG_INTANGIBLE) {
                play_painting_eject_sound();
            } else if (pWarpNode->id != 0) {
                warpNode = *pWarpNode;

                if (!(warpNode.destLevel & WARP_NO_CHECKPOINT)) {
                    sWarpCheckpointActive = check_warp_checkpoint(&warpNode);
                }

                initiate_warp(warpNode.destLevel & 0x7F, warpNode.destArea, warpNode.destNode, WARP_FLAGS_NONE);
                check_if_should_set_warp_checkpoint(&warpNode);

                if (sWarpDest.type == WARP_TYPE_SAME_AREA) {
                    sWarpDest.arg |= WARP_FLAG_CAMERA_PAN;
                    return;
                }
                play_transition_after_delay(WARP_TRANSITION_FADE_INTO_COLOR, 30, 255, 255, 255, 45);
                level_set_transition(74, basic_update);

                set_mario_action(gMarioState, ACT_DISAPPEARED, 0);

                gMarioState->marioObj->header.gfx.node.flags &= ~GRAPH_RENDER_ACTIVE;

                play_sound(SOUND_MENU_STAR_SOUND, gGlobalSoundSource);
                fadeout_music(398);

                queue_rumble_data(80, 70);
                queue_rumble_decay(1);
            }
        }
    }
}

static void start_node_warp_transition(s16 type, s16 frames, u8 shade) {
    struct ObjectWarpNode *node = area_get_warp_node(sSourceWarpNodeId);
    if (node && (node->node.destLevel & 0x7F) == gCurrLevelNum && node->node.destArea == gCurrAreaIndex
        && node->node.destNode < WARP_NODE_CREDITS_MIN && sSourceWarpNodeId != WARP_NODE_DEATH
        && gCurrDemoInput == NULL && !(gDebugLevelSelect && (sDelayedWarpOp & WARP_OP_TRIGGERS_LEVEL_SELECT))) {
        sDelayedWarpArg |= WARP_FLAG_CAMERA_PAN;
        sDelayedWarpTimer = 1;
    } else {
        sDelayedWarpTimer = frames;
        play_transition(type, frames, shade, shade, shade);
    }
}

/**
 * If there is not already a delayed warp, schedule one. The source node is
 * based on the warp operation and sometimes Mario's used object.
 * Return the time left until the delayed warp is initiated.
 */
s16 level_trigger_warp(struct MarioState *m, s32 warpOp) {
    s32 fadeMusic = TRUE;

    if (sDelayedWarpOp == WARP_OP_NONE) {
        m->invincTimer = -1;
        sDelayedWarpArg = WARP_FLAGS_NONE;
        sDelayedWarpOp = warpOp;

        switch (warpOp) {
            case WARP_OP_DEMO_NEXT:
            case WARP_OP_DEMO_END:
                sDelayedWarpTimer = 20;
                sSourceWarpNodeId = WARP_NODE_DEFAULT;
                gSavedCourseNum = COURSE_NONE;
                fadeMusic = FALSE;
                play_transition(WARP_TRANSITION_FADE_INTO_STAR, sDelayedWarpTimer, 0x00, 0x00, 0x00);
                break;

            case WARP_OP_CREDITS_END:
                sDelayedWarpTimer = 60;
                sSourceWarpNodeId = WARP_NODE_DEFAULT;
                fadeMusic = FALSE;
                gSavedCourseNum = COURSE_NONE;
                play_transition(WARP_TRANSITION_FADE_INTO_COLOR, sDelayedWarpTimer, 0x00, 0x00, 0x00);
                break;

            case WARP_OP_STAR_EXIT:
                sDelayedWarpTimer = 32;
                sSourceWarpNodeId = WARP_NODE_DEFAULT;
                gSavedCourseNum = COURSE_NONE;
                play_transition(WARP_TRANSITION_FADE_INTO_MARIO, sDelayedWarpTimer, 0x00, 0x00, 0x00);
                break;

            case WARP_OP_DEATH:
                sDelayedWarpTimer = 48;
                sSourceWarpNodeId = WARP_NODE_DEATH;
                play_transition(WARP_TRANSITION_FADE_INTO_BOWSER, sDelayedWarpTimer, 0x00, 0x00, 0x00);
                play_sound(SOUND_MENU_BOWSER_LAUGH, gGlobalSoundSource);
#ifdef PREVENT_DEATH_LOOP
                m->isDead = TRUE;
#endif
                break;

            case WARP_OP_WARP_FLOOR:
                if ((m->floor) && (m->floor->force & 0xFF)) {
                    sSourceWarpNodeId = m->floor->force & 0xFF;
                } else {
                    sSourceWarpNodeId = WARP_NODE_WARP_FLOOR;
                    if (area_get_warp_node(sSourceWarpNodeId) == NULL) {
                        sSourceWarpNodeId = WARP_NODE_DEATH;
                    }
                }

                start_node_warp_transition(WARP_TRANSITION_FADE_INTO_CIRCLE, 20, 0);
                break;

            case WARP_OP_LOOK_UP: // enter totwc
                sSourceWarpNodeId = WARP_NODE_LOOK_UP;
                start_node_warp_transition(WARP_TRANSITION_FADE_INTO_COLOR, 30, 255);
                play_sound(SOUND_MENU_STAR_SOUND, gGlobalSoundSource);
                break;

            case WARP_OP_SPIN_SHRINK: // bbh enter
                sSourceWarpNodeId = GET_BPARAM2(m->usedObj->oBehParams);
                start_node_warp_transition(WARP_TRANSITION_FADE_INTO_COLOR, 30, 255);
                break;

            case WARP_OP_TELEPORT:
                sSourceWarpNodeId = GET_BPARAM2(m->usedObj->oBehParams);
                fadeMusic = !music_unchanged_through_warp(sSourceWarpNodeId);
                start_node_warp_transition(WARP_TRANSITION_FADE_INTO_COLOR, 20, 255);
                break;

            case WARP_OP_WARP_DOOR:
                sDelayedWarpArg = m->actionArg;
                sSourceWarpNodeId = GET_BPARAM2(m->usedObj->oBehParams);
                fadeMusic = !music_unchanged_through_warp(sSourceWarpNodeId);
                start_node_warp_transition(WARP_TRANSITION_FADE_INTO_CIRCLE, 20, 0);
                break;

            case WARP_OP_WARP_OBJECT:
                sSourceWarpNodeId = GET_BPARAM2(m->usedObj->oBehParams);
                fadeMusic = !music_unchanged_through_warp(sSourceWarpNodeId);
                start_node_warp_transition(WARP_TRANSITION_FADE_INTO_STAR, 20, 0);
                break;

            case WARP_OP_CREDITS_START:
                sDelayedWarpTimer = 30;
                play_transition(WARP_TRANSITION_FADE_INTO_COLOR, sDelayedWarpTimer, 0x00, 0x00, 0x00);
                break;

            case WARP_OP_CREDITS_NEXT:
                if (gCurrCreditsEntry == &sCreditsSequence[0]) {
                    sDelayedWarpTimer = 60;
                    play_transition(WARP_TRANSITION_FADE_INTO_COLOR, sDelayedWarpTimer, 0x00, 0x00, 0x00);
                } else {
                    sDelayedWarpTimer = 20;
                    play_transition(WARP_TRANSITION_FADE_INTO_COLOR, sDelayedWarpTimer, 0x00, 0x00, 0x00);
                }
                fadeMusic = FALSE;
                break;
        }

#ifdef ENABLE_LIVES
        if (warpOp == WARP_OP_DEATH || (warpOp == WARP_OP_WARP_FLOOR && sSourceWarpNodeId == WARP_NODE_DEATH)) {
            if (m->numLives > 0) m->numLives--;
            else sDelayedWarpOp = WARP_OP_GAME_OVER;
        }
#endif
        if (fadeMusic && !(sDelayedWarpArg & WARP_FLAG_CAMERA_PAN) && gCurrDemoInput == NULL) {
            fadeout_music((3 * sDelayedWarpTimer / 2) * 8 - 2);
        }
    }

    return sDelayedWarpTimer;
}

/**
 * If a delayed warp is ready, initiate it.
 */
void initiate_delayed_warp(void) {
    struct ObjectWarpNode *warpNode;
    s32 destWarpNode;

#ifdef PUPPYPRINT_DEBUG
    if (gPuppyWarp) {
        initiate_warp(gPuppyWarp, gPuppyWarpArea, 0x0A, 0);
    }
#endif

    if (sDelayedWarpOp != WARP_OP_NONE && --sDelayedWarpTimer == 0) {
        reset_dialog_render_state();

        if (gDebugLevelSelect && (sDelayedWarpOp & WARP_OP_TRIGGERS_LEVEL_SELECT)) {
            warp_special(WARP_SPECIAL_LEVEL_SELECT);
        } else if (gCurrDemoInput != NULL) {
            if (sDelayedWarpOp == WARP_OP_DEMO_END) {
                warp_special(WARP_SPECIAL_INTRO_SPLASH_SCREEN);
            } else {
                warp_special(WARP_SPECIAL_MARIO_HEAD_REGULAR);
            }
        } else {
            switch (sDelayedWarpOp) {
                case WARP_OP_GAME_OVER:
                    save_file_reload();
                    warp_special(WARP_SPECIAL_MARIO_HEAD_DIZZY);
                    break;

                case WARP_OP_CREDITS_END:
                    warp_special(WARP_SPECIAL_ENDING);
                    sound_banks_enable(SEQ_PLAYER_SFX, SOUND_BANKS_ALL & ~SOUND_BANKS_DISABLED_AFTER_CREDITS);
                    break;

                case WARP_OP_DEMO_NEXT:
                    warp_special(WARP_SPECIAL_MARIO_HEAD_REGULAR);
                    break;

                case WARP_OP_CREDITS_START:
                    gCurrCreditsEntry = &sCreditsSequence[0];
                    initiate_warp(gCurrCreditsEntry->levelNum, gCurrCreditsEntry->areaIndex,
                                  WARP_NODE_CREDITS_START, WARP_FLAGS_NONE);
                    break;

                case WARP_OP_CREDITS_NEXT:
                    sound_banks_disable(SEQ_PLAYER_SFX, SOUND_BANKS_ALL);

                    gCurrCreditsEntry++;
                    gCurrActNum = gCurrCreditsEntry->actNum & 0x07;
                    if ((gCurrCreditsEntry + 1)->levelNum == LEVEL_NONE) {
                        destWarpNode = WARP_NODE_CREDITS_END;
                    } else {
                        destWarpNode = WARP_NODE_CREDITS_NEXT;
                    }

                    initiate_warp(gCurrCreditsEntry->levelNum, gCurrCreditsEntry->areaIndex, destWarpNode, WARP_FLAGS_NONE);
                    break;

                default:
                    warpNode = area_get_warp_node(sSourceWarpNodeId);
                    assertf(warpNode, "No source warp node found for: 0x%02X", (u8) sSourceWarpNodeId);

                    initiate_warp(warpNode->node.destLevel & 0x7F, warpNode->node.destArea,
                                  warpNode->node.destNode, sDelayedWarpArg);

                    check_if_should_set_warp_checkpoint(&warpNode->node);
                    if (sWarpDest.type == WARP_TYPE_CHANGE_AREA
                        || (sWarpDest.type == WARP_TYPE_SAME_AREA && !(sWarpDest.arg & WARP_FLAG_CAMERA_PAN))) {
                        level_set_transition(2, NULL);
                    }
                    break;
            }
        }
    }
}

void update_hud_values(void) {
    if (gCurrCreditsEntry == NULL) {
        s16 numHealthWedges = gMarioState->health > 0 ? gMarioState->health >> 8 : 0;
        u16 counters = gCurrentArea && gCurrentArea->zone ? gCurrentArea->zone->hudCounters : 0;

#ifdef BREATH_METER
        s16 numBreathWedges = gMarioState->breath > 0 ? gMarioState->breath >> 8 : 0;
#endif
        COND_BIT(((counters & HUD_DISPLAY_FLAG_COIN_COUNT) || gCurrCourseNum >= COURSE_MIN),
                 gHudDisplay.flags, HUD_DISPLAY_FLAG_COIN_COUNT);
        COND_BIT((gHudDisplay.flags & HUD_DISPLAY_FLAG_STAR_COUNT)
                 && ((counters & HUD_DISPLAY_FLAG_STAR_BITS) || gMarioState->numStarBits),
                 gHudDisplay.flags, HUD_DISPLAY_FLAG_STAR_BITS);

#ifdef ENABLE_LIVES
        if (gMarioState->numLives > MAX_NUM_LIVES) {
            gMarioState->numLives = MAX_NUM_LIVES;
        }
#endif

        if (gMarioState->numCoins > MAX_NUM_COINS) {
            gMarioState->numCoins = MAX_NUM_COINS;
        }

        gHudDisplay.coins = gMarioState->numCoins;
        gHudDisplay.stars = gMarioState->numStars;
        gHudDisplay.lives = gMarioState->numLives;
        gHudDisplay.keys = gMarioState->numKeys;

        if (numHealthWedges > gHudDisplay.wedges) {
            play_sound(SOUND_MENU_POWER_METER, gGlobalSoundSource);
        }
        gHudDisplay.wedges = numHealthWedges;

#ifdef BREATH_METER
        gHudDisplay.breath = numBreathWedges;
        COND_BIT((gMarioState->breath > 0), gHudDisplay.flags, HUD_DISPLAY_FLAG_BREATH_METER);
#endif
    }
}

/**
 * Update objects, HUD, and camera. This update function excludes things like
 * endless staircase, warps, pausing, etc. This is used when entering a painting,
 * presumably to allow painting and camera updating while avoiding triggering the
 * warp twice.
 */
void basic_update(void) {
    area_update_objects();
    update_hud_values();

    if (gCurrentArea != NULL) {
        update_camera(gCurrentArea->camera);
    }
}

s32 play_mode_normal(void) {
#ifndef DISABLE_DEMO
    if (gCurrDemoInput != NULL) {
        print_intro_text();
        if (gPlayer1Controller->buttonPressed & END_DEMO) {
            level_trigger_warp(gMarioState, gCurrLevelNum == LEVEL_PSS ? WARP_OP_DEMO_END : WARP_OP_DEMO_NEXT);
        } else if (!gWarpTransition.isActive && sDelayedWarpOp == WARP_OP_NONE
                   && (gPlayer1Controller->buttonPressed & START_BUTTON)) {
            level_trigger_warp(gMarioState, WARP_OP_DEMO_NEXT);
        }
    }
#endif

    warp_area();
#ifndef UNLOCK_ALL
    loop_endless_stairs(gMarioState);
#endif

#ifdef PUPPYPRINT_DEBUG
#ifdef BETTER_REVERB
    if (sPPDebugPage != PUPPYPRINT_PAGE_RAM && sPPDebugPage != PUPPYPRINT_PAGE_LEVEL_SELECT && sPPDebugPage != PUPPYPRINT_PAGE_BETTER_REVERB) {
#else
    if (sPPDebugPage != PUPPYPRINT_PAGE_RAM && sPPDebugPage != PUPPYPRINT_PAGE_LEVEL_SELECT) {
#endif
        if (sTimerRunning && gHudDisplay.timer < 17999) {
            gHudDisplay.timer++;
        }
        area_update_objects();
    }
#else
    if (sTimerRunning && gHudDisplay.timer < 17999) {
        gHudDisplay.timer++;
    }
    area_update_objects();
#endif
    update_hud_values();
    if (gCurrentArea != NULL) {
#ifdef PUPPYPRINT_DEBUG
#ifdef BETTER_REVERB
    if (sPPDebugPage != PUPPYPRINT_PAGE_RAM && sPPDebugPage != PUPPYPRINT_PAGE_LEVEL_SELECT && sPPDebugPage != PUPPYPRINT_PAGE_BETTER_REVERB) {
#else
    if (sPPDebugPage != PUPPYPRINT_PAGE_RAM && sPPDebugPage != PUPPYPRINT_PAGE_LEVEL_SELECT) {
#endif
            update_camera(gCurrentArea->camera);
        }
#else
        update_camera(gCurrentArea->camera);
#endif
    }

    initiate_painting_warp();
    initiate_delayed_warp();

    // If either initiate_painting_warp or initiate_delayed_warp initiated a
    // warp, change play mode accordingly.
    if (sCurrPlayMode == PLAY_MODE_NORMAL) {
        if (sWarpDest.type == WARP_TYPE_CHANGE_LEVEL) {
            set_play_mode(PLAY_MODE_CHANGE_LEVEL);
        } else if (sTransitionTimer != 0) {
            set_play_mode(PLAY_MODE_CHANGE_AREA);
        } else if (pressed_pause()) {
            lower_background_noise(1);
            cancel_rumble();
            gCameraMovementFlags |= CAM_MOVE_PAUSE_SCREEN;
            set_play_mode(PLAY_MODE_PAUSED);
        }
    }
    
    return FALSE;
}

s32 play_mode_paused(void) {
    if (gMenuOptSelectIndex == MENU_OPT_NONE) {
        set_menu_mode(MENU_MODE_RENDER_PAUSE_SCREEN);
    } else if (gMenuOptSelectIndex == MENU_OPT_DEFAULT) {
        raise_background_noise(1);
        gCameraMovementFlags &= ~CAM_MOVE_PAUSE_SCREEN;
        set_play_mode(PLAY_MODE_NORMAL);
#ifndef DISABLE_EXIT_COURSE
    } else { // MENU_OPT_EXIT_COURSE
        if (gDebugLevelSelect) {
            fade_into_special_warp(WARP_SPECIAL_LEVEL_SELECT, 1);
        } else {
#ifdef DEATH_ON_EXIT_COURSE
            struct ObjectWarpNode *warpNode = area_get_warp_node(WARP_NODE_DEATH);
            assert(warpNode != NULL, "No death warp node could be found!");

            initiate_warp(warpNode->node.destLevel & 0x7F, warpNode->node.destArea,
                            warpNode->node.destNode, WARP_FLAGS_NONE);
#else // DEATH_ON_EXIT_COURSE
            initiate_warp(EXIT_COURSE_LEVEL, EXIT_COURSE_AREA, EXIT_COURSE_NODE, WARP_FLAG_EXIT_COURSE);
            gSavedCourseNum = COURSE_NONE;
#endif // DEATH_ON_EXIT_COURSE

            fade_into_special_warp(WARP_SPECIAL_NONE, 0);
            if (sWarpDest.type != WARP_TYPE_CHANGE_LEVEL) {
                set_play_mode(PLAY_MODE_CHANGE_AREA);
            }
        }

        gCameraMovementFlags &= ~CAM_MOVE_PAUSE_SCREEN;
#endif // DISABLE_EXIT_COURSE
    }

    return FALSE;
}

/**
 * Debug mode that lets you frame advance by pressing D-pad down. Unfortunately
 * it uses the pause camera, making it basically unusable in most levels.
 */
s32 play_mode_frame_advance(void) {
    if (gPlayer1Controller->buttonPressed & D_JPAD) {
        gCameraMovementFlags &= ~CAM_MOVE_PAUSE_SCREEN;
        play_mode_normal();
    } else if (gPlayer1Controller->buttonPressed & START_BUTTON) {
        gCameraMovementFlags &= ~CAM_MOVE_PAUSE_SCREEN;
        raise_background_noise(1);
        set_play_mode(PLAY_MODE_NORMAL);
    } else {
        gCameraMovementFlags |= CAM_MOVE_PAUSE_SCREEN;
    }

    return FALSE;
}

/**
 * Set the transition, which is a period of time after the warp is initiated
 * but before it actually occurs. If updateFunction is not NULL, it will be
 * called each frame during the transition.
 */
void level_set_transition(s16 length, void (*updateFunction)()) {
    sTransitionTimer = length;
    sTransitionUpdate = (typeof(sTransitionUpdate)) updateFunction;
}

/**
 * Play the transition and then return to normal play mode.
 */
s32 play_mode_change_area(void) {
    // sm64ex-alo
    // Change function to have similar change_level defines
    if (sTransitionUpdate != NULL) {
        sTransitionUpdate(&sTransitionTimer);
    }

    if (--sTransitionTimer == -1) {
        update_camera(gCurrentArea->camera);
        sTransitionTimer = 0;
        sTransitionUpdate = NULL;
        set_play_mode(PLAY_MODE_NORMAL);
    }

    return FALSE;
}

/**
 * Play the transition and then return to normal play mode.
 */
s32 play_mode_change_level(void) {
    if (sTransitionUpdate != NULL) {
        sTransitionUpdate(&sTransitionTimer);
    }

    if (--sTransitionTimer == -1) {
        gHudDisplay.flags = HUD_DISPLAY_NONE;
        sTransitionTimer = 0;
        sTransitionUpdate = NULL;

        if (sWarpDest.type != WARP_TYPE_NOT_WARPING) {
            return sWarpDest.levelNum;
        } else {
            return sSpecialWarpDest;
        }
    }

    return FALSE;
}

/**
 * Unused play mode. Doesn't call transition update and doesn't reset transition at the end.
 */
UNUSED static s32 play_mode_unused(void) {
    if (--sTransitionTimer == -1) {
        gHudDisplay.flags = HUD_DISPLAY_NONE;

        if (sWarpDest.type != WARP_TYPE_NOT_WARPING) {
            return sWarpDest.levelNum;
        } else {
            return sSpecialWarpDest;
        }
    }

    return FALSE;
}

s32 update_level(void) {
    s32 changeLevel = FALSE;

    switch (sCurrPlayMode) {
        case PLAY_MODE_NORMAL:
            changeLevel = play_mode_normal();
            break;
        case PLAY_MODE_PAUSED:
            changeLevel = play_mode_paused();
            break;
        case PLAY_MODE_CHANGE_AREA:
            changeLevel = play_mode_change_area();
            break;
        case PLAY_MODE_CHANGE_LEVEL:
            changeLevel = play_mode_change_level();
            break;
        case PLAY_MODE_FRAME_ADVANCE:
            changeLevel = play_mode_frame_advance();
            break;
    }

    if (changeLevel) {
        reset_volume();
        enable_background_sound();
    }

    return changeLevel;
}

#ifdef PUPPYPRINT_DEBUG
extern u32 gInitLevelTime;
#endif

s32 init_level(void) {
    s32 fadeFromColor = FALSE;

    reset_hud();

    set_play_mode(PLAY_MODE_NORMAL);

    sDelayedWarpOp = WARP_OP_NONE;
    sTransitionTimer = 0;
    sSpecialWarpDest = WARP_SPECIAL_NONE;

    g100CoinStarSpawned = FALSE;

    // NOTE: gStarModelLastCollected reset here as a safety to prevent possible UB if assigned a model used
    // in a non-global group. This checked can be removed as needed.
    if (gStarModelLastCollected != MODEL_BOWSER_KEY
#ifdef STAR_DANCE_USES_STARS_MODEL
         && gStarModelLastCollected != MODEL_TRANSPARENT_STAR
#endif
    ) {
        gStarModelLastCollected = MODEL_STAR;
    }

    if (gCurrCreditsEntry == NULL) {
        gHudDisplay.flags = HUD_DISPLAY_DEFAULT;
    } else {
        gHudDisplay.flags = HUD_DISPLAY_NONE;
    }

    sTimerRunning = FALSE;

    if (sWarpDest.type != WARP_TYPE_NOT_WARPING) {
        if (sWarpDest.nodeId >= WARP_NODE_CREDITS_MIN) {
            warp_credits();
        } else {
            warp_level();
        }
    } else {
        if (gPlayerSpawnInfos[0].areaIndex >= 0) {
            load_mario_area();
            init_mario();
        }

        if (gCurrentArea != NULL) {
            reset_camera(gCurrentArea->camera);

#ifdef PEACH_SKIP
            if (gCurrDemoInput != NULL) {
                set_mario_action(gMarioState, ACT_IDLE, 0);
            } else if (!gDebugLevelSelect) {
                if (gMarioState->action != ACT_UNINITIALIZED) {
                    set_mario_action(gMarioState, ACT_IDLE, 0);
                }
            }
        }
#else
            if (gCurrDemoInput != NULL) {
                set_mario_action(gMarioState, ACT_IDLE, 0);
            } else if (!gDebugLevelSelect) {
                if (gMarioState->action != ACT_UNINITIALIZED) {
                    if (save_file_exists(gCurrSaveFileNum - 1)) {
                        set_mario_action(gMarioState, ACT_IDLE, 0);
                    } else {
                        set_mario_action(gMarioState, ACT_INTRO_CUTSCENE, 0);
                        fadeFromColor = TRUE;
                    }
                }
            }
        }
#endif
        // Direct level starts (including level select) enter without a destination warp.
        if (gCurrentArea && gCurrentArea->flyIn && !gCurrDemoInput) {
            struct Object *entry = get_destination_warp_object(WARP_NODE_MAIN_ENTRY);
            if (entry && get_mario_spawn_type(entry) == MARIO_SPAWN_GALAXY_FLY_IN) {
                set_mario_initial_action(gMarioState, MARIO_SPAWN_GALAXY_FLY_IN, 0);
            }
        }
        if (gMarioState->action == ACT_GALAXY_FLY_IN) {
            play_transition(WARP_TRANSITION_FADE_FROM_COLOR, 0x10, 0, 0, 0);
        } else if (fadeFromColor) {
            play_transition(WARP_TRANSITION_FADE_FROM_COLOR, 0x5A, 0xFF, 0xFF, 0xFF);
        } else {
            play_transition(WARP_TRANSITION_FADE_FROM_STAR, 0x10, 0xFF, 0xFF, 0xFF);
        }

        if (gCurrDemoInput == NULL) {
            start_area_audio();
        }
    }
    if (gCurrDemoInput == NULL) {
        cancel_rumble();
    }

    if (gMarioState->action == ACT_INTRO_CUTSCENE) {
        sound_banks_disable(SEQ_PLAYER_SFX, SOUND_BANKS_DISABLED_DURING_INTRO_CUTSCENE);
    }

#ifdef PUPPYPRINT_DEBUG
    if (gInitLevelTime) {
        u32 totalTime = osGetCount() - gInitLevelTime;
        append_puppyprint_log("Level loaded in %2.3fs.", (f64) OS_CYCLES_TO_USEC(totalTime) / 1000000.0f);
        gInitLevelTime = 0;
    }
#endif

    return TRUE;
}

/**
 * Initialize the current level if initOrUpdate is 0, or update the level if it is 1.
 */
s32 lvl_init_or_update(s16 initOrUpdate, UNUSED s32 unused) {
    return (initOrUpdate ? update_level() : init_level());
}

#if MULTILANG
void load_language_text(void) {
    switch (gInGameLanguage - 1) {
        case LANGUAGE_ENGLISH:
            load_segment_decompress(SEGMENT_EU_TRANSLATION, _translation_en_yay0SegmentRomStart, _translation_en_yay0SegmentRomEnd);
            break;
        case LANGUAGE_FRENCH:
            load_segment_decompress(SEGMENT_EU_TRANSLATION, _translation_fr_yay0SegmentRomStart, _translation_fr_yay0SegmentRomEnd);
            break;
        case LANGUAGE_GERMAN:
            load_segment_decompress(SEGMENT_EU_TRANSLATION, _translation_de_yay0SegmentRomStart, _translation_de_yay0SegmentRomEnd);
            break;
    }
}
#endif

s32 lvl_init_from_save_file(UNUSED s16 initOrUpdate, s32 levelNum) {
#if MULTILANG
    gInGameLanguage = eu_get_language()+1;
    load_language_text();
#endif
    sWarpDest.type = WARP_TYPE_NOT_WARPING;
    sDelayedWarpOp = WARP_OP_NONE;
#ifdef ENABLE_VANILLA_LEVEL_SPECIFIC_CHECKS
    gNeverEnteredCastle = !save_file_exists(gCurrSaveFileNum - 1);
#else
    gNeverEnteredCastle = 0;
#endif
    gCurrLevelNum = levelNum;
    gCurrCourseNum = COURSE_NONE;
    gSavedCourseNum = COURSE_NONE;
    gCurrCreditsEntry = NULL;
    gSpecialTripleJump = FALSE;

    init_mario_from_save_file();
    disable_warp_checkpoint();
    save_file_move_cap_to_default_location();
    cam_select_alt_mode(CAM_SELECTION_MARIO);
    set_yoshi_as_not_dead();

    return levelNum;
}

s32 lvl_set_current_level(UNUSED s16 initOrUpdate, s32 levelNum) {
    s32 warpCheckpointActive = sWarpCheckpointActive;

    sWarpCheckpointActive = FALSE;
    gCurrLevelNum = levelNum;
    gCurrCourseNum = gLevelToCourseNumTable[levelNum - 1];
    gMarioState->numStarBits = 0;

    if (gCurrDemoInput != NULL || gCurrCreditsEntry != NULL || gCurrCourseNum == COURSE_NONE) {
        return FALSE;
    }

    if (gCurrLevelNum != LEVEL_BOWSER_1 && gCurrLevelNum != LEVEL_BOWSER_2 && gCurrLevelNum != LEVEL_BOWSER_3) {
        gMarioState->numCoins = 0;
        gHudDisplay.coins = 0;
        gCurrCourseStarFlags =
            save_file_get_star_flags(gCurrSaveFileNum - 1, COURSE_NUM_TO_INDEX(gCurrCourseNum));
    }

    if (gSavedCourseNum != gCurrCourseNum) {
        gSavedCourseNum = gCurrCourseNum;
        disable_warp_checkpoint();
    }

    if (gCurrCourseNum > COURSE_STAGES_MAX || warpCheckpointActive) {
        return FALSE;
    }

    return !gDebugLevelSelect;
}

/**
 * Play the "thank you so much for to playing my game" sound.
 */
s32 lvl_play_the_end_screen_sound(UNUSED s16 initOrUpdate, UNUSED s32 levelNum) {
    play_sound(SOUND_MENU_THANK_YOU_PLAYING_MY_GAME, gGlobalSoundSource);
    return TRUE;
}
