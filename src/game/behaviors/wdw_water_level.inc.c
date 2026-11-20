// wdw_water_level.inc.c

void bhv_init_changing_water_level_loop(void) {
    if (!gEnvironmentRegions) return;
    if (o->oTimer == 0 && !gCurrentArea->waterHeights) {
        if (gPaintingMarioYEntry >= 1600.0f) {
            gEnvironmentLevels[0] = 2816;
        } else if (gPaintingMarioYEntry > 1382.4f) {
            gEnvironmentLevels[0] = 1024;
        }
    }
    gEnvironmentRegions->boxes[0].height = gEnvironmentLevels[0] + sins(o->oTimer * 0x200u) * 20.0f;
}

void bhv_water_level_diamond_loop(void) {
    if (!gEnvironmentRegions) return;

    switch (o->oAction) {
        case WATER_LEVEL_DIAMOND_ACT_INIT:
            o->oFaceAngleYaw = 0;
            if (o->oTimer > 10) o->oAction = WATER_LEVEL_DIAMOND_ACT_IDLE;
            break;

        case WATER_LEVEL_DIAMOND_ACT_IDLE:
            if (!gWDWWaterLevelChanging && obj_check_if_collided_with_object(o, gMarioObject)) {
                gWDWWaterLevelChanging = TRUE;
                o->oAction = WATER_LEVEL_DIAMOND_ACT_CHANGE_WATER_LEVEL;
            }
            break;

        case WATER_LEVEL_DIAMOND_ACT_CHANGE_WATER_LEVEL:
            if (approach_s32_symmetric_bool(&gEnvironmentLevels[0], (s32) o->oPosY, 10)) {
                if (o->oTimer == 0) {
                    cur_obj_play_sound_2(SOUND_GENERAL_WATER_LEVEL_TRIG);
                } else {
                    cur_obj_play_sound_1(SOUND_ENV_WATER_DRAIN);
                }
                reset_rumble_timers_vibrate(2);
            } else if ((s16) o->oFaceAngleYaw == 0) {
                o->oAction = WATER_LEVEL_DIAMOND_ACT_IDLE_SPINNING;
                break;
            }
            o->oFaceAngleYaw += 0x800;
            break;

        case WATER_LEVEL_DIAMOND_ACT_IDLE_SPINNING:
            if (!obj_check_if_collided_with_object(o, gMarioObject)) {
                gWDWWaterLevelChanging = FALSE;
                o->oAction = WATER_LEVEL_DIAMOND_ACT_IDLE;
            }
            break;
    }
}
