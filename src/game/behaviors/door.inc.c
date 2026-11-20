// door.inc.c

struct DoorAction {
    u32 flag;
    ObjAction32 action;
};

static struct DoorAction sDoorActions[] = {
    { INT_STATUS_WARP_DOOR_PULLED, DOOR_ACT_WARP_PULLED },
    { INT_STATUS_WARP_DOOR_PUSHED, DOOR_ACT_WARP_PUSHED },
    { INT_STATUS_DOOR_PULLED,      DOOR_ACT_PULLED      },
    { INT_STATUS_DOOR_PUSHED,      DOOR_ACT_PUSHED      },
    { -1,                          DOOR_ACT_CLOSED      },
};

static s32 sDoorOpenSounds[] = { SOUND_GENERAL_OPEN_WOOD_DOOR, SOUND_GENERAL_OPEN_IRON_DOOR };

static s32 sDoorCloseSounds[] = { SOUND_GENERAL_CLOSE_WOOD_DOOR, SOUND_GENERAL_CLOSE_IRON_DOOR };

void door_animation_and_reset(s32 animIndex) {
    cur_obj_init_animation_with_sound(animIndex);
    if (cur_obj_check_if_near_animation_end()) {
        o->oAction = DOOR_ACT_CLOSED;
    }
}

void set_door_camera_event(void) {
    if (segmented_to_virtual(bhvDoor) == o->behavior) {
        gPlayerCameraState->cameraEvent = CAM_EVENT_DOOR;
    } else {
        gPlayerCameraState->cameraEvent = CAM_EVENT_DOOR_WARP;
    }
    gPlayerCameraState->usedObj = o;
}

void play_door_open_noise(void) {
    s32 isMetalDoor = cur_obj_has_model(MODEL_HMC_METAL_DOOR);
    if (o->oTimer == 0) {
        cur_obj_play_sound_2(sDoorOpenSounds[isMetalDoor]);
        gTimeStopState |= TIME_STOP_MARIO_OPENED_DOOR;
    }
    if (o->oTimer == 70) {
        cur_obj_play_sound_2(sDoorCloseSounds[isMetalDoor]);
    }
}

void play_warp_door_open_noise(void) {
    s32 isMetalDoor = cur_obj_has_model(MODEL_HMC_METAL_DOOR);
    if (o->oTimer == 30) {
        cur_obj_play_sound_2(sDoorCloseSounds[isMetalDoor]);
    }
}

void bhv_door_loop(void) {
    s32 index = 0;

    while (sDoorActions[index].flag != 0xFFFFFFFF) {
        if (cur_obj_clear_interact_status_flag(sDoorActions[index].flag)) {
            set_door_camera_event();
            cur_obj_change_action(sDoorActions[index].action);
        }
        index++;
    }

    switch (o->oAction) {
        case DOOR_ACT_CLOSED:
            cur_obj_init_animation_with_sound(DOOR_ANIM_CLOSED);
            load_object_collision_model();
            break;
        case DOOR_ACT_PULLED:
            door_animation_and_reset(DOOR_ANIM_PULLED);
            play_door_open_noise();
            break;
        case DOOR_ACT_PUSHED:
            door_animation_and_reset(DOOR_ANIM_PUSHED);
            play_door_open_noise();
            break;
        case DOOR_ACT_WARP_PULLED:
            door_animation_and_reset(DOOR_ANIM_WARP_PULLED);
            play_warp_door_open_noise();
            break;
        case DOOR_ACT_WARP_PUSHED:
            door_animation_and_reset(DOOR_ANIM_WARP_PUSHED);
            play_warp_door_open_noise();
            break;
    }

    bhv_door_rendering_loop();
}

void bhv_door_init(void) {
    if (!gCurrentArea->zone || !gCurrentArea->zone->surfaceRooms.size) return;
    f32 dx = 200.0f * sins(o->oMoveAngleYaw);
    f32 dz = 200.0f * coss(o->oMoveAngleYaw);
    s32 room = get_room_at_pos(o->oPosX, o->oPosY, o->oPosZ);
    s32 front = get_room_at_pos(o->oPosX + dx, o->oPosY, o->oPosZ + dz);
    s32 back = get_room_at_pos(o->oPosX - dx, o->oPosY, o->oPosZ - dz);
    o->oDoorRooms = room_bit(room) | room_bit(front) | room_bit(back);
    if (front != back && room != front && room != back) o->oDoorTransitionRoom = room;
}

void bhv_door_rendering_loop(void) {
    COND_BIT(gMarioCurrentRoom == 0 || (o->oDoorRooms & gMarioVisibleRooms),
             o->header.gfx.node.flags, GRAPH_RENDER_ACTIVE);
}
