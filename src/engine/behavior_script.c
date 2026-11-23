#include <ultra64.h>

#include "sm64.h"
#include "behavior_script.h"
#include "game/area.h"
#include "game/game_init.h"
#include "game/mario.h"
#include "game/object_collision.h"
#include "game/memory.h"
#include "game/object_helpers.h"
#include "game/object_list_processor.h"
#include "math_util.h"
#include "graph_node.h"

#ifdef OBJ_OPACITY_BY_CAM_DIST
#define OBJ_OPACITY_NEAR   128.0f
#define OBJ_OPACITY_LENGTH 512.0f
void obj_set_opacity_from_cam_dist(struct Object *obj) {
    s32 opacityDist = ((-obj->header.gfx.cameraToObject[2] - OBJ_OPACITY_NEAR) * (256.0f / OBJ_OPACITY_LENGTH));
    obj->oOpacity = CLAMP(opacityDist, 0x00, 0xFF);
}
#undef OBJ_OPACITY_NEAR
#undef OBJ_OPACITY_LENGTH
#endif

typedef void (*NativeBhvFunc)(void);

static const BehaviorScript *run_behavior(struct Object *obj) {
    const BehaviorScript *cmd = obj->curBhvCommand;

    for (;;) {
        BehaviorScript word = *cmd++;
        u32 opcode = word >> 24;
        if (opcode == BHV_CMD_LOOP_NATIVE) {
            ((NativeBhvFunc) OS_PHYSICAL_TO_K0(word & 0xFFFFFF))();
            return cmd - 1;
        }

        u32 field = (word >> 16) & 0xFF;
        s32 arg = (s16) word;
        switch (opcode) {
            case BHV_CMD_CALL_NATIVE:
                ((NativeBhvFunc) OS_PHYSICAL_TO_K0(word & 0xFFFFFF))();
                break;

            case BHV_CMD_CALL:
                obj->bhvStack[obj->bhvStackIndex++] = (uintptr_t) (cmd + 1);
                // fall through
            case BHV_CMD_GOTO:
                cmd = segmented_to_virtual((const void *) *cmd);
                break;
            case BHV_CMD_RETURN:
                cmd = (const BehaviorScript *) obj->bhvStack[--obj->bhvStackIndex];
                break;
            case BHV_CMD_BEGIN_LOOP:
                obj->bhvStack[obj->bhvStackIndex++] = (uintptr_t) cmd;
                break;
            case BHV_CMD_END_LOOP:
                return (const BehaviorScript *) obj->bhvStack[obj->bhvStackIndex - 1];
            case BHV_CMD_BEGIN_REPEAT:
                obj->bhvStack[obj->bhvStackIndex++] = (uintptr_t) cmd;
                obj->bhvStack[obj->bhvStackIndex++] = arg;
                break;
            case BHV_CMD_END_REPEAT:
            case BHV_CMD_END_REPEAT_CONTINUE:
                if (--obj->bhvStack[obj->bhvStackIndex - 1]) {
                    cmd = (const BehaviorScript *) obj->bhvStack[obj->bhvStackIndex - 2];
                } else {
                    obj->bhvStackIndex -= 2;
                }
                if (opcode == BHV_CMD_END_REPEAT) return cmd;
                break;
            case BHV_CMD_DELAY_VAR:
                arg = obj->OBJECT_FIELD_S32(field);
                // fall through
            case BHV_CMD_DELAY:
                if (obj->bhvDelayTimer < arg - 1) {
                    obj->bhvDelayTimer++;
                    return cmd - 1;
                }
                obj->bhvDelayTimer = 0;
                return cmd;
            case BHV_CMD_DEACTIVATE:
                obj->activeFlags = ACTIVE_FLAG_DEACTIVATED;
                // fall through
            case BHV_CMD_BREAK:
                return cmd - 1;

            case BHV_CMD_SET_INT:
                obj->OBJECT_FIELD_S32(field) = arg;
                break;
            case BHV_CMD_SET_FLOAT:
                obj->OBJECT_FIELD_F32(field) = arg;
                break;
            case BHV_CMD_ADD_INT:
                obj->OBJECT_FIELD_S32(field) += arg;
                break;
            case BHV_CMD_ADD_FLOAT:
                obj->OBJECT_FIELD_F32(field) += arg;
                break;
            case BHV_CMD_OR_INT:
                obj->OBJECT_FIELD_S32(field) |= (u16) word;
                break;
            case BHV_CMD_OR_LONG:
                obj->OBJECT_FIELD_S32(field) |= *cmd++;
                break;
            case BHV_CMD_BIT_CLEAR:
                obj->OBJECT_FIELD_S32(field) &= (u16) ~word;
                break;
            case BHV_CMD_PARENT_BIT_CLEAR:
                obj->parentObj->OBJECT_FIELD_S32(field) &= ~*cmd++;
                break;
            case BHV_CMD_LOAD_ANIMATIONS:
                obj->OBJECT_FIELD_VPTR(field) = (void *) *cmd++;
                break;
            case BHV_CMD_SET_INT_RAND_RSHIFT:
            case BHV_CMD_ADD_INT_RAND_RSHIFT:
                arg += random_u16() >> (s16) (*cmd++ >> 16);
                if (opcode == BHV_CMD_ADD_INT_RAND_RSHIFT) arg += obj->OBJECT_FIELD_S32(field);
                obj->OBJECT_FIELD_S32(field) = arg;
                break;
            case BHV_CMD_SET_RANDOM_INT:
            case BHV_CMD_SET_RANDOM_FLOAT:
            case BHV_CMD_ADD_RANDOM_FLOAT: {
                f32 value = (s16) (*cmd++ >> 16) * random_float();
                if (opcode == BHV_CMD_SET_RANDOM_INT) {
                    obj->OBJECT_FIELD_S32(field) = (s32) value + arg;
                } else if (opcode == BHV_CMD_ADD_RANDOM_FLOAT) {
                    obj->OBJECT_FIELD_F32(field) = obj->OBJECT_FIELD_F32(field) + arg + value;
                } else {
                    obj->OBJECT_FIELD_F32(field) = value + arg;
                }
                break;
            }
            case BHV_CMD_SUM_FLOAT:
                obj->OBJECT_FIELD_F32(field) = obj->OBJECT_FIELD_F32((u8) (word >> 8))
                                           + obj->OBJECT_FIELD_F32((u8) word);
                break;
            case BHV_CMD_SUM_INT:
                obj->OBJECT_FIELD_S32(field) = obj->OBJECT_FIELD_S32((u8) (word >> 8))
                                           + obj->OBJECT_FIELD_S32((u8) word);
                break;

            case BHV_CMD_SPAWN_CHILD:
            case BHV_CMD_SPAWN_OBJ:
            case BHV_CMD_SPAWN_CHILD_WITH_PARAM: {
                struct Object *child = spawn_object_at_origin(obj, 0, cmd[0], (const BehaviorScript *) cmd[1]);
                obj_copy_pos_and_angle(child, obj);
                if (opcode == BHV_CMD_SPAWN_OBJ) obj->prevObj = child;
                if (opcode == BHV_CMD_SPAWN_CHILD_WITH_PARAM) child->oBehParams2ndByte = arg;
                cmd += 2;
                break;
            }
            case BHV_CMD_SET_MODEL:
                obj->header.gfx.sharedChild = gLoadedGraphNodes[arg];
                break;
            case BHV_CMD_HIDE:
                cur_obj_hide();
                break;
            case BHV_CMD_DISABLE_RENDERING:
                obj->header.gfx.node.flags &= ~GRAPH_RENDER_ACTIVE;
                break;
            case BHV_CMD_BILLBOARD:
                obj->header.gfx.node.flags |= GRAPH_RENDER_BILLBOARD;
                break;
            case BHV_CMD_ANIMATE:
                geo_obj_init_animation(&obj->header.gfx, &obj->oAnimations[field]);
                break;
            case BHV_CMD_ANIMATE_TEXTURE:
                if (gGlobalTimer % arg == 0) obj->OBJECT_FIELD_S32(field)++;
                break;
            case BHV_CMD_SCALE:
                cur_obj_scale(arg / 100.0f);
                break;
            case BHV_CMD_SET_HOME:
                vec3f_copy(&obj->oHomeVec, &obj->oPosVec);
                break;
            case BHV_CMD_DROP_TO_FLOOR:
                obj_update_floor(obj, 200.0f);
                if (obj->oFloor != NULL) {
                    obj_set_height(obj, &obj->oPosVec, obj->oFloorHeight);
                    obj->oMoveFlags |= OBJ_MOVE_ON_GROUND;
                }
                break;
            case BHV_CMD_SET_HITBOX:
                obj->hitboxRadius = (s16) (*cmd >> 16);
                obj->hitboxOffset = (s16) *cmd++;
                obj->interactionHalfHeight = 0;
                break;
            case BHV_CMD_SET_HURTBOX:
                obj->hurtboxRadius = (s16) (*cmd >> 16);
                obj->hurtboxOffset = (s16) *cmd++;
                break;
            case BHV_CMD_SET_INTERACTION_VOLUME:
                obj_set_interaction_volume(obj, (s16) (cmd[0] >> 16), (s16) cmd[0], (s16) (cmd[1] >> 16));
                cmd += 2;
                break;
            case BHV_CMD_SET_INTERACT_TYPE:
                obj->oInteractType = *cmd++;
                break;
            case BHV_CMD_SET_INTERACT_SUBTYPE:
                obj->oInteractionSubtype = *cmd++;
                break;
            case BHV_CMD_LOAD_COLLISION_DATA:
                obj->collisionData = segmented_to_virtual((const void *) *cmd++);
                break;
            case BHV_CMD_SET_OBJ_PHYSICS:
                obj->oWallHitboxRadius = arg;
                obj->oGravity = (s16) (cmd[0] >> 16) / 100.0f;
                obj->oBounciness = (s16) cmd[0] / 100.0f;
                obj->oDragStrength = (s16) (cmd[1] >> 16) / 100.0f;
                obj->oBuoyancy = (s16) cmd[1] / 100.0f;
                cmd += 2;
                break;
            case BHV_CMD_SPAWN_WATER_DROPLET:
                spawn_water_droplet(obj, OS_PHYSICAL_TO_K0(word & 0xFFFFFF));
                break;
            case BHV_CMD_BEGIN:
                break;
        }
    }
}

// Execute the behavior script of the current object, process the object flags, and other miscellaneous code for updating objects.
void cur_obj_update(void) {
    struct Object *obj = gCurrentObject;
    u32 objFlags = obj->oFlags;
    f32 distanceFromMario;

    obj->header.gfx.rotation = NULL;
    if (obj->header.gfx.transformFlags & GRAPH_OBJ_PARENT) {
        obj_inherit_gravity_frame(obj, obj->parentObj);
    } else if (gZoneGravity) {
        apply_zone_gravity(obj);
    }

    // Calculate the distance from the object to Mario.
    if (objFlags & OBJ_FLAG_COMPUTE_DIST_TO_MARIO) {
        distanceFromMario = dist_between_objects(obj, gMarioObject);
        obj->oDistanceToMario = distanceFromMario;
    } else {
        distanceFromMario = 0.0f;
    }

    // Calculate the angle from the object to Mario.
    if (objFlags & OBJ_FLAG_COMPUTE_ANGLE_TO_MARIO) {
        obj->oAngleToMario = obj_angle_to_object(obj, gMarioObject);
    }

    // If the object's action has changed, reset the action timer.
    if (obj->oAction != obj->oPrevAction) {
        obj->oTimer = 0;
        obj->oSubAction = 0;
        obj->oPrevAction = obj->oAction;
    }

    // Execute the behavior script.
    obj->curBhvCommand = run_behavior(obj);

    // Increment the object's timer.
    if (obj->oTimer < 0x3FFFFFFF) {
        obj->oTimer++;
    }

    // If the object's action has changed, reset the action timer.
    if (obj->oAction != obj->oPrevAction) {
        obj->oTimer = 0;
        obj->oSubAction = 0;
        obj->oPrevAction = obj->oAction;
    }

    // Execute various code based on object flags.
    objFlags = obj->oFlags;

    if (objFlags & OBJ_FLAG_SET_FACE_ANGLE_TO_MOVE_ANGLE) {
        vec3i_copy(&obj->oFaceAngleVec, &obj->oMoveAngleVec);
    }

    if (objFlags & OBJ_FLAG_SET_FACE_YAW_TO_MOVE_YAW) {
        obj->oFaceAngleYaw = obj->oMoveAngleYaw;
    }

    if (objFlags & OBJ_FLAG_MOVE_XZ_USING_FVEL) {
        cur_obj_move_xz_using_fvel_and_yaw();
    }

    if (objFlags & OBJ_FLAG_MOVE_Y_WITH_TERMINAL_VEL) {
        cur_obj_move_y_with_terminal_vel();
    }

    if (obj->header.gfx.transformFlags & GRAPH_OBJ_PARENT) {
        obj_update_relative_pos(obj);
    }

    if (objFlags & OBJ_FLAG_UPDATE_GFX_POS_AND_ANGLE) {
        obj_update_gfx_pos_and_angle(obj);
    }

#if SILHOUETTE
    COND_BIT((objFlags & OBJ_FLAG_SILHOUETTE        ), obj->header.gfx.node.flags, GRAPH_RENDER_SILHOUETTE        );
    COND_BIT((objFlags & OBJ_FLAG_OCCLUDE_SILHOUETTE), obj->header.gfx.node.flags, GRAPH_RENDER_OCCLUDE_SILHOUETTE);
#endif

#ifdef OBJ_OPACITY_BY_CAM_DIST
    if (objFlags & OBJ_FLAG_OPACITY_FROM_CAMERA_DIST) {
        obj_set_opacity_from_cam_dist(obj);
    }
#endif

    // Handle visibility of object
    if (gMarioCurrentRoom && obj->oRoom >= 0) {
        // If the object is in a room, only show it when Mario is in the room.
        if (
            (objFlags & OBJ_FLAG_ACTIVE_FROM_AFAR)
            || distanceFromMario < obj->oDrawingDistance
        ) {
            s32 visible = obj->oRoom == 0 || (room_bit(obj->oRoom) & gMarioVisibleRooms);
            COND_BIT(visible, obj->header.gfx.node.flags, GRAPH_RENDER_ACTIVE);
            COND_BIT(!visible, obj->activeFlags, ACTIVE_FLAG_IN_DIFFERENT_ROOM);
            obj->activeFlags &= ~ACTIVE_FLAG_FAR_AWAY;
        } else {
            obj->header.gfx.node.flags &= ~GRAPH_RENDER_ACTIVE;
            obj->activeFlags |= ACTIVE_FLAG_FAR_AWAY;
        }
    } else if (
        obj->collisionData == NULL
        &&  (objFlags & OBJ_FLAG_COMPUTE_DIST_TO_MARIO)
        && !(objFlags & OBJ_FLAG_ACTIVE_FROM_AFAR)
    ) {
        // If the object has a render distance, check if it should be shown.
        if (distanceFromMario > obj->oDrawingDistance) {
            // Out of render distance, hide the object.
            obj->header.gfx.node.flags &= ~GRAPH_RENDER_ACTIVE;
            obj->activeFlags |= ACTIVE_FLAG_FAR_AWAY;
        } else if (obj->oHeldState == HELD_FREE) {
            // In render distance (and not being held), show the object.
            obj->header.gfx.node.flags |= GRAPH_RENDER_ACTIVE;
            obj->activeFlags &= ~ACTIVE_FLAG_FAR_AWAY;
        }
    }
}
