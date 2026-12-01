#ifndef INTERACTION_H
#define INTERACTION_H

#include <PR/ultratypes.h>

#include "types.h"

// Lower types take priority when Mario touches several objects in one frame.
enum ObjInteractTypes {
    INTERACT_NONE,
    INTERACT_COIN,
    INTERACT_WATER_RING,
    INTERACT_STAR_OR_KEY,
    INTERACT_BBH_ENTRANCE,
    INTERACT_WARP,
    INTERACT_WARP_DOOR,
    INTERACT_DOOR,
    INTERACT_CANNON_BASE,
    INTERACT_IGLOO_BARRIER,
    INTERACT_TORNADO,
    INTERACT_WHIRLPOOL,
    INTERACT_STRONG_WIND,
    INTERACT_FLAME,
    INTERACT_SNUFIT_BULLET,
    INTERACT_BULLY,
    INTERACT_SHOCK,
    INTERACT_ENEMY,
    INTERACT_DAMAGE,
    INTERACT_POLE,
    INTERACT_HOOT,
    INTERACT_BREAKABLE,
    INTERACT_KOOPA_SHELL,
    INTERACT_CAP,
    INTERACT_GRABBABLE,
    INTERACT_SPRING,
    INTERACT_TEXT,
};

enum InteractSubtypes {
    // INTERACT_WARP
    INT_SUBTYPE_FADING_WARP         = /* 0x00000001 */ (1 <<  0),
    // Damaging interactions
    INT_SUBTYPE_BIG_KNOCKBACK       = /* 0x00000008 */ (1 <<  3), /* Used by Bowser, sets Mario's forward velocity to 40 on hit */
    // INTERACT_GRABBABLE
    INT_SUBTYPE_GRABS_MARIO         = /* 0x00000004 */ (1 <<  2), /* Also makes the object heavy */
    INT_SUBTYPE_HOLDABLE_NPC        = /* 0x00000010 */ (1 <<  4), /* Allows the object to be gently dropped, and sets vertical speed to 0 when dropped with no forwards velocity */
    INT_SUBTYPE_DROP_IMMEDIATELY    = /* 0x00000040 */ (1 <<  6), /* This gets set by grabbable NPCs that talk to Mario to make him drop them after the dialog is finished */
    INT_SUBTYPE_KICKABLE            = /* 0x00000100 */ (1 <<  8),
    INT_SUBTYPE_NOT_GRABBABLE       = /* 0x00000200 */ (1 <<  9), /* Used by Heavy-Ho to allow it to throw Mario, without Mario being able to pick it up */
    // INTERACT_DOOR
    INT_SUBTYPE_STAR_DOOR           = /* 0x00000020 */ (1 <<  5),
    // INTERACT_ENEMY
    INT_SUBTYPE_PUSH_ONLY           = (1 << 0), // Passive body contact still allows Mario to attack.
    INT_SUBTYPE_TWIRL_BOUNCE        = /* 0x00000080 */ (1 <<  7),
    // INTERACT_DAMAGE
    INT_SUBTYPE_PARENT_HITBOX       = (1 << 4), // A hit on the enemy cancels its simultaneous attack.
    // INTERACT_STAR_OR_KEY
    INT_SUBTYPE_NO_EXIT             = /* 0x00000400 */ (1 << 10),
    INT_SUBTYPE_GRAND_STAR          = /* 0x00000800 */ (1 << 11),
    // INTERACT_TEXT
    INT_SUBTYPE_SIGN                = /* 0x00001000 */ (1 << 12),
    INT_SUBTYPE_NPC                 = /* 0x00004000 */ (1 << 14),
    INT_SUBTYPE_NPC_NO_PUSH         = (1 << 0), // The hitbox measures speaking distance.
    // INTERACT_DAMAGE
    INT_SUBTYPE_EATS_MARIO          = /* 0x00002000 */ (1 << 13),

};

enum InteractStatus {
    INT_STATUS_NONE                 = (0 <<  0), /* 0x00000000 */
    // Mario Interaction Status
    INT_STATUS_MARIO_STUNNED        = (1 <<  0), /* 0x00000001 */
    INT_STATUS_MARIO_KNOCKBACK_DMG  = (1 <<  1), /* 0x00000002 */
    INT_STATUS_MARIO_THROWN_BY_OBJ  = (1 <<  2), /* 0x00000004 */
    INT_STATUS_MARIO_DROP_OBJECT    = (1 <<  3), /* 0x00000008 */
    INT_STATUS_MARIO_SHOCKWAVE      = (1 <<  4), /* 0x00000010 */
    INT_STATUS_MARIO_UNK5           = (1 <<  5), /* 0x00000020 */
    INT_STATUS_MARIO_DROPPED_BY_OBJ = (1 <<  6), /* 0x00000040 */
    INT_STATUS_MARIO_DROP_FROM_HOOT = (1 <<  7), /* 0x00000080 */
    // Object Interaction Status
    INT_STATUS_GRABBED_MARIO        = (1 << 11), /* 0x00000800 */
    INT_STATUS_ATTACKED_MARIO       = (1 << 13), /* 0x00002000 */
    INT_STATUS_WAS_ATTACKED         = (1 << 14), /* 0x00004000 */
    INT_STATUS_INTERACTED           = (1 << 15), /* 0x00008000 */
    INT_STATUS_DOOR_PULLED          = (1 << 16), /* 0x00010000 */
    INT_STATUS_DOOR_PUSHED          = (1 << 17), /* 0x00020000 */
    INT_STATUS_WARP_DOOR_PULLED     = (1 << 18), /* 0x00040000 */
    INT_STATUS_WARP_DOOR_PUSHED     = (1 << 19), /* 0x00080000 */
    INT_STATUS_TRAP_TURN            = (1 << 20), /* 0x00100000 */
    INT_STATUS_HIT_MINE             = (1 << 21), /* 0x00200000 */
    INT_STATUS_STOP_RIDING          = (1 << 22), /* 0x00400000 */
    INT_STATUS_TOUCHED_BOB_OMB      = (1 << 23), /* 0x00800000 */
};

enum Interactions {
    INT_NONE                       = (0 << 0), // 0x00
    INT_GROUND_POUND_OR_TWIRL      = (1 << 0), // 0x01
    INT_PUNCH                      = (1 << 1), // 0x02
    INT_KICK                       = (1 << 2), // 0x04
    INT_TRIP                       = (1 << 3), // 0x08
    INT_SLIDE_KICK                 = (1 << 4), // 0x10
    INT_FAST_ATTACK_OR_SHELL       = (1 << 5), // 0x20
    INT_HIT_FROM_ABOVE             = (1 << 6), // 0x40
    INT_HIT_FROM_BELOW             = (1 << 7), // 0x80
    INT_MELEE                      = INT_PUNCH | INT_KICK | INT_TRIP,
    INT_STOMP                      = INT_HIT_FROM_ABOVE | INT_GROUND_POUND_OR_TWIRL,
    INT_ANY_ATTACK                 = 0xFF, // Low byte of an attacked object's oInteractStatus.
    INT_ATTACK_NOT_FROM_BELOW      = INT_ANY_ATTACK & ~INT_HIT_FROM_BELOW,
};

// Breakable attack masks can distinguish twirls, dives and damaging objects.
enum BreakableAttacks {
    BREAK_FROM_TWIRL = (1 << 8),
    BREAK_FROM_DIVE  = (1 << 9),
    BREAK_FROM_DAMAGE = (1 << 10),
    BREAK_DEFAULT = INT_MELEE | INT_GROUND_POUND_OR_TWIRL | INT_HIT_FROM_BELOW | BREAK_FROM_TWIRL,
};

s16 mario_obj_angle_to_object(struct MarioState *m, struct Object *obj);
void mario_attack_object(struct MarioState *m, struct Object *obj, u32 attack);
void mario_stop_riding_object(struct MarioState *m);
void mario_grab_used_object(struct MarioState *m);
void mario_release_held_object(struct MarioState *m, s32 state);
void mario_stop_riding_and_holding(struct MarioState *m);
u32  does_mario_have_normal_cap_on_head(struct MarioState *m);
void mario_blow_off_cap(struct MarioState *m, f32 capSpeed);
u32  mario_lose_cap_to_enemy(u32 enemyType);
void mario_retrieve_cap(void);
u32  mario_check_object_grab(struct MarioState *m);
u32  get_door_save_file_flag(struct Object *door);
void mario_process_interactions(struct MarioState *m);
void mario_handle_special_floors(struct MarioState *m);

#endif // INTERACTION_H
