#include <PR/ultratypes.h>

#include "sm64.h"
#include "interaction.h"
#include "level_update.h"
#include "object_list_processor.h"
#include "object_collision.h"
#include "object_helpers.h"
#include "engine/math_util.h"

struct Object *obj_find_collision(const struct Object *obj, u32 type) {
    for (s32 i = 0; i < obj->numCollidedObjs; i++) {
        if (obj->collidedObjs[i]->oInteractType == type) return obj->collidedObjs[i];
    }
    return NULL;
}

void obj_set_interaction_volume(struct Object *obj, f32 radius, f32 bottom, f32 top) {
    obj->hitboxRadius = radius;
    obj->hitboxOffset = (top + bottom) * 0.5f;
    obj->interactionHalfHeight = (top - bottom) * 0.5f;
}

void obj_sphere_center(struct Object *obj, const Vec3f pos, f32 offset, Vec3f center) {
    Vec3f up;
    obj_hitbox_up(obj, up);
    for (s32 i = 0; i < 3; i++) center[i] = pos[i] + offset * up[i];
}

f32 obj_local_height(struct Object *obj, const Vec3f pos) {
    Vec3f up, delta;
    obj_hitbox_up(obj, up);
    vec3_diff(delta, pos, &obj->oPosVec);
    return vec3_dot(delta, up);
}

// Separate grounded bodies in the actor's tangent plane, using the sphere cross-section at this height.
static s32 sphere_push(struct Object *actor, const Vec3f pos, f32 offset, struct Object *other,
                       f32 otherOffset, f32 radius, Vec3f push) {
    Vec3f a, b, delta;
    obj_sphere_center(actor, pos, offset, a);
    obj_sphere_center(other, &other->oPosVec, otherOffset, b);
    vec3_diff(delta, a, b);
    f32 height = vec3_dot(delta, actor->gravityDir);
    f32 rangeSq = sqr(radius) - sqr(height);
    if (rangeSq <= 0.0f || radius <= 0.0f) return FALSE;
    for (s32 i = 0; i < 3; i++) push[i] = delta[i] - height * actor->gravityDir[i];
    f32 lateralSq = vec3_sumsq(push);
    if (lateralSq >= rangeSq) return FALSE;
    if (lateralSq > NEAR_ZERO) {
        vec3_scale(push, sqrtf(rangeSq / lateralSq) - 1.0f);
    } else {
        obj_yaw_direction(actor, push, actor->oFaceAngleYaw);
        vec3_scale(push, sqrtf(rangeSq));
    }
    return TRUE;
}

s32 obj_sphere_push(struct Object *actor, const Vec3f pos, struct Object *other, f32 padding, s32 useHurtbox, Vec3f push) {
    s32 hurtA = useHurtbox && actor->hurtboxRadius > 0.0f;
    s32 hurtB = useHurtbox && other->hurtboxRadius > 0.0f;
    f32 radius = (hurtA ? actor->hurtboxRadius : actor->hitboxRadius)
               + (hurtB ? other->hurtboxRadius : other->hitboxRadius) + padding;
    return sphere_push(actor, pos, hurtA ? actor->hurtboxOffset : actor->hitboxOffset, other,
                       hurtB ? other->hurtboxOffset : other->hitboxOffset, radius, push);
}

void cur_obj_push_mario_away_from_sphere(f32 radius, f32 offset) {
    Vec3f push;
    struct Object *mario = gMarioObject;
    vec3_diff(push, gMarioState->pos, &o->oPosVec);
    radius += mario->hitboxRadius;
    if (vec3_sumsq(push) < sqr(radius + mario->hitboxOffset + absf(offset))
        && sphere_push(mario, gMarioState->pos, mario->hitboxOffset, o, offset, radius, push)) {
        vec3_scale(push, 0.5f);
        vec3_add(gMarioState->pos, push);
    }
}

// A pole, gate or warp has a finite axial range independent of its lateral reach.
static s32 sphere_touches_volume(const Vec3f delta, const Vec3f up, f32 radius, const struct Object *volume) {
    f32 height = vec3_dot(delta, up);
    f32 beyond = MAX(absf(height) - volume->interactionHalfHeight, 0.0f);
    if (beyond >= radius) return FALSE;
    f32 reach = volume->hitboxRadius + (beyond == 0.0f ? radius : sqrtf(sqr(radius) - sqr(beyond)));
    return vec3_sumsq(delta) - sqr(height) < sqr(reach);
}

u32 mario_sphere_attacks(const struct MarioState *m, const Vec3f feet, const Vec3f center,
                         f32 radius, f32 hurtRadius, s32 *touchingHurtbox) {
    Vec3f delta;
    vec3_diff(delta, center, feet);
    f32 height = -vec3_dot(delta, m->marioObj->gravityDir);
    f32 lateralSq = MAX(0.0f, vec3_sumsq(delta) - sqr(height));
    f32 marioCenter = (m->action & ACT_FLAG_SHORT_HITBOX) ? 40.0f : 60.0f;
    f32 centerHeight = height - marioCenter;
    f32 distanceSq = lateralSq + sqr(centerHeight);

    // SM64's punches, kicks and shell attacks still use Mario's normal body sphere.
    u32 attacks = INT_NONE;
    if (lateralSq + sqr(height - m->marioObj->hitboxOffset) < sqr(radius + m->marioObj->hitboxRadius)) {
        attacks = INT_ATTACK_NOT_FROM_BELOW & ~INT_STOMP;
    }
    if (height <= 0.0f && m->vel[1] < 0.0f && lateralSq < sqr(radius + 35.0f)) {
        // Convert the 30 Hz fall speed to Wii ticks for Galaxy's stomp and ground-pound reaches.
        f32 fall = -0.5f * m->vel[1];
        if (distanceSq < sqr(radius + MIN(120.0f, 80.0f + 1.5f * fall))) attacks |= INT_HIT_FROM_ABOVE;
        if (distanceSq < sqr(radius + 80.0f + fall)) attacks |= INT_GROUND_POUND_OR_TWIRL;
    }
    if (touchingHurtbox) {
        *touchingHurtbox = distanceSq < sqr(hurtRadius + 100.f) && lateralSq < sqr(hurtRadius + 35.f)
                        && absf(centerHeight) < hurtRadius + 60.f;
    }
    return attacks;
}

static s32 objects_overlap(struct Object *a, const Vec3f center, const f32 *marioHurtCenter, struct Object *b) {
    if (marioHurtCenter && b->oMarioOverlap) return b->oMarioOverlap(b, center);
    Vec3f delta, up;
    f32 radius = a->hitboxRadius + b->hitboxRadius;
    vec3_diff(delta, center, &b->oPosVec);
    // A sphere at the object's origin needs only this distance test.
    if (vec3_sumsq(delta) >= sqr(radius + absf(b->hitboxOffset) + b->interactionHalfHeight)) return FALSE;
    s32 checkHurt = marioHurtCenter && b->hurtboxRadius > 0.0f;
    if (b->hitboxOffset || b->interactionHalfHeight || checkHurt) {
        obj_hitbox_up(b, up);
        for (s32 i = 0; i < 3; i++) delta[i] -= up[i] * b->hitboxOffset;
        if (b->interactionHalfHeight > 0.0f) {
            if (!sphere_touches_volume(delta, up, a->hitboxRadius, b)) return FALSE;
        } else if (vec3_sumsq(delta) >= sqr(radius)) {
            return FALSE;
        }
    }
    if (marioHurtCenter) {
        if (checkHurt) {
            for (s32 i = 0; i < 3; i++) {
                delta[i] = marioHurtCenter[i] - (&b->oPosVec)[i] - up[i] * b->hurtboxOffset;
            }
            b->marioDamageBlocked = vec3_sumsq(delta) >= sqr(a->hurtboxRadius + b->hurtboxRadius);
        } else {
            b->marioDamageBlocked = FALSE;
        }
    }
    return TRUE;
}

static void check_collisions(struct Object *a, struct Object **begin, struct Object **end) {
    if (begin == end || a->numCollidedObjs == ARRAY_COUNT(a->collidedObjs)) return;
    Vec3f center, hurtCenter;
    f32 *marioHurtCenter = NULL;
    if (a == gMarioObject) {
        obj_offset_up(a, center, &a->oPosVec, a->hitboxOffset);
        obj_offset_up(a, hurtCenter, &a->oPosVec, a->hurtboxOffset);
        marioHurtCenter = hurtCenter;
    } else {
        obj_sphere_center(a, &a->oPosVec, a->hitboxOffset, center);
    }
    for (; begin != end; begin++) {
        struct Object *b = *begin;
        if (b->numCollidedObjs == ARRAY_COUNT(b->collidedObjs) || !objects_overlap(a, center, marioHurtCenter, b)) continue;
        s32 i = a->numCollidedObjs++;
        if (marioHurtCenter) {
            // At most four contacts. Keep equal priorities in collision-list order.
            while (i > 0 && a->collidedObjs[i - 1]->oInteractType > b->oInteractType) {
                a->collidedObjs[i] = a->collidedObjs[i - 1];
                i--;
            }
        } else if (a->oInteractType == INTERACT_DAMAGE && b->oInteractType == INTERACT_BREAKABLE
                   && (b->oAttackMask & BREAK_FROM_DAMAGE)) {
            // Surfaces update next frame, after the projectile may have despawned.
            b->oInteractStatus |= INT_STATUS_INTERACTED | INT_STATUS_WAS_ATTACKED;
        }
        a->collidedObjs[i] = b;
        b->collidedObjs[b->numCollidedObjs++] = a;
        if (a->numCollidedObjs == ARRAY_COUNT(a->collidedObjs)) break;
    }
}

static struct Object **collect_colliders(struct Object **dst, s32 listIndex) {
    struct ObjectNode *list = &gObjectLists[listIndex];
    for (struct ObjectNode *node = list->next; node != list; node = node->next) {
        struct Object *obj = (struct Object *) node;
        obj->numCollidedObjs = 0;
        if (obj->oIntangibleTimer > 0) obj->oIntangibleTimer--;
        if (!obj->oIntangibleTimer && obj->hitboxRadius > 0.0f) *dst++ = obj;
    }
    return dst;
}

void detect_object_collisions(void) {
    // Each pool slot belongs to one list. Pack tangible actors in collision priority order.
    static struct Object *objects[OBJECT_POOL_CAPACITY];
    struct Object **poles = collect_colliders(objects, OBJ_LIST_PLAYER);
    struct Object **level = collect_colliders(poles, OBJ_LIST_POLELIKE);
    struct Object **actors = collect_colliders(level, OBJ_LIST_LEVEL);
    struct Object **pushables = collect_colliders(actors, OBJ_LIST_GENACTOR);
    struct Object **surfaces = collect_colliders(pushables, OBJ_LIST_PUSHABLE);
    struct Object **destructive = collect_colliders(surfaces, OBJ_LIST_SURFACE);
    struct Object **end = collect_colliders(destructive, OBJ_LIST_DESTRUCTIVE);

    for (struct Object **p = objects; p != poles; p++) check_collisions(*p, p + 1, end);
    for (struct Object **p = destructive; p != end; p++) {
        struct Object *obj = *p;
        if (obj->oDistanceToMario >= 2000.0f || (obj->activeFlags & ACTIVE_FLAG_DESTRUCTIVE_OBJ_DONT_DESTROY)) continue;
        check_collisions(obj, p + 1, end);
        check_collisions(obj, actors, destructive);
    }
    for (struct Object **p = pushables; p != surfaces; p++) check_collisions(*p, p + 1, surfaces);
}
