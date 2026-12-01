#include <PR/ultratypes.h>

#include "sm64.h"
#include "game/debug.h"
#include "game/level_update.h"
#include "game/mario.h"
#include "game/object_list_processor.h"
#include "math_util.h"
#include "surface_collision.h"
#include "surface_load.h"
#include "game/puppyprint.h"

static s32 surface_query_mask(s32 flags) {
    if (flags & COLLISION_FLAG_OCCLUDER) return SURFACE_FLAG_OCCLUDER;
    if (flags & COLLISION_FLAG_WATER_ONLY) return SURFACE_FLAG_WATER;
    s32 mask = flags & COLLISION_FLAG_CAMERA ? SURFACE_FLAG_CAMERA : SURFACE_FLAG_ACTOR;
    if (flags & COLLISION_FLAG_INCLUDE_INTANGIBLE) mask |= SURFACE_FLAG_INTANGIBLE;
    return mask;
}

s32 next_surface_leaf(struct SurfaceIterator *it, const struct SurfaceBounds *bounds) {
    while (it->tree != NULL) {
        while (it->node < it->tree->numNodes) {
            struct SurfaceBvhNode *node = &it->tree->nodes[it->node++];
            if (node->max[0] < bounds->min[0] || node->min[0] > bounds->max[0]
             || node->max[2] < bounds->min[2] || node->min[2] > bounds->max[2]
             || node->max[1] < bounds->min[1] || node->min[1] > bounds->max[1]) {
                if (node->count == 0) it->node = node->offset;
            } else if (node->count != 0) {
                it->surface = it->tree->surfaces + node->offset;
                it->end = it->surface + node->count;
                return TRUE;
            }
        }
        it->tree = it->tree->next;
        it->node = 0;
    }
    return FALSE;
}

static ALWAYS_INLINE void set_contact(struct SurfaceContact *hit, struct Surface *s) {
    if (hit != NULL) {
        hit->surface = s;
        if (s != NULL) {
            hit->normal = s->normal;
            hit->type = s->type;
        }
    }
}

static ALWAYS_INLINE f32 normal_dot(const struct Normal *n, const Vec3f v) {
    return n->x * v[0] + n->y * v[1] + n->z * v[2];
}

static ALWAYS_INLINE s32 inside_edge(const TerrainData *a, const TerrainData *b, s32 i, s32 j, f32 x, f32 y) {
    return (b[i] - a[i]) * (y - a[j]) >= (b[j] - a[j]) * (x - a[i]);
}

static ALWAYS_INLINE s32 inside_projection(const struct Surface *s, s32 i, s32 j, f32 x, f32 y, f32 facing) {
    const TerrainData *a = s->vertex1, *b = s->vertex2, *c = s->vertex3;
    if (facing < 0.0f) {
        b = s->vertex3;
        c = s->vertex2;
    }
    return inside_edge(a, b, i, j, x, y) && inside_edge(b, c, i, j, x, y) && inside_edge(c, a, i, j, x, y);
}

static s32 inside_triangle_3d(const struct Surface *s, const Vec3f p) {
    const struct Normal *n = &s->normal;
    if (absf(n->x) > absf(n->y) && absf(n->x) > absf(n->z)) {
        return inside_projection(s, 1, 2, p[1], p[2], n->x);
    }
    if (absf(n->z) > absf(n->y)) {
        return inside_projection(s, 0, 1, p[0], p[1], n->z);
    }
    return inside_projection(s, 2, 0, p[2], p[0], n->y);
}

// A vertical ray only needs an XZ point-in-triangle test. Flat faces also avoid a divide.
static ALWAYS_INLINE f32 vertical_ray(f32 x, f32 y, f32 z, f32 end, s32 upward, f32 minFacing,
                                      s32 flags, struct Surface **source) {
    s32 ix = x, iz = z, minY = upward ? y : end, maxY = upward ? end : y;
    f32 best = end;
    s32 mask = surface_query_mask(flags);
    *source = NULL;
    for (s32 dynamic = !(flags & COLLISION_FLAG_EXCLUDE_DYNAMIC); dynamic >= 0; dynamic--) {
        struct SurfaceTree *tree = dynamic ? gDynamicSurfaceIndex.first : gStaticSurfaceIndex.first;
        for (; tree != NULL; tree = tree->next) {
            for (u32 i = 0; i < tree->numNodes;) {
                struct SurfaceBvhNode *node = &tree->nodes[i++];
                if (node->max[0] < ix || node->min[0] > ix || node->max[2] < iz || node->min[2] > iz
                 || node->max[1] < minY || node->min[1] > maxY) {
                    if (!node->count) i = node->offset;
                    continue;
                }
                u32 bits = node->floorMask;
                if (upward) bits ^= (1u << node->count) - 1;
                if (!bits) continue;
                for (struct Surface *s = tree->surfaces + node->offset; bits; s++, bits >>= 1) {
                    if (!(bits & 1) || s->lowerY > maxY || s->upperY < minY || !(s->flags & mask)) continue;
                    if (upward ? -s->normal.y <= minFacing : (minFacing > 0.f && s->normal.y <= minFacing)) continue;
                    if (!inside_projection(s, 2, 0, z, x, upward ? -1.f : 1.f)) continue;
                    f32 h = s->lowerY == s->upperY ? s->lowerY : get_surface_height_at_location(x, z, s);
                    if (upward ? (h < y || h > best) : (h > y || h < best)) continue;
                    if (*source != NULL && h == best) continue;
                    *source = s;
                    best = h;
                    if (upward) maxY = h;
                    else minY = h;
                }
            }
        }
    }
    return best;
}

static f32 floor_ray(f32 x, f32 y, f32 z, f32 end, f32 minFacing, s32 flags, struct Surface **source) {
    return vertical_ray(x, y, z, end, FALSE, minFacing, flags, source);
}

static f32 ceil_ray(f32 x, f32 y, f32 z, f32 end, f32 minFacing, s32 flags, struct Surface **source) {
    return vertical_ray(x, y, z, end, TRUE, minFacing, flags, source);
}

static s32 ray_intersects_node(const struct SurfaceBvhNode *node, const Vec3f origin, const Vec3f invDir, f32 end) {
    f32 start = 0.0f;
    for (s32 i = 0; i < 3; i++) {
        if (invDir[i] == 0.0f) {
            if (origin[i] < node->min[i] || origin[i] > node->max[i]) return FALSE;
        } else {
            f32 a = (node->min[i] - origin[i]) * invDir[i];
            f32 b = (node->max[i] - origin[i]) * invDir[i];
            start = MAX(start, MIN(a, b));
            end = MIN(end, MAX(a, b));
            if (start > end) return FALSE;
        }
    }
    return TRUE;
}

f32 collision_raycast(const Vec3f origin, const Vec3f dir, f32 length, f32 minFacing,
                      s32 flags, struct SurfaceContact *hit) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.collision_raycast);
    PUPPYPRINT_GET_SNAPSHOT();
    struct Surface *nearest = NULL;
    if (length < 0.0f) goto done;
    if (!(flags & COLLISION_FLAG_TWO_SIDED) && dir[0] == 0.0f && dir[2] == 0.0f && minFacing >= 0.0f) {
        if (dir[1] == 0.0f) goto done;
        f32 end = origin[1] + dir[1] * length;
        f32 h = dir[1] > 0.0f ? ceil_ray(origin[0], origin[1], origin[2], end, minFacing, flags, &nearest)
                              : floor_ray(origin[0], origin[1], origin[2], end, minFacing, flags, &nearest);
        length = absf(h - origin[1]);
    } else {
        Vec3f invDir;
        s32 mask = surface_query_mask(flags);
        for (s32 i = 0; i < 3; i++) invDir[i] = dir[i] == 0.0f ? 0.0f : 1.0f / dir[i];
        for (s32 dynamic = !(flags & COLLISION_FLAG_EXCLUDE_DYNAMIC); dynamic >= 0; dynamic--) {
            struct SurfaceTree *tree = dynamic ? gDynamicSurfaceIndex.first : gStaticSurfaceIndex.first;
            for (; tree != NULL; tree = tree->next) {
                for (u32 i = 0; i < tree->numNodes;) {
                    struct SurfaceBvhNode *node = &tree->nodes[i++];
                    if (!ray_intersects_node(node, origin, invDir, length)) {
                        if (!node->count) i = node->offset;
                        continue;
                    }
                    for (u32 j = 0; j < node->count; j++) {
                        struct Surface *s = &tree->surfaces[node->offset + j];
                        f32 facing = -normal_dot(&s->normal, dir);
                        if (((flags & COLLISION_FLAG_TWO_SIDED) ? absf(facing) : facing) <= minFacing
                            || !(s->flags & mask)) continue;
                        f32 d = normal_dot(&s->normal, origin) + s->originOffset;
                        if (facing < 0.f) {
                            facing = -facing;
                            d = -d;
                        }
                        if (d < 0.0f || d > facing * length) continue;
                        d /= facing;
                        Vec3f p = { origin[0] + dir[0] * d, origin[1] + dir[1] * d, origin[2] + dir[2] * d };
                        if (!inside_triangle_3d(s, p)) continue;
                        length = d;
                        nearest = s;
                    }
                }
            }
        }
    }
done:
    set_contact(hit, nearest);
    profiler_collision_update(first);
    return nearest != NULL ? length : -1.0f;
}

// The ray advances one unit of view depth per step. Try last frame's triangle first.
f32 collision_occlusion_depth(const Vec3f eye, const Vec3f ray, f32 near, f32 far,
                             struct Surface **blocker, s32 *raysLeft) {
    struct Surface *s = *blocker;
    if (s) {
        f32 facing = -normal_dot(&s->normal, ray);
        f32 d = normal_dot(&s->normal, eye) + s->originOffset;
        if (facing > 0.f && d > near * facing && d < far * facing) {
            d /= facing;
            Vec3f p = { eye[0] + ray[0] * d, eye[1] + ray[1] * d, eye[2] + ray[2] * d };
            if (inside_triangle_3d(s, p)) return d;
        }
    }
    *blocker = NULL;
    if (!*raysLeft) return -1.f;
    (*raysLeft)--;
    Vec3f start, dir;
    f32 length = vec3_mag(ray);
    vec3_scale_dest(dir, ray, 1.f / length);
    for (s32 i = 0; i < 3; i++) start[i] = eye[i] + ray[i] * near;
    struct SurfaceContact hit;
    f32 d = collision_raycast(start, dir, (far - near) * length, 0.f,
                              COLLISION_FLAG_OCCLUDER | COLLISION_FLAG_EXCLUDE_DYNAMIC, &hit);
    *blocker = hit.surface;
    return d < 0.f ? far : near + d / length;
}

static f32 cast_floor(f32 x, f32 y, f32 z, f32 minFacing, s32 flags, struct Surface **source) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.collision_floor);
    PUPPYPRINT_GET_SNAPSHOT();
    f32 h = FLOOR_LOWER_LIMIT;
    *source = NULL;
    y += FIND_FLOOR_BUFFER;
    if (!is_outside_level_bounds(x, z) && y >= h) {
        h = floor_ray(x, y, z, h, minFacing, flags, source);
        if (*source == NULL) gNumFindFloorMisses++;
    }
#ifdef VANILLA_DEBUG
    gNumCalls.floor++;
#endif
    profiler_collision_update(first);
    return h;
}

f32 find_floor_height(f32 x, f32 y, f32 z) {
    struct Surface *source;
    return cast_floor(x, y, z, 0.0f, gCollisionFlags, &source);
}

f32 find_floor(f32 x, f32 y, f32 z, struct Surface **floor) {
    return cast_floor(x, y, z, 0.0f, gCollisionFlags, floor);
}

f32 find_actor_floor(const struct Object *obj, const Vec3f pos, f32 offset, struct SurfaceContact *hit) {
    f32 minFacing = obj == gMarioObject ? WALL_MAX_UP : 0.0f;
    if (obj->gravityDir[1] != -1.0f) {
        Vec3f origin;
        obj_offset_up(obj, origin, pos, offset + FIND_FLOOR_BUFFER);
        f32 distance = collision_raycast(origin, obj->gravityDir, LEVEL_RAY_LENGTH, minFacing, gCollisionFlags, hit);
        return distance < 0.0f ? FLOOR_LOWER_LIMIT : obj_height(obj, origin) - distance;
    }
    struct Surface *source;
    f32 height = cast_floor(pos[0], pos[1] + offset, pos[2], minFacing, gCollisionFlags, &source);
    set_contact(hit, source);
    return height;
}

static f32 cast_ceil(f32 x, f32 y, f32 z, f32 end, struct Surface **source) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.collision_ceil);
    PUPPYPRINT_GET_SNAPSHOT();
    s32 flags = gCollisionFlags;
    f32 h = CELL_HEIGHT_LIMIT;
    *source = NULL;
    if (!is_outside_level_bounds(x, z) && end >= y) {
        h = ceil_ray(x, y, z, end, WALL_MAX_UP, flags, source);
    }
#ifdef VANILLA_DEBUG
    gNumCalls.ceil++;
#endif
    profiler_collision_update(first);
    return *source != NULL ? h : CELL_HEIGHT_LIMIT;
}

f32 find_ceil(f32 x, f32 y, f32 z, struct Surface **ceil) {
    return cast_ceil(x, y, z, CELL_HEIGHT_LIMIT, ceil);
}

f32 find_actor_ceil(const struct Object *obj, const Vec3f pos, f32 floorHeight, f32 clearance, struct SurfaceContact *hit) {
    f32 heightHere = obj_height(obj, pos);
    f32 base = floorHeight == FLOOR_LOWER_LIMIT ? heightHere : MAX(heightHere, floorHeight);
    if (obj->gravityDir[1] != -1.0f) {
        Vec3f origin, up;
        obj_offset_up(obj, origin, pos, base + 3.0f - heightHere);
        vec3_scale_dest(up, obj->gravityDir, -1.0f);
        f32 distance = collision_raycast(origin, up, clearance - 3.0f, WALL_MAX_UP, gCollisionFlags, hit);
        return distance < 0.0f ? CELL_HEIGHT_LIMIT : base + 3.0f + distance;
    }
    struct Surface *source;
    f32 height = cast_ceil(pos[0], base + 3.0f, pos[2], base + clearance, &source);
    set_contact(hit, source);
    return height;
}

// Return center minus the closest point on an edge or vertex. An interior
// projection uses the cached face plane and needs no barycentric division.
static s32 sphere_edge_delta(const struct Surface *s, const Vec3f center, Vec3f delta) {
    Vec3f ab, ac, ap;
    vec3_diff(ab, s->vertex2, s->vertex1);
    vec3_diff(ac, s->vertex3, s->vertex1);
    vec3_diff(ap, center, s->vertex1);
    f32 d1 = vec3_dot(ab, ap), d2 = vec3_dot(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) {
        vec3_copy(delta, ap);
        return TRUE;
    }

    Vec3f bp;
    vec3_diff(bp, center, s->vertex2);
    f32 d3 = vec3_dot(ab, bp), d4 = vec3_dot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) {
        vec3_copy(delta, bp);
        return TRUE;
    }
    if (d1 >= 0.0f && d3 <= 0.0f && d1 * d4 < d3 * d2) {
        f32 t = d1 / (d1 - d3);
        for (s32 i = 0; i < 3; i++) delta[i] = ap[i] - t * ab[i];
        return TRUE;
    }

    Vec3f cp;
    vec3_diff(cp, center, s->vertex3);
    f32 d5 = vec3_dot(ab, cp), d6 = vec3_dot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) {
        vec3_copy(delta, cp);
        return TRUE;
    }
    if (d2 >= 0.0f && d6 <= 0.0f && d5 * d2 < d1 * d6) {
        f32 t = d2 / (d2 - d6);
        for (s32 i = 0; i < 3; i++) delta[i] = ap[i] - t * ac[i];
        return TRUE;
    }
    if (d4 >= d3 && d5 >= d6 && d3 * d6 < d5 * d4) {
        f32 t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        for (s32 i = 0; i < 3; i++) delta[i] = bp[i] - t * (ac[i] - ab[i]);
        return TRUE;
    }
    return FALSE;
}

static s32 can_pass_grates(s32 flags) {
    return !(flags & COLLISION_FLAG_CAMERA) && o != NULL
        && ((o->activeFlags & ACTIVE_FLAG_MOVE_THROUGH_GRATE) || (o == gMarioObject && (gMarioState->flags & MARIO_VANISH_CAP)));
}

// The face plane gives the earliest possible impact. Outside the triangle,
// advance to the tangent plane of its nearest edge or vertex and try again.
static void sweep_wall_sphere(struct Surface *s, const Vec3f center, const Vec3f move, f32 radius,
                              f32 distance, f32 approach, struct SweepHit *hit) {
    if (distance < 0.0f || distance - MAX(approach, 0.0f) * hit->time > radius) return;
    f32 t = distance > radius ? (distance - radius) / approach : 0.0f;
    for (s32 i = 0; i < 8 && t <= hit->time; i++) {
        Vec3f p, normal;
        for (s32 axis = 0; axis < 3; axis++) p[axis] = center[axis] + move[axis] * t;
        f32 gap = distance - approach * t;
        if (gap < -0.01f) return;
        f32 closing = approach;
        if (sphere_edge_delta(s, p, normal) && vec3_sumsq(normal) > 0.000001f) {
            gap = vec3_mag(normal);
            vec3_scale(normal, 1.0f / gap);
            closing = -vec3_dot(normal, move);
        } else {
            vec3_set(normal, s->normal.x, s->normal.y, s->normal.z);
        }
        gap -= radius;
        if (closing <= 0.0001f && gap >= -0.01f) return;
        if (gap <= 0.01f || i == 7) {
            hit->face.surface = s;
            vec3_copy(hit->normal, normal);
            hit->depth = MAX(-gap, 0.0f);
            hit->time = t;
            return;
        }
        t += gap / closing;
    }
}

s32 sweep_actor(const Vec3f pos, const Vec3f move, const Vec3f up, const struct ActorShape *shape,
                struct SweepHit *hit) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.collision_wall);
    PUPPYPRINT_GET_SNAPSHOT();
    f32 radius = shape->radius;
    Vec3f lower, upper, head;
    struct SurfaceBounds bounds;
    for (s32 i = 0; i < 3; i++) {
        lower[i] = pos[i] + up[i] * shape->lowerOffset;
        upper[i] = pos[i] + up[i] * shape->upperOffset;
        head[i] = pos[i] + up[i] * shape->height;
        bounds.min[i] = MIN(MIN(lower[i], upper[i]) - radius, MIN(pos[i], head[i])) + MIN(move[i], 0.0f);
        bounds.max[i] = MAX(MAX(lower[i], upper[i]) + radius, MAX(pos[i], head[i])) + MAX(move[i], 0.0f);
    }

    hit->time = 1.0f;
    hit->face.surface = NULL;
    s32 flags = gCollisionFlags;
    s32 passGrates = can_pass_grates(flags);
    s32 mask = surface_query_mask(flags);
    s32 worldUp = up[1] == 1.0f;
    for (s32 dynamic = !(flags & COLLISION_FLAG_EXCLUDE_DYNAMIC); dynamic >= 0; dynamic--) {
        struct SurfaceIterator it = { .tree = dynamic ? gDynamicSurfaceIndex.first : gStaticSurfaceIndex.first };
        while (next_surface_leaf(&it, &bounds)) {
            for (struct Surface *s = it.surface; s < it.end; s++) {
                if (s->lowerY > bounds.max[1] || s->upperY < bounds.min[1] || !(s->flags & mask)) continue;
                f32 normalUp = worldUp ? s->normal.y : normal_dot(&s->normal, up);
                f32 approach = -normal_dot(&s->normal, move);
                if (shape->height == 0.0f || absf(normalUp) <= WALL_MAX_UP) {
                    if (radius == 0.0f || (passGrates && s->type == SURFACE_VANISH_CAP_WALLS)) continue;
                    f32 d = normal_dot(&s->normal, pos) + s->originOffset;
                    sweep_wall_sphere(s, lower, move, radius, d + shape->lowerOffset * normalUp, approach, hit);
                    if (shape->upperOffset != shape->lowerOffset) {
                        sweep_wall_sphere(s, upper, move, radius, d + shape->upperOffset * normalUp, approach, hit);
                    }
                } else if (approach > 0.0001f) {
                    const f32 *origin = normalUp > 0.0f ? pos : head;
                    f32 d = normal_dot(&s->normal, origin) + s->originOffset;
                    if (d < -0.01f || d > approach * hit->time) continue;
                    f32 t = MAX(d, 0.0f) / approach;
                    Vec3f p;
                    for (s32 i = 0; i < 3; i++) p[i] = origin[i] + move[i] * t;
                    if (!inside_triangle_3d(s, p)) continue;
                    hit->face.surface = s;
                    vec3_set(hit->normal, s->normal.x, s->normal.y, s->normal.z);
                    hit->time = t;
                    hit->depth = 0.0f;
                }
            }
        }
    }
    set_contact(&hit->face, hit->face.surface);
    profiler_collision_update(first);
    return hit->face.surface != NULL;
}

enum SphereContact { SPHERE_MISS, SPHERE_PUSH, SPHERE_CONTACT };

static s32 push_sphere(const Vec3f center, const Vec3f up, f32 radius, const struct Surface *s,
                       f32 normalUp, f32 maxContactUp, Vec3f push) {
    f32 distance = normal_dot(&s->normal, center) + s->originOffset;
    if (distance <= -radius || distance >= radius) return SPHERE_MISS;

    s32 report = absf(normalUp) <= maxContactUp;
    f32 scale;
    if (sphere_edge_delta(s, center, push) && vec3_sumsq(push) > 0.000001f) {
        f32 d2 = vec3_sumsq(push);
        if (distance < 0.0f || d2 >= radius * radius) return SPHERE_MISS;
        f32 height = vec3_dot(push, up);
        if (height * height > maxContactUp * maxContactUp * d2) report = FALSE;
        for (s32 i = 0; i < 3; i++) push[i] -= height * up[i];
        f32 lateralSq = vec3_sumsq(push);
        if (lateralSq < 0.0001f) return SPHERE_MISS;
        scale = sqrtf((radius * radius - height * height) / lateralSq) - 1.0f;
    } else {
        push[0] = s->normal.x - up[0] * normalUp;
        push[1] = s->normal.y - up[1] * normalUp;
        push[2] = s->normal.z - up[2] * normalUp;
        scale = (radius - distance) / (1.0f - normalUp * normalUp);
    }
    vec3_scale(push, scale);
    return report ? SPHERE_CONTACT : SPHERE_PUSH;
}

static ALWAYS_INLINE void sphere_bounds(struct SurfaceBounds *bounds, const Vec3f center, f32 radius) {
    for (s32 i = 0; i < 3; i++) {
        bounds->min[i] = center[i] - radius;
        bounds->max[i] = center[i] + radius;
    }
}

s32 resolve_wall_sphere(Vec3f pos, const Vec3f up, f32 offset, f32 radius,
                        f32 maxContactUp, struct SurfaceContact *hit) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.collision_wall);
    PUPPYPRINT_GET_SNAPSHOT();
    s32 flags = gCollisionFlags;
    struct Surface *wall = NULL;
    s32 worldUp = up[0] == 0.0f && up[1] == 1.0f && up[2] == 0.0f;
    Vec3f center, push;
    for (s32 i = 0; i < 3; i++) center[i] = pos[i] + up[i] * offset;
    struct SurfaceBounds bounds;
    sphere_bounds(&bounds, center, radius);
    s32 passGrates = can_pass_grates(flags);
    s32 mask = surface_query_mask(flags);
    for (s32 dynamic = !(flags & COLLISION_FLAG_EXCLUDE_DYNAMIC); dynamic >= 0; dynamic--) {
        struct SurfaceIterator it = { .tree = dynamic ? gDynamicSurfaceIndex.first : gStaticSurfaceIndex.first };
        while (next_surface_leaf(&it, &bounds)) {
            for (struct Surface *s = it.surface; s < it.end; s++) {
                if (s->lowerY > bounds.max[1] || s->upperY < bounds.min[1]) continue;
                f32 normalUp = worldUp ? s->normal.y : normal_dot(&s->normal, up);
                if (absf(normalUp) > WALL_MAX_UP || !(s->flags & mask)) continue;
                if (passGrates && s->type == SURFACE_VANISH_CAP_WALLS) continue;
                s32 contact = push_sphere(center, up, radius, s, normalUp, maxContactUp, push);
                if (contact == SPHERE_MISS) continue;
                vec3_add(pos, push);
                vec3_add(center, push);
                sphere_bounds(&bounds, center, radius);
                if (contact == SPHERE_CONTACT && (wall == NULL || s->type == SURFACE_BURNING)) wall = s;
            }
        }
    }
    set_contact(hit, wall);
#ifdef VANILLA_DEBUG
    gNumCalls.wall++;
#endif
    profiler_collision_update(first);
    return wall != NULL;
}

s32 f32_find_wall_collision(f32 *x, f32 *y, f32 *z, f32 offset, f32 radius) {
    Vec3f pos = { *x, *y, *z };
    s32 hit = resolve_wall_sphere(pos, gVec3fY, offset, radius, 1.0f, NULL);
    *x = pos[0];
    *y = pos[1];
    *z = pos[2];
    return hit;
}

/**
 * Get the room index at a given position.
 */
s32 get_room_at_pos(f32 x, f32 y, f32 z) {
    if (gCurrentArea && gCurrentArea->zone && gCurrentArea->zone->surfaceRooms.size) {
        struct Surface *floor;

        cast_floor(x, y, z, 0.0f, gCollisionFlags | COLLISION_FLAG_EXCLUDE_DYNAMIC | COLLISION_FLAG_INCLUDE_INTANGIBLE, &floor);

        if (floor != NULL) {
            return floor->room;
        }
    }

    return -1;
}

/**
 * Find the highest water floor under a given position and return the height.
 */
static f32 find_water_floor(s32 x, s32 y, s32 z) {
    if (!gStaticSurfaceIndex.hasWater || is_outside_level_bounds(x, z)) return FLOOR_LOWER_LIMIT;

    struct SurfaceBounds bounds = { { x, y + FIND_FLOOR_BUFFER, z }, { x, S32_MAX, z } };
    struct SurfaceIterator it = { .tree = gStaticSurfaceIndex.first };
    struct Surface *surf;
    f32 limit = (f32)S32_MAX;
    while ((surf = next_surface(&it, &bounds)) != NULL) {
        if (surf->type != SURFACE_NEW_WATER_BOTTOM || absf(surf->normal.y) < 0.01f) continue;
        if (!inside_projection(surf, 2, 0, z, x, surf->normal.y)) continue;
        f32 height = get_surface_height_at_location(x, z, surf);
        if (height < bounds.min[1] || height >= limit) continue;
        limit = height;
        bounds.max[1] = height;
    }

    f32 top = FLOOR_LOWER_LIMIT;
    bounds.min[1] = FLOOR_LOWER_LIMIT;
    it = (struct SurfaceIterator){ .tree = gStaticSurfaceIndex.first };
    while ((surf = next_surface(&it, &bounds)) != NULL) {
        if (surf->type != SURFACE_NEW_WATER || absf(surf->normal.y) < 0.01f) continue;
        if (!inside_projection(surf, 2, 0, z, x, surf->normal.y)) continue;
        f32 height = get_surface_height_at_location(x, z, surf);
        if (height > limit || height <= top) continue;
        top = height;
        bounds.min[1] = top;
    }
#ifdef VANILLA_DEBUG
    gNumCalls.floor++;
#endif
    return top;
}

/**************************************************
 *               ENVIRONMENTAL BOXES              *
 **************************************************/

// Return the distance to the nearest water surface facing the ray, or -1 on a miss.
f32 raycast_water_surface(const Vec3f origin, const Vec3f dir, f32 length, Vec3f normal) {
    if (length < 0.0f) return -1.0f;
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.collision_water);
    PUPPYPRINT_GET_SNAPSHOT();
    f32 best = -1.0f;
    if (gStaticSurfaceIndex.hasWater) {
        struct SurfaceContact hit;
        best = collision_raycast(origin, dir, length, 0.0f,
                                 COLLISION_FLAG_WATER_ONLY | COLLISION_FLAG_EXCLUDE_DYNAMIC, &hit);
        if (hit.surface != NULL) {
            vec3_set(normal, hit.normal.x, hit.normal.y, hit.normal.z);
            length = best;
        }
    }
    if (gEnvironmentRegions != NULL && dir[1] < 0.0f) {
        const struct EnvironmentRegion *box = gEnvironmentRegions->boxes;
        f32 invY = -1.0f / dir[1];
        for (s32 i = 0; i < gEnvironmentRegions->count; i++, box++) {
            if (box->id >= 50) continue;
            f32 distance = (origin[1] - box->height) * invY;
            if (distance < 0.0f || distance > length) continue;
            f32 x = origin[0] + dir[0] * distance;
            f32 z = origin[2] + dir[2] * distance;
            if (x < box->x1 || x > box->x2 || z < box->z1 || z > box->z2) continue;
            best = length = distance;
            vec3_copy(normal, gVec3fY);
        }
    }
    profiler_collision_update(first);
    return best;
}

/**
 * Finds the height of water at a given location.
 */
s32 find_water_level(s32 x, s32 y, s32 z) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.collision_water);
    PUPPYPRINT_GET_SNAPSHOT();
    s32 waterLevel = find_water_floor(x, y, z);

    if (gEnvironmentRegions && waterLevel == FLOOR_LOWER_LIMIT) {
        for (s32 i = 0; i < gEnvironmentRegions->count; i++) {
            const struct EnvironmentRegion *box = &gEnvironmentRegions->boxes[i];
            if (box->id < 50 && x >= box->x1 && x <= box->x2 && z >= box->z1 && z <= box->z2) {
                waterLevel = box->height;
                break;
            }
        }
    }
    profiler_collision_update(first);

    return waterLevel;
}

/**
 * Finds the height of the poison gas (used only in HMC) at a given location.
 */
s32 find_poison_gas_level(s32 x, s32 z) {
    s32 gasLevel = FLOOR_LOWER_LIMIT;
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.collision_water);
    PUPPYPRINT_GET_SNAPSHOT();

    if (gEnvironmentRegions) {
        for (s32 i = 0; i < gEnvironmentRegions->count; i++) {
            const struct EnvironmentRegion *box = &gEnvironmentRegions->boxes[i];
            if (box->id >= 50 && box->id % 10 == 0 && x > box->x1 && x < box->x2
                && z > box->z1 && z < box->z2) {
                gasLevel = box->height;
                break;
            }
        }
    }
    profiler_collision_update(first);
    return gasLevel;
}

/**************************************************
 *                      DEBUG                     *
 **************************************************/

#ifdef VANILLA_DEBUG
void debug_surface_info(void) {
    print_debug_top_down_mapinfo("bvh nodes %d", gStaticSurfaceIndex.numNodes + gDynamicSurfaceIndex.numNodes);

    set_text_array_x_y(80, -3);

    print_debug_top_down_mapinfo("%d", gNumCalls.floor);
    print_debug_top_down_mapinfo("%d", gNumCalls.wall);
    print_debug_top_down_mapinfo("%d", gNumCalls.ceil);

    set_text_array_x_y(-80, 0);

    print_debug_top_down_mapinfo("statbg %d", gStaticSurfaceIndex.numSurfaces);
    print_debug_top_down_mapinfo("movebg %d", gDynamicSurfaceIndex.numSurfaces);

    gNumCalls.floor = 0;
    gNumCalls.ceil = 0;
    gNumCalls.wall = 0;
}
#endif
