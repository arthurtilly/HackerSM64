#include <PR/ultratypes.h>

#include "sm64.h"
#include "game/ingame_menu.h"
#include "graph_node.h"
#include "behavior_script.h"
#include "behavior_data.h"
#include "debugger/assert.h"
#include "game/memory.h"
#include "game/object_helpers.h"
#include "game/game_init.h"
#include "surface_collision.h"
#include "math_util.h"
#include "game/mario.h"
#include "game/object_list_processor.h"
#include "surface_load.h"
#include "game/puppyprint.h"
#include "game/debug.h"

#include "config.h"

static u8 *sDynamicSurfacePool;

struct SurfaceBatch {
    struct Surface *surfaces;
    u32 count, capacity;
};

union CollisionPose {
    struct { Vec3f pos, scale; Vec3i angles; } local;
    Mat4 world;
};

// One record per in-range collision load at the area's peak. The geometry stays
// in the frame pool and can be reused while it occupies the same byte range.
struct DynamicTreeCache {
    struct DynamicTreeCache *next;
    struct Object *object;
    const BehaviorScript *behavior;
    const TerrainData *model;
    struct SurfaceTree *tree;
    u32 offset, frame, poseSize;
    union CollisionPose pose;
};

static struct DynamicTreeCache *sDynamicCaches, **sNextDynamicCache = &sDynamicCaches;
static u32 sDynamicFrame;
static union {
    TerrainData vertices[600];
    u16 indices[DYNAMIC_SURFACE_POOL_SIZE / sizeof(struct Surface)];
} sObjectScratch;

#define SURFACES_PER_LEAF 8

struct SurfaceIndex gStaticSurfaceIndex, gDynamicSurfaceIndex;

static ALWAYS_INLINE s32 centroid_sum(struct Surface *s, s32 axis) {
    return s->vertex1[axis] + s->vertex2[axis] + s->vertex3[axis];
}

static void include_surface(struct SurfaceBvhNode *box, const struct Surface *s) {
    for (s32 i = 0; i < 3; i += 2) {
        s32 a = s->vertex1[i], b = s->vertex2[i], c = s->vertex3[i];
        box->min[i] = MIN((s32)box->min[i], min_3(a, b, c));
        box->max[i] = MAX((s32)box->max[i], max_3(a, b, c));
    }
    box->min[1] = MIN(box->min[1], s->lowerY);
    box->max[1] = MAX(box->max[1], s->upperY);
}

static f32 box_area(const struct SurfaceBvhNode *box) {
    f32 x = (f32)box->max[0] - box->min[0];
    f32 y = (f32)box->max[1] - box->min[1];
    f32 z = (f32)box->max[2] - box->min[2];
    return x * y + x * z + y * z;
}

static void sort_centroids(struct Surface *surfaces, u16 *indices, s32 count, s32 axis) {
    s32 gap = 1;
    while (gap < count / 3) gap = 3 * gap + 1;
    for (; gap; gap /= 3) {
        for (s32 i = gap; i < count; i++) {
            u16 id = indices[i];
            s32 center = centroid_sum(&surfaces[id], axis);
            s32 j = i;
            while (j >= gap) {
                u16 prev = indices[j - gap];
                s32 prevCenter = centroid_sum(&surfaces[prev], axis);
                if (prevCenter < center || (prevCenter == center && prev <= id)) break;
                indices[j] = prev;
                j -= gap;
            }
            indices[j] = id;
        }
    }
}

// One side must contain whole leaves to keep the tree in its allocated node budget.
static ALWAYS_INLINE s32 can_split_at(s32 left, s32 right) {
    return left % SURFACES_PER_LEAF == 0 || right % SURFACES_PER_LEAF == 0;
}

static s32 split_static_surfaces(struct Surface *surfaces, u16 *indices, s32 count, f32 *costs) {
    f32 bestCost = __FLT_MAX__;
    s32 bestAxis = 0, bestSplit = 0;
    for (s32 axis = 0; axis < 3; axis++) {
        sort_centroids(surfaces, indices, count, axis);
        struct SurfaceBvhNode box;
        vec3_copy(box.min, surfaces[indices[count - 1]].vertex1);
        vec3_copy(box.max, box.min);
        s32 n = 0;
        for (s32 i = count - 1; i > 0; i--) {
            include_surface(&box, &surfaces[indices[i]]);
            if (can_split_at(i, count - i)) costs[n++] = box_area(&box) * (count - i);
        }
        vec3_copy(box.min, surfaces[indices[0]].vertex1);
        vec3_copy(box.max, box.min);
        for (s32 i = 1; i < count; i++) {
            include_surface(&box, &surfaces[indices[i - 1]]);
            if (!can_split_at(i, count - i)) continue;
            f32 cost = box_area(&box) * i + costs[--n];
            if (cost < bestCost || (cost == bestCost && ABS(2 * i - count) < ABS(2 * bestSplit - count))) {
                bestCost = cost;
                bestAxis = axis;
                bestSplit = i;
            }
        }
    }
    if (bestAxis != 2) sort_centroids(surfaces, indices, count, bestAxis);
    return bestSplit;
}

// Partition the references at the median without moving any Surface objects.
static void split_surfaces(struct SurfaceTree *tree, u16 *indices, s32 first, s32 end, s32 mid) {
    Vec3i min, max;
    for (s32 axis = 0; axis < 3; axis++) {
        min[axis] = max[axis] = centroid_sum(&tree->surfaces[indices[first]], axis);
    }
    for (s32 i = first + 1; i < end; i++) {
        struct Surface *s = &tree->surfaces[indices[i]];
        for (s32 axis = 0; axis < 3; axis++) {
            s32 center = centroid_sum(s, axis);
            min[axis] = MIN(min[axis], center);
            max[axis] = MAX(max[axis], center);
        }
    }
    s32 axis = 0;
    for (s32 i = 1; i < 3; i++) {
        if (max[i] - min[i] > max[axis] - min[axis]) axis = i;
    }
    while (end - first > 1) {
        s32 pivot = centroid_sum(&tree->surfaces[indices[(first + end) / 2]], axis);
        s32 lo = first, hi = end - 1;
        while (lo <= hi) {
            while (centroid_sum(&tree->surfaces[indices[lo]], axis) < pivot) lo++;
            while (centroid_sum(&tree->surfaces[indices[hi]], axis) > pivot) hi--;
            if (lo <= hi) {
                u16 tmp = indices[lo];
                indices[lo++] = indices[hi];
                indices[hi--] = tmp;
            }
        }
        if (mid <= hi) end = hi + 1;
        else if (mid >= lo) first = lo;
        else break;
    }
}

static u32 build_node(struct SurfaceTree *tree, u16 *indices, u32 nodeIndex, s32 first, s32 end, s32 sahDepth) {
    struct SurfaceBvhNode *node = &tree->nodes[nodeIndex];
    s32 count = end - first;
    if (count <= SURFACES_PER_LEAF) {
        u32 floorMask = 0;
        struct Surface *s = &tree->surfaces[indices[first]];
        vec3_copy(node->min, s->vertex1);
        vec3_copy(node->max, s->vertex1);
        for (s32 i = first; i < end; i++) {
            s = &tree->surfaces[indices[i]];
            include_surface(node, s);
            if (s->normal.y > 0.0f) floorMask |= 1u << (i - first);
        }
        node->offset = first;
        node->floorMask = floorMask;
        node->count = count;
        return nodeIndex + 1;
    }

    s32 mid;
    if (sahDepth > 0) {
        // The unbuilt children have space for both candidate cuts per leaf.
        mid = first + split_static_surfaces(tree->surfaces, indices + first, count, (f32 *)(node + 1));
    } else {
        s32 leaves = (count + SURFACES_PER_LEAF - 1) / SURFACES_PER_LEAF;
        mid = first + (leaves / 2) * SURFACES_PER_LEAF;
        split_surfaces(tree, indices, first, end, mid);
    }
    u32 left = nodeIndex + 1;
    u32 right = build_node(tree, indices, left, first, mid, sahDepth - 1);
    u32 next = build_node(tree, indices, right, mid, end, sahDepth - 1);
    for (s32 i = 0; i < 3; i++) {
        node->min[i] = MIN(tree->nodes[left].min[i], tree->nodes[right].min[i]);
        node->max[i] = MAX(tree->nodes[left].max[i], tree->nodes[right].max[i]);
    }
    node->offset = next;
    node->floorMask = 0;
    node->count = 0;
    return next;
}

// Pack each leaf's triangles together. The permutation is scratch space reclaimed
// after construction, and queries can walk a leaf with a single pointer.
static void reorder_surfaces(struct Surface *surfaces, u16 *indices, u32 count) {
    for (u32 i = 0; i < count; i++) {
        if (indices[i] == i) continue;
        struct Surface saved;
        bcopy(&surfaces[i], &saved, sizeof(saved));
        u32 dst = i;
        while (indices[dst] != i) {
            u32 src = indices[dst];
            bcopy(&surfaces[src], &surfaces[dst], sizeof(saved));
            indices[dst] = dst;
            dst = src;
        }
        bcopy(&saved, &surfaces[dst], sizeof(saved));
        indices[dst] = dst;
    }
}

static void link_surface_tree(struct SurfaceIndex *index, struct SurfaceTree *tree) {
    tree->next = index->first;
    index->first = tree;
    index->numNodes += tree->numNodes;
    index->numSurfaces += tree->numSurfaces;
}

static void build_surface_tree(struct SurfaceIndex *index, struct SurfaceBatch *batch) {
    u32 used = ALIGN16(batch->count * sizeof(struct Surface));
    for (u32 first = 0; first < batch->count;) {
        u32 count = MIN(batch->count - first, 0x10000u);
        u32 leaves = (count + SURFACES_PER_LEAF - 1) / SURFACES_PER_LEAF;
        u32 nodes = 2 * leaves - 1;
        struct SurfaceTree *tree = (struct SurfaceTree *)((u8 *)batch->surfaces + used);
        u16 *indices = (u16 *)(tree->nodes + nodes);
        used = ALIGN16(used + sizeof(*tree) + nodes * sizeof(*tree->nodes));
        u32 required = used;
        if (index == &gDynamicSurfaceIndex) {
            // Leave the next actor's previous-frame surfaces intact.
            indices = sObjectScratch.indices;
        } else {
            required += count * sizeof(*indices);
        }
        aggressf(required <= batch->capacity, "Collision tree exceeds surface pool");

        tree->surfaces = batch->surfaces + first;
        tree->numNodes = nodes;
        tree->numSurfaces = count;
        for (u32 i = 0; i < count; i++) indices[i] = i;
        // Switch to balanced splits before a lopsided static tree can exhaust the game stack.
        build_node(tree, indices, 0, 0, count, index == &gStaticSurfaceIndex ? 20 : 0);
        if (leaves > 1) reorder_surfaces(tree->surfaces, indices, count);

        link_surface_tree(index, tree);
        first += count;
    }
    index->bytes += used;
}

static struct SurfaceBatch start_static_batch(void) {
    u32 capacity = main_pool_available() - 0x10;
    struct SurfaceBatch batch = { main_pool_alloc(capacity, MEMORY_POOL_LEFT), 0, capacity };
    return batch;
}

static void finish_static_batch(struct SurfaceIndex *index, struct SurfaceBatch *batch) {
    u32 previousBytes = index->bytes;
    build_surface_tree(index, batch);
    main_pool_realloc(batch->surfaces, index->bytes - previousBytes);
}

static struct Surface *read_surface_data(struct SurfaceBatch *batch, TerrainData *vertexData, TerrainData *indices) {
    TerrainData *a = vertexData + 3 * indices[0];
    TerrainData *b = vertexData + 3 * indices[1];
    TerrainData *c = vertexData + 3 * indices[2];
    Vec3f ab, bc, normal;
    vec3_diff(ab, b, a);
    vec3_diff(bc, c, b);
    vec3_cross(normal, ab, bc);
    f32 lengthSq = vec3_sumsq(normal);
    if (lengthSq == 0.0f) return NULL;
    f32 invLength = 1.0f / sqrtf(lengthSq);
    vec3_scale(normal, invLength);

    struct Surface *surface = &batch->surfaces[batch->count++];
    vec3_copy(surface->vertex1, a);
    vec3_copy(surface->vertex2, b);
    vec3_copy(surface->vertex3, c);
    surface->normal.x = normal[0];
    surface->normal.y = normal[1];
    surface->normal.z = normal[2];
    surface->originOffset = -vec3_dot(normal, a);
    surface->lowerY = min_3(a[1], b[1], c[1]);
    surface->upperY = max_3(a[1], b[1], c[1]);
    return surface;
}

#ifndef ALL_SURFACES_HAVE_FORCE
/**
 * Returns whether a surface has exertion/moves Mario
 * based on the surface type.
 */
static s32 surface_has_force(s32 surfaceType) {
    s32 hasForce = FALSE;

    switch (surfaceType) {
        case SURFACE_0004: // Unused
        case SURFACE_FLOWING_WATER:
        case SURFACE_DEEP_MOVING_QUICKSAND:
        case SURFACE_SHALLOW_MOVING_QUICKSAND:
        case SURFACE_MOVING_QUICKSAND:
        case SURFACE_HORIZONTAL_WIND:
        case SURFACE_INSTANT_MOVING_QUICKSAND:
            hasForce = TRUE;
            break;

        default:
            break;
    }
    return hasForce;
}
#endif

// Classify a whole run of triangles once, before it goes into the collision tree.
static s32 surface_query_flags(s32 surfaceType) {
    switch (surfaceType) {
        case SURFACE_NO_CAM_COLLISION:
        case SURFACE_NO_CAM_COLLISION_77: // Unused
        case SURFACE_NO_CAM_COL_VERY_SLIPPERY:
        case SURFACE_NO_CAM_COL_SLIPPERY:
        case SURFACE_SWITCH:
            return SURFACE_FLAG_ACTOR;
        case SURFACE_CAMERA_BOUNDARY:
            return SURFACE_FLAG_CAMERA;
        case SURFACE_INTANGIBLE:
            return SURFACE_FLAG_INTANGIBLE;
        case SURFACE_NEW_WATER:
            return SURFACE_FLAG_WATER;
        case SURFACE_NEW_WATER_BOTTOM:
            return 0;
        case SURFACE_DEATH_PLANE:
        case SURFACE_VERTICAL_WIND:
        case SURFACE_WATER:
        case SURFACE_FLOWING_WATER:
        case SURFACE_VANISH_CAP_WALLS:
            return SURFACE_FLAG_ACTOR | SURFACE_FLAG_CAMERA;
        default:
            return SURFACE_FLAG_ACTOR | SURFACE_FLAG_CAMERA | SURFACE_FLAG_OCCLUDER;
    }
}

/**
 * Load in the surfaces for a given surface type. This includes setting the flags,
 * exertion, and room.
 */
static void load_surfaces(struct SurfaceBatch *batch, TerrainData **data, TerrainData *vertexData,
                          s32 surfaceType, RoomData **rooms, s32 flags) {
    s32 count = *(*data)++;
#ifdef ALL_SURFACES_HAVE_FORCE
    s32 hasForce = TRUE;
#else
    s32 hasForce = surface_has_force(surfaceType);
#endif
    struct Object *object = rooms == NULL ? o : NULL;
    // The DDD warp moves after loading and needs its destination room.
    RoomData room = object && object->behavior == segmented_to_virtual(bhvDddWarp) ? 5 : 0;
    flags |= surface_query_flags(surfaceType);
    if (SURFACE_IS_NEW_WATER(surfaceType) && !(flags & SURFACE_FLAG_DYNAMIC)) {
        gStaticSurfaceIndex.hasWater = TRUE;
    }
    aggressf((batch->count + count) * sizeof(struct Surface) <= batch->capacity, "Collision surfaces exceed pool");
    for (s32 i = 0; i < count; i++) {
        struct Surface *surface = read_surface_data(batch, vertexData, *data);
        if (rooms && *rooms) room = *(*rooms)++;
        if (surface != NULL) {
            surface->room = room;
            surface->type = surfaceType;
            surface->flags = object || room ? flags & ~SURFACE_FLAG_OCCLUDER : flags;
            surface->object = object;
            surface->force = hasForce ? (*data)[3] : 0;
        }
        *data += 3 + hasForce;
    }
}

/**
 * Read the data for vertices for reference by triangles.
 */
static TerrainData *read_vertex_data(TerrainData **data) {
    s32 numVertices = *(*data)++;

    TerrainData *vertexData = *data;
    *data += 3 * numVertices;

    return vertexData;
}

/**
 * Loads in special environmental regions, such as water, poison gas, and JRB fog.
 */
static void load_environmental_regions(TerrainData **data) {
    gEnvironmentRegions = (struct EnvironmentRegions *) *data;
    s32 count = gEnvironmentRegions->count;
    aggressf((u32) count <= ARRAY_COUNT(gEnvironmentLevels), "Too many environmental regions");
    for (s32 i = 0; i < count; i++) {
        gEnvironmentLevels[i] = gEnvironmentRegions->boxes[i].height;
    }
    *data = (TerrainData *) (gEnvironmentRegions->boxes + count);
}

/**
 * Allocate the dynamic surface pool for object collision.
 */
void alloc_surface_pools(void) {
    sDynamicSurfacePool = main_pool_alloc(DYNAMIC_SURFACE_POOL_SIZE, MEMORY_POOL_LEFT);

    gCCMEnteredSlide = FALSE;
    reset_red_coins_collected();
}

#ifdef NO_SEGMENTED_MEMORY
/**
 * Get the size of the terrain data, to get the correct size when copying later.
 */
u32 get_area_terrain_size(TerrainData *data) {
    TerrainData *startPos = data;
    s32 end = FALSE;
    TerrainData terrainLoadType;
    s32 numVertices;
    s32 numRegions;
    s32 numSurfaces;
#ifndef ALL_SURFACES_HAVE_FORCE
    TerrainData hasForce;
#endif

    while (!end) {
        terrainLoadType = *data++;

        switch (terrainLoadType) {
            case TERRAIN_LOAD_VERTICES:
                numVertices = *data++;
                data += 3 * numVertices;
                break;

            case TERRAIN_LOAD_ENVIRONMENT:
                numRegions = *data++;
                data = (TerrainData *) ((struct EnvironmentRegion *) data + numRegions);
                break;

            case TERRAIN_LOAD_CONTINUE:
                continue;

            case TERRAIN_LOAD_END:
                end = TRUE;
                break;

            default:
                numSurfaces = *data++;
#ifdef ALL_SURFACES_HAVE_FORCE
                data += 4 * numSurfaces;
#else
                hasForce = surface_has_force(terrainLoadType);
                data += (3 + hasForce) * numSurfaces;
#endif
                break;
        }
    }

    return data - startPos;
}
#endif


/**
 * Load terrain surfaces and environmental regions (water, gas, JRB fog).
 */
void load_area_terrain(TerrainData *data, RoomData *surfaceRooms) {
    PUPPYPRINT_GET_SNAPSHOT();
    s32 terrainLoadType;
    TerrainData *vertexData = NULL;
    gEnvironmentRegions = NULL;
    gStaticSurfaceIndex = (struct SurfaceIndex){ 0 };
    gDynamicSurfaceIndex = (struct SurfaceIndex){ 0 };
    sDynamicCaches = NULL;
    sNextDynamicCache = &sDynamicCaches;
    if (data == NULL) return;

    struct SurfaceBatch batch = start_static_batch();

    // A while loop iterating through each section of the level data. Sections of data
    // are prefixed by a terrain "type." This type is reused for surfaces as the surface
    // type.
    while (TRUE) {
        terrainLoadType = *data++;

        if (TERRAIN_LOAD_IS_SURFACE_TYPE_LOW(terrainLoadType) || TERRAIN_LOAD_IS_SURFACE_TYPE_HIGH(terrainLoadType)) {
            load_surfaces(&batch, &data, vertexData, terrainLoadType, &surfaceRooms, 0);
        } else if (terrainLoadType == TERRAIN_LOAD_VERTICES) {
            vertexData = read_vertex_data(&data);
        } else if (terrainLoadType == TERRAIN_LOAD_ENVIRONMENT) {
            load_environmental_regions(&data);
        } else if (terrainLoadType == TERRAIN_LOAD_END) {
            break;
        }
    }
    finish_static_batch(&gStaticSurfaceIndex, &batch);

    profiler_collision_update(first);
}

void clear_dynamic_surfaces(void) {
    PUPPYPRINT_GET_SNAPSHOT();
    if (!(gTimeStopState & TIME_STOP_ACTIVE)) {
        clear_dynamic_surface_references();
        gDynamicSurfaceIndex = (struct SurfaceIndex){ 0 };
        sDynamicFrame++;
        sNextDynamicCache = &sDynamicCaches;
    }
    profiler_collision_update(first);
}

/**
 * Applies an object's transformation to the object's vertices.
 */
static void transform_object_vertices(TerrainData **data, TerrainData *vertexData, Mat4 transform) {
    s32 numVertices = *(*data)++;
    TerrainData *vertices = *data;

    // Go through all vertices, rotating and translating them to transform the object.
    Vec3f pos;
    while (numVertices--) {
        vec3s_to_vec3f(pos, vertices);
        vertices += 3;

        //! No bounds check on vertex data
        linear_mtxf_mul_vec3_and_translate(transform, vertexData, pos);

        vertexData += 3;
    }

    *data = vertices;
}

#ifdef AUTO_COLLISION_DISTANCE
static void get_optimal_coll_dist(struct Object *obj) {
    register f32 thisVertDist, maxDist = 0.0f;
    Vec3f v;
    TerrainData *collisionData = o->collisionData;
    obj->oFlags |= OBJ_FLAG_DONT_CALC_COLL_DIST;
    collisionData++;
    register u32 vertsLeft = *(collisionData)++;
    while (vertsLeft) {
        vec3_prod(v, collisionData, obj->header.gfx.scale);
        thisVertDist = vec3_sumsq(v);
        if (thisVertDist > maxDist) maxDist = thisVertDist;
        collisionData += 3;
        vertsLeft--;
    }
    obj->oCollisionDistance = (sqrtf(maxDist) + 100.0f);
}
#endif

static void load_object_tree(struct SurfaceBatch *batch, s32 flags, Mat4 transform) {
    TerrainData *data = o->collisionData + 1;
    transform_object_vertices(&data, sObjectScratch.vertices, transform);
    while (*data != TERRAIN_LOAD_CONTINUE) {
        s32 type = *data++;
        load_surfaces(batch, &data, sObjectScratch.vertices, type, NULL, flags);
    }
}

// Stationary objects can keep their transformed triangles for the lifetime of the area.
// The tree is linked into dynamic collision only on frames when the object is solid.
struct SurfaceTree *cache_object_collision_model(void) {
    Mat4 transform;
    struct SurfaceIndex cache = { 0 };
    struct SurfaceBatch batch = start_static_batch();
    batch.capacity = MIN(batch.capacity, (u32)DYNAMIC_SURFACE_POOL_SIZE);
    obj_build_transform(o, transform);
    load_object_tree(&batch, SURFACE_FLAG_DYNAMIC, transform);
    finish_static_batch(&cache, &batch);
    gStaticSurfaceIndex.bytes += cache.bytes;
    return cache.first;
}

static void load_dynamic_object_tree(void) {
    union CollisionPose pose;
    u32 poseSize;
    if (o->header.gfx.rotation || (o->header.gfx.transformFlags & (GRAPH_OBJ_PARENT | GRAPH_OBJ_GRAVITY_FRAME))) {
        obj_build_transform(o, pose.world);
        poseSize = sizeof(pose.world);
    } else {
        // An unparented Euler transform depends only on these three vectors.
        vec3_copy(pose.local.pos, &o->oPosVec);
        vec3_copy(pose.local.scale, o->header.gfx.scale);
        vec3_copy(pose.local.angles, &o->oFaceAngleVec);
        poseSize = sizeof(pose.local);
    }
    u32 offset = gDynamicSurfaceIndex.bytes;
    struct DynamicTreeCache *cache = *sNextDynamicCache;
    if (cache == NULL) {
        cache = main_pool_alloc(sizeof(*cache), MEMORY_POOL_LEFT);
        if (cache) {
            *sNextDynamicCache = cache;
            cache->next = NULL;
            cache->tree = NULL;
        }
    }
    if (cache) {
        sNextDynamicCache = &cache->next;
        if (cache->tree && cache->frame + 1 == sDynamicFrame && cache->offset == offset
            && cache->object == o && cache->behavior == o->behavior && cache->model == o->collisionData
            && cache->poseSize == poseSize && bcmp(&cache->pose, &pose, poseSize) == 0) {
            struct SurfaceTree *tree = cache->tree;
            link_surface_tree(&gDynamicSurfaceIndex, tree);
            gDynamicSurfaceIndex.bytes = (u8 *)(tree->nodes + tree->numNodes) - sDynamicSurfacePool;
            cache->frame = sDynamicFrame;
            return;
        }
        cache->object = o;
        cache->behavior = o->behavior;
        cache->model = o->collisionData;
        cache->offset = offset;
        cache->frame = sDynamicFrame;
        cache->poseSize = poseSize;
        bcopy(&pose, &cache->pose, poseSize);
    }

    struct SurfaceBatch batch = {
        (struct Surface *)(sDynamicSurfacePool + offset), 0, DYNAMIC_SURFACE_POOL_SIZE - offset
    };
    if (poseSize == sizeof(pose.local)) obj_build_transform(o, pose.world);
    load_object_tree(&batch, SURFACE_FLAG_DYNAMIC, pose.world);
    build_surface_tree(&gDynamicSurfaceIndex, &batch);
    if (cache) cache->tree = batch.count ? gDynamicSurfaceIndex.first : NULL;
}

static s32 update_object_collision_range(void) {
    Vec3f dist;
    vec3_diff(dist, &o->oPosVec, &gMarioObject->oPosVec);
    f32 sqrLateralDist = sqr(dist[0]) + sqr(dist[2]);

    f32 verticalMarioDiff = gMarioObject->oPosY - o->oPosY;

#ifdef AUTO_COLLISION_DISTANCE
    if (!(o->oFlags & OBJ_FLAG_DONT_CALC_COLL_DIST)) {
        get_optimal_coll_dist(o);
    }
#endif

    // If the object collision is supposed to be loaded more than the
    // drawing distance, extend the drawing range.
    if (o->oCollisionDistance > o->oDrawingDistance) {
        o->oDrawingDistance = o->oCollisionDistance;
    }
    
    s32 inColRadius = (
           (sqrLateralDist < sqr(o->oCollisionDistance))
        && (verticalMarioDiff > 0 || verticalMarioDiff > -o->oCollisionDistance)
        && (verticalMarioDiff < 0 || verticalMarioDiff < o->oCollisionDistance + 2000.f)
    );

    f32 marioDist = o->oDistanceToMario;

    // On an object's first frame, the distance is set to 19000.0f.
    // If the distance hasn't been updated, update it now.
    if (marioDist == 19000.0f) {
        marioDist = dist_between_objects(o, gMarioObject);
    }

    COND_BIT((marioDist < o->oDrawingDistance), o->header.gfx.node.flags, GRAPH_RENDER_ACTIVE);
    return inColRadius && !(gTimeStopState & TIME_STOP_ACTIVE) && !(o->activeFlags & ACTIVE_FLAG_IN_DIFFERENT_ROOM);
}

void load_object_collision_model(void) {
    PUPPYPRINT_GET_SNAPSHOT();
    if (update_object_collision_range()) {
        load_dynamic_object_tree();
        o->collisionFrame = gGlobalTimer;
    }
    profiler_collision_update(first);
}

void load_cached_object_collision_model(struct SurfaceTree *tree) {
    if (!tree) {
        load_object_collision_model();
        return;
    }
    PUPPYPRINT_GET_SNAPSHOT();
    if (update_object_collision_range() && o->collisionFrame != gGlobalTimer) {
        link_surface_tree(&gDynamicSurfaceIndex, tree);
        o->collisionFrame = gGlobalTimer;
    }
    profiler_collision_update(first);
}

/**
 * Transform an object's vertices and add them to the static surface pool.
 */
void load_object_static_model(void) {
    PUPPYPRINT_GET_SNAPSHOT();
    Mat4 transform;
    struct SurfaceBatch batch = start_static_batch();
    obj_build_transform(o, transform);
    load_object_tree(&batch, 0, transform);
    finish_static_batch(&gStaticSurfaceIndex, &batch);
    profiler_collision_update(first);
}
