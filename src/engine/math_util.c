#include <ultra64.h>

#include "sm64.h"
#include "engine/graph_node.h"
#include "math_util.h"
#include "surface_collision.h"
#include "trig_tables.inc.c"
#include "game/puppyprint.h"
#include "game/rendering_graph_node.h"

#include "config.h"
#include "config/config_world.h"


Vec3f gVec3fX    = {  1.0f,  0.0f,  0.0f };
Vec3f gVec3fY    = {  0.0f,  1.0f,  0.0f };
Vec3f gVec3fZ    = {  0.0f,  0.0f,  1.0f };
Vec3f gVec3fNX   = { -1.0f,  0.0f,  0.0f };
Vec3f gVec3fNY   = {  0.0f, -1.0f,  0.0f };
Vec3f gVec3fNZ   = {  0.0f,  0.0f, -1.0f };
Vec3f gVec3fZero = {  0.0f,  0.0f,  0.0f };
Vec3f gVec3fOne  = {  1.0f,  1.0f,  1.0f };
Vec3s gVec3sZero = {     0,     0,     0 };
Vec3i gVec3iZero = {     0,     0,     0 };
Vec3s gVec3sOne  = {     1,     1,     1 };
const Quat gQuatIdentity = { 0, 0, 0, 1 };

static u16 gRandomSeed16;

// Generate a pseudorandom integer from 0 to 65535 from the random seed, and update the seed.
u16 random_u16(void) {
    if (gRandomSeed16 == 22026) {
        gRandomSeed16 = 0;
    }

    u16 temp1 = (((gRandomSeed16 & 0x00FF) << 8) ^ gRandomSeed16);

    gRandomSeed16 = ((temp1 & 0x00FF) << 8) + ((temp1 & 0xFF00) >> 8);

    temp1 = (((temp1 & 0x00FF) << 1) ^ gRandomSeed16);
    u16 temp2 = ((temp1 >> 1) ^ 0xFF80);

    if ((temp1 & 0x1) == 0) {
        if (temp2 == 43605) {
            gRandomSeed16 = 0;
        } else {
            gRandomSeed16 = (temp2 ^ 0x1FF4);
        }
    } else {
        gRandomSeed16 = (temp2 ^ 0x8180);
    }

    return gRandomSeed16;
}

// Generate a pseudorandom float in the range [0, 1).
f32 random_float(void) {
    return ((f32) random_u16() / (f32) 0x10000);
}

// Return either -1 or 1 with a 50:50 chance.
s32 random_sign(void) {
    return ((random_u16() >= 0x7FFF) ? 1 : -1);
}

// Get the maximum and minimum of three numbers at the same time.
#define min_max_3_func(a, b, c, min, max) { \
    if (b < a) {                            \
        *max = a;                           \
        *min = b;                           \
    } else {                                \
        *min = a;                           \
        *max = b;                           \
    }                                       \
    if (c < *min) *min = c;                 \
    if (c > *max) *max = c;                 \
}

void min_max_3f(f32 a, f32 b, f32 c, f32 *min, f32 *max) { min_max_3_func(a, b, c, min, max); }
void min_max_3i(s32 a, s32 b, s32 c, s32 *min, s32 *max) { min_max_3_func(a, b, c, min, max); }
void min_max_3s(s16 a, s16 b, s16 c, s16 *min, s16 *max) { min_max_3_func(a, b, c, min, max); }

/// Struct the same data size as a Mat4
struct CopyMat4 {
    f32 a[0x10];
};

/// Copy matrix 'src' to 'dest' by casting to a struct CopyMat4 pointer.
void mtxf_copy(Mat4 dest, Mat4 src) {
    *((struct CopyMat4 *) dest) = *((struct CopyMat4 *) src);
}

/// Set mtx to the identity matrix.

void mtxf_identity(Mat4 mtx) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    s32 i;
    f32 *dest;
    for (dest = ((f32 *) mtx + 1), i = 0; i < 14; dest++, i++) {
        *dest = 0;
    }
    for (dest = (f32 *) mtx, i = 0; i < 4; dest += 5, i++) {
        *((u32 *) dest) = FLOAT_ONE;
    }
}

/// Set dest to a translation matrix of vector b.
void mtxf_translate(Mat4 dest, Vec3f b) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    s32 i;
    f32 *pen;
    for (pen = ((f32 *) dest + 1), i = 0; i < 12; pen++, i++) {
        *pen = 0;
    }
    for (pen = (f32 *) dest, i = 0; i < 4; pen += 5, i++) {
        *((u32 *) pen) = FLOAT_ONE;
    }
    vec3f_copy(&dest[3][0], &b[0]);
}

// a * b applies b first. All rotations use the same axes as the object matrices.
void quat_mul(Quat *dest, const Quat *a, const Quat *b) {
    *dest = (Quat) {
        a->w * b->x + a->x * b->w + a->y * b->z - a->z * b->y,
        a->w * b->y - a->x * b->z + a->y * b->w + a->z * b->x,
        a->w * b->z + a->x * b->y - a->y * b->x + a->z * b->w,
        a->w * b->w - a->x * b->x - a->y * b->y - a->z * b->z,
    };
}

void quat_normalize(Quat *q) {
    f32 inv = 1.0f / sqrtf(sqr(q->x) + sqr(q->y) + sqr(q->z) + sqr(q->w));
    q->x *= inv;
    q->y *= inv;
    q->z *= inv;
    q->w *= inv;
}

// q and -q describe the same rotation. Stay on the nearer hemisphere.
void quat_nlerp(Quat *dest, const Quat *a, const Quat *b, f32 t) {
    f32 dot = a->x * b->x + a->y * b->y + a->z * b->z + a->w * b->w;
    f32 v = dot < 0.f ? -t : t;
    f32 u = 1.f - t;
    *dest = (Quat){ u * a->x + v * b->x, u * a->y + v * b->y,
                    u * a->z + v * b->z, u * a->w + v * b->w };
    quat_normalize(dest);
}

void quat_from_zxy(Quat *dest, const Vec3s angle) {
    if (angle[0] == 0 && angle[2] == 0) {
        quat_from_yaw(dest, angle[1]);
        return;
    }
    f32 sx = sins(angle[0] >> 1), cx = coss(angle[0] >> 1);
    f32 sy = sins(angle[1] >> 1), cy = coss(angle[1] >> 1);
    f32 sz = sins(angle[2] >> 1), cz = coss(angle[2] >> 1);
    f32 x = sx * cz, y = sx * sz, z = cx * sz, w = cx * cz;
    *dest = (Quat) { cy * x + sy * z, sy * w - cy * y, cy * z - sy * x, cy * w + sy * y };
}

// Shortest rotation between unit directions. A half turn needs a perpendicular axis.
void quat_from_to(Quat *dest, const Vec3f from, const Vec3f to, const Vec3f halfTurnAxis) {
    Vec3f axis;
    vec3_cross(axis, from, to);
    f32 dot = vec3_dot(from, to);
    if (dot >= 0.0f) {
        f32 w = sqrtf(0.5f * (1.0f + dot));
        vec3_scale(axis, 0.5f / w);
        *dest = (Quat) { axis[0], axis[1], axis[2], w };
    } else {
        f32 length = vec3_mag(axis);
        if (length < NEAR_ZERO) {
            *dest = (Quat) { halfTurnAxis[0], halfTurnAxis[1], halfTurnAxis[2], 0 };
        } else {
            f32 sinHalf = sqrtf(0.5f * (1.0f - dot));
            vec3_scale(axis, sinHalf / length);
            *dest = (Quat) { axis[0], axis[1], axis[2], length / (2.0f * sinHalf) };
        }
    }
}

void quat_rotate_vec3f(Vec3f dest, const Quat *q, const Vec3f v) {
    Vec3f axis = { q->x, q->y, q->z }, t, cross;
    vec3_cross(t, axis, v);
    vec3_scale(t, 2.0f);
    vec3_cross(cross, axis, t);
    dest[0] = v[0] + q->w * t[0] + cross[0];
    dest[1] = v[1] + q->w * t[1] + cross[1];
    dest[2] = v[2] + q->w * t[2] + cross[2];
}

// Project the desired heading onto the tangent plane of a unit normal.
void quat_from_up_forward(Quat *dest, const Vec3f up, const Vec3f forward) {
    Vec3f right, front;
    vec3_cross(right, up, forward);
    if (vec3_sumsq(right) < 0.000001f) {
        vec3_cross(right, up, (absf(up[0]) < 0.9f ? gVec3fX : gVec3fZ));
    }
    vec3_normalize(right);
    vec3_cross(front, right, up);

    // Choose a large component before taking the square root, including at 180 degrees.
    f32 trace = right[0] + up[1] + front[2];
    if (trace > 0.0f) {
        *dest = (Quat) { up[2] - front[1], front[0] - right[2], right[1] - up[0], 1.0f + trace };
    } else if (right[0] > up[1] && right[0] > front[2]) {
        *dest = (Quat) { 1.0f + 2.0f * right[0] - trace, right[1] + up[0], right[2] + front[0], up[2] - front[1] };
    } else if (up[1] > front[2]) {
        *dest = (Quat) { right[1] + up[0], 1.0f + 2.0f * up[1] - trace, up[2] + front[1], front[0] - right[2] };
    } else {
        *dest = (Quat) { right[2] + front[0], up[2] + front[1], 1.0f + 2.0f * front[2] - trace, right[1] - up[0] };
    }
    quat_normalize(dest);
}

void mtxf_from_quat(Mat4 dest, const Quat *q, const Vec3f pos) {
    f32 x = q->x * 2.0f, y = q->y * 2.0f, z = q->z * 2.0f;
    f32 xx = q->x * x, xy = q->x * y, xz = q->x * z;
    f32 yy = q->y * y, yz = q->y * z, zz = q->z * z;
    f32 wx = q->w * x, wy = q->w * y, wz = q->w * z;
    vec3_set(dest[0], 1.0f - yy - zz, xy + wz, xz - wy);
    vec3_set(dest[1], xy - wz, 1.0f - xx - zz, yz + wx);
    vec3_set(dest[2], xz + wy, yz - wx, 1.0f - xx - yy);
    vec3_copy(dest[3], pos);
    MTXF_END(dest);
}

/// Build a matrix that rotates around the z axis, then the x axis, then the y axis, and then translates.
void mtxf_rotate_zxy_and_translate(Mat4 dest, Vec3f trans, Vec3s rot) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    f32 sx   = sins(rot[0]);
    f32 cx   = coss(rot[0]);
    f32 sy   = sins(rot[1]);
    f32 cy   = coss(rot[1]);
    f32 sz   = sins(rot[2]);
    f32 cz   = coss(rot[2]);
    f32 sysz = (sy * sz);
    f32 cycz = (cy * cz);
    dest[0][0] = ((sysz * sx) + cycz);
    f32 cysz = (cy * sz);
    f32 sycz = (sy * cz);
    dest[1][0] = ((sycz * sx) - cysz);
    dest[2][0] = (cx * sy);
    dest[0][1] = (cx * sz);
    dest[1][1] = (cx * cz);
    dest[2][1] = -sx;
    dest[0][2] = ((cysz * sx) - sycz);
    dest[1][2] = ((cycz * sx) + sysz);
    dest[2][2] = (cx * cy);
    vec3f_copy(dest[3], trans);
    MTXF_END(dest);
}

/// Build a matrix that rotates around the x axis, then the y axis, then the z axis, and then translates.
UNUSED void mtxf_rotate_xyz_and_translate(Mat4 dest, Vec3f trans, Vec3s rot) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    f32 sx   = sins(rot[0]);
    f32 cx   = coss(rot[0]);
    f32 sy   = sins(rot[1]);
    f32 cy   = coss(rot[1]);
    f32 sz   = sins(rot[2]);
    f32 cz   = coss(rot[2]);
    dest[0][0] = (cy * cz);
    dest[0][1] = (cy * sz);
    dest[0][2] = -sy;
    f32 sxcz = (sx * cz);
    f32 cxsz = (cx * sz);
    dest[1][0] = ((sxcz * sy) - cxsz);
    f32 sxsz = (sx * sz);
    f32 cxcz = (cx * cz);
    dest[1][1] = ((sxsz * sy) + cxcz);
    dest[1][2] = (sx * cy);
    dest[2][0] = ((cxcz * sy) + sxsz);
    dest[2][1] = ((cxsz * sy) - sxcz);
    dest[2][2] = (cx * cy);
    vec3f_copy(dest[3], trans);
    MTXF_END(dest);
}

/// Build a matrix that rotates around the z axis, then the x axis, then the y axis, and then translates and multiplies.
void mtxf_rotate_zxy_and_translate_and_mul(Vec3s rot, Vec3f trans, Mat4 dest, Mat4 src) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    f32 sx = sins(rot[0]);
    f32 cx = coss(rot[0]);
    f32 sy = sins(rot[1]);
    f32 cy = coss(rot[1]);
    f32 sz = sins(rot[2]);
    f32 cz = coss(rot[2]);
    Vec3f entry;
    f32 sysz = (sy * sz);
    f32 cycz = (cy * cz);
    entry[0] = ((sysz * sx) + cycz);
    entry[1] = (sz * cx);
    f32 cysz = (cy * sz);
    f32 sycz = (sy * cz);
    entry[2] = ((cysz * sx) - sycz);
    linear_mtxf_mul_vec3f(src, dest[0], entry);
    entry[0] = ((sycz * sx) - cysz);
    entry[1] = (cz * cx);
    entry[2] = ((cycz * sx) + sysz);
    linear_mtxf_mul_vec3f(src, dest[1], entry);
    entry[0] = (cx * sy);
    entry[1] = -sx;
    entry[2] = (cx * cy);
    linear_mtxf_mul_vec3f(src, dest[2], entry);
    linear_mtxf_mul_vec3f(src, dest[3], trans);
    vec3f_add(dest[3], src[3]);
    MTXF_END(dest);
}

/// Build a matrix that rotates around the x axis, then the y axis, then the z axis, and then translates and multiplies.
void mtxf_rotate_xyz_and_translate_and_mul(Vec3s rot, Vec3f trans, Mat4 dest, Mat4 src) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    f32 sx = sins(rot[0]);
    f32 cx = coss(rot[0]);
    f32 sy = sins(rot[1]);
    f32 cy = coss(rot[1]);
    f32 sz = sins(rot[2]);
    f32 cz = coss(rot[2]);
    Vec3f entry;
    entry[0] = (cy * cz);
    entry[1] = (cy * sz);
    entry[2] = -sy;
    linear_mtxf_mul_vec3f(src, dest[0], entry);
    f32 sxcz = (sx * cz);
    f32 cxsz = (cx * sz);
    entry[0] = ((sxcz * sy) - cxsz);
    f32 sxsz = (sx * sz);
    f32 cxcz = (cx * cz);
    entry[1] = ((sxsz * sy) + cxcz);
    entry[2] = (sx * cy);
    linear_mtxf_mul_vec3f(src, dest[1], entry);
    entry[0] = ((cxcz * sy) + sxsz);
    entry[1] = ((cxsz * sy) - sxcz);
    entry[2] = (cx * cy);
    linear_mtxf_mul_vec3f(src, dest[2], entry);
    linear_mtxf_mul_vec3f(src, dest[3], trans);
    vec3f_add(dest[3], src[3]);
    MTXF_END(dest);
}

/**
 * Set mtx to a look-at matrix for the camera. The resulting transformation
 * transforms the world as if there exists a camera at position 'from' pointed
 * at the position 'to', with the horizon defined by 'up'.
 */
void mtxf_lookat(Mat4 mtx, const Vec3f from, const Vec3f to, const Vec3f up) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    Vec3f colX, colY, colZ;
    vec3f_diff(colZ, from, to); // to & from are swapped
    vec3f_normalize(colZ);
    vec3f_cross(colX, up, colZ);
    if (vec3_sumsq(colX) < NEAR_ZERO) {
        vec3_cross(colX, (absf(colZ[2]) < 0.9f ? gVec3fZ : gVec3fX), colZ);
    }
    vec3f_normalize(colX);
    vec3f_cross(colY, colZ, colX);
    mtx[0][0] = colX[0];
    mtx[1][0] = colX[1];
    mtx[2][0] = colX[2];
    mtx[0][1] = colY[0];
    mtx[1][1] = colY[1];
    mtx[2][1] = colY[2];
    mtx[0][2] = colZ[0];
    mtx[1][2] = colZ[1];
    mtx[2][2] = colZ[2];
    mtx[3][0] = -vec3f_dot(from, colX);
    mtx[3][1] = -vec3f_dot(from, colY);
    mtx[3][2] = -vec3f_dot(from, colZ);
    MTXF_END(mtx);
}

/**
 * Set 'dest' to a transformation matrix that turns an object to face the camera using either spherical or cylindrical billboarding.
 * 'mtx' is the parent transform.
 * 'axis' is the world-space up axis, fixed for cylindrical billboards and projected for spherical ones.
 * A NULL axis keeps a spherical billboard aligned with the camera.
 * 'position' is the position of the object in the world.
 * 'scale' is the scale of the object.
 * 'isCylindrical' determines which type of billboarding to use.
 */
void mtxf_billboard_generic(Mat4 dest, Mat4 mtx, const Vec3f axis, Vec3f position, Vec3f scale, s32 isCylindrical) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    for (s32 i = 0; i < 3; i++) {
        for (s32 j = 0; j < 3; j++) {
            dest[i][j] = gCameraTransform[j][i];
        }
    }
    if (axis != NULL) {
        Vec3f right;
        vec3_cross(right, axis, dest[2]);
        f32 lengthSq = vec3_sumsq(right);
        if (lengthSq > NEAR_ZERO * vec3_sumsq(axis)) {
            f32 invLength = 1.0f / sqrtf(lengthSq);
            vec3_scale_dest(dest[0], right, invLength);
        }
        if (isCylindrical) {
            vec3_copy(dest[1], axis);
            vec3_normalize(dest[1]);
            vec3_cross(dest[2], dest[0], dest[1]);
        } else {
            vec3_cross(dest[1], dest[2], dest[0]);
        }
    }

    for (s32 i = 0; i < 3; i++) {
        vec3_scale(dest[i], scale[i]);
    }

    // Translation = input translation + position
    vec3f_copy(dest[3], position);
    vec3f_add(dest[3], mtx[3]);
    MTXF_END(dest);
}

void mtxf_shadow(Mat4 dest, const Vec3f normal, const Vec3f down, const Vec3f forward,
                 const Vec3f pos, const Vec3f scale) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    // Rotate the heading by the shortest rotation from the actor's up to the surface normal.
    vec3_copy(dest[2], forward);
    f32 tilt = vec3_dot(forward, normal);
    if (tilt != 0.0f) {
        tilt /= 1.0f - vec3_dot(down, normal);
        for (s32 i = 0; i < 3; i++) dest[2][i] -= tilt * (normal[i] - down[i]);
    }
    vec3_cross(dest[0], normal, dest[2]);
    vec3_scale(dest[0], scale[0]);
    vec3_scale_dest(dest[1], normal, scale[1]);
    vec3_scale(dest[2], scale[2]);
    vec3_copy(dest[3], pos);
    MTXF_END(dest);
}

/**
 * Set 'mtx' to a transformation matrix that aligns an object with the terrain
 * based on 3 height samples in an equilateral triangle around the object.
 * Used for Mario when crawling or sliding.
 * 'yaw' is the angle which it should face
 * 'pos' is the object's position in the world
 * 'radius' is the distance from each triangle vertex to the center
 */
void mtxf_align_terrain_triangle(Mat4 mtx, Vec3f pos, s16 yaw, f32 radius) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    Vec3f point0, point1, point2;
    Vec3f forward;
    Vec3f xColumn, yColumn, zColumn;
    f32 minY   = (-radius * 3);
    f32 height = (pos[1] + 150);

    point0[0] = (pos[0] + (radius * sins(yaw + DEGREES( 60))));
    point0[2] = (pos[2] + (radius * coss(yaw + DEGREES( 60))));
    point0[1] = find_floor_height(point0[0], height, point0[2]);
    point1[0] = (pos[0] + (radius * sins(yaw + DEGREES(180))));
    point1[2] = (pos[2] + (radius * coss(yaw + DEGREES(180))));
    point1[1] = find_floor_height(point1[0], height, point1[2]);
    point2[0] = (pos[0] + (radius * sins(yaw + DEGREES(-60))));
    point2[2] = (pos[2] + (radius * coss(yaw + DEGREES(-60))));
    point2[1] = find_floor_height(point2[0], height, point2[2]);

    if ((point0[1] - pos[1]) < minY) point0[1] = pos[1];
    if ((point1[1] - pos[1]) < minY) point1[1] = pos[1];
    if ((point2[1] - pos[1]) < minY) point2[1] = pos[1];

    f32 avgY = (point0[1] + point1[1] + point2[1]) / 3.f;

    vec3f_set(forward, sins(yaw), 0.0f, coss(yaw));
    find_vector_perpendicular_to_plane(yColumn, point0, point1, point2);
    vec3f_normalize(yColumn);
    vec3f_cross(xColumn, yColumn, forward);
    vec3f_normalize(xColumn);
    vec3f_cross(zColumn, xColumn, yColumn);
    vec3f_normalize(zColumn);
    vec3f_copy(mtx[0], xColumn);
    vec3f_copy(mtx[1], yColumn);
    vec3f_copy(mtx[2], zColumn);

    mtx[3][0] = pos[0];
    mtx[3][1] = MAX(pos[1], avgY);
    mtx[3][2] = pos[2];

    MTXF_END(mtx);
}

/**
 * Sets matrix 'dest' to the matrix product b * a assuming they are both
 * transformation matrices with a w-component of 1. Since the bottom row
 * is assumed to equal [0, 0, 0, 1], it saves some multiplications and
 * addition.
 * The resulting matrix represents first applying transformation b and
 * then a.
 */
void mtxf_mul(Mat4 dest, Mat4 a, Mat4 b) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    Vec3f entry;
    f32 *temp  = (f32 *)a;
    f32 *temp2 = (f32 *)dest;
    f32 *temp3;
    s32 i;
    for (i = 0; i < 16; i++) {
        vec3_copy(entry, temp);
        for (temp3 = (f32 *)b; (i & 3) != 3; i++) {
            *temp2 = ((entry[0] * temp3[0])
                    + (entry[1] * temp3[4])
                    + (entry[2] * temp3[8]));
            temp2++;
            temp3++;
        }
        *temp2 = 0;
        temp += 4;
        temp2++;
    }
    vec3f_add(&dest[3][0], &b[3][0]);
    ((u32 *) dest)[15] = FLOAT_ONE;
}

/**
 * Set matrix 'dest' to 'mtx' scaled by vector s
 */
void mtxf_scale_vec3f(Mat4 dest, Mat4 mtx, Vec3f s) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    f32 *temp  = (f32 *)dest;
    f32 *temp2 = (f32 *)mtx;
    s32 i;

    for (i = 0; i < 4; i++) {
        temp[ 0] = temp2[ 0] * s[0];
        temp[ 4] = temp2[ 4] * s[1];
        temp[ 8] = temp2[ 8] * s[2];
        temp[12] =  temp2[12];
        temp++;
        temp2++;
    }
}

/**
 * Set 'mtx' to a transformation matrix that rotates around the z axis.
 */
#define MATENTRY(a, b)                          \
    ((s16 *) mtx)[a     ] = (((s32) b) >> 16);  \
    ((s16 *) mtx)[a + 16] = (((s32) b) & 0xFFFF);
void mtxf_rotate_xy(Mtx *mtx, s16 angle) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    s32 i = (coss(angle) * 0x10000);
    s32 j = (sins(angle) * 0x10000);
    f32 *temp = (f32 *)mtx;
    s32 k;
    for (k = 0; k < 16; k++) {
        *temp = 0;
        temp++;
    }
    MATENTRY(0,  i)
    MATENTRY(1,  j)
    MATENTRY(4, -j)
    MATENTRY(5,  i)
    ((s16 *) mtx)[10] = 1;
    ((s16 *) mtx)[15] = 1;
}

/**
 * Similar to approach_s32, but converts to s16 and allows for overflow between 32767 and -32768
 */
Bool32 approach_s16_bool(s16 *current, s16 target, s16 inc, s16 dec) {
    *current = approach_s16(*current, target, inc, dec);
    return (*current != target);
}
s16 approach_s16(s16 current, s16 target, s16 inc, s16 dec) {
    s16 dist = (target - current);
    if (dist >= 0) { // target >= current
        current = ((dist >  inc) ? (current + inc) : target);
    } else { // target < current
        current = ((dist < -dec) ? (current - dec) : target);
    }
    return current;
}

/**
 * Return the value 'current' after it tries to approach target, going up at
 * most 'inc' and going down at most 'dec'.
 */
Bool32 approach_s32_bool(s32 *current, s32 target, s32 inc, s32 dec) {
    *current = approach_s32(*current, target, inc, dec);
    return (*current != target);
}
s32 approach_s32(s32 current, s32 target, s32 inc, s32 dec) {
    s32 dist = (target - current);
    if (dist > 0) { // current < target
        current = ((dist >  inc) ? (current + inc) : target);
    } else if (dist < 0) { // current > target
        current = ((dist < -dec) ? (current - dec) : target);
    }
    return current;
}

/**
 * Return the value 'current' after it tries to approach target, going up at
 * most 'inc' and going down at most 'dec'.
 */
Bool32 approach_f32_bool(f32 *current, f32 target, f32 inc, f32 dec) {
    *current = approach_f32(*current, target, inc, dec);
    return !(*current == target);
}
f32 approach_f32(f32 current, f32 target, f32 inc, f32 dec) {
    f32 dist = (target - current);
    if (dist >= 0.0f) { // target >= current
        current = ((dist >  inc) ? (current + inc) : target);
    } else { // target < current
        current = ((dist < -dec) ? (current - dec) : target);
    }
    return current;
}

s32 approach_f32_signed(f32 *current, f32 target, f32 inc) {
    *current += inc;
    if (inc >= 0.0f) {
        if (*current > target) {
            *current = target;
            return TRUE;
        }
    } else {
        if (*current < target) {
            *current = target;
            return TRUE;
        }
    }
    return FALSE;
}

/**
 * Approaches an f32 value by taking the difference between the target and current value
 * and adding a fraction of that to the current value.
 * Edits the current value directly, returns TRUE if the target has been reached, FALSE otherwise.
 */
s32 approach_f32_asymptotic_bool(f32 *current, f32 target, f32 multiplier) {
    if (multiplier > 1.0f) multiplier = 1.0f;

    *current = (*current + ((target - *current) * multiplier));
    return (*current != target);
}

/**
 * Nearly the same as the above function, returns new value instead.
 */
f32 approach_f32_asymptotic(f32 current, f32 target, f32 multiplier) {
    return (current + ((target - current) * multiplier));
}

/**
 * Approaches an s16 value in the same fashion as approach_f32_asymptotic_bool, returns TRUE if target
 * is reached. Note: Since this function takes integers as parameters, the last argument is the
 * reciprocal of what it would be in the previous two functions.
 */
s16 approach_s16_asymptotic_bool(s16 *current, s16 target, s16 divisor) {
    s16 temp = *current;
    if (divisor == 0) {
        *current = target;
    } else {
        temp -= target;
        temp -= (temp / divisor);
        temp += target;
        *current = temp;
    }
    return (*current != target);
}

/**
 * Approaches an s16 value in the same fashion as approach_f32_asymptotic, returns the new value.
 * Note: last parameter is the reciprocal of what it would be in the f32 functions
 */
s16 approach_s16_asymptotic(s16 current, s16 target, s16 divisor) {
    s16 temp = current;
    if (divisor == 0) {
        current = target;
    } else {
        temp -= target;
        temp -= (temp / divisor);
        temp += target;
        current = temp;
    }
    return current;
}

s16 abs_angle_diff(s16 a0, s16 a1) {
    s16 diff = (a1 - a0);
    if (diff == -0x8000) return 0x7FFF;
    return abss(diff);
}

/**
 * Helper function for atan2s. Does a look up of the arctangent of y/x assuming
 * the resulting angle is in range [0, 0x2000] (1/8 of a circle).
 */
static u16 atan2_lookup(f32 y, f32 x) {
    return x == 0
        ? 0x0
        : atans(y / x);
}

/**
 * Compute the angle from (0, 0) to (x, y) as a s16. Given that terrain is in
 * the xz-plane, this is commonly called with (z, x) to get a yaw angle.
 */
s16 atan2s(f32 y, f32 x) {
    u16 ret;
    if (x >= 0) {
        if (y >= 0) {
            if (y >= x) {
                ret = atan2_lookup(x, y);
            } else {
                ret = 0x4000 - atan2_lookup(y, x);
            }
        } else {
            y = -y;
            if (y < x) {
                ret = 0x4000 + atan2_lookup(y, x);
            } else {
                ret = 0x8000 - atan2_lookup(x, y);
            }
        }
    } else {
        x = -x;
        if (y < 0) {
            y = -y;
            if (y >= x) {
                ret = 0x8000 + atan2_lookup(x, y);
            } else {
                ret = 0xC000 - atan2_lookup(y, x);
            }
        } else {
            if (y < x) {
                ret = 0xC000 + atan2_lookup(y, x);
            } else {
                ret = -atan2_lookup(x, y);
            }
        }
    }
    return ret;
}

/**
 * Compute the atan2 in radians by calling atan2s and converting the result.
 */
f32 atan2f(f32 y, f32 x) {
    return angle_to_radians(atan2s(y, x));
}

// Uniform Catmull-Rom through the waypoints. One-sided endpoint tangents keep launch
// and release at full speed, including on a straight two-point rail.
void rail_sample(const Vec3s *points, s32 count, f32 progress, Vec3f pos, Vec3f direction) {
    f32 step = CLAMP(progress, 0.f, 1.f) * (count - 1);
    s32 i = MIN((s32)step, count - 2);
    f32 t = step - i;
    for (s32 axis = 0; axis < 3; axis++) {
        f32 start = points[i][axis], end = points[i + 1][axis];
        f32 delta = end - start;
        f32 m0 = i > 0 ? .5f * (end - points[i - 1][axis]) : delta;
        f32 m1 = i + 2 < count ? .5f * (points[i + 2][axis] - start) : delta;
        f32 b = 3.f * delta - 2.f * m0 - m1;
        f32 a = m0 + m1 - 2.f * delta;
        pos[axis] = start + t * (m0 + t * (b + t * a));
        direction[axis] = m0 + t * (2.f * b + 3.f * t * a);
    }
    // At a turnaround the tangent vanishes. Face into the outgoing span.
    if (vec3_sumsq(direction) < NEAR_ZERO) vec3_diff(direction, points[i + 1], points[i]);
    vec3_normalize(direction);
}

// Variables for a spline curve animation (used for the flight path in the grand star cutscene)
Vec4s *gSplineKeyframe;
float gSplineKeyframeFraction;
int gSplineState;

enum gSplineStates {
    CURVE_NONE,
    CURVE_BEGIN_1,
    CURVE_BEGIN_2,
    CURVE_MIDDLE,
    CURVE_END_1,
    CURVE_END_2
};

/**
 * Set 'result' to a 4-vector with weights corresponding to interpolation
 * value t in [0, 1] and gSplineState. Given the current control point P, these
 * weights are for P[0], P[1], P[2] and P[3] to obtain an interpolated point.
 * The weights naturally sum to 1, and they are also always in range [0, 1] so
 * the interpolated point will never overshoot. The curve is guaranteed to go
 * through the first and last point, but not through intermediate points.
 *
 * gSplineState ensures that the curve is clamped: the first two points
 * and last two points have different weight formulas. These are the weights
 * just before gSplineState transitions:
 * 1:    [1,      0,      0,      0]
 * 1->2: [0, (3/12), (7/12), (2/12)]
 * 2->3: [0, (1/ 6), (4/ 6), (1/ 6)]
 * 3->3: [0, (1/ 6), (4/ 6), (1/ 6)] (repeats)
 * 3->4: [0, (1/ 6), (4/ 6), (1/ 6)]
 * 4->5: [0, (2/12), (7/12), (3/12)]
 * 5:    [0,      0,      0,      1]
 *
 * I suspect that the weight formulas will give a 3rd degree B-spline with the
 * common uniform clamped knot vector, e.g. for n points:
 * [0, 0, 0, 0, 1, 2, ... n-1, n, n, n, n]
 * HACKERSM64_DO: verify the classification of the spline / figure out how polynomials were computed
 */
void spline_get_weights(Vec4f result, f32 t, UNUSED s32 c) {
    f32 tinv  = 1 - t;
    f32 tinv2 = tinv  * tinv;
    f32 tinv3 = tinv2 * tinv;
    f32 t2    = t     * t   ;
    f32 t3    = t2    * t   ;

    switch (gSplineState) {
        case CURVE_BEGIN_1:
            result[0] = tinv3;
            result[1] = ( t3 *        1.75f) - (t2 * 4.5f) + (t * 3.0f);
            result[2] = (-t3 * (11 / 12.0f)) + (t2 * 1.5f);
            result[3] = t3 * (1 / 6.0f);
            break;
        case CURVE_BEGIN_2:
            result[0] = tinv3 * 0.25f;
            result[1] = (t3 * (7 / 12.0f)) - (t2 * 1.25f) + (t * 0.25f) + (7 / 12.0f);
            result[2] = (-t3 * 0.5f) + (t2 * 0.5f) + (t * 0.5f) + (1 / 6.0f);
            result[3] = t3 * (1 / 6.0f);
            break;
        case CURVE_MIDDLE:
            result[0] = tinv3 * (1.0f / 6.0f);
            result[1] = (t3 * 0.5f) - t2 + (4.0f / 6.0f);
            result[2] = (-t3 * 0.5f) + (t2 * 0.5f) + (t * 0.5f) + (1.0f / 6.0f);
            result[3] = t3 * (1.0f / 6.0f);
            break;
        case CURVE_END_1:
            result[0] = tinv3 * (1.0f /  6.0f);
            result[1] = (-tinv3 * 0.5f) + (tinv2 * 0.5f) + (tinv * 0.5f) + (1.0f / 6.0f);
            result[2] = (tinv3 * (7.0f / 12.0f)) - (tinv2 * 1.25f) + (tinv * 0.25f) + (7.0f / 12.0f);
            result[3] = t3 * 0.25f;
            break;
        case CURVE_END_2:
            result[0] = tinv3 * (1.0f / 6.0f);
            result[1] = (-tinv3 * (11.0f / 12.0f)) + (tinv2 * 1.5f);
            result[2] = (tinv3 * 1.75f) - (tinv2 * 4.5f) + (tinv * 3.0f);
            result[3] = t3;
            break;
    }
}

/**
 * Initialize a spline animation.
 * 'keyFrames' should be an array of (s, x, y, z) vectors
 *  s: the speed of the keyframe in 1000/frames, e.g. s=100 means the keyframe lasts 10 frames
 *  (x, y, z): point in 3D space on the curve
 * The array should end with three entries with s=0 (infinite keyframe duration).
 * That's because the spline has a 3rd degree polynomial, so it looks 3 points ahead.
 */
void anim_spline_init(Vec4s *keyFrames) {
    gSplineKeyframe = keyFrames;
    gSplineKeyframeFraction = 0;
    gSplineState = 1;
}

/**
 * Poll the next point from a spline animation.
 * anim_spline_init should be called before polling for vectors.
 * Returns TRUE when the last point is reached, FALSE otherwise.
 */
s32 anim_spline_poll(Vec3f result) {
    Vec4f weights;
    s32 i;
    s32 hasEnded = FALSE;

    vec3_zero(result);
    spline_get_weights(weights, gSplineKeyframeFraction, gSplineState);
    for (i = 0; i < 4; i++) {
        result[0] += weights[i] * gSplineKeyframe[i][1];
        result[1] += weights[i] * gSplineKeyframe[i][2];
        result[2] += weights[i] * gSplineKeyframe[i][3];
    }

    gSplineKeyframeFraction += (gSplineKeyframe[0][0] / 1000.0f);
    if (gSplineKeyframeFraction >= 1) {
        gSplineKeyframe++;
        gSplineKeyframeFraction--;
        switch (gSplineState) {
            case CURVE_END_2:
                hasEnded = TRUE;
                break;
            case CURVE_MIDDLE:
                if (gSplineKeyframe[2][0] == 0) {
                    gSplineState = CURVE_END_1;
                }
                break;
            default:
                gSplineState++;
                break;
        }
    }

    return hasEnded;
}

// Constructs a float in registers, which can be faster than gcc's default of loading a float from rodata.
// Especially fast for halfword floats, which get loaded with a `lui` + `mtc1`.
static ALWAYS_INLINE float construct_float(const float f)
{
    u32 r;
    float f_out;
    u32 i = *(u32*)(&f);

    if (!__builtin_constant_p(i))
    {
        return *(float*)(&i);
    }

    u32 upper = (i >> 16);
    u32 lower = (i >>  0) & 0xFFFF;

    if ((i & 0xFFFF) == 0) {
        __asm__ ("lui %0, %1"
                                : "=r"(r)
                                : "K"(upper));
    } else if ((i & 0xFFFF0000) == 0) {
        __asm__ ("ori %0, $0, %1"
                                : "+r"(r)
                                : "K"(lower));
    } else {
        __asm__ ("lui %0, %1"
                                : "=r"(r)
                                : "K"(upper));
        __asm__ ("ori %0, %0, %1"
                                : "+r"(r)
                                : "K"(lower));
    }

    __asm__ ("mtc1 %1, %0"
                         : "=f"(f_out)
                         : "r"(r));
    return f_out;
}

// Converts a floating point matrix to a fixed point matrix
// Makes some assumptions about certain fields in the matrix, which will always be true for valid matrices.
OPTIMIZE_OS void mtxf_to_mtx_fast(s16* dst, float* src) {
    PUPPYPRINT_ADD_COUNTER(gPuppyCallCounter.matrix);
    float scale = construct_float(65536.0f / WORLD_SCALE);
    // Iterate over pairs of values in the input matrix
    for (int i = 0; i < 8; i++)
    {
        // Read the first input in the current pair
        float a = src[2 * i + 0];

        // Convert the first input to fixed
        s32 a_int = (s32)(a * scale);
        dst[2 * i +  0] = (s16)(a_int >> 16);
        dst[2 * i + 16] = (s16)(a_int >>  0);

        // If this is the left half of the matrix, convert the second input to fixed
        if ((i & 1) == 0)
        {
            // Read the second input in the current pair
            float b = src[2 * i + 1];
            s32 b_int = (s32)(b * scale);
            dst[2 * i +  1] = (s16)(b_int >> 16);
            dst[2 * i + 17] = (s16)(b_int >>  0);
        }
        // Otherwise, skip the second input because column 4 will always be zero
        // Row 4 column 4 is handled after the loop.
        else
        {
            dst[2 * i +  1] = 0;
            dst[2 * i + 17] = 0;
        }

    }
    // Write 1.0 to the bottom right entry in the output matrix
    // The low half was already set to zero in the loop, so we only need
    //  to set the top half.
    dst[15] = 1;
}
