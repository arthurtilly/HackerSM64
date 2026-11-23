#include "area.h"
#include "engine/math_util.h"

// Successive edges of the cubic's control polygon. With both handles at their
// anchors, Galaxy treats the span as a straight line along edges[1].
static s32 rail_control_edges(const struct ZoneRailPoint *p, Vec3f edges[3]) {
    vec3_diff(edges[1], p[1].pos, p[0].pos);
    if (vec3_sumsq(p[0].outgoing) == 0.f && vec3_sumsq(p[1].incoming) == 0.f) return FALSE;
    vec3_copy(edges[0], p[0].outgoing);
    vec3_scale_dest(edges[2], p[1].incoming, -1.f);
    vec3_sub(edges[1], edges[0]);
    vec3_sub(edges[1], edges[2]);
    return TRUE;
}

static void bezier_velocity(const Vec3f edges[3], f32 t, Vec3f vel) {
    f32 u = 1.f - t;
    f32 a = 3.f * u * u, b = 6.f * u * t, c = 3.f * t * t;
    for (s32 i = 0; i < 3; i++) vel[i] = a * edges[0][i] + b * edges[1][i] + c * edges[2][i];
}

static f32 bezier_speed(const Vec3f edges[3], f32 t) {
    Vec3f vel;
    bezier_velocity(edges, t, vel);
    return vec3_mag(vel);
}

// Galaxy measures distance with 20 Simpson intervals and halves the two endpoint weights.
static f32 bezier_length(const Vec3f edges[3], f32 t) {
    f32 step = t / 20.f;
    f32 sum = .5f * (bezier_speed(edges, 0.f) + bezier_speed(edges, t));
    for (s32 i = 1; i < 20; i++) sum += (i & 1 ? 4.f : 2.f) * bezier_speed(edges, i * step);
    return sum * (step / 3.f);
}

void rail_prepare(struct ZoneRailPoint *points, s32 count) {
    f32 distance = 0.f;
    for (s32 i = 0; i < count; i++) {
        if (i) {
            Vec3f edges[3];
            distance += rail_control_edges(&points[i - 1], edges) ? bezier_length(edges, 1.f) : vec3_mag(edges[1]);
        }
        points[i].distance = distance;
    }
}

static f32 bezier_param(const Vec3f edges[3], f32 distance, f32 t) {
    f32 low = 0.f, high = 1.f;
    for (s32 i = 0; i < 10; i++) {
        f32 error = distance - bezier_length(edges, t);
        if (absf(error) <= .01f) break;
        if (error > 0.f) low = t;
        else high = t;
        f32 speed = bezier_speed(edges, t);
        f32 next = speed > NEAR_ZERO ? t + error / speed : t;
        // Bisect when a stationary handle or a sharp turn takes Newton's step outside the span.
        t = next > low && next < high ? next : .5f * (low + high);
    }
    return t;
}

void rail_sample(const struct ZoneRail *rail, f32 progress, Vec3f pos, Vec3f direction) {
    const struct ZoneRailPoint *p = rail->points;
    const struct ZoneRailPoint *last = &p[rail->pointCount - 1];
    f32 distance = CLAMP(progress, 0.f, 1.f) * last->distance;
    while (p + 1 < last && p[1].distance <= distance && p[1].distance < last->distance) p++;
    f32 length = p[1].distance - p[0].distance;
    f32 t = length > 0.f ? (distance - p[0].distance) / length : 0.f;

    Vec3f edges[3];
    if (rail_control_edges(p, edges)) {
        if (t > 0.f && t < 1.f) t = bezier_param(edges, distance - p[0].distance, t);
        f32 u = 1.f - t;
        f32 blend = t * t * (3.f - 2.f * t);
        f32 handle = 3.f * u * t;
        for (s32 i = 0; i < 3; i++) {
            pos[i] = (1.f - blend) * p[0].pos[i] + blend * p[1].pos[i]
                   + handle * (u * p[0].outgoing[i] + t * p[1].incoming[i]);
        }
        if (direction) {
            bezier_velocity(edges, t, direction);
            if (vec3_sumsq(direction) < NEAR_ZERO) {
                if (t == 0.f || t == 1.f) {
                    vec3_copy(direction, edges[1]);
                    if (vec3_sumsq(direction) == 0.f) vec3_diff(direction, p[1].pos, p[0].pos);
                } else {
                    bezier_velocity(edges, MIN(t + .001f, 1.f), direction);
                }
            }
        }
    } else {
        for (s32 i = 0; i < 3; i++) pos[i] = (1.f - t) * p[0].pos[i] + t * p[1].pos[i];
        if (direction) vec3_copy(direction, edges[1]);
    }
    if (direction) vec3_normalize(direction);
}

void rail_follow(const struct ZoneRail *rail, f32 progress, s16 initialYaw, Vec3f pos, Quat *frame) {
    // SpinDriverShootPath looks one percent of the rail ahead, including at either end.
    Vec3f start, end, up, front;
    const f32 *first = rail->points[0].pos;
    const f32 *last = rail->points[rail->pointCount - 1].pos;
    rail_sample(rail, progress, pos, NULL);
    if (progress > .99f) {
        rail_sample(rail, .99f, start, NULL);
        vec3_diff(up, last, start);
    } else {
        rail_sample(rail, progress < .01f ? .01f : progress + .01f, end, NULL);
        vec3_diff(up, end, progress < .01f ? first : pos);
    }

    if (progress == 0.f) {
        if (vec3_sumsq(up) < NEAR_ZERO) vec3_copy(up, gVec3fY);
        vec3_normalize(up);
        vec3_diff(front, last, first);
        vec3_normalize(front);
        Vec3f side;
        vec3_cross(side, up, front);
        if (vec3_sumsq(side) < NEAR_ZERO) vec3_copy(front, gVec3fZ);
        quat_from_up_forward(frame, up, front);
        Quat yaw;
        quat_from_yaw(&yaw, initialYaw);
        quat_mul(frame, frame, &yaw);
    } else if (vec3_sumsq(up) >= NEAR_ZERO) {
        Vec3f oldUp;
        Quat turn;
        vec3_normalize(up);
        quat_rotate_vec3f(oldUp, frame, gVec3fY);
        quat_rotate_vec3f(front, frame, gVec3fZ);
        quat_from_to(&turn, oldUp, up, front);
        quat_mul(frame, &turn, frame);
        quat_normalize(frame);
    }
}
