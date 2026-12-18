#include "geom3d.h"
#include <math.h>

GeomVec3 geom3d_add(GeomVec3 a, GeomVec3 b) {
    GeomVec3 r = { a.x + b.x, a.y + b.y, a.z + b.z };
    return r;
}

GeomVec3 geom3d_sub(GeomVec3 a, GeomVec3 b) {
    GeomVec3 r = { a.x - b.x, a.y - b.y, a.z - b.z };
    return r;
}

GeomVec3 geom3d_scale(GeomVec3 v, float s) {
    GeomVec3 r = { v.x * s, v.y * s, v.z * s };
    return r;
}

float geom3d_dot(GeomVec3 a, GeomVec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

GeomVec3 geom3d_cross(GeomVec3 a, GeomVec3 b) {
    GeomVec3 r = {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
    return r;
}

float geom3d_len(GeomVec3 v) {
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

float geom3d_dist(GeomVec3 a, GeomVec3 b) {
    return geom3d_len(geom3d_sub(a, b));
}

GeomVec3 geom3d_normalize(GeomVec3 v) {
    float l = geom3d_len(v);
    if (l < 1e-6f) {
        GeomVec3 z = { 0.0f, 0.0f, 0.0f };
        return z;
    }
    return geom3d_scale(v, 1.0f / l);
}

GeomVec3 geom3d_clamp_len(GeomVec3 v, float max_len) {
    float l = geom3d_len(v);
    if (l > max_len && l > 1e-6f) {
        return geom3d_scale(v, max_len / l);
    }
    return v;
}

GeomQuat geom3d_quat_from_up_yaw(GeomVec3 up_world, float yaw_rad) {
    GeomVec3 zb = geom3d_normalize(up_world);
    if (geom3d_len(zb) < 0.5f) {
        zb.x = 0.0f; zb.y = 0.0f; zb.z = 1.0f;
    }
    GeomVec3 xc = { cosf(yaw_rad), sinf(yaw_rad), 0.0f };
    GeomVec3 yb = geom3d_normalize(geom3d_cross(zb, xc));
    if (geom3d_len(yb) < 0.5f) {
        GeomVec3 alt = { -sinf(yaw_rad), cosf(yaw_rad), 0.0f };
        yb = geom3d_normalize(alt);
    }
    GeomVec3 xb = geom3d_cross(yb, zb);

    /* Rotation matrix R = [xb yb zb] -> quaternion */
    float m00 = xb.x, m01 = yb.x, m02 = zb.x;
    float m10 = xb.y, m11 = yb.y, m12 = zb.y;
    float m20 = xb.z, m21 = yb.z, m22 = zb.z;

    GeomQuat q;
    float tr = m00 + m11 + m22;
    if (tr > 0.0f) {
        float s = sqrtf(tr + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        float s = sqrtf(1.0f + m00 - m11 - m22) * 2.0f;
        q.w = (m21 - m12) / s;
        q.x = 0.25f * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        float s = sqrtf(1.0f + m11 - m00 - m22) * 2.0f;
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25f * s;
        q.z = (m12 + m21) / s;
    } else {
        float s = sqrtf(1.0f + m22 - m00 - m11) * 2.0f;
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25f * s;
    }
    float n = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (n > 1e-6f) {
        q.w /= n; q.x /= n; q.y /= n; q.z /= n;
    } else {
        q.w = 1.0f; q.x = q.y = q.z = 0.0f;
    }
    return q;
}

GeomQuat geom3d_quat_nlerp(GeomQuat a, GeomQuat b, float t) {
    float dot = a.w*b.w + a.x*b.x + a.y*b.y + a.z*b.z;
    if (dot < 0.0f) {
        b.w = -b.w; b.x = -b.x; b.y = -b.y; b.z = -b.z;
    }
    float it = 1.0f - t;
    GeomQuat r = {
        it * a.w + t * b.w,
        it * a.x + t * b.x,
        it * a.y + t * b.y,
        it * a.z + t * b.z
    };
    float n = sqrtf(r.w*r.w + r.x*r.x + r.y*r.y + r.z*r.z);
    if (n > 1e-6f) {
        r.w /= n; r.x /= n; r.y /= n; r.z /= n;
    } else {
        r.w = 1.0f; r.x = r.y = r.z = 0.0f;
    }
    return r;
}

float geom3d_ray_sphere(GeomVec3 orig, GeomVec3 dir, GeomVec3 center, float radius, float max_t) {
    GeomVec3 oc = geom3d_sub(orig, center);
    float b = geom3d_dot(oc, dir);
    float c = geom3d_dot(oc, oc) - radius * radius;
    float disc = b * b - c;
    if (disc < 0.0f) return -1.0f;
    float sq = sqrtf(disc);
    float t = -b - sq;
    if (t < 1e-3f) t = -b + sq;
    if (t >= 1e-3f && t <= max_t) return t;
    return -1.0f;
}

float geom3d_ray_cylinder_z(GeomVec3 orig, GeomVec3 dir, GeomVec3 center, float radius, float half_h, float max_t) {
    float ox = orig.x - center.x;
    float oy = orig.y - center.y;
    float oz = orig.z - center.z;

    float best_t = max_t + 1.0f;

    /* Side surface: (ox + t*dx)^2 + (oy + t*dy)^2 = R^2 */
    float a = dir.x * dir.x + dir.y * dir.y;
    if (a > 1e-8f) {
        float b = ox * dir.x + oy * dir.y;
        float c = ox * ox + oy * oy - radius * radius;
        float disc = b * b - a * c;
        if (disc >= 0.0f) {
            float sq = sqrtf(disc);
            float t0 = (-b - sq) / a;
            float t1 = (-b + sq) / a;
            if (t0 >= 1e-3f && t0 <= max_t) {
                float z = oz + t0 * dir.z;
                if (z >= -half_h && z <= half_h && t0 < best_t) best_t = t0;
            }
            if (t1 >= 1e-3f && t1 <= max_t) {
                float z = oz + t1 * dir.z;
                if (z >= -half_h && z <= half_h && t1 < best_t) best_t = t1;
            }
        }
    }

    /* Top & bottom caps */
    if (fabsf(dir.z) > 1e-6f) {
        for (int s = -1; s <= 1; s += 2) {
            float cap_z = (float)s * half_h;
            float t = (cap_z - oz) / dir.z;
            if (t >= 1e-3f && t <= max_t && t < best_t) {
                float hx = ox + t * dir.x;
                float hy = oy + t * dir.y;
                if (hx * hx + hy * hy <= radius * radius) {
                    best_t = t;
                }
            }
        }
    }

    return (best_t <= max_t) ? best_t : -1.0f;
}

float geom3d_ray_aabb(GeomVec3 orig, GeomVec3 dir, GeomVec3 center, GeomVec3 half_ext, float max_t) {
    float tmin = 1e-3f;
    float tmax = max_t;
    const float o[3] = { orig.x - center.x, orig.y - center.y, orig.z - center.z };
    const float d[3] = { dir.x, dir.y, dir.z };
    const float h[3] = { half_ext.x, half_ext.y, half_ext.z };

    for (int i = 0; i < 3; ++i) {
        if (fabsf(d[i]) < 1e-7f) {
            if (o[i] < -h[i] || o[i] > h[i]) return -1.0f;
        } else {
            float inv = 1.0f / d[i];
            float t1 = (-h[i] - o[i]) * inv;
            float t2 = ( h[i] - o[i]) * inv;
            if (t1 > t2) { float tmp = t1; t1 = t2; t2 = tmp; }
            if (t1 > tmin) tmin = t1;
            if (t2 < tmax) tmax = t2;
            if (tmin > tmax) return -1.0f;
        }
    }
    return (tmin >= 1e-3f && tmin <= max_t) ? tmin : -1.0f;
}

uint32_t geom3d_rng_next(uint32_t* state) {
    uint32_t x = *state;
    if (x == 0u) x = 0x9E3779B9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

float geom3d_rng_uniform01(uint32_t* state) {
    return (float)(geom3d_rng_next(state) & 0x00FFFFFFu) / 16777216.0f;
}

float geom3d_rng_gaussian(uint32_t* state) {
    float u1 = geom3d_rng_uniform01(state);
    float u2 = geom3d_rng_uniform01(state);
    if (u1 < 1e-6f) u1 = 1e-6f;
    return sqrtf(-2.0f * logf(u1)) * cosf(6.28318530718f * u2);
}
