#include "kinematics_c99.h"

#include <math.h>

static const float kL0 = 0.24f;
static const float kL1 = 0.36f;
static const float kL2 = 0.34f;
static const float kL3 = 0.22f;
static const float kL4 = 0.10f;

static float clampf_c(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void mat3_mul(const float a[9], const float b[9], float out[9]) {
    float r[9];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            r[i * 3 + j] = a[i * 3 + 0] * b[0 * 3 + j]
                         + a[i * 3 + 1] * b[1 * 3 + j]
                         + a[i * 3 + 2] * b[2 * 3 + j];
        }
    }
    for (int k = 0; k < 9; ++k) out[k] = r[k];
}

static void mat3_rot_z(float a, float out[9]) {
    float c = cosf(a), s = sinf(a);
    out[0] = c;  out[1] = -s; out[2] = 0.0f;
    out[3] = s;  out[4] =  c; out[5] = 0.0f;
    out[6] = 0.0f; out[7] = 0.0f; out[8] = 1.0f;
}

static void mat3_rot_y(float a, float out[9]) {
    float c = cosf(a), s = sinf(a);
    out[0] =  c; out[1] = 0.0f; out[2] = s;
    out[3] = 0.0f; out[4] = 1.0f; out[5] = 0.0f;
    out[6] = -s; out[7] = 0.0f; out[8] = c;
}

static KinVec3 mat3_mul_z(const float m[9], float len) {
    KinVec3 v = { m[2] * len, m[5] * len, m[8] * len };
    return v;
}

void kin_fk_7dof(KinVec3 base_pos, float base_yaw, const float q[7], KinVec3 out_pts[5]) {
    float R[9], rz[9], ry[9], tmp[9];
    KinVec3 p = { base_pos.x, base_pos.y, base_pos.z + kL0 };
    out_pts[0] = p;

    mat3_rot_z(base_yaw + q[0], rz);
    mat3_rot_y(q[1], ry);
    mat3_mul(rz, ry, R);
    KinVec3 d1 = mat3_mul_z(R, kL1);
    p.x += d1.x; p.y += d1.y; p.z += d1.z;
    out_pts[1] = p;

    mat3_rot_z(q[2], rz);
    mat3_rot_y(q[3], ry);
    mat3_mul(rz, ry, tmp);
    mat3_mul(R, tmp, R);
    KinVec3 d2 = mat3_mul_z(R, kL2);
    p.x += d2.x; p.y += d2.y; p.z += d2.z;
    out_pts[2] = p;

    mat3_rot_z(q[4], rz);
    mat3_rot_y(q[5], ry);
    mat3_mul(rz, ry, tmp);
    mat3_mul(R, tmp, R);
    KinVec3 d3 = mat3_mul_z(R, kL3);
    p.x += d3.x; p.y += d3.y; p.z += d3.z;
    out_pts[3] = p;

    mat3_rot_z(q[6], rz);
    mat3_mul(R, rz, R);
    KinVec3 d4 = mat3_mul_z(R, kL4);
    p.x += d4.x; p.y += d4.y; p.z += d4.z;
    out_pts[4] = p;
}

float kin_capsule_dist(KinVec3 p1, KinVec3 q1, float r1, KinVec3 p2, KinVec3 q2, float r2) {
    float d1x = q1.x - p1.x, d1y = q1.y - p1.y, d1z = q1.z - p1.z;
    float d2x = q2.x - p2.x, d2y = q2.y - p2.y, d2z = q2.z - p2.z;
    float rx = p1.x - p2.x, ry = p1.y - p2.y, rz = p1.z - p2.z;

    float a = d1x*d1x + d1y*d1y + d1z*d1z + 1e-8f;
    float e = d2x*d2x + d2y*d2y + d2z*d2z + 1e-8f;
    float f = d2x*rx + d2y*ry + d2z*rz;
    float c = d1x*rx + d1y*ry + d1z*rz;
    float b = d1x*d2x + d1y*d2y + d1z*d2z;

    float denom = a * e - b * b;
    float s = (denom > 1e-8f) ? clampf_c((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
    float t = (b * s + f) / e;
    if (t < 0.0f) {
        t = 0.0f;
        s = clampf_c(-c / a, 0.0f, 1.0f);
    } else if (t > 1.0f) {
        t = 1.0f;
        s = clampf_c((b - c) / a, 0.0f, 1.0f);
    }

    float dx = (p1.x + d1x * s) - (p2.x + d2x * t);
    float dy = (p1.y + d1y * s) - (p2.y + d2y * t);
    float dz = (p1.z + d1z * s) - (p2.z + d2z * t);
    return sqrtf(dx*dx + dy*dy + dz*dz) - r1 - r2;
}

void kin_clamp_joint_cmd(
    const float prev_qd[7],
    const float raw_qd[7],
    float min_clearance_m,
    float dt_s,
    float max_qd,
    float max_qdd,
    float out_qd[7],
    uint8_t* out_clamped
) {
    float brake_scale = 1.0f;
    uint8_t clamped = 0;
    if (min_clearance_m < 0.015f) {
        brake_scale = 0.15f;
        clamped = 1;
    } else if (min_clearance_m < 0.045f) {
        brake_scale = 0.15f + 0.85f * ((min_clearance_m - 0.015f) / 0.030f);
        clamped = 1;
    }

    float max_dv = max_qdd * dt_s;
    for (int j = 0; j < 7; ++j) {
        float v = raw_qd[j];
        if (!isfinite(v)) {
            v = 0.0f;
            clamped = 1;
        }
        v *= brake_scale;
        float v_lim = clampf_c(v, -max_qd, max_qd);
        if (v_lim != v) clamped = 1;
        float dv = clampf_c(v_lim - prev_qd[j], -max_dv, max_dv);
        out_qd[j] = clampf_c(prev_qd[j] + dv, -max_qd, max_qd);
    }
    if (out_clamped) *out_clamped = clamped;
}
