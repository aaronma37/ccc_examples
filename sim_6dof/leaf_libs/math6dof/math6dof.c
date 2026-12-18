#include "math6dof.h"

#include <math.h>

MathVec3 math6dof_vec3_add(MathVec3 a, MathVec3 b) {
    MathVec3 r = { a.x + b.x, a.y + b.y, a.z + b.z };
    return r;
}

MathVec3 math6dof_vec3_scale(MathVec3 v, float s) {
    MathVec3 r = { v.x * s, v.y * s, v.z * s };
    return r;
}

MathQuat math6dof_quat_normalize(MathQuat q) {
    float norm = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (norm < 1e-7f) {
        MathQuat id = { 1.0f, 0.0f, 0.0f, 0.0f };
        return id;
    }
    float inv = 1.0f / norm;
    MathQuat r = { q.w * inv, q.x * inv, q.y * inv, q.z * inv };
    return r;
}

// Semi-implicit quaternion kinematics: q_dot = 0.5 * q (*) [0, omega_body]
MathQuat math6dof_quat_integrate(MathQuat q, MathVec3 w, float dt_s) {
    float half_dt = 0.5f * dt_s;
    MathQuat dq = {
        (-q.x * w.x - q.y * w.y - q.z * w.z) * half_dt,
        ( q.w * w.x + q.y * w.z - q.z * w.y) * half_dt,
        ( q.w * w.y - q.x * w.z + q.z * w.x) * half_dt,
        ( q.w * w.z + q.x * w.y - q.y * w.x) * half_dt,
    };
    MathQuat next = { q.w + dq.w, q.x + dq.x, q.y + dq.y, q.z + dq.z };
    return math6dof_quat_normalize(next);
}

// Rotate body-frame vector into world frame: v_world = q * v_body * q^-1
MathVec3 math6dof_quat_rotate_vec3(MathQuat q, MathVec3 v) {
    float tx = 2.0f * (q.y * v.z - q.z * v.y);
    float ty = 2.0f * (q.z * v.x - q.x * v.z);
    float tz = 2.0f * (q.x * v.y - q.y * v.x);
    MathVec3 r = {
        v.x + q.w * tx + (q.y * tz - q.z * ty),
        v.y + q.w * ty + (q.z * tx - q.x * tz),
        v.z + q.w * tz + (q.x * ty - q.y * tx),
    };
    return r;
}
