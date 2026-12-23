#include "se3_c99.h"
#include <math.h>

Se3Vec3 se3_vec3_add(Se3Vec3 a, Se3Vec3 b) {
    Se3Vec3 r = { a.x + b.x, a.y + b.y, a.z + b.z };
    return r;
}

Se3Vec3 se3_vec3_sub(Se3Vec3 a, Se3Vec3 b) {
    Se3Vec3 r = { a.x - b.x, a.y - b.y, a.z - b.z };
    return r;
}

Se3Vec3 se3_vec3_scale(Se3Vec3 v, float s) {
    Se3Vec3 r = { v.x * s, v.y * s, v.z * s };
    return r;
}

float se3_vec3_dot(Se3Vec3 a, Se3Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Se3Vec3 se3_vec3_cross(Se3Vec3 a, Se3Vec3 b) {
    Se3Vec3 r = {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
    return r;
}

float se3_vec3_norm(Se3Vec3 v) {
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

Se3Quat se3_quat_identity(void) {
    Se3Quat q = { 1.0f, 0.0f, 0.0f, 0.0f };
    return q;
}

Se3Quat se3_quat_normalize(Se3Quat q) {
    float n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (n2 < 1e-12f) {
        return se3_quat_identity();
    }
    float inv = 1.0f / sqrtf(n2);
    Se3Quat r = { q.w * inv, q.x * inv, q.y * inv, q.z * inv };
    return r;
}

Se3Quat se3_quat_conjugate(Se3Quat q) {
    Se3Quat r = { q.w, -q.x, -q.y, -q.z };
    return r;
}

Se3Quat se3_quat_mul(Se3Quat a, Se3Quat b) {
    Se3Quat r = {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
    return r;
}

Se3Vec3 se3_quat_rotate(Se3Quat q, Se3Vec3 v) {
    /* v' = v + 2 * q_xyz x (q_xyz x v + w * v) */
    Se3Vec3 u = { q.x, q.y, q.z };
    Se3Vec3 t = se3_vec3_scale(se3_vec3_cross(u, v), 2.0f);
    Se3Vec3 r = se3_vec3_add(v, se3_vec3_add(se3_vec3_scale(t, q.w), se3_vec3_cross(u, t)));
    return r;
}

Se3Quat se3_quat_integrate_body(Se3Quat q, Se3Vec3 omega_body, float dt_s) {
    Se3Vec3 dtheta = se3_vec3_scale(omega_body, dt_s);
    float angle = se3_vec3_norm(dtheta);
    Se3Quat dq;
    if (angle < 1e-5f) {
        dq.w = 1.0f;
        dq.x = 0.5f * dtheta.x;
        dq.y = 0.5f * dtheta.y;
        dq.z = 0.5f * dtheta.z;
    } else {
        float half = 0.5f * angle;
        float s = sinf(half) / angle;
        dq.w = cosf(half);
        dq.x = dtheta.x * s;
        dq.y = dtheta.y * s;
        dq.z = dtheta.z * s;
    }
    return se3_quat_normalize(se3_quat_mul(q, dq));
}

Se3Vec3 se3_quat_error_body(Se3Quat q_est, Se3Quat q_target) {
    Se3Quat qe = se3_quat_mul(se3_quat_conjugate(q_est), q_target);
    qe = se3_quat_normalize(qe);
    if (qe.w < 0.0f) {
        qe.w = -qe.w;
        qe.x = -qe.x;
        qe.y = -qe.y;
        qe.z = -qe.z;
    }
    Se3Vec3 v = { qe.x, qe.y, qe.z };
    float vn = se3_vec3_norm(v);
    if (vn < 1e-6f) {
        return se3_vec3_scale(v, 2.0f);
    }
    float w_clamped = qe.w > 1.0f ? 1.0f : (qe.w < -1.0f ? -1.0f : qe.w);
    float angle = 2.0f * atan2f(vn, w_clamped);
    return se3_vec3_scale(v, angle / vn);
}

float se3_quat_tilt_rad(Se3Quat q) {
    Se3Quat qn = se3_quat_normalize(q);
    /* z-component of R(q) * (0, 0, 1) is 1 - 2*(x^2 + y^2) */
    float cz = 1.0f - 2.0f * (qn.x * qn.x + qn.y * qn.y);
    if (cz > 1.0f) cz = 1.0f;
    if (cz < -1.0f) cz = -1.0f;
    return acosf(cz);
}

Se3Transform se3_identity(void) {
    Se3Transform t;
    t.p.x = 0.0f; t.p.y = 0.0f; t.p.z = 0.0f;
    t.q = se3_quat_identity();
    return t;
}

Se3Transform se3_compose(Se3Transform a, Se3Transform b) {
    Se3Transform out;
    out.p = se3_vec3_add(a.p, se3_quat_rotate(a.q, b.p));
    out.q = se3_quat_normalize(se3_quat_mul(a.q, b.q));
    return out;
}

Se3Transform se3_inverse(Se3Transform t) {
    Se3Transform inv;
    inv.q = se3_quat_conjugate(se3_quat_normalize(t.q));
    Se3Vec3 neg_p = { -t.p.x, -t.p.y, -t.p.z };
    inv.p = se3_quat_rotate(inv.q, neg_p);
    return inv;
}

Se3Vec3 se3_transform_point(Se3Transform t, Se3Vec3 pt) {
    return se3_vec3_add(se3_quat_rotate(t.q, pt), t.p);
}

Se3Vec3 se3_transform_vector(Se3Transform t, Se3Vec3 vec) {
    return se3_quat_rotate(t.q, vec);
}
