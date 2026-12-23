#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;
    float y;
    float z;
} Se3Vec3;

typedef struct {
    float w;
    float x;
    float y;
    float z;
} Se3Quat;

typedef struct {
    Se3Vec3 p;
    Se3Quat q;
} Se3Transform;

Se3Vec3 se3_vec3_add(Se3Vec3 a, Se3Vec3 b);
Se3Vec3 se3_vec3_sub(Se3Vec3 a, Se3Vec3 b);
Se3Vec3 se3_vec3_scale(Se3Vec3 v, float s);
float   se3_vec3_dot(Se3Vec3 a, Se3Vec3 b);
Se3Vec3 se3_vec3_cross(Se3Vec3 a, Se3Vec3 b);
float   se3_vec3_norm(Se3Vec3 v);

Se3Quat se3_quat_identity(void);
Se3Quat se3_quat_normalize(Se3Quat q);
Se3Quat se3_quat_conjugate(Se3Quat q);
Se3Quat se3_quat_mul(Se3Quat a, Se3Quat b);
Se3Vec3 se3_quat_rotate(Se3Quat q, Se3Vec3 v);

/* Integrate body-frame angular velocity omega (rad/s) over dt_s: q_new = q * exp(0.5 * omega * dt) */
Se3Quat se3_quat_integrate_body(Se3Quat q, Se3Vec3 omega_body, float dt_s);

/* Small-angle rotation vector e in body frame such that q_target ~= q_est * exp(0.5 * e) */
Se3Vec3 se3_quat_error_body(Se3Quat q_est, Se3Quat q_target);

/* Tilt angle (radians in [0, pi]) between rotated +Z axis and world +Z axis */
float   se3_quat_tilt_rad(Se3Quat q);

Se3Transform se3_identity(void);
Se3Transform se3_compose(Se3Transform a, Se3Transform b);
Se3Transform se3_inverse(Se3Transform t);
Se3Vec3      se3_transform_point(Se3Transform t, Se3Vec3 pt);
Se3Vec3      se3_transform_vector(Se3Transform t, Se3Vec3 vec);

#ifdef __cplusplus
}
#endif
