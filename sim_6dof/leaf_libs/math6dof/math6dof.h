#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x, y, z;
} MathVec3;

typedef struct {
    float w, x, y, z;
} MathQuat;

MathVec3 math6dof_vec3_add(MathVec3 a, MathVec3 b);
MathVec3 math6dof_vec3_scale(MathVec3 v, float s);
MathQuat math6dof_quat_normalize(MathQuat q);
MathQuat math6dof_quat_integrate(MathQuat q, MathVec3 omega_body, float dt_s);
MathVec3 math6dof_quat_rotate_vec3(MathQuat q, MathVec3 v_body);

#ifdef __cplusplus
}
#endif
