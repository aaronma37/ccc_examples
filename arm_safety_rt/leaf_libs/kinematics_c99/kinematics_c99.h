#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x, y, z;
} KinVec3;

void kin_fk_7dof(KinVec3 base_pos, float base_yaw, const float q[7], KinVec3 out_pts[5]);
float kin_capsule_dist(KinVec3 p1, KinVec3 q1, float r1, KinVec3 p2, KinVec3 q2, float r2);
void kin_clamp_joint_cmd(
    const float prev_qd[7],
    const float raw_qd[7],
    float min_clearance_m,
    float dt_s,
    float max_qd,
    float max_qdd,
    float out_qd[7],
    uint8_t* out_clamped
);

#ifdef __cplusplus
}
#endif
