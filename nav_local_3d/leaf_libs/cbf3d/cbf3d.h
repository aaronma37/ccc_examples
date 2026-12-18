#ifndef CBF3D_H
#define CBF3D_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;
    float y;
    float z;
} CbfVec3;

typedef struct {
    CbfVec3 pos;
    CbfVec3 vel;
    float radius;
    float height;
    float confidence;
    uint32_t is_agent;
} CbfObstacle;

typedef struct {
    CbfVec3 vel_cmd;
    CbfVec3 accel_ff;
    float yaw_des;
    float min_clearance;
    uint32_t in_avoidance;
} CbfResult;

/* Zero-heap 3D CBF + reciprocal half-space projection local collision avoidance. */
CbfResult cbf3d_solve(
    CbfVec3 ego_pos,
    CbfVec3 ego_vel,
    CbfVec3 goal_pos,
    float ego_radius,
    float max_speed,
    float safety_margin,
    float cbf_gamma,
    const CbfObstacle* obs,
    uint32_t obs_count
);

#ifdef __cplusplus
}
#endif

#endif /* CBF3D_H */
