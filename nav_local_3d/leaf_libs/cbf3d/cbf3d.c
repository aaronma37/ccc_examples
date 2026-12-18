#include "cbf3d.h"
#include <math.h>

static float vlen(CbfVec3 v) {
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

static CbfVec3 vclamp(CbfVec3 v, float max_l) {
    float l = vlen(v);
    if (l > max_l && l > 1e-6f) {
        float s = max_l / l;
        v.x *= s; v.y *= s; v.z *= s;
    }
    return v;
}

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
) {
    CbfResult res;
    res.min_clearance = 99.0f;
    res.in_avoidance = 0;

    /* 1. Nominal goal-seeking velocity with smooth arrival ramp */
    CbfVec3 to_goal = {
        goal_pos.x - ego_pos.x,
        goal_pos.y - ego_pos.y,
        goal_pos.z - ego_pos.z
    };
    float dist_goal = vlen(to_goal);
    CbfVec3 v_cmd = { 0.0f, 0.0f, 0.0f };
    if (dist_goal > 0.05f) {
        float spd = fminf(max_speed, 1.35f * dist_goal);
        float s = spd / dist_goal;
        v_cmd.x = to_goal.x * s;
        v_cmd.y = to_goal.y * s;
        v_cmd.z = to_goal.z * s;
    }

    /* 2. Iterative 3D CBF + right-hand swirl half-space projection */
    for (int iter = 0; iter < 6; ++iter) {
        for (uint32_t i = 0; i < obs_count; ++i) {
            const CbfObstacle* o = &obs[i];
            if (o->confidence < 0.15f) continue;

            float dx = ego_pos.x - o->pos.x;
            float dy = ego_pos.y - o->pos.y;
            float dz = ego_pos.z - o->pos.z;

            /* Treat tall static pillars as vertical cylinders in XY; spheres/agents in full 3D */
            int is_cyl = (!o->is_agent && o->height > 2.5f);
            float dist;
            float nx, ny, nz;
            if (is_cyl) {
                if (fabsf(dz) > o->height * 0.5f + ego_radius + 0.3f) continue;
                dist = sqrtf(dx * dx + dy * dy);
                if (dist < 1e-4f) { nx = 1.0f; ny = 0.0f; nz = 0.0f; }
                else { nx = dx / dist; ny = dy / dist; nz = 0.0f; }
            } else {
                dist = sqrtf(dx * dx + dy * dy + dz * dz);
                if (dist < 1e-4f) { nx = 1.0f; ny = 0.0f; nz = 0.0f; }
                else { nx = dx / dist; ny = dy / dist; nz = dz / dist; }
            }

            float extra = o->is_agent ? (safety_margin * 1.35f) : safety_margin;
            float r_safe = ego_radius + o->radius + extra;
            float h = dist - r_safe;

            if (iter == 0 && (dist - ego_radius - o->radius) < res.min_clearance) {
                res.min_clearance = dist - ego_radius - o->radius;
            }

            /* Only enforce within active horizon */
            if (h > 2.8f) continue;

            /* Reciprocal responsibility: 0.55 for agents, 1.0 for obstacles */
            float recip = o->is_agent ? 0.65f : 1.0f;
            float obs_vn = nx * o->vel.x + ny * o->vel.y + nz * o->vel.z;
            float ego_vn = nx * v_cmd.x  + ny * v_cmd.y  + nz * v_cmd.z;

            /* CBF constraint: n . (v_ego - v_obs) >= -gamma * h */
            float min_vn = obs_vn - cbf_gamma * h;
            if (ego_vn < min_vn) {
                float delta = (min_vn - ego_vn) * recip;
                if (h < 0.0f) {
                    /* Inside safety buffer: apply full recovery push */
                    delta = (min_vn - ego_vn) + 1.4f * (-h);
                }
                v_cmd.x += nx * delta;
                v_cmd.y += ny * delta;
                v_cmd.z += nz * delta;
                res.in_avoidance = 1;

                /* Deterministic right-hand tangential swirl to break head-on deadlocks */
                float tx = -ny;
                float ty =  nx;
                float tlen = sqrtf(tx * tx + ty * ty);
                if (tlen > 1e-4f && h < 1.6f) {
                    float swirl = (1.6f - fmaxf(h, -0.4f)) * (o->is_agent ? 0.55f : 0.45f);
                    v_cmd.x += (tx / tlen) * swirl;
                    v_cmd.y += (ty / tlen) * swirl;
                    if (o->is_agent) {
                        /* Subtle vertical separation when passing another drone */
                        v_cmd.z += (dz >= 0.0f ? 0.25f : -0.25f) * swirl;
                    }
                }
            }
        }
        v_cmd = vclamp(v_cmd, max_speed);
    }

    /* Keep comfortable flight altitude band */
    if (ego_pos.z < 1.1f && v_cmd.z < 0.0f) v_cmd.z = 0.3f;
    if (ego_pos.z > 4.4f && v_cmd.z > 0.0f) v_cmd.z = -0.3f;

    res.vel_cmd = vclamp(v_cmd, max_speed);
    res.accel_ff.x = 0.0f;
    res.accel_ff.y = 0.0f;
    res.accel_ff.z = 0.0f;

    float hspd = sqrtf(res.vel_cmd.x * res.vel_cmd.x + res.vel_cmd.y * res.vel_cmd.y);
    if (hspd > 0.25f) {
        res.yaw_des = atan2f(res.vel_cmd.y, res.vel_cmd.x);
    } else if (dist_goal > 0.1f) {
        res.yaw_des = atan2f(to_goal.y, to_goal.x);
    } else {
        res.yaw_des = atan2f(ego_vel.y, ego_vel.x + 1e-4f);
    }

    return res;
}
