#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float start_pos;
    float delta_pos;
    float duration_s;
    unsigned int valid;
} TrajQuinticSegment;

typedef struct {
    float pos;
    float vel;
    float accel;
    float jerk;
    unsigned int finished;
} TrajQuinticSample;

/* Plan a zero-velocity, zero-acceleration quintic segment. */
int traj_quintic_plan(TrajQuinticSegment* segment, float start_pos, float end_pos, float duration_s);
TrajQuinticSample traj_quintic_sample(const TrajQuinticSegment* segment, float t_s);

/* Minimum duration needed to satisfy positive limits; non-positive limits are ignored. */
float traj_quintic_required_duration(float distance, float max_vel, float max_accel, float max_jerk);

#ifdef __cplusplus
}
#endif
