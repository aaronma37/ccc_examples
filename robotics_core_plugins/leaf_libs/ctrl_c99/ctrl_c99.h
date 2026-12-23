#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;
    float ki;
    float kd;
    float kff;
    float i_clamp;
    float out_min;
    float out_max;
    float d_lpf_alpha;
    float slew_rate_limit;
    uint32_t angle_wrap;
} CtrlPidParams;

typedef struct {
    float integral;
    float prev_meas;
    float d_filt;
    float prev_out;
    uint32_t initialized;
} CtrlPidState;

typedef struct {
    float command;
    float error;
    float p_term;
    float i_term;
    float d_term;
    uint32_t saturated;
} CtrlPidResult;

float ctrl_clamp(float v, float lo, float hi);
float ctrl_wrap_pi(float rad);

void ctrl_pid_reset(CtrlPidState* st);
CtrlPidResult ctrl_pid_step(
    const CtrlPidParams* p,
    CtrlPidState* st,
    float target,
    float ff_term,
    float measurement,
    float meas_rate,
    uint32_t use_meas_rate,
    float dt_s
);

/* Time-optimal trapezoidal velocity profile (with optional smooth S-curve blend). */
typedef struct {
    float start_pos;
    float target_pos;
    float dir;
    float dist;
    float v_peak;
    float accel;
    float t_accel;
    float t_cruise;
    float t_decel;
    float total_duration;
    uint32_t valid;
} CtrlTrapProfile;

typedef struct {
    float pos;
    float vel;
    float accel;
    uint32_t finished;
} CtrlTrapSample;

int ctrl_trap_plan(
    CtrlTrapProfile* prof,
    float start_pos,
    float target_pos,
    float max_vel,
    float max_accel
);

CtrlTrapSample ctrl_trap_sample(const CtrlTrapProfile* prof, float t_s);

#ifdef __cplusplus
}
#endif
