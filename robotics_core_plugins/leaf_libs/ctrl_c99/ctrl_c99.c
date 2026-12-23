#include "ctrl_c99.h"
#include <math.h>

static const float kCtrlPi = 3.14159265358979323846f;
static const float kCtrlTwoPi = 6.28318530717958647692f;

float ctrl_clamp(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

float ctrl_wrap_pi(float rad) {
    float r = fmodf(rad + kCtrlPi, kCtrlTwoPi);
    if (r < 0.0f) r += kCtrlTwoPi;
    return r - kCtrlPi;
}

void ctrl_pid_reset(CtrlPidState* st) {
    if (!st) return;
    st->integral = 0.0f;
    st->prev_meas = 0.0f;
    st->d_filt = 0.0f;
    st->prev_out = 0.0f;
    st->initialized = 0;
}

CtrlPidResult ctrl_pid_step(
    const CtrlPidParams* p,
    CtrlPidState* st,
    float target,
    float ff_term,
    float measurement,
    float meas_rate,
    uint32_t use_meas_rate,
    float dt_s
) {
    CtrlPidResult res;
    res.command = 0.0f;
    res.error = 0.0f;
    res.p_term = 0.0f;
    res.i_term = 0.0f;
    res.d_term = 0.0f;
    res.saturated = 0;

    if (!p || !st || dt_s <= 1e-6f) {
        return res;
    }

    float err = target - measurement;
    if (p->angle_wrap) {
        err = ctrl_wrap_pi(err);
    }

    /* Derivative-on-measurement to prevent setpoint kick */
    float raw_d = 0.0f;
    if (use_meas_rate) {
        raw_d = -meas_rate;
    } else if (st->initialized) {
        float dm = measurement - st->prev_meas;
        if (p->angle_wrap) {
            dm = ctrl_wrap_pi(dm);
        }
        raw_d = -dm / dt_s;
    }

    float alpha = ctrl_clamp(p->d_lpf_alpha, 0.0f, 1.0f);
    if (alpha <= 0.0f) alpha = 1.0f;
    if (!st->initialized) {
        st->d_filt = raw_d;
    } else {
        st->d_filt = alpha * raw_d + (1.0f - alpha) * st->d_filt;
    }

    float p_term = p->kp * err;
    float d_term = p->kd * st->d_filt;
    float ff     = p->kff * ff_term;

    /* Candidate integral update with conditional anti-windup */
    float cand_i = st->integral + p->ki * err * dt_s;
    if (p->i_clamp > 0.0f) {
        cand_i = ctrl_clamp(cand_i, -p->i_clamp, p->i_clamp);
    }

    float unsat = p_term + cand_i + d_term + ff;
    float out_lo = p->out_min;
    float out_hi = p->out_max;
    float out = unsat;
    uint32_t sat = 0;

    if (out_hi > out_lo) {
        if (unsat > out_hi) {
            out = out_hi;
            sat = 1;
            /* Only accept integral change if it drives output away from upper rail */
            if (p->ki * err < 0.0f) {
                st->integral = cand_i;
            }
        } else if (unsat < out_lo) {
            out = out_lo;
            sat = 1;
            if (p->ki * err > 0.0f) {
                st->integral = cand_i;
            }
        } else {
            st->integral = cand_i;
        }
    } else {
        st->integral = cand_i;
    }

    if (p->slew_rate_limit > 0.0f && st->initialized) {
        float max_delta = p->slew_rate_limit * dt_s;
        float delta = out - st->prev_out;
        if (delta > max_delta) {
            out = st->prev_out + max_delta;
        } else if (delta < -max_delta) {
            out = st->prev_out - max_delta;
        }
    }

    st->prev_meas = measurement;
    st->prev_out = out;
    st->initialized = 1;

    res.command = out;
    res.error = err;
    res.p_term = p_term;
    res.i_term = st->integral;
    res.d_term = d_term;
    res.saturated = sat;
    return res;
}

int ctrl_trap_plan(
    CtrlTrapProfile* prof,
    float start_pos,
    float target_pos,
    float max_vel,
    float max_accel
) {
    if (!prof || max_vel <= 1e-6f || max_accel <= 1e-6f) {
        return 0;
    }
    float delta = target_pos - start_pos;
    float dist = fabsf(delta);
    prof->start_pos = start_pos;
    prof->target_pos = target_pos;
    prof->dir = (delta >= 0.0f) ? 1.0f : -1.0f;
    prof->dist = dist;
    prof->accel = max_accel;
    prof->valid = 1;

    if (dist < 1e-7f) {
        prof->v_peak = 0.0f;
        prof->t_accel = 0.0f;
        prof->t_cruise = 0.0f;
        prof->t_decel = 0.0f;
        prof->total_duration = 0.0f;
        return 1;
    }

    /* Distance required to accelerate to max_vel and decelerate back to 0 */
    float d_ramp = (max_vel * max_vel) / max_accel;
    if (dist >= d_ramp) {
        /* Full trapezoidal profile */
        prof->v_peak = max_vel;
        prof->t_accel = max_vel / max_accel;
        prof->t_decel = prof->t_accel;
        prof->t_cruise = (dist - d_ramp) / max_vel;
    } else {
        /* Triangular profile (never reaches max_vel) */
        prof->v_peak = sqrtf(dist * max_accel);
        prof->t_accel = prof->v_peak / max_accel;
        prof->t_decel = prof->t_accel;
        prof->t_cruise = 0.0f;
    }
    prof->total_duration = prof->t_accel + prof->t_cruise + prof->t_decel;
    return 1;
}

CtrlTrapSample ctrl_trap_sample(const CtrlTrapProfile* prof, float t_s) {
    CtrlTrapSample s;
    s.pos = 0.0f;
    s.vel = 0.0f;
    s.accel = 0.0f;
    s.finished = 1;

    if (!prof || !prof->valid) {
        return s;
    }
    if (t_s <= 0.0f || prof->total_duration <= 1e-7f) {
        s.pos = (prof->total_duration <= 1e-7f) ? prof->target_pos : prof->start_pos;
        s.vel = 0.0f;
        s.accel = 0.0f;
        s.finished = (prof->total_duration <= 1e-7f) ? 1u : 0u;
        return s;
    }
    if (t_s >= prof->total_duration) {
        s.pos = prof->target_pos;
        s.vel = 0.0f;
        s.accel = 0.0f;
        s.finished = 1u;
        return s;
    }

    float d = 0.0f;
    float v = 0.0f;
    float a = 0.0f;
    float ta = prof->t_accel;
    float tc = prof->t_cruise;

    if (t_s < ta) {
        a = prof->accel;
        v = a * t_s;
        d = 0.5f * a * t_s * t_s;
    } else if (t_s < ta + tc) {
        float t1 = t_s - ta;
        a = 0.0f;
        v = prof->v_peak;
        d = 0.5f * prof->accel * ta * ta + prof->v_peak * t1;
    } else {
        float t_rem = prof->total_duration - t_s;
        a = -prof->accel;
        v = prof->accel * t_rem;
        d = prof->dist - 0.5f * prof->accel * t_rem * t_rem;
    }

    s.pos = prof->start_pos + prof->dir * d;
    s.vel = prof->dir * v;
    s.accel = prof->dir * a;
    s.finished = 0u;
    return s;
}
