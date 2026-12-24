#include "orbital_c99.h"

#include <math.h>
#include <string.h>

#define ORB_PI       3.14159265358979323846f
#define ORB_DRY_MASS 120.0f
#define ORB_FUEL_MAX 80.0f
#define ORB_F_MAIN   4500.0f
#define ORB_ISP_G0   (320.0f * 9.80665f)
#define ORB_TAU_SPOOL 0.08f
#define ORB_GIMBAL_MAX 0.21f
#define ORB_GIMBAL_RATE 2.5f
#define ORB_WHEEL_TAU_MAX 25.0f
#define ORB_WHEEL_H_MAX   18.0f
#define ORB_RCS_TORQUE_PY 180.0f
#define ORB_RCS_TORQUE_R  120.0f
#define ORB_RCS_FORCE_TR  250.0f
#define ORB_RCS_MDOT      0.035f
#define ORB_SHIP_RADIUS   2.2f

static float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static OrbVec3 v3_add(OrbVec3 a, OrbVec3 b) { return (OrbVec3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static OrbVec3 v3_sub(OrbVec3 a, OrbVec3 b) { return (OrbVec3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static OrbVec3 v3_scale(OrbVec3 a, float s) { return (OrbVec3){a.x * s, a.y * s, a.z * s}; }
static float   v3_dot(OrbVec3 a, OrbVec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static OrbVec3 v3_cross(OrbVec3 a, OrbVec3 b) {
    return (OrbVec3){
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}
static float v3_norm(OrbVec3 a) { return sqrtf(v3_dot(a, a)); }

static OrbQuat q_norm(OrbQuat q) {
    float n = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (n < 1e-8f) return (OrbQuat){0.0f, 0.0f, 0.0f, 1.0f};
    float inv = 1.0f / n;
    return (OrbQuat){q.x * inv, q.y * inv, q.z * inv, q.w * inv};
}

static OrbVec3 q_rot(OrbQuat q, OrbVec3 v) {
    OrbVec3 qv = {q.x, q.y, q.z};
    OrbVec3 t = v3_scale(v3_cross(qv, v), 2.0f);
    return v3_add(v, v3_add(v3_scale(t, q.w), v3_cross(qv, t)));
}

static OrbVec3 q_rot_inv(OrbQuat q, OrbVec3 v) {
    OrbQuat qi = {-q.x, -q.y, -q.z, q.w};
    return q_rot(qi, v);
}

static OrbQuat q_from_axis_angle(OrbVec3 axis, float rad) {
    float half = 0.5f * rad;
    float s = sinf(half);
    float c = cosf(half);
    float n = v3_norm(axis);
    if (n < 1e-8f) return (OrbQuat){0.0f, 0.0f, 0.0f, 1.0f};
    float inv = s / n;
    return (OrbQuat){axis.x * inv, axis.y * inv, axis.z * inv, c};
}

static OrbVec3 compute_inertia(float fuel_kg) {
    float f = clampf(fuel_kg / ORB_FUEL_MAX, 0.0f, 1.0f);
    return (OrbVec3){
        95.0f  + 45.0f * f,
        140.0f + 75.0f * f,
        155.0f + 85.0f * f
    };
}

void orbital_update_arena(OrbArena* arena, float t_s) {
    for (uint32_t i = 0; i < arena->body_count && i < ORB_MAX_BODIES; ++i) {
        OrbGravityBody* b = &arena->bodies[i];
        if (b->orbit_radius > 0.0f && b->orbit_omega != 0.0f) {
            float ang = b->orbit_phase0 + b->orbit_omega * t_s;
            float c = cosf(ang);
            float s = sinf(ang);
            b->pos = (OrbVec3){b->orbit_radius * c, b->orbit_radius * s, 0.0f};
            b->vel = (OrbVec3){-b->orbit_radius * b->orbit_omega * s, b->orbit_radius * b->orbit_omega * c, 0.0f};
        }
    }
    for (uint32_t i = 0; i < arena->gate_count && i < ORB_MAX_GATES; ++i) {
        OrbRingGate* g = &arena->gates[i];
        if ((g->gate_flags & ORB_GATE_MOVING) && g->orbit_radius > 0.0f) {
            float ang = g->orbit_phase0 + g->orbit_omega * t_s;
            g->pos = (OrbVec3){g->orbit_radius * cosf(ang), g->orbit_radius * sinf(ang), g->pos.z};
        }
    }
}

void orbital_eval_gravity(
    OrbVec3 pos,
    OrbQuat quat,
    OrbVec3 inertia_diag,
    const OrbGravityBody* bodies,
    uint32_t body_count,
    OrbVec3* accel_out,
    OrbVec3* tau_gg_body_out
) {
    OrbVec3 a = {0.0f, 0.0f, 0.0f};
    OrbVec3 tau_gg = {0.0f, 0.0f, 0.0f};

    for (uint32_t i = 0; i < body_count && i < ORB_MAX_BODIES; ++i) {
        const OrbGravityBody* b = &bodies[i];
        OrbVec3 r = v3_sub(pos, b->pos);
        float r2 = v3_dot(r, r);
        float eps = b->radius * 0.25f + 1.0f;
        float r2_soft = r2 + eps * eps;
        float r_dist = sqrtf(r2_soft);
        float inv_r3 = 1.0f / (r2_soft * r_dist);

        // Point-mass gravity
        a = v3_add(a, v3_scale(r, -b->mu * inv_r3));

        // J2 oblateness perturbation (equatorial plane = XY)
        if (b->j2 > 0.0f) {
            float z2_r2 = (r.z * r.z) / r2_soft;
            float re2_r2 = (b->radius * b->radius) / r2_soft;
            float factor = 1.5f * b->j2 * b->mu * re2_r2 * inv_r3;
            float xy_scale = 1.0f - 5.0f * z2_r2;
            float z_scale  = 3.0f - 5.0f * z2_r2;
            a.x -= factor * r.x * xy_scale;
            a.y -= factor * r.y * xy_scale;
            a.z -= factor * r.z * z_scale;
        }

        // Gravity-gradient torque in body frame: 3*mu/r^3 * (r_hat x I*r_hat)
        if (tau_gg_body_out) {
            OrbVec3 r_body = q_rot_inv(quat, r);
            float r_b_norm = v3_norm(r_body);
            if (r_b_norm > 1e-4f) {
                OrbVec3 r_hat = v3_scale(r_body, 1.0f / r_b_norm);
                OrbVec3 Ir = {
                    inertia_diag.x * r_hat.x,
                    inertia_diag.y * r_hat.y,
                    inertia_diag.z * r_hat.z
                };
                OrbVec3 cross_term = v3_cross(r_hat, Ir);
                tau_gg = v3_add(tau_gg, v3_scale(cross_term, 3.0f * b->mu * inv_r3));
            }
        }
    }

    if (accel_out) *accel_out = a;
    if (tau_gg_body_out) *tau_gg_body_out = tau_gg;
}

typedef struct OrbDeriv {
    OrbVec3 dp;
    OrbVec3 dv;
    OrbQuat dq;
    OrbVec3 domega;
    OrbVec3 dh_wheel;
    float   dthrottle;
    float   dgimbal[2];
    float   dfuel;
} OrbDeriv;

static OrbDeriv eval_deriv(
    const OrbShipState* s,
    const OrbCmd* cmd,
    const OrbGravityBody* bodies,
    uint32_t body_count
) {
    OrbDeriv d;
    memset(&d, 0, sizeof(d));

    float fuel = s->fuel_kg > 0.0f ? s->fuel_kg : 0.0f;
    float mass = ORB_DRY_MASS + fuel;
    OrbVec3 I_diag = compute_inertia(fuel);
    OrbQuat q = q_norm(s->quat);

    // Attitude kinematics: dq/dt = 0.5 * q * (0, omega)
    d.dq.x = 0.5f * ( q.w * s->omega.x + q.y * s->omega.z - q.z * s->omega.y);
    d.dq.y = 0.5f * ( q.w * s->omega.y - q.x * s->omega.z + q.z * s->omega.x);
    d.dq.z = 0.5f * ( q.w * s->omega.z + q.x * s->omega.y - q.y * s->omega.x);
    d.dq.w = 0.5f * (-q.x * s->omega.x - q.y * s->omega.y - q.z * s->omega.z);

    // Actuator spooling & gimbal rate limits
    float thr_cmd = fuel > 0.0f ? clampf(cmd->main_throttle, 0.0f, 1.0f) : 0.0f;
    d.dthrottle = (thr_cmd - s->throttle_act) / ORB_TAU_SPOOL;
    for (int i = 0; i < 2; ++i) {
        float g_des = clampf(cmd->gimbal_des[i], -ORB_GIMBAL_MAX, ORB_GIMBAL_MAX);
        d.dgimbal[i] = clampf((g_des - s->gimbal[i]) * 15.0f, -ORB_GIMBAL_RATE, ORB_GIMBAL_RATE);
    }

    // Main engine force in body frame (nozzle at -1.8m along body X)
    float f_main = (fuel > 0.0f) ? (s->throttle_act * ORB_F_MAIN) : 0.0f;
    float gp = s->gimbal[0];
    float gy = s->gimbal[1];
    OrbVec3 f_main_body = {
        f_main * cosf(gp) * cosf(gy),
        f_main * sinf(gy),
        f_main * sinf(gp) * cosf(gy)
    };
    OrbVec3 r_nozzle = {-1.8f, 0.0f, 0.0f};
    OrbVec3 tau_main = v3_cross(r_nozzle, f_main_body);

    // Quantized 12-bit RCS with fault mask
    uint16_t rcs = (fuel > 0.0f) ? (uint16_t)(cmd->rcs_bits & (~s->rcs_fault_mask) & 0x0FFFu) : 0u;
    OrbVec3 f_rcs_body = {0.0f, 0.0f, 0.0f};
    OrbVec3 tau_rcs_body = {0.0f, 0.0f, 0.0f};
    float rcs_active_count = 0.0f;

    if (rcs & (1u << 0)) { tau_rcs_body.z += ORB_RCS_TORQUE_PY; rcs_active_count += 1.0f; }
    if (rcs & (1u << 1)) { tau_rcs_body.z -= ORB_RCS_TORQUE_PY; rcs_active_count += 1.0f; }
    if (rcs & (1u << 2)) { tau_rcs_body.y += ORB_RCS_TORQUE_PY; rcs_active_count += 1.0f; }
    if (rcs & (1u << 3)) { tau_rcs_body.y -= ORB_RCS_TORQUE_PY; rcs_active_count += 1.0f; }
    if (rcs & (1u << 4)) { tau_rcs_body.x += ORB_RCS_TORQUE_R;  rcs_active_count += 1.0f; }
    if (rcs & (1u << 5)) { tau_rcs_body.x -= ORB_RCS_TORQUE_R;  rcs_active_count += 1.0f; }
    if (rcs & (1u << 6)) { f_rcs_body.x   += ORB_RCS_FORCE_TR;  rcs_active_count += 1.0f; }
    if (rcs & (1u << 7)) { f_rcs_body.x   -= ORB_RCS_FORCE_TR;  rcs_active_count += 1.0f; }
    if (rcs & (1u << 8)) { f_rcs_body.y   += ORB_RCS_FORCE_TR;  rcs_active_count += 1.0f; }
    if (rcs & (1u << 9)) { f_rcs_body.y   -= ORB_RCS_FORCE_TR;  rcs_active_count += 1.0f; }
    if (rcs & (1u << 10)){ f_rcs_body.z   += ORB_RCS_FORCE_TR;  rcs_active_count += 1.0f; }
    if (rcs & (1u << 11)){ f_rcs_body.z   -= ORB_RCS_FORCE_TR;  rcs_active_count += 1.0f; }

    // 3-Axis Reaction Wheels with momentum saturation
    float wt[3] = {
        clampf(cmd->wheel_torque.x, -ORB_WHEEL_TAU_MAX, ORB_WHEEL_TAU_MAX),
        clampf(cmd->wheel_torque.y, -ORB_WHEEL_TAU_MAX, ORB_WHEEL_TAU_MAX),
        clampf(cmd->wheel_torque.z, -ORB_WHEEL_TAU_MAX, ORB_WHEEL_TAU_MAX)
    };
    float wh[3] = {s->wheel_h.x, s->wheel_h.y, s->wheel_h.z};
    for (int i = 0; i < 3; ++i) {
        if ((wh[i] >=  ORB_WHEEL_H_MAX && wt[i] > 0.0f) ||
            (wh[i] <= -ORB_WHEEL_H_MAX && wt[i] < 0.0f)) {
            wt[i] = 0.0f;
        }
    }
    d.dh_wheel = (OrbVec3){wt[0], wt[1], wt[2]};

    // Multi-body + J2 gravity & gravity-gradient torque
    OrbVec3 a_grav, tau_gg;
    orbital_eval_gravity(s->pos, q, I_diag, bodies, body_count, &a_grav, &tau_gg);

    OrbVec3 f_total_world = q_rot(q, v3_add(f_main_body, f_rcs_body));
    d.dp = s->vel;
    d.dv = v3_add(a_grav, v3_scale(f_total_world, 1.0f / mass));

    // Euler's rigid-body equation with reaction wheel momentum coupling:
    // I * domega + omega x (I * omega + h_w) = tau_ext - tau_wheel
    OrbVec3 Iw = {I_diag.x * s->omega.x, I_diag.y * s->omega.y, I_diag.z * s->omega.z};
    OrbVec3 H_total = v3_add(Iw, s->wheel_h);
    OrbVec3 gyro = v3_cross(s->omega, H_total);
    OrbVec3 tau_ext = v3_add(v3_add(tau_main, tau_rcs_body), tau_gg);
    OrbVec3 tau_net = v3_sub(v3_sub(tau_ext, d.dh_wheel), gyro);

    d.domega = (OrbVec3){
        tau_net.x / I_diag.x,
        tau_net.y / I_diag.y,
        tau_net.z / I_diag.z
    };

    d.dfuel = -(f_main / ORB_ISP_G0 + rcs_active_count * ORB_RCS_MDOT);
    return d;
}

static void apply_deriv(OrbShipState* dst, const OrbShipState* base, const OrbDeriv* d, float h) {
    *dst = *base;
    dst->pos = v3_add(base->pos, v3_scale(d->dp, h));
    dst->vel = v3_add(base->vel, v3_scale(d->dv, h));
    dst->quat = q_norm((OrbQuat){
        base->quat.x + d->dq.x * h,
        base->quat.y + d->dq.y * h,
        base->quat.z + d->dq.z * h,
        base->quat.w + d->dq.w * h
    });
    dst->omega = v3_add(base->omega, v3_scale(d->domega, h));
    dst->wheel_h = (OrbVec3){
        clampf(base->wheel_h.x + d->dh_wheel.x * h, -ORB_WHEEL_H_MAX, ORB_WHEEL_H_MAX),
        clampf(base->wheel_h.y + d->dh_wheel.y * h, -ORB_WHEEL_H_MAX, ORB_WHEEL_H_MAX),
        clampf(base->wheel_h.z + d->dh_wheel.z * h, -ORB_WHEEL_H_MAX, ORB_WHEEL_H_MAX)
    };
    dst->throttle_act = clampf(base->throttle_act + d->dthrottle * h, 0.0f, 1.0f);
    dst->gimbal[0] = clampf(base->gimbal[0] + d->dgimbal[0] * h, -ORB_GIMBAL_MAX, ORB_GIMBAL_MAX);
    dst->gimbal[1] = clampf(base->gimbal[1] + d->dgimbal[1] * h, -ORB_GIMBAL_MAX, ORB_GIMBAL_MAX);
    dst->fuel_kg = clampf(base->fuel_kg + d->dfuel * h, 0.0f, ORB_FUEL_MAX);
}

void orbital_step_rk4(
    OrbShipState* ship,
    const OrbCmd* cmd,
    OrbArena* arena,
    float t_s,
    float dt
) {
    if (ship->crashed) return;

    orbital_update_arena(arena, t_s);
    OrbVec3 prev_pos = ship->pos;

    OrbShipState s1, s2, s3;
    OrbDeriv k1 = eval_deriv(ship, cmd, arena->bodies, arena->body_count);
    apply_deriv(&s1, ship, &k1, 0.5f * dt);
    OrbDeriv k2 = eval_deriv(&s1, cmd, arena->bodies, arena->body_count);
    apply_deriv(&s2, ship, &k2, 0.5f * dt);
    OrbDeriv k3 = eval_deriv(&s2, cmd, arena->bodies, arena->body_count);
    apply_deriv(&s3, ship, &k3, dt);
    OrbDeriv k4 = eval_deriv(&s3, cmd, arena->bodies, arena->body_count);

    OrbDeriv k_avg;
    float w6 = 1.0f / 6.0f;
    k_avg.dp       = v3_scale(v3_add(v3_add(k1.dp, v3_scale(k2.dp, 2.0f)), v3_add(v3_scale(k3.dp, 2.0f), k4.dp)), w6);
    k_avg.dv       = v3_scale(v3_add(v3_add(k1.dv, v3_scale(k2.dv, 2.0f)), v3_add(v3_scale(k3.dv, 2.0f), k4.dv)), w6);
    k_avg.domega   = v3_scale(v3_add(v3_add(k1.domega, v3_scale(k2.domega, 2.0f)), v3_add(v3_scale(k3.domega, 2.0f), k4.domega)), w6);
    k_avg.dh_wheel = v3_scale(v3_add(v3_add(k1.dh_wheel, v3_scale(k2.dh_wheel, 2.0f)), v3_add(v3_scale(k3.dh_wheel, 2.0f), k4.dh_wheel)), w6);
    k_avg.dq = (OrbQuat){
        (k1.dq.x + 2.0f * k2.dq.x + 2.0f * k3.dq.x + k4.dq.x) * w6,
        (k1.dq.y + 2.0f * k2.dq.y + 2.0f * k3.dq.y + k4.dq.y) * w6,
        (k1.dq.z + 2.0f * k2.dq.z + 2.0f * k3.dq.z + k4.dq.z) * w6,
        (k1.dq.w + 2.0f * k2.dq.w + 2.0f * k3.dq.w + k4.dq.w) * w6
    };
    k_avg.dthrottle  = (k1.dthrottle  + 2.0f * k2.dthrottle  + 2.0f * k3.dthrottle  + k4.dthrottle)  * w6;
    k_avg.dgimbal[0] = (k1.dgimbal[0] + 2.0f * k2.dgimbal[0] + 2.0f * k3.dgimbal[0] + k4.dgimbal[0]) * w6;
    k_avg.dgimbal[1] = (k1.dgimbal[1] + 2.0f * k2.dgimbal[1] + 2.0f * k3.dgimbal[1] + k4.dgimbal[1]) * w6;
    k_avg.dfuel      = (k1.dfuel      + 2.0f * k2.dfuel      + 2.0f * k3.dfuel      + k4.dfuel)      * w6;

    OrbShipState base = *ship;
    apply_deriv(ship, &base, &k_avg, dt);

    // Update thermal load
    float heat_gen = ship->throttle_act * 0.08f * dt;
    ship->thermal = clampf(ship->thermal + heat_gen - 0.02f * dt, 0.0f, 1.0f);

    // Body collision checks
    for (uint32_t i = 0; i < arena->body_count && i < ORB_MAX_BODIES; ++i) {
        const OrbGravityBody* b = &arena->bodies[i];
        float d_body = v3_norm(v3_sub(ship->pos, b->pos));
        if (d_body < (b->radius + ORB_SHIP_RADIUS)) {
            ship->crashed = 1;
            ship->score -= 50.0f;
            return;
        }
    }

    // Ring gate crossing check
    if (ship->next_gate_idx < arena->gate_count) {
        const OrbRingGate* g = &arena->gates[ship->next_gate_idx];
        OrbVec3 g_normal = q_rot(g->quat, (OrbVec3){0.0f, 0.0f, 1.0f});
        float d0 = v3_dot(v3_sub(prev_pos, g->pos), g_normal);
        float d1 = v3_dot(v3_sub(ship->pos, g->pos), g_normal);

        if ((d0 <= 0.0f && d1 > 0.0f) || (d0 >= 0.0f && d1 < 0.0f)) {
            float denom = fabsf(d1 - d0) + 1e-6f;
            float alpha = clampf(fabsf(d0) / denom, 0.0f, 1.0f);
            OrbVec3 cross_pt = v3_add(prev_pos, v3_scale(v3_sub(ship->pos, prev_pos), alpha));
            float radial = v3_norm(v3_sub(cross_pt, g->pos));
            if (radial <= g->radius) {
                float bonus = 100.0f;
                // Check retro-flip requirement (nose pointing >= 90 deg off velocity)
                if (g->gate_flags & ORB_GATE_RETRO_FLIP) {
                    OrbVec3 nose = q_rot(ship->quat, (OrbVec3){1.0f, 0.0f, 0.0f});
                    float vnorm = v3_norm(ship->vel);
                    if (vnorm > 1.0f && v3_dot(nose, v3_scale(ship->vel, 1.0f / vnorm)) <= 0.0f) {
                        bonus += 75.0f;
                    }
                }
                ship->score += bonus;
                ship->gates_cleared += 1;
                ship->next_gate_idx += 1;
            }
        }
    }
}

void orbital_init_binary_slalom(OrbShipState* ship_out, OrbArena* arena_out) {
    memset(ship_out, 0, sizeof(*ship_out));
    memset(arena_out, 0, sizeof(*arena_out));

    // Ship starts on outer approach toward Gate 0
    ship_out->pos = (OrbVec3){-140.0f, -40.0f, 15.0f};
    ship_out->vel = (OrbVec3){24.0f, 6.0f, -1.5f};
    ship_out->quat = (OrbQuat){0.0f, 0.0f, 0.0f, 1.0f};
    ship_out->fuel_kg = ORB_FUEL_MAX;

    // 3 Gravity bodies: Binary asteroids + central oblate planetoid offset in Z
    // Tuned so surface gravity (~20-26 m/s^2) matches ship max thrust (22.5 m/s^2) for true slingshot control
    arena_out->body_count = 3;
    arena_out->bodies[0] = (OrbGravityBody){
        .pos = {55.0f, 0.0f, 0.0f}, .mu = 14000.0f, .j2 = 0.0f, .radius = 16.0f,
        .orbit_radius = 55.0f, .orbit_omega = 0.14f, .orbit_phase0 = 0.0f
    };
    arena_out->bodies[1] = (OrbGravityBody){
        .pos = {-55.0f, 0.0f, 0.0f}, .mu = 14000.0f, .j2 = 0.0f, .radius = 16.0f,
        .orbit_radius = 55.0f, .orbit_omega = 0.14f, .orbit_phase0 = ORB_PI
    };
    arena_out->bodies[2] = (OrbGravityBody){
        .pos = {0.0f, 120.0f, -35.0f}, .mu = 30000.0f, .j2 = 0.045f, .radius = 24.0f,
        .orbit_radius = 0.0f, .orbit_omega = 0.0f, .orbit_phase0 = 0.0f
    };

    // 8 Acrobatic Ring Gates weaving around the binary asteroids
    arena_out->gate_count = 8;
    const OrbVec3 gate_pts[8] = {
        {-90.0f, -20.0f, 10.0f},
        {-30.0f,  25.0f,  5.0f},
        { 15.0f,  55.0f, -8.0f},
        { 70.0f,  35.0f, -15.0f},
        { 90.0f, -25.0f,  0.0f},
        { 35.0f, -65.0f, 12.0f},
        {-25.0f, -55.0f,  8.0f},
        {-75.0f,   5.0f,  0.0f}
    };
    for (uint32_t i = 0; i < 8; ++i) {
        OrbVec3 next_pt = gate_pts[(i + 1) % 8];
        OrbVec3 dir = v3_sub(next_pt, gate_pts[i]);
        float dn = v3_norm(dir);
        if (dn > 1e-4f) dir = v3_scale(dir, 1.0f / dn);
        // Align ring +Z normal roughly along course direction
        OrbVec3 z_axis = {0.0f, 0.0f, 1.0f};
        OrbVec3 rot_ax = v3_cross(z_axis, dir);
        float dot_z = clampf(v3_dot(z_axis, dir), -1.0f, 1.0f);
        OrbQuat gq = (v3_norm(rot_ax) > 1e-4f)
            ? q_from_axis_angle(rot_ax, acosf(dot_z))
            : (OrbQuat){0.0f, 0.0f, 0.0f, 1.0f};

        uint32_t flags = 0u;
        if (i == 2 || i == 6) flags |= ORB_GATE_BANK_ALIGNED;
        if (i == 4)           flags |= ORB_GATE_RETRO_FLIP;

        arena_out->gates[i] = (OrbRingGate){
            .pos = gate_pts[i],
            .quat = q_norm(gq),
            .radius = 12.0f,
            .req_bank_rad = (i == 2) ? 0.8f : -0.8f,
            .gate_flags = flags
        };
    }
    orbital_update_arena(arena_out, 0.0f);
}
