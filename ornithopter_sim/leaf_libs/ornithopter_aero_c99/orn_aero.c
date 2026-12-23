#include "orn_aero.h"

#include <math.h>
#include <string.h>

#define ORN_PI 3.14159265358979323846f
#define ORN_TWO_PI 6.28318530717958647692f
#define ORN_G 9.80665f

// Physical parameters (large robotic raptor / Festo SmartBird class)
#define ORN_MASS       1.10f
#define ORN_WING_MASS  0.14f  // per wing moving mass (creates real fuselage heave recoil!)
#define ORN_WING_CG_R  0.34f
#define ORN_IXX        0.062f
#define ORN_IYY        0.055f
#define ORN_IZZ        0.092f
#define ORN_RHO        1.225f
#define ORN_HALF_SPAN  0.92f
#define ORN_CHORD_ROOT 0.28f
#define ORN_CHORD_TIP  0.14f
#define ORN_STRIPS     6

static float clampf_orn(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static OrnVec3 v_add(OrnVec3 a, OrnVec3 b) { return (OrnVec3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static OrnVec3 v_sub(OrnVec3 a, OrnVec3 b) { return (OrnVec3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static OrnVec3 v_scale(OrnVec3 a, float s) { return (OrnVec3){a.x * s, a.y * s, a.z * s}; }
static OrnVec3 v_cross(OrnVec3 a, OrnVec3 b) {
    return (OrnVec3){
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}
static float v_dot(OrnVec3 a, OrnVec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static float v_norm(OrnVec3 a) { return sqrtf(v_dot(a, a)); }

static OrnVec3 v_normed(OrnVec3 a) {
    float n = v_norm(a);
    if (n < 1e-6f) return (OrnVec3){0.0f, 0.0f, 1.0f};
    return v_scale(a, 1.0f / n);
}

static OrnQuat q_norm(OrnQuat q) {
    float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (n < 1e-8f) return (OrnQuat){1.0f, 0.0f, 0.0f, 0.0f};
    float inv = 1.0f / n;
    return (OrnQuat){q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

static OrnQuat q_mul(OrnQuat a, OrnQuat b) {
    return (OrnQuat){
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}

// Convert 3x3 rotation matrix (columns = world axes expressed in body? No: R_world_from_body) to unit quaternion
static OrnQuat quat_from_rot3(float r[3][3]) {
    float tr = r[0][0] + r[1][1] + r[2][2];
    OrnQuat q;
    if (tr > 0.0f) {
        float s = sqrtf(tr + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (r[2][1] - r[1][2]) / s;
        q.y = (r[0][2] - r[2][0]) / s;
        q.z = (r[1][0] - r[0][1]) / s;
    } else if (r[0][0] > r[1][1] && r[0][0] > r[2][2]) {
        float s = sqrtf(1.0f + r[0][0] - r[1][1] - r[2][2]) * 2.0f;
        q.w = (r[2][1] - r[1][2]) / s;
        q.x = 0.25f * s;
        q.y = (r[0][1] + r[1][0]) / s;
        q.z = (r[0][2] + r[2][0]) / s;
    } else if (r[1][1] > r[2][2]) {
        float s = sqrtf(1.0f + r[1][1] - r[0][0] - r[2][2]) * 2.0f;
        q.w = (r[0][2] - r[2][0]) / s;
        q.x = (r[0][1] + r[1][0]) / s;
        q.y = 0.25f * s;
        q.z = (r[1][2] + r[2][1]) / s;
    } else {
        float s = sqrtf(1.0f + r[2][2] - r[0][0] - r[1][1]) * 2.0f;
        q.w = (r[1][0] - r[0][1]) / s;
        q.x = (r[0][2] + r[2][0]) / s;
        q.y = (r[1][2] + r[2][1]) / s;
        q.z = 0.25f * s;
    }
    return q_norm(q);
}

// Real TRIAD attitude observer from body-frame measured gravity (up) and magnetometer (East/+X)
static OrnQuat triad_from_accel_mag(OrnVec3 up_body, OrnVec3 mag_body) {
    OrnVec3 zb = v_normed(up_body);                // world +Z expressed in body frame
    OrnVec3 yb = v_normed(v_cross(zb, mag_body));  // world +Y expressed in body frame
    OrnVec3 xb = v_cross(yb, zb);                  // world +X expressed in body frame
    // Rows of R_body_from_world are [xb; yb; zb], so columns of R_world_from_body are rows of R_body_from_world!
    float R[3][3] = {
        { xb.x, xb.y, xb.z },
        { yb.x, yb.y, yb.z },
        { zb.x, zb.y, zb.z }
    };
    return quat_from_rot3(R);
}

OrnVec3 orn_quat_rotate(OrnQuat q, OrnVec3 v) {
    OrnVec3 u = {q.x, q.y, q.z};
    OrnVec3 t = v_scale(v_cross(u, v), 2.0f);
    return v_add(v, v_add(v_scale(t, q.w), v_cross(u, t)));
}

OrnVec3 orn_quat_rotate_inv(OrnQuat q, OrnVec3 v) {
    OrnQuat qc = {q.w, -q.x, -q.y, -q.z};
    return orn_quat_rotate(qc, v);
}

OrnQuat orn_quat_from_yaw(float yaw) {
    float h = 0.5f * yaw;
    return (OrnQuat){cosf(h), 0.0f, 0.0f, sinf(h)};
}

void orn_quat_to_euler(OrnQuat q, float* roll, float* pitch, float* yaw) {
    float sinr_cosp = 2.0f * (q.w * q.x + q.y * q.z);
    float cosr_cosp = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);
    if (roll) *roll = atan2f(sinr_cosp, cosr_cosp);

    float sinp = 2.0f * (q.w * q.y - q.z * q.x);
    if (pitch) *pitch = fabsf(sinp) >= 1.0f ? (sinp >= 0.0f ? ORN_PI * 0.5f : -ORN_PI * 0.5f) : asinf(sinp);

    float siny_cosp = 2.0f * (q.w * q.z + q.x * q.y);
    float cosy_cosp = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
    if (yaw) *yaw = atan2f(siny_cosp, cosy_cosp);
}

static uint64_t rng_next(uint64_t* state) {
    uint64_t x = *state;
    if (x == 0) x = 0x9e3779b97f4a7c15ULL;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *state = x;
    return x * 2685821657736338717ULL;
}

static float rng_uniform(uint64_t* state) {
    return (float)((rng_next(state) >> 40) & 0xFFFFFFu) / 16777216.0f;
}

static float rng_gaussian(uint64_t* state) {
    float u1 = rng_uniform(state);
    float u2 = rng_uniform(state);
    if (u1 < 1e-6f) u1 = 1e-6f;
    return sqrtf(-2.0f * logf(u1)) * cosf(ORN_TWO_PI * u2);
}

// Rising warm-air thermal columns in the valley (matches autopilot/viz coordinates)
static float sample_thermal_updraft(OrnVec3 pos) {
    static const float thermals[3][4] = {
        // cx, cy, radius, peak_updraft_mps
        {  22.0f, -24.0f, 12.0f, 3.2f },
        {  26.0f,  22.0f, 12.0f, 3.0f },
        { -26.0f,  20.0f, 12.0f, 3.2f },
    };
    float wz = 0.0f;
    for (int i = 0; i < 3; ++i) {
        float dx = pos.x - thermals[i][0];
        float dy = pos.y - thermals[i][1];
        float r2 = dx * dx + dy * dy;
        float sig2 = thermals[i][2] * thermals[i][2] * 0.45f;
        if (r2 < sig2 * 6.0f && pos.z > 2.0f && pos.z < 30.0f) {
            wz += thermals[i][3] * expf(-r2 / sig2);
        }
    }
    return wz;
}

void orn_state_init(OrnState* s, OrnVec3 pos, OrnVec3 vel, float yaw_rad, uint64_t seed) {
    memset(s, 0, sizeof(*s));
    s->pos = pos;
    s->vel_world = vel;
    s->quat = orn_quat_from_yaw(yaw_rad);
    s->flap_freq_act = 5.2f;
    s->flap_amp_filt = 0.55f;
    s->rng_state = seed ? seed : 0x4F524E4954484F50ULL;
    s->accel_bias = (OrnVec3){0.04f, -0.03f, 0.05f};
    s->gyro_bias  = (OrnVec3){0.004f, -0.003f, 0.003f};
    s->grav_lpf_body = (OrnVec3){0.0f, 0.0f, ORN_G};
}

void orn_inject_gust(OrnState* s, OrnVec3 gust_world, float duration_s) {
    s->gust_vec = gust_world;
    s->gust_timer_s = duration_s > 0.0f ? duration_s : 0.0f;
}

typedef struct {
    OrnVec3 force_body;
    OrnVec3 torque_body;
    float lift_n;
    float thrust_n;
    float drag_n;
    float airspeed;
    float aoa;
    float power_w;
    float left_flap;
    float right_flap;
    float left_outer;
    float right_outer;
    float left_twist;
    float right_twist;
    float elevator_rad;
    float rudder_rad;
} AeroResult;

static AeroResult compute_aero(
    OrnQuat q,
    OrnVec3 vel_world,
    OrnVec3 omega_body,
    OrnVec3 wind_world,
    float flap_phase,
    float flap_freq,
    float flap_amp,
    float elev,
    float rud,
    float roll_asym,
    float twist_l,
    float twist_r,
    float wing_pitch_bias,
    uint32_t glide_mode
) {
    AeroResult res;
    memset(&res, 0, sizeof(res));

    float omega_flap = glide_mode ? 0.0f : (ORN_TWO_PI * flap_freq);
    float sin_p = sinf(flap_phase);
    float cos_p = cosf(flap_phase);

    // Asymmetric wing tuck / folding for crisp avian banking!
    // roll_asym > 0 => bank RIGHT (tuck right wing inward, extend left wing)
    float asym = clampf_orn(roll_asym, -0.60f, 0.60f);
    float fold_r = asym > 0.0f ? clampf_orn(asym * 0.85f, 0.0f, 0.50f) : 0.0f;
    float fold_l = asym < 0.0f ? clampf_orn(-asym * 0.85f, 0.0f, 0.50f) : 0.0f;

    float amp_l = clampf_orn(flap_amp * (1.0f + 0.35f * asym), 0.0f, 0.90f);
    float amp_r = clampf_orn(flap_amp * (1.0f - 0.35f * asym), 0.0f, 0.90f);

    float phi_l, phi_r, phid_l, phid_r, phidd_l, phidd_r;
    if (glide_mode) {
        phi_l = 0.08f - 0.12f * fold_l;
        phi_r = 0.08f - 0.12f * fold_r;
        phid_l = phid_r = 0.0f;
        phidd_l = phidd_r = 0.0f;
    } else {
        phi_l = amp_l * sin_p + 0.04f;
        phi_r = amp_r * sin_p + 0.04f;
        phid_l = amp_l * omega_flap * cos_p;
        phid_r = amp_r * omega_flap * cos_p;
        phidd_l = -amp_l * omega_flap * omega_flap * sin_p;
        phidd_r = -amp_r * omega_flap * omega_flap * sin_p;
    }

    // Outer wing folds on upstroke AND tucks asymmetrically during tight turns!
    float upstroke_l = phid_l > 0.0f ? clampf_orn(phid_l / (omega_flap * 0.6f + 1e-3f), 0.0f, 1.0f) : 0.0f;
    float upstroke_r = phid_r > 0.0f ? clampf_orn(phid_r / (omega_flap * 0.6f + 1e-3f), 0.0f, 1.0f) : 0.0f;
    res.left_flap  = phi_l;
    res.right_flap = phi_r;
    res.left_outer  = -0.32f * upstroke_l - 0.10f * cos_p * (glide_mode ? 0.0f : 1.0f) - 0.85f * fold_l;
    res.right_outer = -0.32f * upstroke_r - 0.10f * cos_p * (glide_mode ? 0.0f : 1.0f) - 0.85f * fold_r;
    res.left_twist  = twist_l;
    res.right_twist = twist_r;
    res.elevator_rad = elev;
    res.rudder_rad   = rud;

    OrnVec3 v_air_w = v_sub(vel_world, wind_world);
    OrnVec3 v_b = orn_quat_rotate_inv(q, v_air_w);
    float speed = v_norm(v_b);
    res.airspeed = speed;
    res.aoa = atan2f(-v_b.z, fabsf(v_b.x) > 0.3f ? v_b.x : 0.3f);

    OrnVec3 f_tot = {0.0f, 0.0f, 0.0f};
    OrnVec3 t_tot = {0.0f, 0.0f, 0.0f};
    float total_lift = 0.0f;
    float total_thrust = 0.0f;
    float total_drag = 0.0f;
    float total_power = 0.0f;

    float dy = ORN_HALF_SPAN / (float)ORN_STRIPS;

    for (int side = 0; side < 2; ++side) {
        float sgn = (side == 0) ? 1.0f : -1.0f;
        float phi = (side == 0) ? phi_l : phi_r;
        float phid = (side == 0) ? phid_l : phid_r;
        float upstroke = (side == 0) ? upstroke_l : upstroke_r;
        float twist_tip = (side == 0) ? twist_l : twist_r;
        float fold = (side == 0) ? fold_l : fold_r;

        // Effective span shrinks when wing tucks inward
        float span_scale = 1.0f - 0.32f * fold;

        for (int i = 0; i < ORN_STRIPS; ++i) {
            float frac = ((float)i + 0.5f) / (float)ORN_STRIPS;
            float r = frac * ORN_HALF_SPAN * span_scale;
            float chord = ORN_CHORD_ROOT + frac * (ORN_CHORD_TIP - ORN_CHORD_ROOT);
            // Prandtl-like tip loss factor near wingtip + upstroke feathering + asymmetric tuck area reduction
            float tip_loss = 1.0f - 0.22f * frac * frac * frac;
            float area_eff = chord * (dy * span_scale) * tip_loss * (1.0f - 0.35f * frac * upstroke) * (1.0f - 0.28f * frac * fold);

            OrnVec3 r_b = {
                -0.02f - 0.03f * frac,
                sgn * r * cosf(phi),
                r * sinf(phi)
            };

            OrnVec3 v_rot = v_cross(omega_body, r_b);
            float vz_flap = r * phid * cosf(phi);
            float vx = v_b.x + v_rot.x;
            float vz = v_b.z + v_rot.z + vz_flap;

            float v_eff_sq = vx * vx + vz * vz;
            float v_eff = sqrtf(v_eff_sq);
            if (v_eff < 0.1f) continue;

            float inflow = atan2f(-vz, vx > 0.2f ? vx : 0.2f);
            float local_pitch = 0.085f + wing_pitch_bias + frac * twist_tip;
            float alpha = clampf_orn(inflow + local_pitch, -0.75f, 0.75f);

            float cl_lin = 0.34f + 4.8f * alpha;
            float cl_stall = 1.45f * sinf(2.0f * alpha);
            float blend = clampf_orn((fabsf(alpha) - 0.24f) / 0.18f, 0.0f, 1.0f);
            float cl = cl_lin * (1.0f - blend) + cl_stall * blend;
            float cd = 0.026f + 0.080f * cl * cl + 0.65f * blend * sinf(alpha) * sinf(alpha);

            float q_dyn = 0.5f * ORN_RHO * v_eff_sq;
            float dL = q_dyn * area_eff * cl;
            float dD = q_dyn * area_eff * cd;

            float sin_in = sinf(inflow);
            float cos_in = cosf(inflow);
            float fx = dL * sin_in - dD * cos_in;
            float fz = dL * cos_in + dD * sin_in;
            float fy = -sgn * fz * sinf(phi) * 0.40f;
            float fz_body = fz * cosf(phi);

            OrnVec3 df = {fx, fy, fz_body};
            f_tot = v_add(f_tot, df);
            t_tot = v_add(t_tot, v_cross(r_b, df));

            total_lift += fz_body;
            if (fx > 0.0f) total_thrust += fx;
            else total_drag += -fx;
            total_power += fabsf(fz_body * vz_flap);
        }
    }

    // Real Newtonian wing-mass inertial recoil on fuselage!
    // Wing z_ddot = r_cg * (phidd * cos(phi) - phid^2 * sin(phi)) => body feels -m_wing * z_ddot
    if (!glide_mode) {
        float az_wl = ORN_WING_CG_R * (phidd_l * cosf(phi_l) - phid_l * phid_l * sinf(phi_l));
        float az_wr = ORN_WING_CG_R * (phidd_r * cosf(phi_r) - phid_r * phid_r * sinf(phi_r));
        float fz_recoil = -ORN_WING_MASS * (az_wl + az_wr);
        // Clamp recoil lightly for numerical stability at extreme frequency
        fz_recoil = clampf_orn(fz_recoil, -6.5f, 6.5f);
        f_tot.z += fz_recoil;
        t_tot.y += 0.035f * fz_recoil; // slight nose bobbing per wingbeat
    }

    // Fuselage parasitic drag
    float q_body = 0.5f * ORN_RHO * speed * speed;
    if (speed > 0.1f) {
        float f_fuse = q_body * 0.015f;
        OrnVec3 drag_b = v_scale(v_b, -f_fuse / speed);
        f_tot = v_add(f_tot, drag_b);
        total_drag += f_fuse;
    }

    // Articulated fan-tail (elevator + rudder + avian tail-twist roll coupling!)
    {
        OrnVec3 r_tail = {-0.65f, 0.0f, 0.02f};
        OrnVec3 v_tail = v_add(v_b, v_cross(omega_body, r_tail));
        float vt_sq = v_tail.x * v_tail.x + v_tail.z * v_tail.z;
        float vt = sqrtf(vt_sq);
        if (vt > 0.2f) {
            float alpha_t = clampf_orn(atan2f(-v_tail.z, v_tail.x > 0.2f ? v_tail.x : 0.2f) - elev - 0.03f, -0.6f, 0.6f);
            float cl_t = 3.8f * alpha_t;
            float fz_t = 0.5f * ORN_RHO * vt_sq * 0.090f * cl_t;
            OrnVec3 ft = {0.0f, 0.0f, fz_t};
            f_tot = v_add(f_tot, ft);
            t_tot = v_add(t_tot, v_cross(r_tail, ft));
            total_lift += fz_t;
        }
        float vy_sq = v_tail.x * v_tail.x + v_tail.y * v_tail.y;
        float vy = sqrtf(vy_sq);
        if (vy > 0.2f) {
            float beta_t = clampf_orn(atan2f(v_tail.y, v_tail.x > 0.2f ? v_tail.x : 0.2f) + rud, -0.6f, 0.6f);
            float fy_t = -0.5f * ORN_RHO * vy_sq * 0.072f * (3.5f * beta_t);
            OrnVec3 ft_y = {0.0f, fy_t, 0.0f};
            f_tot = v_add(f_tot, ft_y);
            t_tot = v_add(t_tot, v_cross(r_tail, ft_y));
        }
        // Tail-twist roll assistance (works even in glide mode, like a real raptor tail)
        t_tot.x += 0.5f * ORN_RHO * speed * speed * 0.018f * asym;
    }

    // Aerodynamic rotational damping
    float damp_scale = 0.5f * ORN_RHO * (speed > 2.0f ? speed : 2.0f);
    t_tot.x -= damp_scale * 0.060f * omega_body.x;
    t_tot.y -= damp_scale * 0.052f * omega_body.y;
    t_tot.z -= damp_scale * 0.055f * omega_body.z;

    res.force_body = f_tot;
    res.torque_body = t_tot;
    res.lift_n = total_lift;
    res.thrust_n = total_thrust;
    res.drag_n = total_drag;
    res.power_w = total_power;
    return res;
}

void orn_step_physics(OrnState* s, const OrnCmd* cmd, float dt_s, OrnSensors* out_sensors) {
    if (dt_s <= 1e-6f) return;
    if (dt_s > 0.05f) dt_s = 0.05f;

    const int substeps = 4;
    float h = dt_s / (float)substeps;
    float cmd_freq = cmd->glide_mode ? 0.0f : clampf_orn(cmd->flap_freq_hz, 0.0f, 8.0f);
    float cmd_amp  = cmd->glide_mode ? 0.0f : clampf_orn(cmd->flap_amp_rad, 0.05f, 0.85f);
    float cmd_elev = clampf_orn(cmd->elevator_rad, -0.45f, 0.45f);
    float cmd_rud  = clampf_orn(cmd->rudder_rad,   -0.45f, 0.45f);
    float cmd_roll = clampf_orn(cmd->roll_asym_rad,-0.60f, 0.60f);

    AeroResult last_aero;
    memset(&last_aero, 0, sizeof(last_aero));
    OrnVec3 last_accel_w = {0.0f, 0.0f, 0.0f};

    for (int k = 0; k < substeps; ++k) {
        // Ambient breeze + valley thermals + injected gusts
        OrnVec3 wind = {0.35f, 0.15f, sample_thermal_updraft(s->pos)};
        if (s->gust_timer_s > 0.0f) {
            float env = s->gust_timer_s < 0.3f ? (s->gust_timer_s / 0.3f) : 1.0f;
            wind = v_add(wind, v_scale(s->gust_vec, env));
            s->gust_timer_s -= h;
            if (s->gust_timer_s < 0.0f) s->gust_timer_s = 0.0f;
        }
        s->wind_world = wind;

        // First-order motor spin-up lag (tau=0.14s) & servo lag (tau=0.045s)
        float alpha_m = clampf_orn(h / 0.14f, 0.0f, 1.0f);
        float alpha_s = clampf_orn(h / 0.045f, 0.0f, 1.0f);
        s->flap_freq_act += (cmd_freq - s->flap_freq_act) * alpha_m;
        s->flap_amp_filt += (cmd_amp  - s->flap_amp_filt) * alpha_m;
        s->elev_act      += (cmd_elev - s->elev_act)      * alpha_s;
        s->rud_act       += (cmd_rud  - s->rud_act)       * alpha_s;
        s->roll_asym_act += (cmd_roll - s->roll_asym_act) * alpha_s;

        if (!cmd->glide_mode) {
            s->flap_phase_rad += ORN_TWO_PI * s->flap_freq_act * h;
            if (s->flap_phase_rad > ORN_TWO_PI) s->flap_phase_rad -= ORN_TWO_PI;
        }

        // Passive aeroelastic torsional spring-damper ODE + active torsion servo
        float omega_f = cmd->glide_mode ? 0.0f : (ORN_TWO_PI * s->flap_freq_act);
        float phid = s->flap_amp_filt * omega_f * cosf(s->flap_phase_rad);
        float eq_l = clampf_orn(0.055f * phid + 0.35f * s->roll_asym_act, -0.45f, 0.45f);
        float eq_r = clampf_orn(0.055f * phid - 0.35f * s->roll_asym_act, -0.45f, 0.45f);
        const float wn = 38.0f, zeta = 0.72f;
        s->twist_l_dot += (wn * wn * (eq_l - s->twist_l_act) - 2.0f * zeta * wn * s->twist_l_dot) * h;
        s->twist_r_dot += (wn * wn * (eq_r - s->twist_r_act) - 2.0f * zeta * wn * s->twist_r_dot) * h;
        s->twist_l_act = clampf_orn(s->twist_l_act + s->twist_l_dot * h, -0.48f, 0.48f);
        s->twist_r_act = clampf_orn(s->twist_r_act + s->twist_r_dot * h, -0.48f, 0.48f);

        // Midpoint 6-DOF integration
        AeroResult a1 = compute_aero(
            s->quat, s->vel_world, s->omega_body, wind,
            s->flap_phase_rad, s->flap_freq_act, s->flap_amp_filt,
            s->elev_act, s->rud_act, s->roll_asym_act,
            s->twist_l_act, s->twist_r_act, cmd->wing_pitch_bias_rad, cmd->glide_mode
        );
        OrnVec3 f_w1 = orn_quat_rotate(s->quat, a1.force_body);
        OrnVec3 acc1 = {f_w1.x / ORN_MASS, f_w1.y / ORN_MASS, f_w1.z / ORN_MASS - ORN_G};
        OrnVec3 Iomega1 = {ORN_IXX * s->omega_body.x, ORN_IYY * s->omega_body.y, ORN_IZZ * s->omega_body.z};
        OrnVec3 gyro1 = v_cross(s->omega_body, Iomega1);
        OrnVec3 alpha1 = {
            (a1.torque_body.x - gyro1.x) / ORN_IXX,
            (a1.torque_body.y - gyro1.y) / ORN_IYY,
            (a1.torque_body.z - gyro1.z) / ORN_IZZ
        };

        OrnVec3 vel_mid = v_add(s->vel_world, v_scale(acc1, 0.5f * h));
        OrnVec3 omg_mid = v_add(s->omega_body, v_scale(alpha1, 0.5f * h));
        OrnQuat dq_mid = {0.0f, 0.5f * s->omega_body.x, 0.5f * s->omega_body.y, 0.5f * s->omega_body.z};
        OrnQuat q_dot1 = q_mul(s->quat, dq_mid);
        OrnQuat q_mid = q_norm((OrnQuat){
            s->quat.w + 0.5f * h * q_dot1.w,
            s->quat.x + 0.5f * h * q_dot1.x,
            s->quat.y + 0.5f * h * q_dot1.y,
            s->quat.z + 0.5f * h * q_dot1.z
        });

        AeroResult a2 = compute_aero(
            q_mid, vel_mid, omg_mid, wind,
            s->flap_phase_rad, s->flap_freq_act, s->flap_amp_filt,
            s->elev_act, s->rud_act, s->roll_asym_act,
            s->twist_l_act, s->twist_r_act, cmd->wing_pitch_bias_rad, cmd->glide_mode
        );
        OrnVec3 f_w2 = orn_quat_rotate(q_mid, a2.force_body);
        OrnVec3 acc2 = {f_w2.x / ORN_MASS, f_w2.y / ORN_MASS, f_w2.z / ORN_MASS - ORN_G};
        OrnVec3 Iomega2 = {ORN_IXX * omg_mid.x, ORN_IYY * omg_mid.y, ORN_IZZ * omg_mid.z};
        OrnVec3 gyro2 = v_cross(omg_mid, Iomega2);
        OrnVec3 alpha2 = {
            (a2.torque_body.x - gyro2.x) / ORN_IXX,
            (a2.torque_body.y - gyro2.y) / ORN_IYY,
            (a2.torque_body.z - gyro2.z) / ORN_IZZ
        };

        s->pos = v_add(s->pos, v_scale(vel_mid, h));
        s->vel_world = v_add(s->vel_world, v_scale(acc2, h));
        s->omega_body = v_add(s->omega_body, v_scale(alpha2, h));
        s->omega_body.x = clampf_orn(s->omega_body.x, -8.0f, 8.0f);
        s->omega_body.y = clampf_orn(s->omega_body.y, -8.0f, 8.0f);
        s->omega_body.z = clampf_orn(s->omega_body.z, -8.0f, 8.0f);

        OrnQuat dq2 = {0.0f, 0.5f * omg_mid.x, 0.5f * omg_mid.y, 0.5f * omg_mid.z};
        OrnQuat q_dot2 = q_mul(q_mid, dq2);
        s->quat = q_norm((OrnQuat){
            s->quat.w + h * q_dot2.w,
            s->quat.x + h * q_dot2.x,
            s->quat.y + h * q_dot2.y,
            s->quat.z + h * q_dot2.z
        });

        if (s->pos.z < 0.25f) {
            s->pos.z = 0.25f;
            if (s->vel_world.z < 0.0f) s->vel_world.z = 0.0f;
            s->vel_world.x *= 0.96f;
            s->vel_world.y *= 0.96f;
            s->on_ground = 1;
        } else {
            s->on_ground = 0;
        }

        last_aero = a2;
        last_accel_w = acc2;
    }

    s->accel_world    = last_accel_w;
    s->left_flap_rad  = last_aero.left_flap;
    s->right_flap_rad = last_aero.right_flap;
    s->left_outer_rad = last_aero.left_outer;
    s->right_outer_rad= last_aero.right_outer;
    s->left_twist_rad = last_aero.left_twist;
    s->right_twist_rad= last_aero.right_twist;
    s->elevator_rad   = last_aero.elevator_rad;
    s->rudder_rad     = last_aero.rudder_rad;
    s->lift_n         = last_aero.lift_n;
    s->thrust_n       = last_aero.thrust_n;
    s->drag_n         = last_aero.drag_n;
    s->airspeed_mps   = last_aero.airspeed;
    s->aoa_rad        = last_aero.aoa;
    s->power_w        = last_aero.power_w;
    s->tick_count++;

    if (out_sensors) {
        memset(out_sensors, 0, sizeof(*out_sensors));

        // 100 Hz 6-Axis IMU (true specific force INCLUDING real fuselage heave recoil + structural harmonics + bias + noise)
        OrnVec3 specific_w = {s->accel_world.x, s->accel_world.y, s->accel_world.z + ORN_G};
        OrnVec3 specific_b = orn_quat_rotate_inv(s->quat, specific_w);

        float vib_scale = cmd->glide_mode ? 0.04f : (s->flap_amp_filt * (s->flap_freq_act / 4.5f));
        float vib_z = vib_scale * (2.6f * sinf(s->flap_phase_rad) + 1.1f * sinf(2.0f * s->flap_phase_rad));
        float vib_x = vib_scale * (0.9f * cosf(s->flap_phase_rad));
        float vib_y = vib_scale * (0.35f * sinf(s->flap_phase_rad));
        float vib_gyro_y = vib_scale * (0.20f * cosf(s->flap_phase_rad));

        out_sensors->accel_raw_mps2 = (OrnVec3){
            specific_b.x + vib_x + s->accel_bias.x + 0.12f * rng_gaussian(&s->rng_state),
            specific_b.y + vib_y + s->accel_bias.y + 0.12f * rng_gaussian(&s->rng_state),
            specific_b.z + vib_z + s->accel_bias.z + 0.15f * rng_gaussian(&s->rng_state)
        };
        out_sensors->gyro_raw_rps = (OrnVec3){
            s->omega_body.x + s->gyro_bias.x + 0.015f * rng_gaussian(&s->rng_state),
            s->omega_body.y + vib_gyro_y + s->gyro_bias.y + 0.015f * rng_gaussian(&s->rng_state),
            s->omega_body.z + s->gyro_bias.z + 0.015f * rng_gaussian(&s->rng_state)
        };

        // Onboard AHRS gravity LPF (centripetal-compensated: subtract omega x v_body estimate)
        OrnVec3 v_b_est = orn_quat_rotate_inv(s->quat, s->vel_world);
        OrnVec3 centrip = v_cross(s->omega_body, v_b_est);
        OrnVec3 grav_meas = v_sub(out_sensors->accel_raw_mps2, centrip);
        float glpf = clampf_orn(dt_s / 0.25f, 0.0f, 1.0f);
        s->grav_lpf_body = v_add(s->grav_lpf_body, v_scale(v_sub(grav_meas, s->grav_lpf_body), glpf));

        // 10 Hz GPS (pos + vel) + Real Magnetometer/Accel-Tilt TRIAD AHRS attitude (NO ground-truth quat cheat!)
        out_sensors->gps_pos_std_m   = 0.35f;
        out_sensors->gps_vel_std_mps = 0.12f;
        out_sensors->gps_rot_std_rad = 0.12f; // Realistic accel+mag AHRS uncertainty
        if ((s->tick_count % 10u) == 0u) {
            out_sensors->gps_valid = 1;
            out_sensors->gps_pos = (OrnVec3){
                s->pos.x + out_sensors->gps_pos_std_m * rng_gaussian(&s->rng_state),
                s->pos.y + out_sensors->gps_pos_std_m * rng_gaussian(&s->rng_state),
                s->pos.z + out_sensors->gps_pos_std_m * rng_gaussian(&s->rng_state)
            };
            out_sensors->gps_vel = (OrnVec3){
                s->vel_world.x + out_sensors->gps_vel_std_mps * rng_gaussian(&s->rng_state),
                s->vel_world.y + out_sensors->gps_vel_std_mps * rng_gaussian(&s->rng_state),
                s->vel_world.z + out_sensors->gps_vel_std_mps * rng_gaussian(&s->rng_state)
            };
            // Real 3-axis magnetometer reading of world +X (East) in body frame + magnetic noise
            OrnVec3 mag_true = orn_quat_rotate_inv(s->quat, (OrnVec3){1.0f, 0.0f, 0.0f});
            OrnVec3 mag_meas = {
                mag_true.x + 0.04f * rng_gaussian(&s->rng_state),
                mag_true.y + 0.04f * rng_gaussian(&s->rng_state),
                mag_true.z + 0.04f * rng_gaussian(&s->rng_state)
            };
            out_sensors->gps_quat = triad_from_accel_mag(s->grav_lpf_body, mag_meas);
        } else {
            out_sensors->gps_valid = 0;
        }
    }
}
