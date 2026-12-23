#include "ccc/plugin_cpp.hpp"
#include "system_model.h"
#include "linalg_c99.h"

#include <cmath>
#include <cstdint>
#include <cstring>

using namespace system_model::v1;

namespace {

enum ModelKind : uint32_t {
    kDoubleIntegrator = 1,  // x = [p(d), v(d)], u = a(d)            (d = 1..3)
    kUnicycle         = 2,  // x = [px, py, yaw],  u = [v, omega]
    kBicycle          = 3,  // x = [px, py, yaw, v], u = [accel, steer]
    kCartPole         = 4,  // x = [x, xd, theta, thetad], u = [force] (theta = 0 upright)
};

constexpr uint32_t kMaxN = 8;
constexpr uint32_t kMaxM = 3;

inline bool streq(const char* a, const char* b) { return a && b && std::strcmp(a, b) == 0; }

} // namespace

// Canonical library of discrete-time plant models fulfilling SystemModel@v1 IDynamicsModel.
// Selected per-instance via config `model` = "double_integrator" | "unicycle" |
// "kinematic_bicycle" | "cartpole". Shared by StateFilter (EKF/UKF) and FeedbackControl
// (LQR/MPC/iLQR) providers so estimator and controller see the identical plant.
struct DynamicsModels {
    static constexpr const char* kName = "dynamics_models";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("dynamics_api", SYSTEM_MODEL_V1_CONTRACT_REF)
        );
    }

    uint32_t kind = kDoubleIntegrator;
    uint32_t n = 4, m = 2, dim = 2;
    uint32_t angle_mask = 0;

    // Noise / limits
    float accel_noise_std = 0.5f;   // double integrator / bicycle accel noise
    float pos_noise_std = 0.05f;    // per sqrt(s)
    float yaw_noise_std = 0.02f;    // per sqrt(s)
    float vel_noise_std = 0.1f;     // per sqrt(s)
    float u_max[kMaxM] = { 0, 0, 0 };
    bool bounded = false;

    // Bicycle
    float wheelbase = 0.5f;
    // Cart-pole
    float mc = 1.0f, mp = 0.1f, lp = 0.5f, g = 9.81f;
    uint32_t rk4_substeps = 4;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        const char* model = cfg.str("model", "double_integrator");
        accel_noise_std = static_cast<float>(cfg.f64("accel_noise_std", 0.5));
        pos_noise_std   = static_cast<float>(cfg.f64("pos_noise_std", 0.05));
        yaw_noise_std   = static_cast<float>(cfg.f64("yaw_noise_std", 0.02));
        vel_noise_std   = static_cast<float>(cfg.f64("vel_noise_std", 0.1));

        if (streq(model, "double_integrator")) {
            kind = kDoubleIntegrator;
            dim = static_cast<uint32_t>(cfg.i64("dim", 2));
            if (dim < 1 || dim > 3) { ctx.error("dynamics_models: dim must be 1..3"); return false; }
            n = 2 * dim; m = dim; angle_mask = 0;
            float a_max = static_cast<float>(cfg.f64("accel_max", 0.0));
            bounded = a_max > 0.0f;
            for (uint32_t i = 0; i < m; ++i) u_max[i] = a_max;
        } else if (streq(model, "unicycle")) {
            kind = kUnicycle; n = 3; m = 2; angle_mask = 1u << 2;
            u_max[0] = static_cast<float>(cfg.f64("speed_max", 0.0));
            u_max[1] = static_cast<float>(cfg.f64("yaw_rate_max", 0.0));
            bounded = u_max[0] > 0.0f && u_max[1] > 0.0f;
        } else if (streq(model, "kinematic_bicycle")) {
            kind = kBicycle; n = 4; m = 2; angle_mask = 1u << 2;
            wheelbase = static_cast<float>(cfg.f64("wheelbase", 0.5));
            u_max[0] = static_cast<float>(cfg.f64("accel_max", 0.0));
            u_max[1] = static_cast<float>(cfg.f64("steer_max", 0.0));
            bounded = u_max[0] > 0.0f && u_max[1] > 0.0f;
            if (wheelbase <= 0.0f) return false;
        } else if (streq(model, "cartpole")) {
            kind = kCartPole; n = 4; m = 1; angle_mask = 1u << 2;
            mc = static_cast<float>(cfg.f64("cart_mass", 1.0));
            mp = static_cast<float>(cfg.f64("pole_mass", 0.1));
            lp = static_cast<float>(cfg.f64("pole_half_length", 0.5));
            g  = static_cast<float>(cfg.f64("gravity", 9.81));
            rk4_substeps = static_cast<uint32_t>(cfg.i64("rk4_substeps", 4));
            if (rk4_substeps < 1) rk4_substeps = 1;
            u_max[0] = static_cast<float>(cfg.f64("force_max", 0.0));
            bounded = u_max[0] > 0.0f;
        } else {
            ctx.error("dynamics_models: unknown `model`");
            return false;
        }
        return ctx.provide<IDynamicsModel>("dynamics_api", this);
    }

    // ---------------------------------------------------------------- IDynamicsModel
    bool get_info(DynamicsInfo* out) {
        if (!out) return false;
        out->model_id = kind;
        out->state_dim = n;
        out->control_dim = m;
        out->angle_state_mask = angle_mask;
        out->has_analytic_jacobian = (kind == kCartPole) ? 0u : 1u;
        out->has_control_bounds = bounded ? 1u : 0u;
        return true;
    }

    bool propagate(const float* x, size_t x_len, const float* u, size_t u_len, float dt, float* out, size_t out_len) {
        if (!x || !out || x_len < n || out_len < n || !(dt >= 0.0f)) return false;
        float uu[kMaxM] = { 0, 0, 0 };
        if (u && u_len >= m) for (uint32_t i = 0; i < m; ++i) uu[i] = u[i];
        else if (u_len != 0) return false;
        float xn[kMaxN];
        step(x, uu, dt, xn);
        la_wrap_mask(xn, n, angle_mask);
        std::memcpy(out, xn, n * sizeof(float));
        return true;
    }

    bool linearize(const float* x, size_t x_len, const float* u, size_t u_len, float dt,
                   float* a, size_t a_len, float* b, size_t b_len) {
        if (!x || !a || !b || x_len < n || a_len < n * n || b_len < n * m) return false;
        float uu[kMaxM] = { 0, 0, 0 };
        if (u && u_len >= m) for (uint32_t i = 0; i < m; ++i) uu[i] = u[i];
        else if (u_len != 0) return false;
        la_zero(a, n * n);
        la_zero(b, n * m);

        switch (kind) {
        case kDoubleIntegrator:
            la_identity(a, n);
            for (uint32_t i = 0; i < dim; ++i) {
                a[i * n + (dim + i)] = dt;
                b[i * m + i] = 0.5f * dt * dt;
                b[(dim + i) * m + i] = dt;
            }
            return true;
        case kUnicycle: {
            const float v = uu[0], w = uu[1];
            const float th = x[2] + 0.5f * w * dt;
            const float c = std::cos(th), s = std::sin(th);
            la_identity(a, n);
            a[0 * n + 2] = -v * s * dt;
            a[1 * n + 2] =  v * c * dt;
            b[0 * m + 0] = c * dt;  b[0 * m + 1] = -v * s * 0.5f * dt * dt;
            b[1 * m + 0] = s * dt;  b[1 * m + 1] =  v * c * 0.5f * dt * dt;
            b[2 * m + 1] = dt;
            return true;
        }
        case kBicycle: {
            const float th = x[2], v = x[3], d = uu[1];
            const float c = std::cos(th), s = std::sin(th), t = std::tan(d);
            const float sec2 = 1.0f + t * t;
            la_identity(a, n);
            a[0 * n + 2] = -v * s * dt;  a[0 * n + 3] = c * dt;
            a[1 * n + 2] =  v * c * dt;  a[1 * n + 3] = s * dt;
            a[2 * n + 3] = t / wheelbase * dt;
            b[2 * m + 1] = v / wheelbase * sec2 * dt;
            b[3 * m + 0] = dt;
            return true;
        }
        case kCartPole:
        default:
            return finite_diff(x, uu, dt, a, b);
        }
    }

    bool process_noise(const float* x, size_t x_len, const float*, size_t, float dt, float* q, size_t q_len) {
        if (!x || !q || x_len < n || q_len < n * n) return false;
        la_zero(q, n * n);
        switch (kind) {
        case kDoubleIntegrator: {
            // Discrete white-noise acceleration model.
            const float s2 = accel_noise_std * accel_noise_std;
            const float q11 = 0.25f * dt * dt * dt * dt * s2;
            const float q12 = 0.5f * dt * dt * dt * s2;
            const float q22 = dt * dt * s2;
            for (uint32_t i = 0; i < dim; ++i) {
                q[i * n + i] = q11;
                q[i * n + dim + i] = q12;
                q[(dim + i) * n + i] = q12;
                q[(dim + i) * n + dim + i] = q22;
            }
            return true;
        }
        case kUnicycle:
            q[0] = q[n + 1] = pos_noise_std * pos_noise_std * dt;
            q[2 * n + 2] = yaw_noise_std * yaw_noise_std * dt;
            return true;
        case kBicycle:
            q[0] = q[n + 1] = pos_noise_std * pos_noise_std * dt;
            q[2 * n + 2] = yaw_noise_std * yaw_noise_std * dt;
            q[3 * n + 3] = accel_noise_std * accel_noise_std * dt * dt + vel_noise_std * vel_noise_std * dt;
            return true;
        case kCartPole:
        default:
            q[0] = q[2 * n + 2] = pos_noise_std * pos_noise_std * dt;
            q[n + 1] = q[3 * n + 3] = vel_noise_std * vel_noise_std * dt;
            return true;
        }
    }

    bool get_control_bounds(float* lo, size_t lo_len, float* hi, size_t hi_len) {
        if (!bounded || !lo || !hi || lo_len < m || hi_len < m) return false;
        for (uint32_t i = 0; i < m; ++i) { lo[i] = -u_max[i]; hi[i] = u_max[i]; }
        return true;
    }

    // ---------------------------------------------------------------- Internals
    void cartpole_deriv(const float* s, float f, float* ds) const {
        const float th = s[2], thd = s[3];
        const float st = std::sin(th), ct = std::cos(th);
        const float mt = mc + mp;
        const float temp = (f + mp * lp * thd * thd * st) / mt;
        const float thdd = (g * st - ct * temp) / (lp * (4.0f / 3.0f - mp * ct * ct / mt));
        const float xdd = temp - mp * lp * thdd * ct / mt;
        ds[0] = s[1];
        ds[1] = xdd;
        ds[2] = thd;
        ds[3] = thdd;
    }

    void step(const float* x, const float* u, float dt, float* xn) const {
        switch (kind) {
        case kDoubleIntegrator:
            for (uint32_t i = 0; i < dim; ++i) {
                xn[i] = x[i] + x[dim + i] * dt + 0.5f * u[i] * dt * dt;
                xn[dim + i] = x[dim + i] + u[i] * dt;
            }
            break;
        case kUnicycle: {
            const float th = x[2] + 0.5f * u[1] * dt; // midpoint heading
            xn[0] = x[0] + u[0] * std::cos(th) * dt;
            xn[1] = x[1] + u[0] * std::sin(th) * dt;
            xn[2] = x[2] + u[1] * dt;
            break;
        }
        case kBicycle:
            xn[0] = x[0] + x[3] * std::cos(x[2]) * dt;
            xn[1] = x[1] + x[3] * std::sin(x[2]) * dt;
            xn[2] = x[2] + x[3] / wheelbase * std::tan(u[1]) * dt;
            xn[3] = x[3] + u[0] * dt;
            break;
        case kCartPole:
        default: {
            float s[4] = { x[0], x[1], x[2], x[3] };
            const float h = dt / static_cast<float>(rk4_substeps);
            for (uint32_t k = 0; k < rk4_substeps; ++k) {
                float k1[4], k2[4], k3[4], k4[4], t[4];
                cartpole_deriv(s, u[0], k1);
                for (int i = 0; i < 4; ++i) t[i] = s[i] + 0.5f * h * k1[i];
                cartpole_deriv(t, u[0], k2);
                for (int i = 0; i < 4; ++i) t[i] = s[i] + 0.5f * h * k2[i];
                cartpole_deriv(t, u[0], k3);
                for (int i = 0; i < 4; ++i) t[i] = s[i] + h * k3[i];
                cartpole_deriv(t, u[0], k4);
                for (int i = 0; i < 4; ++i) s[i] += h / 6.0f * (k1[i] + 2.0f * k2[i] + 2.0f * k3[i] + k4[i]);
            }
            for (int i = 0; i < 4; ++i) xn[i] = s[i];
            break;
        }
        }
    }

    // Central finite differences (used for models without closed-form Jacobians).
    bool finite_diff(const float* x, const float* u, float dt, float* a, float* b) const {
        float xp[kMaxN], xm[kMaxN], fp[kMaxN], fm[kMaxN], up[kMaxM], um[kMaxM];
        for (uint32_t j = 0; j < n; ++j) {
            const float h = 1e-3f * (1.0f + std::fabs(x[j]));
            std::memcpy(xp, x, n * sizeof(float));
            std::memcpy(xm, x, n * sizeof(float));
            xp[j] += h; xm[j] -= h;
            step(xp, u, dt, fp);
            step(xm, u, dt, fm);
            for (uint32_t i = 0; i < n; ++i) a[i * n + j] = (fp[i] - fm[i]) / (2.0f * h);
        }
        for (uint32_t j = 0; j < m; ++j) {
            const float h = 1e-3f * (1.0f + std::fabs(u[j]));
            std::memcpy(up, u, m * sizeof(float));
            std::memcpy(um, u, m * sizeof(float));
            up[j] += h; um[j] -= h;
            step(x, up, dt, fp);
            step(x, um, dt, fm);
            for (uint32_t i = 0; i < n; ++i) b[i * m + j] = (fp[i] - fm[i]) / (2.0f * h);
        }
        return la_all_finite(a, n * n) && la_all_finite(b, n * m);
    }
};

CCC_REGISTER_PLUGIN(DynamicsModels)
