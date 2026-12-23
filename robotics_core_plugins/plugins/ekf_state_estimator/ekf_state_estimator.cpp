#include "ccc/plugin_cpp.hpp"
#include "state_estimate.h"
#include "se3_c99.h"

#include <cmath>
#include <cstdint>

using namespace state_estimate::v1;

namespace {

inline Se3Vec3 to_se3(CccVec3f v) { return { v.x, v.y, v.z }; }
inline CccVec3f from_se3(Se3Vec3 v) { return { v.x, v.y, v.z }; }
inline Se3Quat to_se3(CccQuatf q) { return { q.w, q.x, q.y, q.z }; }
inline CccQuatf from_se3(Se3Quat q) { return { q.w, q.x, q.y, q.z }; }

inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

} // namespace

// Deterministic, zero-heap 6-DOF Error-State / Complementary Pose & Twist Estimator.
// Fuses high-rate body-frame IMU (accel + gyro) with lower-rate external pose/velocity
// measurements (VIO, LiDAR odom, GNSS, mocap, or wheel/leg odometry).
struct EkfStateEstimator {
    static constexpr const char* kName = "ekf_state_estimator";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("estimator_api", STATE_ESTIMATE_V1_CONTRACT_REF),
            ccc::uses_optional("state_out", STATE_ESTIMATE_V1_CONTRACT_REF)
        );
    }

    IStateSinkClient state_out{};

    // Configurable process noise & gravity parameters
    float gravity_mps2 = 9.80665f;
    float accel_noise_var = 0.08f;  // (m/s^2)^2
    float gyro_noise_var = 0.004f;  // (rad/s)^2
    float bias_gain = 0.02f;

    RobotState state{};
    uint32_t update_count = 0;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        gravity_mps2    = static_cast<float>(cfg.f64("gravity_mps2", 9.80665));
        accel_noise_var = static_cast<float>(cfg.f64("accel_noise_var", 0.08));
        gyro_noise_var  = static_cast<float>(cfg.f64("gyro_noise_var", 0.004));
        bias_gain       = static_cast<float>(cfg.f64("bias_gain", 0.02));
        state_out = ctx.use<IStateSinkClient>("state_out");

        state = RobotState{};
        state.quat = { 1.0f, 0.0f, 0.0f, 0.0f };
        state.pos_var = { 1.0f, 1.0f, 1.0f };
        state.rot_var = { 0.25f, 0.25f, 0.25f };
        state.confidence = 0.0f;
        state.converged = 0;
        return ctx.provide<IStateEstimator>("estimator_api", this);
    }

    bool reset(RobotState init_state) {
        state = init_state;
        state.quat = from_se3(se3_quat_normalize(to_se3(init_state.quat)));
        if (state.pos_var.x <= 0.0f) state.pos_var = { 0.1f, 0.1f, 0.1f };
        if (state.rot_var.x <= 0.0f) state.rot_var = { 0.05f, 0.05f, 0.05f };
        update_count = 0;
        return true;
    }

    bool predict_imu(ImuMeasurement imu, float dt_s) {
        if (dt_s <= 1e-6f || dt_s > 1.0f) return false;

        Se3Quat q = se3_quat_normalize(to_se3(state.quat));
        Se3Vec3 p = to_se3(state.pos);
        Se3Vec3 v = to_se3(state.vel_world);
        Se3Vec3 bg = to_se3(state.gyro_bias);

        // 1. Attitude prediction from gyro (bit 1)
        if (imu.valid_flags & 2u) {
            Se3Vec3 omega = se3_vec3_sub(to_se3(imu.gyro_rps), bg);
            q = se3_quat_integrate_body(q, omega, dt_s);
            state.omega_body = from_se3(omega);
        }

        // 2. Translation prediction from specific force (bit 0)
        // Specific force at rest upright is (0, 0, +g); subtract world gravity (0, 0, +g)
        if (imu.valid_flags & 1u) {
            Se3Vec3 a_world = se3_quat_rotate(q, to_se3(imu.accel_mps2));
            a_world.z -= gravity_mps2;
            p = se3_vec3_add(p, se3_vec3_add(se3_vec3_scale(v, dt_s), se3_vec3_scale(a_world, 0.5f * dt_s * dt_s)));
            v = se3_vec3_add(v, se3_vec3_scale(a_world, dt_s));
        } else {
            p = se3_vec3_add(p, se3_vec3_scale(v, dt_s));
        }

        state.stamp = imu.stamp;
        state.pos = from_se3(p);
        state.vel_world = from_se3(v);
        state.quat = from_se3(q);

        // 3. Diagonal variance propagation
        float dp_var = accel_noise_var * dt_s * dt_s + 1e-4f * dt_s;
        float dr_var = gyro_noise_var * dt_s + 1e-5f * dt_s;
        state.pos_var.x = clampf(state.pos_var.x + dp_var, 1e-6f, 100.0f);
        state.pos_var.y = clampf(state.pos_var.y + dp_var, 1e-6f, 100.0f);
        state.pos_var.z = clampf(state.pos_var.z + dp_var, 1e-6f, 100.0f);
        state.rot_var.x = clampf(state.rot_var.x + dr_var, 1e-6f, 10.0f);
        state.rot_var.y = clampf(state.rot_var.y + dr_var, 1e-6f, 10.0f);
        state.rot_var.z = clampf(state.rot_var.z + dr_var, 1e-6f, 10.0f);

        if (state_out.valid()) {
            state_out.on_state(state);
        }
        return true;
    }

    bool update_pose(PoseMeasurement meas) {
        // 1. Scalar Kalman gain per axis for position
        float r_pos = (meas.pos_std_m > 1e-4f) ? (meas.pos_std_m * meas.pos_std_m) : 1e-4f;
        float kx = state.pos_var.x / (state.pos_var.x + r_pos);
        float ky = state.pos_var.y / (state.pos_var.y + r_pos);
        float kz = state.pos_var.z / (state.pos_var.z + r_pos);

        state.pos.x += kx * (meas.pos.x - state.pos.x);
        state.pos.y += ky * (meas.pos.y - state.pos.y);
        state.pos.z += kz * (meas.pos.z - state.pos.z);

        state.pos_var.x = clampf((1.0f - kx) * state.pos_var.x, 1e-6f, 100.0f);
        state.pos_var.y = clampf((1.0f - ky) * state.pos_var.y, 1e-6f, 100.0f);
        state.pos_var.z = clampf((1.0f - kz) * state.pos_var.z, 1e-6f, 100.0f);

        // 2. Optional velocity measurement update
        if (meas.has_vel) {
            float r_vel = (meas.vel_std_mps > 1e-4f) ? (meas.vel_std_mps * meas.vel_std_mps) : 1e-3f;
            float p_vel = 0.25f;
            float kv = p_vel / (p_vel + r_vel);
            state.vel_world.x += kv * (meas.vel.x - state.vel_world.x);
            state.vel_world.y += kv * (meas.vel.y - state.vel_world.y);
            state.vel_world.z += kv * (meas.vel.z - state.vel_world.z);
        }

        // 3. Attitude error-state update + slow gyro bias adaptation
        float r_rot = (meas.rot_std_rad > 1e-4f) ? (meas.rot_std_rad * meas.rot_std_rad) : 1e-4f;
        float krx = state.rot_var.x / (state.rot_var.x + r_rot);
        float kry = state.rot_var.y / (state.rot_var.y + r_rot);
        float krz = state.rot_var.z / (state.rot_var.z + r_rot);

        Se3Quat q_est = se3_quat_normalize(to_se3(state.quat));
        Se3Quat q_meas = se3_quat_normalize(to_se3(meas.quat));
        Se3Vec3 err_body = se3_quat_error_body(q_est, q_meas);

        Se3Vec3 corr = { krx * err_body.x, kry * err_body.y, krz * err_body.z };
        q_est = se3_quat_integrate_body(q_est, corr, 1.0f);
        state.quat = from_se3(q_est);

        // Adapt gyro bias gently against persistent attitude residual
        state.gyro_bias.x -= bias_gain * err_body.x;
        state.gyro_bias.y -= bias_gain * err_body.y;
        state.gyro_bias.z -= bias_gain * err_body.z;

        state.rot_var.x = clampf((1.0f - krx) * state.rot_var.x, 1e-6f, 10.0f);
        state.rot_var.y = clampf((1.0f - kry) * state.rot_var.y, 1e-6f, 10.0f);
        state.rot_var.z = clampf((1.0f - krz) * state.rot_var.z, 1e-6f, 10.0f);

        state.stamp = meas.stamp;
        ++update_count;

        float trace_p = state.pos_var.x + state.pos_var.y + state.pos_var.z;
        state.confidence = clampf(1.0f / (1.0f + trace_p), 0.0f, 1.0f);
        state.converged = (update_count >= 3u && trace_p < 0.5f) ? 1u : 0u;

        if (state_out.valid()) {
            state_out.on_state(state);
        }
        return true;
    }

    bool get_state(RobotState* out_state) {
        if (!out_state) return false;
        *out_state = state;
        return true;
    }
};

CCC_REGISTER_PLUGIN(EkfStateEstimator)
