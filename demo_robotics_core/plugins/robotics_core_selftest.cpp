#include "ccc/plugin_cpp.hpp"
#include "transform_tree.h"
#include "state_estimate.h"
#include "safety_monitor.h"
#include "axis_control.h"
#include "motion_profile.h"
#include "diagnostics.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

using namespace transform_tree::v1;
using namespace state_estimate::v1;
using namespace safety_monitor::v1;
using namespace axis_control::v1;
using namespace motion_profile::v1;
using namespace diagnostics::v1;

namespace {
constexpr float kPi = 3.14159265358979323846f;

inline bool nearf(float a, float b, float tol = 1e-3f) {
    return std::fabs(a - b) <= tol;
}

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "[SELFTEST FAIL] %s\n", msg); \
        std::abort(); \
    } \
} while (0)
} // namespace

// Deterministic RT-thread integration test harness exercising all 6 canonical
// robotics_core_contracts & plugins in a closed-loop robotics tick.
struct RoboticsCoreSelftest {
    static constexpr const char* kName = "robotics_core_selftest";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("tf",       TRANSFORM_TREE_V1_CONTRACT_REF),
            ccc::uses("est",      STATE_ESTIMATE_V1_CONTRACT_REF),
            ccc::uses("safety",   SAFETY_MONITOR_V1_CONTRACT_REF),
            ccc::uses("ctrl",     AXIS_CONTROL_V1_CONTRACT_REF),
            ccc::uses("profiler", MOTION_PROFILE_V1_CONTRACT_REF),
            ccc::uses("diag",     DIAGNOSTICS_V1_CONTRACT_REF)
        );
    }

    ITransformTreeClient    tf{};
    IStateEstimatorClient   est{};
    ISafetySupervisorClient safety{};
    IAxisControllerClient   ctrl{};
    IMotionProfilerClient   profiler{};
    IDiagnosticsSinkClient  diag{};

    uint32_t tick_idx = 0;
    float plant_pos = 0.0f;
    float plant_vel = 0.0f;
    float prof1d_dur = 0.0f;
    float prof3d_dur = 0.0f;
    bool ran_static_checks = false;

    bool init(ccc::Context& ctx, ccc::Config&) {
        tf       = ctx.use<ITransformTreeClient>("tf");
        est      = ctx.use<IStateEstimatorClient>("est");
        safety   = ctx.use<ISafetySupervisorClient>("safety");
        ctrl     = ctx.use<IAxisControllerClient>("ctrl");
        profiler = ctx.use<IMotionProfilerClient>("profiler");
        diag     = ctx.use<IDiagnosticsSinkClient>("diag");
        return tf.valid() && est.valid() && safety.valid() &&
               ctrl.valid() && profiler.valid() && diag.valid();
    }

    void run_static_checks(CccTimestampNs now) {
        // --- 1. TransformTree@v1 ---
        // world(0) -> odom(1): +1m X
        // odom(1)  -> base(2): +2m Y, +90 deg yaw (quat = (cos45, 0, 0, sin45))
        // base(2)  -> lidar(3): +0.5m X_base (which is +0.5m Y_world)
        // base(2)  -> cam(4):   +0.2m Z_base
        const float c45 = std::cos(kPi * 0.25f);
        const float s45 = std::sin(kPi * 0.25f);

        CHECK(tf.set_transform({ now, 0, 1, 1, {1.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f, 0.0f} }), "tf world->odom");
        CHECK(tf.set_transform({ now, 1, 2, 0, {0.0f, 2.0f, 0.0f}, {c45, 0.0f, 0.0f, s45} }), "tf odom->base");
        CHECK(tf.set_transform({ now, 2, 3, 1, {0.5f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f, 0.0f} }), "tf base->lidar");
        CHECK(tf.set_transform({ now, 2, 4, 1, {0.0f, 0.0f, 0.2f}, {1.0f, 0.0f, 0.0f, 0.0f} }), "tf base->cam");
        CHECK(tf.get_frame_count() == 5u, "tf frame count == 5");
        CHECK(tf.can_transform(4, 3), "tf can_transform cam<-lidar");

        // Point (1, 0, 0) in lidar frame => (1.5, 0, 0) in base => rotated +90deg yaw => (0, 1.5, 0) in odom + (0,2,0) => (1.0, 3.5, 0) in world
        CccVec3f pt_world{};
        CHECK(tf.transform_point(0, 3, {1.0f, 0.0f, 0.0f}, &pt_world), "tf transform_point world<-lidar");
        CHECK(nearf(pt_world.x, 1.0f, 1e-3f) && nearf(pt_world.y, 3.5f, 1e-3f) && nearf(pt_world.z, 0.0f, 1e-3f),
              "tf world<-lidar point coordinates");

        // Cross-branch LCA lookup: cam(4) <- lidar(3) via base(2)
        TransformResult tf_cam_lidar{};
        CHECK(tf.lookup_transform(4, 3, now, &tf_cam_lidar) && tf_cam_lidar.valid == 1u, "tf lookup cam<-lidar");
        CHECK(nearf(tf_cam_lidar.pos.x, 0.5f, 1e-3f) && nearf(tf_cam_lidar.pos.z, -0.2f, 1e-3f),
              "tf cam<-lidar translation");

        // --- 2. MotionProfile@v1 ---
        ProfileGoal1D g1{};
        g1.channel_id = 0;
        g1.start_pos = 0.0f;
        g1.target_pos = 4.0f;
        g1.limits = { 2.0f, 2.0f, 0.0f }; // ta=1, tc=1, td=1 => total=3.0s
        CHECK(profiler.plan_1d(g1, &prof1d_dur), "profiler plan_1d");
        CHECK(nearf(prof1d_dur, 3.0f, 1e-3f), "profiler 1d duration == 3.0s");

        ProfileState1D s1_mid{};
        CHECK(profiler.sample_1d(0, 1.5f, &s1_mid), "profiler sample_1d mid");
        CHECK(nearf(s1_mid.pos, 2.0f, 1e-3f) && nearf(s1_mid.vel, 2.0f, 1e-3f) && s1_mid.finished == 0u,
              "profiler 1d midpoint state");

        ProfileGoal3D g3{};
        g3.group_id = 0;
        g3.start_pos = { 0.0f, 0.0f, 0.0f };
        g3.target_pos = { 3.0f, 4.0f, 0.0f }; // dist=5.0m
        g3.limits = { 2.0f, 4.0f, 0.0f };     // ta=0.5, d_ramp=1.0, tc=2.0, td=0.5 => total=3.0s
        CHECK(profiler.plan_3d(g3, &prof3d_dur), "profiler plan_3d");
        CHECK(nearf(prof3d_dur, 3.0f, 1e-3f), "profiler 3d duration == 3.0s");

        ProfileState3D s3_end{};
        CHECK(profiler.sample_3d(0, 3.5f, &s3_end), "profiler sample_3d end");
        CHECK(s3_end.finished == 1u && nearf(s3_end.pos.x, 3.0f) && nearf(s3_end.pos.y, 4.0f),
              "profiler 3d endpoint");

        // --- 3. AxisControl@v1 (Linear + Angle-Wrap) ---
        AxisGains linear_g{};
        linear_g.channel_id = 0;
        linear_g.kp = 18.0f;
        linear_g.ki = 2.0f;
        linear_g.kd = 6.0f;
        linear_g.kff = 1.0f;
        linear_g.i_clamp = 5.0f;
        linear_g.out_min = -20.0f;
        linear_g.out_max = 20.0f;
        linear_g.d_lpf_alpha = 0.5f;
        linear_g.slew_rate_limit = 0.0f;
        linear_g.angle_wrap = 0;
        CHECK(ctrl.configure_channel(linear_g), "ctrl configure linear ch0");

        AxisGains yaw_g{};
        yaw_g.channel_id = 1;
        yaw_g.kp = 4.0f;
        yaw_g.out_min = -10.0f;
        yaw_g.out_max = 10.0f;
        yaw_g.d_lpf_alpha = 1.0f;
        yaw_g.angle_wrap = 1;
        CHECK(ctrl.configure_channel(yaw_g), "ctrl configure yaw ch1");

        // Angle-wrap check: target = -3.0 rad, meas = +3.0 rad => shortest err = +2*pi - 6.0 = +0.283185 rad
        AxisOutput yaw_out{};
        CHECK(ctrl.step_channel({ 1, -3.0f, 0.0f, 3.0f, 0.0f, 1, 0.01f }, &yaw_out), "ctrl step yaw wrap");
        CHECK(nearf(yaw_out.error, 2.0f * kPi - 6.0f, 1e-3f) && yaw_out.command > 0.0f,
              "ctrl yaw shortest-arc wrap");

        // --- 4. StateEstimate@v1 initial reset ---
        RobotState init_st{};
        init_st.stamp = now;
        init_st.parent_frame = 0;
        init_st.child_frame = 2;
        init_st.quat = { 1.0f, 0.0f, 0.0f, 0.0f };
        init_st.pos_var = { 0.5f, 0.5f, 0.5f };
        init_st.rot_var = { 0.1f, 0.1f, 0.1f };
        CHECK(est.reset(init_st), "est reset");

        // --- 5. SafetyMonitor@v1 setup ---
        CHECK(safety.register_heartbeat({ 10, 200, 1 }), "safety register critical hb");
        CHECK(safety.set_envelope({ {-10.0f, -10.0f, -1.0f}, {10.0f, 10.0f, 10.0f}, 8.0f, 0.7f, 1 }), "safety set_envelope");
        CHECK(safety.kick_heartbeat(10, now, 1), "safety initial hb kick");
        CHECK(safety.request_mode(3u, now), "safety request ACTIVE mode");

        // --- 6. Diagnostics@v1 emit startup event ---
        CHECK(diag.on_event({ now, 42, 1u, 1000u, 0u, 1.0f, 0u }), "diag startup event");

        ran_static_checks = true;
        std::printf("[SELFTEST] Static checks passed (TF, MotionProfile, AxisControl, StateEstimate, SafetyMonitor, Diagnostics)\n");
    }

    void tick(ccc::Context& ctx) {
        const CccTimestampNs now = ctx.now_ns();
        const float dt = 0.01f;
        if (!ran_static_checks) {
            run_static_checks(now);
        }

        const float t = static_cast<float>(tick_idx) * dt;

        // Closed-loop 1D tracking: MotionProfile -> AxisControl -> simple double-integrator plant
        ProfileState1D ref{};
        CHECK(profiler.sample_1d(0, t, &ref), "profiler sample_1d loop");
        AxisOutput u{};
        CHECK(ctrl.step_channel({ 0, ref.pos, ref.accel, plant_pos, plant_vel - ref.vel, 1, dt }, &u), "ctrl step_channel loop");
        plant_vel += u.command * dt;
        plant_pos += plant_vel * dt;

        // StateEstimate: 100 Hz IMU predict (true accel = +1.0 m/s^2 in X, upright gravity +9.80665 in Z)
        ImuMeasurement imu{};
        imu.stamp = now;
        imu.frame_id = 2;
        imu.accel_mps2 = { 1.0f, 0.0f, 9.80665f };
        imu.gyro_rps = { 0.0f, 0.0f, 0.0f };
        imu.valid_flags = 3u;
        CHECK(est.predict_imu(imu, dt), "est predict_imu");

        // 10 Hz external pose update matching true trajectory x(t) = 0.5 * a * t^2
        if ((tick_idx % 10u) == 0u) {
            float t_next = static_cast<float>(tick_idx + 1u) * dt;
            PoseMeasurement pm{};
            pm.stamp = now;
            pm.frame_id = 0;
            pm.pos = { 0.5f * 1.0f * t_next * t_next, 0.0f, 0.0f };
            pm.quat = { 1.0f, 0.0f, 0.0f, 0.0f };
            pm.vel = { 1.0f * t_next, 0.0f, 0.0f };
            pm.pos_std_m = 0.05f;
            pm.rot_std_rad = 0.02f;
            pm.vel_std_mps = 0.05f;
            pm.has_vel = 1u;
            CHECK(est.update_pose(pm), "est update_pose");
        }

        // Keep safety heartbeat alive and evaluate safety state machine
        CHECK(safety.kick_heartbeat(10, now, 1), "safety kick_heartbeat");
        SafetyStatus st{};

        if (tick_idx == 200u) {
            // Test geofence breach -> latched ESTOP -> reject ACTIVE -> recover -> clear_estop
            SafetyKinematicSample breach{ now, {15.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f, 0.0f} };
            CHECK(!safety.check_kinematics(breach), "safety geofence breach must return false");
            CHECK(safety.evaluate(now, &st), "safety evaluate breach");
            CHECK(st.mode == 5u && st.estop_latched == 1u && (st.fault_mask & 0x02u) != 0u,
                  "safety latched ESTOP on geofence breach");
            CHECK(!safety.request_mode(3u, now), "safety rejects ACTIVE while ESTOP latched");

            // Return inside bounds and clear E-stop
            SafetyKinematicSample ok_sample{ now, {1.0f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f, 0.0f} };
            CHECK(safety.check_kinematics(ok_sample), "safety back in bounds");
            CHECK(safety.clear_estop(now), "safety clear_estop");
            CHECK(safety.request_mode(3u, now), "safety re-enter ACTIVE after clear");
            std::printf("[SELFTEST] SafetyMonitor geofence E-stop latch & recovery verified\n");
        } else {
            CHECK(safety.evaluate(now, &st), "safety evaluate nominal");
            CHECK(st.mode == 3u && st.estop_latched == 0u, "safety nominal ACTIVE");
        }

        if (tick_idx == 350u) {
            // Verify final closed-loop tracking & EKF accuracy
            CHECK(nearf(plant_pos, 4.0f, 0.05f), "PID + MotionProfile converged to target 4.0");
            RobotState est_st{};
            CHECK(est.get_state(&est_st), "est get_state");
            float t_end = static_cast<float>(tick_idx + 1u) * dt;
            float true_x = 0.5f * 1.0f * t_end * t_end;
            CHECK(est_st.converged == 1u && nearf(est_st.pos.x, true_x, 0.08f),
                  "EKF converged and tracked accelerated trajectory");
            std::printf("[SELFTEST] Closed-loop tracking (plant=%.3f, target=4.000) & EKF (est_x=%.3f, true_x=%.3f, conf=%.3f) PASSED\n",
                        static_cast<double>(plant_pos), static_cast<double>(est_st.pos.x),
                        static_cast<double>(true_x), static_cast<double>(est_st.confidence));
        }

        ++tick_idx;
    }
};

CCC_REGISTER_PLUGIN(RoboticsCoreSelftest)
