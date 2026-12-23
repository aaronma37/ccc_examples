#include "ccc/plugin_cpp.hpp"

#include "ornithopter_sim.h"
#include "ornithopter_ui.h"
#include "signal_filter.h"
#include "state_estimate.h"
#include "transform_tree.h"
#include "config_space.h"
#include "path_planning.h"
#include "trajectory_generation.h"
#include "path_tracking.h"
#include "axis_control.h"
#include "safety_monitor.h"
#include "diagnostics.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace ornithopter_sim::v1;
using namespace ornithopter_ui::v1;
using namespace signal_filter::v1;
using namespace state_estimate::v1;
using namespace transform_tree::v1;
using namespace config_space::v1;
using namespace path_planning::v1;
using namespace trajectory_generation::v1;
using namespace path_tracking::v1;
using namespace axis_control::v1;
using namespace safety_monitor::v1;
using namespace diagnostics::v1;

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr uint32_t kFrameWorld     = 0;
constexpr uint32_t kFrameBirdBody  = 1;
constexpr uint32_t kFrameImu       = 2;
constexpr uint32_t kFrameGps       = 3;
constexpr uint32_t kFrameLeftWing  = 4;
constexpr uint32_t kFrameRightWing = 5;
constexpr uint32_t kFrameTail      = 6;

constexpr uint32_t kSrcAutopilot = 10;
constexpr uint32_t kSrcImu       = 11;
constexpr uint32_t kSrcGps       = 12;

constexpr uint32_t kMaxObs = 8;
constexpr uint32_t kMaxTrackPts = 128;

struct BoxObstacle {
    CccVec3f center;
    CccVec3f half_extents;
};

float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

void quat_to_euler(CccQuatf q, float& roll, float& pitch, float& yaw) {
    float sinr_cosp = 2.0f * (q.w * q.x + q.y * q.z);
    float cosr_cosp = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);
    roll = std::atan2(sinr_cosp, cosr_cosp);

    float sinp = 2.0f * (q.w * q.y - q.z * q.x);
    pitch = std::fabs(sinp) >= 1.0f ? std::copysign(kPi * 0.5f, sinp) : std::asin(sinp);

    float siny_cosp = 2.0f * (q.w * q.z + q.x * q.y);
    float cosy_cosp = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
    yaw = std::atan2(siny_cosp, cosy_cosp);
}

CccQuatf quat_from_axis_x(float angle) {
    return {std::cos(0.5f * angle), std::sin(0.5f * angle), 0.0f, 0.0f};
}

CccQuatf quat_from_axis_y(float angle) {
    return {std::cos(0.5f * angle), 0.0f, std::sin(0.5f * angle), 0.0f};
}

} // namespace

struct OrnithopterAutopilot {
    static constexpr const char* kName = "ornithopter_autopilot";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("plant",       ORNITHOPTER_SIM_V1_CONTRACT_REF),
            ccc::uses("imu_filter",  SIGNAL_FILTER_V1_CONTRACT_REF),
            ccc::uses("estimator",   STATE_ESTIMATE_V1_CONTRACT_REF),
            ccc::uses("tf",          TRANSFORM_TREE_V1_CONTRACT_REF),
            ccc::uses("world",       CONFIG_SPACE_V1_CONTRACT_REF),
            ccc::uses("planner",     PATH_PLANNING_V1_CONTRACT_REF),
            ccc::uses("traj_gen",    TRAJECTORY_GENERATION_V1_CONTRACT_REF),
            ccc::uses("tracker",     PATH_TRACKING_V1_CONTRACT_REF),
            ccc::uses("pid",         AXIS_CONTROL_V1_CONTRACT_REF),
            ccc::uses("safety",      SAFETY_MONITOR_V1_CONTRACT_REF),
            ccc::uses_optional("diag",     DIAGNOSTICS_V1_CONTRACT_REF),
            ccc::uses_optional("viz_out",  ORNITHOPTER_SIM_V1_CONTRACT_REF),
            ccc::provides("ui_in",         ORNITHOPTER_UI_V1_CONTRACT_REF)
        );
    }

    IOrnithopterPlantClient    plant{};
    ISignalFilterClient        imu_filter{};
    IStateEstimatorClient      estimator{};
    ITransformTreeClient       tf{};
    IObstacleWorldClient       world{};
    IPathPlannerClient         planner{};
    ITrajectoryGeneratorClient traj_gen{};
    IPathTrackerClient         tracker{};
    IAxisControllerClient      pid{};
    ISafetySupervisorClient    safety{};
    IDiagnosticsSinkClient     diag{};
    IOrnithopterVizSinkClient  viz_out{};

    BoxObstacle obstacles[kMaxObs]{};
    uint32_t obstacle_count = 0;

    TrackPoint track_pts[kMaxTrackPts]{};
    uint32_t track_count = 0;

    // Flight & mission state
    float target_airspeed = 9.5f;
    float alt_bias_m = 0.0f;
    bool paused = false;
    bool user_glide_override = false;
    bool gps_jammed = false;
    bool print_summary = false;
    uint32_t tick_count = 0;
    uint32_t scene_sent_stage = 0; // sends obstacles + path points cleanly over SPSC bridge
    uint32_t scene_send_idx = 0;

    // Metrics for headless verification
    double sum_est_err = 0.0;
    double sum_alt_err = 0.0;
    double sum_cte_m = 0.0;
    double sum_airspeed = 0.0;
    double sum_raw_vib = 0.0;
    double sum_filt_vib = 0.0;
    uint32_t gps_updates = 0;
    uint32_t soar_ticks = 0;
    float min_alt_m = 1e9f;
    float max_alt_m = 0.0f;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        plant      = ctx.use<IOrnithopterPlantClient>("plant");
        imu_filter = ctx.use<ISignalFilterClient>("imu_filter");
        estimator  = ctx.use<IStateEstimatorClient>("estimator");
        tf         = ctx.use<ITransformTreeClient>("tf");
        world      = ctx.use<IObstacleWorldClient>("world");
        planner    = ctx.use<IPathPlannerClient>("planner");
        traj_gen   = ctx.use<ITrajectoryGeneratorClient>("traj_gen");
        tracker    = ctx.use<IPathTrackerClient>("tracker");
        pid        = ctx.use<IAxisControllerClient>("pid");
        safety     = ctx.use<ISafetySupervisorClient>("safety");
        diag       = ctx.use<IDiagnosticsSinkClient>("diag");
        viz_out    = ctx.use<IOrnithopterVizSinkClient>("viz_out");

        if (!plant.valid() || !imu_filter.valid() || !estimator.valid() ||
            !tf.valid() || !world.valid() || !planner.valid() ||
            !traj_gen.valid() || !tracker.valid() || !pid.valid() || !safety.valid()) {
            return false;
        }

        target_airspeed = static_cast<float>(cfg.f64("target_airspeed", 9.5));
        print_summary   = cfg.flag("print_summary", false);

        if (!ctx.provide<IOrnithopterUiSink>("ui_in", this)) return false;

        setup_scene_and_plan();
        setup_filters_and_controllers();
        reset_mission(0);
        return true;
    }

    void setup_scene_and_plan() {
        // Populate 3D canyon/valley pillars in ConfigSpace
        world.clear_obstacles();
        world.set_robot_radius(1.6f);

        const BoxObstacle valley_obs[] = {
            { {  0.0f, -26.0f, 10.0f }, { 3.2f, 3.2f, 10.0f } },
            { { 24.0f,   0.0f, 12.0f }, { 3.4f, 3.4f, 12.0f } },
            { { -4.0f,  26.0f, 11.0f }, { 3.6f, 2.8f, 11.0f } },
            { { -26.0f,  2.0f,  9.5f }, { 3.0f, 3.0f,  9.5f } },
            { {  0.0f,   0.0f, 14.0f }, { 4.0f, 4.0f, 14.0f } },
            { { 38.0f,  -8.0f,  8.5f }, { 2.8f, 2.8f,  8.5f } },
        };
        obstacle_count = static_cast<uint32_t>(sizeof(valley_obs) / sizeof(valley_obs[0]));
        for (uint32_t i = 0; i < obstacle_count; ++i) {
            obstacles[i] = valley_obs[i];
            world.add_box(obstacles[i].center, obstacles[i].half_extents);
        }

        // Plan a sweeping 6-anchor avian 3D circuit (~80m x 72m) with realistic turn radii
        const float anchors[7][3] = {
            { -36.0f, -24.0f, 10.0f },
            {   0.0f, -38.0f, 12.0f },
            {  36.0f, -22.0f, 14.0f },
            {  38.0f,  20.0f, 16.0f },
            {   0.0f,  38.0f, 14.5f },
            { -36.0f,  22.0f, 12.0f },
            { -36.0f, -24.0f, 10.0f },
        };

        float stitched_wp[64 * 3]{};
        uint32_t stitched_n = 0;

        for (uint32_t leg = 0; leg < 6; ++leg) {
            PlanRequest req{};
            req.request_id = leg + 1;
            req.max_iterations = 900;
            req.goal_tolerance = 2.0f;
            req.seed = 4201ULL + leg * 97ULL;
            req.simplify = 1;

            PlanResult res{};
            planner.plan(anchors[leg], 3, anchors[leg + 1], 3, req, &res);

            float leg_wp[32 * 3]{};
            uint32_t got = (res.status == 0) ? planner.get_path(leg_wp, 32 * 3) : 0;

            if (got >= 2) {
                uint32_t start_i = (leg == 0) ? 0 : 1;
                // Subsample dense planner paths (e.g. A*) to <= 8 waypoints per leg
                uint32_t stride = (got > 8) ? (got / 6) : 1;
                for (uint32_t i = start_i; i < got && stitched_n < 60; i += stride) {
                    stitched_wp[stitched_n * 3 + 0] = leg_wp[i * 3 + 0];
                    stitched_wp[stitched_n * 3 + 1] = leg_wp[i * 3 + 1];
                    stitched_wp[stitched_n * 3 + 2] = clampf(leg_wp[i * 3 + 2], 7.0f, 20.0f);
                    ++stitched_n;
                }
                // Always include leg endpoint
                if (stitched_n < 62) {
                    uint32_t last = got - 1;
                    float dx = stitched_wp[(stitched_n - 1) * 3 + 0] - leg_wp[last * 3 + 0];
                    float dy = stitched_wp[(stitched_n - 1) * 3 + 1] - leg_wp[last * 3 + 1];
                    if (dx * dx + dy * dy > 1.0f) {
                        stitched_wp[stitched_n * 3 + 0] = leg_wp[last * 3 + 0];
                        stitched_wp[stitched_n * 3 + 1] = leg_wp[last * 3 + 1];
                        stitched_wp[stitched_n * 3 + 2] = clampf(leg_wp[last * 3 + 2], 7.0f, 20.0f);
                        ++stitched_n;
                    }
                }
            } else {
                // Fallback direct anchor if planner returned no path
                if (leg == 0 && stitched_n < 60) {
                    std::memcpy(&stitched_wp[stitched_n * 3], anchors[leg], 3 * sizeof(float));
                    ++stitched_n;
                }
                if (stitched_n < 60) {
                    std::memcpy(&stitched_wp[stitched_n * 3], anchors[leg + 1], 3 * sizeof(float));
                    ++stitched_n;
                }
            }
        }

        // Time-parameterize into a smooth C2/min-jerk trajectory using TrajectoryGeneration@v1
        TrajRequest treq{};
        treq.traj_id = 0;
        treq.dim = 3;
        treq.waypoint_count = stitched_n;
        treq.nominal_speed = target_airspeed;
        treq.limits = TrajLimits{14.0f, 6.0f, 12.0f};
        treq.start_vel_zero = 0;
        treq.end_vel_zero = 0;

        TrajInfo tinfo{};
        bool traj_ok = traj_gen.plan(treq, stitched_wp, stitched_n * 3, nullptr, 0, &tinfo);

        track_count = 0;
        if (traj_ok && tinfo.valid && tinfo.total_duration_s > 0.5f) {
            const uint32_t samples = 96;
            for (uint32_t i = 0; i < samples; ++i) {
                float t = (static_cast<float>(i) / static_cast<float>(samples - 1)) * tinfo.total_duration_s;
                float p[3]{}, v[3]{}, a[3]{};
                TrajSampleMeta meta{};
                if (traj_gen.sample(0, t, p, 3, v, 3, a, 3, &meta)) {
                    TrackPoint tp{};
                    tp.pos = {p[0], p[1], clampf(p[2], 7.0f, 20.0f)};
                    tp.yaw = std::atan2(v[1], v[0]);
                    tp.speed = target_airspeed;
                    track_pts[track_count++] = tp;
                }
            }
        } else {
            for (uint32_t i = 0; i < stitched_n && track_count < kMaxTrackPts; ++i) {
                uint32_t next = (i + 1) % stitched_n;
                TrackPoint tp{};
                tp.pos = {stitched_wp[i * 3 + 0], stitched_wp[i * 3 + 1], stitched_wp[i * 3 + 2]};
                tp.yaw = std::atan2(stitched_wp[next * 3 + 1] - tp.pos.y,
                                    stitched_wp[next * 3 + 0] - tp.pos.x);
                tp.speed = target_airspeed;
                track_pts[track_count++] = tp;
            }
        }

        tracker.set_path(track_pts, track_count);
    }

    void setup_filters_and_controllers() {
        // 6-channel biquad lowpass filters to reject 4-6 Hz wingbeat vibration from IMU
        for (uint32_t ch = 0; ch < 6; ++ch) {
            FilterDesign fd{};
            fd.channel_id = ch;
            fd.kind = 2; // LOWPASS_2ND (biquad)
            fd.order = 1;
            fd.sample_rate_hz = 100.0f;
            fd.cutoff_hz = (ch < 3) ? 2.2f : 3.2f;
            fd.q_factor = 0.7071f;
            fd.initial_value = (ch == 2) ? 9.80665f : 0.0f;
            imu_filter.configure_channel(fd);
        }

        // Static TF frames on the ornithopter body
        TransformSample t_imu{};
        t_imu.parent_frame = kFrameBirdBody;
        t_imu.child_frame  = kFrameImu;
        t_imu.is_static    = 1;
        t_imu.pos          = {0.05f, 0.0f, 0.02f};
        t_imu.quat         = {1.0f, 0.0f, 0.0f, 0.0f};
        tf.set_transform(t_imu);

        TransformSample t_gps{};
        t_gps.parent_frame = kFrameBirdBody;
        t_gps.child_frame  = kFrameGps;
        t_gps.is_static    = 1;
        t_gps.pos          = {-0.12f, 0.0f, 0.06f};
        t_gps.quat         = {1.0f, 0.0f, 0.0f, 0.0f};
        tf.set_transform(t_gps);

        // 5-channel PID bank:
        // Ch 0: Altitude (m) -> target nose-up pitch (rad)
        pid.configure_channel(AxisGains{0, 0.065f, 0.012f, 0.045f, 0.0f, 0.10f, -0.22f, 0.30f, 0.4f, 0.9f, 0});
        // Ch 1: Airspeed (m/s) -> flap freq delta (Hz)
        pid.configure_channel(AxisGains{1, 0.48f,  0.10f,  0.05f,  0.0f, 0.85f, -1.8f,  2.4f,  0.5f, 4.5f, 0});
        // Ch 2: Nose-up pitch (rad) -> elevator (rad)
        pid.configure_channel(AxisGains{2, 0.95f,  0.15f,  0.24f,  0.0f, 0.15f, -0.40f, 0.40f, 0.6f, 3.5f, 0});
        // Ch 3: Roll (rad) -> wing-tuck / asymmetry (rad) — higher authority for crisp 50-deg banks!
        pid.configure_channel(AxisGains{3, 0.85f,  0.08f,  0.18f,  0.0f, 0.15f, -0.55f, 0.55f, 0.6f, 4.0f, 0});
        // Ch 4: Yaw rate (rad/s) -> rudder (rad)
        pid.configure_channel(AxisGains{4, 0.55f,  0.06f,  0.08f,  0.0f, 0.12f, -0.40f, 0.40f, 0.6f, 3.5f, 0});

        // Safety supervisor: geofence + speed + tilt + heartbeats
        safety.register_heartbeat(HeartbeatSpec{kSrcAutopilot, 250, 1});
        safety.register_heartbeat(HeartbeatSpec{kSrcImu,       150, 1});
        safety.register_heartbeat(HeartbeatSpec{kSrcGps,       500, 0}); // GPS timeout => DEGRADED (dead-reckon on IMU!)

        SafetyEnvelope env{};
        env.min_bounds     = {-80.0f, -80.0f,  0.0f};
        env.max_bounds     = { 80.0f,  80.0f, 45.0f};
        env.max_speed_mps  = 24.0f;
        env.max_tilt_rad   = 1.25f; // ~72 deg (allows steep 52-deg avian banking!)
        env.enforce_bounds = 1;
        safety.set_envelope(env);
    }

    void reset_mission(CccTimestampNs now) {
        // Realistic hand-launch takeoff (2.5 m height, 7.2 m/s initial toss, climbing to cruise!)
        CccVec3f p0 = track_count > 0 ? CccVec3f{track_pts[0].pos.x, track_pts[0].pos.y, 2.5f} : CccVec3f{-36.0f, -24.0f, 2.5f};
        float yaw0  = track_count > 0 ? track_pts[0].yaw : -0.35f;
        CccVec3f v0 = {7.2f * std::cos(yaw0), 7.2f * std::sin(yaw0), 1.4f};

        plant.reset(p0, v0, yaw0);
        pid.reset_all();
        for (uint32_t ch = 0; ch < 6; ++ch) {
            imu_filter.reset_channel(ch, (ch == 2) ? 9.80665f : 0.0f);
        }

        RobotState rs{};
        rs.stamp        = now;
        rs.parent_frame = kFrameWorld;
        rs.child_frame  = kFrameBirdBody;
        rs.pos          = p0;
        rs.quat         = {std::cos(0.5f * yaw0), 0.0f, 0.0f, std::sin(0.5f * yaw0)};
        rs.vel_world    = v0;
        rs.pos_var      = {0.25f, 0.25f, 0.25f};
        rs.rot_var      = {0.04f, 0.04f, 0.04f};
        estimator.reset(rs);

        safety.clear_estop(now);
        safety.kick_heartbeat(kSrcAutopilot, now, 1);
        safety.kick_heartbeat(kSrcImu,       now, 1);
        safety.kick_heartbeat(kSrcGps,       now, 1);
        safety.request_mode(2, now); // ARMED
        safety.request_mode(3, now); // ACTIVE

        alt_bias_m = 0.0f;
        user_glide_override = false;
        scene_sent_stage = 0;
        scene_send_idx = 0;

        if (diag.valid()) {
            diag.on_event(DiagEvent{now, kSrcAutopilot, 1, 100, 0, target_airspeed, track_count});
        }
    }

    // IOrnithopterUiSink (receives interactive UI commands from viz_ui)
    bool on_ui_cmd(OrnithopterUiCmd cmd) {
        switch (cmd.action) {
            case 1: paused = !paused; break;
            case 2: reset_mission(cmd.stamp); break;
            case 3:
                plant.inject_gust({-2.5f, 4.2f, 1.4f}, 2.2f);
                if (diag.valid()) {
                    diag.on_event(DiagEvent{cmd.stamp, kSrcAutopilot, 2, 201, 1, 4.2f, 0});
                }
                break;
            case 4: user_glide_override = !user_glide_override; break;
            case 5: alt_bias_m = clampf(alt_bias_m + 2.0f, -4.0f, 8.0f); break;
            case 6: alt_bias_m = clampf(alt_bias_m - 2.0f, -4.0f, 8.0f); break;
            case 7:
                gps_jammed = !gps_jammed;
                if (diag.valid()) {
                    diag.on_event(DiagEvent{cmd.stamp, kSrcGps, gps_jammed ? 2u : 1u, 202, 2, gps_jammed ? 1.0f : 0.0f, 0});
                }
                break;
            default: break;
        }
        return true;
    }

    void tick(ccc::Context& ctx) {
        const CccTimestampNs now = ctx.now_ns();
        const float dt = 0.01f;

        // Stream static scene (obstacles + planned trajectory + thermal columns) to visualizer cleanly at startup
        if (viz_out.valid() && scene_sent_stage < 3) {
            if (scene_sent_stage == 0) {
                if (scene_send_idx < obstacle_count) {
                    OrnithopterVizFrame f{};
                    f.stamp     = now;
                    f.kind      = 1; // OBSTACLE_BOX
                    f.seq       = scene_send_idx;
                    f.total     = obstacle_count;
                    f.pos       = obstacles[scene_send_idx].center;
                    f.vel_world = obstacles[scene_send_idx].half_extents;
                    viz_out.on_viz_frame(f);
                    ++scene_send_idx;
                } else {
                    scene_sent_stage = 1;
                    scene_send_idx = 0;
                }
            } else if (scene_sent_stage == 1) {
                for (uint32_t burst = 0; burst < 4 && scene_send_idx < track_count; ++burst) {
                    OrnithopterVizFrame f{};
                    f.stamp = now;
                    f.kind  = 2; // PATH_POINT
                    f.seq   = scene_send_idx;
                    f.total = track_count;
                    f.pos   = track_pts[scene_send_idx].pos;
                    viz_out.on_viz_frame(f);
                    ++scene_send_idx;
                }
                if (scene_send_idx >= track_count) {
                    scene_sent_stage = 2;
                    scene_send_idx = 0;
                }
            } else if (scene_sent_stage == 2) {
                static const float thermals[3][4] = {
                    {  22.0f, -24.0f, 12.0f, 3.2f },
                    {  26.0f,  22.0f, 12.0f, 3.0f },
                    { -26.0f,  20.0f, 12.0f, 3.2f },
                };
                if (scene_send_idx < 3) {
                    OrnithopterVizFrame f{};
                    f.stamp     = now;
                    f.kind      = 3; // THERMAL_COLUMN
                    f.seq       = scene_send_idx;
                    f.total     = 3;
                    f.pos       = {thermals[scene_send_idx][0], thermals[scene_send_idx][1], 0.0f};
                    f.vel_world = {thermals[scene_send_idx][2], 24.0f, thermals[scene_send_idx][3]};
                    viz_out.on_viz_frame(f);
                    ++scene_send_idx;
                } else {
                    scene_sent_stage = 3;
                }
            }
        }

        OrnithopterState truth{};
        OrnithopterSensors sens{};
        plant.get_state(&truth);
        plant.get_sensors(&sens);

        if (paused) {
            if (viz_out.valid()) {
                RobotState est{};
                estimator.get_state(&est);
                OrnithopterVizFrame f{};
                f.stamp = now;
                f.kind  = 0;
                f.pos   = truth.pos;
                f.quat  = truth.quat;
                f.vel_world = truth.vel_world;
                f.wind_world = truth.wind_world;
                f.flap_phase_rad = truth.flap_phase_rad;
                f.left_flap_rad  = truth.left_flap_rad;
                f.right_flap_rad = truth.right_flap_rad;
                f.left_outer_rad = truth.left_outer_rad;
                f.right_outer_rad = truth.right_outer_rad;
                f.left_twist_rad = truth.left_twist_rad;
                f.right_twist_rad = truth.right_twist_rad;
                f.elevator_rad = truth.elevator_rad;
                f.rudder_rad   = truth.rudder_rad;
                f.lift_n = truth.lift_n;
                f.thrust_n = truth.thrust_n;
                f.drag_n = truth.drag_n;
                f.airspeed_mps = truth.airspeed_mps;
                f.aoa_rad = truth.aoa_rad;
                f.power_w = truth.power_w;
                f.est_pos = est.pos;
                f.est_quat = est.quat;
                f.est_confidence = est.confidence;
                f.paused = 1;
                viz_out.on_viz_frame(f);
            }
            return;
        }

        // 1. Filter raw IMU through biquad_filter_bank (strips 4-6 Hz flapping vibration!)
        float ax_f = 0, ay_f = 0, az_f = 0, gx_f = 0, gy_f = 0, gz_f = 0;
        imu_filter.step(0, sens.accel_raw_mps2.x, &ax_f);
        imu_filter.step(1, sens.accel_raw_mps2.y, &ay_f);
        imu_filter.step(2, sens.accel_raw_mps2.z, &az_f);
        imu_filter.step(3, sens.gyro_raw_rps.x,   &gx_f);
        imu_filter.step(4, sens.gyro_raw_rps.y,   &gy_f);
        imu_filter.step(5, sens.gyro_raw_rps.z,   &gz_f);

        // 2. State estimation: 100 Hz IMU predict + 10 Hz GPS pose/vel fusion in ESKF/EKF
        ImuMeasurement imu_meas{};
        imu_meas.stamp       = now;
        imu_meas.frame_id    = kFrameImu;
        imu_meas.accel_mps2  = {ax_f, ay_f, az_f};
        imu_meas.gyro_rps    = {gx_f, gy_f, gz_f};
        imu_meas.valid_flags = 3;
        estimator.predict_imu(imu_meas, dt);
        safety.kick_heartbeat(kSrcImu, now, 1);

        if (sens.gps_valid && !gps_jammed) {
            PoseMeasurement gps_meas{};
            gps_meas.stamp       = now;
            gps_meas.frame_id    = kFrameWorld;
            gps_meas.pos         = sens.gps_pos;
            gps_meas.quat        = sens.gps_quat;
            gps_meas.vel         = sens.gps_vel;
            gps_meas.pos_std_m   = sens.gps_pos_std_m;
            gps_meas.rot_std_rad = sens.gps_rot_std_rad;
            gps_meas.vel_std_mps = sens.gps_vel_std_mps;
            gps_meas.has_vel     = 1;
            estimator.update_pose(gps_meas);
            safety.kick_heartbeat(kSrcGps, now, 1);
            ++gps_updates;
        }

        RobotState est{};
        estimator.get_state(&est);

        // 3. Update live SE(3) TransformTree (world -> bird_body -> articulated wings/tail)
        tf.set_transform(TransformSample{now, kFrameWorld, kFrameBirdBody, 0, est.pos, est.quat});
        tf.set_transform(TransformSample{now, kFrameBirdBody, kFrameLeftWing,  0, {0.03f,  0.08f, 0.02f}, quat_from_axis_x(truth.left_flap_rad)});
        tf.set_transform(TransformSample{now, kFrameBirdBody, kFrameRightWing, 0, {0.03f, -0.08f, 0.02f}, quat_from_axis_x(-truth.right_flap_rad)});
        tf.set_transform(TransformSample{now, kFrameBirdBody, kFrameTail,      0, {-0.65f, 0.0f,  0.02f}, quat_from_axis_y(truth.elevator_rad)});

        // 4. Safety Supervisor checks
        safety.kick_heartbeat(kSrcAutopilot, now, 1);
        SafetyStatus sstat{};
        safety.check_kinematics(SafetyKinematicSample{now, est.pos, est.vel_world, est.quat});
        safety.evaluate(now, &sstat);

        // 5. Lateral Path Tracking (Pure Pursuit / Stanley) on the planned 3D circuit
        float est_roll = 0, est_pitch = 0, est_yaw = 0;
        quat_to_euler(est.quat, est_roll, est_pitch, est_yaw);
        float est_speed = std::sqrt(
            est.vel_world.x * est.vel_world.x +
            est.vel_world.y * est.vel_world.y +
            est.vel_world.z * est.vel_world.z
        );

        VehicleState vs{};
        vs.stamp    = now;
        vs.pos      = est.pos;
        vs.yaw      = est_yaw;
        vs.speed    = std::max(est_speed, 4.0f);
        vs.yaw_rate = est.omega_body.z;

        TrackingCommand tcmd{};
        tracker.compute(vs, dt, &tcmd);

        // Loop circuit seamlessly when nearing the end
        if (tcmd.finished && track_count > 4) {
            // Re-set path so tracker keeps looping around the valley
            tracker.set_path(track_pts, track_count);
            tracker.compute(vs, dt, &tcmd);
        }

        // Target altitude from the tracked path point + user bias
        float target_alt = clampf(tcmd.target_point.z + alt_bias_m, 6.0f, 24.0f);

        // Autonomous thermal soaring: glide/soar when inside a warm updraft with good altitude & speed!
        bool in_thermal = (truth.wind_world.z > 1.0f);
        bool auto_soar = in_thermal && (est.pos.z >= target_alt - 1.5f) && (est_speed > 7.5f);
        bool glide_active = user_glide_override || auto_soar;
        if (glide_active && (est.pos.z < 5.5f || est_speed < 6.2f)) {
            glide_active = false; // auto-resume flapping before stall/ground!
        }

        uint32_t flight_mode = 2; // CRUISE
        if (sstat.estop_latched || sstat.mode >= 5) {
            flight_mode = 4; // SAFETY_RECOVERY
        } else if (tick_count < 250 && est.pos.z < 7.5f) {
            flight_mode = 0; // LAUNCH
        } else if (glide_active) {
            flight_mode = 3; // SOAR/GLIDE
        } else if (target_alt - est.pos.z > 1.2f) {
            flight_mode = 1; // CLIMB
        }

        // 6. Multi-channel PID Flight Control (pid_bank_rt)
        AxisOutput alt_out{}, spd_out{}, pitch_out{}, roll_out{}, yaw_out{};

        // Ch 0: Altitude -> desired pitch angle
        pid.step_channel(AxisSetpoint{0, target_alt, 0.04f, est.pos.z, est.vel_world.z, 1, dt}, &alt_out);
        float pitch_cmd = alt_out.command;
        if (glide_active) {
            pitch_cmd = clampf(pitch_cmd - 0.05f, -0.18f, 0.10f);
        }

        // Curvature-aware speed regulation: slow down slightly in sharp turns to tighten turn radius (R ~ V^2)!
        float turn_slowdown = clampf(std::fabs(tcmd.curvature_cmd) * 18.0f, 0.0f, 2.2f);
        float desired_speed = clampf(target_airspeed - turn_slowdown, 7.0f, 11.5f);

        // Ch 1: Airspeed -> flap frequency delta
        pid.step_channel(AxisSetpoint{1, desired_speed, 0.0f, est_speed, 0.0f, 0, dt}, &spd_out);
        float climb_boost = clampf((target_alt - est.pos.z) * 0.28f, -0.5f, 1.6f);
        float flap_freq = clampf(4.6f + spd_out.command + climb_boost, 3.0f, 7.0f);
        float flap_amp  = clampf(0.50f + 0.06f * climb_boost + 0.04f * spd_out.command, 0.34f, 0.74f);

        // Ch 2: Nose-up pitch (rad) -> elevator (rad, + = nose up)
        // Note: in body frame (+X fwd, +Y left, +Z up), +euler_pitch / +omega_y is nose-DOWN.
        float est_pitch_up = -est_pitch;
        float est_pitch_rate_up = -est.omega_body.y;
        pid.step_channel(AxisSetpoint{2, pitch_cmd, 0.0f, est_pitch_up, est_pitch_rate_up, 1, dt}, &pitch_out);

        // Ch 3: Coordinated steep avian bank (up to 52 deg!) using asymmetric wing tuck + tail twist
        float yaw_rate_cmd = clampf(tcmd.yaw_rate_cmd, -1.15f, 1.15f);
        float bank_cmd = clampf(-std::atan((est_speed * yaw_rate_cmd) / 9.80665f), -0.90f, 0.90f);
        pid.step_channel(AxisSetpoint{3, bank_cmd, 0.0f, est_roll, est.omega_body.x, 1, dt}, &roll_out);

        // Ch 4: Yaw rate -> rudder
        pid.step_channel(AxisSetpoint{4, yaw_rate_cmd, 0.0f, est.omega_body.z, 0.0f, 0, dt}, &yaw_out);

        OrnithopterCmd cmd{};
        cmd.flap_freq_hz        = glide_active ? 0.0f : flap_freq;
        cmd.flap_amp_rad        = glide_active ? 0.0f : flap_amp;
        cmd.wing_pitch_bias_rad = clampf(0.02f + 0.08f * (target_alt - est.pos.z) * 0.1f, -0.05f, 0.08f);
        cmd.elevator_rad        = pitch_out.command;
        cmd.rudder_rad          = yaw_out.command;
        cmd.roll_asym_rad       = roll_out.command;
        cmd.glide_mode          = glide_active ? 1u : 0u;

        // Step the 6-DOF flapping-wing plant
        plant.step(now, cmd, dt);
        plant.get_state(&truth);

        // Metrics accumulation
        float ex = est.pos.x - truth.pos.x;
        float ey = est.pos.y - truth.pos.y;
        float ez = est.pos.z - truth.pos.z;
        float est_err = std::sqrt(ex * ex + ey * ey + ez * ez);
        sum_est_err  += est_err;
        sum_alt_err  += std::fabs(truth.pos.z - target_alt);
        sum_cte_m    += std::fabs(tcmd.cross_track_error);
        sum_airspeed += truth.airspeed_mps;
        sum_raw_vib  += std::fabs(sens.accel_raw_mps2.z - 9.80665f);
        sum_filt_vib += std::fabs(az_f - 9.80665f);
        if (glide_active) ++soar_ticks;
        if (truth.pos.z < min_alt_m) min_alt_m = truth.pos.z;
        if (truth.pos.z > max_alt_m) max_alt_m = truth.pos.z;
        ++tick_count;

        if (print_summary && (tick_count == 1000 || tick_count == 2000 || tick_count == 3000)) {
            double inv = 1.0 / static_cast<double>(tick_count);
            std::printf(
                "[ORNITHOPTER] ticks=%u alt=[%.2f,%.2f]m cte=%.2fm alt_err=%.2fm spd=%.2fm/s "
                "ESKF_err=%.3fm soar=%u vib=%.2f->%.2f safety=%u\n",
                tick_count, min_alt_m, max_alt_m, sum_cte_m * inv, sum_alt_err * inv, sum_airspeed * inv,
                sum_est_err * inv, soar_ticks, sum_raw_vib * inv, sum_filt_vib * inv, sstat.mode
            );
            std::fflush(stdout);
        }

        // Stream live telemetry to OpenGL visualizer over lock-free SPSC bridge
        if (viz_out.valid()) {
            OrnithopterVizFrame f{};
            f.stamp           = now;
            f.kind            = 0;
            f.seq             = tick_count;
            f.pos             = truth.pos;
            f.quat            = truth.quat;
            f.vel_world       = truth.vel_world;
            f.wind_world      = truth.wind_world;
            f.flap_phase_rad  = truth.flap_phase_rad;
            f.left_flap_rad   = truth.left_flap_rad;
            f.right_flap_rad  = truth.right_flap_rad;
            f.left_outer_rad  = truth.left_outer_rad;
            f.right_outer_rad = truth.right_outer_rad;
            f.left_twist_rad  = truth.left_twist_rad;
            f.right_twist_rad = truth.right_twist_rad;
            f.elevator_rad    = truth.elevator_rad;
            f.rudder_rad      = truth.rudder_rad;
            f.flap_freq_hz    = cmd.flap_freq_hz;
            f.lift_n          = truth.lift_n;
            f.thrust_n        = truth.thrust_n;
            f.drag_n          = truth.drag_n;
            f.airspeed_mps    = truth.airspeed_mps;
            f.aoa_rad         = truth.aoa_rad;
            f.power_w         = truth.power_w;
            f.est_pos         = est.pos;
            f.est_quat        = est.quat;
            f.est_confidence  = est.confidence;
            f.est_pos_err_m   = est_err;
            f.gps_pos         = sens.gps_pos;
            f.gps_fresh       = (sens.gps_valid && !gps_jammed) ? 1u : 0u;
            f.accel_z_raw     = sens.accel_raw_mps2.z;
            f.accel_z_filt    = az_f;
            f.target_pos      = {tcmd.target_point.x, tcmd.target_point.y, target_alt};
            f.flight_mode     = flight_mode;
            f.safety_mode     = sstat.mode;
            f.glide_active    = glide_active ? 1u : 0u;
            f.paused          = 0;
            viz_out.on_viz_frame(f);
        }
    }
};

CCC_REGISTER_PLUGIN(OrnithopterAutopilot)
