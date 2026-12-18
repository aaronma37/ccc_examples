#include "ccc/plugin_cpp.hpp"
#include "motion_control.h"
#include "obstacle_map.h"
#include "range_scan.h"
#include "sim_control.h"
#include "viz_stream.h"
#include "world_scene.h"

#include <cmath>
#include <cstdint>

using namespace world_scene::v1;
using namespace range_scan::v1;
using namespace obstacle_map::v1;
using namespace motion_control::v1;
using namespace sim_control::v1;
using namespace viz_stream::v1;

namespace {
constexpr uint32_t kMaxAgents = 8;
constexpr uint32_t kMaxRollout = 16;

constexpr uint32_t kAgentColors[kMaxAgents] = {
    0x38BDF8FFu, // Cyan-blue
    0xF97316FFu, // Orange
    0xA855F7FFu, // Purple
    0x22C55EFFu, // Emerald
    0xF43F5EFFu, // Rose
    0xEAB308FFu, // Amber
    0x14B8A6FFu, // Teal
    0xEC4899FFu, // Pink
};

constexpr uint32_t kVizBeginFrame = 0;
constexpr uint32_t kVizEntity     = 1;
constexpr uint32_t kVizRay        = 2;
constexpr uint32_t kVizSegment    = 3;
constexpr uint32_t kVizEndFrame   = 4;
} // namespace

// Deterministic RT orchestrator driving multi-rate sensing, perception,
// local collision avoidance, physics integration, and synchronized VizStream output.
struct SimOrchestrator {
    static constexpr const char* kName = "sim_orchestrator";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("world",      WORLD_SCENE_V1_CONTRACT_REF),
            ccc::uses("scanner",    RANGE_SCAN_V1_CONTRACT_REF),
            ccc::uses("perception", OBSTACLE_MAP_V1_CONTRACT_REF),
            ccc::uses("navigator",  MOTION_CONTROL_V1_CONTRACT_REF),
            ccc::uses("viz",        VIZ_STREAM_V1_CONTRACT_REF),
            ccc::provides("control_api", SIM_CONTROL_V1_CONTRACT_REF)
        );
    }

    IWorldSimClient world;
    IRangeScannerClient scanner;
    IObstaclePerceptionClient perception;
    ILocalNavigatorClient navigator;
    IVizSinkClient viz;

    float dt_s = 0.01f;
    int64_t perc_decimate = 4; // 25 Hz perception
    int64_t nav_decimate  = 2; // 50 Hz local avoidance
    int64_t viz_decimate  = 4; // 25 Hz viz telemetry
    int64_t tick_idx = 0;

    // Live simulation playback control state (driven by SimControl@v1)
    bool paused = false;
    float speed_scale = 1.0f;
    float step_accum = 0.0f;
    uint32_t pending_steps = 0;
    bool force_viz_refresh = false;
    ccc::Context ctx{nullptr};

    // Cache latest nav rollouts & avoidance flags for synchronized viz streaming
    NavCommand last_cmd[kMaxAgents]{};
    RolloutPoint last_rollout[kMaxAgents][kMaxRollout]{};
    uint32_t last_rollout_n[kMaxAgents]{};
    ScanHeader last_scan[kMaxAgents]{};

    bool init(ccc::Context& c, ccc::Config& cfg) {
        ctx        = c;
        world      = c.use<IWorldSimClient>("world");
        scanner    = c.use<IRangeScannerClient>("scanner");
        perception = c.use<IObstaclePerceptionClient>("perception");
        navigator  = c.use<ILocalNavigatorClient>("navigator");
        viz        = c.use<IVizSinkClient>("viz");

        dt_s          = static_cast<float>(cfg.f64("dt_s", 0.01));
        perc_decimate = cfg.i64("perc_decimate", 4);
        nav_decimate  = cfg.i64("nav_decimate", 2);
        viz_decimate  = cfg.i64("viz_decimate", 4);
        if (perc_decimate < 1) perc_decimate = 1;
        if (nav_decimate  < 1) nav_decimate  = 1;
        if (viz_decimate  < 1) viz_decimate  = 1;

        return world.valid() && scanner.valid() && perception.valid() &&
               navigator.valid() && viz.valid() &&
               c.provide<ISimControlSink>("control_api", this);
    }

    bool on_control(SimControlCmd cmd) {
        if (cmd.action == 0u) { // SET_PLAYBACK
            paused = (cmd.paused != 0u);
            if (cmd.speed_scale >= 0.20f && cmd.speed_scale <= 8.0f) {
                speed_scale = cmd.speed_scale;
            }
        } else if (cmd.action == 1u) { // STEP_ONCE
            uint32_t n = cmd.param > 0u ? cmd.param : 1u;
            if (n > 20u) n = 20u;
            pending_steps += n;
        } else if (cmd.action == 2u) { // REWIND
            float sec = cmd.speed_scale > 0.1f ? cmd.speed_scale : 2.0f;
            (void)world.rewind_seconds(sec);
            force_viz_refresh = true;
        } else if (cmd.action == 3u) { // RESET
            (void)world.reset_world();
            tick_idx = 0;
            step_accum = 0.0f;
            force_viz_refresh = true;
        }
        return true;
    }

    void emit_viz_frame(ccc::Context& ctx, const WorldCounts& counts) {
        const uint64_t now = ctx.now_ns();
        const uint32_t n_agents = counts.agent_count < kMaxAgents ? counts.agent_count : kMaxAgents;

        AgentState agents[kMaxAgents]{};
        for (uint32_t i = 0; i < n_agents; ++i) {
            (void)world.get_agent(i, &agents[i]);
        }

        // Compute minimum inter-agent separation for HUD metrics
        float min_sep = 99.0f;
        for (uint32_t i = 0; i < n_agents; ++i) {
            for (uint32_t k = i + 1; k < n_agents; ++k) {
                float dx = agents[i].pos.x - agents[k].pos.x;
                float dy = agents[i].pos.y - agents[k].pos.y;
                float dz = agents[i].pos.z - agents[k].pos.z;
                float d = std::sqrt(dx*dx + dy*dy + dz*dz);
                if (d < min_sep) min_sep = d;
            }
        }

        uint32_t total_tracks = 0;
        for (uint32_t i = 0; i < n_agents; ++i) {
            MapSummary ms{};
            if (perception.get_summary(i, &ms)) total_tracks += ms.track_count;
        }

        // 1. BEGIN_FRAME
        const float world_time_s = static_cast<float>(counts.step_idx) * dt_s;
        VizPacket beg{};
        beg.stamp = now;
        beg.kind = kVizBeginFrame;
        beg.id = counts.step_idx;
        beg.subtype = n_agents;
        beg.flags = total_tracks;
        beg.p0 = { world_time_s, min_sep, static_cast<float>(counts.collision_count) };
        (void)viz.on_packet(beg);

        // 2. Ground-truth world obstacles (layer = 0)
        for (uint32_t j = 0; j < counts.obstacle_count; ++j) {
            WorldObstacle o{};
            if (!world.get_obstacle(j, &o)) continue;
            VizPacket p{};
            p.stamp = now;
            p.kind = kVizEntity;
            p.id = 1000u + o.obstacle_id;
            p.subtype = (o.shape_type == 0) ? 1u : (o.shape_type == 1 ? 2u : 3u);
            p.layer = 0u; // ground truth
            p.flags = o.is_dynamic;
            p.rgba = o.is_dynamic ? 0xEF4444AAu : 0x64748BAAu;
            p.p0 = o.pos;
            p.p1 = o.half_extents;
            p.q0 = { 1, 0, 0, 0 };
            (void)viz.on_packet(p);
        }

        // 3. Agents, goals, LiDAR rays, perceived tracks, and planned trajectories
        for (uint32_t i = 0; i < n_agents; ++i) {
            const AgentState& a = agents[i];
            const uint32_t col = kAgentColors[i % kMaxAgents];

            // Quadrotor entity (layer = 0)
            VizPacket qp{};
            qp.stamp = now;
            qp.kind = kVizEntity;
            qp.id = i;
            qp.subtype = 0u; // quadrotor
            qp.layer = 0u;
            qp.flags = last_cmd[i].in_avoidance;
            qp.rgba = col;
            qp.f0 = world_time_s; // used for rotor spin phase
            qp.p0 = a.pos;
            qp.p1 = a.vel;
            qp.q0 = a.quat;
            (void)viz.on_packet(qp);

            // Goal marker (subtype = 4)
            VizPacket gp{};
            gp.stamp = now;
            gp.kind = kVizEntity;
            gp.id = 500u + i;
            gp.subtype = 4u;
            gp.layer = 0u;
            gp.flags = i; // owner_id
            gp.rgba = col;
            gp.p0 = a.goal_pos;
            gp.p1 = { a.radius_m, a.radius_m, 0.05f };
            gp.q0 = { 1, 0, 0, 0 };
            (void)viz.on_packet(gp);

            // LiDAR rays (stream middle/hit rays cleanly)
            const uint32_t rcount = last_scan[i].ray_count;
            for (uint32_t r = 0; r < rcount; ++r) {
                RaySample rs{};
                if (!scanner.get_ray(i, r, &rs)) continue;
                // Stream all hits + every 2nd miss ray so bandwidth stays super crisp
                if (!rs.hit && (r % 2 != 0)) continue;
                VizPacket rp{};
                rp.stamp = now;
                rp.kind = kVizRay;
                rp.id = i;
                rp.subtype = rs.hit_kind;
                rp.flags = rs.hit;
                rp.f0 = rs.range_m;
                rp.p0 = last_scan[i].sensor_pos;
                rp.p1 = rs.hit_pos;
                (void)viz.on_packet(rp);
            }

            // Perceived obstacle tracks (layer = 1)
            MapSummary ms{};
            if (perception.get_summary(i, &ms)) {
                for (uint32_t t = 0; t < ms.track_count; ++t) {
                    PerceivedTrack tr{};
                    if (!perception.get_track(i, t, &tr)) continue;
                    VizPacket tp{};
                    tp.stamp = now;
                    tp.kind = kVizEntity;
                    tp.id = 2000u + i * 64u + tr.track_id;
                    tp.subtype = tr.is_agent ? 2u : 1u; // sphere for tracked agent, cylinder for obstacle
                    tp.layer = 1u; // perceived!
                    tp.flags = i;  // owner_id (for per-drone focus filtering!)
                    tp.rgba = tr.is_agent ? 0xF59E0BFFu : 0x10B981FFu;
                    tp.f0 = tr.confidence;
                    tp.p0 = tr.pos;
                    tp.p1 = { tr.radius_m, tr.radius_m, tr.height_m * 0.5f };
                    tp.q0 = { 1, 0, 0, 0 };
                    (void)viz.on_packet(tp);

                    // Velocity vector of moving perceived tracks
                    float vspd = std::sqrt(tr.vel.x*tr.vel.x + tr.vel.y*tr.vel.y + tr.vel.z*tr.vel.z);
                    if (vspd > 0.25f) {
                        VizPacket vp{};
                        vp.stamp = now;
                        vp.kind = kVizSegment;
                        vp.id = i;
                        vp.subtype = 3u; // velocity vector
                        vp.rgba = 0xFBBF24FFu;
                        vp.f0 = 2.0f;
                        vp.p0 = tr.pos;
                        vp.p1 = { tr.pos.x + tr.vel.x * 0.8f, tr.pos.y + tr.vel.y * 0.8f, tr.pos.z + tr.vel.z * 0.8f };
                        (void)viz.on_packet(vp);
                    }
                }
            }

            // Planned rollout polyline segments
            const uint32_t rn = last_rollout_n[i];
            CccVec3f prev = a.pos;
            for (uint32_t k = 0; k < rn; ++k) {
                VizPacket sp{};
                sp.stamp = now;
                sp.kind = kVizSegment;
                sp.id = i;
                sp.subtype = 1u; // planned trajectory
                sp.rgba = col;
                sp.f0 = 2.2f;
                sp.p0 = prev;
                sp.p1 = last_rollout[i][k].pos;
                (void)viz.on_packet(sp);
                prev = last_rollout[i][k].pos;
            }

            // Avoidance tension links between close agents
            for (uint32_t k = i + 1; k < n_agents; ++k) {
                float dx = a.pos.x - agents[k].pos.x;
                float dy = a.pos.y - agents[k].pos.y;
                float dz = a.pos.z - agents[k].pos.z;
                float d = std::sqrt(dx*dx + dy*dy + dz*dz);
                if (d < 3.2f) {
                    VizPacket lp{};
                    lp.stamp = now;
                    lp.kind = kVizSegment;
                    lp.id = i;
                    lp.subtype = 2u; // avoidance link
                    lp.rgba = (d < 1.6f) ? 0xEF4444FFu : 0xF59E0BCCu;
                    lp.f0 = 2.0f;
                    lp.p0 = a.pos;
                    lp.p1 = agents[k].pos;
                    (void)viz.on_packet(lp);
                }
            }
        }

        // 4. END_FRAME
        VizPacket endp{};
        endp.stamp = now;
        endp.kind = kVizEndFrame;
        endp.id = counts.step_idx;
        (void)viz.on_packet(endp);
    }

    void run_sense_perc_nav(uint32_t n_agents, bool do_perc, bool do_nav) {
        if (do_perc) {
            const float perc_dt = dt_s * static_cast<float>(perc_decimate);
            for (uint32_t i = 0; i < n_agents; ++i) {
                ScanHeader hdr{};
                if (!scanner.scan_agent(i, &hdr)) continue;
                last_scan[i] = hdr;

                (void)perception.begin_scan(i, hdr.stamp, perc_dt);
                for (uint32_t r = 0; r < hdr.ray_count; ++r) {
                    RaySample rs{};
                    if (!scanner.get_ray(i, r, &rs)) continue;
                    RayInput ri{};
                    ri.stamp = hdr.stamp;
                    ri.agent_id = i;
                    ri.sensor_pos = hdr.sensor_pos;
                    ri.hit_pos = rs.hit_pos;
                    ri.range_m = rs.range_m;
                    ri.hit = rs.hit;
                    ri.hit_kind = rs.hit_kind;
                    (void)perception.push_ray(ri);
                }
                (void)perception.end_scan(i);
            }
        }

        if (do_nav) {
            const float nav_dt = dt_s * static_cast<float>(nav_decimate);
            for (uint32_t i = 0; i < n_agents; ++i) {
                AgentState ego{};
                if (!world.get_agent(i, &ego)) continue;

                NavAgentInput inp{};
                inp.stamp = ego.stamp;
                inp.agent_id = i;
                inp.pos = ego.pos;
                inp.vel = ego.vel;
                inp.goal_pos = ego.goal_pos;
                inp.radius_m = ego.radius_m;
                inp.max_speed_mps = ego.max_speed_mps;
                inp.max_accel_mps2 = ego.max_accel_mps2;
                inp.dt_s = nav_dt;
                (void)navigator.begin_agent(inp);

                MapSummary ms{};
                if (perception.get_summary(i, &ms)) {
                    for (uint32_t t = 0; t < ms.track_count; ++t) {
                        PerceivedTrack tr{};
                        if (!perception.get_track(i, t, &tr)) continue;
                        NavObstacleInput no{};
                        no.track_id = tr.track_id;
                        no.is_agent = tr.is_agent;
                        no.pos = tr.pos;
                        no.vel = tr.vel;
                        no.radius_m = tr.radius_m;
                        no.height_m = tr.height_m;
                        no.confidence = tr.confidence;
                        (void)navigator.push_obstacle(i, no);
                    }
                }

                NavCommand cmd{};
                if (navigator.compute_command(i, &cmd)) {
                    last_cmd[i] = cmd;
                    uint32_t rn = cmd.rollout_count < kMaxRollout ? cmd.rollout_count : kMaxRollout;
                    last_rollout_n[i] = rn;
                    for (uint32_t k = 0; k < rn; ++k) {
                        (void)navigator.get_rollout_point(i, k, &last_rollout[i][k]);
                    }
                    AgentControl ac{};
                    ac.agent_id = i;
                    ac.vel_des = cmd.vel_des;
                    ac.accel_ff = cmd.accel_ff;
                    ac.yaw_des = cmd.yaw_des;
                    (void)world.apply_control(ac);
                }
            }
        }
    }

    void tick(ccc::Context& c) {
        WorldCounts counts{};
        if (!world.get_counts(&counts)) return;
        const uint32_t n_agents = counts.agent_count < kMaxAgents ? counts.agent_count : kMaxAgents;

        // Immediate refresh after REWIND or RESET (works even while paused!)
        if (force_viz_refresh) {
            force_viz_refresh = false;
            run_sense_perc_nav(n_agents, true, true);
            if (world.get_counts(&counts)) emit_viz_frame(c, counts);
            return;
        }

        // Determine how many physics steps to execute this RT tick
        uint32_t steps_to_run = 0;
        if (paused) {
            if (pending_steps > 0) {
                steps_to_run = pending_steps;
                pending_steps = 0;
            } else {
                return; // Truly paused on physics_rt!
            }
        } else {
            step_accum += speed_scale;
            steps_to_run = static_cast<uint32_t>(step_accum);
            step_accum -= static_cast<float>(steps_to_run);
            if (steps_to_run > 4u) steps_to_run = 4u; // Bound RT work per tick
        }

        bool need_viz = false;
        for (uint32_t s = 0; s < steps_to_run; ++s) {
            run_sense_perc_nav(
                n_agents,
                (tick_idx % perc_decimate) == 0,
                (tick_idx % nav_decimate) == 0
            );
            (void)world.step(dt_s);
            ++tick_idx;
            if ((tick_idx % viz_decimate) == 0 || paused) {
                need_viz = true;
            }
        }

        if (need_viz && world.get_counts(&counts)) {
            emit_viz_frame(c, counts);
        }
    }
};

CCC_REGISTER_PLUGIN(SimOrchestrator)
