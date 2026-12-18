#include "ccc/plugin_cpp.hpp"
#include "geom3d.h"
#include "world_scene.h"

#include <cmath>
#include <cstdint>

using namespace world_scene::v1;

namespace {
constexpr uint32_t kMaxAgents = 8;
constexpr uint32_t kMaxObstacles = 32;
constexpr uint32_t kMaxCheckpoints = 96; // 24s @ 4 Hz checkpoints (zero-heap static ring)
constexpr uint32_t kCheckpointEverySteps = 25; // 0.25s @ 100 Hz
constexpr float kPi = 3.14159265358979323846f;
constexpr float kGravity = 9.81f;

struct DynamicObsPatrol {
    GeomVec3 base_pos;
    GeomVec3 amp;
    float freq_rad;
    float phase_rad;
};

struct AgentInternal {
    AgentState state{};
    AgentControl cmd{};
    bool has_cmd = false;
    GeomVec3 home_pos{};
    GeomVec3 target_pos{};
};

struct WorldCheckpoint {
    uint32_t step_idx = 0;
    uint32_t collision_count = 0;
    float sim_time_s = 0.0f;
    float dwell_timer_s = 0.0f;
    bool swapped_phase = false;
    AgentInternal agents[kMaxAgents]{};
    WorldObstacle obstacles[kMaxObstacles]{};
};
} // namespace

// Passive MEM_STATIC_ONLY 3D multi-agent world simulator.
// Supports configurable static + patrolling dynamic obstacles and tilt-coupled
// 6-DOF quadrotor dynamics.
struct MultiAgentWorld {
    static constexpr const char* kName = "multi_agent_world";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;

    static constexpr auto interfaces() {
        return ccc::interfaces(ccc::provides("world_api", WORLD_SCENE_V1_CONTRACT_REF));
    }

    ccc::Context ctx{nullptr};
    uint32_t agent_count = 6;
    uint32_t obstacle_count = 0;
    uint32_t step_idx = 0;
    uint32_t collision_count = 0;
    float sim_time_s = 0.0f;
    float dwell_timer_s = 0.0f;
    bool swapped_phase = false;
    bool auto_loop = true;

    AgentInternal agents[kMaxAgents]{};
    WorldObstacle obstacles[kMaxObstacles]{};
    DynamicObsPatrol patrols[kMaxObstacles]{};

    WorldCheckpoint initial_cp{};
    WorldCheckpoint cp_ring[kMaxCheckpoints]{};
    uint32_t cp_head = 0;
    uint32_t cp_count = 0;

    void capture_checkpoint(WorldCheckpoint& cp) const {
        cp.step_idx = step_idx;
        cp.collision_count = collision_count;
        cp.sim_time_s = sim_time_s;
        cp.dwell_timer_s = dwell_timer_s;
        cp.swapped_phase = swapped_phase;
        for (uint32_t i = 0; i < kMaxAgents; ++i) cp.agents[i] = agents[i];
        for (uint32_t j = 0; j < kMaxObstacles; ++j) cp.obstacles[j] = obstacles[j];
    }

    void restore_checkpoint(const WorldCheckpoint& cp) {
        step_idx = cp.step_idx;
        collision_count = cp.collision_count;
        sim_time_s = cp.sim_time_s;
        dwell_timer_s = cp.dwell_timer_s;
        swapped_phase = cp.swapped_phase;
        for (uint32_t i = 0; i < kMaxAgents; ++i) agents[i] = cp.agents[i];
        for (uint32_t j = 0; j < kMaxObstacles; ++j) obstacles[j] = cp.obstacles[j];
    }

    void push_checkpoint() {
        capture_checkpoint(cp_ring[cp_head]);
        cp_head = (cp_head + 1u) % kMaxCheckpoints;
        if (cp_count < kMaxCheckpoints) ++cp_count;
    }

    void add_cylinder(float x, float y, float z, float r, float half_h) {
        if (obstacle_count >= kMaxObstacles) return;
        WorldObstacle& o = obstacles[obstacle_count];
        o.obstacle_id = obstacle_count;
        o.shape_type = 0;
        o.is_dynamic = 0;
        o.pos = { x, y, z };
        o.vel = { 0.0f, 0.0f, 0.0f };
        o.half_extents = { r, r, half_h };
        ++obstacle_count;
    }

    void add_box(float x, float y, float z, float hx, float hy, float hz) {
        if (obstacle_count >= kMaxObstacles) return;
        WorldObstacle& o = obstacles[obstacle_count];
        o.obstacle_id = obstacle_count;
        o.shape_type = 2;
        o.is_dynamic = 0;
        o.pos = { x, y, z };
        o.vel = { 0.0f, 0.0f, 0.0f };
        o.half_extents = { hx, hy, hz };
        ++obstacle_count;
    }

    void add_dynamic_sphere(float bx, float by, float bz, float r,
                            float ax, float ay, float az, float freq_rad, float phase) {
        if (obstacle_count >= kMaxObstacles) return;
        WorldObstacle& o = obstacles[obstacle_count];
        o.obstacle_id = obstacle_count;
        o.shape_type = 1;
        o.is_dynamic = 1;
        o.pos = { bx + ax * std::sin(phase), by + ay * std::sin(phase), bz + az * std::sin(phase) };
        o.vel = { 0.0f, 0.0f, 0.0f };
        o.half_extents = { r, r, r };
        patrols[obstacle_count] = { { bx, by, bz }, { ax, ay, az }, freq_rad, phase };
        ++obstacle_count;
    }

    void setup_scenario(int64_t scenario, float arena_r, float cruise_z,
                        float max_speed, float max_accel, int64_t dyn_count) {
        obstacle_count = 0;
        const float agent_r = 0.42f;

        if (scenario == 1) {
            // Corridor bottleneck: 2 groups of N/2 drones crossing through a narrow 3D arch
            uint32_t half = agent_count / 2;
            for (uint32_t i = 0; i < agent_count; ++i) {
                bool left = (i < half);
                uint32_t slot = left ? i : (i - half);
                float y = ((float)slot - 0.5f * (float)(half > 0 ? half - 1 : 0)) * 2.4f;
                float x = left ? -arena_r : arena_r;
                float z = cruise_z + (slot % 2 == 0 ? 0.0f : 0.45f);
                AgentInternal& a = agents[i];
                a.home_pos = { x, y, z };
                a.target_pos = { -x, -y, cruise_z + (slot % 2 == 0 ? 0.45f : 0.0f) };
                a.state.agent_id = i;
                a.state.pos = { x, y, z };
                a.state.vel = { 0, 0, 0 };
                a.state.quat = { 1, 0, 0, 0 };
                a.state.omega = { 0, 0, 0 };
                a.state.goal_pos = { a.target_pos.x, a.target_pos.y, a.target_pos.z };
                a.state.radius_m = agent_r;
                a.state.max_speed_mps = max_speed;
                a.state.max_accel_mps2 = max_accel;
            }
            // Canyon walls forming a 3.6m wide gate at x=0
            add_box(0.0f,  5.5f, 2.5f, 0.8f, 3.6f, 2.5f);
            add_box(0.0f, -5.5f, 2.5f, 0.8f, 3.6f, 2.5f);
            // Offset pillars before and after the gate
            add_cylinder(-4.2f,  2.2f, 2.5f, 0.75f, 2.5f);
            add_cylinder(-4.2f, -2.2f, 2.5f, 0.75f, 2.5f);
            add_cylinder( 4.2f,  2.2f, 2.5f, 0.75f, 2.5f);
            add_cylinder( 4.2f, -2.2f, 2.5f, 0.75f, 2.5f);
            if (dyn_count > 0) {
                add_dynamic_sphere(0.0f, 0.0f, cruise_z, 0.72f, 0.0f, 1.1f, 0.7f, 0.65f, 0.0f);
            }
        } else {
            // Scenario 0 (Default): Antipodal Swap through Unknown Pillar Forest + Dynamic Hazards
            for (uint32_t i = 0; i < agent_count; ++i) {
                float ang = (2.0f * kPi * (float)i) / (float)agent_count;
                float x = arena_r * std::cos(ang);
                float y = arena_r * std::sin(ang);
                float z = cruise_z + ((i % 2 == 0) ? -0.25f : 0.25f);
                AgentInternal& a = agents[i];
                a.home_pos = { x, y, z };
                a.target_pos = { -x, -y, cruise_z + ((i % 2 == 0) ? 0.25f : -0.25f) };
                a.state.agent_id = i;
                a.state.pos = { x, y, z };
                a.state.vel = { 0, 0, 0 };
                a.state.quat = { 1, 0, 0, 0 };
                a.state.omega = { 0, 0, 0 };
                a.state.goal_pos = { a.target_pos.x, a.target_pos.y, a.target_pos.z };
                a.state.radius_m = agent_r;
                a.state.max_speed_mps = max_speed;
                a.state.max_accel_mps2 = max_accel;
            }

            if (scenario == 0) {
                // Cluttered pillar forest (rich 3D obstacle field with clear navigable corridors)
                add_cylinder( 0.0f,  0.0f, 2.6f, 0.90f, 2.6f); // Center tower
                add_cylinder( 3.6f,  2.1f, 2.5f, 0.68f, 2.5f);
                add_cylinder(-3.6f, -2.1f, 2.5f, 0.68f, 2.5f);
                add_cylinder(-3.5f,  2.4f, 2.5f, 0.65f, 2.5f);
                add_cylinder( 3.5f, -2.4f, 2.5f, 0.65f, 2.5f);
                add_cylinder( 0.4f,  4.8f, 2.4f, 0.62f, 2.4f);
                add_cylinder(-0.4f, -4.8f, 2.4f, 0.62f, 2.4f);
                add_cylinder( 5.8f, -0.3f, 2.4f, 0.58f, 2.4f);
                add_cylinder(-5.8f,  0.3f, 2.4f, 0.58f, 2.4f);
                add_cylinder( 4.6f,  5.2f, 2.3f, 0.55f, 2.3f);
                add_cylinder(-4.6f, -5.2f, 2.3f, 0.55f, 2.3f);

                if (dyn_count >= 1) {
                    add_dynamic_sphere( 2.2f, -0.4f, cruise_z + 0.1f, 0.68f, 0.0f, 3.0f, 0.35f, 0.55f, 0.0f);
                }
                if (dyn_count >= 2) {
                    add_dynamic_sphere(-2.2f,  0.4f, cruise_z - 0.1f, 0.68f, 0.0f, 3.0f, 0.35f, 0.55f, kPi);
                }
            }
        }
    }

    bool init(ccc::Context& c, ccc::Config& cfg) {
        ctx = c;
        int64_t n = cfg.i64("agent_count", 6);
        if (n < 1) n = 1;
        if (n > (int64_t)kMaxAgents) n = (int64_t)kMaxAgents;
        agent_count = static_cast<uint32_t>(n);

        int64_t scenario = cfg.i64("scenario", 0);
        float arena_r = static_cast<float>(cfg.f64("arena_radius_m", 9.5));
        float cruise_z = static_cast<float>(cfg.f64("cruise_alt_m", 2.4));
        float max_speed = static_cast<float>(cfg.f64("max_speed_mps", 3.2));
        float max_accel = static_cast<float>(cfg.f64("max_accel_mps2", 6.5));
        int64_t dyn_count = cfg.i64("dynamic_obstacles", 2);
        auto_loop = (cfg.i64("auto_loop", 1) != 0);

        setup_scenario(scenario, arena_r, cruise_z, max_speed, max_accel, dyn_count);
        for (uint32_t i = 0; i < agent_count; ++i) {
            agents[i].state.stamp = c.now_ns();
        }
        capture_checkpoint(initial_cp);
        cp_head = 0;
        cp_count = 0;
        push_checkpoint();
        return c.provide<IWorldSim>("world_api", this);
    }

    bool get_counts(WorldCounts* out_counts) {
        if (!out_counts) return false;
        out_counts->agent_count = agent_count;
        out_counts->obstacle_count = obstacle_count;
        out_counts->step_idx = step_idx;
        out_counts->collision_count = collision_count;
        return true;
    }

    bool get_agent(uint32_t agent_id, AgentState* out_agent) {
        if (!out_agent || agent_id >= agent_count) return false;
        *out_agent = agents[agent_id].state;
        return true;
    }

    bool get_obstacle(uint32_t obstacle_idx, WorldObstacle* out_obs) {
        if (!out_obs || obstacle_idx >= obstacle_count) return false;
        *out_obs = obstacles[obstacle_idx];
        return true;
    }

    bool apply_control(AgentControl cmd) {
        if (cmd.agent_id >= agent_count) return false;
        agents[cmd.agent_id].cmd = cmd;
        agents[cmd.agent_id].has_cmd = true;
        return true;
    }

    bool step(float dt_s) {
        if (dt_s <= 0.0f) return false;
        sim_time_s += dt_s;
        ++step_idx;
        const uint64_t now = ctx.now_ns();

        // 1. Update dynamic patrolling obstacles
        for (uint32_t j = 0; j < obstacle_count; ++j) {
            if (!obstacles[j].is_dynamic) continue;
            const DynamicObsPatrol& p = patrols[j];
            const float arg = p.freq_rad * sim_time_s + p.phase_rad;
            const float s = std::sin(arg);
            const float c = std::cos(arg);
            obstacles[j].pos = {
                p.base_pos.x + p.amp.x * s,
                p.base_pos.y + p.amp.y * s,
                p.base_pos.z + p.amp.z * s
            };
            obstacles[j].vel = {
                p.amp.x * p.freq_rad * c,
                p.amp.y * p.freq_rad * c,
                p.amp.z * p.freq_rad * c
            };
        }

        // 2. Step each quadrotor with smooth tilt-coupled 6-DOF kinematics
        uint32_t arrived_count = 0;
        for (uint32_t i = 0; i < agent_count; ++i) {
            AgentInternal& a = agents[i];
            AgentState& st = a.state;

            GeomVec3 vel = { st.vel.x, st.vel.y, st.vel.z };
            GeomVec3 vel_des = a.has_cmd
                ? GeomVec3{ a.cmd.vel_des.x, a.cmd.vel_des.y, a.cmd.vel_des.z }
                : GeomVec3{ 0.0f, 0.0f, 0.0f };
            GeomVec3 accel_ff = a.has_cmd
                ? GeomVec3{ a.cmd.accel_ff.x, a.cmd.accel_ff.y, a.cmd.accel_ff.z }
                : GeomVec3{ 0.0f, 0.0f, 0.0f };

            // Velocity tracking PD + slight linear drag
            const float kp_v = 3.8f;
            GeomVec3 accel = {
                kp_v * (vel_des.x - vel.x) + accel_ff.x - 0.12f * vel.x,
                kp_v * (vel_des.y - vel.y) + accel_ff.y - 0.12f * vel.y,
                kp_v * (vel_des.z - vel.z) + accel_ff.z - 0.12f * vel.z
            };
            accel = geom3d_clamp_len(accel, st.max_accel_mps2);

            vel = geom3d_add(vel, geom3d_scale(accel, dt_s));
            vel = geom3d_clamp_len(vel, st.max_speed_mps);

            st.pos.x += vel.x * dt_s;
            st.pos.y += vel.y * dt_s;
            st.pos.z += vel.z * dt_s;
            if (st.pos.z < 0.6f) { st.pos.z = 0.6f; if (vel.z < 0.0f) vel.z = 0.0f; }
            if (st.pos.z > 5.2f) { st.pos.z = 5.2f; if (vel.z > 0.0f) vel.z = 0.0f; }
            st.vel = { vel.x, vel.y, vel.z };

            // Compute desired attitude quaternion aligning body +Z with (accel + g)
            GeomVec3 thrust_vec = { accel.x, accel.y, accel.z + kGravity };
            float yaw = a.has_cmd ? a.cmd.yaw_des : 0.0f;
            GeomQuat q_cur = { st.quat.w, st.quat.x, st.quat.y, st.quat.z };
            GeomQuat q_des = geom3d_quat_from_up_yaw(thrust_vec, yaw);
            GeomQuat q_next = geom3d_quat_nlerp(q_cur, q_des, 1.0f - std::exp(-10.0f * dt_s));
            st.quat = { q_next.w, q_next.x, q_next.y, q_next.z };
            st.stamp = now;

            GeomVec3 p_cur = { st.pos.x, st.pos.y, st.pos.z };
            GeomVec3 p_goal = { st.goal_pos.x, st.goal_pos.y, st.goal_pos.z };
            if (geom3d_dist(p_cur, p_goal) < 0.75f) {
                ++arrived_count;
            }
        }

        // 3. Collision detection (ground truth safety audit)
        for (uint32_t i = 0; i < agent_count; ++i) {
            GeomVec3 pi = { agents[i].state.pos.x, agents[i].state.pos.y, agents[i].state.pos.z };
            float ri = agents[i].state.radius_m;

            for (uint32_t k = i + 1; k < agent_count; ++k) {
                GeomVec3 pk = { agents[k].state.pos.x, agents[k].state.pos.y, agents[k].state.pos.z };
                float min_d = ri + agents[k].state.radius_m;
                if (geom3d_dist(pi, pk) < min_d * 0.92f) {
                    ++collision_count;
                }
            }

            for (uint32_t j = 0; j < obstacle_count; ++j) {
                const WorldObstacle& o = obstacles[j];
                if (o.shape_type == 0) { // cylinder
                    float dx = pi.x - o.pos.x;
                    float dy = pi.y - o.pos.y;
                    float dz = std::fabs(pi.z - o.pos.z);
                    if (dz < o.half_extents.z + ri &&
                        std::sqrt(dx*dx + dy*dy) < (o.half_extents.x + ri) * 0.92f) {
                        ++collision_count;
                    }
                } else if (o.shape_type == 1) { // sphere
                    GeomVec3 po = { o.pos.x, o.pos.y, o.pos.z };
                    if (geom3d_dist(pi, po) < (o.half_extents.x + ri) * 0.92f) {
                        ++collision_count;
                    }
                } else { // box
                    float cx = std::fmax(o.pos.x - o.half_extents.x, std::fmin(pi.x, o.pos.x + o.half_extents.x));
                    float cy = std::fmax(o.pos.y - o.half_extents.y, std::fmin(pi.y, o.pos.y + o.half_extents.y));
                    float cz = std::fmax(o.pos.z - o.half_extents.z, std::fmin(pi.z, o.pos.z + o.half_extents.z));
                    float d = std::sqrt((pi.x-cx)*(pi.x-cx) + (pi.y-cy)*(pi.y-cy) + (pi.z-cz)*(pi.z-cz));
                    if (d < ri * 0.92f) {
                        ++collision_count;
                    }
                }
            }
        }

        // 4. Continuous demo loop: once all agents arrive, swap goals back after 1.5s dwell
        if (auto_loop && arrived_count == agent_count) {
            dwell_timer_s += dt_s;
            if (dwell_timer_s >= 1.5f) {
                dwell_timer_s = 0.0f;
                swapped_phase = !swapped_phase;
                for (uint32_t i = 0; i < agent_count; ++i) {
                    GeomVec3 g = swapped_phase ? agents[i].home_pos : agents[i].target_pos;
                    agents[i].state.goal_pos = { g.x, g.y, g.z };
                }
            }
        } else {
            dwell_timer_s = 0.0f;
        }

        if ((step_idx % kCheckpointEverySteps) == 0) {
            push_checkpoint();
        }

        return true;
    }

    bool rewind_seconds(float seconds) {
        if (cp_count <= 1) {
            restore_checkpoint(initial_cp);
            cp_head = 0;
            cp_count = 0;
            push_checkpoint();
            return true;
        }
        uint32_t back = static_cast<uint32_t>(std::round(seconds / 0.25f));
        if (back < 1u) back = 1u;
        if (back >= cp_count) back = cp_count - 1u;

        // Latest checkpoint is at (cp_head - 1); rewind `back` slots before it
        uint32_t idx = (cp_head + kMaxCheckpoints - 1u - back) % kMaxCheckpoints;
        restore_checkpoint(cp_ring[idx]);
        // Truncate future checkpoints after the rewound point
        cp_head = (idx + 1u) % kMaxCheckpoints;
        cp_count -= back;
        return true;
    }

    bool reset_world() {
        restore_checkpoint(initial_cp);
        cp_head = 0;
        cp_count = 0;
        push_checkpoint();
        return true;
    }
};

CCC_REGISTER_PLUGIN(MultiAgentWorld)
