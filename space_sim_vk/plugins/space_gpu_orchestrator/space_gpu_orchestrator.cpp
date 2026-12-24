#include "ccc/plugin_cpp.hpp"
#include "space_world_api.h"
#include "space_viz.h"
#include "space_ctrl.h"
#include "orbital_c99.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace space_world_api::v1;
using namespace space_viz::v1;
using namespace space_ctrl::v1;

namespace {

inline CccVec3f v_sub(CccVec3f a, CccVec3f b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline float v_dot(CccVec3f a, CccVec3f b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline CccVec3f v_cross(CccVec3f a, CccVec3f b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline CccVec3f v_norm(CccVec3f a) {
    float n = std::sqrt(v_dot(a, a) + 1e-12f);
    return {a.x / n, a.y / n, a.z / n};
}
inline CccVec3f q_rot(CccQuatf q, CccVec3f v) {
    CccVec3f qv{q.x, q.y, q.z};
    CccVec3f t = v_cross(qv, v);
    t = {t.x * 2.0f, t.y * 2.0f, t.z * 2.0f};
    CccVec3f qt = v_cross(qv, t);
    return {v.x + t.x * q.w + qt.x, v.y + t.y * q.w + qt.y, v.z + t.z * q.w + qt.z};
}
inline CccVec3f q_rot_inv(CccQuatf q, CccVec3f v) {
    return q_rot({-q.x, -q.y, -q.z, q.w}, v);
}

} // namespace

struct SpaceGpuOrchestrator {
    static constexpr const char* kName = "space_gpu_orchestrator";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("world", SPACE_WORLD_API_V1_CONTRACT_REF),
            ccc::uses_optional("viz_out", SPACE_VIZ_V1_CONTRACT_REF),
            ccc::provides("ctrl_in", SPACE_CTRL_V1_CONTRACT_REF)
        );
    }

    ISpaceWorldClient   world{};
    ISpaceVizSinkClient viz_out{};
    OrbShipState        init_ship{};
    OrbArena            arena{};

    float    dt_s = 0.01f;
    uint32_t substeps = 2;
    uint32_t log_every = 25;
    uint32_t test_snap_tick = 0;
    uint32_t test_fork_tick = 0;
    bool     enable_pid = false;
    uint32_t tick_count = 0;
    bool     branch_active = false;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        world   = ctx.use<ISpaceWorldClient>("world");
        viz_out = ctx.use<ISpaceVizSinkClient>("viz_out");
        dt_s = static_cast<float>(cfg.f64("dt_s", 0.01));
        substeps = static_cast<uint32_t>(cfg.i64("substeps", 2));
        log_every = static_cast<uint32_t>(cfg.i64("log_every", 25));
        test_snap_tick = static_cast<uint32_t>(cfg.i64("test_snap_tick", 0));
        test_fork_tick = static_cast<uint32_t>(cfg.i64("test_fork_tick", 0));
        enable_pid = cfg.i64("enable_pid", 0) != 0;

        orbital_init_binary_slalom(&init_ship, &arena);
        return ctx.provide<ISpaceCtrlSink>("ctrl_in", this);
    }

    bool on_ctrl(const SpaceCtrlCmd& cmd) {
        if (!world.valid()) return false;
        switch (cmd.kind) {
            case 1: // Bullet-time snapshot + fork
                world.snapshot_hero_vram();
                world.fork_all_from_snapshot();
                branch_active = !branch_active;
                break;
            case 3: // Inject RCS fault
                world.inject_hero_rcs_fault(cmd.arg_u32);
                break;
            case 4: // Reset
                world.reset_world();
                tick_count = 0;
                branch_active = false;
                break;
            default:
                break;
        }
        return true;
    }

    void run_pid_controller(const SpaceHeroTelemetry& tel) {
        uint32_t gidx = std::min(tel.next_gate_idx, arena.gate_count - 1);
        OrbVec3 gpos = arena.gates[gidx].pos;
        CccVec3f target{gpos.x, gpos.y, gpos.z};
        CccVec3f to_gate = v_sub(target, tel.pos);
        float dist = std::sqrt(v_dot(to_gate, to_gate) + 1e-6f);
        CccVec3f dir = v_norm(to_gate);

        // Desired velocity along gate direction (22 m/s)
        CccVec3f des_vel{dir.x * 22.0f, dir.y * 22.0f, dir.z * 22.0f};
        CccVec3f dv = v_sub(des_vel, tel.vel);
        CccVec3f thrust_dir = (std::sqrt(v_dot(dv, dv)) > 1.5f) ? v_norm(dv) : dir;

        // Attitude PD in body frame to align body +X with thrust_dir
        CccVec3f aim_body = q_rot_inv(tel.quat, thrust_dir);
        CccVec3f err_axis = v_cross({1.0f, 0.0f, 0.0f}, aim_body);

        float wx = std::clamp(28.0f * err_axis.x - 14.0f * tel.omega.x, -25.0f, 25.0f);
        float wy = std::clamp(28.0f * err_axis.y - 14.0f * tel.omega.y, -25.0f, 25.0f);
        float wz = std::clamp(28.0f * err_axis.z - 14.0f * tel.omega.z, -25.0f, 25.0f);

        // Fire RCS assist if attitude error is large
        uint16_t rcs = 0;
        if (err_axis.z > 0.15f) rcs |= (1u << 0);
        if (err_axis.z < -0.15f) rcs |= (1u << 1);
        if (err_axis.y > 0.15f) rcs |= (1u << 2);
        if (err_axis.y < -0.15f) rcs |= (1u << 3);

        float align = std::max(0.0f, aim_body.x);
        float dv_mag = std::sqrt(v_dot(dv, dv));
        float thr = std::clamp(align * (dv_mag / 18.0f), 0.0f, (dist > 15.0f) ? 0.75f : 0.45f);
        float gy = std::clamp(err_axis.z * 0.2f, -0.2f, 0.2f);
        float gp = std::clamp(-err_axis.y * 0.2f, -0.2f, 0.2f);

        world.set_hero_cmd(thr, gp, gy, wx, wy, wz, rcs);
    }

    bool tick(ccc::Context& ctx) {
        if (!world.valid()) return false;

        if (test_snap_tick > 0 && tick_count == test_snap_tick) {
            world.snapshot_hero_vram();
            ctx.info("space_gpu_orchestrator: VRAM hero snapshot captured");
        }
        if (test_fork_tick > 0 && tick_count == test_fork_tick) {
            world.fork_all_from_snapshot();
            ctx.info("space_gpu_orchestrator: forked all envs from VRAM snapshot");
        }

        SpaceHeroTelemetry tel{};
        if (enable_pid && world.get_hero_telemetry(&tel, 1)) {
            orbital_update_arena(&arena, tel.sim_time_s);
            run_pid_controller(tel);
        }

        if (!world.step_batch(dt_s, substeps)) return false;
        tick_count += 1;

        if (viz_out.valid() && world.get_hero_telemetry(&tel, 1)) {
            orbital_update_arena(&arena, tel.sim_time_s);
            SpaceVizFrame vf{};
            vf.stamp = tel.stamp;
            vf.step_idx = tel.step_idx;
            vf.sim_time_s = tel.sim_time_s;
            vf.ship_pos = tel.pos;
            vf.ship_vel = tel.vel;
            vf.ship_quat = tel.quat;
            vf.ship_omega = tel.omega;
            vf.wheel_h = tel.wheel_h;
            vf.gimbal[0] = tel.gimbal[0];
            vf.gimbal[1] = tel.gimbal[1];
            vf.throttle_act = tel.throttle_act;
            vf.rcs_bits = tel.rcs_bits;
            vf.rcs_fault_mask = tel.rcs_fault_mask;
            vf.fuel_kg = tel.fuel_kg;
            vf.gates_cleared = tel.gates_cleared;
            vf.gate_total = arena.gate_count;
            vf.score = tel.score;
            vf.branch_active = branch_active ? 1 : 0;
            vf.active_envs = tel.env_count;
            vf.rl_step_ms = tel.gpu_step_ms;
            vf.body_count = arena.body_count;
            vf.gate_count = arena.gate_count;
            for (uint32_t i = 0; i < arena.body_count && i < 8; ++i) {
                const auto& b = arena.bodies[i];
                vf.bodies[i] = {{b.pos.x, b.pos.y, b.pos.z}, b.radius, b.mu, (b.j2 > 0.0f) ? 1u : 0u};
            }
            for (uint32_t i = 0; i < arena.gate_count && i < 16; ++i) {
                const auto& g = arena.gates[i];
                uint32_t st = (i < tel.next_gate_idx) ? 2u : ((i == tel.next_gate_idx) ? 1u : 0u);
                vf.gates[i] = {{g.pos.x, g.pos.y, g.pos.z}, {g.quat.x, g.quat.y, g.quat.z, g.quat.w}, g.radius, g.gate_flags, st};
            }
            viz_out.on_frame(vf);
        }

        if (log_every > 0 && (tick_count % log_every) == 0) {
            SpaceWorldMetrics m{};
            if (world.get_metrics(&m, 1)) {
                char buf[192];
                std::snprintf(buf, sizeof(buf),
                              "tick=%u t=%.2fs envs=%u gates=%u score=%.1f fuel=%.2fkg gpu=%.3fms",
                              m.step_idx, m.sim_time_s, m.env_count,
                              m.hero_gates_cleared, m.hero_score, m.hero_fuel_kg, m.gpu_step_ms);
                ctx.info(buf);
            }
        }
        return true;
    }
};

CCC_REGISTER_PLUGIN(SpaceGpuOrchestrator)
