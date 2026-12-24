#include "ccc/plugin_cpp.hpp"
#include "space_world_api.h"
#include "vk_context.h"
#include "orbital_c99.h"
#include "space_step_spv.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace space_world_api::v1;
using namespace vk_context::v1;

namespace {

constexpr uint32_t kMaxEnvs = 65536;

struct alignas(16) GpuShipState {
    float    pos_fuel[4];
    float    vel_thr[4];
    float    quat[4];
    float    omega_therm[4];
    float    wheel_h_score[4];
    float    gimbal_pad[4];
    uint32_t flags[4];
    uint32_t meta[4];
};
static_assert(sizeof(GpuShipState) == 128, "GpuShipState must be 128 bytes");

struct alignas(16) GpuGravityBody {
    float pos_mu[4];
    float vel_j2[4];
    float orb[4];
};
static_assert(sizeof(GpuGravityBody) == 48, "GpuGravityBody must be 48 bytes");

struct alignas(16) GpuRingGate {
    float    pos_r[4];
    float    quat[4];
    float    orb[4];
    uint32_t flags_pad[4];
};
static_assert(sizeof(GpuRingGate) == 64, "GpuRingGate must be 64 bytes");

struct alignas(16) GpuSpaceCmd {
    float    main_gimbal[4];
    float    wheel_torque[4];
    uint32_t rcs_bits_pad[4];
};
static_assert(sizeof(GpuSpaceCmd) == 48, "GpuSpaceCmd must be 48 bytes");

struct StepPushConst {
    uint32_t env_count;
    uint32_t body_count;
    uint32_t gate_count;
    uint32_t substeps;
    float    dt_s;
    float    sim_time_s;
    uint32_t mode;
};
static_assert(sizeof(StepPushConst) == 28, "StepPushConst must be 28 bytes");

GpuShipState to_gpu_ship(const OrbShipState& s, uint32_t env_id) {
    GpuShipState g{};
    g.pos_fuel[0] = s.pos.x; g.pos_fuel[1] = s.pos.y; g.pos_fuel[2] = s.pos.z; g.pos_fuel[3] = s.fuel_kg;
    g.vel_thr[0]  = s.vel.x; g.vel_thr[1]  = s.vel.y; g.vel_thr[2]  = s.vel.z; g.vel_thr[3]  = s.throttle_act;
    g.quat[0]     = s.quat.x; g.quat[1] = s.quat.y; g.quat[2] = s.quat.z; g.quat[3] = s.quat.w;
    g.omega_therm[0] = s.omega.x; g.omega_therm[1] = s.omega.y; g.omega_therm[2] = s.omega.z; g.omega_therm[3] = s.thermal;
    g.wheel_h_score[0] = s.wheel_h.x; g.wheel_h_score[1] = s.wheel_h.y; g.wheel_h_score[2] = s.wheel_h.z; g.wheel_h_score[3] = s.score;
    g.gimbal_pad[0] = s.gimbal[0]; g.gimbal_pad[1] = s.gimbal[1];
    g.flags[0] = s.rcs_fault_mask;
    g.flags[1] = s.next_gate_idx;
    g.flags[2] = s.gates_cleared;
    g.flags[3] = s.crashed;
    g.meta[0]  = env_id;
    return g;
}

} // namespace

struct SpaceSimVk {
    static constexpr const char* kName = "space_sim_vk";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("vk", VK_CONTEXT_V1_CONTRACT_REF),
            ccc::provides("world_api", SPACE_WORLD_API_V1_CONTRACT_REF)
        );
    }

    IVkContextClient vk{};
    uint32_t env_count = 2048;
    uint32_t body_count = 0;
    uint32_t gate_count = 0;
    uint32_t step_idx = 0;
    float    sim_time_s = 0.0f;
    float    snap_time_s = 0.0f;
    uint32_t snap_step_idx = 0;
    float    last_gpu_ms = 0.0f;

    uint64_t ships_ssbo  = 0;
    uint64_t bodies_ssbo = 0;
    uint64_t gates_ssbo  = 0;
    uint64_t cmds_ssbo   = 0;
    uint64_t snap_ssbo   = 0;
    uint64_t step_pipe   = 0;

    std::vector<GpuShipState>   host_ships;
    std::vector<GpuGravityBody> host_bodies;
    std::vector<GpuRingGate>    host_gates;
    std::vector<GpuSpaceCmd>    host_cmds;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        vk = ctx.use<IVkContextClient>("vk");
        env_count = static_cast<uint32_t>(std::clamp<int64_t>(cfg.i64("env_count", 2048), 1, kMaxEnvs));
        return ctx.provide<ISpaceWorld>("world_api", this);
    }

    void build_initial_scene() {
        OrbShipState hero{};
        OrbArena arena{};
        orbital_init_binary_slalom(&hero, &arena);

        body_count = arena.body_count;
        gate_count = arena.gate_count;

        host_ships.resize(env_count);
        for (uint32_t i = 0; i < env_count; ++i) {
            host_ships[i] = to_gpu_ship(hero, i);
        }

        host_bodies.assign(ORB_MAX_BODIES, GpuGravityBody{});
        for (uint32_t i = 0; i < body_count; ++i) {
            const auto& b = arena.bodies[i];
            host_bodies[i].pos_mu[0] = b.pos.x; host_bodies[i].pos_mu[1] = b.pos.y;
            host_bodies[i].pos_mu[2] = b.pos.z; host_bodies[i].pos_mu[3] = b.mu;
            host_bodies[i].vel_j2[0] = b.vel.x; host_bodies[i].vel_j2[1] = b.vel.y;
            host_bodies[i].vel_j2[2] = b.vel.z; host_bodies[i].vel_j2[3] = b.j2;
            host_bodies[i].orb[0] = b.radius; host_bodies[i].orb[1] = b.orbit_radius;
            host_bodies[i].orb[2] = b.orbit_omega; host_bodies[i].orb[3] = b.orbit_phase0;
        }

        host_gates.assign(ORB_MAX_GATES, GpuRingGate{});
        for (uint32_t i = 0; i < gate_count; ++i) {
            const auto& g = arena.gates[i];
            host_gates[i].pos_r[0] = g.pos.x; host_gates[i].pos_r[1] = g.pos.y;
            host_gates[i].pos_r[2] = g.pos.z; host_gates[i].pos_r[3] = g.radius;
            host_gates[i].quat[0] = g.quat.x; host_gates[i].quat[1] = g.quat.y;
            host_gates[i].quat[2] = g.quat.z; host_gates[i].quat[3] = g.quat.w;
            host_gates[i].orb[0] = g.req_bank_rad; host_gates[i].orb[1] = g.orbit_radius;
            host_gates[i].orb[2] = g.orbit_omega; host_gates[i].orb[3] = g.orbit_phase0;
            host_gates[i].flags_pad[0] = g.gate_flags;
        }

        host_cmds.assign(env_count, GpuSpaceCmd{});
    }

    bool on_thread_start(ccc::Context& ctx) {
        if (!vk.valid() || !vk.is_ready()) {
            ctx.error("space_sim_vk: vk_context_svc not ready on gpu_compute thread");
            return false;
        }

        build_initial_scene();

        ships_ssbo  = vk.create_buffer({sizeof(GpuShipState) * env_count, 2u, 0u});
        bodies_ssbo = vk.create_buffer({sizeof(GpuGravityBody) * ORB_MAX_BODIES, 2u, 0u});
        gates_ssbo  = vk.create_buffer({sizeof(GpuRingGate) * ORB_MAX_GATES, 2u, 0u});
        cmds_ssbo   = vk.create_buffer({sizeof(GpuSpaceCmd) * env_count, 2u, 0u});
        snap_ssbo   = vk.create_buffer({sizeof(GpuShipState), 2u, 0u});

        if (!ships_ssbo || !bodies_ssbo || !gates_ssbo || !cmds_ssbo || !snap_ssbo) {
            ctx.error("space_sim_vk: failed to allocate VRAM SSBOs");
            return false;
        }

        vk.upload_words(ships_ssbo, 0, reinterpret_cast<const uint32_t*>(host_ships.data()),
                        (sizeof(GpuShipState) * env_count) / sizeof(uint32_t));
        vk.upload_words(bodies_ssbo, 0, reinterpret_cast<const uint32_t*>(host_bodies.data()),
                        (sizeof(GpuGravityBody) * ORB_MAX_BODIES) / sizeof(uint32_t));
        vk.upload_words(gates_ssbo, 0, reinterpret_cast<const uint32_t*>(host_gates.data()),
                        (sizeof(GpuRingGate) * ORB_MAX_GATES) / sizeof(uint32_t));
        vk.upload_words(cmds_ssbo, 0, reinterpret_cast<const uint32_t*>(host_cmds.data()),
                        (sizeof(GpuSpaceCmd) * env_count) / sizeof(uint32_t));
        vk.upload_words(snap_ssbo, 0, reinterpret_cast<const uint32_t*>(&host_ships[0]),
                        sizeof(GpuShipState) / sizeof(uint32_t));

        step_pipe = vk.create_compute_pipeline(
            kSpaceStepSpv, kSpaceStepSpv_COUNT, 5u, sizeof(StepPushConst), false
        );
        if (!step_pipe) {
            ctx.error("space_sim_vk: failed to create space_step compute pipeline");
            return false;
        }

        char msg[160];
        std::snprintf(msg, sizeof(msg), "space_sim_vk: initialized %u envs, %u bodies, %u gates in VRAM",
                      env_count, body_count, gate_count);
        ctx.info(msg);
        return true;
    }

    void on_thread_stop(ccc::Context&) {
        if (vk.valid()) {
            if (step_pipe)   vk.destroy_pipeline(step_pipe);
            if (ships_ssbo)  vk.destroy_buffer(ships_ssbo);
            if (bodies_ssbo) vk.destroy_buffer(bodies_ssbo);
            if (gates_ssbo)  vk.destroy_buffer(gates_ssbo);
            if (cmds_ssbo)   vk.destroy_buffer(cmds_ssbo);
            if (snap_ssbo)   vk.destroy_buffer(snap_ssbo);
        }
        step_pipe = ships_ssbo = bodies_ssbo = gates_ssbo = cmds_ssbo = snap_ssbo = 0;
    }

    uint16_t last_hero_rcs_bits = 0;

    bool dispatch_mode(float dt_s, uint32_t substeps, uint32_t mode) {
        if (!vk.valid() || !step_pipe) return false;
        const uint64_t bufs[5] = {ships_ssbo, bodies_ssbo, gates_ssbo, cmds_ssbo, snap_ssbo};
        StepPushConst pc{env_count, body_count, gate_count, substeps, dt_s, sim_time_s, mode};
        uint32_t push_words[sizeof(StepPushConst) / 4];
        std::memcpy(push_words, &pc, sizeof(pc));
        const uint32_t groups = (mode == 2u || mode == 3u) ? 1u : ((env_count + 63u) / 64u);
        if (!vk.dispatch_compute(step_pipe, bufs, 5, push_words, 7, groups, 1, 1)) return false;
        last_gpu_ms = vk.submit_and_wait_ms();
        return last_gpu_ms >= 0.0f;
    }

    // Tier-2 VRAM snapshot hooks
    bool save_state(CccWriteBuffer* out) {
        if (!out || !out->data || !vk.valid() || !ships_ssbo) return false;
        const size_t ships_bytes = sizeof(GpuShipState) * env_count;
        const size_t total = sizeof(step_idx) + sizeof(sim_time_s) + ships_bytes;
        if (out->size + total > out->capacity) return false;
        vk.download_words(ships_ssbo, 0, reinterpret_cast<uint32_t*>(host_ships.data()),
                          ships_bytes / sizeof(uint32_t));
        auto write_pod = [&](const void* src, size_t n) {
            std::memcpy(out->data + out->size, src, n);
            out->size += n;
        };
        write_pod(&step_idx, sizeof(step_idx));
        write_pod(&sim_time_s, sizeof(sim_time_s));
        write_pod(host_ships.data(), ships_bytes);
        return true;
    }

    bool load_state(CccReadBuffer* in) {
        if (!in || !in->data || !vk.valid() || !ships_ssbo) return false;
        const size_t ships_bytes = sizeof(GpuShipState) * env_count;
        const size_t total = sizeof(step_idx) + sizeof(sim_time_s) + ships_bytes;
        if (in->offset + total > in->size) return false;
        auto read_pod = [&](void* dst, size_t n) {
            std::memcpy(dst, in->data + in->offset, n);
            in->offset += n;
        };
        read_pod(&step_idx, sizeof(step_idx));
        read_pod(&sim_time_s, sizeof(sim_time_s));
        read_pod(host_ships.data(), ships_bytes);
        return vk.upload_words(ships_ssbo, 0, reinterpret_cast<const uint32_t*>(host_ships.data()),
                               ships_bytes / sizeof(uint32_t));
    }

    // ---- ISpaceWorld implementation ----
    bool get_gpu_buffers(SpaceGpuBuffers* out_bufs, size_t len) {
        if (!out_bufs || len == 0) return false;
        out_bufs[0] = {ships_ssbo, bodies_ssbo, gates_ssbo, cmds_ssbo, snap_ssbo,
                       env_count, body_count, gate_count};
        return true;
    }

    bool step_batch(float dt_s, uint32_t substeps) {
        if (!dispatch_mode(dt_s, substeps, 0u)) return false;
        sim_time_s += dt_s * static_cast<float>(substeps);
        step_idx += 1;
        return true;
    }

    bool snapshot_hero_vram() {
        snap_time_s = sim_time_s;
        snap_step_idx = step_idx;
        return dispatch_mode(0.0f, 0u, 2u);
    }

    bool restore_hero_vram() {
        sim_time_s = snap_time_s;
        step_idx = snap_step_idx;
        return dispatch_mode(0.0f, 0u, 3u);
    }

    bool fork_all_from_snapshot() {
        sim_time_s = snap_time_s;
        step_idx = snap_step_idx;
        return dispatch_mode(0.0f, 0u, 1u);
    }

    bool reset_world() {
        if (!vk.valid() || !ships_ssbo) return false;
        step_idx = 0;
        sim_time_s = 0.0f;
        last_hero_rcs_bits = 0;
        build_initial_scene();
        vk.upload_words(ships_ssbo, 0, reinterpret_cast<const uint32_t*>(host_ships.data()),
                        (sizeof(GpuShipState) * env_count) / sizeof(uint32_t));
        vk.upload_words(cmds_ssbo, 0, reinterpret_cast<const uint32_t*>(host_cmds.data()),
                        (sizeof(GpuSpaceCmd) * env_count) / sizeof(uint32_t));
        return true;
    }

    bool inject_hero_rcs_fault(uint32_t fault_mask) {
        if (!vk.valid() || !ships_ssbo) return false;
        vk.download_words(ships_ssbo, 0, reinterpret_cast<uint32_t*>(&host_ships[0]),
                          sizeof(GpuShipState) / sizeof(uint32_t));
        host_ships[0].flags[0] |= fault_mask;
        return vk.upload_words(ships_ssbo, 0, reinterpret_cast<const uint32_t*>(&host_ships[0]),
                               sizeof(GpuShipState) / sizeof(uint32_t));
    }

    bool set_hero_cmd(float throttle, float gx, float gy, float wx, float wy, float wz, uint16_t rcs_bits) {
        if (!vk.valid() || !cmds_ssbo) return false;
        last_hero_rcs_bits = rcs_bits;
        GpuSpaceCmd c{};
        c.main_gimbal[0] = throttle; c.main_gimbal[1] = gx; c.main_gimbal[2] = gy;
        c.wheel_torque[0] = wx; c.wheel_torque[1] = wy; c.wheel_torque[2] = wz;
        c.rcs_bits_pad[0] = rcs_bits;
        return vk.upload_words(cmds_ssbo, 0, reinterpret_cast<const uint32_t*>(&c),
                               sizeof(GpuSpaceCmd) / sizeof(uint32_t));
    }

    bool get_metrics(SpaceWorldMetrics* out_metrics, size_t len) {
        if (!out_metrics || len == 0 || !vk.valid() || !ships_ssbo) return false;
        vk.download_words(ships_ssbo, 0, reinterpret_cast<uint32_t*>(&host_ships[0]),
                          sizeof(GpuShipState) / sizeof(uint32_t));
        const auto& h = host_ships[0];
        out_metrics[0] = {
            static_cast<uint64_t>(sim_time_s * 1e9),
            step_idx,
            sim_time_s,
            env_count,
            h.flags[2],
            h.wheel_h_score[3],
            h.pos_fuel[3],
            static_cast<uint8_t>(h.flags[3] ? 1 : 0),
            last_gpu_ms
        };
        return true;
    }

    bool get_hero_telemetry(SpaceHeroTelemetry* out_telem, size_t len) {
        if (!out_telem || len == 0 || !vk.valid() || !ships_ssbo) return false;
        vk.download_words(ships_ssbo, 0, reinterpret_cast<uint32_t*>(&host_ships[0]),
                          sizeof(GpuShipState) / sizeof(uint32_t));
        uint16_t rcs_bits = last_hero_rcs_bits;
        if (cmds_ssbo) {
            GpuSpaceCmd hc{};
            if (vk.download_words(cmds_ssbo, 0, reinterpret_cast<uint32_t*>(&hc),
                                  sizeof(GpuSpaceCmd) / sizeof(uint32_t))) {
                rcs_bits = static_cast<uint16_t>(hc.rcs_bits_pad[0] & 0x0FFFu);
            }
        }
        const auto& h = host_ships[0];
        out_telem[0] = {
            static_cast<uint64_t>(sim_time_s * 1e9),
            step_idx,
            sim_time_s,
            env_count,
            {h.pos_fuel[0], h.pos_fuel[1], h.pos_fuel[2]},
            {h.vel_thr[0],  h.vel_thr[1],  h.vel_thr[2]},
            {h.quat[0],     h.quat[1],     h.quat[2], h.quat[3]},
            {h.omega_therm[0], h.omega_therm[1], h.omega_therm[2]},
            {h.wheel_h_score[0], h.wheel_h_score[1], h.wheel_h_score[2]},
            {h.gimbal_pad[0], h.gimbal_pad[1]},
            h.vel_thr[3],
            h.pos_fuel[3],
            rcs_bits,
            h.flags[0],
            h.flags[1],
            h.flags[2],
            h.wheel_h_score[3],
            static_cast<uint8_t>(h.flags[3] ? 1 : 0),
            last_gpu_ms
        };
        return true;
    }
};

CCC_REGISTER_PLUGIN(SpaceSimVk)
