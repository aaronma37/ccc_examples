#include "ccc/plugin_cpp.hpp"
#include "arm_world_api.h"
#include "vk_context.h"
#include "arm_step_spv.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace arm_world_api::v1;
using namespace vk_context::v1;

namespace {

constexpr uint32_t kMaxArms = 1024;
constexpr uint32_t kMaxObstacles = 16;
constexpr float kPi = 3.14159265358979323846f;

struct alignas(16) GpuArmState {
    float q0_3[4];
    float q4_6_yaw[4];
    float qd0_3[4];
    float qd4_6_flags[4];
    float base_pos_r[4];
    float target_pos[4];
    float ee_pos_dist[4];
    float metrics[4];
};
static_assert(sizeof(GpuArmState) == 128, "GpuArmState must be 128 bytes");

struct alignas(16) GpuObstacle {
    float p0_r[4];
    float p1_kind[4];
};
static_assert(sizeof(GpuObstacle) == 32, "GpuObstacle must be 32 bytes");

struct alignas(16) GpuArmCmd {
    float qd_des0_3[4];
    float qd_des4_6_fit[4];
    float clearance_flags[4];
};
static_assert(sizeof(GpuArmCmd) == 48, "GpuArmCmd must be 48 bytes");

struct StepPushConst {
    uint32_t agent_count;
    uint32_t obstacle_count;
    float dt_s;
    float sim_time_s;
    uint32_t scenario;
    uint32_t auto_swap;
};

} // namespace

struct ArmWorldVk {
    static constexpr const char* kName = "arm_world_vk";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("vk", VK_CONTEXT_V1_CONTRACT_REF),
            ccc::provides("world_api", ARM_WORLD_API_V1_CONTRACT_REF)
        );
    }

    IVkContextClient vk{};
    uint32_t scenario = 0;
    uint32_t agent_count = 16;
    uint32_t obstacle_count = 0;
    uint32_t auto_swap = 1;
    uint32_t readback_metrics_every = 1;

    uint32_t step_idx = 0;
    float sim_time_s = 0.0f;
    uint32_t total_collisions = 0;
    uint32_t arms_at_goal = 0;
    float min_clearance_m = 1.0f;
    float last_world_gpu_ms = 0.0f;

    uint64_t arms_ssbo = 0;
    uint64_t obstacles_ssbo = 0;
    uint64_t cmds_ssbo = 0;
    uint64_t step_pipe = 0;

    std::vector<GpuArmState> host_arms;
    std::vector<GpuObstacle> host_obs;
    std::vector<GpuArmCmd> host_cmds;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        vk = ctx.use<IVkContextClient>("vk");
        scenario = static_cast<uint32_t>(cfg.i64("scenario", 0));
        agent_count = static_cast<uint32_t>(std::clamp<int64_t>(cfg.i64("agent_count", 16), 1, kMaxArms));
        auto_swap = static_cast<uint32_t>(cfg.i64("auto_swap", 1));
        readback_metrics_every = static_cast<uint32_t>(std::max<int64_t>(1, cfg.i64("readback_every", 1)));
        return ctx.provide<IArmWorld>("world_api", this);
    }

    void build_initial_scene() {
        host_arms.assign(agent_count, GpuArmState{});
        host_cmds.assign(agent_count, GpuArmCmd{});
        host_obs.assign(kMaxObstacles, GpuObstacle{});
        obstacle_count = 0;

        if (scenario == 0) {
            // Scenario A: 16-Arm Shared Sorting Table (ring around shared central workspace)
            const float ring_r = 0.92f;
            for (uint32_t i = 0; i < agent_count; ++i) {
                const float ang = (2.0f * kPi * static_cast<float>(i)) / static_cast<float>(agent_count);
                const float bx = ring_r * std::cos(ang);
                const float by = ring_r * std::sin(ang);
                const float yaw = ang + kPi; // face inward toward center

                auto& a = host_arms[i];
                a.base_pos_r[0] = bx; a.base_pos_r[1] = by; a.base_pos_r[2] = 0.02f; a.base_pos_r[3] = 1.05f;
                // Start in a clean upright tucked ready pose so arms begin collision-free
                a.q0_3[0] = 0.0f; a.q0_3[1] = 0.25f; a.q0_3[2] = 0.0f; a.q0_3[3] = 0.55f;
                a.q4_6_yaw[0] = 0.0f; a.q4_6_yaw[1] = 0.35f; a.q4_6_yaw[2] = 0.0f; a.q4_6_yaw[3] = yaw;

                // Reachable target in the shared inner table zone (distance ~0.65m from shoulder)
                const float tang = ang + ((i % 2 == 0) ? 0.32f : -0.32f);
                const float tr = 0.34f + 0.10f * static_cast<float>(i % 2);
                a.target_pos[0] = tr * std::cos(tang);
                a.target_pos[1] = tr * std::sin(tang);
                a.target_pos[2] = 0.36f + 0.16f * static_cast<float>(i % 2);
                a.target_pos[3] = 0.0f;
                a.metrics[0] = 0.5f;
                a.metrics[3] = static_cast<float>(i);
            }
            // Central table post + sweeping overhead gantry
            host_obs[0] = {{0.0f, 0.0f, 0.02f, 0.08f}, {0.0f, 0.0f, 0.40f, 2.0f}};
            host_obs[1] = {{-1.25f, 0.0f, 0.68f, 0.065f}, {1.25f, 0.0f, 0.68f, 1.0f}};
            obstacle_count = 2;
        } else if (scenario == 1) {
            // Scenario B: Tight-Workspace Deadlock Challenge (arms face across central barrier bar)
            const uint32_t half = std::max(1u, agent_count / 2u);
            for (uint32_t i = 0; i < agent_count; ++i) {
                const bool side = (i >= half);
                const uint32_t row = i % half;
                const float y = (static_cast<float>(row) - 0.5f * static_cast<float>(half - 1)) * 0.65f;
                const float bx = side ? 0.54f : -0.54f;
                const float yaw = side ? kPi : 0.0f;

                auto& a = host_arms[i];
                a.base_pos_r[0] = bx; a.base_pos_r[1] = y; a.base_pos_r[2] = 0.02f; a.base_pos_r[3] = 1.05f;
                a.q0_3[0] = 0.0f; a.q0_3[1] = 0.30f; a.q0_3[2] = 0.0f; a.q0_3[3] = 0.65f;
                a.q4_6_yaw[0] = 0.0f; a.q4_6_yaw[1] = 0.30f; a.q4_6_yaw[2] = 0.0f; a.q4_6_yaw[3] = yaw;

                // Target on the opposite side of the central horizontal barrier (reachable by vaulting over!)
                // Local IK/APF drives straight into the barrier and deadlocks; RHEA vaults cleanly over it.
                a.target_pos[0] = side ? -0.14f : 0.14f;
                a.target_pos[1] = y + (side ? -0.12f : 0.12f);
                a.target_pos[2] = 0.38f;
                a.target_pos[3] = 0.0f;
                a.metrics[0] = 0.5f;
                a.metrics[3] = static_cast<float>(i);
            }
            // Horizontal barrier wall right across x=0 at z=0.40m (blocks straight-line EE path!)
            host_obs[0] = {{0.0f, -1.5f, 0.40f, 0.09f}, {0.0f, 1.5f, 0.40f, 0.0f}};
            host_obs[1] = {{0.0f, -1.5f, 0.22f, 0.08f}, {0.0f, 1.5f, 0.22f, 0.0f}};
            obstacle_count = 2;
        } else {
            // Scenario 2 (64-arm assembly wall) or Scenario 3 (1,024-arm benchmark): NxN grid
            const uint32_t side = static_cast<uint32_t>(std::ceil(std::sqrt(static_cast<double>(agent_count))));
            const float spacing = 1.05f;
            const float half_span = 0.5f * static_cast<float>(side - 1) * spacing;
            for (uint32_t i = 0; i < agent_count; ++i) {
                const uint32_t gx = i % side;
                const uint32_t gy = i / side;
                const float bx = static_cast<float>(gx) * spacing - half_span;
                const float by = static_cast<float>(gy) * spacing - half_span;
                const float yaw = ((gx + gy) % 2 == 0) ? 0.0f : kPi;

                auto& a = host_arms[i];
                a.base_pos_r[0] = bx; a.base_pos_r[1] = by; a.base_pos_r[2] = 0.02f; a.base_pos_r[3] = 1.05f;
                a.q0_3[0] = 0.0f; a.q0_3[1] = 0.40f; a.q0_3[2] = 0.0f; a.q0_3[3] = 0.90f;
                a.q4_6_yaw[0] = 0.0f; a.q4_6_yaw[1] = 0.30f; a.q4_6_yaw[2] = 0.0f; a.q4_6_yaw[3] = yaw;

                const float ang = static_cast<float>(i) * 1.6180339f * 2.0f * kPi;
                a.target_pos[0] = bx + 0.56f * std::cos(ang);
                a.target_pos[1] = by + 0.56f * std::sin(ang);
                a.target_pos[2] = 0.44f + 0.18f * std::sin(static_cast<float>(i));
                a.target_pos[3] = 0.0f;
                a.metrics[0] = 0.5f;
                a.metrics[3] = static_cast<float>(i);
            }
            host_obs[0] = {{-half_span - 0.5f, 0.0f, 0.65f, 0.08f}, {half_span + 0.5f, 0.0f, 0.65f, 1.0f}};
            host_obs[1] = {{0.0f, -half_span - 0.5f, 0.72f, 0.08f}, {0.0f, half_span + 0.5f, 0.72f, 1.0f}};
            obstacle_count = 2;
        }
    }

    void update_dynamic_obstacles() {
        if (scenario == 0 && obstacle_count >= 2) {
            // Sweeping overhead gantry oscillating in Y and Z
            const float sy = 0.85f * std::sin(sim_time_s * 0.75f);
            const float sz = 0.58f + 0.14f * std::cos(sim_time_s * 1.1f);
            host_obs[1].p0_r[1] = sy; host_obs[1].p0_r[2] = sz;
            host_obs[1].p1_kind[1] = sy; host_obs[1].p1_kind[2] = sz;
        } else if (scenario == 1 && obstacle_count >= 3) {
            const float sx = 0.35f * std::sin(sim_time_s * 0.9f);
            host_obs[2].p0_r[0] = sx;
            host_obs[2].p1_kind[0] = sx;
        } else if (obstacle_count >= 2) {
            const float s = 1.6f * std::sin(sim_time_s * 0.6f);
            host_obs[0].p0_r[1] = s; host_obs[0].p1_kind[1] = s;
            host_obs[1].p0_r[0] = -s; host_obs[1].p1_kind[0] = -s;
        }
    }

    bool on_thread_start(ccc::Context& ctx) {
        if (!vk.valid() || !vk.is_ready()) {
            ctx.error("arm_world_vk: VkContext service not ready");
            return false;
        }
        build_initial_scene();

        // Host-visible coherent SSBOs for small/medium counts (zero-copy fast readback),
        // Device-local SSBOs for large 1,024-arm benchmark!
        const uint32_t usage = (agent_count <= 64) ? 2u : 1u;

        arms_ssbo = vk.create_buffer({sizeof(GpuArmState) * agent_count, usage, 0});
        obstacles_ssbo = vk.create_buffer({sizeof(GpuObstacle) * kMaxObstacles, 2u, 0});
        cmds_ssbo = vk.create_buffer({sizeof(GpuArmCmd) * agent_count, usage, 0});
        if (!arms_ssbo || !obstacles_ssbo || !cmds_ssbo) {
            ctx.error("arm_world_vk: failed to allocate VRAM SSBOs");
            return false;
        }

        vk.upload_words(arms_ssbo, 0, reinterpret_cast<const uint32_t*>(host_arms.data()),
                        (sizeof(GpuArmState) * agent_count) / sizeof(uint32_t));
        vk.upload_words(obstacles_ssbo, 0, reinterpret_cast<const uint32_t*>(host_obs.data()),
                        (sizeof(GpuObstacle) * kMaxObstacles) / sizeof(uint32_t));
        vk.upload_words(cmds_ssbo, 0, reinterpret_cast<const uint32_t*>(host_cmds.data()),
                        (sizeof(GpuArmCmd) * agent_count) / sizeof(uint32_t));

        step_pipe = vk.create_compute_pipeline(
            kArmStepSpv, kArmStepSpv_COUNT, 3u, sizeof(StepPushConst), false);
        if (!step_pipe) {
            ctx.error("arm_world_vk: failed to create arm_step compute pipeline");
            return false;
        }

        char msg[160];
        std::snprintf(msg, sizeof(msg),
            "arm_world_vk: initialized scenario=%u with %u 7-DOF arms, %u obstacles",
            scenario, agent_count, obstacle_count);
        ctx.info(msg);
        return true;
    }

    void on_thread_stop(ccc::Context&) {
        if (vk.valid()) {
            if (step_pipe) vk.destroy_pipeline(step_pipe);
            if (arms_ssbo) vk.destroy_buffer(arms_ssbo);
            if (obstacles_ssbo) vk.destroy_buffer(obstacles_ssbo);
            if (cmds_ssbo) vk.destroy_buffer(cmds_ssbo);
        }
        step_pipe = arms_ssbo = obstacles_ssbo = cmds_ssbo = 0;
    }

    // Tier-2 VRAM snapshot hooks
    bool save_state(CccWriteBuffer* out) {
        if (!out || !out->data || !vk.valid() || !arms_ssbo) return false;
        const size_t arms_bytes = sizeof(GpuArmState) * agent_count;
        const size_t total = sizeof(step_idx) + sizeof(sim_time_s) + sizeof(total_collisions) + arms_bytes;
        if (out->size + total > out->capacity) return false;
        vk.download_words(arms_ssbo, 0, reinterpret_cast<uint32_t*>(host_arms.data()),
                          arms_bytes / sizeof(uint32_t));
        auto write_pod = [&](const void* src, size_t n) {
            std::memcpy(out->data + out->size, src, n);
            out->size += n;
        };
        write_pod(&step_idx, sizeof(step_idx));
        write_pod(&sim_time_s, sizeof(sim_time_s));
        write_pod(&total_collisions, sizeof(total_collisions));
        write_pod(host_arms.data(), arms_bytes);
        return true;
    }

    bool load_state(CccReadBuffer* in) {
        if (!in || !in->data || !vk.valid() || !arms_ssbo) return false;
        const size_t arms_bytes = sizeof(GpuArmState) * agent_count;
        const size_t total = sizeof(step_idx) + sizeof(sim_time_s) + sizeof(total_collisions) + arms_bytes;
        if (in->offset + total > in->size) return false;
        auto read_pod = [&](void* dst, size_t n) {
            std::memcpy(dst, in->data + in->offset, n);
            in->offset += n;
        };
        read_pod(&step_idx, sizeof(step_idx));
        read_pod(&sim_time_s, sizeof(sim_time_s));
        read_pod(&total_collisions, sizeof(total_collisions));
        read_pod(host_arms.data(), arms_bytes);
        return vk.upload_words(arms_ssbo, 0, reinterpret_cast<const uint32_t*>(host_arms.data()),
                               arms_bytes / sizeof(uint32_t));
    }

    // ---- IArmWorld implementation ----
    bool get_gpu_buffers(ArmGpuBuffers* out_bufs, size_t len) {
        if (!out_bufs || len == 0) return false;
        out_bufs[0] = {arms_ssbo, obstacles_ssbo, cmds_ssbo, agent_count, obstacle_count};
        return true;
    }

    bool get_metrics(ArmWorldMetrics* out_metrics, size_t len) {
        if (!out_metrics || len == 0) return false;
        out_metrics[0] = {
            static_cast<uint64_t>(sim_time_s * 1e9),
            step_idx,
            sim_time_s,
            agent_count,
            obstacle_count,
            total_collisions,
            arms_at_goal,
            min_clearance_m,
            last_world_gpu_ms
        };
        return true;
    }

    uint32_t get_arm_states(ArmJoints* out_arms, size_t len) {
        const uint32_t n = static_cast<uint32_t>(std::min<size_t>(len, agent_count));
        for (uint32_t i = 0; i < n; ++i) {
            const auto& a = host_arms[i];
            ArmJoints aj{};
            aj.agent_id = i;
            aj.q[0] = a.q0_3[0]; aj.q[1] = a.q0_3[1]; aj.q[2] = a.q0_3[2]; aj.q[3] = a.q0_3[3];
            aj.q[4] = a.q4_6_yaw[0]; aj.q[5] = a.q4_6_yaw[1]; aj.q[6] = a.q4_6_yaw[2];
            aj.qd[0] = a.qd0_3[0]; aj.qd[1] = a.qd0_3[1]; aj.qd[2] = a.qd0_3[2]; aj.qd[3] = a.qd0_3[3];
            aj.qd[4] = a.qd4_6_flags[0]; aj.qd[5] = a.qd4_6_flags[1]; aj.qd[6] = a.qd4_6_flags[2];
            aj.base_pos = {a.base_pos_r[0], a.base_pos_r[1], a.base_pos_r[2]};
            aj.base_yaw = a.q4_6_yaw[3];
            aj.target_pos = {a.target_pos[0], a.target_pos[1], a.target_pos[2]};
            aj.target_quat = {0.0f, 0.0f, 0.0f, 1.0f};
            out_arms[i] = aj;
        }
        return n;
    }

    uint32_t get_obstacles(ArmObstacle* out_obs, size_t len) {
        const uint32_t n = static_cast<uint32_t>(std::min<size_t>(len, obstacle_count));
        for (uint32_t i = 0; i < n; ++i) {
            out_obs[i] = {
                {host_obs[i].p0_r[0], host_obs[i].p0_r[1], host_obs[i].p0_r[2]},
                {host_obs[i].p1_kind[0], host_obs[i].p1_kind[1], host_obs[i].p1_kind[2]},
                host_obs[i].p0_r[3],
                static_cast<uint32_t>(host_obs[i].p1_kind[3])
            };
        }
        return n;
    }

    bool apply_host_cmds(const ArmCmdOut* cmds, size_t count) {
        if (!cmds || count == 0) return false;
        const uint32_t n = static_cast<uint32_t>(std::min<size_t>(count, agent_count));
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t id = std::min(cmds[i].agent_id, agent_count - 1u);
            auto& dst = host_cmds[id];
            dst.qd_des0_3[0] = cmds[i].qd_des[0];
            dst.qd_des0_3[1] = cmds[i].qd_des[1];
            dst.qd_des0_3[2] = cmds[i].qd_des[2];
            dst.qd_des0_3[3] = cmds[i].qd_des[3];
            dst.qd_des4_6_fit[0] = cmds[i].qd_des[4];
            dst.qd_des4_6_fit[1] = cmds[i].qd_des[5];
            dst.qd_des4_6_fit[2] = cmds[i].qd_des[6];
            dst.qd_des4_6_fit[3] = cmds[i].fitness;
            dst.clearance_flags[0] = cmds[i].min_clearance_m;
            dst.clearance_flags[1] = static_cast<float>(cmds[i].in_fallback);
        }
        return vk.upload_words(cmds_ssbo, 0, reinterpret_cast<const uint32_t*>(host_cmds.data()),
                               (sizeof(GpuArmCmd) * agent_count) / sizeof(uint32_t));
    }

    bool step_world(float dt_s) {
        sim_time_s += dt_s;
        ++step_idx;
        update_dynamic_obstacles();
        vk.upload_words(obstacles_ssbo, 0, reinterpret_cast<const uint32_t*>(host_obs.data()),
                        (sizeof(GpuObstacle) * kMaxObstacles) / sizeof(uint32_t));

        StepPushConst pc{agent_count, obstacle_count, dt_s, sim_time_s, scenario, auto_swap};
        const uint64_t bufs[3] = {arms_ssbo, obstacles_ssbo, cmds_ssbo};
        const uint32_t groups = (agent_count + 63u) / 64u;

        vk.dispatch_compute(step_pipe, bufs, 3,
                            reinterpret_cast<const uint32_t*>(&pc),
                            sizeof(pc) / sizeof(uint32_t),
                            groups, 1, 1);
        last_world_gpu_ms = vk.submit_and_wait_ms();

        if ((step_idx % readback_metrics_every) == 0u) {
            vk.download_words(arms_ssbo, 0, reinterpret_cast<uint32_t*>(host_arms.data()),
                              (sizeof(GpuArmState) * agent_count) / sizeof(uint32_t));
            float mc = 10.0f;
            uint32_t goals = 0;
            uint32_t cols = 0;
            for (uint32_t i = 0; i < agent_count; ++i) {
                const uint32_t fl = static_cast<uint32_t>(host_arms[i].qd4_6_flags[3] + 0.5f);
                if (fl & 1u) ++goals;
                if (fl & 2u) ++cols;
                mc = std::min(mc, host_arms[i].metrics[0]);
            }
            arms_at_goal = goals;
            min_clearance_m = mc;
            total_collisions += cols;
        }
        return true;
    }
};

CCC_REGISTER_PLUGIN(ArmWorldVk)
