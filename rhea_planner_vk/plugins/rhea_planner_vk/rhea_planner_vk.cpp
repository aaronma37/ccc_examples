#include "ccc/plugin_cpp.hpp"
#include "arm_world_api.h"
#include "vk_context.h"

#include "grid_clear_spv.h"
#include "grid_insert_spv.h"
#include "grid_query_spv.h"
#include "rhea_wave32_spv.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace arm_world_api::v1;
using namespace vk_context::v1;

namespace {

constexpr uint32_t kGridBuckets = 512;
constexpr uint32_t kMaxBucketAgents = 16;
constexpr uint32_t kMaxRibbons = 32;

struct alignas(16) GpuArmCmd {
    float qd_des0_3[4];
    float qd_des4_6_fit[4];
    float clearance_flags[4];
};

struct alignas(16) NeighborList {
    uint32_t count;
    uint32_t pad[3];
    uint32_t ids[8];
};
static_assert(sizeof(NeighborList) == 48, "NeighborList must be 48 bytes");

struct alignas(16) EliteChromosome {
    float w[28];
};
static_assert(sizeof(EliteChromosome) == 112, "EliteChromosome must be 112 bytes");

struct alignas(16) ArmTube {
    float pts[48]; // 12 vec4s
};
static_assert(sizeof(ArmTube) == 192, "ArmTube must be 192 bytes");

struct alignas(16) GpuRibbon {
    float ee_pts[16][4];
    float meta[4]; // agent_id, fitness, is_elite, valid
};
static_assert(sizeof(GpuRibbon) == 272, "GpuRibbon must be 272 bytes");

struct ClearPC { uint32_t bucket_count; };
struct GridPC { uint32_t agent_count; uint32_t bucket_mask; float cell_size; };
struct RheaPC {
    uint32_t agent_count;
    uint32_t obstacle_count;
    uint32_t generations;
    uint32_t tick_seed_lo;
    uint32_t tick_seed_hi;
    uint32_t has_prev_tubes;
    float dt_roll;
    float mutation_scale;
};

} // namespace

struct RheaPlannerVk {
    static constexpr const char* kName = "rhea_planner_vk";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("vk", VK_CONTEXT_V1_CONTRACT_REF),
            ccc::provides("planner_api", ARM_WORLD_API_V1_CONTRACT_REF)
        );
    }

    IVkContextClient vk{};
    uint32_t generations = 6;
    float dt_roll = 0.06f;
    float mutation_scale = 1.0f;

    uint64_t grid_clear_pipe = 0;
    uint64_t grid_insert_pipe = 0;
    uint64_t grid_query_pipe = 0;
    uint64_t rhea_pipe = 0;

    uint64_t grid_counts_buf = 0;
    uint64_t grid_cells_buf = 0;
    uint64_t neighbors_buf = 0;
    uint64_t elites_buf = 0;
    uint64_t tubes_buf[2] = {0, 0};
    uint64_t ribbons_buf = 0;
    uint64_t last_cmds_ssbo = 0;

    uint32_t allocated_agents = 0;
    uint32_t tube_ping = 0;
    bool has_prev_tubes = false;
    uint32_t wave_size = 32;

    std::vector<GpuArmCmd> host_cmds;
    std::vector<GpuRibbon> host_ribbons;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        vk = ctx.use<IVkContextClient>("vk");
        generations = static_cast<uint32_t>(std::clamp<int64_t>(cfg.i64("generations", 6), 1, 12));
        dt_roll = static_cast<float>(cfg.f64("dt_roll", 0.06));
        mutation_scale = static_cast<float>(cfg.f64("mutation_scale", 1.0));
        host_ribbons.resize(kMaxRibbons);
        return ctx.provide<IArmPlanner>("planner_api", this);
    }

    bool on_thread_start(ccc::Context& ctx) {
        if (!vk.valid() || !vk.is_ready()) {
            ctx.error("rhea_planner_vk: VkContext not ready");
            return false;
        }
        VkDeviceInfo info{};
        if (vk.get_device_info(&info, 1)) {
            wave_size = info.subgroup_size > 0 ? info.subgroup_size : 32u;
        }

        grid_clear_pipe = vk.create_compute_pipeline(
            kGridClearSpv, kGridClearSpv_COUNT, 1u, sizeof(ClearPC), false);
        grid_insert_pipe = vk.create_compute_pipeline(
            kGridInsertSpv, kGridInsertSpv_COUNT, 3u, sizeof(GridPC), false);
        grid_query_pipe = vk.create_compute_pipeline(
            kGridQuerySpv, kGridQuerySpv_COUNT, 4u, sizeof(GridPC), false);
        rhea_pipe = vk.create_compute_pipeline(
            kRheaWave32Spv, kRheaWave32Spv_COUNT, 8u, sizeof(RheaPC), true);

        if (!grid_clear_pipe || !grid_insert_pipe || !grid_query_pipe || !rhea_pipe) {
            ctx.error("rhea_planner_vk: failed to create compute pipelines");
            return false;
        }

        grid_counts_buf = vk.create_buffer({kGridBuckets * sizeof(uint32_t), 1u, 0});
        grid_cells_buf  = vk.create_buffer({kGridBuckets * kMaxBucketAgents * sizeof(uint32_t), 1u, 0});
        ribbons_buf     = vk.create_buffer({kMaxRibbons * sizeof(GpuRibbon), 2u, 0});

        char msg[160];
        std::snprintf(msg, sizeof(msg),
            "rhea_planner_vk: Wave32 Genetic RHEA ready (gens=%u, dt_roll=%.3fs, subgroup=%u)",
            generations, dt_roll, wave_size);
        ctx.info(msg);
        return true;
    }

    void free_agent_buffers() {
        if (!vk.valid()) return;
        if (neighbors_buf) { vk.destroy_buffer(neighbors_buf); neighbors_buf = 0; }
        if (elites_buf)    { vk.destroy_buffer(elites_buf); elites_buf = 0; }
        if (tubes_buf[0])  { vk.destroy_buffer(tubes_buf[0]); tubes_buf[0] = 0; }
        if (tubes_buf[1])  { vk.destroy_buffer(tubes_buf[1]); tubes_buf[1] = 0; }
        allocated_agents = 0;
        has_prev_tubes = false;
    }

    void ensure_agent_buffers(uint32_t agent_count) {
        if (allocated_agents >= agent_count) return;
        free_agent_buffers();
        const uint32_t n = std::max(agent_count, 16u);
        neighbors_buf = vk.create_buffer({n * sizeof(NeighborList), 1u, 0});
        elites_buf    = vk.create_buffer({n * sizeof(EliteChromosome), 1u, 0});
        tubes_buf[0]  = vk.create_buffer({n * sizeof(ArmTube), 1u, 0});
        tubes_buf[1]  = vk.create_buffer({n * sizeof(ArmTube), 1u, 0});

        // Zero-initialize elites buffer
        std::vector<uint32_t> zeros((n * sizeof(EliteChromosome)) / sizeof(uint32_t), 0u);
        vk.upload_words(elites_buf, 0, zeros.data(), zeros.size());

        allocated_agents = n;
        host_cmds.resize(n);
    }

    void on_thread_stop(ccc::Context&) {
        free_agent_buffers();
        if (vk.valid()) {
            if (grid_clear_pipe)  vk.destroy_pipeline(grid_clear_pipe);
            if (grid_insert_pipe) vk.destroy_pipeline(grid_insert_pipe);
            if (grid_query_pipe)  vk.destroy_pipeline(grid_query_pipe);
            if (rhea_pipe)        vk.destroy_pipeline(rhea_pipe);
            if (grid_counts_buf)  vk.destroy_buffer(grid_counts_buf);
            if (grid_cells_buf)   vk.destroy_buffer(grid_cells_buf);
            if (ribbons_buf)      vk.destroy_buffer(ribbons_buf);
        }
        grid_clear_pipe = grid_insert_pipe = grid_query_pipe = rhea_pipe = 0;
        grid_counts_buf = grid_cells_buf = ribbons_buf = 0;
    }

    // ---- IArmPlanner implementation ----
    bool plan_tick(ArmGpuBuffers bufs, float /*dt_s*/, uint64_t tick_seed, ArmPlanStats* out_stats, size_t len) {
        if (!vk.valid() || bufs.agent_count == 0) return false;
        ensure_agent_buffers(bufs.agent_count);
        last_cmds_ssbo = bufs.cmds_ssbo_id;

        const uint32_t n = bufs.agent_count;
        const uint32_t groups_64 = (n + 63u) / 64u;

        // Pass 1a: Clear spatial hash grid
        ClearPC cpc{kGridBuckets};
        uint64_t clear_b[1] = {grid_counts_buf};
        vk.dispatch_compute(grid_clear_pipe, clear_b, 1,
                            reinterpret_cast<const uint32_t*>(&cpc), sizeof(cpc) / 4u,
                            (kGridBuckets + 63u) / 64u, 1, 1);

        // Pass 1b: Insert arm bounding spheres into spatial hash grid
        GridPC gpc{n, kGridBuckets - 1u, 1.6f};
        uint64_t ins_b[3] = {bufs.arms_ssbo_id, grid_counts_buf, grid_cells_buf};
        vk.dispatch_compute(grid_insert_pipe, ins_b, 3,
                            reinterpret_cast<const uint32_t*>(&gpc), sizeof(gpc) / 4u,
                            groups_64, 1, 1);

        // Pass 1c: Build O(N) compact neighbor list per arm
        uint64_t qry_b[4] = {bufs.arms_ssbo_id, grid_counts_buf, grid_cells_buf, neighbors_buf};
        vk.dispatch_compute(grid_query_pipe, qry_b, 4,
                            reinterpret_cast<const uint32_t*>(&gpc), sizeof(gpc) / 4u,
                            groups_64, 1, 1);

        // Pass 2: Register-Resident Wave32 Multi-Generation Genetic RHEA
        const uint32_t prev_idx = tube_ping;
        const uint32_t next_idx = tube_ping ^ 1u;
        RheaPC rpc{};
        rpc.agent_count = n;
        rpc.obstacle_count = bufs.obstacle_count;
        rpc.generations = generations;
        rpc.tick_seed_lo = static_cast<uint32_t>(tick_seed & 0xFFFFFFFFull);
        rpc.tick_seed_hi = static_cast<uint32_t>((tick_seed >> 32) & 0xFFFFFFFFull);
        rpc.has_prev_tubes = has_prev_tubes ? 1u : 0u;
        rpc.dt_roll = dt_roll;
        rpc.mutation_scale = mutation_scale;

        uint64_t rhea_b[8] = {
            bufs.arms_ssbo_id,
            bufs.obstacles_ssbo_id,
            bufs.cmds_ssbo_id,
            neighbors_buf,
            elites_buf,
            tubes_buf[prev_idx],
            tubes_buf[next_idx],
            ribbons_buf
        };

        // 128 threads/workgroup, 1 Wave32 (32 lanes) = 1 agent -> 4 agents/workgroup
        const uint32_t agents_per_wg = std::max(1u, 128u / wave_size);
        const uint32_t rhea_groups = (n + agents_per_wg - 1u) / agents_per_wg;

        vk.dispatch_compute(rhea_pipe, rhea_b, 8,
                            reinterpret_cast<const uint32_t*>(&rpc), sizeof(rpc) / 4u,
                            rhea_groups, 1, 1);

        const float gpu_ms = vk.submit_and_wait_ms();
        tube_ping = next_idx;
        has_prev_tubes = true;

        // Total FK + collision rollout step evaluations per tick:
        //   N arms * 32 individuals * G generations * 16 horizon steps
        const double evals_per_tick =
            static_cast<double>(n) * static_cast<double>(wave_size) *
            static_cast<double>(generations) * 16.0;
        const float rps = (gpu_ms > 1e-4f) ? static_cast<float>(evals_per_tick / (gpu_ms * 1e-3)) : 0.0f;

        if (out_stats && len > 0) {
            out_stats[0] = {0u, gpu_ms, rps, 0.0f, 0.0f};
        }
        return true;
    }

    uint32_t readback_cmds(ArmCmdOut* out_cmds, size_t len) {
        if (!vk.valid() || !last_cmds_ssbo || !out_cmds || len == 0) return 0;
        const uint32_t n = static_cast<uint32_t>(std::min<size_t>(len, allocated_agents));
        if (n == 0) return 0;
        vk.download_words(last_cmds_ssbo, 0,
                          reinterpret_cast<uint32_t*>(host_cmds.data()),
                          (n * sizeof(GpuArmCmd)) / sizeof(uint32_t));
        for (uint32_t i = 0; i < n; ++i) {
            out_cmds[i].agent_id = i;
            out_cmds[i].qd_des[0] = host_cmds[i].qd_des0_3[0];
            out_cmds[i].qd_des[1] = host_cmds[i].qd_des0_3[1];
            out_cmds[i].qd_des[2] = host_cmds[i].qd_des0_3[2];
            out_cmds[i].qd_des[3] = host_cmds[i].qd_des0_3[3];
            out_cmds[i].qd_des[4] = host_cmds[i].qd_des4_6_fit[0];
            out_cmds[i].qd_des[5] = host_cmds[i].qd_des4_6_fit[1];
            out_cmds[i].qd_des[6] = host_cmds[i].qd_des4_6_fit[2];
            out_cmds[i].fitness = host_cmds[i].qd_des4_6_fit[3];
            out_cmds[i].min_clearance_m = host_cmds[i].clearance_flags[0];
            out_cmds[i].in_fallback = 0u;
        }
        return n;
    }

    uint32_t readback_ribbons(ArmRibbonOut* out_ribbons, size_t len) {
        if (!vk.valid() || !ribbons_buf || !out_ribbons || len == 0) return 0;
        const uint32_t cap = static_cast<uint32_t>(std::min<size_t>(len, kMaxRibbons));
        vk.download_words(ribbons_buf, 0,
                          reinterpret_cast<uint32_t*>(host_ribbons.data()),
                          (cap * sizeof(GpuRibbon)) / sizeof(uint32_t));
        uint32_t out_n = 0;
        for (uint32_t i = 0; i < cap; ++i) {
            if (host_ribbons[i].meta[3] < 0.5f) continue;
            ArmRibbonOut& dst = out_ribbons[out_n++];
            dst.agent_id = static_cast<uint32_t>(host_ribbons[i].meta[0] + 0.5f);
            dst.fitness = host_ribbons[i].meta[1];
            dst.is_elite = (host_ribbons[i].meta[2] > 0.5f) ? 1u : 0u;
            for (int t = 0; t < 16; ++t) {
                dst.ee_pts[t] = {
                    host_ribbons[i].ee_pts[t][0],
                    host_ribbons[i].ee_pts[t][1],
                    host_ribbons[i].ee_pts[t][2]
                };
            }
        }
        return out_n;
    }
};

CCC_REGISTER_PLUGIN(RheaPlannerVk)
