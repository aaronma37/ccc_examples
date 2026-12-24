#include "ccc/plugin_cpp.hpp"
#include "space_rl_api.h"
#include "space_world_api.h"
#include "rl_train_viz.h"
#include "vk_context.h"
#include "orbital_c99.h"
#include "rl_policy_spv.h"
#include "es_adam_update_spv.h"
#include "space_step_spv.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <string>
#include <vector>

using namespace space_rl_api::v1;
using namespace space_world_api::v1;
using namespace rl_train_viz::v1;
using namespace vk_context::v1;

namespace {

inline void copy_str_u8(uint8_t* dst, size_t cap, const char* src) {
    std::memset(dst, 0, cap);
    if (!src) return;
    size_t n = std::min(std::strlen(src), cap - 1);
    std::memcpy(dst, src, n);
}

// 2-hidden-layer MLP: 32 -> 64 -> 64 -> 9 = 6857 floats
constexpr uint32_t kWeightCount = 6857;
constexpr uint32_t kMaxEnvs = 65536;
constexpr uint32_t kGhostCount = 64;
constexpr uint32_t kGhostPts = 24;
constexpr uint32_t kBatchChunk = 48; // 48 steps * 13 descriptors = 624 < 1024 pool limit
constexpr uint32_t kCkptMagic = 0x53504132u; // "SPA2"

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

struct RlPushConst {
    uint32_t env_count;
    uint32_t body_count;
    uint32_t gate_count;
    uint32_t iter_seed;
    float    sim_time_s;
    float    explore_sigma;
    uint32_t mode;
    uint32_t sample_idx;
};
static_assert(sizeof(RlPushConst) == 32, "RlPushConst must be 32 bytes");

struct EsAdamPushConst {
    uint32_t weight_count;
    uint32_t weight_offset;
    uint32_t n_pairs;
    uint32_t iter_seed;
    float    lr;
    float    sigma;
    float    weight_decay;
    float    beta1_corr;
    float    beta2_corr;
};
static_assert(sizeof(EsAdamPushConst) == 36, "EsAdamPushConst must be 36 bytes");

inline float philox_gauss_cpu(uint32_t seed, uint32_t pair_id, uint32_t w_idx) {
    uint32_t x = seed ^ (pair_id * 0x9E3779B9u) ^ (w_idx * 0x85EBCA6Bu);
    x ^= x >> 16u; x *= 0x7FEB352Du;
    x ^= x >> 15u; x *= 0x846CA68Bu;
    x ^= x >> 16u;
    float u1 = static_cast<float>(x & 0xFFFFu) / 65535.0f;
    float u2 = static_cast<float>((x >> 16u) & 0xFFFFu) / 65535.0f;
    return (u1 + u2 - 1.0f) * 2.4494897f;
}

void compute_centered_ranks(const std::vector<float>& fit, uint32_t n, std::vector<float>& out_ranks) {
    std::vector<uint32_t> order(n);
    std::iota(order.begin(), order.end(), 0u);
    std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
        return fit[a] < fit[b];
    });
    out_ranks.resize(n);
    const float denom = static_cast<float>(std::max(1u, n - 1u));
    for (uint32_t r = 0; r < n; ++r) {
        out_ranks[order[r]] = static_cast<float>(r) / denom - 0.5f;
    }
}

} // namespace

struct SpaceRlVk {
    static constexpr const char* kName = "space_rl_vk";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("vk", VK_CONTEXT_V1_CONTRACT_REF),
            ccc::uses("world", SPACE_WORLD_API_V1_CONTRACT_REF),
            ccc::uses_optional("train_viz", RL_TRAIN_VIZ_V1_CONTRACT_REF),
            ccc::provides("rl_api", SPACE_RL_API_V1_CONTRACT_REF)
        );
    }

    IVkContextClient       vk{};
    ISpaceWorldClient      world{};
    IRlTrainVizSinkClient  train_viz{};
    bool                   meta_sent = false;
    float                  last_eval_gates = 0.0f;
    float                  last_eval_score = 0.0f;
    float                  last_eval_fuel  = 80.0f;

    uint64_t weights_ssbo = 0;
    uint64_t adam_m_ssbo  = 0;
    uint64_t adam_v_ssbo  = 0;
    uint64_t fitness_ssbo = 0;
    uint64_t aux_ssbo     = 0;
    uint64_t ghosts_ssbo  = 0;
    uint64_t rl_pipe      = 0;
    uint64_t adam_pipe    = 0;
    uint64_t step_pipe    = 0;

    float    lr = 0.018f;
    float    sigma = 0.075f;
    float    weight_decay = 0.004f;
    float    branch_lr_scale = 0.20f;
    uint32_t iter_seed = 1337u;
    uint32_t adam_step = 0u;
    float    best_train_mean = -1e9f;
    double   total_env_steps = 0.0;
    std::string checkpoint_path;

    std::vector<float> theta;
    std::vector<float> fitness;
    std::vector<float> shaped_ranks;
    std::vector<float> ghost_pts_host; // 64 * 24 * 4 floats

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        vk        = ctx.use<IVkContextClient>("vk");
        world     = ctx.use<ISpaceWorldClient>("world");
        train_viz = ctx.use<IRlTrainVizSinkClient>("train_viz");
        lr              = static_cast<float>(cfg.f64("lr", 0.018));
        sigma           = static_cast<float>(cfg.f64("sigma", 0.075));
        weight_decay    = static_cast<float>(cfg.f64("weight_decay", 0.004));
        branch_lr_scale = static_cast<float>(cfg.f64("branch_lr_scale", 0.20));
        checkpoint_path = cfg.str("checkpoint_path", "");
        return ctx.provide<ISpaceRl>("rl_api", this);
    }

    void init_theta() {
        theta.assign(kWeightCount, 0.0f);
        // Xavier-scaled initialization for 32 -> 64 -> 64 -> 9
        for (uint32_t i = 0; i < 2048; ++i)       theta[i] = 0.14f * philox_gauss_cpu(42u, 0u, i);
        for (uint32_t i = 2112; i < 6208; ++i)    theta[i] = 0.11f * philox_gauss_cpu(42u, 1u, i);
        for (uint32_t i = 6272; i < 6848; ++i)    theta[i] = 0.08f * philox_gauss_cpu(42u, 2u, i);
        // Slight forward-throttle prior
        theta[6848] = 0.15f;
        adam_step = 0;
        best_train_mean = -1e9f;
    }

    bool load_checkpoint(ccc::Context& ctx) {
        if (checkpoint_path.empty()) return false;
        std::ifstream ifs(checkpoint_path, std::ios::binary);
        if (!ifs) return false;
        uint32_t magic = 0, count = 0;
        ifs.read(reinterpret_cast<char*>(&magic), sizeof(magic));
        ifs.read(reinterpret_cast<char*>(&count), sizeof(count));
        if (magic != kCkptMagic || count != kWeightCount) return false;
        std::vector<float> loaded(kWeightCount);
        ifs.read(reinterpret_cast<char*>(loaded.data()), sizeof(float) * kWeightCount);
        if (!ifs) return false;
        theta = std::move(loaded);
        char msg[256];
        std::snprintf(msg, sizeof(msg), "space_rl_vk: loaded SOTA policy checkpoint from %s", checkpoint_path.c_str());
        ctx.info(msg);
        return true;
    }

    void save_checkpoint() {
        if (checkpoint_path.empty() || !vk.valid() || !weights_ssbo) return;
        vk.download_words(weights_ssbo, 0, reinterpret_cast<uint32_t*>(theta.data()), kWeightCount);
        std::filesystem::path p(checkpoint_path);
        if (p.has_parent_path()) {
            std::error_code ec;
            std::filesystem::create_directories(p.parent_path(), ec);
        }
        std::ofstream ofs(checkpoint_path, std::ios::binary | std::ios::trunc);
        if (!ofs) return;
        uint32_t magic = kCkptMagic, count = kWeightCount;
        ofs.write(reinterpret_cast<const char*>(&magic), sizeof(magic));
        ofs.write(reinterpret_cast<const char*>(&count), sizeof(count));
        ofs.write(reinterpret_cast<const char*>(theta.data()), sizeof(float) * kWeightCount);
    }

    bool on_thread_start(ccc::Context& ctx) {
        if (!vk.valid() || !vk.is_ready()) {
            ctx.error("space_rl_vk: vk_context_svc not ready");
            return false;
        }
        init_theta();
        load_checkpoint(ctx);

        fitness.assign(kMaxEnvs, 0.0f);
        shaped_ranks.assign(kMaxEnvs, 0.0f);
        ghost_pts_host.assign(kGhostCount * kGhostPts * 4u, 0.0f);

        weights_ssbo = vk.create_buffer({sizeof(float) * kWeightCount, 2u, 0u});
        adam_m_ssbo  = vk.create_buffer({sizeof(float) * kWeightCount, 2u, 0u});
        adam_v_ssbo  = vk.create_buffer({sizeof(float) * kWeightCount, 2u, 0u});
        fitness_ssbo = vk.create_buffer({sizeof(float) * kMaxEnvs, 2u, 0u});
        aux_ssbo     = vk.create_buffer({sizeof(float) * 4u * kMaxEnvs, 2u, 0u});
        ghosts_ssbo  = vk.create_buffer({sizeof(float) * 4u * kGhostCount * kGhostPts, 2u, 0u});

        if (!weights_ssbo || !adam_m_ssbo || !adam_v_ssbo || !fitness_ssbo || !aux_ssbo || !ghosts_ssbo) {
            ctx.error("space_rl_vk: failed to allocate VRAM buffers");
            return false;
        }

        std::vector<uint32_t> zeros(kWeightCount, 0u);
        vk.upload_words(weights_ssbo, 0, reinterpret_cast<const uint32_t*>(theta.data()), kWeightCount);
        vk.upload_words(adam_m_ssbo, 0, zeros.data(), kWeightCount);
        vk.upload_words(adam_v_ssbo, 0, zeros.data(), kWeightCount);

        rl_pipe = vk.create_compute_pipeline(
            kRlPolicySpv, kRlPolicySpv_COUNT, 8u, sizeof(RlPushConst), false
        );
        adam_pipe = vk.create_compute_pipeline(
            kEsAdamUpdateSpv, kEsAdamUpdateSpv_COUNT, 4u, sizeof(EsAdamPushConst), true
        );
        step_pipe = vk.create_compute_pipeline(
            kSpaceStepSpv, kSpaceStepSpv_COUNT, 5u, sizeof(StepPushConst), false
        );
        if (!rl_pipe || !adam_pipe || !step_pipe) {
            ctx.error("space_rl_vk: failed to create compute pipelines");
            return false;
        }
        ctx.info("space_rl_vk: initialized 32->64->64->9 Batched GPU-native OpenAI-ES + AdamW trainer");
        return true;
    }

    void on_thread_stop(ccc::Context&) {
        if (vk.valid()) {
            if (rl_pipe)      vk.destroy_pipeline(rl_pipe);
            if (adam_pipe)    vk.destroy_pipeline(adam_pipe);
            if (step_pipe)    vk.destroy_pipeline(step_pipe);
            if (weights_ssbo) vk.destroy_buffer(weights_ssbo);
            if (adam_m_ssbo)  vk.destroy_buffer(adam_m_ssbo);
            if (adam_v_ssbo)  vk.destroy_buffer(adam_v_ssbo);
            if (fitness_ssbo) vk.destroy_buffer(fitness_ssbo);
            if (aux_ssbo)     vk.destroy_buffer(aux_ssbo);
            if (ghosts_ssbo)  vk.destroy_buffer(ghosts_ssbo);
        }
        rl_pipe = adam_pipe = step_pipe = weights_ssbo = adam_m_ssbo = adam_v_ssbo = fitness_ssbo = aux_ssbo = ghosts_ssbo = 0;
    }

    bool record_policy(const SpaceGpuBuffers& bufs, float sim_time_s, float explore_sigma, uint32_t mode, uint32_t sample_idx = 0) {
        const uint64_t b[8] = {
            bufs.ships_ssbo, bufs.bodies_ssbo, bufs.gates_ssbo,
            bufs.cmds_ssbo, weights_ssbo, fitness_ssbo, aux_ssbo, ghosts_ssbo
        };
        RlPushConst pc{
            bufs.env_count, bufs.body_count, bufs.gate_count,
            iter_seed, sim_time_s, explore_sigma, mode, sample_idx
        };
        uint32_t pw[sizeof(RlPushConst) / 4];
        std::memcpy(pw, &pc, sizeof(pc));
        const uint32_t groups = (mode == 2u || mode == 3u) ? 1u : ((bufs.env_count + 63u) / 64u);
        return vk.dispatch_compute(rl_pipe, b, 8, pw, 8, groups, 1, 1);
    }

    bool record_step(const SpaceGpuBuffers& bufs, float sim_time_s, float dt_s, uint32_t substeps) {
        const uint64_t b[5] = {
            bufs.ships_ssbo, bufs.bodies_ssbo, bufs.gates_ssbo, bufs.cmds_ssbo, bufs.snap_ssbo
        };
        StepPushConst pc{bufs.env_count, bufs.body_count, bufs.gate_count, substeps, dt_s, sim_time_s, 0u};
        uint32_t pw[sizeof(StepPushConst) / 4];
        std::memcpy(pw, &pc, sizeof(pc));
        const uint32_t groups = (bufs.env_count + 63u) / 64u;
        return vk.dispatch_compute(step_pipe, b, 5, pw, 7, groups, 1, 1);
    }

    bool dispatch_policy(const SpaceGpuBuffers& bufs, float sim_time_s, float explore_sigma, uint32_t mode, uint32_t sample_idx = 0) {
        if (!record_policy(bufs, sim_time_s, explore_sigma, mode, sample_idx)) return false;
        return vk.submit_and_wait_ms() >= 0.0f;
    }

    bool dispatch_es_adam_update(uint32_t n_envs, float step_lr, float step_sigma) {
        const uint32_t n_pairs = n_envs / 2u;
        adam_step += 1u;
        const float b1c = 1.0f - std::pow(0.9f, static_cast<float>(adam_step));
        const float b2c = 1.0f - std::pow(0.999f, static_cast<float>(adam_step));

        compute_centered_ranks(fitness, n_envs, shaped_ranks);
        vk.upload_words(fitness_ssbo, 0, reinterpret_cast<const uint32_t*>(shaped_ranks.data()), n_envs);

        const uint64_t b[4] = {weights_ssbo, adam_m_ssbo, adam_v_ssbo, fitness_ssbo};
        EsAdamPushConst pc{
            kWeightCount, 0u, n_pairs, iter_seed,
            step_lr, step_sigma, weight_decay, b1c, b2c
        };
        uint32_t pw[sizeof(EsAdamPushConst) / 4];
        std::memcpy(pw, &pc, sizeof(pc));
        const uint32_t groups = kWeightCount; // 1 Wave32 subgroup per weight parameter!
        if (!vk.dispatch_compute(adam_pipe, b, 4, pw, 9, groups, 1, 1)) return false;
        return vk.submit_and_wait_ms() >= 0.0f;
    }

    bool eval_hero(float sim_time_s) {
        SpaceGpuBuffers bufs{};
        if (!world.valid() || !world.get_gpu_buffers(&bufs, 1)) return false;
        return dispatch_policy(bufs, sim_time_s, 0.0f, 2u);
    }

    bool run_branch(float sim_time_s, uint32_t horizon_steps, RlGhostBatch* out_ghosts, size_t len) {
        if (!world.valid() || !vk.valid()) return false;
        SpaceGpuBuffers bufs{};
        if (!world.get_gpu_buffers(&bufs, 1)) return false;

        const bool is_curriculum_train = (out_ghosts == nullptr || len == 0);
        const auto t0 = std::chrono::steady_clock::now();

        world.snapshot_hero_vram();
        if (is_curriculum_train) {
            // Full domain-randomized curriculum episode across all 2,048 envs (Common Random Numbers per pair)
            dispatch_policy(bufs, 0.0f, 0.0f, 1u);
        } else {
            // Bullet-Time Local Multiverse Branching from exact hero VRAM state
            world.fork_all_from_snapshot();
            dispatch_policy(bufs, sim_time_s, 0.0f, 4u);
        }

        const uint32_t steps = std::max(horizon_steps, 24u);
        // Randomize asteroid orbital phase per training iteration (0..45s) so gravity wells vary!
        float t = is_curriculum_train ? std::fmod(static_cast<float>(iter_seed) * 3.71f, 45.0f) : sim_time_s;
        uint32_t in_batch = 0;
        for (uint32_t s = 0; s < steps; ++s) {
            record_policy(bufs, t, sigma, 0u);
            record_step(bufs, t, 0.01f, 2u);
            t += 0.02f;
            in_batch += 1;

            if (!is_curriculum_train) {
                uint32_t pt_idx = (s * kGhostPts) / steps;
                if (pt_idx < kGhostPts && (s == 0 || ((s - 1) * kGhostPts) / steps != pt_idx)) {
                    record_policy(bufs, t, 0.0f, 3u, pt_idx);
                }
            }
            if (in_batch >= kBatchChunk) {
                vk.submit_and_wait_ms();
                in_batch = 0;
            }
        }
        if (!is_curriculum_train) {
            record_policy(bufs, t, 0.0f, 3u, kGhostPts - 1u);
        }
        if (in_batch > 0 || !is_curriculum_train) {
            vk.submit_and_wait_ms();
        }

        const uint32_t n_envs = std::min(bufs.env_count, kMaxEnvs);
        vk.download_words(fitness_ssbo, 0, reinterpret_cast<uint32_t*>(fitness.data()), n_envs);

        float mean_f = 0.0f, best_f = -1e9f;
        uint32_t positive_cnt = 0;
        for (uint32_t i = 0; i < n_envs; ++i) {
            mean_f += fitness[i];
            if (fitness[i] > best_f) best_f = fitness[i];
            if (fitness[i] > 0.0f) positive_cnt += 1u;
        }
        mean_f /= static_cast<float>(n_envs);

        // Percentiles for training dashboard
        std::vector<float> sorted_f(fitness.begin(), fitness.begin() + n_envs);
        std::sort(sorted_f.begin(), sorted_f.end());
        float p10 = sorted_f[n_envs / 10u];
        float p50 = sorted_f[n_envs / 2u];
        float p90 = sorted_f[(n_envs * 9u) / 10u];

        // GPU-native Centered-Rank OpenAI-ES + AdamW update
        const float step_lr = is_curriculum_train ? lr : (lr * branch_lr_scale);
        dispatch_es_adam_update(n_envs, step_lr, sigma);
        iter_seed += 1u;

        bool new_best = false;
        if (is_curriculum_train && mean_f > best_train_mean) {
            best_train_mean = mean_f;
            save_checkpoint();
            new_best = true;
        }

        const float elapsed_ms = std::chrono::duration<float, std::milli>(
            std::chrono::steady_clock::now() - t0
        ).count();

        if (is_curriculum_train) {
            double iter_steps = static_cast<double>(n_envs) * static_cast<double>(steps);
            total_env_steps += iter_steps;
            float sps = static_cast<float>(iter_steps / std::max(elapsed_ms * 1e-3, 1e-6));

            if (train_viz.valid()) {
                if (!meta_sent) {
                    TrainRunMeta meta{};
                    meta.stamp = static_cast<uint64_t>(adam_step) * 1000000ULL;
                    copy_str_u8(meta.run_name, sizeof(meta.run_name), "Binary Asteroid Slalom");
                    copy_str_u8(meta.algo_name, sizeof(meta.algo_name), "OpenAI-ES + AdamW (GPU)");
                    copy_str_u8(meta.env_name, sizeof(meta.env_name), "space_sim_vk (6-DOF RK4)");
                    copy_str_u8(meta.metric0_name, sizeof(meta.metric0_name), "Positive %");
                    copy_str_u8(meta.metric1_name, sizeof(meta.metric1_name), "Eval Gates");
                    copy_str_u8(meta.metric2_name, sizeof(meta.metric2_name), "Eval Score");
                    copy_str_u8(meta.metric3_name, sizeof(meta.metric3_name), "Fuel Left kg");
                    copy_str_u8(meta.best_ckpt_path, sizeof(meta.best_ckpt_path), checkpoint_path.c_str());
                    copy_str_u8(meta.eval_launch_cmd, sizeof(meta.eval_launch_cmd),
                                "/home/aaron-ma/dc_repos/demo_space_acrobat/run.sh rl_bullet_time");
                    train_viz.on_run_meta(meta);
                    meta_sent = true;
                }

                // Run deterministic best-model eval trajectory on iter 1, new best, or every 15 iters
                if (adam_step == 1u || new_best || (adam_step % 15u == 0u)) {
                    world.reset_world();
                    EvalRunFrame er{};
                    er.stamp = static_cast<uint64_t>(adam_step) * 1000000ULL;
                    er.iter = adam_step;
                    const uint32_t eval_steps = 576u; // 11.52s multi-gate eval
                    er.traj_count = 96u;
                    for (uint32_t es = 0; es < eval_steps; ++es) {
                        dispatch_policy(bufs, es * 0.02f, 0.0f, 2u);
                        world.step_batch(0.01f, 2u);
                        if ((es % 6u) == 0u) {
                            SpaceHeroTelemetry tel{};
                            if (world.get_hero_telemetry(&tel, 1)) {
                                er.traj_pts[es / 6u] = tel.pos;
                            }
                        }
                    }
                    SpaceHeroTelemetry end_tel{};
                    world.get_hero_telemetry(&end_tel, 1);
                    last_eval_gates = static_cast<float>(end_tel.gates_cleared);
                    last_eval_score = end_tel.score;
                    last_eval_fuel  = end_tel.fuel_kg;
                    er.total_return = end_tel.score;
                    er.primary_stat = last_eval_gates;
                    er.duration_s   = end_tel.sim_time_s;
                    er.success      = (end_tel.crashed == 0 && end_tel.gates_cleared >= 2) ? 1u : 0u;
                    char sum[64];
                    std::snprintf(sum, sizeof(sum), "Gates:%u  Score:%.0f  Fuel:%.1fkg  %s",
                                  end_tel.gates_cleared, end_tel.score, end_tel.fuel_kg,
                                  end_tel.crashed ? "CRASHED" : "ALIVE");
                    copy_str_u8(er.summary, sizeof(er.summary), sum);

                    OrbShipState tmp_s{};
                    OrbArena tmp_a{};
                    orbital_init_binary_slalom(&tmp_s, &tmp_a);
                    uint32_t lc = 0;
                    for (uint32_t b = 0; b < tmp_a.body_count && lc < 16; ++b) {
                        er.landmark_pts[lc] = {tmp_a.bodies[b].pos.x, tmp_a.bodies[b].pos.y, tmp_a.bodies[b].pos.z};
                        er.landmark_radii[lc] = tmp_a.bodies[b].radius;
                        lc++;
                    }
                    for (uint32_t g = 0; g < tmp_a.gate_count && lc < 16; ++g) {
                        er.landmark_pts[lc] = {tmp_a.gates[g].pos.x, tmp_a.gates[g].pos.y, tmp_a.gates[g].pos.z};
                        er.landmark_radii[lc] = tmp_a.gates[g].radius * 0.5f;
                        lc++;
                    }
                    er.landmark_count = lc;
                    train_viz.on_eval_run(er);
                }

                TrainStepFrame tf{};
                tf.stamp = static_cast<uint64_t>(adam_step) * 1000000ULL;
                tf.iter = adam_step;
                tf.env_count = n_envs;
                tf.horizon_steps = steps;
                tf.mean_return = mean_f;
                tf.best_return = best_f;
                tf.p10_return = p10;
                tf.p50_return = p50;
                tf.p90_return = p90;
                tf.metrics[0] = 100.0f * static_cast<float>(positive_cnt) / static_cast<float>(n_envs);
                tf.metrics[1] = last_eval_gates;
                tf.metrics[2] = last_eval_score;
                tf.metrics[3] = last_eval_fuel;
                tf.event_flag = new_best ? 1u : 0u;
                tf.iter_ms = elapsed_ms;
                tf.env_steps_per_sec = sps;
                tf.total_env_steps_m = static_cast<float>(total_env_steps * 1e-6);
                const uint32_t hcnt = std::min<uint32_t>(n_envs, 2048u);
                tf.heatmap_count = hcnt;
                float lo = p10 - 50.0f;
                float span = std::max(p90 - lo + 50.0f, 1.0f);
                const uint32_t stride = std::max(1u, n_envs / hcnt);
                for (uint32_t i = 0; i < hcnt; ++i) {
                    float v = std::clamp((fitness[i * stride] - lo) / span, 0.0f, 1.0f);
                    tf.heatmap[i] = static_cast<uint8_t>(v * 255.0f);
                }
                train_viz.on_train_step(tf);
            }

            if (adam_step % 10u == 0u || adam_step == 1u) {
                std::printf("[ES] iter=%u envs=%u mean_f=%.1f best_f=%.1f (%.1fms, %.2fM steps/s)\n",
                            adam_step, n_envs, mean_f, best_f, elapsed_ms, sps * 1e-6f);
                std::fflush(stdout);
            }
        }

        if (!is_curriculum_train) {
            // Single PCIe download for all 64 x 24 ghost points!
            vk.download_words(ghosts_ssbo, 0, reinterpret_cast<uint32_t*>(ghost_pts_host.data()),
                              kGhostCount * kGhostPts * 4u);
            std::memset(out_ghosts, 0, sizeof(*out_ghosts));
            const uint32_t n_ghosts = std::min<uint32_t>(kGhostCount, n_envs);
            out_ghosts->count = n_ghosts;
            out_ghosts->best_fitness = best_f;
            out_ghosts->mean_fitness = mean_f;
            out_ghosts->rl_ms = elapsed_ms;

            uint32_t best_ghost = 0;
            float best_ghost_f = -1e9f;
            for (uint32_t g = 0; g < n_ghosts; ++g) {
                out_ghosts->ribbons[g].fitness = fitness[g];
                if (fitness[g] > best_ghost_f) { best_ghost_f = fitness[g]; best_ghost = g; }
                for (uint32_t p = 0; p < kGhostPts; ++p) {
                    const uint32_t base = (g * kGhostPts + p) * 4u;
                    out_ghosts->ribbons[g].pts[p] = {
                        ghost_pts_host[base + 0],
                        ghost_pts_host[base + 1],
                        ghost_pts_host[base + 2]
                    };
                }
            }
            out_ghosts->ribbons[best_ghost].is_winner = 1u;
        }

        world.restore_hero_vram();
        return true;
    }

    bool reset_policy() {
        init_theta();
        if (vk.valid() && weights_ssbo) {
            std::vector<uint32_t> zeros(kWeightCount, 0u);
            vk.upload_words(weights_ssbo, 0, reinterpret_cast<const uint32_t*>(theta.data()), kWeightCount);
            vk.upload_words(adam_m_ssbo, 0, zeros.data(), kWeightCount);
            vk.upload_words(adam_v_ssbo, 0, zeros.data(), kWeightCount);
        }
        return true;
    }
};

CCC_REGISTER_PLUGIN(SpaceRlVk)
