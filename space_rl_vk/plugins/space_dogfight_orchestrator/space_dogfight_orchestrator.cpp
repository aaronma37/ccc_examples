#include "ccc/plugin_cpp.hpp"
#include "space_world_api.h"
#include "space_viz.h"
#include "rl_train_viz.h"
#include "space_ctrl.h"
#include "vk_context.h"
#include "orbital_c99.h"
#include "dogfight_rl_spv.h"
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

using namespace space_world_api::v1;
using namespace space_viz::v1;
using namespace rl_train_viz::v1;
using namespace space_ctrl::v1;
using namespace vk_context::v1;

namespace {

inline void copy_str_u8(uint8_t* dst, size_t cap, const char* src) {
    std::memset(dst, 0, cap);
    if (!src) return;
    size_t n = std::min(std::strlen(src), cap - 1);
    std::memcpy(dst, src, n);
}

constexpr uint32_t kWeightCount = 6857;
constexpr uint32_t kMaxLeague   = 16;
constexpr uint32_t kTotalSlots  = 1 + kMaxLeague; // slot 0 = Blue, 1..16 = League Pool
constexpr uint32_t kMaxEnvs     = 65536;
constexpr uint32_t kGhostCount  = 64;
constexpr uint32_t kGhostPts    = 24;
constexpr uint32_t kBatchChunk  = 48;
constexpr uint32_t kOppAce      = 99;
constexpr uint32_t kCkptMagic   = 0x44464C32u; // "DFL2"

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

struct alignas(16) GpuShipMirror {
    float    pos_fuel[4];
    float    vel_thr[4];
    float    quat[4];
    float    omega_therm[4];
    float    wheel_h_score[4];
    float    gimbal_pad[4];
    uint32_t flags[4];
    uint32_t meta[4];
};
static_assert(sizeof(GpuShipMirror) == 128, "GpuShipMirror must be 128 bytes");

struct alignas(16) GpuCombatMirror {
    float    stats[4]; // hp, heat, prev_dist, damage_dealt
    uint32_t flags[4]; // overheated, laser_firing, opp_pool_idx, kill_recorded
};
static_assert(sizeof(GpuCombatMirror) == 32, "GpuCombatMirror must be 32 bytes");

struct alignas(16) GpuSnapMirror {
    GpuShipMirror   ships[2];
    GpuCombatMirror combat[2];
};

struct DogfightPushConst {
    uint32_t env_count;
    uint32_t body_count;
    uint32_t iter_seed;
    float    sim_time_s;
    float    explore_sigma;
    uint32_t mode;
    uint32_t pool_size;
    uint32_t sample_idx;
};
static_assert(sizeof(DogfightPushConst) == 32, "DogfightPushConst must be 32 bytes");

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

uint32_t pack_combat_hud(float hp, float heat, uint32_t ovh) {
    uint32_t hpi = static_cast<uint32_t>(std::clamp(hp, 0.0f, 100.0f));
    uint32_t hti = static_cast<uint32_t>(std::clamp(heat * 100.0f, 0.0f, 100.0f));
    return (hpi << 16u) | (hti << 8u) | (ovh ? 1u : 0u);
}

} // namespace

struct SpaceDogfightOrchestrator {
    static constexpr const char* kName = "space_dogfight_orchestrator";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("vk", VK_CONTEXT_V1_CONTRACT_REF),
            ccc::uses("world", SPACE_WORLD_API_V1_CONTRACT_REF),
            ccc::uses_optional("viz_out", SPACE_VIZ_V1_CONTRACT_REF),
            ccc::uses_optional("train_viz", RL_TRAIN_VIZ_V1_CONTRACT_REF),
            ccc::provides("ctrl_in", SPACE_CTRL_V1_CONTRACT_REF)
        );
    }

    IVkContextClient       vk{};
    ISpaceWorldClient      world{};
    ISpaceVizSinkClient    viz_out{};
    IRlTrainVizSinkClient  train_viz{};
    bool                   meta_sent = false;
    OrbShipState             init_ship{};
    OrbArena                 arena{};

    uint64_t weights_ssbo = 0;
    uint64_t adam_m_ssbo  = 0;
    uint64_t adam_v_ssbo  = 0;
    uint64_t fitness_ssbo = 0;
    uint64_t adv_ssbo     = 0;
    uint64_t combat_ssbo  = 0;
    uint64_t snap_ssbo    = 0;
    uint64_t ghosts_ssbo  = 0;
    uint64_t df_pipe      = 0;
    uint64_t adam_pipe    = 0;
    uint64_t step_pipe    = 0;

    float    dt_s = 0.01f;
    uint32_t substeps = 2;
    uint32_t log_every = 50;
    uint32_t train_horizon = 200;
    uint32_t league_every = 20;
    float    lr = 0.020f;
    float    sigma = 0.08f;
    float    weight_decay = 0.004f;
    uint32_t iter_seed = 777u;
    uint32_t adam_step = 0u;
    uint32_t pool_size = 0u;
    uint32_t tick_count = 0u;
    uint32_t round_ticks = 0u;
    float    sim_time_s = 0.0f;
    float    blue_kills = 0.0f;
    float    red_kills  = 0.0f;
    float    best_mean_f = -1e9f;
    double   total_env_steps = 0.0;
    bool     train_only = false;
    bool     live_train = false;
    bool     branch_pending = false;
    bool     vs_ace_hero = false;
    std::string checkpoint_path;

    std::vector<float> theta_all; // kTotalSlots * kWeightCount
    std::vector<float> fitness;
    std::vector<float> blue_fit;
    std::vector<float> shaped_ranks;
    std::vector<float> ghost_pts_host;
    GpuShipMirror      hero_ships[2]{};
    GpuCombatMirror    hero_combat[2]{};

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        vk        = ctx.use<IVkContextClient>("vk");
        world     = ctx.use<ISpaceWorldClient>("world");
        viz_out   = ctx.use<ISpaceVizSinkClient>("viz_out");
        train_viz = ctx.use<IRlTrainVizSinkClient>("train_viz");

        dt_s           = static_cast<float>(cfg.f64("dt_s", 0.01));
        substeps       = static_cast<uint32_t>(cfg.i64("substeps", 2));
        log_every      = static_cast<uint32_t>(cfg.i64("log_every", 50));
        train_horizon  = static_cast<uint32_t>(cfg.i64("train_horizon", 200));
        league_every   = static_cast<uint32_t>(cfg.i64("league_every", 20));
        lr             = static_cast<float>(cfg.f64("lr", 0.020));
        sigma          = static_cast<float>(cfg.f64("sigma", 0.08));
        weight_decay   = static_cast<float>(cfg.f64("weight_decay", 0.004));
        train_only     = cfg.i64("train_only", 0) != 0;
        live_train     = cfg.i64("live_train", 0) != 0;
        vs_ace_hero    = cfg.i64("vs_ace_hero", 0) != 0;
        checkpoint_path = cfg.str("checkpoint_path", "");

        orbital_init_binary_slalom(&init_ship, &arena);
        return ctx.provide<ISpaceCtrlSink>("ctrl_in", this);
    }

    void init_weights() {
        theta_all.assign(kTotalSlots * kWeightCount, 0.0f);
        for (uint32_t i = 0; i < 2048; ++i)    theta_all[i] = 0.14f * philox_gauss_cpu(11u, 0u, i);
        for (uint32_t i = 2112; i < 6208; ++i) theta_all[i] = 0.11f * philox_gauss_cpu(11u, 1u, i);
        for (uint32_t i = 6272; i < 6848; ++i) theta_all[i] = 0.08f * philox_gauss_cpu(11u, 2u, i);
        theta_all[6848] = 0.20f; // throttle prior
        pool_size = 0;
        adam_step = 0;
        best_mean_f = -1e9f;
    }

    bool load_checkpoint(ccc::Context& ctx) {
        if (checkpoint_path.empty()) return false;
        std::ifstream ifs(checkpoint_path, std::ios::binary);
        if (!ifs) return false;
        uint32_t magic = 0, wcnt = 0, psize = 0;
        ifs.read(reinterpret_cast<char*>(&magic), sizeof(magic));
        ifs.read(reinterpret_cast<char*>(&wcnt), sizeof(wcnt));
        ifs.read(reinterpret_cast<char*>(&psize), sizeof(psize));
        if (magic != kCkptMagic || wcnt != kWeightCount || psize > kMaxLeague) return false;
        std::vector<float> loaded(kTotalSlots * kWeightCount, 0.0f);
        ifs.read(reinterpret_cast<char*>(loaded.data()), sizeof(float) * (1 + psize) * kWeightCount);
        if (!ifs) return false;
        theta_all = std::move(loaded);
        pool_size = psize;
        char msg[256];
        std::snprintf(msg, sizeof(msg), "space_dogfight: loaded League checkpoint (%u champions) from %s",
                      pool_size, checkpoint_path.c_str());
        ctx.info(msg);
        return true;
    }

    void save_checkpoint() {
        if (checkpoint_path.empty() || !vk.valid() || !weights_ssbo) return;
        vk.download_words(weights_ssbo, 0, reinterpret_cast<uint32_t*>(theta_all.data()),
                          (1 + pool_size) * kWeightCount);
        std::filesystem::path p(checkpoint_path);
        if (p.has_parent_path()) {
            std::error_code ec;
            std::filesystem::create_directories(p.parent_path(), ec);
        }
        std::ofstream ofs(checkpoint_path, std::ios::binary | std::ios::trunc);
        if (!ofs) return;
        uint32_t magic = kCkptMagic, wcnt = kWeightCount, psize = pool_size;
        ofs.write(reinterpret_cast<const char*>(&magic), sizeof(magic));
        ofs.write(reinterpret_cast<const char*>(&wcnt), sizeof(wcnt));
        ofs.write(reinterpret_cast<const char*>(&psize), sizeof(psize));
        ofs.write(reinterpret_cast<const char*>(theta_all.data()), sizeof(float) * (1 + pool_size) * kWeightCount);
    }

    bool record_df(const SpaceGpuBuffers& bufs, float t, float sig, uint32_t mode, uint32_t sample_idx = 0) {
        const uint64_t b[8] = {
            bufs.ships_ssbo, bufs.bodies_ssbo, bufs.cmds_ssbo,
            weights_ssbo, fitness_ssbo, combat_ssbo, snap_ssbo, ghosts_ssbo
        };
        DogfightPushConst pc{
            bufs.env_count, bufs.body_count, iter_seed, t, sig, mode, pool_size, sample_idx
        };
        uint32_t pw[sizeof(DogfightPushConst) / 4];
        std::memcpy(pw, &pc, sizeof(pc));
        const uint32_t groups = (mode == 2u || mode == 4u || mode == 5u || mode == 6u)
            ? 1u : ((bufs.env_count + 63u) / 64u);
        return vk.dispatch_compute(df_pipe, b, 8, pw, 8, groups, 1, 1);
    }

    bool record_step(const SpaceGpuBuffers& bufs, float t) {
        const uint64_t b[5] = {
            bufs.ships_ssbo, bufs.bodies_ssbo, bufs.gates_ssbo, bufs.cmds_ssbo, bufs.snap_ssbo
        };
        StepPushConst pc{bufs.env_count, bufs.body_count, bufs.gate_count, substeps, dt_s, t, 0u};
        uint32_t pw[sizeof(StepPushConst) / 4];
        std::memcpy(pw, &pc, sizeof(pc));
        const uint32_t groups = (bufs.env_count + 63u) / 64u;
        return vk.dispatch_compute(step_pipe, b, 5, pw, 7, groups, 1, 1);
    }

    bool dispatch_df(const SpaceGpuBuffers& bufs, float t, float sig, uint32_t mode, uint32_t sample_idx = 0) {
        if (!record_df(bufs, t, sig, mode, sample_idx)) return false;
        return vk.submit_and_wait_ms() >= 0.0f;
    }

    bool dispatch_es_adam(uint32_t n_matches, float step_lr, float step_sigma) {
        const uint32_t n_pairs = n_matches / 2u;
        adam_step += 1u;
        const float b1c = 1.0f - std::pow(0.9f, static_cast<float>(adam_step));
        const float b2c = 1.0f - std::pow(0.999f, static_cast<float>(adam_step));

        compute_centered_ranks(blue_fit, n_matches, shaped_ranks);
        vk.upload_words(adv_ssbo, 0, reinterpret_cast<const uint32_t*>(shaped_ranks.data()), n_matches);

        const uint64_t b[4] = {weights_ssbo, adam_m_ssbo, adam_v_ssbo, adv_ssbo};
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

    void promote_blue_to_league(ccc::Context& ctx) {
        vk.download_words(weights_ssbo, 0, reinterpret_cast<uint32_t*>(theta_all.data()), kWeightCount);
        uint32_t slot = (pool_size < kMaxLeague) ? pool_size : (adam_step % kMaxLeague);
        if (pool_size < kMaxLeague) pool_size += 1u;
        std::memcpy(&theta_all[(1 + slot) * kWeightCount], &theta_all[0], sizeof(float) * kWeightCount);
        vk.upload_words(weights_ssbo, (1 + slot) * kWeightCount,
                        reinterpret_cast<const uint32_t*>(&theta_all[(1 + slot) * kWeightCount]), kWeightCount);
        save_checkpoint();
        char msg[128];
        std::snprintf(msg, sizeof(msg), "1v1 League: promoted Blue champion to slot %u (pool=%u)", slot, pool_size);
        ctx.info(msg);
    }

    uint32_t hero_opponent_idx() const {
        if (vs_ace_hero || pool_size == 0u) return kOppAce;
        return pool_size - 1u;
    }

    bool on_thread_start(ccc::Context& ctx) {
        if (!vk.valid() || !vk.is_ready()) return false;
        init_weights();
        load_checkpoint(ctx);

        fitness.assign(kMaxEnvs, 0.0f);
        blue_fit.assign(kMaxEnvs / 2u, 0.0f);
        shaped_ranks.assign(kMaxEnvs / 2u, 0.0f);
        ghost_pts_host.assign(kGhostCount * kGhostPts * 4u, 0.0f);

        weights_ssbo = vk.create_buffer({sizeof(float) * kTotalSlots * kWeightCount, 2u, 0u});
        adam_m_ssbo  = vk.create_buffer({sizeof(float) * kWeightCount, 2u, 0u});
        adam_v_ssbo  = vk.create_buffer({sizeof(float) * kWeightCount, 2u, 0u});
        fitness_ssbo = vk.create_buffer({sizeof(float) * kMaxEnvs, 2u, 0u});
        adv_ssbo     = vk.create_buffer({sizeof(float) * (kMaxEnvs / 2u), 2u, 0u});
        combat_ssbo  = vk.create_buffer({sizeof(GpuCombatMirror) * kMaxEnvs, 2u, 0u});
        snap_ssbo    = vk.create_buffer({sizeof(GpuSnapMirror), 2u, 0u});
        ghosts_ssbo  = vk.create_buffer({sizeof(float) * 4u * kGhostCount * kGhostPts, 2u, 0u});

        if (!weights_ssbo || !adam_m_ssbo || !adam_v_ssbo || !fitness_ssbo ||
            !adv_ssbo || !combat_ssbo || !snap_ssbo || !ghosts_ssbo) {
            ctx.error("space_dogfight_orchestrator: failed to allocate VRAM buffers");
            return false;
        }

        std::vector<uint32_t> zeros(kWeightCount, 0u);
        vk.upload_words(weights_ssbo, 0, reinterpret_cast<const uint32_t*>(theta_all.data()),
                        kTotalSlots * kWeightCount);
        vk.upload_words(adam_m_ssbo, 0, zeros.data(), kWeightCount);
        vk.upload_words(adam_v_ssbo, 0, zeros.data(), kWeightCount);

        df_pipe = vk.create_compute_pipeline(
            kDogfightRlSpv, kDogfightRlSpv_COUNT, 8u, sizeof(DogfightPushConst), false
        );
        adam_pipe = vk.create_compute_pipeline(
            kEsAdamUpdateSpv, kEsAdamUpdateSpv_COUNT, 4u, sizeof(EsAdamPushConst), true
        );
        step_pipe = vk.create_compute_pipeline(
            kSpaceStepSpv, kSpaceStepSpv_COUNT, 5u, sizeof(StepPushConst), false
        );
        if (!df_pipe || !adam_pipe || !step_pipe) return false;

        SpaceGpuBuffers bufs{};
        if (world.get_gpu_buffers(&bufs, 1)) {
            dispatch_df(bufs, 0.0f, 0.0f, 1u);
            dispatch_df(bufs, 0.0f, 0.0f, 6u, hero_opponent_idx());
            dispatch_df(bufs, 0.0f, 0.0f, 2u); // initial snapshot
        }
        ctx.info("space_dogfight_orchestrator: initialized Batched League Self-Play + Counterfactual Kill-Cam");
        return true;
    }

    void on_thread_stop(ccc::Context&) {
        if (vk.valid()) {
            if (df_pipe)      vk.destroy_pipeline(df_pipe);
            if (adam_pipe)    vk.destroy_pipeline(adam_pipe);
            if (step_pipe)    vk.destroy_pipeline(step_pipe);
            if (weights_ssbo) vk.destroy_buffer(weights_ssbo);
            if (adam_m_ssbo)  vk.destroy_buffer(adam_m_ssbo);
            if (adam_v_ssbo)  vk.destroy_buffer(adam_v_ssbo);
            if (fitness_ssbo) vk.destroy_buffer(fitness_ssbo);
            if (adv_ssbo)     vk.destroy_buffer(adv_ssbo);
            if (combat_ssbo)  vk.destroy_buffer(combat_ssbo);
            if (snap_ssbo)    vk.destroy_buffer(snap_ssbo);
            if (ghosts_ssbo)  vk.destroy_buffer(ghosts_ssbo);
        }
        df_pipe = adam_pipe = step_pipe = weights_ssbo = adam_m_ssbo = adam_v_ssbo = 0;
        fitness_ssbo = adv_ssbo = combat_ssbo = snap_ssbo = ghosts_ssbo = 0;
    }

    void run_league_train_iter(ccc::Context& ctx, const SpaceGpuBuffers& bufs) {
        const auto t0 = std::chrono::steady_clock::now();
        record_df(bufs, sim_time_s, 0.0f, 2u); // save live hero match
        record_df(bufs, 0.0f, 0.0f, 1u);       // init randomized matches
        vk.submit_and_wait_ms();

        float t = std::fmod(static_cast<float>(iter_seed) * 4.13f, 45.0f); // Randomized asteroid phase!
        uint32_t in_batch = 0;
        for (uint32_t s = 0; s < train_horizon; ++s) {
            record_df(bufs, t, sigma, 0u);
            record_step(bufs, t);
            t += dt_s * substeps;
            in_batch += 1;
            if (in_batch >= kBatchChunk) {
                vk.submit_and_wait_ms();
                in_batch = 0;
            }
        }
        if (in_batch > 0) vk.submit_and_wait_ms();

        const uint32_t n_matches = std::min(bufs.env_count, kMaxEnvs) / 2u;
        vk.download_words(fitness_ssbo, 0, reinterpret_cast<uint32_t*>(fitness.data()), n_matches * 2u);

        float mean_b = 0.0f, best_b = -1e9f;
        uint32_t wins = 0;
        for (uint32_t m = 0; m < n_matches; ++m) {
            float fb = fitness[2u * m];
            float fr = fitness[2u * m + 1u];
            blue_fit[m] = fb;
            mean_b += fb;
            if (fb > best_b) best_b = fb;
            if (fb > fr) wins += 1u;
        }
        mean_b /= static_cast<float>(n_matches);
        float win_rate = static_cast<float>(wins) / static_cast<float>(n_matches);

        std::vector<float> sorted_b(blue_fit.begin(), blue_fit.begin() + n_matches);
        std::sort(sorted_b.begin(), sorted_b.end());
        float p10 = sorted_b[n_matches / 10u];
        float p50 = sorted_b[n_matches / 2u];
        float p90 = sorted_b[(n_matches * 9u) / 10u];

        dispatch_es_adam(n_matches, lr, sigma);
        iter_seed += 1u;

        bool new_best = false;
        if (mean_b > best_mean_f) {
            best_mean_f = mean_b;
            save_checkpoint();
            new_best = true;
        }
        bool did_promote = false;
        if (league_every > 0 && (adam_step % league_every) == 0u) {
            promote_blue_to_league(ctx);
            did_promote = true;
        }

        float ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
        double iter_steps = static_cast<double>(n_matches * 2u) * static_cast<double>(train_horizon);
        total_env_steps += iter_steps;
        float sps = static_cast<float>(iter_steps / std::max(ms * 1e-3, 1e-6));

        if (train_viz.valid()) {
            if (!meta_sent) {
                TrainRunMeta meta{};
                meta.stamp = static_cast<uint64_t>(adam_step) * 1000000ULL;
                copy_str_u8(meta.run_name, sizeof(meta.run_name), "1v1 Space Dogfight League");
                copy_str_u8(meta.algo_name, sizeof(meta.algo_name), "OpenAI-ES + AdamW + League");
                copy_str_u8(meta.env_name, sizeof(meta.env_name), "space_sim_vk (1v1 Orbital)");
                copy_str_u8(meta.metric0_name, sizeof(meta.metric0_name), "Win Rate %");
                copy_str_u8(meta.metric1_name, sizeof(meta.metric1_name), "League Pool");
                copy_str_u8(meta.metric2_name, sizeof(meta.metric2_name), "Best Blue");
                copy_str_u8(meta.metric3_name, sizeof(meta.metric3_name), "P90 Return");
                copy_str_u8(meta.best_ckpt_path, sizeof(meta.best_ckpt_path), checkpoint_path.c_str());
                copy_str_u8(meta.eval_launch_cmd, sizeof(meta.eval_launch_cmd),
                            "/home/aaron-ma/dc_repos/demo_space_acrobat/run.sh dogfight_1v1");
                train_viz.on_run_meta(meta);
                meta_sent = true;
            }

            if (adam_step == 1u || new_best || did_promote || (adam_step % 15u == 0u)) {
                dispatch_df(bufs, 0.0f, 0.0f, 6u, hero_opponent_idx());
                EvalRunFrame er{};
                er.stamp = static_cast<uint64_t>(adam_step) * 1000000ULL;
                er.iter = adam_step;
                const uint32_t eval_steps = 480u; // 9.6s full dogfight eval
                er.traj_count = 96u;
                er.opp_count  = 96u;
                for (uint32_t es = 0; es < eval_steps; ++es) {
                    dispatch_df(bufs, es * dt_s * substeps, 0.0f, 0u);
                    world.step_batch(dt_s, substeps);
                    if ((es % 5u) == 0u) {
                        vk.download_words(bufs.ships_ssbo, 0, reinterpret_cast<uint32_t*>(hero_ships),
                                          (sizeof(GpuShipMirror) * 2u) / sizeof(uint32_t));
                        er.traj_pts[es / 5u] = {hero_ships[0].pos_fuel[0], hero_ships[0].pos_fuel[1], hero_ships[0].pos_fuel[2]};
                        er.opp_pts[es / 5u]  = {hero_ships[1].pos_fuel[0], hero_ships[1].pos_fuel[1], hero_ships[1].pos_fuel[2]};
                    }
                }
                vk.download_words(combat_ssbo, 0, reinterpret_cast<uint32_t*>(hero_combat),
                                  (sizeof(GpuCombatMirror) * 2u) / sizeof(uint32_t));
                float bhp = hero_combat[0].stats[0];
                float rhp = hero_combat[1].stats[0];
                er.total_return = bhp - rhp;
                er.primary_stat = bhp;
                er.duration_s   = eval_steps * dt_s * substeps;
                er.success      = (bhp > rhp) ? 1u : 0u;
                char sum[64];
                std::snprintf(sum, sizeof(sum), "Blue HP:%.0f vs Red HP:%.0f | Win:%.1f%% Pool:%u",
                              bhp, rhp, 100.0f * win_rate, pool_size);
                copy_str_u8(er.summary, sizeof(er.summary), sum);

                er.landmark_count = std::min<uint32_t>(arena.body_count, 16u);
                for (uint32_t b = 0; b < er.landmark_count; ++b) {
                    er.landmark_pts[b]   = {arena.bodies[b].pos.x, arena.bodies[b].pos.y, arena.bodies[b].pos.z};
                    er.landmark_radii[b] = arena.bodies[b].radius;
                }
                train_viz.on_eval_run(er);
            }

            TrainStepFrame tf{};
            tf.stamp = static_cast<uint64_t>(adam_step) * 1000000ULL;
            tf.iter = adam_step;
            tf.env_count = n_matches * 2u;
            tf.horizon_steps = train_horizon;
            tf.mean_return = mean_b;
            tf.best_return = best_b;
            tf.p10_return = p10;
            tf.p50_return = p50;
            tf.p90_return = p90;
            tf.metrics[0] = 100.0f * win_rate;
            tf.metrics[1] = static_cast<float>(pool_size);
            tf.metrics[2] = best_b;
            tf.metrics[3] = p90;
            tf.event_flag = did_promote ? 2u : (new_best ? 1u : 0u);
            tf.iter_ms = ms;
            tf.env_steps_per_sec = sps;
            tf.total_env_steps_m = static_cast<float>(total_env_steps * 1e-6);
            const uint32_t hcnt = std::min<uint32_t>(n_matches, 2048u);
            tf.heatmap_count = hcnt;
            float lo = p10 - 50.0f;
            float span = std::max(p90 - lo + 50.0f, 1.0f);
            const uint32_t stride = std::max(1u, n_matches / hcnt);
            for (uint32_t m = 0; m < hcnt; ++m) {
                float v = std::clamp((blue_fit[m * stride] - lo) / span, 0.0f, 1.0f);
                tf.heatmap[m] = static_cast<uint8_t>(v * 255.0f);
            }
            train_viz.on_train_step(tf);
        }

        if (adam_step % 10u == 0u || adam_step == 1u) {
            std::printf("[1v1-ES] iter=%u matches=%u mean_blue=%.1f best=%.1f win=%.1f%% pool=%u (%.1fms, %.2fM steps/s)\n",
                        adam_step, n_matches, mean_b, best_b, 100.0f * win_rate, pool_size, ms, sps * 1e-6f);
            std::fflush(stdout);
        }

        dispatch_df(bufs, sim_time_s, 0.0f, 4u); // restore live hero match
    }

    void run_counterfactual_killcam(ccc::Context& ctx, const SpaceGpuBuffers& bufs, bool use_existing_snap) {
        const auto t0 = std::chrono::steady_clock::now();
        if (!use_existing_snap) {
            dispatch_df(bufs, sim_time_s, 0.0f, 2u);
        }
        dispatch_df(bufs, sim_time_s, 0.0f, 3u); // fork all 1024 matches from snapshot

        const uint32_t steps = 48u;
        float t = sim_time_s;
        for (uint32_t s = 0; s < steps; ++s) {
            dispatch_df(bufs, t, sigma * 1.4f, 0u);
            world.step_batch(dt_s, substeps);
            t += dt_s * substeps;
            uint32_t pt_idx = (s * kGhostPts) / steps;
            if (pt_idx < kGhostPts && (s == 0 || ((s - 1) * kGhostPts) / steps != pt_idx)) {
                dispatch_df(bufs, t, 0.0f, 5u, pt_idx);
            }
        }
        dispatch_df(bufs, t, 0.0f, 5u, kGhostPts - 1u);

        const uint32_t n_matches = std::min(bufs.env_count, kMaxEnvs) / 2u;
        vk.download_words(fitness_ssbo, 0, reinterpret_cast<uint32_t*>(fitness.data()), n_matches * 2u);
        vk.download_words(ghosts_ssbo, 0, reinterpret_cast<uint32_t*>(ghost_pts_host.data()),
                          kGhostCount * kGhostPts * 4u);

        float mean_b = 0.0f, best_b = -1e9f;
        uint32_t best_ghost = 0;
        float best_ghost_f = -1e9f;
        for (uint32_t m = 0; m < n_matches; ++m) {
            float f = fitness[2u * m];
            mean_b += f;
            if (f > best_b) best_b = f;
            if (m < kGhostCount && f > best_ghost_f) { best_ghost_f = f; best_ghost = m; }
        }
        mean_b /= static_cast<float>(n_matches);

        if (viz_out.valid()) {
            GhostVizBatch gv{};
            gv.stamp = static_cast<uint64_t>(sim_time_s * 1e9);
            gv.count = kGhostCount;
            for (uint32_t g = 0; g < kGhostCount; ++g) {
                gv.ribbons[g].fitness = fitness[2u * g];
                gv.ribbons[g].is_winner = (g == best_ghost) ? 1u : 0u;
                for (uint32_t p = 0; p < kGhostPts; ++p) {
                    const uint32_t base = (g * kGhostPts + p) * 4u;
                    gv.ribbons[g].pts[p] = {
                        ghost_pts_host[base + 0],
                        ghost_pts_host[base + 1],
                        ghost_pts_host[base + 2]
                    };
                }
            }
            viz_out.on_ghosts(gv);
        }

        dispatch_df(bufs, sim_time_s, 0.0f, 4u); // restore hero pair!
        float ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
        char msg[160];
        std::snprintf(msg, sizeof(msg), "1v1 Counterfactual Kill-Cam: best_blue=%.1f mean=%.1f (1024 matches, %.1fms)",
                      best_b, mean_b, ms);
        ctx.info(msg);
    }

    bool on_ctrl(const SpaceCtrlCmd& cmd) {
        if (cmd.kind == 1) branch_pending = true;
        if (cmd.kind == 5) vs_ace_hero = !vs_ace_hero; // [S] toggle Red: League Champion vs Scripted Ace
        if (cmd.kind == 6) live_train = !live_train;
        if (cmd.kind == 4) {
            SpaceGpuBuffers bufs{};
            if (world.get_gpu_buffers(&bufs, 1)) {
                iter_seed += 1u;
                dispatch_df(bufs, 0.0f, 0.0f, 6u, hero_opponent_idx());
                dispatch_df(bufs, 0.0f, 0.0f, 2u);
            }
            round_ticks = 0;
        }
        return true;
    }

    bool tick(ccc::Context& ctx) {
        SpaceGpuBuffers bufs{};
        if (!world.valid() || !world.get_gpu_buffers(&bufs, 1)) return false;

        if (train_only) {
            run_league_train_iter(ctx, bufs);
            return true;
        }

        // Rolling pre-kill snapshot every 1.0s (50 ticks) for Counterfactual Kill-Cam
        if ((round_ticks % 50u) == 0u) {
            dispatch_df(bufs, sim_time_s, 0.0f, 2u);
        }

        if (branch_pending) {
            branch_pending = false;
            run_counterfactual_killcam(ctx, bufs, false);
        } else if (live_train && (tick_count > 0) && (tick_count % 60u == 0u)) {
            run_league_train_iter(ctx, bufs);
            run_counterfactual_killcam(ctx, bufs, false);
        }

        dispatch_df(bufs, sim_time_s, 0.0f, 0u);
        world.step_batch(dt_s, substeps);
        sim_time_s += dt_s * substeps;
        tick_count += 1u;
        round_ticks += 1u;

        vk.download_words(bufs.ships_ssbo, 0, reinterpret_cast<uint32_t*>(hero_ships),
                          (sizeof(GpuShipMirror) * 2u) / sizeof(uint32_t));
        vk.download_words(combat_ssbo, 0, reinterpret_cast<uint32_t*>(hero_combat),
                          (sizeof(GpuCombatMirror) * 2u) / sizeof(uint32_t));

        const auto& b  = hero_ships[0];
        const auto& r  = hero_ships[1];
        const auto& cb = hero_combat[0];
        const auto& cr = hero_combat[1];

        bool b_dead = (cb.stats[0] <= 0.0f) || (b.flags[3] != 0u);
        bool r_dead = (cr.stats[0] <= 0.0f) || (r.flags[3] != 0u);

        if (b_dead || r_dead || round_ticks > 1500u) {
            if (r_dead && !b_dead) {
                blue_kills += 1.0f;
                ctx.info("1v1 ROUND: BLUE KILL! Spawning next engagement...");
            } else if (b_dead && !r_dead) {
                red_kills += 1.0f;
                ctx.info("1v1 ROUND: RED KILL! Running Counterfactual Kill-Cam from 1.0s ago...");
                run_counterfactual_killcam(ctx, bufs, true);
            }
            iter_seed += 1u;
            dispatch_df(bufs, sim_time_s, 0.0f, 6u, hero_opponent_idx());
            dispatch_df(bufs, sim_time_s, 0.0f, 2u);
            round_ticks = 0;
        }

        if (viz_out.valid()) {
            orbital_update_arena(&arena, sim_time_s);
            SpaceVizFrame vf{};
            vf.stamp = static_cast<uint64_t>(sim_time_s * 1e9);
            vf.step_idx = tick_count;
            vf.sim_time_s = sim_time_s;
            vf.ship_pos = {b.pos_fuel[0], b.pos_fuel[1], b.pos_fuel[2]};
            vf.ship_vel = {b.vel_thr[0],  b.vel_thr[1],  b.vel_thr[2]};
            vf.ship_quat = {b.quat[0], b.quat[1], b.quat[2], b.quat[3]};
            vf.ship_omega = {b.omega_therm[0], b.omega_therm[1], b.omega_therm[2]};
            vf.wheel_h = {b.wheel_h_score[0], b.wheel_h_score[1], b.wheel_h_score[2]};
            vf.gimbal[0] = b.gimbal_pad[0];
            vf.gimbal[1] = b.gimbal_pad[1];
            vf.throttle_act = b.vel_thr[3];
            vf.fuel_kg = b.pos_fuel[3];
            vf.score = blue_kills;
            vf.training_active = live_train ? 1 : 0;
            vf.active_envs = bufs.env_count;
            vf.enemy_present = 1;
            vf.blue_laser = cb.flags[1] ? 1 : 0;
            vf.red_laser  = cr.flags[1] ? 1 : 0;
            vf.enemy_pos  = {r.pos_fuel[0], r.pos_fuel[1], r.pos_fuel[2]};
            vf.enemy_vel  = {r.vel_thr[0],  r.vel_thr[1],  r.vel_thr[2]};
            vf.enemy_quat = {r.quat[0], r.quat[1], r.quat[2], r.quat[3]};
            vf.enemy_throttle = r.vel_thr[3];
            vf.enemy_score = red_kills;
            // Pack HP, heat, overheat cleanly into unused gate counters (contract-immutable!)
            vf.gates_cleared = pack_combat_hud(cb.stats[0], cb.stats[1], cb.flags[0]);
            vf.gate_total    = pack_combat_hud(cr.stats[0], cr.stats[1], cr.flags[0]);
            vf.body_count = arena.body_count;
            vf.gate_count = 0;
            for (uint32_t i = 0; i < arena.body_count && i < 8; ++i) {
                const auto& bd = arena.bodies[i];
                vf.bodies[i] = {{bd.pos.x, bd.pos.y, bd.pos.z}, bd.radius, bd.mu, (bd.j2 > 0.0f) ? 1u : 0u};
            }
            viz_out.on_frame(vf);
        }

        if (log_every > 0 && (tick_count % log_every) == 0) {
            float dx = r.pos_fuel[0] - b.pos_fuel[0];
            float dy = r.pos_fuel[1] - b.pos_fuel[1];
            float dz = r.pos_fuel[2] - b.pos_fuel[2];
            float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
            char buf[192];
            std::snprintf(buf, sizeof(buf),
                          "1v1 t=%.1fs dist=%.0fm | Blue HP=%.0f Kills=%.0f | Red HP=%.0f Kills=%.0f (%s)",
                          sim_time_s, dist, cb.stats[0], blue_kills, cr.stats[0], red_kills,
                          vs_ace_hero ? "Ace" : "League");
            ctx.info(buf);
        }
        return true;
    }
};

CCC_REGISTER_PLUGIN(SpaceDogfightOrchestrator)
