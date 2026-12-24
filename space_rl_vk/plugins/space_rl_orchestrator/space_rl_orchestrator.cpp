#include "ccc/plugin_cpp.hpp"
#include "space_rl_api.h"
#include "space_world_api.h"
#include "space_viz.h"
#include "space_ctrl.h"
#include "orbital_c99.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

using namespace space_rl_api::v1;
using namespace space_world_api::v1;
using namespace space_viz::v1;
using namespace space_ctrl::v1;

struct SpaceRlOrchestrator {
    static constexpr const char* kName = "space_rl_orchestrator";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("world", SPACE_WORLD_API_V1_CONTRACT_REF),
            ccc::uses("rl", SPACE_RL_API_V1_CONTRACT_REF),
            ccc::uses_optional("viz_out", SPACE_VIZ_V1_CONTRACT_REF),
            ccc::provides("ctrl_in", SPACE_CTRL_V1_CONTRACT_REF)
        );
    }

    ISpaceWorldClient   world{};
    ISpaceRlClient      rl{};
    ISpaceVizSinkClient viz_out{};
    OrbShipState        init_ship{};
    OrbArena            arena{};

    float    dt_s = 0.01f;
    uint32_t substeps = 2;
    uint32_t log_every = 50;
    uint32_t horizon_steps = 48;
    uint32_t train_horizon = 140;
    uint32_t pretrain_iters = 0;
    bool     train_only = false;
    bool     live_train = false;
    bool     branch_pending = false;
    uint32_t tick_count = 0;
    uint32_t train_iter = 0;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        world   = ctx.use<ISpaceWorldClient>("world");
        rl      = ctx.use<ISpaceRlClient>("rl");
        viz_out = ctx.use<ISpaceVizSinkClient>("viz_out");
        dt_s = static_cast<float>(cfg.f64("dt_s", 0.01));
        substeps = static_cast<uint32_t>(cfg.i64("substeps", 2));
        log_every = static_cast<uint32_t>(cfg.i64("log_every", 50));
        horizon_steps = static_cast<uint32_t>(cfg.i64("horizon_steps", 48));
        train_horizon = static_cast<uint32_t>(cfg.i64("train_horizon", 140));
        pretrain_iters = static_cast<uint32_t>(cfg.i64("pretrain_iters", 0));
        train_only = cfg.i64("train_only", 0) != 0;
        live_train = cfg.i64("live_train", 0) != 0;

        orbital_init_binary_slalom(&init_ship, &arena);
        return ctx.provide<ISpaceCtrlSink>("ctrl_in", this);
    }

    void trigger_branch_and_stream(ccc::Context& ctx, float sim_time_s) {
        RlGhostBatch rg{};
        if (!rl.run_branch(sim_time_s, horizon_steps, &rg, 1)) return;

        if (viz_out.valid()) {
            GhostVizBatch gv{};
            gv.stamp = static_cast<uint64_t>(sim_time_s * 1e9);
            gv.count = std::min<uint32_t>(rg.count, 64u);
            for (uint32_t i = 0; i < gv.count; ++i) {
                for (int p = 0; p < 24; ++p) gv.ribbons[i].pts[p] = rg.ribbons[i].pts[p];
                gv.ribbons[i].final_quat = rg.ribbons[i].final_quat;
                gv.ribbons[i].fitness = rg.ribbons[i].fitness;
                gv.ribbons[i].is_winner = rg.ribbons[i].is_winner;
            }
            viz_out.on_ghosts(gv);
        }

        char msg[160];
        std::snprintf(msg, sizeof(msg),
                      "bullet-time branch: best=%.1f mean=%.1f (2048 envs x %u steps, %.1fms)",
                      rg.best_fitness, rg.mean_fitness, horizon_steps, rg.rl_ms);
        ctx.info(msg);
    }

    bool on_ctrl(const SpaceCtrlCmd& cmd) {
        if (!world.valid()) return false;
        switch (cmd.kind) {
            case 1: branch_pending = true; break;
            case 3: world.inject_hero_rcs_fault(cmd.arg_u32); break;
            case 4:
                world.reset_world();
                tick_count = 0;
                if (cmd.arg_u32 == 1) rl.reset_policy();
                break;
            case 6: live_train = !live_train; break;
            default: break;
        }
        return true;
    }

    bool tick(ccc::Context& ctx) {
        if (!world.valid() || !rl.valid()) return false;

        // Headless fast-training mode: 1 curriculum ES+Adam iteration per tick
        if (train_only) {
            rl.run_branch(0.0f, train_horizon, nullptr, 0);
            train_iter += 1;
            if (log_every > 0 && (train_iter % log_every) == 0) {
                // Quick deterministic eval rollout from standard start
                world.reset_world();
                for (uint32_t s = 0; s < 350; ++s) {
                    rl.eval_hero(s * dt_s * substeps);
                    world.step_batch(dt_s, substeps);
                }
                SpaceWorldMetrics m{};
                if (world.get_metrics(&m, 1)) {
                    char buf[192];
                    std::snprintf(buf, sizeof(buf),
                                  "TRAIN iter=%u | Eval(7.0s): gates=%u score=%.1f fuel=%.1fkg crashed=%u",
                                  train_iter, m.hero_gates_cleared, m.hero_score, m.hero_fuel_kg, m.hero_crashed);
                    ctx.info(buf);
                }
                world.reset_world();
            }
            return true;
        }

        if (tick_count == 0 && pretrain_iters > 0) {
            for (uint32_t i = 0; i < pretrain_iters; ++i) {
                rl.run_branch(0.0f, train_horizon, nullptr, 0);
            }
            world.reset_world();
        }

        SpaceHeroTelemetry tel{};
        world.get_hero_telemetry(&tel, 1);

        // Auto-reset hero if crashed or out of fuel in demo loop
        if (tel.crashed || tel.sim_time_s > 45.0f) {
            world.reset_world();
            tick_count = 0;
            world.get_hero_telemetry(&tel, 1);
        }

        if (branch_pending) {
            branch_pending = false;
            trigger_branch_and_stream(ctx, tel.sim_time_s);
        } else if (live_train && (tick_count > 0) && (tick_count % 40 == 0)) {
            // Background curriculum update (doesn't overfit to local state!) + show ghosts
            rl.run_branch(0.0f, train_horizon, nullptr, 0);
            trigger_branch_and_stream(ctx, tel.sim_time_s);
        }

        rl.eval_hero(tel.sim_time_s);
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
            vf.training_active = live_train ? 1 : 0;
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
                uint32_t cur_idx = tel.next_gate_idx % arena.gate_count;
                uint32_t st = (i == cur_idx) ? 1u : ((i < tel.gates_cleared) ? 2u : 0u);
                vf.gates[i] = {{g.pos.x, g.pos.y, g.pos.z}, {g.quat.x, g.quat.y, g.quat.z, g.quat.w}, g.radius, g.gate_flags, st};
            }
            viz_out.on_frame(vf);
        }

        if (log_every > 0 && (tick_count % log_every) == 0) {
            SpaceWorldMetrics m{};
            if (world.get_metrics(&m, 1)) {
                char buf[192];
                std::snprintf(buf, sizeof(buf),
                              "RL tick=%u t=%.2fs gates=%u score=%.1f fuel=%.2fkg gpu=%.3fms",
                              m.step_idx, m.sim_time_s,
                              m.hero_gates_cleared, m.hero_score, m.hero_fuel_kg, m.gpu_step_ms);
                ctx.info(buf);
            }
        }
        return true;
    }
};

CCC_REGISTER_PLUGIN(SpaceRlOrchestrator)
