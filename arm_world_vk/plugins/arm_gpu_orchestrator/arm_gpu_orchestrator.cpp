#include "ccc/plugin_cpp.hpp"
#include "arm_cmd.h"
#include "arm_viz.h"
#include "arm_world_api.h"
#include "rhea_debug.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace arm_world_api::v1;
using namespace arm_cmd_stream::v1;
using namespace arm_viz_stream::v1;
using namespace rhea_debug::v1;

struct ArmGpuOrchestrator {
    static constexpr const char* kName = "arm_gpu_orchestrator";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_NONE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("world", ARM_WORLD_API_V1_CONTRACT_REF),
            ccc::uses("planner", ARM_WORLD_API_V1_CONTRACT_REF),
            ccc::uses_optional("safety_out", ARM_CMD_STREAM_V1_CONTRACT_REF),
            ccc::provides("safe_cmd_in", ARM_CMD_STREAM_V1_CONTRACT_REF),
            ccc::uses_optional("viz_out", ARM_VIZ_STREAM_V1_CONTRACT_REF),
            ccc::uses_optional("rhea_viz_out", RHEA_DEBUG_V1_CONTRACT_REF)
        );
    }

    IArmWorldClient world{};
    IArmPlannerClient planner{};
    IArmCmdSinkClient safety_out{};
    IArmVizSinkClient viz_out{};
    IRheaVizSinkClient rhea_viz_out{};

    float dt_s = 1.0f / 60.0f;
    uint32_t viz_decimate = 1;
    uint32_t log_every = 60;
    uint32_t seq = 0;

    bool has_safe_batch = false;
    ArmCmdBatch latest_safe_batch{};
    uint32_t watchdog_trips = 0;

    std::vector<ArmCmdOut> tmp_cmds;
    std::vector<ArmRibbonOut> tmp_ribbons;
    std::vector<ArmJoints> tmp_arms;
    std::vector<ArmObstacle> tmp_obs;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        world = ctx.use<IArmWorldClient>("world");
        planner = ctx.use<IArmPlannerClient>("planner");
        safety_out = ctx.use<IArmCmdSinkClient>("safety_out");
        viz_out = ctx.use<IArmVizSinkClient>("viz_out");
        rhea_viz_out = ctx.use<IRheaVizSinkClient>("rhea_viz_out");

        dt_s = static_cast<float>(cfg.f64("dt_s", 1.0 / 60.0));
        viz_decimate = static_cast<uint32_t>(std::max<int64_t>(1, cfg.i64("viz_decimate", 1)));
        log_every = static_cast<uint32_t>(std::max<int64_t>(1, cfg.i64("log_every", 60)));

        tmp_cmds.resize(64);
        tmp_ribbons.resize(32);
        tmp_arms.resize(64);
        tmp_obs.resize(16);

        return ctx.provide<IArmCmdSink>("safe_cmd_in", this);
    }

    // Async callback from safety_rt (via arm_cmd_rx on gpu_compute thread)
    bool on_cmds(ArmCmdBatch batch) {
        latest_safe_batch = batch;
        has_safe_batch = true;
        return true;
    }

    void tick(ccc::Context& ctx) {
        ArmGpuBuffers bufs{};
        if (!world.get_gpu_buffers(&bufs, 1)) return;

        ArmPlanStats pstats{};
        const uint64_t tick_seed = ctx.rand_u64();
        planner.plan_tick(bufs, dt_s, tick_seed, &pstats, 1);

        // If RT safety shield is wired (<= 64 arms), route commands through safety_rt
        if (safety_out.valid() && bufs.agent_count <= 64u) {
            const uint32_t n = planner.readback_cmds(tmp_cmds.data(), std::min<size_t>(64, bufs.agent_count));
            ArmCmdBatch batch{};
            batch.stamp = ctx.now_ns();
            batch.seq = ++seq;
            batch.count = n;
            for (uint32_t i = 0; i < n; ++i) {
                batch.cmds[i].agent_id = tmp_cmds[i].agent_id;
                for (int j = 0; j < 7; ++j) batch.cmds[i].qd_des[j] = tmp_cmds[i].qd_des[j];
                batch.cmds[i].fitness = tmp_cmds[i].fitness;
                batch.cmds[i].min_clearance_m = tmp_cmds[i].min_clearance_m;
                batch.cmds[i].in_fallback = static_cast<uint8_t>(tmp_cmds[i].in_fallback);
            }
            safety_out.on_cmds(batch);

            // Apply most recent safety-shielded command batch back to world
            if (has_safe_batch && latest_safe_batch.count > 0) {
                const uint32_t sn = std::min<uint32_t>(latest_safe_batch.count, 64u);
                for (uint32_t i = 0; i < sn; ++i) {
                    tmp_cmds[i].agent_id = latest_safe_batch.cmds[i].agent_id;
                    for (int j = 0; j < 7; ++j) tmp_cmds[i].qd_des[j] = latest_safe_batch.cmds[i].qd_des[j];
                    tmp_cmds[i].fitness = latest_safe_batch.cmds[i].fitness;
                    tmp_cmds[i].min_clearance_m = latest_safe_batch.cmds[i].min_clearance_m;
                    tmp_cmds[i].in_fallback = latest_safe_batch.cmds[i].in_fallback;
                    if (latest_safe_batch.cmds[i].in_fallback) ++watchdog_trips;
                }
                world.apply_host_cmds(tmp_cmds.data(), sn);
            }
        }

        world.step_world(dt_s);

        ArmWorldMetrics wm{};
        world.get_metrics(&wm, 1);

        // Emit decimated 3D viz frames + RHEA ribbons
        if (viz_out.valid() && (wm.step_idx % viz_decimate) == 0u) {
            const uint32_t na = world.get_arm_states(tmp_arms.data(), 64);
            const uint32_t no = world.get_obstacles(tmp_obs.data(), 16);

            ArmVizFrame vf{};
            vf.stamp = ctx.now_ns();
            vf.step_idx = wm.step_idx;
            vf.sim_time_s = wm.sim_time_s;
            vf.agent_count = na;
            vf.obstacle_count = no;
            vf.collision_count = wm.collision_count;
            vf.arms_at_goal = wm.arms_at_goal;
            vf.min_clearance_m = wm.min_clearance_m;
            vf.gpu_dispatch_ms = pstats.gpu_dispatch_ms + wm.world_gpu_ms;
            vf.rollouts_per_sec = pstats.rollouts_per_sec;
            vf.planner_mode = pstats.planner_mode;
            vf.watchdog_trips = watchdog_trips;

            for (uint32_t i = 0; i < na; ++i) {
                vf.arms[i].agent_id = tmp_arms[i].agent_id;
                for (int j = 0; j < 7; ++j) vf.arms[i].q[j] = tmp_arms[i].q[j];
                vf.arms[i].base_pos = tmp_arms[i].base_pos;
                vf.arms[i].base_yaw = tmp_arms[i].base_yaw;
                vf.arms[i].target_pos = tmp_arms[i].target_pos;
                vf.arms[i].fitness = (i < tmp_cmds.size()) ? tmp_cmds[i].fitness : 0.0f;
                vf.arms[i].min_clearance_m = wm.min_clearance_m;
                vf.arms[i].in_fallback = (has_safe_batch && i < latest_safe_batch.count)
                                             ? latest_safe_batch.cmds[i].in_fallback : 0u;
                vf.arms[i].at_goal = 0u;
            }
            for (uint32_t i = 0; i < no; ++i) {
                vf.obstacles[i].p0 = tmp_obs[i].p0;
                vf.obstacles[i].p1 = tmp_obs[i].p1;
                vf.obstacles[i].radius = tmp_obs[i].radius;
                vf.obstacles[i].kind = tmp_obs[i].kind;
            }
            viz_out.on_frame(vf);
        }

        if (rhea_viz_out.valid() && (wm.step_idx % viz_decimate) == 0u) {
            const uint32_t nr = planner.readback_ribbons(tmp_ribbons.data(), 32);
            if (nr > 0) {
                RheaVizBatch rb{};
                rb.stamp = ctx.now_ns();
                rb.count = nr;
                for (uint32_t i = 0; i < nr; ++i) {
                    rb.ribbons[i].agent_id = tmp_ribbons[i].agent_id;
                    for (int k = 0; k < 16; ++k) rb.ribbons[i].ee_pts[k] = tmp_ribbons[i].ee_pts[k];
                    rb.ribbons[i].fitness = tmp_ribbons[i].fitness;
                    rb.ribbons[i].is_elite = static_cast<uint8_t>(tmp_ribbons[i].is_elite);
                }
                rhea_viz_out.on_ribbons(rb);
            }
        }

        if ((wm.step_idx % log_every) == 0u) {
            char msg[256];
            std::snprintf(msg, sizeof(msg),
                "[step=%u t=%.2fs] mode=%s arms=%u gpu=%.3fms (plan=%.3f world=%.3f) rollouts=%.2fM/s goals=%u/%u min_clr=%.3fm cols=%u",
                wm.step_idx, wm.sim_time_s,
                pstats.planner_mode == 0 ? "Wave32-RHEA" : "IK-APF",
                wm.agent_count,
                pstats.gpu_dispatch_ms + wm.world_gpu_ms,
                pstats.gpu_dispatch_ms, wm.world_gpu_ms,
                pstats.rollouts_per_sec / 1e6f,
                wm.arms_at_goal, wm.agent_count,
                wm.min_clearance_m, wm.collision_count);
            ctx.info(msg);
        }
    }
};

CCC_REGISTER_PLUGIN(ArmGpuOrchestrator)
