#include "ccc/plugin_cpp.hpp"
#include "cbf3d.h"
#include "motion_control.h"

#include <cmath>
#include <cstdint>

using namespace motion_control::v1;

namespace {
constexpr uint32_t kMaxAgents = 8;
constexpr uint32_t kMaxObs = 32;
constexpr uint32_t kRolloutSteps = 8;

struct AgentNavBuf {
    NavAgentInput input{};
    uint32_t obs_count = 0;
    CbfObstacle obs[kMaxObs]{};
    RolloutPoint rollout[kRolloutSteps]{};
};
} // namespace

// Reusable MEM_STATIC_ONLY 3D CBF/ORCA multi-agent & obstacle local navigator.
struct NavCbfOrca {
    static constexpr const char* kName = "nav_cbf_orca";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;

    static constexpr auto interfaces() {
        return ccc::interfaces(ccc::provides("nav_api", MOTION_CONTROL_V1_CONTRACT_REF));
    }

    float safety_margin_m = 0.58f;
    float cbf_gamma = 1.65f;
    float rollout_dt_s = 0.22f;

    AgentNavBuf bufs[kMaxAgents]{};

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        safety_margin_m = static_cast<float>(cfg.f64("safety_margin_m", 0.58));
        cbf_gamma       = static_cast<float>(cfg.f64("cbf_gamma",       1.65));
        rollout_dt_s    = static_cast<float>(cfg.f64("rollout_dt_s",    0.22));
        return ctx.provide<ILocalNavigator>("nav_api", this);
    }

    bool begin_agent(NavAgentInput input) {
        if (input.agent_id >= kMaxAgents) return false;
        AgentNavBuf& b = bufs[input.agent_id];
        b.input = input;
        b.obs_count = 0;
        return true;
    }

    bool push_obstacle(uint32_t agent_id, NavObstacleInput obs) {
        if (agent_id >= kMaxAgents) return false;
        AgentNavBuf& b = bufs[agent_id];
        if (b.obs_count >= kMaxObs) return true;
        CbfObstacle& o = b.obs[b.obs_count++];
        o.pos = { obs.pos.x, obs.pos.y, obs.pos.z };
        o.vel = { obs.vel.x, obs.vel.y, obs.vel.z };
        o.radius = obs.radius_m;
        o.height = obs.height_m;
        o.confidence = obs.confidence;
        o.is_agent = obs.is_agent;
        return true;
    }

    bool compute_command(uint32_t agent_id, NavCommand* out_cmd) {
        if (!out_cmd || agent_id >= kMaxAgents) return false;
        AgentNavBuf& b = bufs[agent_id];
        const NavAgentInput& in = b.input;

        CbfVec3 p0 = { in.pos.x, in.pos.y, in.pos.z };
        CbfVec3 v0 = { in.vel.x, in.vel.y, in.vel.z };
        CbfVec3 g  = { in.goal_pos.x, in.goal_pos.y, in.goal_pos.z };

        CbfResult r = cbf3d_solve(
            p0, v0, g, in.radius_m, in.max_speed_mps,
            safety_margin_m, cbf_gamma, b.obs, b.obs_count
        );

        out_cmd->agent_id = agent_id;
        out_cmd->vel_des = { r.vel_cmd.x, r.vel_cmd.y, r.vel_cmd.z };
        out_cmd->accel_ff = { r.accel_ff.x, r.accel_ff.y, r.accel_ff.z };
        out_cmd->yaw_des = r.yaw_des;
        out_cmd->min_clearance_m = r.min_clearance;
        out_cmd->in_avoidance = r.in_avoidance;
        out_cmd->rollout_count = kRolloutSteps;

        // Forward-simulate a short kinematic rollout so the visualizer shows
        // the drone's curved avoidance intent!
        CbfVec3 sim_p = p0;
        CbfVec3 sim_v = r.vel_cmd;
        CbfObstacle pred_obs[kMaxObs]{};
        for (uint32_t j = 0; j < b.obs_count; ++j) pred_obs[j] = b.obs[j];

        for (uint32_t k = 0; k < kRolloutSteps; ++k) {
            sim_p.x += sim_v.x * rollout_dt_s;
            sim_p.y += sim_v.y * rollout_dt_s;
            sim_p.z += sim_v.z * rollout_dt_s;
            for (uint32_t j = 0; j < b.obs_count; ++j) {
                pred_obs[j].pos.x += pred_obs[j].vel.x * rollout_dt_s;
                pred_obs[j].pos.y += pred_obs[j].vel.y * rollout_dt_s;
                pred_obs[j].pos.z += pred_obs[j].vel.z * rollout_dt_s;
            }
            b.rollout[k].pos = { sim_p.x, sim_p.y, sim_p.z };
            b.rollout[k].t_s = rollout_dt_s * static_cast<float>(k + 1);

            CbfResult rk = cbf3d_solve(
                sim_p, sim_v, g, in.radius_m, in.max_speed_mps,
                safety_margin_m, cbf_gamma, pred_obs, b.obs_count
            );
            sim_v = rk.vel_cmd;
        }

        return true;
    }

    bool get_rollout_point(uint32_t agent_id, uint32_t idx, RolloutPoint* out_pt) {
        if (!out_pt || agent_id >= kMaxAgents || idx >= kRolloutSteps) return false;
        *out_pt = bufs[agent_id].rollout[idx];
        return true;
    }
};

CCC_REGISTER_PLUGIN(NavCbfOrca)
