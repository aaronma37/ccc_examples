#include "ccc/plugin_cpp.hpp"
#include "motion_control.h"

#include <cmath>
#include <cstdint>

using namespace motion_control::v1;

namespace {
constexpr uint32_t kMaxAgents = 8;
constexpr uint32_t kMaxObs = 32;
constexpr uint32_t kRolloutSteps = 6;

struct ApfBuf {
    NavAgentInput input{};
    uint32_t obs_count = 0;
    NavObstacleInput obs[kMaxObs]{};
    RolloutPoint rollout[kRolloutSteps]{};
};
} // namespace

// Baseline Artificial Potential Field (APF) navigator implementing the exact
// same MotionControl@v1 contract as `nav_cbf_orca.so` for A/B hot-swap demos.
struct NavApf {
    static constexpr const char* kName = "nav_apf";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;

    static constexpr auto interfaces() {
        return ccc::interfaces(ccc::provides("nav_api", MOTION_CONTROL_V1_CONTRACT_REF));
    }

    float repulse_gain = 1.6f;
    float influence_m = 2.4f;
    ApfBuf bufs[kMaxAgents]{};

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        repulse_gain = static_cast<float>(cfg.f64("repulse_gain", 1.6));
        influence_m  = static_cast<float>(cfg.f64("influence_m",  2.4));
        return ctx.provide<ILocalNavigator>("nav_api", this);
    }

    bool begin_agent(NavAgentInput input) {
        if (input.agent_id >= kMaxAgents) return false;
        bufs[input.agent_id].input = input;
        bufs[input.agent_id].obs_count = 0;
        return true;
    }

    bool push_obstacle(uint32_t agent_id, NavObstacleInput obs) {
        if (agent_id >= kMaxAgents) return false;
        ApfBuf& b = bufs[agent_id];
        if (b.obs_count < kMaxObs) b.obs[b.obs_count++] = obs;
        return true;
    }

    bool compute_command(uint32_t agent_id, NavCommand* out_cmd) {
        if (!out_cmd || agent_id >= kMaxAgents) return false;
        ApfBuf& b = bufs[agent_id];
        const NavAgentInput& in = b.input;

        float gx = in.goal_pos.x - in.pos.x;
        float gy = in.goal_pos.y - in.pos.y;
        float gz = in.goal_pos.z - in.pos.z;
        float gd = std::sqrt(gx*gx + gy*gy + gz*gz);
        float vx = 0.0f, vy = 0.0f, vz = 0.0f;
        if (gd > 0.05f) {
            float spd = std::fmin(in.max_speed_mps, 1.2f * gd);
            vx = gx / gd * spd;
            vy = gy / gd * spd;
            vz = gz / gd * spd;
        }

        float min_clr = 99.0f;
        uint32_t in_avoid = 0;
        for (uint32_t i = 0; i < b.obs_count; ++i) {
            const NavObstacleInput& o = b.obs[i];
            if (o.confidence < 0.2f) continue;
            float dx = in.pos.x - o.pos.x;
            float dy = in.pos.y - o.pos.y;
            float dz = o.is_agent ? (in.pos.z - o.pos.z) : 0.0f;
            float d = std::sqrt(dx*dx + dy*dy + dz*dz);
            float clr = d - in.radius_m - o.radius_m;
            if (clr < min_clr) min_clr = clr;
            if (clr < influence_m && d > 1e-4f) {
                float c = std::fmax(0.15f, clr);
                float mag = repulse_gain * (1.0f / c - 1.0f / influence_m);
                vx += (dx / d) * mag;
                vy += (dy / d) * mag;
                vz += (dz / d) * mag;
                in_avoid = 1;
            }
        }

        float vl = std::sqrt(vx*vx + vy*vy + vz*vz);
        if (vl > in.max_speed_mps && vl > 1e-4f) {
            vx *= in.max_speed_mps / vl;
            vy *= in.max_speed_mps / vl;
            vz *= in.max_speed_mps / vl;
        }

        out_cmd->agent_id = agent_id;
        out_cmd->vel_des = { vx, vy, vz };
        out_cmd->accel_ff = { 0, 0, 0 };
        out_cmd->yaw_des = std::atan2(vy, vx + 1e-4f);
        out_cmd->min_clearance_m = min_clr;
        out_cmd->in_avoidance = in_avoid;
        out_cmd->rollout_count = kRolloutSteps;

        for (uint32_t k = 0; k < kRolloutSteps; ++k) {
            float t = 0.25f * static_cast<float>(k + 1);
            b.rollout[k].pos = { in.pos.x + vx * t, in.pos.y + vy * t, in.pos.z + vz * t };
            b.rollout[k].t_s = t;
        }
        return true;
    }

    bool get_rollout_point(uint32_t agent_id, uint32_t idx, RolloutPoint* out_pt) {
        if (!out_pt || agent_id >= kMaxAgents || idx >= kRolloutSteps) return false;
        *out_pt = bufs[agent_id].rollout[idx];
        return true;
    }
};

CCC_REGISTER_PLUGIN(NavApf)
