#include "ccc/plugin_cpp.hpp"
#include "motion_profile.h"
#include "ctrl_c99.h"

#include <cmath>
#include <cstdint>

using namespace motion_profile::v1;

namespace {
constexpr uint32_t kMax1DChannels = 32;
constexpr uint32_t kMax3DGroups   = 16;

struct Profile3DEntry {
    bool valid = false;
    CccVec3f start_pos{};
    CccVec3f target_pos{};
    CccVec3f dir{};
    CtrlTrapProfile path_prof{};
};
} // namespace

// Deterministic, zero-heap time-optimal trapezoidal 1D & 3D motion profiler.
// Respects velocity and acceleration limits for joints, scalar setpoints, and 3D waypoints.
struct TrapezoidProfilerRt {
    static constexpr const char* kName = "trapezoid_profiler_rt";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("profiler_api", MOTION_PROFILE_V1_CONTRACT_REF)
        );
    }

    CtrlTrapProfile prof1d[kMax1DChannels]{};
    Profile3DEntry  prof3d[kMax3DGroups]{};

    bool init(ccc::Context& ctx, ccc::Config&) {
        return ctx.provide<IMotionProfiler>("profiler_api", this);
    }

    bool plan_1d(ProfileGoal1D goal, float* out_duration_s) {
        if (!out_duration_s || goal.channel_id >= kMax1DChannels) return false;
        CtrlTrapProfile& p = prof1d[goal.channel_id];
        if (!ctrl_trap_plan(&p, goal.start_pos, goal.target_pos,
                            goal.limits.max_vel, goal.limits.max_accel)) {
            return false;
        }
        *out_duration_s = p.total_duration;
        return true;
    }

    bool sample_1d(uint32_t channel_id, float t_s, ProfileState1D* out_state) {
        if (!out_state || channel_id >= kMax1DChannels || !prof1d[channel_id].valid) {
            return false;
        }
        const CtrlTrapProfile& p = prof1d[channel_id];
        CtrlTrapSample s = ctrl_trap_sample(&p, t_s);
        out_state->channel_id = channel_id;
        out_state->t_s = t_s;
        out_state->total_duration_s = p.total_duration;
        out_state->pos = s.pos;
        out_state->vel = s.vel;
        out_state->accel = s.accel;
        out_state->finished = s.finished;
        return true;
    }

    bool plan_3d(ProfileGoal3D goal, float* out_duration_s) {
        if (!out_duration_s || goal.group_id >= kMax3DGroups) return false;
        float dx = goal.target_pos.x - goal.start_pos.x;
        float dy = goal.target_pos.y - goal.start_pos.y;
        float dz = goal.target_pos.z - goal.start_pos.z;
        float dist = std::sqrt(dx * dx + dy * dy + dz * dz);

        Profile3DEntry& e = prof3d[goal.group_id];
        e.start_pos = goal.start_pos;
        e.target_pos = goal.target_pos;
        if (dist > 1e-7f) {
            e.dir = { dx / dist, dy / dist, dz / dist };
        } else {
            e.dir = { 0.0f, 0.0f, 0.0f };
        }

        if (!ctrl_trap_plan(&e.path_prof, 0.0f, dist,
                            goal.limits.max_vel, goal.limits.max_accel)) {
            e.valid = false;
            return false;
        }
        e.valid = true;
        *out_duration_s = e.path_prof.total_duration;
        return true;
    }

    bool sample_3d(uint32_t group_id, float t_s, ProfileState3D* out_state) {
        if (!out_state || group_id >= kMax3DGroups || !prof3d[group_id].valid) {
            return false;
        }
        const Profile3DEntry& e = prof3d[group_id];
        CtrlTrapSample s = ctrl_trap_sample(&e.path_prof, t_s);

        out_state->group_id = group_id;
        out_state->t_s = t_s;
        out_state->total_duration_s = e.path_prof.total_duration;
        if (s.finished) {
            out_state->pos = e.target_pos;
            out_state->vel = { 0.0f, 0.0f, 0.0f };
            out_state->accel = { 0.0f, 0.0f, 0.0f };
        } else {
            out_state->pos = {
                e.start_pos.x + e.dir.x * s.pos,
                e.start_pos.y + e.dir.y * s.pos,
                e.start_pos.z + e.dir.z * s.pos
            };
            out_state->vel = {
                e.dir.x * s.vel,
                e.dir.y * s.vel,
                e.dir.z * s.vel
            };
            out_state->accel = {
                e.dir.x * s.accel,
                e.dir.y * s.accel,
                e.dir.z * s.accel
            };
        }
        out_state->finished = s.finished;
        return true;
    }
};

CCC_REGISTER_PLUGIN(TrapezoidProfilerRt)
