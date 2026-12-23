#include "ccc/plugin_cpp.hpp"
#include "trajectory_generation.h"
#include "traj_c99.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>

using namespace trajectory_generation::v1;

namespace {
constexpr uint32_t kMaxTrajectories = 16;
constexpr uint32_t kMaxDimensions = 16;
constexpr uint32_t kMaxWaypoints = 64;
constexpr float kMinSegmentDuration = 1.0e-5f;

struct TrajectorySlot {
    bool valid = false;
    TrajInfo info{};
    float waypoint[kMaxWaypoints][kMaxDimensions]{};
    float segment_start[kMaxWaypoints]{};
    float segment_duration[kMaxWaypoints]{};
};
}

// Fixed-capacity, allocation-free piecewise quintic minimum-jerk generator.
// Every waypoint is a rest point, so each segment has zero endpoint velocity
// and acceleration. Explicit segment durations are stretched as needed to obey
// the requested per-axis limits.
struct TrajMinJerk {
    static constexpr const char* kName = "traj_min_jerk";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("trajectory_api", TRAJECTORY_GENERATION_V1_CONTRACT_REF)
        );
    }

    TrajectorySlot slots[kMaxTrajectories]{};

    bool init(ccc::Context& ctx, ccc::Config&) {
        return ctx.provide<ITrajectoryGenerator>("trajectory_api", this);
    }

    bool plan(TrajRequest req, const float* waypoints_data, size_t waypoints_len,
              const float* segment_times_data, size_t segment_times_len, TrajInfo* out_info) {
        if (!out_info || req.traj_id >= kMaxTrajectories || req.dim == 0 || req.dim > kMaxDimensions ||
            req.waypoint_count < 2 || req.waypoint_count > kMaxWaypoints) return false;

        const std::span<const float> waypoints(waypoints_data, waypoints_len);
        const std::span<const float> segment_times(segment_times_data, segment_times_len);
        if (!waypoints_data || (!segment_times.empty() && !segment_times_data)) return false;
        const size_t expected = static_cast<size_t>(req.dim) * req.waypoint_count;
        if (waypoints.size() < expected || (!segment_times.empty() && segment_times.size() < req.waypoint_count - 1)) return false;
        if (!std::isfinite(req.limits.max_vel) || !std::isfinite(req.limits.max_accel) ||
            !std::isfinite(req.limits.max_jerk) || !std::isfinite(req.nominal_speed)) return false;

        TrajectorySlot candidate{};
        const uint32_t segment_count = req.waypoint_count - 1;
        float elapsed = 0.0f;

        for (uint32_t wp = 0; wp < req.waypoint_count; ++wp) {
            for (uint32_t axis = 0; axis < req.dim; ++axis) {
                const float value = waypoints[static_cast<size_t>(wp) * req.dim + axis];
                if (!std::isfinite(value)) return false;
                candidate.waypoint[wp][axis] = value;
            }
        }

        for (uint32_t seg = 0; seg < segment_count; ++seg) {
            float distance = 0.0f;
            for (uint32_t axis = 0; axis < req.dim; ++axis) {
                float d = candidate.waypoint[seg + 1][axis] - candidate.waypoint[seg][axis];
                distance += d * d;
            }
            distance = std::sqrt(distance);

            float duration;
            if (segment_times.empty()) {
                float speed = req.nominal_speed > 0.0f ? req.nominal_speed : req.limits.max_vel;
                if (!(speed > 0.0f)) speed = 1.0f;
                duration = std::max(kMinSegmentDuration, distance / speed);
            } else {
                duration = segment_times[seg];
            }
            if (!std::isfinite(duration) || duration < kMinSegmentDuration) return false;

            for (uint32_t axis = 0; axis < req.dim; ++axis) {
                const float axis_dist = std::fabs(candidate.waypoint[seg + 1][axis] - candidate.waypoint[seg][axis]);
                duration = std::max(duration, traj_quintic_required_duration(
                    axis_dist, req.limits.max_vel, req.limits.max_accel, req.limits.max_jerk));
            }
            candidate.segment_start[seg] = elapsed;
            candidate.segment_duration[seg] = duration;
            elapsed += duration;
        }

        // Report peaks for the actual (possibly stretched) segment durations.
        float peak_vel = 0.0f;
        float peak_accel = 0.0f;
        for (uint32_t seg = 0; seg < segment_count; ++seg) {
            const float duration = candidate.segment_duration[seg];
            for (uint32_t axis = 0; axis < req.dim; ++axis) {
                const float d = std::fabs(candidate.waypoint[seg + 1][axis] - candidate.waypoint[seg][axis]);
                peak_vel = std::max(peak_vel, 1.875f * d / duration);
                peak_accel = std::max(peak_accel, 5.773502692f * d / (duration * duration));
            }
        }

        candidate.valid = true;
        candidate.info = {req.traj_id, 3u, 1u, req.dim, segment_count, elapsed, peak_vel, peak_accel};
        slots[req.traj_id] = candidate;
        *out_info = candidate.info;
        return true;
    }

    bool get_info(uint32_t traj_id, TrajInfo* out_info) {
        if (!out_info || traj_id >= kMaxTrajectories || !slots[traj_id].valid) return false;
        *out_info = slots[traj_id].info;
        return true;
    }

    bool sample(uint32_t traj_id, float t_s, float* out_pos_data, size_t out_pos_len,
                float* out_vel_data, size_t out_vel_len, float* out_acc_data, size_t out_acc_len,
                TrajSampleMeta* out_meta) {
        if (traj_id >= kMaxTrajectories || !slots[traj_id].valid || !out_meta || !std::isfinite(t_s)) return false;
        const TrajectorySlot& slot = slots[traj_id];
        const uint32_t dim = slot.info.dim;
        const std::span<float> out_pos(out_pos_data, out_pos_len);
        const std::span<float> out_vel(out_vel_data, out_vel_len);
        const std::span<float> out_acc(out_acc_data, out_acc_len);
        if ((!out_pos.empty() && !out_pos_data) || (!out_vel.empty() && !out_vel_data) ||
            (!out_acc.empty() && !out_acc_data)) return false;
        if ((!out_pos.empty() && out_pos.size() < dim) || (!out_vel.empty() && out_vel.size() < dim) ||
            (!out_acc.empty() && out_acc.size() < dim)) return false;

        const float total = slot.info.total_duration_s;
        const bool finished = t_s < 0.0f || t_s > total;
        if (t_s <= 0.0f) {
            for (uint32_t axis = 0; axis < dim; ++axis) {
                if (!out_pos.empty()) out_pos[axis] = slot.waypoint[0][axis];
                if (!out_vel.empty()) out_vel[axis] = 0.0f;
                if (!out_acc.empty()) out_acc[axis] = 0.0f;
            }
            *out_meta = {t_s, 0u, finished ? 1u : 0u};
            return true;
        }
        if (t_s >= total) {
            for (uint32_t axis = 0; axis < dim; ++axis) {
                if (!out_pos.empty()) out_pos[axis] = slot.waypoint[slot.info.segment_count][axis];
                if (!out_vel.empty()) out_vel[axis] = 0.0f;
                if (!out_acc.empty()) out_acc[axis] = 0.0f;
            }
            *out_meta = {t_s, slot.info.segment_count - 1, 1u};
            return true;
        }

        uint32_t seg = 0;
        while (seg + 1 < slot.info.segment_count && t_s >= slot.segment_start[seg] + slot.segment_duration[seg]) ++seg;
        const float local_t = t_s - slot.segment_start[seg];
        for (uint32_t axis = 0; axis < dim; ++axis) {
            TrajQuinticSegment profile{};
            if (!traj_quintic_plan(&profile, slot.waypoint[seg][axis], slot.waypoint[seg + 1][axis], slot.segment_duration[seg])) return false;
            const TrajQuinticSample s = traj_quintic_sample(&profile, local_t);
            if (!out_pos.empty()) out_pos[axis] = s.pos;
            if (!out_vel.empty()) out_vel[axis] = s.vel;
            if (!out_acc.empty()) out_acc[axis] = s.accel;
        }
        *out_meta = {t_s, seg, 0u};
        return true;
    }
};

CCC_REGISTER_PLUGIN(TrajMinJerk)
