#include "ccc/plugin_cpp.hpp"
#include "config_space.h"

#include <cmath>
#include <cstdint>
#include <cstring>

using namespace config_space::v1;

// Euclidean point-robot configuration space (R^1 .. R^3) over a fixed-capacity world of
// axis-aligned boxes and spheres. Fulfils ConfigSpace@v1 IConfigSpace ("cspace_api") and
// the optional IObstacleWorld editing interface ("world_api").
//
//   - clearance(q)      : exact signed distance from q to the nearest obstacle surface,
//                         minus robot_radius (i.e. distance to the inflated obstacle set).
//   - is_state_valid(q) : in bounds AND clearance(q) > 0.
//   - is_motion_valid() : conservative sphere tracing along the segment: the signed distance
//                         field is 1-Lipschitz, so advancing by the local clearance can never
//                         skip an obstacle; motion_resolution is the minimum step (contract
//                         resolution guarantee) and bounds the work near grazing contacts.
//                         Both endpoints are always checked.
//
// Config keys:
//   dim (2)                       : 1..3. For dim < 3 the unused workspace axes are ignored
//                                   (planar worlds ignore obstacle z, per contract).
//   lower_x/upper_x, lower_y/upper_y, lower_z/upper_z (0 / 10) : C-space bounds.
//   robot_radius (0.0)            : inflation radius (also settable via world_api).
//   motion_resolution (0.05)      : minimum sphere-tracing step (C-space units).
//
// Counters (get_stats): state_checks = is_state_valid() calls, motion_checks =
// is_motion_valid() calls, distance_queries = distance() + clearance() calls.
namespace {

constexpr uint32_t kMaxObstacles = 256;
constexpr uint32_t kMaxDim = 3;
constexpr float kUnbounded = 1.0e9f;

enum ObstacleKind : uint8_t { kBox = 1, kSphere = 2 };

struct Obstacle {
    float c[3];
    float h[3];   // half extents (box) or {r, r, r} (sphere)
    uint8_t kind;
};

inline bool is_finite(float v) { return std::isfinite(v); }

} // namespace

struct CSpaceGeometric {
    static constexpr const char* kName = "cspace_geometric";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("cspace_api", CONFIG_SPACE_V1_CONTRACT_REF),
            ccc::provides("world_api", CONFIG_SPACE_V1_CONTRACT_REF)
        );
    }

    uint32_t dim = 2;
    float lower[kMaxDim] = { 0, 0, 0 };
    float upper[kMaxDim] = { 10, 10, 10 };
    float robot_radius = 0.0f;
    float motion_resolution = 0.05f;

    Obstacle obs[kMaxObstacles]{};
    uint32_t obs_count = 0;

    CSpaceStats stats{};

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        const int64_t d = cfg.i64("dim", 2);
        if (d < 1 || d > static_cast<int64_t>(kMaxDim)) {
            ctx.error("cspace_geometric: dim must be 1..3");
            return false;
        }
        dim = static_cast<uint32_t>(d);
        static const char* kLo[3] = { "lower_x", "lower_y", "lower_z" };
        static const char* kHi[3] = { "upper_x", "upper_y", "upper_z" };
        for (uint32_t i = 0; i < kMaxDim; ++i) {
            lower[i] = static_cast<float>(cfg.f64(kLo[i], 0.0));
            upper[i] = static_cast<float>(cfg.f64(kHi[i], 10.0));
            if (i < dim && !(is_finite(lower[i]) && is_finite(upper[i]) && upper[i] > lower[i])) {
                ctx.error("cspace_geometric: bounds must be finite with upper > lower");
                return false;
            }
        }
        robot_radius = static_cast<float>(cfg.f64("robot_radius", 0.0));
        motion_resolution = static_cast<float>(cfg.f64("motion_resolution", 0.05));
        if (!(is_finite(robot_radius) && robot_radius >= 0.0f) ||
            !(is_finite(motion_resolution) && motion_resolution > 0.0f)) {
            ctx.error("cspace_geometric: robot_radius >= 0 and motion_resolution > 0 required");
            return false;
        }
        return ctx.provide<IConfigSpace>("cspace_api", this) &&
               ctx.provide<IObstacleWorld>("world_api", this);
    }

    // ---------------------------------------------------------------- geometry core
    bool finite_q(const float* q) const {
        for (uint32_t i = 0; i < dim; ++i) if (!is_finite(q[i])) return false;
        return true;
    }

    bool in_bounds(const float* q) const {
        for (uint32_t i = 0; i < dim; ++i)
            if (!(q[i] >= lower[i] && q[i] <= upper[i])) return false;
        return true;
    }

    // Signed distance from configuration point q (dim components) to obstacle o.
    float obstacle_sdf(const Obstacle& o, const float* q) const {
        if (o.kind == kSphere) {
            float s = 0.0f;
            for (uint32_t i = 0; i < dim; ++i) { const float d = q[i] - o.c[i]; s += d * d; }
            return std::sqrt(s) - o.h[0];
        }
        float outside = 0.0f, inside = -kUnbounded;
        for (uint32_t i = 0; i < dim; ++i) {
            const float d = std::fabs(q[i] - o.c[i]) - o.h[i];
            if (d > 0.0f) outside += d * d;
            if (d > inside) inside = d;
        }
        return std::sqrt(outside) + (inside < 0.0f ? inside : 0.0f);
    }

    float clearance_raw(const float* q) const {
        float best = kUnbounded;
        for (uint32_t k = 0; k < obs_count; ++k) {
            const float s = obstacle_sdf(obs[k], q);
            if (s < best) best = s;
        }
        return (obs_count == 0) ? kUnbounded : best - robot_radius;
    }

    bool state_valid_raw(const float* q) const {
        return in_bounds(q) && clearance_raw(q) > 0.0f;
    }

    // ---------------------------------------------------------------- IConfigSpace
    bool get_info(CSpaceInfo* out) {
        if (!out) return false;
        out->dim = dim;
        out->angle_mask = 0;
        out->motion_resolution = motion_resolution;
        out->robot_radius_m = robot_radius;
        out->obstacle_count = obs_count;
        return true;
    }

    bool get_bounds(float* lo, size_t lo_len, float* hi, size_t hi_len) {
        if (!lo || !hi || lo_len < dim || hi_len < dim) return false;
        for (uint32_t i = 0; i < dim; ++i) { lo[i] = lower[i]; hi[i] = upper[i]; }
        return true;
    }

    bool is_state_valid(const float* q, size_t q_len) {
        ++stats.state_checks;
        if (!q || q_len != dim || !finite_q(q)) return false;
        return state_valid_raw(q);
    }

    bool is_motion_valid(const float* a, size_t a_len, const float* b, size_t b_len) {
        ++stats.motion_checks;
        if (!a || !b || a_len != dim || b_len != dim || !finite_q(a) || !finite_q(b)) return false;
        // Bounds form a convex box: both endpoints inside => whole segment inside.
        if (!in_bounds(a) || !in_bounds(b)) return false;
        float dir[kMaxDim] = { 0, 0, 0 };
        float len2 = 0.0f;
        for (uint32_t i = 0; i < dim; ++i) { dir[i] = b[i] - a[i]; len2 += dir[i] * dir[i]; }
        const float len = std::sqrt(len2);
        if (clearance_raw(b) <= 0.0f) return false;
        float t = 0.0f;   // arc length along segment
        float p[kMaxDim];
        while (t < len) {
            const float u = t / len;
            for (uint32_t i = 0; i < dim; ++i) p[i] = a[i] + u * dir[i];
            const float c = clearance_raw(p);
            if (!(c > 0.0f)) return false;
            t += (c > motion_resolution) ? c : motion_resolution;
        }
        return true;
    }

    float distance(const float* a, size_t a_len, const float* b, size_t b_len) {
        ++stats.distance_queries;
        if (!a || !b || a_len != dim || b_len != dim) return -1.0f;
        float s = 0.0f;
        for (uint32_t i = 0; i < dim; ++i) { const float d = b[i] - a[i]; s += d * d; }
        return std::sqrt(s);
    }

    float clearance(const float* q, size_t q_len) {
        ++stats.distance_queries;
        if (!q || q_len != dim || !finite_q(q)) return -kUnbounded;
        return clearance_raw(q);
    }

    bool get_stats(CSpaceStats* out) {
        if (!out) return false;
        *out = stats;
        return true;
    }

    bool reset_stats() {
        stats = CSpaceStats{};
        return true;
    }

    // ---------------------------------------------------------------- IObstacleWorld
    bool clear_obstacles() {
        obs_count = 0;
        return true;
    }

    bool add_box(CccVec3f center, CccVec3f half) {
        if (obs_count >= kMaxObstacles) return false;
        const float c[3] = { center.x, center.y, center.z };
        const float h[3] = { half.x, half.y, half.z };
        for (int i = 0; i < 3; ++i)
            if (!is_finite(c[i]) || !is_finite(h[i]) || h[i] < 0.0f) return false;
        Obstacle& o = obs[obs_count++];
        std::memcpy(o.c, c, sizeof(c));
        std::memcpy(o.h, h, sizeof(h));
        o.kind = kBox;
        return true;
    }

    bool add_sphere(CccVec3f center, float radius) {
        if (obs_count >= kMaxObstacles) return false;
        if (!is_finite(center.x) || !is_finite(center.y) || !is_finite(center.z) ||
            !is_finite(radius) || radius < 0.0f) return false;
        Obstacle& o = obs[obs_count++];
        o.c[0] = center.x; o.c[1] = center.y; o.c[2] = center.z;
        o.h[0] = o.h[1] = o.h[2] = radius;
        o.kind = kSphere;
        return true;
    }

    bool set_robot_radius(float r) {
        if (!is_finite(r) || r < 0.0f) return false;
        robot_radius = r;
        return true;
    }

    uint32_t get_obstacle_count() { return obs_count; }
};

CCC_REGISTER_PLUGIN(CSpaceGeometric)
