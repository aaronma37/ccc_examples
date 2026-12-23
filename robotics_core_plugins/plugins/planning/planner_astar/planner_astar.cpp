#include "ccc/plugin_cpp.hpp"
#include "config_space.h"
#include "path_planning.h"

#include <cmath>
#include <cstdint>
#include <limits>

using namespace config_space::v1;
using namespace path_planning::v1;

namespace {
constexpr uint32_t kMaxDim = 3;
constexpr uint32_t kMaxCells = 4096;
constexpr uint32_t kMaxWaypoints = kMaxCells + 2;
constexpr uint32_t kSuccess = 0, kNoPath = 1, kInvalidStart = 2,
                   kInvalidGoal = 3, kBudgetExhausted = 4,
                   kBadRequest = 5, kCapacityExceeded = 6;
}

struct PlannerAStar {
    static constexpr const char* kName = "planner_astar";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("cspace", CONFIG_SPACE_V1_CONTRACT_REF),
            ccc::provides("planner_api", PATH_PLANNING_V1_CONTRACT_REF));
    }

    IConfigSpaceClient cspace{};
    uint32_t dim = 0;
    uint32_t grid[kMaxDim]{};
    float lower[kMaxDim]{}, upper[kMaxDim]{}, spacing[kMaxDim]{};
    float path[kMaxWaypoints * kMaxDim]{};
    uint32_t path_count = 0;
    float requested_resolution = 0.25f;
    uint32_t default_budget = kMaxCells;
    bool valid_path = false;

    float g[kMaxCells]{};
    int32_t parent[kMaxCells]{};
    uint8_t state[kMaxCells]{}; // 0 unseen, 1 open, 2 closed

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        requested_resolution = static_cast<float>(cfg.f64("resolution", 0.25));
        const int64_t budget = cfg.i64("max_nodes", kMaxCells);
        if (!std::isfinite(requested_resolution) || requested_resolution <= 0.0f ||
            budget < 1 || budget > kMaxCells) {
            ctx.error("planner_astar: resolution must be positive and max_nodes in 1..4096");
            return false;
        }
        default_budget = static_cast<uint32_t>(budget);
        cspace = ctx.use<IConfigSpaceClient>("cspace");
        if (!cspace.valid()) return false;
        CSpaceInfo info{};
        if (!cspace.get_info(&info) || info.dim == 0 || info.dim > kMaxDim ||
            !cspace.get_bounds(lower, kMaxDim, upper, kMaxDim)) return false;
        dim = info.dim;
        uint64_t product = 1;
        for (uint32_t i = 0; i < dim; ++i) {
            if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) || upper[i] <= lower[i]) return false;
            const float intervals_f = std::ceil((upper[i] - lower[i]) / requested_resolution);
            if (!std::isfinite(intervals_f) || intervals_f < 1.0f || intervals_f > 65535.0f) return false;
            grid[i] = static_cast<uint32_t>(intervals_f) + 1;
            product *= grid[i];
            if (product > kMaxCells) {
                ctx.error("planner_astar: grid exceeds fixed 4096-cell capacity; increase resolution");
                return false;
            }
            spacing[i] = (upper[i] - lower[i]) / static_cast<float>(grid[i] - 1);
        }
        return ctx.provide<IPathPlanner>("planner_api", this);
    }

    uint32_t cell_count() const {
        uint32_t n = 1;
        for (uint32_t i = 0; i < dim; ++i) n *= grid[i];
        return n;
    }

    uint32_t encode(const uint32_t* c) const {
        uint32_t idx = c[0], stride = grid[0];
        for (uint32_t i = 1; i < dim; ++i) { idx += c[i] * stride; stride *= grid[i]; }
        return idx;
    }

    void decode(uint32_t idx, uint32_t* c) const {
        for (uint32_t i = 0; i < dim; ++i) { c[i] = idx % grid[i]; idx /= grid[i]; }
    }

    void point(uint32_t idx, float* q) const {
        uint32_t c[kMaxDim]{};
        decode(idx, c);
        for (uint32_t i = 0; i < dim; ++i) q[i] = lower[i] + spacing[i] * static_cast<float>(c[i]);
    }

    bool snap(const float* q, uint32_t* idx) const {
        uint32_t c[kMaxDim]{};
        for (uint32_t i = 0; i < dim; ++i) {
            if (!std::isfinite(q[i]) || q[i] < lower[i] || q[i] > upper[i]) return false;
            const float r = std::round((q[i] - lower[i]) / spacing[i]);
            if (r < 0.0f || r >= static_cast<float>(grid[i])) return false;
            c[i] = static_cast<uint32_t>(r);
        }
        *idx = encode(c);
        return true;
    }

    bool get_info(PlannerInfo* out) {
        if (!out || dim == 0) return false;
        *out = PlannerInfo{2, dim, kMaxWaypoints, default_budget, 0, 1, 0};
        return true;
    }

    float heuristic(uint32_t a, uint32_t b) const {
        float qa[kMaxDim]{}, qb[kMaxDim]{};
        point(a, qa); point(b, qb);
        return cspace.distance(qa, dim, qb, dim);
    }

    bool plan(const float* start, size_t start_len, const float* goal, size_t goal_len,
              PlanRequest req, PlanResult* out) {
        if (!out) return false;
        *out = PlanResult{req.request_id, kBadRequest, 0, 0.0f, 0, 0};
        valid_path = false; path_count = 0;
        if (!start || !goal || start_len != dim || goal_len != dim || dim == 0) return true;
        if (!cspace.is_state_valid(start, start_len)) { out->status = kInvalidStart; return true; }
        if (!cspace.is_state_valid(goal, goal_len)) { out->status = kInvalidGoal; return true; }
        uint32_t source = 0, target = 0;
        if (!snap(start, &source) || !snap(goal, &target)) { out->status = kBadRequest; return true; }
        float qs[kMaxDim]{}, qg[kMaxDim]{};
        point(source, qs); point(target, qg);
        if (!cspace.is_state_valid(qs, dim) || !cspace.is_motion_valid(start, dim, qs, dim) ||
            !cspace.is_state_valid(qg, dim) || !cspace.is_motion_valid(qg, dim, goal, dim)) {
            out->status = kNoPath; return true;
        }
        if (source == target) {
            for (uint32_t i = 0; i < dim; ++i) path[i] = start[i];
            path_count = 1;
            if (cspace.distance(start, dim, goal, dim) > 1e-6f) {
                for (uint32_t i = 0; i < dim; ++i) path[dim + i] = goal[i];
                path_count = 2;
            }
            valid_path = true; out->status = kSuccess; out->waypoint_count = path_count;
            out->path_cost = path_count == 1 ? 0.0f : cspace.distance(start, dim, goal, dim);
            return true;
        }

        const uint32_t n = cell_count();
        for (uint32_t i = 0; i < n; ++i) { g[i] = std::numeric_limits<float>::infinity(); parent[i] = -1; state[i] = 0; }
        const uint32_t budget = req.max_iterations == 0 ? default_budget : (req.max_iterations < default_budget ? req.max_iterations : default_budget);
        g[source] = 0.0f; state[source] = 1;
        bool found = false;
        for (uint32_t it = 0; it < budget; ++it) {
            int32_t best = -1; float best_f = std::numeric_limits<float>::infinity();
            for (uint32_t i = 0; i < n; ++i) if (state[i] == 1) {
                const float f = g[i] + heuristic(i, target);
                if (f < best_f) { best_f = f; best = static_cast<int32_t>(i); }
            }
            if (best < 0) { out->status = kNoPath; out->iterations = it; out->nodes = it; return true; }
            const uint32_t current = static_cast<uint32_t>(best);
            state[current] = 2; out->iterations = it + 1; out->nodes = it + 1;
            if (current == target) { found = true; break; }
            uint32_t c[kMaxDim]{}; decode(current, c);
            for (uint32_t axis = 0; axis < dim; ++axis) for (int step : {-1, 1}) {
                if ((step < 0 && c[axis] == 0) || (step > 0 && c[axis] + 1 >= grid[axis])) continue;
                uint32_t next_c[kMaxDim] = {c[0], c[1], c[2]};
                next_c[axis] = static_cast<uint32_t>(static_cast<int32_t>(c[axis]) + step);
                const uint32_t next = encode(next_c);
                if (state[next] == 2) continue;
                float qn[kMaxDim]{}; point(next, qn);
                if (!cspace.is_state_valid(qn, dim)) continue;
                float qc[kMaxDim]{}; point(current, qc);
                if (!cspace.is_motion_valid(qc, dim, qn, dim)) continue;
                const float edge = cspace.distance(qc, dim, qn, dim);
                const float candidate = g[current] + edge;
                if (candidate < g[next]) { g[next] = candidate; parent[next] = static_cast<int32_t>(current); state[next] = 1; }
            }
        }
        if (!found) { out->status = kBudgetExhausted; return true; }

        uint32_t reverse[kMaxCells]; uint32_t count = 0;
        for (int32_t node = static_cast<int32_t>(target); node >= 0 && count < kMaxCells; node = parent[node]) {
            reverse[count++] = static_cast<uint32_t>(node);
            if (static_cast<uint32_t>(node) == source) break;
        }
        if (count == 0 || reverse[count - 1] != source || count + 2 > kMaxWaypoints) { out->status = kCapacityExceeded; return true; }
        path_count = 0;
        for (uint32_t i = 0; i < dim; ++i) path[path_count * dim + i] = start[i];
        ++path_count;
        for (uint32_t r = count; r > 0; --r) {
            const uint32_t node = reverse[r - 1];
            float q[kMaxDim]{}; point(node, q);
            if (cspace.distance(path + (path_count - 1) * dim, dim, q, dim) > 1e-6f) {
                for (uint32_t i = 0; i < dim; ++i) path[path_count * dim + i] = q[i];
                ++path_count;
            }
        }
        if (cspace.distance(path + (path_count - 1) * dim, dim, goal, dim) > 1e-6f) {
            for (uint32_t i = 0; i < dim; ++i) path[path_count * dim + i] = goal[i];
            ++path_count;
        }
        float cost = 0.0f;
        for (uint32_t i = 1; i < path_count; ++i) cost += cspace.distance(path + (i - 1) * dim, dim, path + i * dim, dim);
        valid_path = true;
        out->status = kSuccess; out->waypoint_count = path_count; out->path_cost = cost;
        return true;
    }

    uint32_t get_waypoint_count() { return valid_path ? path_count : 0; }
    uint32_t get_path(float* out, size_t len) {
        if (!valid_path || !out || dim == 0) return 0;
        const uint32_t n = static_cast<uint32_t>(len / dim) < path_count ? static_cast<uint32_t>(len / dim) : path_count;
        for (uint32_t i = 0; i < n * dim; ++i) out[i] = path[i];
        return n;
    }
    bool invalidate() { valid_path = false; path_count = 0; return true; }
};

CCC_REGISTER_PLUGIN(PlannerAStar)
