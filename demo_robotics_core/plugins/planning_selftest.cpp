#include "ccc/plugin_cpp.hpp"
#include "config_space.h"
#include "path_planning.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace config_space::v1;
using namespace path_planning::v1;

#define CHECK(c, m) do { if (!(c)) { std::fprintf(stderr, "[PLANNING FAIL] %s\n", m); std::abort(); } } while (0)

struct PlanningSelftest {
    static constexpr const char* kName = "planning_selftest";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("world", CONFIG_SPACE_V1_CONTRACT_REF),
            ccc::uses("cspace", CONFIG_SPACE_V1_CONTRACT_REF),
            ccc::uses("astar", PATH_PLANNING_V1_CONTRACT_REF),
            ccc::uses("rrtstar", PATH_PLANNING_V1_CONTRACT_REF),
            ccc::uses("prm", PATH_PLANNING_V1_CONTRACT_REF));
    }

    IObstacleWorldClient world{};
    IConfigSpaceClient cspace{};
    IPathPlannerClient astar{};
    IPathPlannerClient rrtstar{};
    IPathPlannerClient prm{};
    bool finished = false;

    bool init(ccc::Context& ctx, ccc::Config&) {
        world = ctx.use<IObstacleWorldClient>("world");
        cspace = ctx.use<IConfigSpaceClient>("cspace");
        astar = ctx.use<IPathPlannerClient>("astar");
        rrtstar = ctx.use<IPathPlannerClient>("rrtstar");
        prm = ctx.use<IPathPlannerClient>("prm");
        if (!world.valid() || !cspace.valid() || !astar.valid() || !rrtstar.valid() || !prm.valid()) return false;
        return world.clear_obstacles() &&
               world.add_box({5.0f, 5.0f, 0.0f}, {1.0f, 2.5f, 0.0f});
    }

    void tick(ccc::Context&) {
        if (finished) return;
        const float start[2] = {1.0f, 5.0f};
        const float goal[2] = {9.0f, 5.0f};
        const auto check_path = [&](IPathPlannerClient& planner, const char* name,
                                    PlanRequest request, float* out_cost, uint32_t* out_nodes) {
            PlanResult result{};
            CHECK(planner.plan(start, 2, goal, 2, request, &result), "planner call accepted");
            CHECK(result.status == 0 && result.waypoint_count >= 3, "planner found a detour around the obstacle");
            float path[128]{};
            const uint32_t written = planner.get_path(path, 128);
            CHECK(written == result.waypoint_count, "planner path count matches result");
            CHECK(std::fabs(path[0] - start[0]) < 1e-5f && std::fabs(path[1] - start[1]) < 1e-5f,
                  "path starts at requested configuration");
            const uint32_t last = (written - 1) * 2;
            CHECK(std::fabs(path[last] - goal[0]) < 1e-5f && std::fabs(path[last + 1] - goal[1]) < 1e-5f,
                  "path ends at requested configuration");
            for (uint32_t i = 1; i < written; ++i)
                CHECK(cspace.is_motion_valid(path + (i - 1) * 2, 2, path + i * 2, 2),
                      "every planner edge is collision-free");
            CHECK(result.path_cost > 8.0f, "detour cost exceeds straight-line distance");
            *out_cost = result.path_cost;
            *out_nodes = result.nodes;
            std::printf("[PLANNING SELFTEST] %s detour waypoints=%u cost=%.3f nodes=%u PASSED\n",
                        name, written, static_cast<double>(result.path_cost), result.nodes);
        };
        float astar_cost = 0.0f, rrt_cost = 0.0f, prm_cost = 0.0f;
        uint32_t astar_nodes = 0, rrt_nodes = 0, prm_nodes = 0;
        check_path(astar, "A*", PlanRequest{7, 0, 0.0f, 1, 1}, &astar_cost, &astar_nodes);
        check_path(rrtstar, "RRT*", PlanRequest{8, 1024, 0.0f, 17, 0}, &rrt_cost, &rrt_nodes);
        check_path(prm, "PRM", PlanRequest{9, 126, 0.0f, 23, 0}, &prm_cost, &prm_nodes);
        finished = true;
    }
};

CCC_REGISTER_PLUGIN(PlanningSelftest)
