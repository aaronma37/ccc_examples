-- Deterministic integration check for the canonical ConfigSpace + A* provider pair.
return {
    threads = {
        { id = "planning_rt", priority = 60, hz = 20, allow_heap = false, deterministic = true },
    },
    plugins = {
        {
            id = "cspace",
            plugin = "cspace_geometric.so",
            thread = "planning_rt",
            config = { dim = 2, lower_x = 0, upper_x = 10, lower_y = 0, upper_y = 10, motion_resolution = 0.05 },
        },
        {
            id = "astar",
            plugin = "planner_astar.so",
            thread = "planning_rt",
            config = { resolution = 0.25, max_nodes = 4096 },
        },
        {
            id = "rrtstar",
            plugin = "planner_rrt_star.so",
            thread = "planning_rt",
            config = { step_size = 0.4, goal_bias = 0.15, max_nodes = 1025 },
        },
        {
            id = "prm",
            plugin = "planner_prm.so",
            thread = "planning_rt",
            config = { max_nodes = 128, neighbors = 10 },
        },
        { id = "selftest", plugin = "planning_selftest.so", thread = "planning_rt" },
    },
    wires = {
        { "cspace.cspace_api", "astar.cspace" },
        { "cspace.cspace_api", "rrtstar.cspace" },
        { "cspace.cspace_api", "prm.cspace" },
        { "astar.planner_api", "selftest.astar" },
        { "rrtstar.planner_api", "selftest.rrtstar" },
        { "prm.planner_api", "selftest.prm" },
        { "cspace.cspace_api", "selftest.cspace" },
        { "cspace.world_api", "selftest.world" },
    },
}
