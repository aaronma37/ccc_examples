-- Layer 4 Pure Lua Topology: Deterministic Headless Ornithopter Flight Verification
-- Runs the full 100 Hz zero-heap RT flight stack (plant + 10 core plugins + autopilot)
-- without OpenGL, suitable for --replay --ticks 2000 --metrics verification.

return {
    threads = {
        { id = "flight_rt",    priority = 80, hz = 100, allow_heap = false, deterministic = true },
        { id = "telemetry_bg", priority = 20, hz = 20,  allow_heap = false, deterministic = true },
    },

    plugins = {
        {
            id = "plant",
            plugin = "ornithopter_plant.so",
            thread = "flight_rt",
            config = { seed = 133742, init_x = -26.0, init_y = -20.0, init_z = 10.0, init_vx = 9.0, init_yaw = 0.2 },
        },
        { id = "imu_filter", plugin = "biquad_filter_bank.so",    thread = "flight_rt" },
        { id = "est",        plugin = "eskf_ins.so",              thread = "flight_rt", config = { accel_noise_var = 0.35, gyro_noise_var = 0.015 } },
        { id = "tf",         plugin = "tf_tree_rt.so",            thread = "flight_rt" },
        {
            id = "cspace",
            plugin = "cspace_geometric.so",
            thread = "flight_rt",
            config = {
                dim = 3,
                lower_0 = -60.0, upper_0 = 60.0,
                lower_1 = -60.0, upper_1 = 60.0,
                lower_2 =   5.0, upper_2 = 24.0,
                motion_resolution = 0.8,
            },
        },
        { id = "planner",    plugin = "planner_rrt_star.so",      thread = "flight_rt", config = { step_size = 6.0, goal_bias = 0.22, max_nodes = 1024 } },
        { id = "traj_gen",   plugin = "traj_min_jerk.so",         thread = "flight_rt" },
        { id = "tracker",    plugin = "pure_pursuit_tracker.so",  thread = "flight_rt", config = { lookahead_m = 13.0, goal_tolerance_m = 6.5 } },
        { id = "pid",        plugin = "pid_bank_rt.so",           thread = "flight_rt" },
        { id = "safety",     plugin = "safety_supervisor_rt.so",  thread = "flight_rt" },
        {
            id = "autopilot",
            plugin = "ornithopter_autopilot.so",
            thread = "flight_rt",
            config = { target_airspeed = 9.5, print_summary = true },
        },
        {
            id = "diag_agg",
            plugin = "diag_aggregator.so",
            thread = "telemetry_bg",
            config = { log_min_level = 5 },
        },
    },

    wires = {
        { "plant.plant_api",         "autopilot.plant" },
        { "imu_filter.filter_api",   "autopilot.imu_filter" },
        { "est.estimator_api",       "autopilot.estimator" },
        { "tf.tf_api",               "autopilot.tf" },
        { "cspace.cspace_api",       "planner.cspace" },
        { "cspace.world_api",        "autopilot.world" },
        { "planner.planner_api",     "autopilot.planner" },
        { "traj_gen.trajectory_api", "autopilot.traj_gen" },
        { "tracker.tracker_api",     "autopilot.tracker" },
        { "pid.axis_ctrl_api",       "autopilot.pid" },
        { "safety.safety_api",       "autopilot.safety" },
        { "diag_agg.diag_sink",      "autopilot.diag",    bridge = "diagnostics", queue_depth = 128, overflow = "overwrite_oldest" },
        { "diag_agg.diag_sink",      "safety.diag_out",   bridge = "diagnostics", queue_depth = 128, overflow = "overwrite_oldest" },
    },
}
