-- Layer 4 Mission Topology: Narrow 3D Corridor Bottleneck with Moving Hazard
return {
    threads = {
        { id = "physics_rt", priority = 80, hz = 100, allow_heap = false, deterministic = true },
        { id = "viz_bg",     priority = 10, hz = 60,  allow_heap = true,  deterministic = false },
    },

    plugins = {
        {
            id = "world",
            plugin = "multi_agent_world.so",
            thread = "physics_rt",
            config = {
                scenario = 1,
                agent_count = 6,
                arena_radius_m = 9.0,
                cruise_alt_m = 2.4,
                max_speed_mps = 3.0,
                max_accel_mps2 = 6.5,
                dynamic_obstacles = 1,
                auto_loop = 1,
            },
        },
        {
            id = "lidar",
            plugin = "lidar_raycaster.so",
            thread = "physics_rt",
            config = { azimuth_rays = 24, elev_rings = 3, elev_span_deg = 14.0, max_range_m = 8.5, noise_std_m = 0.03, dropout_prob = 0.02, seed = 2026 },
        },
        {
            id = "perception",
            plugin = "lidar_cluster_tracker.so",
            thread = "physics_rt",
            config = { cluster_eps_xy = 1.25, cluster_eps_z = 1.60, assoc_gate_m = 1.65, static_tau_s = 4.5, dynamic_tau_s = 1.1 },
        },
        {
            id = "navigator",
            plugin = "nav_cbf_orca.so",
            thread = "physics_rt",
            config = { safety_margin_m = 0.55, cbf_gamma = 1.75, rollout_dt_s = 0.22 },
        },
        {
            id = "orchestrator",
            plugin = "sim_orchestrator.so",
            thread = "physics_rt",
            config = { dt_s = 0.01, perc_decimate = 4, nav_decimate = 2, viz_decimate = 4 },
        },
        {
            id = "viz",
            plugin = "opengl_robotics_viz.so",
            thread = "viz_bg",
            caps = { "CAP_VULKAN_COMPUTE" },
            budget = { max_host_mb = 256 },
            config = { width = 1280, height = 780, cam_dist = 20.0 },
        },
    },

    wires = {
        { "world.world_api",           "lidar.world" },
        { "world.world_api",           "orchestrator.world" },
        { "lidar.scanner_api",         "orchestrator.scanner" },
        { "perception.perception_api", "orchestrator.perception" },
        { "navigator.nav_api",         "orchestrator.navigator" },
        { "viz.sink_api",              "orchestrator.viz", bridge = "viz_stream", queue_depth = 4096, overflow = "overwrite_oldest" },
        { "orchestrator.control_api",  "viz.sim_ctrl",     bridge = "sim_control", queue_depth = 32,  overflow = "overwrite_oldest" },
    },
}
